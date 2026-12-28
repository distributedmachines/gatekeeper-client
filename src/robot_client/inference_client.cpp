/** @file inference_client.cpp
 * @brief Observation-sending robot client implementation.
 */

#include "gatekeeper/robot_client/inference_client.h"

#include "client_core.h"
#include "client_support.h"
#include "stream_delivery.h"

#include <algorithm>
#include <map>
#include <stdexcept>
#include <utility>

namespace gatekeeper::robot_client {
namespace {

using namespace robot_protocol;
using namespace robot_protocol::wire;

/// @brief Return the reason an answer breaks its contract on arrival, if it does.
/// @details Timing compares capture to arrival with the timing limit. Freshness
/// compares the same age with the freshness limit, since the first row can play no
/// earlier than arrival. Both times are nonnegative robot-monotonic values.
std::optional<std::string> violation_on_arrival(const ClientContract &contract,
                                                std::int64_t capture_ns, std::int64_t now_ns) {
    const auto age = now_ns - capture_ns;
    if (contract.max_observation_to_install_ns && age > *contract.max_observation_to_install_ns)
        return "timing_contract_exceeded";
    if (contract.max_action_age_ns && age > *contract.max_action_age_ns)
        return "freshness_contract_exceeded";
    return std::nullopt;
}

/// @brief Default delivery: rows go to the application and nothing is queued.
/// @details Coverage reports every tick up to now as attempted and no active chunk,
/// so the server sees a stream that always wants actions. The last attempted and
/// last completed chunk fields name the answers the application received, which is
/// what installation ACKs require.
class ApplicationDelivery final : public detail::StreamDelivery {
  public:
    /// @brief Track one schedule per configured stream.
    explicit ApplicationDelivery(const std::vector<ControlStreamContract> &contracts) {
        for (const auto &contract : contracts)
            streams_.emplace(contract.control_stream_id, State{contract.schedule(), std::nullopt,
                                                               std::nullopt, std::nullopt, false});
    }

    PlaybackFeedbackSnapshot feedback(const std::string &stream, std::int64_t now_ns, std::int64_t,
                                      std::int64_t) override {
        return {coverage(streams_.at(stream), now_ns), std::nullopt};
    }

    PlaybackInstallFeedback deliver(const std::string &stream, const PlaybackActions &actions,
                                    const Outcome &outcome, std::int64_t now_ns, std::int64_t,
                                    std::int64_t) override {
        auto &state = streams_.at(stream);
        const Chunk chunk{outcome.request.request_id, outcome.source_observed_ns, now_ns};
        state.last_chunk = chunk;
        state.last_reason =
            violation_on_arrival(outcome.client_contract, outcome.source_observed_ns, now_ns);
        ActionEnqueue enqueue;
        if (!state.last_reason) {
            enqueue = {static_cast<std::int64_t>(actions.size()), now_ns};
            state.last_completed = chunk;
            state.ever_covered = true;
        }
        return {enqueue, {coverage(state, now_ns), std::nullopt}};
    }

  private:
    /// Identity and timing of one received answer.
    struct Chunk {
        std::string request_id;          ///< Request that produced the rows.
        std::int64_t source_observed_ns; ///< Robot-monotonic capture time of its source.
        std::int64_t at_ns;              ///< Robot-monotonic receipt time.
    };
    /// Per-stream schedule and answer history.
    struct State {
        ActionSchedule schedule;                ///< Negotiated tick schedule.
        std::optional<Chunk> last_chunk;        ///< Most recent answer, accepted or not.
        std::optional<Chunk> last_completed;    ///< Most recent accepted answer.
        std::optional<std::string> last_reason; ///< Why the most recent answer was rejected.
        bool ever_covered{};                    ///< Whether any answer was accepted.
    };

    /// @brief Report no queued rows and every tick up to now as attempted.
    static ActionCoverageSnapshot coverage(const State &state, std::int64_t now_ns) {
        ActionCoverageSnapshot result;
        result.observed_ns = now_ns;
        result.tick_origin_ns = state.schedule.origin_ns;
        result.actuation_rate_hz = state.schedule.rate_hz;
        const auto next =
            std::max<std::int64_t>(0, state.schedule.first_tick_after_unbounded(now_ns));
        result.last_attempted_sequence = next - 1;
        result.next_tick_sequence = next;
        result.next_tick_ns = state.schedule.deadline(next);
        if (state.last_completed) {
            result.last_completed_request_id = state.last_completed->request_id;
            result.last_completed_source_observed_ns = state.last_completed->source_observed_ns;
            result.last_completed_enqueue_ns = state.last_completed->at_ns;
        }
        if (state.last_chunk) {
            result.last_chunk_request_id = state.last_chunk->request_id;
            result.last_chunk_source_observed_ns = state.last_chunk->source_observed_ns;
            result.last_chunk_completion_ns = state.last_chunk->at_ns;
            result.last_chunk_reason = state.last_reason;
        }
        result.ever_covered = state.ever_covered;
        return result;
    }

    /// Per-stream state; the core serializes calls under its delivery lock.
    std::map<std::string, State, std::less<>> streams_;
};

} // namespace

/// @brief The client core and the delivery that hands rows to the application.
struct InferenceClient::Impl {
    /// Hands rows to the application and reports no queued playback.
    ApplicationDelivery delivery;
    /// Connection, publication, answers and acknowledgements. Declared last so its
    /// worker is joined before the delivery is destroyed.
    detail::ClientCore core;

    /// @brief Validate configuration and build the core.
    explicit Impl(ConnectionConfig config)
        : delivery(config.streams), core(std::move(config), delivery, true) {
        for (const auto &contract : core.config().streams)
            if (contract.playback.model.rtc_mode)
                throw std::invalid_argument("guided RTC streams need a client that owns playback");
    }
};

InferenceClient::InferenceClient(ConnectionConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

InferenceClient::~InferenceClient() = default;

robot_protocol::SessionIdentity InferenceClient::connect() {
    return impl_->core.connect();
}

std::vector<robot_protocol::ControlStreamContract> InferenceClient::contracts() const {
    return impl_->core.contracts();
}

std::uint64_t InferenceClient::send(std::string_view stream_id,
                                    const PreparedObservation &observation,
                                    const robot_protocol::ClientContract &contract) {
    return impl_->core.send(stream_id, observation.payload_, observation.capture_ns(), false,
                            contract);
}

std::uint64_t InferenceClient::send(std::string_view stream_id,
                                    robot_protocol::wire::Object observation,
                                    std::int64_t capture_ns,
                                    const robot_protocol::ClientContract &contract) {
    return impl_->core.send(stream_id, std::move(observation), capture_ns, true, contract);
}

std::optional<InferenceAnswer> InferenceClient::receive(std::string_view stream_id,
                                                        std::chrono::milliseconds timeout) {
    if (timeout.count() < 0)
        throw std::invalid_argument("receive timeout cannot be negative");
    return impl_->core.take(stream_id, 0, detail::deadline_after(timeout));
}

std::optional<InferenceAnswer>
InferenceClient::infer(std::string_view stream_id, const PreparedObservation &observation,
                       std::chrono::milliseconds timeout,
                       const robot_protocol::ClientContract &contract) {
    if (timeout.count() < 0)
        throw std::invalid_argument("inference timeout cannot be negative");
    const auto until = detail::deadline_after(timeout);
    const auto sequence = send(stream_id, observation, contract);
    return impl_->core.take(stream_id, sequence, until);
}

bool InferenceClient::close(std::chrono::milliseconds timeout) {
    return impl_->core.close(timeout);
}

InferenceClientSnapshot InferenceClient::snapshot() const {
    return {impl_->core.counters(), impl_->core.failure()};
}

} // namespace gatekeeper::robot_client
