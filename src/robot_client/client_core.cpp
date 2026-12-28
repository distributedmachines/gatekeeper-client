/** @file client_core.cpp
 * @brief Core shared by both robot clients.
 */

#include "client_core.h"

#include "gatekeeper/host_clock.h"
#include "gatekeeper/openpi_payload/model_payload.h"

#include "client_support.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace gatekeeper::robot_client::detail {

using namespace robot_protocol;
using namespace robot_protocol::wire;

ClientCore::ClientCore(ConnectionConfig config, StreamDelivery &delivery, bool keep_answers)
    : config_(std::move(config)), delivery_(delivery), keep_answers_(keep_answers) {
    std::sort(config_.streams.begin(), config_.streams.end(),
              [](const auto &left, const auto &right) {
                  return left.control_stream_id < right.control_stream_id;
              });
    // The wire contract omits a model width equal to the action width.
    for (auto &stream : config_.streams) {
        auto &model = stream.playback.model;
        if (model.model_action_dim == model.action_dim)
            model.model_action_dim.reset();
    }
    config_.clock_policy.validate();
    if (config_.robot_id.empty() || config_.url.empty() || config_.streams.empty() ||
        config_.streams.size() > 64)
        throw std::invalid_argument("robot client requires a robot and 1 to 64 streams");
    if (config_.connect_timeout <= std::chrono::milliseconds::zero())
        throw std::invalid_argument("robot client connect timeout must be positive");
    if (!config_.action_decoder)
        throw std::invalid_argument("robot client requires an application action decoder");
    if (config_.client_instance_nonce.empty())
        config_.client_instance_nonce = make_nonce();
    if (!config_.clock_ns)
        config_.clock_ns = gatekeeper::host_monotonic_ns;
    ClientTransportConfig transport_config;
    transport_config.url = config_.url;
    transport_config.authorization = config_.authorization;
    transport_config.robot_id = config_.robot_id;
    transport_config.clock_probe_count = static_cast<std::size_t>(config_.clock_policy.probe_count);
    transport_config.expected_playback_contracts = config_.streams;
    transport_config.connect_timeout = config_.connect_timeout;
    transport_config.first_observation_encode_reserve_bytes =
        config_.first_observation_encode_reserve_bytes;
    transport_config.unsent_observation_capacity = config_.unsent_observation_capacity;
    transport_config.clock_ns = config_.clock_ns;
    for (const auto &contract : config_.streams) {
        if (!transport_config.expected_control_stream_ids.empty() &&
            transport_config.expected_control_stream_ids.back() == contract.control_stream_id)
            throw std::invalid_argument("control stream contracts must have unique stream IDs");
        validate_stream_contract(contract);
        transport_config.expected_control_stream_ids.push_back(contract.control_stream_id);
        models_.emplace(contract.control_stream_id, contract.playback.model);
        observation_sequences_.emplace(contract.control_stream_id, 0);
        last_capture_ns_.emplace(contract.control_stream_id, std::nullopt);
        feedback_revisions_.emplace(contract.control_stream_id, 0);
        streams_.try_emplace(contract.control_stream_id);
    }
    transport_ = std::make_unique<RobotClientTransport>(std::move(transport_config));
    transport_->set_latest_refresher(
        [this](Message message) { return refresh_latest(std::move(message)); });
}

ClientCore::~ClientCore() {
    (void)close(std::chrono::hours(24));
}

SessionIdentity ClientCore::connect() {
    std::lock_guard lifecycle(lifecycle_);
    raise_if_failed();
    if (transport_->session())
        throw std::logic_error("robot client can connect only once");
    const auto deadline = std::chrono::steady_clock::now() + config_.connect_timeout;
    auto session = transport_->connect(config_.client_instance_nonce);
    try {
        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now());
        if (remaining <= std::chrono::milliseconds::zero())
            throw std::runtime_error("Gatekeeper clock-probe handshake timed out");
        transport_->wait_until_ready(remaining);
        const auto generation = transport_->clock_mapping_generation();
        if (!generation)
            throw std::logic_error("ready session has no clock mapping");
        // Announce every stream so the server sees ready feedback before the first request.
        for (const auto &contract : config_.streams) {
            const auto &stream = contract.control_stream_id;
            std::lock_guard lock(delivery_mutex_);
            const auto revision = next_revision_locked(stream);
            const auto snapshot = delivery_.feedback(stream, now(), revision, *generation);
            (void)transport_->publish_latest(
                stream, make_playback_feedback(session, stream, *generation, revision,
                                               snapshot.coverage, snapshot.rtc_report));
        }
        outcome_thread_ = std::thread([this] { consume_outcomes(); });
    } catch (...) {
        (void)transport_->close(std::chrono::seconds(1));
        throw;
    }
    return session;
}

std::vector<ControlStreamContract> ClientCore::contracts() const {
    return transport_->welcome_contracts();
}

std::uint64_t ClientCore::send(std::string_view stream_id, Object payload, std::int64_t capture_ns,
                               bool pack_openpi, const ClientContract &contract) {
    raise_if_failed();
    contract.validate();
    const auto session = transport_->session();
    const auto generation = transport_->clock_mapping_generation();
    if (!transport_->ready() || !session || !generation)
        throw std::runtime_error("robot client clock handshake is not ready");
    const std::string stream(stream_id);
    if (!models_.contains(stream))
        throw std::out_of_range("unknown control stream");
    if (capture_ns < 0)
        throw std::invalid_argument("capture timestamp must be nonnegative");
    if (pack_openpi)
        payload = vllm_omni::pack_shared_observation(std::move(payload));
    std::lock_guard delivery(delivery_mutex_);
    auto &next = observation_sequences_.at(stream);
    if (next > static_cast<std::uint64_t>(INT64_MAX))
        throw std::overflow_error("observation sequence exhausted");
    // The server ends the session on a capture time that does not increase.
    auto &last_capture_ns = last_capture_ns_.at(stream);
    if (last_capture_ns && capture_ns <= *last_capture_ns)
        throw std::invalid_argument(
            "capture timestamp must be later than the stream's previous observation");
    const auto sequence = next;
    const auto revision = next_revision_locked(stream);
    const auto snapshot = delivery_.feedback(stream, now(), revision, *generation);
    auto message =
        make_observation({*session, stream, sequence}, capture_ns, *generation, revision,
                         snapshot.coverage, snapshot.rtc_report, std::move(payload), contract);
    // A full queue throws here, leaving the sequence and capture time available to retry.
    const auto publication = transport_->publish_latest(stream, std::move(message));
    ++next;
    last_capture_ns = capture_ns;
    std::lock_guard lock(mutex_);
    auto &counters = streams_.at(stream).counters;
    ++counters.sent;
    if (publication == Publication::replaced_observation)
        ++counters.replaced;
    return sequence;
}

bool ClientCore::publish_feedback(std::string_view stream_id) {
    raise_if_failed();
    const auto session = transport_->session();
    const auto generation = transport_->clock_mapping_generation();
    if (!transport_->ready() || !session || !generation)
        throw std::runtime_error("robot client clock handshake is not ready");
    const std::string stream(stream_id);
    if (!models_.contains(stream))
        throw std::out_of_range("unknown control stream");
    std::lock_guard lock(delivery_mutex_);
    const auto revision = next_revision_locked(stream);
    const auto snapshot = delivery_.feedback(stream, now(), revision, *generation);
    return transport_->publish_latest(stream, make_playback_feedback(*session, stream, *generation,
                                                                     revision, snapshot.coverage,
                                                                     snapshot.rtc_report)) ==
           Publication::queued;
}

void ClientCore::with_delivery_lock(const std::function<void(std::int64_t)> &action) {
    std::lock_guard lock(delivery_mutex_);
    action(now());
}

std::optional<InferenceAnswer> ClientCore::take(std::string_view stream_id,
                                                std::uint64_t first_sequence,
                                                std::chrono::steady_clock::time_point until) {
    std::unique_lock lock(mutex_);
    const auto found = streams_.find(stream_id);
    if (found == streams_.end())
        throw std::out_of_range("unknown control stream");
    auto &unread = found->second.unread;
    const auto ready = [&] {
        if (unread && unread->observation_sequence < first_sequence)
            unread.reset();
        return unread || !failure_.empty() || stop_worker_;
    };
    if (!changed_.wait_until(lock, until, ready))
        return std::nullopt;
    if (unread)
        return std::exchange(unread, std::nullopt);
    if (!failure_.empty())
        throw std::runtime_error(failure_);
    return std::nullopt;
}

std::map<std::string, StreamCounters, std::less<>> ClientCore::counters() const {
    std::lock_guard lock(mutex_);
    std::map<std::string, StreamCounters, std::less<>> result;
    for (const auto &[id, stream] : streams_)
        result.emplace(id, stream.counters);
    return result;
}

std::string ClientCore::failure() const {
    std::lock_guard lock(mutex_);
    return failure_;
}

void ClientCore::raise_if_failed() const {
    std::lock_guard lock(mutex_);
    if (!failure_.empty())
        throw std::runtime_error(failure_);
}

bool ClientCore::close(std::chrono::milliseconds timeout) {
    if (timeout.count() < 0)
        throw std::invalid_argument("close timeout cannot be negative");
    const auto deadline = deadline_after(timeout);
    std::unique_lock lifecycle(lifecycle_, std::defer_lock);
    if (!lifecycle.try_lock_until(deadline))
        return false;
    {
        std::lock_guard lock(mutex_);
        stop_worker_ = true;
        changed_.notify_all();
    }
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now());
    const bool transport_closed =
        transport_->close(std::max(std::chrono::milliseconds::zero(), remaining));
    if (outcome_thread_.joinable()) {
        std::unique_lock lock(mutex_);
        if (!changed_.wait_until(lock, deadline, [&] { return worker_done_; }))
            return false;
        lock.unlock();
        outcome_thread_.join();
    }
    return transport_closed;
}

std::int64_t ClientCore::next_revision_locked(const std::string &stream) {
    auto &revision = feedback_revisions_.at(stream);
    if (revision == INT64_MAX)
        throw std::overflow_error("playback feedback revision exhausted");
    return ++revision;
}

Message ClientCore::refresh_latest(Message message) {
    auto body = std::move(message.body);
    const std::string stream =
        message.kind == Kind::observation
            ? std::string(require_string(
                  require_field(require_object(require_field(body, "identity"), "identity"),
                                "control_stream_id"),
                  "identity.control_stream_id"))
            : std::string(
                  require_string(require_field(body, "control_stream_id"), "control_stream_id"));
    const auto session = transport_->session();
    const auto generation = transport_->clock_mapping_generation();
    if (!models_.contains(stream) || !session || !generation)
        throw std::runtime_error("stale robot client message has no active stream");
    std::lock_guard lock(delivery_mutex_);
    const auto revision = next_revision_locked(stream);
    const auto snapshot = delivery_.feedback(stream, now(), revision, *generation);
    if (message.kind == Kind::observation) {
        const auto identity = observation_identity_from_value(body.at("identity"));
        const auto capture_ns = require_engine_int64(body.at("capture_ns"), "capture_ns");
        auto observation = std::move(std::get<Object>(body.at("observation").data));
        const auto client = body.find("client_contract");
        return make_observation(identity, capture_ns, *generation, revision, snapshot.coverage,
                                snapshot.rtc_report, std::move(observation),
                                client == body.end() ? ClientContract{}
                                                     : client_contract_from_value(client->second));
    }
    return make_playback_feedback(*session, stream, *generation, revision, snapshot.coverage,
                                  snapshot.rtc_report);
}

void ClientCore::store(InferenceAnswer answer) {
    std::lock_guard lock(mutex_);
    auto &stream = streams_.at(answer.control_stream_id);
    switch (answer.status) {
    case InferenceAnswer::Status::completed:
        ++stream.counters.completed;
        break;
    case InferenceAnswer::Status::rejected:
        ++stream.counters.rejected;
        break;
    case InferenceAnswer::Status::failed:
        ++stream.counters.failed;
        break;
    }
    stream.counters.last_answer_ns = answer.received_ns;
    if (keep_answers_ &&
        (!stream.unread || stream.unread->observation_sequence <= answer.observation_sequence))
        stream.unread = std::move(answer);
    changed_.notify_all();
}

void ClientCore::consume_outcomes() {
    try {
        const auto session = transport_->session();
        const auto generation = transport_->clock_mapping_generation();
        if (!session || !generation)
            throw std::logic_error("outcome worker requires a ready session");
        for (;;) {
            {
                std::lock_guard lock(mutex_);
                if (stop_worker_)
                    break;
            }
            auto message = transport_->next_message(std::chrono::milliseconds(20));
            if (!message)
                continue;
            auto outcome = parse_outcome(*message);
            if (outcome.session != *session)
                throw std::invalid_argument("outcome belongs to another robot session");
            const auto &stream = outcome.observation.control_stream_id;
            if (!models_.contains(stream))
                throw std::invalid_argument("outcome names an unauthorized stream");
            InferenceAnswer answer;
            answer.control_stream_id = stream;
            answer.observation_sequence = outcome.observation.observation_sequence;
            answer.request_id = outcome.request.request_id;
            answer.capture_ns = outcome.source_observed_ns;
            answer.contract = outcome.client_contract;
            answer.dispatched_ns = outcome.dispatched_ns;
            answer.backend_completed_ns = outcome.backend_completed_ns;
            if (outcome.status != "completed") {
                answer.status = InferenceAnswer::Status::failed;
                answer.reason = outcome.reason;
                answer.received_ns = now();
                store(std::move(answer));
                continue;
            }
            if (!outcome.delivery)
                throw std::invalid_argument("completed outcome lacks delivery");
            const auto *encoded =
                std::get_if<ModelBytes>(&require_field(message->body, "action_chunk").data);
            if (!encoded)
                throw std::invalid_argument("outcome differs from the negotiated payload format");
            auto actions =
                decode_application_actions(encoded->data, models_.at(stream),
                                           outcome.request.request_id, config_.action_decoder);
            std::int64_t revision{};
            auto delivered = [&] {
                std::lock_guard lock(delivery_mutex_);
                revision = next_revision_locked(stream);
                answer.received_ns = now();
                return delivery_.deliver(stream, actions, outcome, answer.received_ns, revision,
                                         *generation);
            }();
            const bool accepted = delivered.enqueue.accepted_actions > 0;
            const auto reason = delivered.feedback.coverage.last_chunk_reason;
            InstallationAck acknowledgement{
                *session,
                0,
                outcome.request,
                outcome.observation,
                *outcome.delivery,
                accepted ? InstallationDisposition::installed : InstallationDisposition::rejected,
                accepted ? std::nullopt
                         : std::optional<std::string>{reason.value_or("playback_rejected_chunk")},
                delivered.enqueue.accepted_actions,
                delivered.enqueue.enqueued_ns,
                revision,
                *generation,
                std::move(delivered.feedback.coverage),
                std::move(delivered.feedback.rtc_report)};
            transport_->remember_ack(*message, make_installation_ack(acknowledgement));
            answer.status =
                accepted ? InferenceAnswer::Status::completed : InferenceAnswer::Status::rejected;
            answer.reason = std::move(acknowledgement.rejection_reason);
            answer.actions = std::move(actions);
            store(std::move(answer));
        }
    } catch (const std::exception &exception) {
        bool close_transport = false;
        {
            std::lock_guard lock(mutex_);
            if (!stop_worker_) {
                failure_ = exception.what();
                stop_worker_ = true;
                close_transport = true;
            }
            changed_.notify_all();
        }
        if (close_transport)
            (void)transport_->close(std::chrono::seconds(1));
    }
    std::lock_guard lock(mutex_);
    worker_done_ = true;
    changed_.notify_all();
}

} // namespace gatekeeper::robot_client::detail
