/** @file playback_client.h
 * @brief Robot client that owns playback: action queues, tick pulls and the control loop.
 */

#pragma once

#include "gatekeeper/robot_client/answers.h"
#include "gatekeeper/robot_client/connection.h"
#include "gatekeeper/robot_client/playback.h"
#include "gatekeeper/robot_client/prepared_observation.h"
#include "gatekeeper/robot_protocol/contracts.h"

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace gatekeeper::robot_client {

/// @brief Why a scheduled tick produced no action row.
enum class PullMiss {
    none,                 ///< The tick returned a row.
    awaiting_first_chunk, ///< No chunk has been installed on the stream yet.
    queue_empty,          ///< The installed rows ran out before a replacement arrived.
    freshness_contract,   ///< The active or replacement chunk was older than max_action_age_ns.
    timing_contract,      ///< The replacement chunk arrived after max_observation_to_install_ns.
    chunk_rejected,       ///< The replacement chunk was rejected for another reason.
    late_tick,            ///< The control loop reached the tick after its window or its own end.
    skipped,              ///< The application skipped the tick.
};

/// @brief Return the stable snake_case name of a miss reason.
[[nodiscard]] const char *to_string(PullMiss miss) noexcept;

/// @brief One consumed tick with the reason it missed, if it did.
struct ControlPull {
    /// Stream the tick belongs to.
    std::string control_stream_id;
    /// Scheduled tick sequence.
    std::int64_t tick{};
    /// Robot-monotonic deadline of the tick.
    std::int64_t scheduled_ns{};
    /// Queue result, including the row when one was available.
    ActionPull pull;
    /// Why no row was returned; `none` when one was.
    PullMiss miss{PullMiss::none};
    /// Rejection reason behind a `timing_contract` or `chunk_rejected` miss.
    std::optional<std::string> miss_detail;
};

/// @brief Tick outcomes accumulated for one stream.
struct PullCounters {
    /// Compare counts structurally.
    friend bool operator==(const PullCounters &, const PullCounters &) = default;
    std::uint64_t available{};            ///< Ticks that returned a row.
    std::uint64_t awaiting_first_chunk{}; ///< @copydoc PullMiss::awaiting_first_chunk
    std::uint64_t queue_empty{};          ///< @copydoc PullMiss::queue_empty
    std::uint64_t freshness_contract{};   ///< @copydoc PullMiss::freshness_contract
    std::uint64_t timing_contract{};      ///< @copydoc PullMiss::timing_contract
    std::uint64_t chunk_rejected{};       ///< @copydoc PullMiss::chunk_rejected
    std::uint64_t late_tick{};            ///< @copydoc PullMiss::late_tick
    std::uint64_t skipped{};              ///< @copydoc PullMiss::skipped
};

/// @brief Connection options plus an optional per-tick observer.
struct PlaybackClientConfig {
    /// Connection, roster, decoder and clock options. Guided RTC streams are allowed.
    ConnectionConfig connection;
    /// Optional hook called with every consumed tick, outside SDK locks. Use it to
    /// log misses; it must not call back into the client.
    std::function<void(const ControlPull &)> on_pull;
};

/// @brief Observation, answer, contract and tick counters for a PlaybackClient.
struct PlaybackClientSnapshot {
    /// Observations sent and answers received per stream.
    std::map<std::string, StreamCounters, std::less<>> streams;
    /// Client-contract drops per stream.
    std::map<std::string, ContractCounters> contracts;
    /// Tick outcomes per stream.
    std::map<std::string, PullCounters> pulls;
    /// First terminal client failure, empty while healthy.
    std::string failure;
};

/// @brief When one stream publishes observations inside PlaybackClient::run().
struct ObservationSchedule {
    /// Stream the observations are published on.
    std::string control_stream_id;
    /// Nonnegative robot-monotonic time of the first publication.
    std::int64_t first_publish_ns{};
    /// Positive spacing between publications.
    std::int64_t period_ns{};
    /// How long before each publication `prepare` runs; zero prepares at publish time.
    std::int64_t prepare_lead_ns{};
    /// Build observation `index`, due at `publish_ns`. Absent skips that slot. `index`
    /// jumps over slots the loop missed.
    std::function<std::optional<PreparedObservation>(std::uint64_t index, std::int64_t publish_ns)>
        prepare;
};

/// @brief One run of the control loop.
struct ControlLoop {
    /// Robot-monotonic end of the loop; no tick or publication at or after it.
    std::int64_t end_ns{};
    /// Observation publishers; streams without one still have their ticks consumed.
    std::vector<ObservationSchedule> observations;
    /// Called with every consumed tick of every stream, after `on_pull`.
    std::function<void(const ControlPull &)> actuate;
    /// Optional cancellation check, polled at least every few milliseconds.
    std::function<bool()> keep_running;
};

/// @brief What one PlaybackClient::run() call did.
struct ControlLoopReport {
    std::uint64_t published{}; ///< Observations sent.
    /// Observation slots due during the run that it was too far behind to publish, or that
    /// found unsent_observation_capacity observations already waiting.
    /// Slots due before the call, cancelled ones and those `prepare` declined do not count.
    std::uint64_t missed_observations{};
    std::uint64_t ticks{}; ///< Ticks consumed across all streams.
    bool cancelled{};      ///< keep_running returned false before end_ns.
};

/// @brief Robot client that owns playback for each stream.
/// @details Completed chunks are installed into one AlignedActionQueue per stream and
/// acknowledged to the server. The application, or run(), consumes each tick exactly
/// once with pull_action() or skip_tick(). Every consumed tick that returns no row
/// carries a PullMiss reason, counted per stream and passed to the `on_pull` hook.
///
/// When the client fails, for example because the connection drops, installed rows stay
/// playable within their freshness limit. Sending throws at once; a stream's pulls and
/// skips throw only when it has no such rows left. snapshot() reports the failure
/// meanwhile.
///
/// Thread-safe. Pulls serialize with installation.
class PlaybackClient {
  public:
    /// @brief Validate configuration and construct the session and playback queues.
    /// @throws std::invalid_argument for invalid options or contracts.
    explicit PlaybackClient(PlaybackClientConfig config);
    ~PlaybackClient();
    PlaybackClient(const PlaybackClient &) = delete;
    PlaybackClient &operator=(const PlaybackClient &) = delete;

    /// @brief Establish one session, qualify the clock and announce every stream.
    /// @throws std::runtime_error on timeout, transport failure, or peer rejection.
    robot_protocol::SessionIdentity connect();
    /// @brief Return the welcome's effective stream contracts; empty before connect.
    [[nodiscard]] std::vector<robot_protocol::ControlStreamContract> contracts() const;

    /// @brief Send a prepared observation, optionally overriding the stream's limits.
    /// @details Does not wait; the answer goes to the stream's playback queue. An
    /// observation still unsent on the stream is replaced, unless
    /// ConnectionConfig::unsent_observation_capacity keeps them in order.
    /// @return The observation's sequence on the stream.
    /// @throws std::invalid_argument when its capture time is not later than that of the
    /// stream's previous observation; nothing is sent and the client stays usable.
    /// @throws UnsentQueueFull when the stream already holds that capacity unsent; the
    /// same observation can be sent again.
    std::uint64_t send(std::string_view stream_id, const PreparedObservation &observation,
                       const robot_protocol::ClientContract &contract = {});
    /// @brief Send structured observation fields with their capture time.
    std::uint64_t send(std::string_view stream_id, robot_protocol::wire::Object observation,
                       std::int64_t capture_ns,
                       const robot_protocol::ClientContract &contract = {});
    /// @brief Queue the stream's current playback feedback.
    /// @return False when the update coalesced with an unsent message.
    bool publish_feedback(std::string_view stream_id);

    /// @brief Consume a scheduled tick now and return its row or miss reason.
    /// @throws std::runtime_error when the client has failed and the stream has no rows left
    /// to play; the tick is not consumed.
    [[nodiscard]] ControlPull pull_action(std::string_view stream_id, std::int64_t tick);
    /// @brief Consume a scheduled tick without returning a row.
    /// @throws std::runtime_error as pull_action() does.
    [[nodiscard]] ControlPull skip_tick(std::string_view stream_id, std::int64_t tick,
                                        std::int64_t at_ns);

    /// @brief Publish observations and consume every stream's ticks until `end_ns`.
    /// @details Single-threaded: callbacks run on the calling thread. A tick reached
    /// after the next tick's deadline is skipped as `late_tick`, and so is a tick due
    /// before `end_ns` that the loop reaches only after it. Ticks start after the
    /// last one already consumed, and no earlier than the first deadline at or after
    /// the call. When the loop falls behind, or starts after `first_publish_ns`, it
    /// skips to the latest observation slot already due. A slot published by an earlier
    /// run() is not repeated. Sleeps between events.
    /// @throws std::runtime_error when the client fails, after playing the rows every
    /// stream has left, up to `end_ns`; std::invalid_argument for an invalid loop.
    ControlLoopReport run(const ControlLoop &loop);

    /// @brief Stop and join work within timeout; false permits a later retry.
    [[nodiscard]] bool close(std::chrono::milliseconds timeout);
    /// @brief Return every counter and the failure state.
    [[nodiscard]] PlaybackClientSnapshot snapshot() const;

  private:
    /// Pull a tick, or skip it at `skip_at_ns`; count, classify and report it.
    ControlPull consume(std::string_view stream_id, std::int64_t tick,
                        std::optional<std::int64_t> skip_at_ns, bool requested_skip);
    struct Impl;
    /// Client core, queues and counters.
    std::unique_ptr<Impl> impl_;
};

} // namespace gatekeeper::robot_client
