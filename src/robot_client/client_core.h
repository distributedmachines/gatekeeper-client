/** @file client_core.h
 * @brief Private core shared by InferenceClient and PlaybackClient.
 */

#pragma once

#include "gatekeeper/robot_client/answers.h"
#include "gatekeeper/robot_client/connection.h"
#include "gatekeeper/robot_protocol/codec.h"
#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/identities.h"

#include "client_transport.h"
#include "stream_delivery.h"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace gatekeeper::robot_client::detail {

/// @brief One robot session's connection, publication, answers and acknowledgements.
/// @details The part both robot clients share. Owns the transport, clock
/// qualification, per-stream observation sequences and feedback revisions, and the
/// worker that receives each answer, hands it to the delivery and acknowledges the
/// result to the server. What "installed" means is the delivery's decision.
///
/// The core does not record what it sent. An answer carries its observation's
/// identity, capture time and limits, which is all the delivery needs.
///
/// Thread-safe. Lock order: lifecycle, then delivery, then state.
class ClientCore {
  public:
    /// @brief Validate options and construct the transport.
    /// @param config Connection, roster, decoder and clock options.
    /// @param delivery Decides installation and coverage; must outlive the core.
    /// @param keep_answers Whether each stream keeps its newest answer for take().
    /// @throws std::invalid_argument for invalid options or stream contracts.
    ClientCore(ConnectionConfig config, StreamDelivery &delivery, bool keep_answers);
    /// @brief Close the session and join its worker.
    ~ClientCore();
    ClientCore(const ClientCore &) = delete;
    ClientCore &operator=(const ClientCore &) = delete;
    ClientCore(ClientCore &&) = delete;
    ClientCore &operator=(ClientCore &&) = delete;

    /// @brief Establish one session, qualify the clock and announce every stream.
    /// @throws std::runtime_error on timeout, transport failure, or peer rejection.
    robot_protocol::SessionIdentity connect();
    /// @brief Return the welcome's effective stream contracts; empty before connect.
    [[nodiscard]] std::vector<robot_protocol::ControlStreamContract> contracts() const;
    /// @brief Return the validated options, streams sorted by ID.
    [[nodiscard]] const ConnectionConfig &config() const noexcept { return config_; }
    /// @brief Read the configured robot-monotonic clock.
    [[nodiscard]] std::int64_t now() const { return config_.clock_ns(); }

    /// @brief Publish one observation with the delivery's current feedback.
    /// @param stream_id Negotiated control-stream ID.
    /// @param payload Observation fields, structured or already prepared.
    /// @param capture_ns Robot-monotonic capture time; must be nonnegative and later than the stream's last.
    /// @param pack_openpi Whether `payload` holds structured fields still to be packed.
    /// @param contract Override of the stream's limits for this observation.
    /// @return The observation's sequence on the stream.
    std::uint64_t send(std::string_view stream_id, robot_protocol::wire::Object payload,
                       std::int64_t capture_ns, bool pack_openpi,
                       const robot_protocol::ClientContract &contract);
    /// @brief Queue the delivery's current feedback for one stream.
    /// @return False when the update coalesced with an unsent message.
    bool publish_feedback(std::string_view stream_id);
    /// @brief Run `action` with the robot clock sampled under the delivery lock.
    /// @details The same lock serializes installation, so an action can never
    /// observe a time before an installation that won the lock.
    /// Also runs after a failure, so installed rows can still be played.
    void with_delivery_lock(const std::function<void(std::int64_t now_ns)> &action);

    /// @brief Take the stream's unread answer to `first_sequence` or newer.
    /// @details Discards an older unread answer. Waits until `until` for one to arrive.
    /// @return Empty when none arrived in time or the core was closed.
    /// @throws std::out_of_range for an unknown stream.
    /// @throws std::runtime_error when the core has failed and nothing is unread.
    [[nodiscard]] std::optional<InferenceAnswer> take(std::string_view stream_id,
                                                      std::uint64_t first_sequence,
                                                      std::chrono::steady_clock::time_point until);
    /// @brief Return each stream's counters.
    [[nodiscard]] std::map<std::string, StreamCounters, std::less<>> counters() const;
    /// @brief Return the first terminal failure, empty while healthy.
    [[nodiscard]] std::string failure() const;
    /// @brief Throw the recorded worker failure, if any.
    void raise_if_failed() const;

    /// @brief Stop and join work within timeout; false permits a later retry.
    [[nodiscard]] bool close(std::chrono::milliseconds timeout);

  private:
    /// Advance one stream's feedback revision; the delivery lock must be held.
    std::int64_t next_revision_locked(const std::string &stream);
    /// Rebuild a queued message with current feedback before it is written.
    robot_protocol::wire::Message refresh_latest(robot_protocol::wire::Message message);
    /// Count an answer and, when answers are kept, leave it for take().
    void store(InferenceAnswer answer);
    /// Receive answers, deliver and acknowledge them.
    void consume_outcomes();

    /// One stream's unread answer and counters.
    struct Stream {
        std::optional<InferenceAnswer> unread; ///< Answer to the newest answered observation.
        StreamCounters counters;               ///< Totals reported by counters().
    };

    /// Immutable options plus stream roster and clock callback.
    ConnectionConfig config_;
    /// What "installed" means for each stream and what coverage the server sees.
    StreamDelivery &delivery_;
    /// Whether each stream keeps its newest answer for take().
    const bool keep_answers_;
    /// Owns the negotiated robot-side WebSocket connection.
    std::unique_ptr<RobotClientTransport> transport_;
    /// Model contract per stream for decoding answers.
    std::map<std::string, robot_protocol::ModelContract, std::less<>> models_;
    /// Next observation sequence per stream; guarded by the delivery lock.
    std::map<std::string, std::uint64_t, std::less<>> observation_sequences_;
    /// Capture time of the last observation sent per stream; guarded by the delivery lock.
    std::map<std::string, std::optional<std::int64_t>, std::less<>> last_capture_ns_;
    /// Last feedback revision per stream; guarded by the delivery lock.
    std::map<std::string, std::int64_t, std::less<>> feedback_revisions_;
    /// Serializes connect and close.
    std::timed_mutex lifecycle_;
    /// The delivery lock: serializes sequences, revisions and delivery calls.
    std::mutex delivery_mutex_;
    /// The state lock: protects streams, the failure and worker state.
    mutable std::mutex mutex_;
    /// Wakes take() and close() when an answer arrives or worker state changes.
    std::condition_variable changed_;
    /// Unread answers and counters; the set of streams is fixed at construction.
    std::map<std::string, Stream, std::less<>> streams_;
    /// First terminal failure, empty while healthy.
    std::string failure_;
    /// Worker that receives and acknowledges answers.
    std::thread outcome_thread_;
    /// Requests the worker to stop.
    bool stop_worker_{};
    /// The worker has exited.
    bool worker_done_{};
};

} // namespace gatekeeper::robot_client::detail
