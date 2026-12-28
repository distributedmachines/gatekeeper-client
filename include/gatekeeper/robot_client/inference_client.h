/** @file inference_client.h
 * @brief Robot client that sends observations and hands back action chunks.
 */

#pragma once

#include "gatekeeper/robot_client/answers.h"
#include "gatekeeper/robot_client/connection.h"
#include "gatekeeper/robot_client/prepared_observation.h"
#include "gatekeeper/robot_protocol/codec.h"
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

/// @brief Per-stream counters and terminal failure state for an InferenceClient.
struct InferenceClientSnapshot {
    /// Counters for every configured stream.
    std::map<std::string, StreamCounters, std::less<>> streams;
    /// First terminal client failure, empty while healthy.
    std::string failure;
};

/// @brief Robot client that sends observations and hands back the answers.
/// @details The client owns the WebSocket session and clock qualification. It does
/// not own playback: each answer goes to the application, which decides when to
/// act on it. The SDK acknowledges every answer to the server on receipt and reports
/// no queued playback, so the server treats each stream as wanting actions now.
///
/// send() never waits and the client keeps no record of what it sent. An answer
/// names its observation and carries that observation's capture time and limits, so
/// it is judged on its own: one that arrives after the timing limit, or already older
/// than the freshness limit, is `rejected` with the actions attached for inspection.
///
/// Each stream holds one unread answer. An answer to a newer observation replaces it,
/// as the server normally does with waiting observations too. The server may
/// drop an observation without telling the robot, so silence is normal: bound every
/// wait, and use `last_answer_ns` to notice a server that has gone quiet.
///
/// Capture times must strictly increase on each stream. To try again after a timeout,
/// send a new observation; threads that share a stream must send in capture order.
///
/// Thread-safe. Each stream should have one reader at a time, because receive() and
/// infer() take the answer they return.
class InferenceClient {
  public:
    /// @brief Validate configuration and construct client-owned session state.
    /// @throws std::invalid_argument for invalid options or guided contracts.
    explicit InferenceClient(ConnectionConfig config);
    ~InferenceClient();
    InferenceClient(const InferenceClient &) = delete;
    InferenceClient &operator=(const InferenceClient &) = delete;

    /// @brief Establish one session, qualify the clock and announce every stream.
    /// @throws std::runtime_error on timeout, transport failure, or peer rejection.
    robot_protocol::SessionIdentity connect();
    /// @brief Return the welcome's effective stream contracts; empty before connect.
    [[nodiscard]] std::vector<robot_protocol::ControlStreamContract> contracts() const;

    /// @brief Send a prepared observation without waiting for its answer.
    /// @details An observation still unsent on the stream is replaced, unless
    /// ConnectionConfig::unsent_observation_capacity keeps them in order.
    /// @param contract Optional override of the stream's limits for this observation.
    /// @return The observation's sequence on the stream, which its answer repeats.
    /// @throws std::invalid_argument when its capture time is not later than that of the
    /// stream's previous observation; nothing is sent and the client stays usable.
    /// @throws UnsentQueueFull when the stream already holds that capacity unsent; the
    /// same observation can be sent again.
    std::uint64_t send(std::string_view stream_id, const PreparedObservation &observation,
                       const robot_protocol::ClientContract &contract = {});
    /// @brief Send structured observation fields without waiting for the answer.
    std::uint64_t send(std::string_view stream_id, robot_protocol::wire::Object observation,
                       std::int64_t capture_ns,
                       const robot_protocol::ClientContract &contract = {});
    /// @brief Take the stream's unread answer, waiting up to timeout for one.
    /// @return Empty when no answer arrived in time or the client was closed.
    /// @throws std::out_of_range for an unknown stream.
    /// @throws std::runtime_error when the client has failed and nothing is unread.
    [[nodiscard]] std::optional<InferenceAnswer> receive(std::string_view stream_id,
                                                         std::chrono::milliseconds timeout);
    /// @brief Send an observation and wait up to timeout for its answer.
    /// @details Discards answers to older observations, so a late answer to an earlier
    /// call is never returned for this one.
    /// @return The answer to this observation, or to a newer one sent meanwhile. Empty
    /// when none arrived in time; a later receive() may still return it.
    /// @throws std::invalid_argument as send() does, so a retry needs a new observation.
    [[nodiscard]] std::optional<InferenceAnswer>
    infer(std::string_view stream_id, const PreparedObservation &observation,
          std::chrono::milliseconds timeout, const robot_protocol::ClientContract &contract = {});

    /// @brief Stop and join work within timeout; false permits a later retry.
    [[nodiscard]] bool close(std::chrono::milliseconds timeout);
    /// @brief Return per-stream counters and failure state.
    [[nodiscard]] InferenceClientSnapshot snapshot() const;

  private:
    struct Impl;
    /// Client core and the delivery that hands rows to the application.
    std::unique_ptr<Impl> impl_;
};

} // namespace gatekeeper::robot_client
