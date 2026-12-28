/** @file client_transport.h
 * @brief Robot client client transport implementation.
 */

#pragma once

#include "gatekeeper/robot_protocol/codec.h"
#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/identities.h"
#include "gatekeeper/robot_protocol/model_payload.h"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace gatekeeper::robot_client {

/// @brief What happened to a published observation or feedback message.
enum class Publication {
    queued,              ///< The message has its own place in the stream's queue.
    coalesced,           ///< It joined or replaced a message without losing an observation.
    replaced_observation ///< It replaced an observation that was never sent.
};

/// @brief Private transport settings copied into one client connection.
struct ClientTransportConfig {
    /// WebSocket endpoint used to connect to Gatekeeper.
    std::string url;
    /// Optional HTTP Authorization header sent during the WebSocket upgrade.
    std::string authorization;
    /// Robot identity presented in the client hello.
    std::string robot_id;
    /// Authorized control-stream IDs advertised in the client hello.
    std::vector<std::string> expected_control_stream_ids;
    /// Playback contracts expected in the server welcome.
    std::vector<robot_protocol::ControlStreamContract> expected_playback_contracts;
    /// Number of clock probes required before the client reports ready.
    std::size_t clock_probe_count{};
    /// Maximum queued priority messages awaiting transmission.
    std::size_t max_pending_control_messages{128};
    /// Maximum queued terminal outcomes awaiting consumption.
    std::size_t max_terminal_messages{128};
    /// Optional connection-local storage prepared during session setup and
    /// transferred to the first observation frame. Zero keeps normal allocation.
    std::size_t first_observation_encode_reserve_bytes{};
    /// Ordered unsent observations kept per stream; zero keeps only the latest.
    std::size_t unsent_observation_capacity{};
    /// Deadline for DNS, TCP, WebSocket, hello, and welcome setup.
    std::chrono::milliseconds connect_timeout{5'000};
    /// Time allowed to stop and join the I/O worker during close.
    std::chrono::milliseconds close_timeout{1'000};
    /// Clock callback used to timestamp protocol messages, defaulting to host monotonic time.
    std::function<std::int64_t()> clock_ns;
};

/// Owns one robot-side WebSocket and its bounded reader/writer lifecycle.
/// Calls that enqueue messages do not wait for network I/O. Frames and message
/// sequences are owned by the transport after enqueue.
class RobotClientTransport {
  public:
    /// @brief Construct bounded queues and connection lifecycle state.
    explicit RobotClientTransport(ClientTransportConfig config);
    /// @brief Stop and join owned I/O work.
    ~RobotClientTransport();
    RobotClientTransport(const RobotClientTransport &) = delete;
    RobotClientTransport &operator=(const RobotClientTransport &) = delete;

    /// Open the socket and exchange client hello/server welcome before starting
    /// the reader. The same roster and playback contracts validate the reply.
    /// @brief Open the socket, negotiate the roster, and start the reader.
    robot_protocol::SessionIdentity connect(const std::string &client_instance_nonce);
    /// @brief Wait until handshake and clock qualification complete.
    /// @throws std::runtime_error on timeout or connection failure.
    void wait_until_ready(std::chrono::milliseconds timeout);
    /// @brief Return whether connection setup has completed.
    bool ready() const;
    /// @brief Return the active session, absent before connect succeeds.
    std::optional<robot_protocol::SessionIdentity> session() const;
    /// @brief Return the active clock generation, absent before qualification.
    std::optional<std::int64_t> clock_mapping_generation() const;
    /// @brief Return the welcome's stream contracts, empty before connect succeeds.
    /// @details Each client contract is effective: the client's declared limits with
    /// the server's defaults filling any it left out.
    std::vector<robot_protocol::ControlStreamContract> welcome_contracts() const;

    /// @brief Queue or coalesce an observation or feedback message for one stream.
    /// @throws UnsentQueueFull if the ordered queue is full; the message is not kept.
    [[nodiscard]] Publication publish_latest(std::string stream_id,
                                             robot_protocol::wire::Message message);
    /// @brief Set callback that refreshes session and feedback before queued send.
    void set_latest_refresher(
        std::function<robot_protocol::wire::Message(robot_protocol::wire::Message)> refresher);
    /// Control messages such as probe replies and installation ACKs have priority.
    /// @brief Queue a priority message such as a probe reply or installation ACK.
    void enqueue_control(robot_protocol::wire::Message message);
    /// Retain the exact ACK bytes for duplicate outcomes until replaced by a
    /// newer matching outcome for the same stream and delivery identity.
    /// @brief Retain exact ACK bytes for a matching duplicate outcome.
    void remember_ack(const robot_protocol::wire::Message &outcome,
                      const robot_protocol::wire::Message &acknowledgement);
    /// Remove one received message. Timeout or a drained close returns
    /// nullopt. A transport failure throws.
    [[nodiscard]] std::optional<robot_protocol::wire::Message>
    /// @brief Remove one received message, waiting up to timeout.
    /// @return Empty on timeout or a drained close.
    /// @throws std::runtime_error if the reader records transport failure.
    next_message(std::chrono::milliseconds timeout);

    /// Close is retryable. A false return keeps the I/O thread owned so callers
    /// may retry; destruction joins it unconditionally.
    /// @brief Stop and join I/O work; false retains ownership for retry.
    [[nodiscard]] bool close(std::chrono::milliseconds timeout);

  private:
    struct Impl;
    /// Shared implementation so outstanding asynchronous callbacks retain transport state.
    std::shared_ptr<Impl> impl_;
};

} // namespace gatekeeper::robot_client
