/** @file connection.h
 * @brief Connection options shared by both robot clients.
 */

#pragma once

#include "gatekeeper/robot_client/playback_actions.h"
#include "gatekeeper/robot_protocol/clock.h"
#include "gatekeeper/robot_protocol/contracts.h"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace gatekeeper::robot_client {

/// @brief Thrown by send() when a stream already holds unsent_observation_capacity
/// unsent observations. Nothing was queued and the capture time can be sent again.
class UnsentQueueFull : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

/// @brief Connection, roster, decoder and clock options for either robot client.
struct ConnectionConfig {
    /// WebSocket endpoint.
    std::string url;
    /// Bearer credential sent during handshake.
    std::string authorization;
    /// Authenticated robot identity.
    std::string robot_id;
    /// Ordered roster of control streams. Each playback contract must repeat the
    /// server's registration; each client contract declares the stream's limits.
    /// Guided RTC streams need a PlaybackClient; an InferenceClient rejects them.
    std::vector<robot_protocol::ControlStreamContract> streams;
    /// Application-owned model action decoder required for every completed result.
    ActionDecoder action_decoder;
    /// Probe acceptance bounds for translating robot and server times.
    robot_protocol::ClockMappingPolicy clock_policy;
    /// Client-generated nonce distinguishing this process instance.
    std::string client_instance_nonce;
    /// Maximum duration for session setup and clock qualification.
    std::chrono::milliseconds connect_timeout{5'000};
    /// Optional storage reserved for the first encoded observation frame.
    std::size_t first_observation_encode_reserve_bytes{};
    /// Optional thread-safe robot-monotonic clock in nanoseconds; defaults to
    /// host_monotonic_ns().
    std::function<std::int64_t()> clock_ns;
    /// Unsent observations kept per stream when the socket is slower than send().
    /// Zero keeps only the latest: a newer observation replaces an unsent one and counts
    /// in StreamCounters::replaced. A positive value sends every observation in order,
    /// and send() throws UnsentQueueFull once that many are waiting.
    std::size_t unsent_observation_capacity{};
};

} // namespace gatekeeper::robot_client
