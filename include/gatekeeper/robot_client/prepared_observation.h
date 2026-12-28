/** @file prepared_observation.h
 * @brief Observation fields bound to their capture time, prepared before publication.
 */

#pragma once

#include "gatekeeper/robot_protocol/codec.h"

#include <cstdint>
#include <optional>
#include <span>

namespace gatekeeper::robot_client {

/// An immutable observation that a robot producer can build before publication.
/// The capture timestamp stays bound to the payload in the robot's monotonic
/// clock domain. Copies share the model bytes and are independent of the SDK.
/// @brief Immutable owned observation prepared before entering publication.
/// @details Copies share prepared model bytes; capture time remains robot-monotonic.
class PreparedObservation {
  public:
    /// @brief Own a generic observation and its original capture timestamp.
    static PreparedObservation from_fields(robot_protocol::wire::Object observation,
                                           std::int64_t capture_ns);
    /// Copies a bare OpenPI observation document into owned storage. Supply
    /// optional sampling parameters separately from the model fields.
    static PreparedObservation
    /// @brief Copy a bare OpenPI document and optional sampling parameters.
    /// @throws std::invalid_argument for invalid documents or unsupported fields.
    from_openpi(std::span<const std::uint8_t> document, std::int64_t capture_ns,
                std::optional<robot_protocol::wire::Object> sampling_params = std::nullopt);
    /// @brief Return the robot-monotonic capture time bound to the payload.
    std::int64_t capture_ns() const noexcept { return capture_ns_; }

  private:
    /// Only the clients read the packed payload, to send it.
    friend class InferenceClient;
    friend class PlaybackClient;
    /// Build an immutable prepared value from owned fields.
    PreparedObservation(robot_protocol::wire::Object payload, std::int64_t capture_ns);

    /// Owned observation data or prepacked model bytes.
    robot_protocol::wire::Object payload_;
    /// Original robot-monotonic capture timestamp.
    std::int64_t capture_ns_;
};

} // namespace gatekeeper::robot_client
