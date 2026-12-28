/** @file playback_actions.h
 * @brief Robot client playback actions implementation.
 */

#pragma once

#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/rtc.h"
#include "gatekeeper/robot_protocol/wire_value.h"

#include <cstddef>
#include <functional>
#include <optional>
#include <string_view>
#include <vector>

namespace gatekeeper::robot_client {

/// Application-owned conversion from one model reply action value to numeric rows.
/// The supplied action_dim is the width of this matrix, including for a guided model prefix.
using ActionDecoder = std::function<robot_protocol::ModelActions(
    const robot_protocol::wire::Value &, const robot_protocol::ModelContract &)>;

/// Decoded action rows owned by the robot's aligned playback queue.
/// @brief Decoded payload variants accepted by the aligned playback queue.
struct PlaybackActions {
    /// Canonical playback rows used by the queue.
    robot_protocol::ModelActions actions;
    /// Optional guided model-space rows paired with RTC metadata.
    std::optional<robot_protocol::ModelActions> model_actions;
    /// Guided response metadata; present together with model_actions.
    std::optional<robot_protocol::RTCResponseMetadata> rtc;
    /// @brief Return the primary action row count.
    std::size_t size() const noexcept;
    /// @brief Require present model-specific variants to agree with primary actions.
    void validate() const;
};

/// @brief Validate dimensions, scheduling, and RTC constraints for a stream.
void validate_stream_contract(const robot_protocol::ControlStreamContract &contract);

} // namespace gatekeeper::robot_client
