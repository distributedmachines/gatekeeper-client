/** @file client_support.h
 * @brief Private helpers shared by the robot SDK clients.
 */

#pragma once

#include "gatekeeper/robot_client/playback_actions.h"
#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/wire_value.h"

#include <chrono>
#include <string>
#include <string_view>

namespace gatekeeper::robot_client::detail {

/// @brief Generate a random hexadecimal nonce for a client process instance.
std::string make_nonce();

/// @brief Return the steady-clock time `timeout` from now, or the latest one it can hold.
/// @details Lets callers pass milliseconds::max() to wait without a bound.
/// @pre timeout is nonnegative.
std::chrono::steady_clock::time_point deadline_after(std::chrono::milliseconds timeout);

/// @brief Decode an OpenPI result through the application decoder.
/// @details Guided contracts also decode model-space rows and validate the RTC
/// metadata and request correlation; unguided contracts decode playback rows only.
/// @throws std::invalid_argument when the result or decoder output is invalid.
PlaybackActions decode_application_actions(const robot_protocol::wire::Binary &bytes,
                                           const robot_protocol::ModelContract &model,
                                           std::string_view request_id,
                                           const ActionDecoder &decoder);

} // namespace gatekeeper::robot_client::detail
