/** @file model_payload.h
 * @brief Robot protocol model payload value types and operations.
 */

#pragma once
#include "gatekeeper/robot_protocol/wire_value.h"
#include <stdexcept>
#include <string_view>

namespace gatekeeper::robot_protocol {
/// @brief Required payload representation negotiated during session setup.
inline constexpr std::string_view model_payload_format = "openpi.v1";
/// A peer must declare the supported representation. Missing legacy defaults
/// and direction-only formats are rejected before attaching a robot session.
/// @brief Reject peers requesting an unsupported observation encoding.
/// @throws std::invalid_argument unless model_payload is exactly openpi.v1.
inline void validate_model_payload(const wire::Object &body) {
    const auto field = body.find("model_payload");
    const auto *name =
        field == body.end() ? nullptr : std::get_if<std::string>(&field->second.data);
    if (!name || *name != model_payload_format)
        throw std::invalid_argument("model_payload must be openpi.v1");
}
} // namespace gatekeeper::robot_protocol
