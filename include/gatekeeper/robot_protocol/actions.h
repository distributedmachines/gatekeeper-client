/** @file actions.h
 * @brief Robot protocol actions value types and operations.
 */

#pragma once

#include "gatekeeper/robot_protocol/rtc.h"
#include "gatekeeper/robot_protocol/wire_value.h"

#include <cstddef>

namespace gatekeeper::robot_protocol {

/// A validated result from the model. The server owns delivery and
/// checks rows against the stream's negotiated horizon. The robot wire codec
/// handles the payload representation, while playback owns the decoded rows.
/// @brief Backend result paired with its generic payload and optional guided metadata.
/// @details Stream horizon checks and robot decoding belong to callers.
struct ActionChunk {
    /// @brief Validated generic model payload.
    wire::Value payload;
    /// Number of action rows represented by the payload.
    std::size_t rows{};
    /// Guided response metadata, absent for ordinary inference.
    std::optional<RTCResponseMetadata> rtc;

    /// @brief Return the number of rows without inspecting the payload.
    std::size_t size() const noexcept { return rows; }
    /// @brief Validate row count and required payload consistency.
    /// @throws std::invalid_argument when fields are inconsistent.
    void validate() const;
};

} // namespace gatekeeper::robot_protocol
