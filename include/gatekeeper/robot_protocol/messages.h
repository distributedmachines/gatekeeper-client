/** @file messages.h
 * @brief Robot protocol messages value types and operations.
 */

#pragma once

#include "gatekeeper/robot_protocol/identities.h"

#include <cstdint>
#include <optional>
#include <string>

namespace gatekeeper::robot_protocol {

/// @brief Per-stream delivery gate derived from robot feedback.
struct DeliveryAvailability {
    /// A revision is absent when feedback has not arrived; pending_delivery is
    /// populated only while an ACK is outstanding.
    std::string state{"available"};
    /// @brief Latest feedback revision, absent before feedback.
    std::optional<std::uint64_t> feedback_revision{0};
    /// @brief Exact delivery whose ACK is outstanding.
    std::optional<DeliveryIdentity> pending_delivery;
    /// @brief Check availability and optional fields form a supported state.
    void validate() const;
    /// @brief Return whether another delivery may currently be admitted.
    bool available() const noexcept { return state == "available"; }
};

} // namespace gatekeeper::robot_protocol
