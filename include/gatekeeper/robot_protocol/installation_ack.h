/** @file installation_ack.h
 * @brief Robot protocol installation ack value types and operations.
 */

#pragma once

#include "gatekeeper/robot_protocol/rtc.h"

namespace gatekeeper::robot_protocol {

/// A robot-owned installation result, including the full post-installation feedback.
/// @brief Whether the robot installed the correlated inference result.
enum class InstallationDisposition {
    installed, ///< The correlated action chunk was accepted into robot playback.
    rejected   ///< The correlated action chunk was not installed; a rejection reason is required.
};

/// @brief Robot-owned installation result with the matching post-install feedback.
struct InstallationAck {
    /// @brief Robot session reporting the installation.
    SessionIdentity session;
    /// @brief Client-to-server message sequence.
    std::int64_t message_sequence{};
    /// @brief Inference request being acknowledged.
    RequestIdentity request;
    /// @brief Source observation associated with the request.
    ObservationIdentity observation;
    /// @brief Exact delivery revision being acknowledged.
    DeliveryIdentity delivery;
    /// @brief Whether installation succeeded.
    InstallationDisposition disposition{InstallationDisposition::rejected};
    /// @brief Required nonempty reason when installation is rejected.
    std::optional<std::string> rejection_reason;
    /// @brief Rows accepted by aligned playback.
    std::int64_t accepted_action_count{};
    /// Robot monotonic time; absent only for a rejected installation.
    std::optional<std::int64_t> installed_ns;
    /// @brief Revision of accompanying playback feedback.
    std::int64_t feedback_revision{};
    /// @brief Mapping used for robot timestamps.
    std::int64_t clock_mapping_generation{};
    /// @brief Post-installation playback coverage.
    ActionCoverageSnapshot coverage;
    /// @brief Optional guided suffix from the same feedback revision.
    std::optional<RTCPlaybackReport> rtc_report;

    /// @brief Structural equality.
    bool operator==(const InstallationAck &) const = default;
    /// @brief Check identity scope and disposition-specific field requirements.
    void validate() const;
};

} // namespace gatekeeper::robot_protocol
