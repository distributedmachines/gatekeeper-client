/** @file contracts.h
 * @brief Robot protocol contracts value types and operations.
 */

#pragma once

#include "gatekeeper/robot_protocol/coverage.h"

#include <cstdint>
#include <optional>
#include <string>

namespace gatekeeper::robot_protocol {

/// @brief Model dimensions and optional guided playback mode for a stream.
struct ModelContract {
    /// Compare model identifier, limits, and optional mode structurally.
    friend bool operator==(const ModelContract &, const ModelContract &) = default;
    /// Canonical model identifier selected by the server.
    std::string model_id;
    /// Maximum output rows and values per row accepted for this model.
    /// Maximum action rows accepted for one response.
    std::int64_t action_horizon{};
    /// Number of executable values in each playback action row.
    std::int64_t action_dim{};
    /// Absent means unguided playback; guided mode binds RTC to the queue cursor.
    /// Guided mode name, absent for ordinary playback.
    std::optional<std::string> rtc_mode;
    /// Optional width of guided model-space rows when it differs from action_dim.
    std::optional<std::int64_t> model_action_dim{};
    /// @brief Validate model identifier, dimensions, and guided mode.
    void validate() const;
};

/// @brief Playback rate and model contract for a stream.
/// @details The hello repeats the server's registration exactly. Freshness and
/// timing limits are not part of it: they belong to the client's ClientContract.
struct PlaybackContract {
    /// Compare the model and playback policy structurally.
    friend bool operator==(const PlaybackContract &, const PlaybackContract &) = default;
    /// Model-specific limits and action representation for this stream.
    ModelContract model;
    /// Scheduled robot action rate.
    double actuation_rate_hz{};
    /// @brief Validate the model and tick rate.
    void validate() const;
};

/// @brief Largest value a ClientContract limit may declare: one hour.
/// @details The bound keeps an observation's capture time plus its limit
/// representable in int64, so every declared limit gives a real expiry time.
inline constexpr std::int64_t max_client_contract_limit_ns = 3'600'000'000'000;

/// @brief Freshness and timing limits for one stream or one request.
/// @details The client declares a contract per stream in the hello and may
/// override it per observation. The server fills limits the client leaves out
/// from its group's default contract, echoes the result in the welcome, and
/// resolves each observation's effective contract with merged_over(). Every
/// declared limit is positive and at most max_client_contract_limit_ns.
///
/// The server expires an observation at its capture time plus the stricter of
/// the two limits (source_age_limit_ns()). The SDK drops a chunk whose
/// installation would exceed the timing limit and drops rows older than the
/// freshness limit when they would play.
struct ClientContract {
    /// Compare declared limits structurally.
    friend bool operator==(const ClientContract &, const ClientContract &) = default;
    /// Freshness contract: the maximum age of an action when the robot plays it.
    /// Age is measured in the robot-monotonic clock from the source observation's
    /// capture time to the pull that returns the action. Must be positive and at
    /// most max_client_contract_limit_ns.
    std::optional<std::int64_t> max_action_age_ns{};
    /// Timing contract: the maximum round trip from an observation's capture to
    /// the installation of its actions on the robot, measured in the
    /// robot-monotonic clock. Must be positive and at most
    /// max_client_contract_limit_ns.
    std::optional<std::int64_t> max_observation_to_install_ns{};
    /// @brief Validate that every declared limit is positive and at most
    /// max_client_contract_limit_ns.
    /// @throws std::invalid_argument naming the offending field.
    void validate() const;
    /// @brief Return whether no limit is declared.
    [[nodiscard]] bool empty() const noexcept {
        return !max_action_age_ns && !max_observation_to_install_ns;
    }
    /// @brief Return this contract with each undeclared limit taken from base.
    /// @details Declared limits win, whether stricter or looser than base.
    [[nodiscard]] ClientContract merged_over(const ClientContract &base) const {
        return {max_action_age_ns ? max_action_age_ns : base.max_action_age_ns,
                max_observation_to_install_ns ? max_observation_to_install_ns
                                              : base.max_observation_to_install_ns};
    }
    /// @brief Return the stricter declared limit, absent when none is declared.
    /// @details An observation older than this can no longer satisfy the contract,
    /// so the server drops it at capture plus this age.
    [[nodiscard]] std::optional<std::int64_t> source_age_limit_ns() const noexcept {
        if (max_action_age_ns && max_observation_to_install_ns)
            return *max_action_age_ns < *max_observation_to_install_ns
                       ? max_action_age_ns
                       : max_observation_to_install_ns;
        return max_action_age_ns ? max_action_age_ns : max_observation_to_install_ns;
    }
};

/// @brief Stream identity, tick phase, playback contract, and client contract.
struct ControlStreamContract {
    /// Compare stream identity, tick origin, playback policy, and client limits structurally.
    friend bool operator==(const ControlStreamContract &, const ControlStreamContract &) = default;
    /// Stable stream name within this robot session.
    std::string control_stream_id;
    /// Robot-monotonic origin for tick sequence zero.
    std::int64_t tick_origin_ns{};
    /// Stream-specific model and action scheduling contract.
    PlaybackContract playback;
    /// Freshness and timing limits for the stream. In a hello these are the
    /// client's declared limits; in a welcome they are the effective limits after
    /// the server's defaults fill any the client left out. Empty by default.
    ClientContract client_contract{};
    /// @brief Validate stream identity, tick origin, playback and client contracts.
    /// @throws std::invalid_argument naming the offending field.
    void validate() const;
    /// @brief Construct the validated action tick schedule.
    ActionSchedule schedule() const;
};

} // namespace gatekeeper::robot_protocol
