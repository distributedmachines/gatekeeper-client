/** @file clock.h
 * @brief Robot protocol clock value types and operations.
 */

#pragma once

#include <cstdint>
#include <span>

namespace gatekeeper::robot_protocol {

/// @brief Four timestamps from one clock-probe exchange.
struct ClockProbe {
    /// Gatekeeper monotonic timestamp immediately before sending the probe.
    std::int64_t gatekeeper_send_ns{};
    /// Robot monotonic timestamp immediately after receiving the probe.
    std::int64_t robot_receive_ns{};
    /// Robot monotonic timestamp immediately before sending its reply.
    std::int64_t robot_send_ns{};
    /// Gatekeeper monotonic timestamp immediately after receiving the reply.
    std::int64_t gatekeeper_receive_ns{};
    /// @brief Check timestamps are nonnegative and ordered.
    void validate() const;
};

/// @brief Acceptance bounds for probes and the resulting mapping.
struct ClockMappingPolicy {
    /// Minimum accepted sample count.
    std::int64_t probe_count{};
    /// Largest accepted host round-trip duration.
    std::int64_t maximum_round_trip_ns{};
    /// Maximum uncertainty allowed for a mapping after drift expansion.
    std::int64_t maximum_uncertainty_ns{};
    /// Maximum time a mapping remains valid after validation.
    std::int64_t maximum_mapping_age_ns{};
    /// Allowed relative clock-rate error in parts per million.
    std::int64_t relative_drift_ppm{};
    /// @brief Check probe count and configured bounds.
    void validate() const;
};

/// @brief Inclusive uncertainty interval in Gatekeeper monotonic nanoseconds.
struct GatekeeperTimeInterval {
    /// Inclusive lower endpoint in this value's clock domain.
    std::int64_t earliest_ns{};
    /// Inclusive upper endpoint in this value's clock domain.
    std::int64_t latest_ns{};
    /// Calibration generation used to derive this interval.
    std::int64_t mapping_generation{};
    /// @brief Check interval ordering and generation.
    void validate() const;
    /// @brief Return latest minus earliest in nanoseconds.
    std::int64_t uncertainty_ns() const;
};

/// @brief Inclusive uncertainty interval in robot monotonic nanoseconds.
struct RobotTimeInterval {
    /// @brief Structural equality.
    bool operator==(const RobotTimeInterval &) const = default;
    /// @brief Inclusive lower robot-monotonic bound.
    std::int64_t earliest_ns{};
    /// @brief Inclusive upper robot-monotonic bound.
    std::int64_t latest_ns{};
    /// @brief Calibration generation.
    std::int64_t mapping_generation{};
    /// @brief Check interval ordering and generation.
    void validate() const;
    /// @brief Return latest minus earliest in nanoseconds.
    std::int64_t uncertainty_ns() const;
};

/// @brief Robot timestamp paired with its mapped Gatekeeper-time interval.
struct ClockedRobotTime {
    /// Original robot monotonic timestamp.
    std::int64_t robot_ns{};
    /// @brief Mapped uncertainty interval.
    GatekeeperTimeInterval gatekeeper;
    /// @brief Check the original time and mapped interval together.
    void validate() const;
};

/// @brief Bounded mapping between robot and Gatekeeper monotonic clocks.
/// @details Generations prevent facts calibrated under different exchanges from mixing.
struct RobotClockMapping {
    /// Monotonically selected identifier for this calibration.
    std::int64_t generation{};
    /// Robot time at which offset bounds are defined.
    std::int64_t reference_robot_ns{};
    /// Bounds on robot-to-Gatekeeper offset at the reference timestamp.
    std::int64_t offset_lower_ns{};
    /// @brief Upper robot-to-Gatekeeper offset bound at reference time.
    std::int64_t offset_upper_ns{};
    /// Relative rate uncertainty; mapped intervals expand outward from reference.
    std::int64_t relative_drift_ppm{};
    /// Gatekeeper monotonic time at which calibration was accepted.
    std::int64_t validated_at_gatekeeper_ns{};
    /// Mapping is valid on [validated_at, expires_at), in Gatekeeper time.
    std::int64_t expires_at_gatekeeper_ns{};
    /// Largest uncertainty permitted after drift expansion.
    std::int64_t maximum_uncertainty_ns{};

    /// @brief Check offset, drift, generation, and validity interval.
    void validate() const;
    /// @brief Construct an identity mapping for peers sharing the host monotonic clock.
    static RobotClockMapping
    shared_host_monotonic(std::int64_t generation = 0,
                          std::int64_t expires_at_gatekeeper_ns = INT64_MAX);
    /// @brief Map robot time outward into Gatekeeper time.
    /// @throws std::invalid_argument for stale, expired, or mismatched mappings.
    GatekeeperTimeInterval map_robot_timestamp(std::int64_t robot_timestamp_ns,
                                               std::int64_t now_gatekeeper_ns,
                                               std::int64_t expected_generation) const;
    /// @brief Return the full robot-time preimage interval for a Gatekeeper timestamp.
    /// @details Returning an interval avoids choosing an unjustifiably precise point.
    /// @throws std::invalid_argument for stale, expired, or mismatched mappings.
    RobotTimeInterval map_gatekeeper_timestamp(std::int64_t gatekeeper_timestamp_ns,
                                               std::int64_t now_gatekeeper_ns,
                                               std::int64_t expected_generation) const;
};

/// @brief Fit a bounded mapping from accepted probe exchanges.
/// @throws std::invalid_argument when the samples violate policy.
RobotClockMapping build_robot_clock_mapping(std::span<const ClockProbe> probes,
                                            std::int64_t generation,
                                            std::int64_t validated_at_gatekeeper_ns,
                                            const ClockMappingPolicy &policy);

} // namespace gatekeeper::robot_protocol
