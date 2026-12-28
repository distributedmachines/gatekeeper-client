/** @file rtc.h
 * @brief Robot protocol rtc value types and operations.
 */

#pragma once

#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/identities.h"

#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace gatekeeper::robot_protocol {

/// @brief JSON-compatible scalar retained with its exact wire type.
using RTCScalar = std::variant<std::monostate, bool, std::int64_t, double, std::string>;
/// @brief Named scalar fields correlating a guided response to its request.
using RTCCorrelation = std::map<std::string, RTCScalar>;
/// @brief One numeric action row.
using ActionVector = std::vector<double>;
/// @brief Ordered finite action rows in model coordinates.
using ModelActions = std::vector<ActionVector>;

/// @brief Guided inference mode and exact request-correlation values.
struct RTCResponseMetadata {
    /// @brief Guided response mode.
    std::string mode{"guided"};
    /// Correlation values keep JSON's scalar types for exact wire evidence.
    RTCCorrelation correlation;
    /// @brief Validate supported mode and correlation values.
    void validate() const;
};

/// @brief Validated guided suffix with its source request when known.
struct RTCContinuation {
    /// @brief Finite action suffix retained for the next inference.
    ModelActions model_actions;
    /// Present exactly when actions are linked to the request that produced them.
    std::optional<std::string> source_request_id;
    /// @brief Validate finite row dimensions and optional request identity.
    void validate() const;
};

/// @brief Active guided suffix snapshot captured at one robot feedback revision.
/// @details Identity and cursor fields describe one coherent playback state.
struct RTCPlaybackReport {
    /// Identities and first_tick_sequence are absent together when no chunk is
    /// active. model_actions is the finite numeric suffix from the reported cursor.
    std::optional<DeliveryIdentity> delivery;
    /// @brief Request identity for the active chunk.
    std::optional<RequestIdentity> request;
    /// @brief Numeric suffix beginning at reported_next_index.
    ModelActions model_actions;
    /// @brief Sequence aligned with the first suffix row.
    std::optional<std::int64_t> first_tick_sequence;
    /// @brief Cursor in the original chunk at sample time.
    std::int64_t reported_next_index{};
    /// @brief Robot-monotonic sampling time.
    std::int64_t measured_ns{};
    /// @brief Revision ordering this feedback against ACKs.
    std::int64_t feedback_revision{};
    /// @brief Mapping used for reported times.
    std::int64_t clock_mapping_generation{};
    /// @brief Schedule used to interpret the suffix.
    ActionSchedule schedule;
    /// @brief Structural equality.
    bool operator==(const RTCPlaybackReport &) const = default;
    /// @brief Check coupled optional identity/cursor fields and suffix dimensions.
    void validate() const;
    /// No argument carries the captured suffix; passing an empty vector is an
    /// explicit empty continuation and clears its source request identity.
    RTCContinuation continuation() const;
    /// @brief Create a replacement continuation; empty actions clear source request.
    RTCContinuation continuation(ModelActions actions) const;
};

/// @brief RTC validation error with a stable machine-readable reason.
class RTCPlaybackReportError : public std::invalid_argument {
  public:
    /// @brief Construct a report validation error with stable reason text.
    explicit RTCPlaybackReportError(std::string reason);
    /// Stable reason category suitable for programmatic handling.
    std::string reason;
};

/// @brief Require RTC cursor and identities to agree with ordinary coverage feedback.
void validate_rtc_report_matches_coverage(const RTCPlaybackReport &report,
                                          const ActionCoverageSnapshot &coverage);
/// The returned continuation is the safety-relevant result of report trimming.
[[nodiscard]] RTCContinuation
validate_and_trim_rtc_report(const RTCPlaybackReport &report, std::int64_t now_ns,
                             std::int64_t latest_possible_robot_ns, double max_age_s,
                             std::int64_t expected_feedback_revision,
                             std::int64_t expected_clock_mapping_generation,
                             const std::optional<DeliveryIdentity> &expected_delivery,
                             const std::optional<RequestIdentity> &expected_request);
/// @brief Validate optional RTC data against stream mode and coverage.
void validate_report_against_contract(const ControlStreamContract &contract,
                                      const ActionCoverageSnapshot &coverage,
                                      const std::optional<RTCPlaybackReport> &rtc_report);

} // namespace gatekeeper::robot_protocol
