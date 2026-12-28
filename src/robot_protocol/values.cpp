/** @file values.cpp
 * @brief Robot protocol values value types and operations.
 */

#include "gatekeeper/robot_protocol/clock.h"
#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/coverage.h"
#include "gatekeeper/robot_protocol/identities.h"
#include "gatekeeper/robot_protocol/messages.h"
#include "gatekeeper/robot_protocol/rtc.h"
#include "utils/checked_narrow.h"
#include "utils/utf8.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace gatekeeper::robot_protocol {
namespace {
/// @brief Intermediate type used to check clock and schedule calculations before narrowing.
using Wide = __int128_t;
/// @brief Parts-per-million scale used by relative clock-drift bounds.
constexpr std::int64_t drift_denominator = 1'000'000;

/// @brief Reject an empty required identity field with its field name.
void nonempty(const std::string &value, const char *name) {
    if (value.empty())
        throw std::invalid_argument(std::string(name) + " must be nonempty");
}
/// @brief Reject a negative protocol counter or timestamp.
void nonnegative(std::int64_t value, const char *name) {
    if (value < 0)
        throw std::invalid_argument(std::string(name) + " must be nonnegative");
}
/// @brief Validate UTF-8 and count Unicode scalar values for identifier limits.
std::size_t unicode_length(const std::string &value) {
    std::size_t count = 0;
    if (!client_detail::scan_utf8(value, &count))
        throw std::invalid_argument("identity is not valid UTF-8");
    return count;
}
/// @brief Narrow checked wide arithmetic to the signed protocol range.
std::int64_t narrow(Wide value, const char *name) {
    return client_detail::checked_narrow_int64(value, name);
}
/// @brief Round drift uncertainty upward so mapping bounds remain conservative.
std::int64_t ceil_drift(std::int64_t elapsed, std::int64_t ppm) {
    // Ceiling widens the interval so fractional drift never understates error.
    return narrow((static_cast<Wide>(elapsed) * ppm + drift_denominator - 1) / drift_denominator,
                  "clock drift");
}
/// @brief Map a robot timestamp with outward-expanded offset and drift bounds.
std::pair<Wide, Wide> mapped_bounds(const RobotClockMapping &mapping, std::int64_t robot_ns) {
    const auto distance = robot_ns >= mapping.reference_robot_ns
                              ? static_cast<Wide>(robot_ns) - mapping.reference_robot_ns
                              : static_cast<Wide>(mapping.reference_robot_ns) - robot_ns;
    const Wide drift =
        (distance * mapping.relative_drift_ppm + drift_denominator - 1) / drift_denominator;
    return {static_cast<Wide>(robot_ns) + mapping.offset_lower_ns - drift,
            static_cast<Wide>(robot_ns) + mapping.offset_upper_ns + drift};
}
/// @brief Convert a floating tick estimate only when it fits signed sequence range.
std::int64_t first_sequence(double estimate) {
    if (!std::isfinite(estimate) || estimate < -std::ldexp(1.0, 63) ||
        estimate >= std::ldexp(1.0, 63))
        throw std::overflow_error("action sequence exceeds int64");
    return static_cast<std::int64_t>(estimate);
}
/// @brief Round a deadline offset using Python-compatible ties-to-even semantics.
double rounded_even(double delta) {
    if (!std::isfinite(delta))
        return delta;
    const double lower = std::floor(delta);
    const double fraction = delta - lower;
    if (fraction < 0.5)
        return lower;
    if (fraction > 0.5)
        return lower + 1.0;
    // std::round uses ties-away-from-zero; parity requires Python's ties-even.
    return std::fmod(std::abs(lower), 2.0) == 0.0 ? lower : lower + 1.0;
}
/// @brief Compute one tick offset before adding its schedule origin.
double rounded_deadline_delta(std::int64_t sequence, double rate_hz) {
    return rounded_even(static_cast<double>(sequence) * 1e9 / rate_hz);
}
/// @brief Compare a rounded wide deadline with a timestamp without narrowing overflow.
int compare_schedule_deadline(const ActionSchedule &schedule, std::int64_t sequence,
                              std::int64_t timestamp_ns) {
    const double rounded = rounded_deadline_delta(sequence, schedule.rate_hz);
    if (rounded >= std::ldexp(1.0, 127))
        return 1;
    if (rounded < -std::ldexp(1.0, 127))
        return -1;
    const Wide deadline = static_cast<Wide>(schedule.origin_ns) + static_cast<Wide>(rounded);
    const Wide timestamp = timestamp_ns;
    return deadline < timestamp ? -1 : deadline > timestamp ? 1 : 0;
}
} // namespace

std::size_t unicode_codepoint_length(const std::string &value) {
    return unicode_length(value);
}

void SessionIdentity::validate() const {
    nonempty(gatekeeper_generation, "gatekeeper_generation");
    nonempty(robot_id, "robot_id");
    if (robot_session_generation > INT64_MAX)
        throw std::invalid_argument("session generation exceeds int64");
}
void ObservationIdentity::validate() const {
    session.validate();
    nonempty(control_stream_id, "control_stream_id");
    if (observation_sequence > INT64_MAX)
        throw std::invalid_argument("observation sequence exceeds int64");
}
std::string ObservationIdentity::source_id() const {
    validate();
    const std::string fields[] = {session.gatekeeper_generation, session.robot_id,
                                  std::to_string(session.robot_session_generation),
                                  control_stream_id, std::to_string(observation_sequence)};
    std::string result{"observation:"};
    for (const auto &field : fields) {
        result += std::to_string(unicode_length(field));
        result += ':';
        result += field;
    }
    return result;
}
void RequestIdentity::validate() const {
    nonempty(gatekeeper_generation, "gatekeeper_generation");
    nonempty(request_id, "request_id");
}
void DeliveryIdentity::validate() const {
    nonempty(control_stream_id, "control_stream_id");
    if (!delivery_revision || delivery_revision > INT64_MAX || robot_session_generation > INT64_MAX)
        throw std::invalid_argument("delivery revision/generation outside int64");
}

void ActionSchedule::validate() const {
    if (!std::isfinite(rate_hz) || rate_hz <= 0.0)
        throw std::invalid_argument("actuation_rate_hz must be finite and positive");
}
std::int64_t ActionSchedule::deadline(std::int64_t sequence) const {
    validate();
    const double delta = rounded_deadline_delta(sequence, rate_hz);
    if (!std::isfinite(delta) || delta < static_cast<double>(INT64_MIN) ||
        delta > static_cast<double>(INT64_MAX))
        throw std::overflow_error("action deadline exceeds int64");
    if (delta < -std::ldexp(1.0, 127) || delta >= std::ldexp(1.0, 127))
        throw std::overflow_error("action deadline exceeds int64");
    return narrow(static_cast<Wide>(origin_ns) + static_cast<Wide>(delta), "action deadline");
}
std::int64_t ActionSchedule::first_tick_after_unbounded(std::int64_t timestamp_ns) const {
    validate();
    const auto delta_ns = static_cast<Wide>(timestamp_ns) - origin_ns;
    const double estimate = std::floor(static_cast<double>(delta_ns) * rate_hz / 1e9) + 1.0;
    auto sequence = first_sequence(estimate);
    /// Binary64 estimates can land on either side of a rounded deadline,
    /// especially at large signed origins; correct to the exact boundary.
    while (compare_schedule_deadline(*this, sequence, timestamp_ns) <= 0) {
        if (sequence == INT64_MAX)
            throw std::overflow_error("action sequence overflow");
        ++sequence;
    }
    while (sequence != INT64_MIN &&
           compare_schedule_deadline(*this, sequence - 1, timestamp_ns) > 0)
        --sequence;
    return sequence;
}
std::int64_t ActionSchedule::first_tick_after(std::int64_t timestamp_ns) const {
    validate();
    /// Sequence zero is already strictly after any timestamp before the origin.
    /// Python can represent arbitrarily negative intermediate sequence numbers;
    /// avoid narrowing an intermediate whose clamped result is simply zero.
    if (timestamp_ns < origin_ns)
        return 0;
    return std::max<std::int64_t>(0, first_tick_after_unbounded(timestamp_ns));
}
std::int64_t
ActionSchedule::first_effective_sequence_at_arrival(std::int64_t arrival_ns,
                                                    std::int64_t last_attempted_sequence) const {
    if (last_attempted_sequence == INT64_MAX)
        throw std::overflow_error("action sequence overflow");
    return std::max(last_attempted_sequence + 1, first_tick_after(arrival_ns) - 1);
}
void ChunkCoverage::validate() const {
    nonempty(request_id, "request_id");
    nonnegative(source_observed_ns, "source_observed_ns");
    if (action_count < 0 || next_index < 0 || next_index > action_count)
        throw std::invalid_argument("invalid action chunk cursor");
    (void)narrow(static_cast<Wide>(first_tick_sequence) + action_count, "action chunk sequence");
}
std::optional<std::int64_t> ChunkCoverage::last_aligned_sequence() const {
    validate();
    if (!action_count)
        return std::nullopt;
    return narrow(static_cast<Wide>(first_tick_sequence) + action_count - 1,
                  "last aligned sequence");
}
std::optional<std::int64_t> ChunkCoverage::first_usable_sequence() const {
    validate();
    if (next_index == action_count)
        return std::nullopt;
    return narrow(static_cast<Wide>(first_tick_sequence) + next_index, "first usable sequence");
}
std::optional<std::int64_t> final_aligned_tick(std::int64_t first, std::int64_t count) {
    if (count < 0)
        throw std::invalid_argument("action_count must be nonnegative");
    if (!count)
        return std::nullopt;
    return narrow(static_cast<Wide>(first) + count - 1, "last aligned sequence");
}
std::int64_t advanced_index(const ChunkCoverage &chunk, std::int64_t sequence) {
    chunk.validate();
    const auto delta = static_cast<Wide>(sequence) - chunk.first_tick_sequence;
    const auto bounded = std::clamp<Wide>(delta, chunk.next_index, chunk.action_count);
    return static_cast<std::int64_t>(bounded);
}
void ActionCoverageSnapshot::validate() const {
    nonnegative(observed_ns, "observed_ns");
    ActionSchedule{tick_origin_ns, actuation_rate_hz}.validate();
    if (next_tick_sequence < 0 || next_tick_ns < 0 || queued_usable_action_count < 0 ||
        runway_ticks < 0)
        throw std::invalid_argument("invalid coverage cursor/count");
    if (active_chunk)
        active_chunk->validate();
    if (next_tick_ns !=
        ActionSchedule{tick_origin_ns, actuation_rate_hz}.deadline(next_tick_sequence))
        throw std::invalid_argument("inconsistent next tick deadline");
}
void ActionCoverageSnapshot::set_active_chunk(ChunkCoverage chunk) {
    chunk.validate();
    const auto end =
        narrow(static_cast<Wide>(chunk.first_tick_sequence) + chunk.action_count, "coverage end");
    const auto last = narrow(static_cast<Wide>(end) - 1, "last covered sequence");
    const auto deadline = ActionSchedule{tick_origin_ns, actuation_rate_hz}.deadline(last);
    const auto first_usable =
        std::max(next_tick_sequence, chunk.first_tick_sequence + chunk.next_index);
    active_chunk = std::move(chunk);
    current_last_covered_sequence = last;
    current_last_covered_ns = deadline;
    queued_usable_action_count = end > first_usable ? end - first_usable : 0;
    /// Future-aligned actions are queued even when the next tick falls in a gap.
    runway_ticks = first_usable == next_tick_sequence ? queued_usable_action_count : 0;
}

void ClockProbe::validate() const {
    nonnegative(gatekeeper_send_ns, "gatekeeper_send_ns");
    nonnegative(robot_receive_ns, "robot_receive_ns");
    nonnegative(robot_send_ns, "robot_send_ns");
    nonnegative(gatekeeper_receive_ns, "gatekeeper_receive_ns");
    if (gatekeeper_receive_ns < gatekeeper_send_ns)
        throw std::invalid_argument("Gatekeeper receive time must follow send time");
    if (robot_send_ns < robot_receive_ns)
        throw std::invalid_argument("robot send time must follow receive time");
}
void ClockMappingPolicy::validate() const {
    if (probe_count < 1 || probe_count > 64 || maximum_round_trip_ns < 1 ||
        maximum_uncertainty_ns < 0 || maximum_mapping_age_ns < 1 || relative_drift_ppm < 0 ||
        relative_drift_ppm >= drift_denominator)
        throw std::invalid_argument("invalid clock mapping policy");
}
void GatekeeperTimeInterval::validate() const {
    nonnegative(earliest_ns, "earliest_ns");
    nonnegative(latest_ns, "latest_ns");
    nonnegative(mapping_generation, "mapping_generation");
    if (latest_ns < earliest_ns)
        throw std::invalid_argument("latest_ns precedes earliest_ns");
}
std::int64_t GatekeeperTimeInterval::uncertainty_ns() const {
    validate();
    return latest_ns - earliest_ns;
}
void RobotTimeInterval::validate() const {
    GatekeeperTimeInterval{earliest_ns, latest_ns, mapping_generation}.validate();
}
std::int64_t RobotTimeInterval::uncertainty_ns() const {
    validate();
    return latest_ns - earliest_ns;
}
void ClockedRobotTime::validate() const {
    nonnegative(robot_ns, "robot_ns");
    gatekeeper.validate();
}
void RobotClockMapping::validate() const {
    nonnegative(generation, "generation");
    nonnegative(reference_robot_ns, "reference_robot_ns");
    if (offset_upper_ns < offset_lower_ns || relative_drift_ppm < 0 ||
        relative_drift_ppm >= drift_denominator)
        throw std::invalid_argument("invalid clock offset/drift bounds");
    nonnegative(validated_at_gatekeeper_ns, "validated_at_gatekeeper_ns");
    nonnegative(expires_at_gatekeeper_ns, "expires_at_gatekeeper_ns");
    nonnegative(maximum_uncertainty_ns, "maximum_uncertainty_ns");
    if (expires_at_gatekeeper_ns <= validated_at_gatekeeper_ns)
        throw std::invalid_argument("mapping expiry must follow validation time");
    if (static_cast<Wide>(offset_upper_ns) - offset_lower_ns > maximum_uncertainty_ns)
        throw std::invalid_argument("offset interval exceeds maximum uncertainty");
}
RobotClockMapping RobotClockMapping::shared_host_monotonic(std::int64_t generation,
                                                           std::int64_t expiry) {
    RobotClockMapping result{generation, 0, 0, 0, 0, 0, expiry, 0};
    result.validate();
    return result;
}
GatekeeperTimeInterval RobotClockMapping::map_robot_timestamp(std::int64_t robot_ns,
                                                              std::int64_t now_ns,
                                                              std::int64_t expected) const {
    validate();
    nonnegative(robot_ns, "robot_timestamp_ns");
    nonnegative(now_ns, "now_gatekeeper_ns");
    if (expected != generation)
        throw std::invalid_argument("clock mapping generation mismatch");
    if (now_ns < validated_at_gatekeeper_ns)
        throw std::invalid_argument("clock mapping validation time is in the future");
    if (now_ns >= expires_at_gatekeeper_ns)
        throw std::invalid_argument("clock mapping has expired");
    const auto distance = robot_ns >= reference_robot_ns ? robot_ns - reference_robot_ns
                                                         : reference_robot_ns - robot_ns;
    const auto drift = ceil_drift(distance, relative_drift_ppm);
    const Wide earliest_wide = static_cast<Wide>(robot_ns) + offset_lower_ns - drift;
    const Wide latest_wide = static_cast<Wide>(robot_ns) + offset_upper_ns + drift;
    if (latest_wide < 0)
        throw std::invalid_argument("mapped interval precedes Gatekeeper monotonic epoch");
    const auto earliest = narrow(std::max<Wide>(0, earliest_wide), "mapped earliest time");
    const auto latest = narrow(latest_wide, "mapped latest time");
    if (static_cast<Wide>(latest) - earliest > maximum_uncertainty_ns)
        throw std::invalid_argument("mapped interval exceeds maximum uncertainty");
    return {earliest, latest, generation};
}
RobotTimeInterval RobotClockMapping::map_gatekeeper_timestamp(std::int64_t gatekeeper_ns,
                                                              std::int64_t now_ns,
                                                              std::int64_t expected) const {
    validate();
    nonnegative(gatekeeper_ns, "gatekeeper_timestamp_ns");
    nonnegative(now_ns, "now_gatekeeper_ns");
    if (expected != generation)
        throw std::invalid_argument("clock mapping generation mismatch");
    if (now_ns < validated_at_gatekeeper_ns)
        throw std::invalid_argument("clock mapping validation time is in the future");
    if (now_ns >= expires_at_gatekeeper_ns)
        throw std::invalid_argument("clock mapping has expired");
    if (gatekeeper_ns >= expires_at_gatekeeper_ns)
        throw std::invalid_argument("mapped event would outlive clock mapping");
    if (!relative_drift_ppm && gatekeeper_ns >= offset_lower_ns) {
        const auto earliest =
            narrow(std::max<Wide>(0, static_cast<Wide>(gatekeeper_ns) - offset_upper_ns),
                   "inverse mapped time");
        const auto latest =
            narrow(static_cast<Wide>(gatekeeper_ns) - offset_lower_ns, "inverse mapped time");
        return {earliest, latest, generation};
    }
    /// Drift is below one, so both mapped bounds are monotone; binary search
    /// yields the tight integer preimage without overflowing intermediate ns.
    auto reaches_upper = [&](std::int64_t value) {
        return mapped_bounds(*this, value).second >= gatekeeper_ns;
    };
    auto before_lower = [&](std::int64_t value) {
        return mapped_bounds(*this, value).first <= gatekeeper_ns;
    };
    std::int64_t earliest = 0;
    if (!reaches_upper(0)) {
        /// Search only the representable robot-time domain. The maximum value
        /// also serves as a real endpoint, so an exact int64 preimage remains
        /// valid instead of being confused with the old doubling sentinel.
        if (!reaches_upper(INT64_MAX))
            throw std::overflow_error("inverse clock earliest time exceeds int64");
        std::int64_t low = 0, high = INT64_MAX;
        while (low + 1 < high) {
            const auto mid = low + (high - low) / 2;
            if (reaches_upper(mid))
                high = mid;
            else
                low = mid;
        }
        earliest = high;
    }
    if (before_lower(INT64_MAX))
        throw std::overflow_error("inverse clock latest time exceeds int64");
    std::int64_t low = earliest, high = INT64_MAX;
    while (low + 1 < high) {
        const auto mid = low + (high - low) / 2;
        if (before_lower(mid))
            low = mid;
        else
            high = mid;
    }
    if (low < earliest)
        throw std::invalid_argument("Gatekeeper timestamp has no robot-time preimage");
    return {earliest, low, generation};
}
RobotClockMapping build_robot_clock_mapping(std::span<const ClockProbe> probes,
                                            std::int64_t generation, std::int64_t validated_at,
                                            const ClockMappingPolicy &policy) {
    policy.validate();
    nonnegative(generation, "generation");
    nonnegative(validated_at, "validated_at_gatekeeper_ns");
    if (probes.size() != static_cast<std::size_t>(policy.probe_count))
        throw std::invalid_argument("incorrect clock probe count");
    if (probes.empty())
        throw std::invalid_argument("at least one clock probe is required");
    std::int64_t final_probe = 0, reference = 0;
    for (const auto &p : probes) {
        p.validate();
        if (p.gatekeeper_receive_ns - p.gatekeeper_send_ns > policy.maximum_round_trip_ns)
            throw std::invalid_argument("clock probe exceeded maximum round-trip time");
        final_probe = std::max(final_probe, p.gatekeeper_receive_ns);
        reference = std::max(reference, p.robot_send_ns);
    }
    if (validated_at < final_probe)
        throw std::invalid_argument("mapping validation time precedes final probe");
    Wide lower_bound = INT64_MIN, upper_bound = INT64_MAX;
    for (const auto &p : probes) {
        const Wide lower = static_cast<Wide>(p.gatekeeper_send_ns) - p.robot_receive_ns;
        const Wide upper = static_cast<Wide>(p.gatekeeper_receive_ns) - p.robot_send_ns;
        const auto gspan = p.gatekeeper_receive_ns - p.gatekeeper_send_ns;
        const auto rspan = p.robot_send_ns - p.robot_receive_ns;
        const auto den = drift_denominator - policy.relative_drift_ppm;
        const Wide g_in_robot = (static_cast<Wide>(gspan) * drift_denominator + den - 1) / den;
        const Wide probe_span = std::max<Wide>(rspan, g_in_robot);
        const Wide elapsed = static_cast<Wide>(reference) - p.robot_receive_ns + probe_span;
        const Wide drift =
            (elapsed * policy.relative_drift_ppm + drift_denominator - 1) / drift_denominator;
        lower_bound = std::max(lower_bound, lower - drift);
        upper_bound = std::min(upper_bound, upper + drift);
    }
    if (upper_bound < lower_bound)
        throw std::invalid_argument("clock probe offset intervals do not intersect");
    if (upper_bound - lower_bound > policy.maximum_uncertainty_ns)
        throw std::invalid_argument("clock offset intersection exceeds maximum uncertainty");
    const auto expiry = narrow(static_cast<Wide>(validated_at) + policy.maximum_mapping_age_ns,
                               "clock mapping expiry");
    RobotClockMapping mapping{generation,
                              reference,
                              narrow(lower_bound, "clock offset"),
                              narrow(upper_bound, "clock offset"),
                              policy.relative_drift_ppm,
                              validated_at,
                              expiry,
                              policy.maximum_uncertainty_ns};
    mapping.validate();
    return mapping;
}

void ModelContract::validate() const {
    if (model_id.empty() || unicode_codepoint_length(model_id) > 256)
        throw std::invalid_argument("model_id must be a bounded nonempty string");
    if (action_horizon < 1 || action_dim < 1)
        throw std::invalid_argument("model dimensions must be positive");
    if (model_action_dim && *model_action_dim < 1)
        throw std::invalid_argument("model_action_dim must be positive or absent");
    if (rtc_mode && *rtc_mode != "guided")
        throw std::invalid_argument("unsupported contracted RTC mode");
}
void PlaybackContract::validate() const {
    model.validate();
    if (!std::isfinite(actuation_rate_hz) || actuation_rate_hz <= 0.0 || actuation_rate_hz > 1e9)
        throw std::invalid_argument("contracted actuation rate must be finite and in (0, 1e9]");
}
void ClientContract::validate() const {
    const auto check = [](const std::optional<std::int64_t> &limit, const char *name) {
        if (!limit)
            return;
        if (*limit <= 0)
            throw std::invalid_argument(std::string(name) + " must be positive or absent");
        if (*limit > max_client_contract_limit_ns)
            throw std::invalid_argument(std::string(name) + " must not exceed one hour");
    };
    check(max_action_age_ns, "client_contract.max_action_age_ns");
    check(max_observation_to_install_ns, "client_contract.max_observation_to_install_ns");
}
void ControlStreamContract::validate() const {
    if (control_stream_id.empty() || unicode_codepoint_length(control_stream_id) > 256)
        throw std::invalid_argument("control_stream_id must be bounded and nonempty");
    nonnegative(tick_origin_ns, "tick_origin_ns");
    playback.validate();
    client_contract.validate();
}
ActionSchedule ControlStreamContract::schedule() const {
    validate();
    return {tick_origin_ns, playback.actuation_rate_hz};
}

void RTCResponseMetadata::validate() const {
    if (mode != "guided")
        throw std::invalid_argument("unsupported RTC response metadata");
    for (const auto &[key, value] : correlation) {
        (void)key;
        if (const auto *number = std::get_if<double>(&value); number && !std::isfinite(*number))
            throw std::invalid_argument("RTC correlation number must be finite");
    }
}
void RTCContinuation::validate() const {
    if (source_request_id && source_request_id->empty())
        throw std::invalid_argument("RTC continuation request must be nonempty");
    if (model_actions.empty() != !source_request_id)
        throw std::invalid_argument("RTC continuation source must match actions");
}
void RTCPlaybackReport::validate() const {
    schedule.validate();
    if (reported_next_index < 0 || measured_ns < 0 || feedback_revision < 0 ||
        clock_mapping_generation < 0)
        throw std::invalid_argument("invalid RTC report cursor");
    if (delivery.has_value() != request.has_value() ||
        delivery.has_value() != first_tick_sequence.has_value())
        throw std::invalid_argument(
            "RTC report identities and first tick must be present together");
    if (delivery)
        delivery->validate();
    if (request)
        request->validate();
    if (first_tick_sequence && static_cast<Wide>(*first_tick_sequence) + reported_next_index < 0)
        throw std::invalid_argument("first usable tick must be nonnegative");
    if (!delivery && (!model_actions.empty() || reported_next_index != 0))
        throw std::invalid_argument("RTC report without chunk cannot contain actions/cursor");
    for (const auto &row : model_actions)
        for (double action : row)
            if (!std::isfinite(action))
                throw std::invalid_argument("RTC action must be finite");
}
RTCContinuation RTCPlaybackReport::continuation() const {
    return continuation(model_actions);
}
RTCContinuation RTCPlaybackReport::continuation(ModelActions selected) const {
    RTCContinuation result{std::move(selected), std::nullopt};
    if (!result.model_actions.empty() && request)
        result.source_request_id = request->request_id;
    result.validate();
    return result;
}
RTCPlaybackReportError::RTCPlaybackReportError(std::string why)
    : std::invalid_argument("invalid RTC playback report: " + why), reason(std::move(why)) {}
void validate_rtc_report_matches_coverage(const RTCPlaybackReport &report,
                                          const ActionCoverageSnapshot &coverage) {
    report.validate();
    coverage.validate();
    if (report.measured_ns != coverage.observed_ns ||
        report.schedule.origin_ns != coverage.tick_origin_ns ||
        report.schedule.rate_hz != coverage.actuation_rate_hz)
        throw RTCPlaybackReportError("coverage_snapshot_mismatch");
    if (!coverage.active_chunk) {
        if (report.delivery || report.request || report.first_tick_sequence ||
            !report.model_actions.empty() || report.reported_next_index != 0)
            throw RTCPlaybackReportError("coverage_chunk_mismatch");
        return;
    }
    if (!report.delivery || !report.request || !report.first_tick_sequence ||
        report.request->request_id != coverage.active_chunk->request_id)
        throw RTCPlaybackReportError("coverage_chunk_mismatch");
    if (*report.first_tick_sequence != coverage.active_chunk->first_tick_sequence ||
        report.reported_next_index != coverage.active_chunk->next_index ||
        report.model_actions.size() !=
            static_cast<std::size_t>(coverage.active_chunk->action_count -
                                     coverage.active_chunk->next_index))
        throw RTCPlaybackReportError("coverage_cursor_mismatch");
}
RTCContinuation validate_and_trim_rtc_report(const RTCPlaybackReport &report, std::int64_t now,
                                             std::int64_t latest_robot, double max_age_s,
                                             std::int64_t feedback_revision,
                                             std::int64_t clock_generation,
                                             const std::optional<DeliveryIdentity> &delivery,
                                             const std::optional<RequestIdentity> &request) {
    report.validate();
    nonnegative(now, "now_ns");
    nonnegative(latest_robot, "latest_possible_robot_ns");
    nonnegative(feedback_revision, "expected_feedback_revision");
    nonnegative(clock_generation, "expected_clock_mapping_generation");
    if (std::isnan(max_age_s) || max_age_s < 0.0)
        throw std::invalid_argument("max_age_s must be nonnegative");
    if (report.feedback_revision != feedback_revision)
        throw RTCPlaybackReportError("feedback_revision_mismatch");
    if (report.clock_mapping_generation != clock_generation)
        throw RTCPlaybackReportError("clock_mapping_generation_mismatch");
    if (report.delivery != delivery || report.request != request)
        throw RTCPlaybackReportError("active_chunk_mismatch");
    if (now < report.measured_ns)
        throw RTCPlaybackReportError("report_from_future");
    if (std::isfinite(max_age_s)) {
        const double age_limit = rounded_even(max_age_s * 1e9);
        if (!std::isfinite(age_limit))
            throw std::overflow_error("RTC age limit overflow");
        if (age_limit < std::ldexp(1.0, 63) &&
            now - report.measured_ns > static_cast<std::int64_t>(age_limit))
            throw RTCPlaybackReportError("report_expired");
    }
    if (!report.delivery || report.model_actions.empty())
        return report.continuation(ModelActions{});
    const auto first_suffix =
        narrow(static_cast<Wide>(*report.first_tick_sequence) + report.reported_next_index,
               "RTC sequence");
    const auto first_still_usable = report.schedule.first_tick_after(latest_robot);
    const auto skipped = static_cast<Wide>(first_still_usable) - first_suffix;
    const auto bounded_skip =
        std::clamp<Wide>(skipped, 0, static_cast<Wide>(report.model_actions.size()));
    const auto trim = static_cast<std::int64_t>(bounded_skip);
    return report.continuation(
        ModelActions(report.model_actions.begin() + trim, report.model_actions.end()));
}
void validate_report_against_contract(const ControlStreamContract &contract,
                                      const ActionCoverageSnapshot &coverage,
                                      const std::optional<RTCPlaybackReport> &rtc_report) {
    contract.validate();
    coverage.validate();
    if (coverage.tick_origin_ns != contract.tick_origin_ns ||
        coverage.actuation_rate_hz != contract.playback.actuation_rate_hz)
        throw std::invalid_argument("playback report differs from accepted schedule");
    if (coverage.next_tick_ns != contract.schedule().deadline(coverage.next_tick_sequence))
        throw std::invalid_argument("playback report has inconsistent tick deadline");
    if (coverage.last_attempted_sequence >= 0 &&
        contract.schedule().deadline(coverage.last_attempted_sequence) > coverage.observed_ns)
        throw std::invalid_argument("playback report contains an early pull or skip");
    if (coverage.active_chunk &&
        (coverage.active_chunk->action_count < 1 ||
         coverage.active_chunk->action_count > contract.playback.model.action_horizon))
        throw std::invalid_argument("playback report exceeds contracted action horizon");
    if (contract.playback.model.rtc_mode == std::optional<std::string>{"guided"}) {
        if (!rtc_report)
            throw std::invalid_argument("guided RTC requires original playback report");
        validate_rtc_report_matches_coverage(*rtc_report, coverage);
        const auto model_action_dim =
            contract.playback.model.model_action_dim.value_or(contract.playback.model.action_dim);
        for (const auto &row : rtc_report->model_actions)
            if (row.size() != static_cast<std::size_t>(model_action_dim))
                throw std::invalid_argument("RTC report differs from contracted model dimension");
    } else if (rtc_report && !rtc_report->model_actions.empty()) {
        throw std::invalid_argument("non-RTC contract cannot carry continuation");
    }
}

} // namespace gatekeeper::robot_protocol

namespace gatekeeper::robot_protocol {
void DeliveryAvailability::validate() const {
    if (state != "available" && state != "missing_feedback" && state != "pending_ack" &&
        state != "retired_session" && state != "stale_feedback")
        throw std::invalid_argument("unsupported delivery availability state");
    if (state == "available" && !feedback_revision)
        throw std::invalid_argument("available delivery requires feedback revision");
    if (state == "missing_feedback" && feedback_revision)
        throw std::invalid_argument("missing feedback cannot have a revision");
    if (state == "pending_ack" && !pending_delivery)
        throw std::invalid_argument("pending acknowledgement requires delivery identity");
    if (state != "pending_ack" && pending_delivery)
        throw std::invalid_argument("only pending ack may identify delivery");
    if (feedback_revision && *feedback_revision > INT64_MAX)
        throw std::invalid_argument("feedback revision exceeds int64");
    if (pending_delivery)
        pending_delivery->validate();
}
} // namespace gatekeeper::robot_protocol
