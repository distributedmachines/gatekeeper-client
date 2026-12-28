/** @file coverage.h
 * @brief Robot protocol coverage value types and operations.
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace gatekeeper::robot_protocol {

/// @brief Integer-nanosecond action tick schedule in one monotonic clock domain.
struct ActionSchedule {
    /// Integer nanosecond deadlines use ties-to-even rounding, matching Python.
    /// Timestamp of sequence zero in the schedule clock domain.
    std::int64_t origin_ns{};
    /// Positive finite tick frequency.
    double rate_hz{};
    /// @brief Structural equality.
    bool operator==(const ActionSchedule &) const = default;
    /// @brief Require finite positive rate and representable schedule.
    void validate() const;
    /// @brief Return the ties-to-even rounded deadline for a tick sequence.
    /// @throws std::overflow_error when the result leaves int64 nanoseconds.
    std::int64_t deadline(std::int64_t sequence) const;
    /// @brief Find the first tick strictly after time with checked sequence bounds.
    std::int64_t first_tick_after(std::int64_t timestamp_ns) const;
    /// @brief Find the mathematical first tick after time without sequence clipping.
    std::int64_t first_tick_after_unbounded(std::int64_t timestamp_ns) const;
    /// @brief Find the first unattempted tick still eligible at chunk arrival.
    std::int64_t first_effective_sequence_at_arrival(std::int64_t arrival_ns,
                                                     std::int64_t last_attempted_sequence) const;
};

/// @brief Cursor and source identity for the active finite action chunk.
struct ChunkCoverage {
    /// Request that produced this action chunk.
    std::string request_id;
    /// Source capture time in the schedule's robot clock domain.
    std::int64_t source_observed_ns{};
    /// Sequence aligned to the first row of the chunk.
    std::int64_t first_tick_sequence{};
    /// Total rows in the chunk.
    std::int64_t action_count{};
    /// Actions before next_index have already been consumed by pull or skip.
    /// Index of the next row not consumed by pull or skip.
    std::int64_t next_index{};
    /// @brief Structural equality.
    bool operator==(const ChunkCoverage &) const = default;
    /// @brief Check identity, alignment, row count, and cursor bounds.
    void validate() const;
    /// No aligned/usable sequence is returned for an empty or exhausted chunk.
    /// @brief Last sequence backed by this chunk, or absent when empty.
    std::optional<std::int64_t> last_aligned_sequence() const;
    /// @brief First unconsumed backed sequence, or absent when exhausted.
    std::optional<std::int64_t> first_usable_sequence() const;
};

/// @brief Compute the last sequence covered by a nonempty chunk.
std::optional<std::int64_t> final_aligned_tick(std::int64_t first_tick_sequence,
                                               std::int64_t action_count);
/// @brief Return the chunk cursor after advancing through a sequence.
std::int64_t advanced_index(const ChunkCoverage &chunk, std::int64_t sequence);

/// @brief Validated playback state observed at one robot-monotonic instant.
/// @details Optional event fields remain independent because events arrive at different times.
struct ActionCoverageSnapshot {
    /// Robot-monotonic instant at which this snapshot was sampled.
    std::int64_t observed_ns{};
    /// Robot-monotonic time assigned to tick sequence zero.
    std::int64_t tick_origin_ns{};
    /// Tick frequency used for all derived deadlines.
    double actuation_rate_hz{};
    /// -1 means no pull/skip has yet advanced the cursor.
    /// Last pulled or skipped sequence; -1 means none.
    std::int64_t last_attempted_sequence{-1};
    /// Next scheduled sequence after all attempts.
    std::int64_t next_tick_sequence{};
    /// Deadline for next_tick_sequence in robot monotonic time.
    std::int64_t next_tick_ns{};
    /// Active chunk, absent when no chunk currently backs playback.
    std::optional<ChunkCoverage> active_chunk;
    /// @brief Last scheduled tick currently backed by an action.
    std::optional<std::int64_t> current_last_covered_sequence;
    /// @brief Deadline of the last currently covered tick.
    std::optional<std::int64_t> current_last_covered_ns;
    /// Number of queued rows remaining usable under freshness limits.
    std::int64_t queued_usable_action_count{};
    /// Remaining covered ticks after applying the current schedule.
    std::int64_t runway_ticks{};
    /// Absent actuation/completion/chunk fields mean those events have not
    /// occurred in the retained snapshot.
    std::optional<std::int64_t> last_actuated_source_observed_ns;
    /// @brief Robot time at which the last action was pulled.
    std::optional<std::int64_t> last_actuated_pull_ns;
    /// @brief Most recently installed request.
    std::optional<std::string> last_completed_request_id;
    /// @brief Capture time of the last successful installation.
    std::optional<std::int64_t> last_completed_source_observed_ns;
    /// @brief Robot time when the last successful chunk was installed.
    std::optional<std::int64_t> last_completed_enqueue_ns;
    /// @brief Request for the most recently attempted chunk.
    std::optional<std::string> last_chunk_request_id;
    /// @brief Capture time of the most recently attempted chunk.
    std::optional<std::int64_t> last_chunk_source_observed_ns;
    /// @brief Robot time when the latest chunk attempt finished.
    std::optional<std::int64_t> last_chunk_completion_ns;
    /// @brief Optional rejection reason for the latest attempt.
    std::optional<std::string> last_chunk_reason;
    /// Whether any action row has ever covered a scheduled tick.
    bool ever_covered{};

    /// @brief Structural equality.
    bool operator==(const ActionCoverageSnapshot &) const = default;
    /// @brief Check schedule, cursor, optional events, and derived coverage.
    void validate() const;
    /// Use the snapshot schedule and next tick to compute coverage for the installed chunk.
    /// @brief Set active chunk and derive its coverage under this snapshot schedule.
    void set_active_chunk(ChunkCoverage chunk);
};

} // namespace gatekeeper::robot_protocol
