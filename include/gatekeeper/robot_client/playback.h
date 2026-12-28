/** @file playback.h
 * @brief Robot-side aligned action queue and playback feedback contracts.
 */

#pragma once

#include "gatekeeper/robot_client/playback_actions.h"
#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/rtc.h"

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace gatekeeper::robot_client {

/// @brief Result of consuming one scheduled robot action tick.
struct ActionPull {
    /// @brief Whether a row was returned, absent, or deliberately skipped.
    enum class Status {
        available,   ///< A usable action row was returned for this scheduled tick.
        unavailable, ///< No row was returned, and the tick was not explicitly skipped.
        skipped      ///< The scheduled tick was deliberately consumed without returning a row.
    };

    /// Outcome category for the requested tick.
    Status status{Status::unavailable};
    /// Robot-monotonic time at dequeue/skip.
    std::int64_t dequeued_ns{};
    /// Usable rows before consuming or skipping this tick.
    std::int64_t queue_depth_before{};
    /// Usable rows after the queue transition.
    std::int64_t queue_depth_after{};
    /// Request associated with the returned or elapsed action.
    std::string request_id;
    /// Source observation associated with the action.
    std::string source_id;
    /// Action metadata is present on an available pull. An unavailable or
    /// skipped tick can still advance the queue and report elapsed actions.
    std::optional<std::int64_t> action_index;
    /// Capture time for the returned row, if one was available.
    std::optional<std::int64_t> source_observed_ns;
    /// Queue installation time for the returned row, when present.
    /// Robot-monotonic install time, absent for an empty installation.
    std::optional<std::int64_t> enqueued_ns;
    /// Numeric action row for available pi-style playback.
    std::optional<robot_protocol::ActionVector> action;
    /// Monotonic queue transition identifier associated with this result.
    std::optional<std::int64_t> queue_transition_sequence;
    /// Rows discarded during this queue transition without being returned: rows
    /// whose scheduled ticks elapsed plus rows dropped for freshness. Includes the
    /// rows counted in stale_actions.
    std::int64_t elapsed_actions{};
    /// Request whose rows elapsed or were discarded as stale, when known. One
    /// transition only touches the active chunk, so both counts share it.
    std::string elapsed_request_id;
    /// Rows discarded by this pull because their source observation exceeded the
    /// chunk's freshness limit (ClientContract::max_action_age_ns).
    /// A nonzero value means this tick's row and the rest of its chunk were dropped
    /// and status is unavailable. A subset of elapsed_actions.
    std::int64_t stale_actions{};
};

/// @brief Client-contract drops accumulated by one stream's playback queue.
/// @details A freshness drop happens when a pull finds the active chunk's source
/// observation older than the chunk's freshness limit and discards the chunk's
/// remaining rows. A timing drop happens when a chunk arrives later than its
/// timing limit allows and is rejected instead of installed. Counts start at zero
/// when the queue is constructed.
struct ContractCounters {
    /// Compare counts structurally.
    friend bool operator==(const ContractCounters &, const ContractCounters &) = default;
    /// Chunks lost to the freshness limit: rejected at installation because no row
    /// could play in time, or installed and later discarded by a pull.
    std::uint64_t stale_chunks{};
    /// Rows discarded by pulls; the sum of ActionPull::stale_actions. Chunks rejected
    /// at installation add none, because their rows were never queued.
    std::uint64_t stale_actions{};
    /// Chunks rejected at installation because capture-to-install time exceeded
    /// ClientContract::max_observation_to_install_ns.
    std::uint64_t late_chunks{};
};

/// @brief Accepted row count and optional installation timestamp.
struct ActionEnqueue {
    /// Number of rows accepted by installation.
    std::int64_t accepted_actions{};
    /// Robot-monotonic time when accepted rows entered the active queue.
    std::optional<std::int64_t> enqueued_ns;
};

/// @brief Coverage and optional guided suffix captured from one queue state.
struct PlaybackFeedbackSnapshot {
    /// Current tick/chunk coverage.
    robot_protocol::ActionCoverageSnapshot coverage;
    /// Optional guided suffix captured with coverage.
    std::optional<robot_protocol::RTCPlaybackReport> rtc_report;
};

/// @brief Install result paired with feedback captured in the same queue transition.
struct PlaybackInstallFeedback {
    /// Acceptance count and install time.
    ActionEnqueue enqueue;
    /// Matching post-installation feedback.
    PlaybackFeedbackSnapshot feedback;
};

/// Owns one aligned action chunk and replaces only its unattempted future.
/// All timestamps and schedule calculations use the robot monotonic clock.
/// @brief Thread-safe owner of one stream's aligned, finite action chunk.
/// @details Replacement changes only the unattempted future suffix; consumed ticks stay consumed.
class AlignedActionQueue {
  public:
    /// @brief Construct from a negotiated control stream contract.
    explicit AlignedActionQueue(robot_protocol::ControlStreamContract contract);

    /// @brief Validate and install rows, returning the matching queue snapshot.
    /// @details A rejected chunk's rows never replace the active chunk. If it comes from a
    /// newer observation and its freshness limit is tighter, that limit also applies to the
    /// active chunk from then on. Feedback is captured under the same lock as the
    /// installation decision. `limits` are the chunk's
    /// effective freshness and timing limits, as echoed in its outcome; absent uses
    /// the queue contract's client contract. A chunk that arrives after its source's
    /// capture plus the timing limit is rejected as `timing_contract_exceeded`. One
    /// whose source is past the freshness limit now, or will be by the first tick the
    /// chunk could play, is rejected as `freshness_contract_exceeded`.
    [[nodiscard]] PlaybackInstallFeedback
    install(PlaybackActions actions, std::string request_id, std::string source_id,
            std::int64_t source_observed_ns, std::int64_t now_ns,
            std::optional<robot_protocol::RequestIdentity> request_identity = std::nullopt,
            std::optional<robot_protocol::DeliveryIdentity> delivery = std::nullopt,
            std::int64_t feedback_revision = 0, std::int64_t clock_mapping_generation = 0,
            std::optional<robot_protocol::ClientContract> limits = std::nullopt);

    /// @brief Consume the scheduled tick at the supplied robot-monotonic time.
    /// @details The deadline must match the configured schedule. At the next deadline
    /// the tick is skipped.
    [[nodiscard]] ActionPull pull(std::int64_t sequence, std::int64_t now_ns);
    /// @brief Consume a scripted tick with explicit time and optional late cutoff.
    /// @details Without a cutoff, any still-eligible tick may be consumed.
    [[nodiscard]] ActionPull pull(std::int64_t sequence, std::int64_t now_ns,
                                  std::int64_t scheduled_ns,
                                  std::optional<std::int64_t> next_deadline_ns = std::nullopt);
    /// @brief Mark a scheduled sequence attempted without returning an action.
    [[nodiscard]] ActionPull skip_tick(std::int64_t sequence, std::int64_t at_ns);
    /// @brief Capture coverage and optional RTC suffix under the queue mutex.
    PlaybackFeedbackSnapshot feedback_snapshot(std::int64_t observed_ns,
                                               std::int64_t feedback_revision = 0,
                                               std::int64_t clock_mapping_generation = 0) const;
    /// @brief Return client-contract drops accumulated since construction.
    [[nodiscard]] ContractCounters contract_counters() const;

  private:
    /// Request and revision jointly authorizing one installation ACK.
    struct DeliveryLink {
        /// Inference request that produced the associated action chunk.
        robot_protocol::RequestIdentity request;
        /// Per-stream delivery revision acknowledged after installation.
        robot_protocol::DeliveryIdentity delivery;
    };
    /// Currently installed finite chunk and its queue cursor.
    struct Chunk {
        /// Model-specific action rows accepted for playback.
        PlaybackActions actions;
        /// Request that produced these rows.
        std::string request_id;
        /// Observation source associated with the rows.
        std::string source_id;
        /// Robot-monotonic capture time of the source observation.
        std::int64_t source_observed_ns{};
        /// Robot-monotonic installation time.
        std::int64_t enqueued_ns{};
        /// First scheduled tick covered by this chunk.
        std::int64_t first_tick_sequence{};
        /// Index of the next unconsumed row.
        std::int64_t next_index{};
        /// Optional request/delivery identity required to ACK installation.
        std::optional<DeliveryLink> delivery_link;
        /// Effective limits for these rows. A newer request whose chunk was rejected can
        /// tighten the freshness limit after installation.
        robot_protocol::ClientContract limits;
    };
    /// Most recent successful action pull.
    struct Actuation {
        /// Capture time of the action's source observation.
        std::int64_t source_observed_ns;
        /// Robot-monotonic time at which the row was pulled.
        std::int64_t pull_ns;
    };
    /// Timing identity for the most recently completed chunk attempt.
    struct ChunkArrival {
        /// Request associated with the arrival.
        std::string request_id;
        /// Capture time of the source observation.
        std::int64_t source_observed_ns;
        /// Robot-monotonic arrival or installation attempt time.
        std::int64_t at_ns;
    };
    /// Attempt result; failed arrivals update this without replacing last_completed_.
    struct ChunkAttempt {
        /// Identity and timing of the attempted chunk.
        ChunkArrival arrival;
        /// Why the attempted chunk was rejected, if it was rejected.
        std::optional<std::string> rejection_reason;
    };
    ActionEnqueue install_locked(PlaybackActions actions, const std::string &request_id,
                                 const std::string &source_id, std::int64_t source_observed_ns,
                                 std::int64_t now_ns, std::optional<DeliveryLink> delivery_link,
                                 const robot_protocol::ClientContract &limits);
    /// Consume or skip one tick while mutex_ is held.
    ActionPull tick_locked(std::int64_t sequence, std::int64_t now_ns, bool skipped);
    /// Advance the cursor through sequence and report elapsed rows/source.
    std::pair<std::int64_t, std::string> advance_to_locked(std::int64_t sequence);
    /// Count of the active chunk's leading rows that are fresh at their ticks; requires active_.
    std::int64_t playable_end_locked() const;
    /// Build a guided suffix report from current queue state.
    std::optional<robot_protocol::RTCPlaybackReport>
    rtc_report_locked(std::int64_t measured_ns, std::int64_t feedback_revision,
                      std::int64_t clock_mapping_generation) const;
    /// Derive playback coverage while mutex_ is held.
    robot_protocol::ActionCoverageSnapshot coverage_locked(std::int64_t observed_ns) const;

    /// Validated schedule/model contract fixed for this queue lifetime.
    robot_protocol::ControlStreamContract contract_;
    /// Serializes queue installation, tick consumption, and feedback snapshots.
    mutable std::mutex mutex_;
    /// Current action chunk, absent before the first successful installation.
    std::optional<Chunk> active_;
    /// Highest pulled or skipped sequence; -1 means no tick was consumed.
    std::int64_t last_attempted_sequence_{-1};
    /// Current remaining usable row count.
    std::int64_t depth_{};
    /// Monotone identifier for queue state transitions.
    std::int64_t transition_sequence_{};
    /// Last action pull for refill/freshness feedback.
    std::optional<Actuation> last_actuation_;
    /// A rejected arrival updates the attempt. Successful installation alone
    /// updates the last completed chunk used by freshness and refill evidence.
    /// Last successful installation, used for freshness/refill evidence.
    std::optional<ChunkArrival> last_completed_;
    /// Most recent attempt, including rejected arrivals.
    std::optional<ChunkAttempt> last_attempt_;
    /// Whether any installed row has covered a scheduled tick.
    bool ever_covered_{};
    /// Client-contract drops observed by installs and pulls on this queue.
    ContractCounters contract_drops_{};
};

} // namespace gatekeeper::robot_client
