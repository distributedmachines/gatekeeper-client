/** @file playback.cpp
 * @brief Robot client playback implementation.
 */

#include "gatekeeper/robot_client/playback.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace gatekeeper::robot_client {
namespace {

using namespace robot_protocol;

/// @brief Return the selected model representation row count.
std::int64_t action_count(const PlaybackActions &actions) {
    if (actions.size() > static_cast<std::size_t>(INT64_MAX))
        throw std::overflow_error("action count exceeds int64");
    return static_cast<std::int64_t>(actions.size());
}

/// @brief Return the first tick at which a source is older than its freshness limit.
std::int64_t first_stale_tick(const ActionSchedule &schedule, std::int64_t source_observed_ns,
                              std::int64_t max_age_ns) {
    const auto cutoff =
        source_observed_ns > INT64_MAX - max_age_ns ? INT64_MAX : source_observed_ns + max_age_ns;
    return schedule.first_tick_after_unbounded(cutoff);
}

} // namespace

AlignedActionQueue::AlignedActionQueue(ControlStreamContract contract)
    : contract_(std::move(contract)) {
    validate_stream_contract(contract_);
}

PlaybackInstallFeedback
AlignedActionQueue::install(PlaybackActions actions, std::string request_id, std::string source_id,
                            std::int64_t source_observed_ns, std::int64_t now_ns,
                            std::optional<RequestIdentity> request_identity,
                            std::optional<DeliveryIdentity> delivery,
                            std::int64_t feedback_revision, std::int64_t clock_mapping_generation,
                            std::optional<ClientContract> limits) {
    actions.validate();
    if (limits)
        limits->validate();
    if (request_id.empty() || source_id.empty() || source_observed_ns < 0 || now_ns < 0 ||
        feedback_revision < 0 || clock_mapping_generation < 0)
        throw std::invalid_argument("invalid action installation metadata");
    if (action_count(actions) > contract_.playback.model.action_horizon)
        throw std::invalid_argument("action chunk exceeds contracted horizon");
    const auto expected_dimension = contract_.playback.model.action_dim;
    for (const auto &row : actions.actions)
        if (row.size() != static_cast<std::size_t>(expected_dimension))
            throw std::invalid_argument("action row differs from contracted dimension");
    if (contract_.playback.model.rtc_mode == std::optional<std::string>{"guided"} &&
        !actions.model_actions)
        throw std::invalid_argument("guided playback requires model-space actions");
    if (actions.model_actions) {
        const auto model_dimension =
            contract_.playback.model.model_action_dim.value_or(expected_dimension);
        for (const auto &row : *actions.model_actions)
            if (row.size() != static_cast<std::size_t>(model_dimension))
                throw std::invalid_argument("model action row differs from contracted dimension");
    }
    if (request_identity.has_value() != delivery.has_value())
        throw std::invalid_argument("RTC report identities must be supplied together");
    std::optional<DeliveryLink> delivery_link;
    if (request_identity) {
        request_identity->validate();
        delivery->validate();
        if (request_identity->request_id != request_id)
            throw std::invalid_argument("request identity differs from playback request id");
        if (delivery->control_stream_id != contract_.control_stream_id)
            throw std::invalid_argument("delivery belongs to another control stream");
        delivery_link = DeliveryLink{std::move(*request_identity), std::move(*delivery)};
    }

    std::lock_guard lock(mutex_);
    auto enqueue =
        install_locked(std::move(actions), request_id, source_id, source_observed_ns, now_ns,
                       std::move(delivery_link), limits.value_or(contract_.client_contract));
    return {enqueue,
            {coverage_locked(now_ns),
             rtc_report_locked(now_ns, feedback_revision, clock_mapping_generation)}};
}

ActionEnqueue
AlignedActionQueue::install_locked(PlaybackActions actions, const std::string &request_id,
                                   const std::string &source_id, std::int64_t source_observed_ns,
                                   std::int64_t now_ns, std::optional<DeliveryLink> delivery_link,
                                   const ClientContract &limits) {
    const auto schedule = contract_.schedule();
    std::optional<std::string> reason;
    if (active_ && source_observed_ns <= active_->source_observed_ns)
        reason = "older_observation";
    // Both times are nonnegative robot-monotonic values, so the difference cannot overflow.
    if (!reason && limits.max_observation_to_install_ns &&
        now_ns - source_observed_ns > *limits.max_observation_to_install_ns) {
        reason = "timing_contract_exceeded";
        ++contract_drops_.late_chunks;
    }

    /// Preserve the original, possibly negative anchor. Drop rows whose
    /// ticks elapsed before arrival without shifting the remaining rows.
    const auto first_tick = schedule.first_tick_after_unbounded(source_observed_ns);
    const auto next_tick =
        schedule.first_effective_sequence_at_arrival(now_ns, last_attempted_sequence_);
    // A source past its freshness limit now, or by the first tick this chunk could play,
    // only gets older, so none of its rows can play. Refuse it here instead of letting it
    // replace the active chunk and be discarded by the next pull. The current time matters
    // on its own because the next tick may already be due, with a deadline in the past.
    if (!reason && limits.max_action_age_ns &&
        (now_ns - source_observed_ns > *limits.max_action_age_ns ||
         std::max(first_tick, next_tick) >=
             first_stale_tick(schedule, source_observed_ns, *limits.max_action_age_ns))) {
        reason = "freshness_contract_exceeded";
        ++contract_drops_.stale_chunks;
    }
    const auto count = action_count(actions);
    (void)final_aligned_tick(first_tick, count);
    const auto expired_prefix = std::min(count, std::max<std::int64_t>(0, next_tick - first_tick));
    if (!reason && expired_prefix == count)
        reason = "all_action_ticks_elapsed";
    if (reason) {
        // The newest request states how old a played action may be from now on. The active
        // chunk comes from an even older source, so a tighter limit binds it too: otherwise
        // refusing this chunk would leave older rows playing. A looser limit changes nothing,
        // and an out-of-order answer does not speak for the newest request.
        if (active_ && source_observed_ns > active_->source_observed_ns &&
            limits.max_action_age_ns) {
            auto &active_age = active_->limits.max_action_age_ns;
            active_age = std::min(active_age.value_or(INT64_MAX), *limits.max_action_age_ns);
        }
        last_attempt_ = ChunkAttempt{{request_id, source_observed_ns, now_ns}, std::move(reason)};
        return {0, std::nullopt};
    }

    (void)advance_to_locked(next_tick);
    const auto accepted = count - expired_prefix;
    depth_ = accepted;
    if (transition_sequence_ == INT64_MAX)
        throw std::overflow_error("playback transition sequence overflow");
    ++transition_sequence_;
    active_ = Chunk{std::move(actions),
                    request_id,
                    source_id,
                    source_observed_ns,
                    now_ns,
                    first_tick,
                    expired_prefix,
                    std::move(delivery_link),
                    limits};
    last_completed_ = ChunkArrival{request_id, source_observed_ns, now_ns};
    last_attempt_ = ChunkAttempt{*last_completed_, std::nullopt};
    ever_covered_ = true;
    return {accepted, now_ns};
}

std::pair<std::int64_t, std::string> AlignedActionQueue::advance_to_locked(std::int64_t sequence) {
    if (!active_)
        return {0, {}};
    ChunkCoverage coverage{active_->request_id, active_->source_observed_ns,
                           active_->first_tick_sequence, action_count(active_->actions),
                           active_->next_index};
    const auto target = advanced_index(coverage, sequence);
    const auto elapsed = target - active_->next_index;
    if (elapsed) {
        active_->next_index = target;
        depth_ -= elapsed;
    }
    const auto request_id = elapsed ? active_->request_id : std::string{};
    if (active_->next_index == coverage.action_count)
        active_.reset();
    return {elapsed, request_id};
}

ActionPull AlignedActionQueue::tick_locked(std::int64_t sequence, std::int64_t now_ns,
                                           bool skipped) {
    const auto schedule = contract_.schedule();
    if (sequence < 0 || now_ns < 0 || now_ns < schedule.deadline(sequence))
        throw std::invalid_argument("playback tick is invalid or before its deadline");
    if (sequence <= last_attempted_sequence_)
        throw std::invalid_argument("actuation ticks must be attempted in sequence");
    if (skipped && sequence == INT64_MAX)
        throw std::overflow_error("action sequence overflow");
    const auto before = depth_;
    /// The first advance accounts for unattempted ticks. An explicit skip
    /// also consumes the row aligned to the requested tick, if there is one.
    auto [elapsed, elapsed_request] = advance_to_locked(sequence);
    if (skipped) {
        auto [extra, extra_request] = advance_to_locked(sequence + 1);
        if (extra > INT64_MAX - elapsed)
            throw std::overflow_error("elapsed action count overflow");
        elapsed += extra;
        if (elapsed_request.empty())
            elapsed_request = std::move(extra_request);
    }
    last_attempted_sequence_ = sequence;
    if (skipped || !active_ || sequence < active_->first_tick_sequence ||
        sequence - active_->first_tick_sequence < active_->next_index) {
        if (elapsed) {
            if (transition_sequence_ == INT64_MAX)
                throw std::overflow_error("playback transition sequence overflow");
            ++transition_sequence_;
        }
        return {skipped ? ActionPull::Status::skipped : ActionPull::Status::unavailable,
                now_ns,
                before,
                depth_,
                {},
                {},
                std::nullopt,
                std::nullopt,
                std::nullopt,
                std::nullopt,
                elapsed ? std::optional{transition_sequence_} : std::nullopt,
                elapsed,
                elapsed_request,
                0};
    }

    auto &chunk = *active_;
    const auto max_age = chunk.limits.max_action_age_ns;
    if (max_age && now_ns > chunk.source_observed_ns &&
        chunk.source_observed_ns <= INT64_MAX - *max_age &&
        now_ns > chunk.source_observed_ns + *max_age) {
        if (transition_sequence_ == INT64_MAX)
            throw std::overflow_error("playback transition sequence overflow");
        /// Stale rows count toward elapsed like any other discarded row; stale_actions
        /// reports the freshness subset so the application can tell the causes apart.
        const auto stale = action_count(chunk.actions) - chunk.next_index;
        chunk.next_index += stale;
        depth_ -= stale;
        elapsed += stale;
        if (elapsed_request.empty())
            elapsed_request = chunk.request_id;
        active_.reset();
        ++transition_sequence_;
        /// Unsigned session counters cannot realistically wrap: each drop is at
        /// most one contracted horizon of rows.
        ++contract_drops_.stale_chunks;
        contract_drops_.stale_actions += static_cast<std::uint64_t>(stale);
        return {ActionPull::Status::unavailable,
                now_ns,
                before,
                depth_,
                {},
                {},
                std::nullopt,
                std::nullopt,
                std::nullopt,
                std::nullopt,
                transition_sequence_,
                elapsed,
                elapsed_request,
                stale};
    }

    const auto index = sequence - chunk.first_tick_sequence;
    if (index != chunk.next_index)
        throw std::logic_error("aligned action cursor differs from tick index");
    const auto action = chunk.actions.actions[static_cast<std::size_t>(index)];
    const auto request_id = chunk.request_id;
    const auto source_id = chunk.source_id;
    const auto source_observed_ns = chunk.source_observed_ns;
    const auto enqueued_ns = chunk.enqueued_ns;
    ++chunk.next_index;
    --depth_;
    last_actuation_ = Actuation{source_observed_ns, now_ns};
    if (transition_sequence_ == INT64_MAX)
        throw std::overflow_error("playback transition sequence overflow");
    ++transition_sequence_;
    if (chunk.next_index == action_count(chunk.actions))
        active_.reset();
    return {ActionPull::Status::available,
            now_ns,
            before,
            depth_,
            request_id,
            source_id,
            index,
            source_observed_ns,
            enqueued_ns,
            action,
            transition_sequence_,
            elapsed,
            elapsed_request,
            0};
}

ActionPull AlignedActionQueue::pull(std::int64_t sequence, std::int64_t now_ns) {
    std::lock_guard lock(mutex_);
    const bool late = sequence < INT64_MAX && now_ns >= contract_.schedule().deadline(sequence + 1);
    return tick_locked(sequence, now_ns, late);
}

ActionPull AlignedActionQueue::pull(std::int64_t sequence, std::int64_t now_ns,
                                    std::int64_t scheduled_ns,
                                    std::optional<std::int64_t> next_deadline_ns) {
    std::lock_guard lock(mutex_);
    const auto schedule = contract_.schedule();
    if (schedule.deadline(sequence) != scheduled_ns)
        throw std::invalid_argument("aligned action tick differs from configured schedule");
    return tick_locked(sequence, now_ns, next_deadline_ns && now_ns >= *next_deadline_ns);
}

ActionPull AlignedActionQueue::skip_tick(std::int64_t sequence, std::int64_t at_ns) {
    std::lock_guard lock(mutex_);
    return tick_locked(sequence, at_ns, true);
}

std::int64_t AlignedActionQueue::playable_end_locked() const {
    const auto count = action_count(active_->actions);
    if (!active_->limits.max_action_age_ns)
        return count;
    const auto first_stale = first_stale_tick(contract_.schedule(), active_->source_observed_ns,
                                              *active_->limits.max_action_age_ns);
    return std::min(count, std::max<std::int64_t>(0, first_stale - active_->first_tick_sequence));
}

std::optional<RTCPlaybackReport>
AlignedActionQueue::rtc_report_locked(std::int64_t measured_ns, std::int64_t feedback_revision,
                                      std::int64_t clock_mapping_generation) const {
    const auto schedule = contract_.schedule();
    // The report must describe the same rows as coverage, which leaves out rows that will be
    // stale by their tick. The peer rejects a report whose suffix differs.
    const auto playable_end = active_ ? playable_end_locked() : 0;
    if (!active_ || active_->next_index >= playable_end)
        return RTCPlaybackReport{std::nullopt,
                                 std::nullopt,
                                 {},
                                 std::nullopt,
                                 0,
                                 measured_ns,
                                 feedback_revision,
                                 clock_mapping_generation,
                                 schedule};
    if (!active_->delivery_link || !active_->actions.model_actions)
        return std::nullopt;
    const auto &rows = *active_->actions.model_actions;
    ModelActions suffix(rows.begin() + active_->next_index, rows.begin() + playable_end);
    return RTCPlaybackReport{active_->delivery_link->delivery,
                             active_->delivery_link->request,
                             std::move(suffix),
                             active_->first_tick_sequence,
                             active_->next_index,
                             measured_ns,
                             feedback_revision,
                             clock_mapping_generation,
                             schedule};
}

ActionCoverageSnapshot AlignedActionQueue::coverage_locked(std::int64_t observed_ns) const {
    const auto schedule = contract_.schedule();
    const auto next_sequence = last_attempted_sequence_ + 1;
    ActionCoverageSnapshot snapshot;
    snapshot.observed_ns = observed_ns;
    snapshot.tick_origin_ns = contract_.tick_origin_ns;
    snapshot.actuation_rate_hz = contract_.playback.actuation_rate_hz;
    snapshot.last_attempted_sequence = last_attempted_sequence_;
    snapshot.next_tick_sequence = next_sequence;
    snapshot.next_tick_ns = schedule.deadline(next_sequence);
    if (active_) {
        const auto fresh_count = playable_end_locked();
        if (active_->next_index < fresh_count) {
            snapshot.set_active_chunk({active_->request_id, active_->source_observed_ns,
                                       active_->first_tick_sequence, fresh_count,
                                       active_->next_index});
        }
    }
    if (last_actuation_) {
        snapshot.last_actuated_source_observed_ns = last_actuation_->source_observed_ns;
        snapshot.last_actuated_pull_ns = last_actuation_->pull_ns;
    }
    if (last_completed_) {
        snapshot.last_completed_request_id = last_completed_->request_id;
        snapshot.last_completed_source_observed_ns = last_completed_->source_observed_ns;
        snapshot.last_completed_enqueue_ns = last_completed_->at_ns;
    }
    if (last_attempt_) {
        snapshot.last_chunk_request_id = last_attempt_->arrival.request_id;
        snapshot.last_chunk_source_observed_ns = last_attempt_->arrival.source_observed_ns;
        snapshot.last_chunk_completion_ns = last_attempt_->arrival.at_ns;
        snapshot.last_chunk_reason = last_attempt_->rejection_reason;
    }
    snapshot.ever_covered = ever_covered_;
    return snapshot;
}

ContractCounters AlignedActionQueue::contract_counters() const {
    std::lock_guard lock(mutex_);
    return contract_drops_;
}

PlaybackFeedbackSnapshot
AlignedActionQueue::feedback_snapshot(std::int64_t observed_ns, std::int64_t feedback_revision,
                                      std::int64_t clock_mapping_generation) const {
    if (observed_ns < 0 || feedback_revision < 0 || clock_mapping_generation < 0)
        throw std::invalid_argument("invalid playback feedback metadata");
    std::lock_guard lock(mutex_);
    return {coverage_locked(observed_ns),
            rtc_report_locked(observed_ns, feedback_revision, clock_mapping_generation)};
}

} // namespace gatekeeper::robot_client
