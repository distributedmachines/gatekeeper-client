/** @file playback_client.cpp
 * @brief Playback-owning robot client implementation.
 */

#include "gatekeeper/robot_client/playback_client.h"

#include "client_core.h"
#include "stream_delivery.h"

#include <algorithm>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

namespace gatekeeper::robot_client {
namespace {

using namespace robot_protocol;

/// Longest single sleep in run(), so cancellation and failures are noticed promptly.
constexpr std::int64_t max_loop_sleep_ns = 5'000'000;

/// @brief Why a stream has had nothing to play since its last installation.
struct Starvation {
    PullMiss miss;                     ///< Reason reported for misses until the next install.
    std::optional<std::string> detail; ///< Rejection reason, for rejected chunks.
};

/// @brief Map a chunk's rejection reason to the miss it causes.
PullMiss miss_for_rejection(const std::optional<std::string> &reason) {
    if (reason == "timing_contract_exceeded")
        return PullMiss::timing_contract;
    if (reason == "freshness_contract_exceeded")
        return PullMiss::freshness_contract;
    return PullMiss::chunk_rejected;
}

/// @brief Installs completed chunks into one aligned queue per stream.
/// @details The core serializes feedback() and deliver() under its delivery
/// lock, and PlaybackClient pulls under the same lock, so per-stream state needs no
/// lock of its own. Counters are also guarded by `counters_mutex` for snapshot().
class QueueDelivery final : public detail::StreamDelivery {
  public:
    /// Per-stream queue and miss attribution.
    struct Stream {
        std::unique_ptr<AlignedActionQueue> queue; ///< Playback for the stream.
        ActionSchedule schedule;                   ///< Negotiated tick schedule.
        bool installed{};                          ///< Whether any chunk was installed.
        std::optional<Starvation> starvation;      ///< Cause of misses since the last install.
        std::int64_t next_tick{};                  ///< First tick not yet consumed.
        std::optional<std::int64_t> last_slot_ns;  ///< Last observation slot run() used.
        PullCounters counters;                     ///< Guarded by counters_mutex.
    };

    /// @brief Build one queue per configured stream.
    explicit QueueDelivery(const std::vector<ControlStreamContract> &contracts) {
        for (const auto &contract : contracts)
            streams_.emplace(contract.control_stream_id,
                             Stream{std::make_unique<AlignedActionQueue>(contract),
                                    contract.schedule(),
                                    false,
                                    std::nullopt,
                                    0,
                                    std::nullopt,
                                    {}});
    }

    PlaybackFeedbackSnapshot feedback(const std::string &stream, std::int64_t now_ns,
                                      std::int64_t revision, std::int64_t generation) override {
        return streams_.at(stream).queue->feedback_snapshot(now_ns, revision, generation);
    }

    PlaybackInstallFeedback deliver(const std::string &stream, const PlaybackActions &actions,
                                    const wire::Outcome &outcome, std::int64_t now_ns,
                                    std::int64_t revision, std::int64_t generation) override {
        auto &state = streams_.at(stream);
        auto result = state.queue->install(
            actions, outcome.request.request_id, outcome.observation.source_id(),
            outcome.source_observed_ns, now_ns, outcome.request, outcome.delivery, revision,
            generation, outcome.client_contract);
        if (result.enqueue.accepted_actions > 0) {
            state.installed = true;
            state.starvation.reset();
        } else {
            const auto reason = result.feedback.coverage.last_chunk_reason;
            state.starvation = Starvation{miss_for_rejection(reason), reason};
        }
        return result;
    }

    /// @brief Return a stream's state; throws std::out_of_range for unknown streams.
    Stream &stream(std::string_view id) {
        const auto found = streams_.find(id);
        if (found == streams_.end())
            throw std::out_of_range("unknown control stream");
        return found->second;
    }

    /// @brief Whether installed rows are left that will still be fresh at their tick.
    static bool has_playable_rows(const Stream &state, std::int64_t now_ns) {
        return state.queue->feedback_snapshot(now_ns).coverage.active_chunk.has_value();
    }

    /// @brief Classify one consumed tick and count it; delivery lock must be held.
    void record(Stream &state, ControlPull &result, bool requested_skip) {
        const auto &pull = result.pull;
        if (pull.status == ActionPull::Status::available) {
            result.miss = PullMiss::none;
        } else if (pull.status == ActionPull::Status::skipped) {
            result.miss = requested_skip ? PullMiss::skipped : PullMiss::late_tick;
        } else if (pull.stale_actions > 0) {
            state.starvation = Starvation{PullMiss::freshness_contract, std::nullopt};
            result.miss = PullMiss::freshness_contract;
        } else if (state.starvation) {
            result.miss = state.starvation->miss;
            result.miss_detail = state.starvation->detail;
        } else {
            result.miss = state.installed ? PullMiss::queue_empty : PullMiss::awaiting_first_chunk;
        }
        state.next_tick = std::max(state.next_tick, result.tick + 1);
        std::lock_guard lock(counters_mutex);
        auto &counts = state.counters;
        switch (result.miss) {
        case PullMiss::none:
            ++counts.available;
            break;
        case PullMiss::awaiting_first_chunk:
            ++counts.awaiting_first_chunk;
            break;
        case PullMiss::queue_empty:
            ++counts.queue_empty;
            break;
        case PullMiss::freshness_contract:
            ++counts.freshness_contract;
            break;
        case PullMiss::timing_contract:
            ++counts.timing_contract;
            break;
        case PullMiss::chunk_rejected:
            ++counts.chunk_rejected;
            break;
        case PullMiss::late_tick:
            ++counts.late_tick;
            break;
        case PullMiss::skipped:
            ++counts.skipped;
            break;
        }
    }

    /// @brief Copy every stream's tick and contract counters.
    void snapshot(PlaybackClientSnapshot &result) const {
        // Queue counters take each queue's own mutex; never nest it in counters_mutex.
        for (const auto &[id, state] : streams_)
            result.contracts.emplace(id, state.queue->contract_counters());
        std::lock_guard lock(counters_mutex);
        for (const auto &[id, state] : streams_)
            result.pulls.emplace(id, state.counters);
    }

    /// Guards every stream's counters for snapshot().
    mutable std::mutex counters_mutex;

  private:
    /// Fixed at construction; only stream contents change.
    std::map<std::string, Stream, std::less<>> streams_;
};

} // namespace

const char *to_string(PullMiss miss) noexcept {
    switch (miss) {
    case PullMiss::none:
        return "none";
    case PullMiss::awaiting_first_chunk:
        return "awaiting_first_chunk";
    case PullMiss::queue_empty:
        return "queue_empty";
    case PullMiss::freshness_contract:
        return "freshness_contract";
    case PullMiss::timing_contract:
        return "timing_contract";
    case PullMiss::chunk_rejected:
        return "chunk_rejected";
    case PullMiss::late_tick:
        return "late_tick";
    case PullMiss::skipped:
        return "skipped";
    }
    return "unknown";
}

/// @brief The client core, the playback queues and the per-tick hook.
struct PlaybackClient::Impl {
    /// Per-tick observer from the configuration.
    std::function<void(const ControlPull &)> on_pull;
    /// One playback queue per stream, filled by the core's outcome worker.
    QueueDelivery delivery;
    /// Connection, publication and acknowledgements. Declared last so its worker is
    /// joined before the queues it installs into are destroyed.
    detail::ClientCore core;

    /// @brief Build the queues, then validate the options and build the core.
    explicit Impl(PlaybackClientConfig config)
        : on_pull(std::move(config.on_pull)), delivery(config.connection.streams),
          core(std::move(config.connection), delivery, false) {}

    /// @brief Whether a stream still has rows to play.
    bool has_playable_rows(std::string_view stream_id) {
        const auto &state = delivery.stream(stream_id);
        bool playable = false;
        core.with_delivery_lock([&](std::int64_t now_ns) {
            playable = QueueDelivery::has_playable_rows(state, now_ns);
        });
        return playable;
    }

    /// @brief Throw the client's failure once the stream has nothing left to play.
    void raise_if_failed_and_drained(std::string_view stream_id) {
        if (const auto failure = core.failure(); !failure.empty() && !has_playable_rows(stream_id))
            throw std::runtime_error(failure);
    }
};

PlaybackClient::PlaybackClient(PlaybackClientConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

PlaybackClient::~PlaybackClient() = default;

SessionIdentity PlaybackClient::connect() {
    return impl_->core.connect();
}

std::vector<ControlStreamContract> PlaybackClient::contracts() const {
    return impl_->core.contracts();
}

std::uint64_t PlaybackClient::send(std::string_view stream_id,
                                   const PreparedObservation &observation,
                                   const ClientContract &contract) {
    return impl_->core.send(stream_id, observation.payload_, observation.capture_ns(), false,
                            contract);
}

std::uint64_t PlaybackClient::send(std::string_view stream_id, wire::Object observation,
                                   std::int64_t capture_ns, const ClientContract &contract) {
    return impl_->core.send(stream_id, std::move(observation), capture_ns, true, contract);
}

bool PlaybackClient::publish_feedback(std::string_view stream_id) {
    return impl_->core.publish_feedback(stream_id);
}

ControlPull PlaybackClient::pull_action(std::string_view stream_id, std::int64_t tick) {
    impl_->raise_if_failed_and_drained(stream_id);
    return consume(stream_id, tick, std::nullopt, false);
}

ControlPull PlaybackClient::skip_tick(std::string_view stream_id, std::int64_t tick,
                                      std::int64_t at_ns) {
    impl_->raise_if_failed_and_drained(stream_id);
    return consume(stream_id, tick, at_ns, true);
}

ControlPull PlaybackClient::consume(std::string_view stream_id, std::int64_t tick,
                                    std::optional<std::int64_t> skip_at_ns, bool requested_skip) {
    auto &state = impl_->delivery.stream(stream_id);
    ControlPull result{std::string(stream_id), tick, state.schedule.deadline(tick), {}, {}, {}};
    impl_->core.with_delivery_lock([&](std::int64_t now_ns) {
        result.pull = skip_at_ns ? state.queue->skip_tick(tick, *skip_at_ns)
                                 : state.queue->pull(tick, now_ns);
        impl_->delivery.record(state, result, requested_skip);
    });
    if (impl_->on_pull)
        impl_->on_pull(result);
    return result;
}

ControlLoopReport PlaybackClient::run(const ControlLoop &loop) {
    /// Publication progress for one observation schedule.
    struct Publisher {
        const ObservationSchedule *schedule;      ///< Caller-owned timing and callback.
        std::uint64_t index{};                    ///< Next observation slot.
        std::optional<PreparedObservation> ready; ///< Prepared value awaiting its time.
        bool prepared{};                          ///< The current slot was prepared.

        /// Publication time of the current slot; INT64_MAX past the representable range.
        std::int64_t publish_at() const {
            const auto step = static_cast<std::int64_t>(index);
            if (step > (INT64_MAX - schedule->first_publish_ns) / schedule->period_ns)
                return INT64_MAX;
            return schedule->first_publish_ns + step * schedule->period_ns;
        }

        /// Move forward to the slot at or just before `at_ns`, never backward, and return
        /// how many slots that passed over.
        std::uint64_t advance_to(std::int64_t at_ns) {
            const auto from = index;
            if (at_ns > schedule->first_publish_ns)
                index = std::max(index,
                                 static_cast<std::uint64_t>((at_ns - schedule->first_publish_ns) /
                                                            schedule->period_ns));
            return index - from;
        }
    };
    /// Next tick for one stream.
    struct Ticker {
        std::string stream;             ///< Stream ID.
        const ActionSchedule *schedule; ///< Owned by the delivery.
        std::int64_t tick{};            ///< Next tick to consume.
    };

    std::vector<Publisher> publishers;
    std::set<std::string, std::less<>> published_streams;
    for (const auto &source : loop.observations) {
        impl_->delivery.stream(source.control_stream_id);
        if (source.first_publish_ns < 0 || source.period_ns <= 0 || source.prepare_lead_ns < 0 ||
            !source.prepare)
            throw std::invalid_argument("observation schedules need a nonnegative first time and "
                                        "lead, a positive period and prepare");
        if (!published_streams.insert(source.control_stream_id).second)
            throw std::invalid_argument("each stream may have one observation schedule");
        publishers.push_back({&source, 0, std::nullopt, false});
    }
    std::vector<Ticker> tickers;
    const auto streams = impl_->core.contracts();
    // Read where each stream left off under the lock that updates it.
    impl_->core.with_delivery_lock([&](std::int64_t start) {
        for (auto &publisher : publishers) {
            const auto &last =
                impl_->delivery.stream(publisher.schedule->control_stream_id).last_slot_ns;
            if (last && *last >= publisher.schedule->first_publish_ns) {
                (void)publisher.advance_to(*last);
                ++publisher.index;
            }
            // Slots due before this run are not its misses.
            (void)publisher.advance_to(start);
        }
        for (const auto &contract : streams) {
            auto &state = impl_->delivery.stream(contract.control_stream_id);
            const auto due = std::max<std::int64_t>(
                0, state.schedule.first_tick_after_unbounded(std::max<std::int64_t>(start, 1) - 1));
            tickers.push_back(
                {contract.control_stream_id, &state.schedule, std::max(state.next_tick, due)});
        }
    });
    if (tickers.empty())
        throw std::logic_error("control loop requires a connected client");

    ControlLoopReport report;
    const auto take = [&](Ticker &ticker, std::int64_t now, bool late) {
        // Not pull_action(): after a failure, a drained stream must not stop the others.
        const auto result =
            consume(ticker.stream, ticker.tick, late ? std::optional(now) : std::nullopt, false);
        ++ticker.tick;
        ++report.ticks;
        if (loop.actuate)
            loop.actuate(result);
    };
    // After a failure the loop stops observing but plays every stream's remaining rows.
    std::string failure;
    for (;;) {
        if (failure.empty())
            failure = impl_->core.failure();
        if (!failure.empty() && std::ranges::none_of(tickers, [&](const Ticker &ticker) {
                return impl_->has_playable_rows(ticker.stream);
            }))
            break;
        if (loop.keep_running && !loop.keep_running()) {
            report.cancelled = true;
            break;
        }
        auto now = impl_->core.now();
        if (now >= loop.end_ns) {
            // Ticks due before the end are still owed a result, but it is too late to play them.
            for (auto &ticker : tickers)
                while (ticker.schedule->deadline(ticker.tick) < loop.end_ns)
                    take(ticker, impl_->core.now(), true);
            for (auto &publisher : publishers) {
                report.missed_observations += publisher.advance_to(loop.end_ns - 1);
                if (publisher.publish_at() < loop.end_ns)
                    ++report.missed_observations;
            }
            break;
        }
        std::int64_t wake = loop.end_ns;
        for (auto &publisher : publishers) {
            if (!failure.empty())
                break;
            const auto &source = *publisher.schedule;
            // Skip slots missed during a stall; only the latest is useful.
            if (!publisher.prepared)
                report.missed_observations += publisher.advance_to(now);
            auto publish_at = publisher.publish_at();
            if (publish_at >= loop.end_ns)
                continue;
            const auto prepare_at = publish_at - std::min(source.prepare_lead_ns, publish_at);
            if (!publisher.prepared && now >= prepare_at) {
                publisher.ready = source.prepare(publisher.index, publish_at);
                publisher.prepared = true;
                now = impl_->core.now();
            }
            if (publisher.prepared && now >= publish_at) {
                impl_->core.with_delivery_lock([&](std::int64_t) {
                    impl_->delivery.stream(source.control_stream_id).last_slot_ns = publish_at;
                });
                if (publisher.ready) {
                    try {
                        (void)send(source.control_stream_id, *publisher.ready);
                        ++report.published;
                    } catch (const UnsentQueueFull &) {
                        // The socket is behind, not gone: lose this slot and keep playing.
                        ++report.missed_observations;
                    } catch (const std::runtime_error &error) {
                        // The connection can drop before the client records its failure.
                        failure = error.what();
                    }
                }
                publisher.ready.reset();
                publisher.prepared = false;
                ++publisher.index;
                publish_at = publisher.publish_at();
                now = impl_->core.now();
            }
            if (publish_at < loop.end_ns)
                wake =
                    std::min(wake, publisher.prepared
                                       ? publish_at
                                       : publish_at - std::min(source.prepare_lead_ns, publish_at));
        }
        for (auto &ticker : tickers) {
            const auto deadline = ticker.schedule->deadline(ticker.tick);
            if (deadline >= loop.end_ns)
                continue;
            now = impl_->core.now();
            if (deadline > now) {
                wake = std::min(wake, deadline);
                continue;
            }
            take(ticker, now, now >= ticker.schedule->deadline(ticker.tick + 1));
            wake = std::min(wake, ticker.schedule->deadline(ticker.tick));
        }
        now = impl_->core.now();
        if (wake > now)
            std::this_thread::sleep_for(
                std::chrono::nanoseconds(std::min(wake - now, max_loop_sleep_ns)));
    }
    if (!failure.empty())
        throw std::runtime_error(failure);
    return report;
}

bool PlaybackClient::close(std::chrono::milliseconds timeout) {
    return impl_->core.close(timeout);
}

PlaybackClientSnapshot PlaybackClient::snapshot() const {
    PlaybackClientSnapshot result;
    result.streams = impl_->core.counters();
    result.failure = impl_->core.failure();
    impl_->delivery.snapshot(result);
    return result;
}

} // namespace gatekeeper::robot_client
