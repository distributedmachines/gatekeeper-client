/** @file clients.cpp
 * @brief Bindings for the contracts, answers and both robot clients.
 * @details The clients' own threads never run Python: they use native decoders and the
 * native clock. Every call that can wait releases the GIL, so other Python threads keep
 * running, and only PlaybackClient::run() takes it back, for its callbacks.
 */

#include "bindings.h"

#include <memory>
#include <nanobind/operators.h>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <type_traits>

namespace gatekeeper::python {
namespace {

using namespace robot_client;
using namespace robot_protocol;
using nb::literals::operator""_a;
/// Releases the GIL for a call whose arguments and result need no Python objects.
using WithoutGil = nb::call_guard<nb::gil_scoped_release>;

/// How often a wait on the main thread looks for Ctrl-C.
constexpr std::chrono::milliseconds signal_interval{100};

/// @brief An answer with its rows already copied into numpy.
struct Answer {
    InferenceAnswer value; ///< Everything but the rows.
    nb::object actions;    ///< float64 array, or None.

    explicit Answer(InferenceAnswer answer)
        : value(std::move(answer)),
          actions(value.actions ? to_numpy(value.actions->actions) : nb::none()) {
        value.actions.reset();
    }
};

/// @brief A consumed tick with its row already copied into numpy.
struct Pull {
    ControlPull value; ///< Everything but the row.
    nb::object action; ///< float64 array, or None.

    explicit Pull(ControlPull pull)
        : value(std::move(pull)),
          action(value.pull.action ? to_numpy(*value.pull.action) : nb::none()) {
        value.pull.action.reset();
    }
};

/// @brief An observation schedule whose `prepare` is a Python callable.
struct Schedule {
    ObservationSchedule timing; ///< Everything but `prepare`.
    nb::object prepare;         ///< Callable building one observation.
};

/// @brief Show the garbage collector `prepare`, which often leads back to the schedule's owner.
int traverse_schedule(PyObject *self, visitproc visit, void *arg) {
    Py_VISIT(Py_TYPE(self));
    if (nb::inst_ready(self))
        Py_VISIT(nb::inst_ptr<Schedule>(self)->prepare.ptr());
    return 0;
}

/// @brief Break a reference cycle through `prepare`.
int clear_schedule(PyObject *self) {
    nb::inst_ptr<Schedule>(self)->prepare.reset();
    return 0;
}

/// Garbage collector hooks for Schedule.
PyType_Slot schedule_slots[] = {{Py_tp_traverse, reinterpret_cast<void *>(traverse_schedule)},
                                {Py_tp_clear, reinterpret_cast<void *>(clear_schedule)},
                                {0, nullptr}};

/// @brief Owns a client and joins its threads without the GIL.
template <typename Client> struct Owned {
    std::unique_ptr<Client> client; ///< Never null.

    explicit Owned(std::unique_ptr<Client> value) : client(std::move(value)) {}
    ~Owned() {
        nb::gil_scoped_release release;
        client.reset();
    }
    Owned(const Owned &) = delete;
    Owned &operator=(const Owned &) = delete;
};

/// @brief Raise a pending KeyboardInterrupt. Requires the GIL; a no-op off the main thread.
void check_signals() {
    if (PyErr_CheckSignals() != 0)
        throw nb::python_error();
}

/// @brief Whether the calling Python thread is the one that handles signals.
bool on_main_thread() {
    const auto threading = nb::module_::import_("threading");
    return threading.attr("current_thread")().is(threading.attr("main_thread")());
}

/// Defaults the server uses for its side of the clock handshake.
constexpr ClockMappingPolicy default_clock_policy{3, 1'000'000'000, 100'000'000, 30'000'000'000, 0};

ConnectionConfig make_config(std::string url, std::string authorization, std::string robot_id,
                             std::vector<ControlStreamContract> streams, const Decoder &decoder,
                             const std::optional<ClockMappingPolicy> &clock_policy,
                             double connect_timeout, std::size_t unsent_observation_capacity,
                             std::string client_instance_nonce) {
    ConnectionConfig config;
    config.url = std::move(url);
    config.authorization = std::move(authorization);
    config.robot_id = std::move(robot_id);
    config.streams = std::move(streams);
    config.action_decoder =
        std::visit([](const auto &choice) -> ActionDecoder { return choice; }, decoder);
    config.clock_policy = clock_policy.value_or(default_clock_policy);
    config.connect_timeout = to_timeout(connect_timeout);
    config.unsent_observation_capacity = unsent_observation_capacity;
    config.client_instance_nonce = std::move(client_instance_nonce);
    return config;
}

std::optional<Answer> to_python(std::optional<InferenceAnswer> answer) {
    if (!answer)
        return std::nullopt;
    return std::optional<Answer>(std::in_place, std::move(*answer));
}

/// @brief Make a call that encodes an observation, raising ValueError if the codec refuses it.
/// @details CodecError is a std::runtime_error, which would reach Python as the RuntimeError
/// that means a failed connection.
template <typename Call> decltype(auto) encoding(const Call &call) {
    try {
        return call();
    } catch (const wire::CodecError &error) {
        throw std::invalid_argument(error.what());
    }
}

/// @brief Send an observation. Must be called without the GIL.
template <typename Client>
std::uint64_t send(Owned<Client> &self, std::string_view stream,
                   const PreparedObservation &observation,
                   const std::optional<ClientContract> &contract) {
    // The codec checks sampling_params here, not when the observation is built.
    return encoding([&] {
        return self.client->send(stream, observation, contract.value_or(ClientContract{}));
    });
}

/// @brief Wait in short steps, so Ctrl-C can end a long timeout.
/// @param first_sequence Answers to earlier observations are discarded.
std::optional<Answer> wait_for_answer(Owned<InferenceClient> &self, std::string_view stream,
                                      std::uint64_t first_sequence,
                                      std::chrono::steady_clock::time_point until) {
    using Clock = std::chrono::steady_clock;
    for (;;) {
        std::optional<InferenceAnswer> answer;
        bool finished = false;
        {
            nb::gil_scoped_release release;
            const auto start = Clock::now();
            const auto left = std::chrono::ceil<std::chrono::milliseconds>(
                std::max(until - start, Clock::duration::zero()));
            const auto step = std::min(left, signal_interval);
            answer = self.client->receive(stream, step);
            const auto now = Clock::now();
            // Only a closed client returns empty-handed before the step is over.
            finished = now >= until || (!answer && now < start + step);
            if (answer && answer->observation_sequence < first_sequence)
                answer.reset();
        }
        if (answer || finished)
            return to_python(std::move(answer));
        check_signals();
    }
}

std::optional<Answer> receive(Owned<InferenceClient> &self, std::string_view stream,
                              double timeout) {
    return wait_for_answer(self, stream, 0, std::chrono::steady_clock::now() + to_timeout(timeout));
}

std::optional<Answer> infer(Owned<InferenceClient> &self, std::string_view stream,
                            const PreparedObservation &observation, double timeout,
                            const std::optional<ClientContract> &contract) {
    const auto until = std::chrono::steady_clock::now() + to_timeout(timeout);
    std::uint64_t sequence = 0;
    {
        nb::gil_scoped_release release;
        sequence = send(self, stream, observation, contract);
    }
    return wait_for_answer(self, stream, sequence, until);
}

/// @brief Call `consume` without the GIL and convert the tick it returns.
template <typename Consume> Pull take_tick(const Consume &consume) {
    std::optional<ControlPull> pull;
    {
        nb::gil_scoped_release release;
        pull = consume();
    }
    return Pull(std::move(*pull));
}

/// @brief Run the control loop, taking the GIL only around each Python callback.
/// @details The callbacks run on this thread. An exception from one leaves the loop as a C++
/// exception and is raised again in the caller. The lambdas borrow Python objects that the
/// caller's arguments and `prepares` keep alive, so copying them needs no GIL.
ControlLoopReport run(Owned<PlaybackClient> &self, std::int64_t end_ns,
                      const std::vector<const Schedule *> &observations, nb::object actuate,
                      nb::object keep_running) {
    ControlLoop loop;
    loop.end_ns = end_ns;
    std::vector<nb::object> prepares;
    for (const auto *schedule : observations) {
        // nanobind converts None in the sequence to a null pointer.
        if (!schedule)
            throw nb::type_error("observations must contain only ObservationSchedule objects");
        const nb::handle prepare = prepares.emplace_back(schedule->prepare);
        auto entry = schedule->timing;
        entry.prepare = [prepare](std::uint64_t index,
                                  std::int64_t publish_ns) -> std::optional<PreparedObservation> {
            nb::gil_scoped_acquire acquire;
            const nb::object result = prepare(index, publish_ns);
            if (result.is_none())
                return std::nullopt;
            const PreparedObservation *observation = nullptr;
            if (!nb::try_cast(result, observation) || !observation)
                throw nb::type_error("prepare must return a PreparedObservation or None");
            return *observation;
        };
        loop.observations.push_back(std::move(entry));
    }
    if (!actuate.is_none())
        loop.actuate = [callback = nb::handle(actuate)](const ControlPull &pull) {
            nb::gil_scoped_acquire acquire;
            callback(Pull(pull));
        };
    // Off the main thread and without keep_running, the loop never needs the GIL.
    const bool signals = on_main_thread();
    auto next_check = std::chrono::steady_clock::now() + signal_interval;
    if (signals || !keep_running.is_none())
        loop.keep_running = [&, callback = nb::handle(keep_running)] {
            const auto now = std::chrono::steady_clock::now();
            const bool check = signals && now >= next_check;
            if (!check && callback.is_none())
                return true;
            nb::gil_scoped_acquire acquire;
            if (check) {
                next_check = now + signal_interval;
                check_signals();
            }
            return callback.is_none() || nb::cast<bool>(nb::bool_(callback()));
        };
    nb::gil_scoped_release release;
    return self.client->run(loop);
}

/// @brief Close at the end of a `with` block, without hiding an exception from its body.
template <typename Client>
void exit_context(Owned<Client> &self, nb::handle type, nb::handle, nb::handle) {
    bool closed = false;
    {
        nb::gil_scoped_release release;
        closed = self.client->close(std::chrono::seconds(5));
    }
    if (!closed && type.is_none())
        throw std::runtime_error("robot client did not close within 5 seconds");
}

void bind_contracts(nb::module_ &module) {
    nb::class_<ClientContract>(module, "ClientContract",
                               "Freshness and timing limits for a stream or one observation.")
        .def(
            "__init__",
            [](ClientContract *self, std::optional<std::int64_t> max_action_age_ns,
               std::optional<std::int64_t> max_observation_to_install_ns) {
                const ClientContract contract{max_action_age_ns, max_observation_to_install_ns};
                contract.validate();
                new (self) ClientContract(contract);
            },
            nb::kw_only(), "max_action_age_ns"_a = nb::none(),
            "max_observation_to_install_ns"_a = nb::none(),
            "Each limit is optional, positive and at most one hour. The server's defaults fill\n"
            "the ones left out.")
        .def(nb::self == nb::self, nb::sig("def __eq__(self, arg: object, /) -> bool"))
        .def_ro("max_action_age_ns", &ClientContract::max_action_age_ns,
                "Oldest an action may be when it plays, measured from its observation's capture.")
        .def_ro("max_observation_to_install_ns", &ClientContract::max_observation_to_install_ns,
                "Longest time from an observation's capture to its actions being installed.");

    nb::class_<ClockMappingPolicy>(module, "ClockPolicy",
                                   "Bounds for matching the robot's clock to the server's.")
        .def(
            "__init__",
            [](ClockMappingPolicy *self, std::int64_t probe_count,
               std::int64_t maximum_round_trip_ns, std::int64_t maximum_uncertainty_ns,
               std::int64_t maximum_mapping_age_ns, std::int64_t relative_drift_ppm) {
                const ClockMappingPolicy policy{probe_count, maximum_round_trip_ns,
                                                maximum_uncertainty_ns, maximum_mapping_age_ns,
                                                relative_drift_ppm};
                policy.validate();
                new (self) ClockMappingPolicy(policy);
            },
            nb::kw_only(), "probe_count"_a = default_clock_policy.probe_count,
            "maximum_round_trip_ns"_a = default_clock_policy.maximum_round_trip_ns,
            "maximum_uncertainty_ns"_a = default_clock_policy.maximum_uncertainty_ns,
            "maximum_mapping_age_ns"_a = default_clock_policy.maximum_mapping_age_ns,
            "relative_drift_ppm"_a = default_clock_policy.relative_drift_ppm,
            "The defaults match the server's.")
        .def_ro("probe_count", &ClockMappingPolicy::probe_count)
        .def_ro("maximum_round_trip_ns", &ClockMappingPolicy::maximum_round_trip_ns)
        .def_ro("maximum_uncertainty_ns", &ClockMappingPolicy::maximum_uncertainty_ns)
        .def_ro("maximum_mapping_age_ns", &ClockMappingPolicy::maximum_mapping_age_ns)
        .def_ro("relative_drift_ppm", &ClockMappingPolicy::relative_drift_ppm);

    using Stream = ControlStreamContract;
    nb::class_<Stream>(module, "StreamContract",
                       "One control stream: its model, action rate, tick origin and limits.\n\n"
                       "Everything but the limits must repeat the server's configuration.")
        .def(
            "__init__",
            [](Stream *self, std::string stream_id, std::string model_id,
               std::int64_t action_horizon, std::int64_t action_dim, double actuation_rate_hz,
               std::int64_t tick_origin_ns, std::optional<std::string> rtc_mode,
               std::optional<std::int64_t> model_action_dim,
               const std::optional<ClientContract> &contract) {
                Stream stream{std::move(stream_id),
                              tick_origin_ns,
                              {{std::move(model_id), action_horizon, action_dim,
                                std::move(rtc_mode), model_action_dim},
                               actuation_rate_hz},
                              contract.value_or(ClientContract{})};
                stream.validate();
                new (self) Stream(std::move(stream));
            },
            "stream_id"_a, nb::kw_only(), "model_id"_a, "action_horizon"_a, "action_dim"_a,
            "actuation_rate_hz"_a, "tick_origin_ns"_a, "rtc_mode"_a = nb::none(),
            "model_action_dim"_a = nb::none(), "contract"_a = nb::none(),
            "tick_origin_ns is the time of tick zero; time.monotonic_ns() starts ticks now.")
        .def(nb::self == nb::self, nb::sig("def __eq__(self, arg: object, /) -> bool"))
        .def(
            "tick_time_ns",
            [](const Stream &self, std::int64_t tick) { return self.schedule().deadline(tick); },
            "tick"_a, "Return when a tick is due.")
        .def(
            "first_tick_after",
            [](const Stream &self, std::int64_t timestamp_ns) {
                return self.schedule().first_tick_after(timestamp_ns);
            },
            "timestamp_ns"_a, "Return the first tick due after a time.")
        .def_ro("stream_id", &Stream::control_stream_id)
        .def_ro("tick_origin_ns", &Stream::tick_origin_ns)
        .def_prop_ro("model_id", [](const Stream &self) { return self.playback.model.model_id; })
        .def_prop_ro("action_horizon",
                     [](const Stream &self) { return self.playback.model.action_horizon; })
        .def_prop_ro("action_dim",
                     [](const Stream &self) { return self.playback.model.action_dim; })
        .def_prop_ro("model_action_dim",
                     [](const Stream &self) { return self.playback.model.model_action_dim; })
        .def_prop_ro("rtc_mode", [](const Stream &self) { return self.playback.model.rtc_mode; })
        .def_prop_ro("actuation_rate_hz",
                     [](const Stream &self) { return self.playback.actuation_rate_hz; })
        .def_prop_ro("contract", [](const Stream &self) { return self.client_contract; });

    nb::class_<SessionIdentity>(module, "SessionIdentity", "Identity of one connected session.")
        .def_ro("gatekeeper_generation", &SessionIdentity::gatekeeper_generation)
        .def_ro("robot_id", &SessionIdentity::robot_id)
        .def_ro("robot_session_generation", &SessionIdentity::robot_session_generation);
}

void bind_observation(nb::module_ &module) {
    nb::class_<PreparedObservation>(module, "PreparedObservation",
                                    "An immutable observation bound to its capture time.")
        .def(
            "__init__",
            [](PreparedObservation *self, nb::dict fields, std::int64_t capture_ns) {
                // Copied while the GIL is held, so later writes to the arrays do not matter.
                auto object = to_wire_object(fields, "observation");
                nb::gil_scoped_release release;
                new (self) PreparedObservation(encoding([&] {
                    return PreparedObservation::from_fields(std::move(object), capture_ns);
                }));
            },
            "fields"_a, nb::kw_only(), "capture_ns"_a,
            nb::sig("def __init__(self, fields: dict[str, typing.Any], *, capture_ns: int) -> "
                    "None"),
            "Copy observation fields.\n\n"
            "Arrays must be numpy.uint8 or numpy.float32, with at most 2,000,000 elements each.\n"
            "Dicts, lists, strings, numbers and None are allowed at any level. capture_ns is when\n"
            "the sensors were read, from time.monotonic_ns().")
        .def_static(
            "from_openpi",
            [](nb::bytes document, std::int64_t capture_ns,
               std::optional<nb::dict> sampling_params) {
                std::optional<wire::Object> sampling;
                if (sampling_params)
                    sampling = to_wire_object(*sampling_params, "sampling_params");
                const std::span bytes(static_cast<const std::uint8_t *>(document.data()),
                                      document.size());
                nb::gil_scoped_release release;
                return encoding([&] {
                    return PreparedObservation::from_openpi(bytes, capture_ns, std::move(sampling));
                });
            },
            "document"_a, nb::kw_only(), "capture_ns"_a, "sampling_params"_a = nb::none(),
            nb::sig("def from_openpi(document: bytes, *, capture_ns: int, sampling_params: "
                    "dict[str, typing.Any] | None = None) -> PreparedObservation"),
            "Copy an observation that is already an encoded OpenPI document.")
        .def_prop_ro("capture_ns", &PreparedObservation::capture_ns);
}

void bind_schedule(nb::module_ &module) {
    nb::class_<Schedule>(module, "ObservationSchedule",
                         "When one stream publishes observations inside PlaybackClient.run().",
                         nb::type_slots(schedule_slots))
        .def(
            "__init__",
            [](Schedule *self, std::string stream_id, std::int64_t first_publish_ns,
               std::int64_t period_ns, nb::callable prepare, std::int64_t prepare_lead_ns) {
                new (self) Schedule{
                    {std::move(stream_id), first_publish_ns, period_ns, prepare_lead_ns, nullptr},
                    std::move(prepare)};
            },
            "stream_id"_a, "first_publish_ns"_a, "period_ns"_a, "prepare"_a,
            "prepare_lead_ns"_a = 0,
            nb::sig("def __init__(self, stream_id: str, first_publish_ns: int, period_ns: int, "
                    "prepare: collections.abc.Callable[[int, int], PreparedObservation | None], "
                    "prepare_lead_ns: int = 0) -> None"),
            "Call prepare(index, publish_ns) every period_ns and send what it returns.\n\n"
            "prepare returns None to skip a slot, and index jumps over slots the loop missed. It\n"
            "runs prepare_lead_ns before each publication.")
        .def_prop_ro("stream_id",
                     [](const Schedule &self) { return self.timing.control_stream_id; })
        .def_prop_ro("first_publish_ns",
                     [](const Schedule &self) { return self.timing.first_publish_ns; })
        .def_prop_ro("period_ns", [](const Schedule &self) { return self.timing.period_ns; })
        .def_prop_ro("prepare_lead_ns",
                     [](const Schedule &self) { return self.timing.prepare_lead_ns; });
}

void bind_results(nb::module_ &module) {
    nb::enum_<InferenceAnswer::Status>(module, "AnswerStatus", "Outcome of one observation.")
        .value("completed", InferenceAnswer::Status::completed, "Actions arrived in time.")
        .value("rejected", InferenceAnswer::Status::rejected,
               "Actions arrived but broke a limit; see reason.")
        .value("failed", InferenceAnswer::Status::failed, "The request ended without actions.");
    nb::enum_<ActionPull::Status>(module, "ActionPullStatus", "Outcome of one tick.")
        .value("available", ActionPull::Status::available, "The tick returned a row.")
        .value("unavailable", ActionPull::Status::unavailable, "The tick had no row.")
        .value("skipped", ActionPull::Status::skipped, "The tick was skipped.");
    nb::enum_<PullMiss>(module, "PullMiss", "Why a tick returned no row.")
        .value("none", PullMiss::none, "The tick returned a row.")
        .value("awaiting_first_chunk", PullMiss::awaiting_first_chunk,
               "Nothing has been installed yet.")
        .value("queue_empty", PullMiss::queue_empty,
               "The rows ran out before a replacement arrived.")
        .value("freshness_contract", PullMiss::freshness_contract,
               "The rows were older than max_action_age_ns.")
        .value("timing_contract", PullMiss::timing_contract,
               "The replacement arrived after max_observation_to_install_ns.")
        .value("chunk_rejected", PullMiss::chunk_rejected,
               "The replacement was rejected; see miss_detail.")
        .value("late_tick", PullMiss::late_tick, "run() reached the tick too late.")
        .value("skipped", PullMiss::skipped, "The application skipped the tick.");

/// Bind a read-only field that lives inside a wrapper's `value`.
#define GATEKEEPER_FIELD(Wrapper, name, member, doc)                                               \
    def_prop_ro(                                                                                   \
        name, [](const Wrapper &self) { return self.value.member; }, doc)

    nb::class_<Answer>(module, "InferenceAnswer", "The server's answer to one observation.")
        .def_prop_ro(
            "actions", [](const Answer &self) { return self.actions; },
            nb::sig("def actions(self) -> numpy.typing.NDArray[numpy.float64] | None"),
            "Rows of shape (action_horizon, action_dim); None if the request failed.")
        .GATEKEEPER_FIELD(Answer, "stream_id", control_stream_id, "Stream of the observation.")
        .GATEKEEPER_FIELD(Answer, "observation_sequence", observation_sequence,
                          "Sequence that send() returned.")
        .GATEKEEPER_FIELD(Answer, "status", status, "Whether the actions are usable.")
        .GATEKEEPER_FIELD(Answer, "reason", reason, "Why the answer is not completed.")
        .GATEKEEPER_FIELD(Answer, "request_id", request_id, "Server request ID.")
        .GATEKEEPER_FIELD(Answer, "capture_ns", capture_ns, "Capture time of the observation.")
        .GATEKEEPER_FIELD(Answer, "received_ns", received_ns, "When the client got the answer.")
        .GATEKEEPER_FIELD(Answer, "contract", contract, "Limits the server applied.")
        .GATEKEEPER_FIELD(Answer, "dispatched_ns", dispatched_ns,
                          "Server-clock time the request went to the model.")
        .GATEKEEPER_FIELD(Answer, "backend_completed_ns", backend_completed_ns,
                          "Server-clock time the model finished.");

    nb::class_<Pull>(module, "ControlPull", "One consumed tick.")
        .def_prop_ro(
            "action", [](const Pull &self) { return self.action; },
            nb::sig("def action(self) -> numpy.typing.NDArray[numpy.float64] | None"),
            "Row of action_dim values, or None; see miss.")
        .GATEKEEPER_FIELD(Pull, "stream_id", control_stream_id, "Stream of the tick.")
        .GATEKEEPER_FIELD(Pull, "tick", tick, "Tick number.")
        .GATEKEEPER_FIELD(Pull, "scheduled_ns", scheduled_ns, "When the tick was due.")
        .GATEKEEPER_FIELD(Pull, "miss", miss, "Why there is no row.")
        .GATEKEEPER_FIELD(Pull, "miss_detail", miss_detail, "Reason behind a rejected chunk.")
        .GATEKEEPER_FIELD(Pull, "status", pull.status, "Outcome of the tick.")
        .GATEKEEPER_FIELD(Pull, "dequeued_ns", pull.dequeued_ns, "When the tick was consumed.")
        .GATEKEEPER_FIELD(Pull, "queue_depth_before", pull.queue_depth_before,
                          "Usable rows before the tick.")
        .GATEKEEPER_FIELD(Pull, "queue_depth_after", pull.queue_depth_after,
                          "Usable rows after the tick.")
        .GATEKEEPER_FIELD(Pull, "request_id", pull.request_id, "Request that made the row.")
        .GATEKEEPER_FIELD(Pull, "source_id", pull.source_id, "Observation behind the row.")
        .GATEKEEPER_FIELD(Pull, "action_index", pull.action_index, "Row index in its chunk.")
        .GATEKEEPER_FIELD(Pull, "source_observed_ns", pull.source_observed_ns,
                          "Capture time of the observation behind the row.")
        .GATEKEEPER_FIELD(Pull, "enqueued_ns", pull.enqueued_ns, "When the chunk was installed.")
        .GATEKEEPER_FIELD(Pull, "elapsed_actions", pull.elapsed_actions,
                          "Rows discarded by this tick.")
        .GATEKEEPER_FIELD(Pull, "stale_actions", pull.stale_actions,
                          "Discarded rows that were too old.");
#undef GATEKEEPER_FIELD

    nb::class_<StreamCounters>(module, "StreamCounters", "Observations and answers on a stream.")
        .def_ro("sent", &StreamCounters::sent)
        .def_ro("completed", &StreamCounters::completed)
        .def_ro("rejected", &StreamCounters::rejected)
        .def_ro("failed", &StreamCounters::failed)
        .def_ro("replaced", &StreamCounters::replaced)
        .def_ro("last_answer_ns", &StreamCounters::last_answer_ns);
    nb::class_<ContractCounters>(module, "ContractCounters", "Drops caused by a stream's limits.")
        .def_ro("stale_chunks", &ContractCounters::stale_chunks)
        .def_ro("stale_actions", &ContractCounters::stale_actions)
        .def_ro("late_chunks", &ContractCounters::late_chunks);
    nb::class_<PullCounters>(module, "PullCounters", "Ticks on a stream, by outcome.")
        .def_ro("available", &PullCounters::available)
        .def_ro("awaiting_first_chunk", &PullCounters::awaiting_first_chunk)
        .def_ro("queue_empty", &PullCounters::queue_empty)
        .def_ro("freshness_contract", &PullCounters::freshness_contract)
        .def_ro("timing_contract", &PullCounters::timing_contract)
        .def_ro("chunk_rejected", &PullCounters::chunk_rejected)
        .def_ro("late_tick", &PullCounters::late_tick)
        .def_ro("skipped", &PullCounters::skipped);
    nb::class_<InferenceClientSnapshot>(module, "InferenceClientSnapshot",
                                        "Counters and failure state of an InferenceClient.")
        .def_ro("streams", &InferenceClientSnapshot::streams)
        .def_ro("failure", &InferenceClientSnapshot::failure, "Empty while healthy.");
    nb::class_<PlaybackClientSnapshot>(module, "PlaybackClientSnapshot",
                                       "Counters and failure state of a PlaybackClient.")
        .def_ro("streams", &PlaybackClientSnapshot::streams)
        .def_ro("contracts", &PlaybackClientSnapshot::contracts)
        .def_ro("pulls", &PlaybackClientSnapshot::pulls)
        .def_ro("failure", &PlaybackClientSnapshot::failure, "Empty while healthy.");
    nb::class_<ControlLoopReport>(module, "ControlLoopReport", "What one run() call did.")
        .def_ro("published", &ControlLoopReport::published, "Observations sent.")
        .def_ro("missed_observations", &ControlLoopReport::missed_observations,
                "Observation slots the loop was too late for.")
        .def_ro("ticks", &ControlLoopReport::ticks, "Ticks consumed across all streams.")
        .def_ro("cancelled", &ControlLoopReport::cancelled, "keep_running returned False.");
}

/// @brief Register a client with the constructor and methods both clients share.
template <typename Client>
nb::class_<Owned<Client>> bind_client(nb::module_ &module, const char *name, const char *doc) {
    using Self = Owned<Client>;
    nb::class_<Self> client(module, name, doc);
    client
        .def(
            "__init__",
            [](Self *self, std::string url, std::string authorization, std::string robot_id,
               std::vector<ControlStreamContract> streams, const Decoder &decoder,
               const std::optional<ClockMappingPolicy> &clock_policy, double connect_timeout,
               std::size_t unsent_observation_capacity, std::string client_instance_nonce) {
                auto connection =
                    make_config(std::move(url), std::move(authorization), std::move(robot_id),
                                std::move(streams), decoder, clock_policy, connect_timeout,
                                unsent_observation_capacity, std::move(client_instance_nonce));
                if constexpr (std::is_same_v<Client, PlaybackClient>)
                    new (self) Self(std::make_unique<Client>(
                        PlaybackClientConfig{std::move(connection), nullptr}));
                else
                    new (self) Self(std::make_unique<Client>(std::move(connection)));
            },
            nb::kw_only(), "url"_a, "authorization"_a, "robot_id"_a, "streams"_a, "decoder"_a,
            "clock_policy"_a = nb::none(), "connect_timeout"_a = 5.0,
            "unsent_observation_capacity"_a = 0, "client_instance_nonce"_a = "",
            "Check the options. Nothing connects until connect() or a `with` block.\n\n"
            "authorization is the whole header value, such as \"Bearer <token>\". By default a\n"
            "newer observation replaces an unsent one; a positive unsent_observation_capacity\n"
            "sends every observation in order instead.")
        .def(
            "connect", [](Self &self) { return self.client->connect(); }, WithoutGil(),
            "Connect once and match clocks. Raises RuntimeError on failure.")
        .def(
            "contracts", [](const Self &self) { return self.client->contracts(); }, WithoutGil(),
            "Return the streams with the limits in effect; empty before connect.")
        .def("send", &send<Client>, "stream_id"_a, "observation"_a, "contract"_a = nb::none(),
             WithoutGil(),
             "Send an observation without waiting and return its sequence number.\n\n"
             "Capture times must increase on each stream.")
        .def(
            "snapshot", [](const Self &self) { return self.client->snapshot(); }, WithoutGil(),
            "Return counters and the failure state.")
        .def(
            "close",
            [](Self &self, double timeout) {
                const auto wait = to_timeout(timeout);
                nb::gil_scoped_release release;
                return self.client->close(wait);
            },
            "timeout"_a = 5.0, "Stop the client. Returns False if it needs another call.")
        .def(
            "__enter__",
            [](nb::handle_t<Self> self) {
                auto &owned = nb::cast<Self &>(self);
                nb::gil_scoped_release release;
                (void)owned.client->connect();
                return self;
            },
            nb::sig(std::is_same_v<Client, PlaybackClient>
                        ? "def __enter__(self) -> PlaybackClient"
                        : "def __enter__(self) -> InferenceClient"))
        .def("__exit__", &exit_context<Client>, "type"_a.none(), "value"_a.none(),
             "traceback"_a.none(),
             nb::sig("def __exit__(self, type: object, value: object, traceback: object) -> "
                     "None"));
    return client;
}

} // namespace

void bind_clients(nb::module_ &module) {
    // The constructor registers the type with the module, so the temporary is intended.
    // NOLINTNEXTLINE(bugprone-unused-raii)
    nb::exception<UnsentQueueFull>(module, "UnsentQueueFull", PyExc_RuntimeError);
    bind_contracts(module);
    bind_observation(module);
    bind_schedule(module);
    bind_results(module);

    bind_client<InferenceClient>(
        module, "InferenceClient",
        "Sends observations and returns action chunks. The application plays the actions.")
        .def("receive", &receive, "stream_id"_a, "timeout"_a,
             "Take the stream's newest unread answer, or None after timeout seconds.")
        .def("infer", &infer, "stream_id"_a, "observation"_a, "timeout"_a,
             "contract"_a = nb::none(),
             "Send an observation and return its answer, or None after timeout seconds.");

    bind_client<PlaybackClient>(
        module, "PlaybackClient",
        "Sends observations, queues the returned actions and hands out one row per tick.")
        .def(
            "publish_feedback",
            [](Owned<PlaybackClient> &self, std::string_view stream) {
                return self.client->publish_feedback(stream);
            },
            "stream_id"_a, WithoutGil(),
            "Send the stream's playback state now. Returns False if it merged with an unsent one.")
        .def(
            "pull_action",
            [](Owned<PlaybackClient> &self, std::string_view stream, std::int64_t tick) {
                return take_tick([&] { return self.client->pull_action(stream, tick); });
            },
            "stream_id"_a, "tick"_a, "Consume a due tick and return its row or why it missed.")
        .def(
            "skip_tick",
            [](Owned<PlaybackClient> &self, std::string_view stream, std::int64_t tick,
               std::int64_t at_ns) {
                return take_tick([&] { return self.client->skip_tick(stream, tick, at_ns); });
            },
            "stream_id"_a, "tick"_a, "at_ns"_a,
            "Consume a due tick without playing it. at_ns is the current time.")
        .def("run", &run, "end_ns"_a, "observations"_a = nb::make_tuple(), "actuate"_a = nb::none(),
             "keep_running"_a = nb::none(),
             nb::sig("def run(self, end_ns: int, observations: "
                     "collections.abc.Sequence[ObservationSchedule] = (), actuate: "
                     "collections.abc.Callable[[ControlPull], object] | None = "
                     "None, keep_running: collections.abc.Callable[[], bool] | None = None) -> "
                     "ControlLoopReport"),
             "Send observations and consume every stream's ticks until end_ns.\n\n"
             "prepare, actuate and keep_running run one at a time on this thread, so a slow one\n"
             "delays the others. An exception from one stops the loop and is raised here.");
}

} // namespace gatekeeper::python
