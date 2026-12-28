/** @file schema.cpp
 * @brief Exact robot message schemas, resource bounds, and cross-field rules.
 */

#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/model_payload.h"
#include "robot_protocol/codec/detail.h"

namespace gatekeeper::robot_protocol::wire::detail {
/// @brief Recompute a derived coverage deadline using wire-width arithmetic.
__int128_t coverage_deadline(std::uint64_t origin, __int128_t sequence, double rate) {
    const double sequence_as_float = static_cast<double>(sequence);
    const double raw = sequence_as_float * 1.0e9 / rate;
    if (!std::isfinite(raw))
        fail("invalid_coverage", "derived schedule fields");
    const double lower = std::floor(raw);
    const double fraction = raw - lower;
    double rounded = lower;
    if (fraction > 0.5 || (fraction == 0.5 && std::fmod(std::abs(lower), 2.0) != 0.0))
        rounded = lower + 1.0;
    constexpr double two_to_64 = 18446744073709551616.0;
    if (rounded <= -two_to_64 || rounded >= two_to_64)
        fail("invalid_integer", "coverage derived timestamp");
    const auto delta = static_cast<__int128_t>(rounded);
    const auto deadline = static_cast<__int128_t>(origin) + delta;
    /// The Python wire constructor computes the derived schedule first, then
    /// validates the derived timestamp as an unsigned protocol integer.
    if (deadline < 0 || deadline > static_cast<__int128_t>(UINT64_MAX))
        fail("invalid_integer", "coverage derived timestamp");
    return deadline;
}

/// @brief Advance the last attempted wire sequence before narrowing.
__int128_t coverage_next_sequence(const Value &last_attempted) {
    if (const auto *value = std::get_if<std::uint64_t>(&last_attempted.data))
        return static_cast<__int128_t>(*value) + 1;
    if (const auto *value = std::get_if<std::int64_t>(&last_attempted.data); value && *value >= -1)
        return static_cast<__int128_t>(*value) + 1;
    fail("invalid_integer", "coverage.last_attempted_sequence");
}

/// @brief Validate generic nested values and charge the message-wide resource budget.
void validate_value_tree(const Value &value, Budget &budget, std::size_t depth = 0) {
    if (depth > max_depth)
        fail("size_limit", "value nesting depth");
    charge_node(budget);
    if (const auto *text = std::get_if<std::string>(&value.data)) {
        check_text(*text, "value");
        charge_string(budget, text->size());
    } else if (const auto *number = std::get_if<double>(&value.data)) {
        if (!std::isfinite(*number))
            fail("invalid_number", "non-finite float");
    } else if (const auto *binary = std::get_if<Binary>(&value.data)) {
        (void)binary;
        fail("unsupported_value", "binary values require an ndarray marker");
    } else if (const auto *array = std::get_if<Array>(&value.data)) {
        if (array->size() > max_array_items)
            fail("size_limit", "array entries");
        for (const auto &child : *array)
            validate_value_tree(child, budget, depth + 1);
    } else if (const auto *object = std::get_if<Object>(&value.data)) {
        if (object->size() > max_map_entries)
            fail("size_limit", "map entries");
        charge_node(budget, object->size());
        for (const auto &[key, child] : *object) {
            check_text(key, "map key");
            if (key == ndarray_tag || key == float64_tag)
                fail("reserved_key", key);
            charge_string(budget, key.size());
            validate_value_tree(child, budget, depth + 1);
        }
    } else if (const auto *array = std::get_if<NdArray>(&value.data)) {
        (void)validate_ndarray(*array, budget);
    }
}

/// @brief Map a protocol kind to its canonical wire spelling.
std::string_view enum_name(Kind kind) {
    switch (kind) {
    case Kind::client_hello:
        return "client_hello";
    case Kind::server_welcome:
        return "server_welcome";
    case Kind::clock_probe:
        return "clock_probe";
    case Kind::clock_probe_reply:
        return "clock_probe_reply";
    case Kind::session_ready:
        return "session_ready";
    case Kind::observation:
        return "observation";
    case Kind::outcome:
        return "outcome";
    case Kind::installation_ack:
        return "installation_ack";
    case Kind::playback_feedback:
        return "playback_feedback";
    }
    fail("unsupported_kind");
}

} // namespace gatekeeper::robot_protocol::wire::detail

namespace gatekeeper::robot_protocol::wire {
using namespace detail;
namespace {
/// @brief Read and validate a bounded identifier from a named schema object.
std::string identifier(const Object &body, std::string_view key, std::string_view path) {
    const auto text = string_field(body, key, path);
    check_identifier(text, path_join(path, key));
    return std::string(text);
}
} // namespace
/// @brief Decode a session identity with an exact key set and checked integer range.
SessionIdentity session_identity_from_value(const Value &value) {
    const auto &body = require_object(value, "session");
    exact_keys(body, {"gatekeeper_generation", "robot_id", "robot_session_generation"}, "session");
    return {identifier(body, "gatekeeper_generation", "session"),
            identifier(body, "robot_id", "session"),
            uint_field(body, "robot_session_generation", "session")};
}
/// @brief Decode a request identity with an exact key set.
RequestIdentity request_identity_from_value(const Value &value) {
    const auto &body = require_object(value, "request");
    exact_keys(body, {"gatekeeper_generation", "request_id"}, "request");
    return {identifier(body, "gatekeeper_generation", "request"),
            identifier(body, "request_id", "request")};
}
/// @brief Decode an observation identity and its nested session.
ObservationIdentity observation_identity_from_value(const Value &value) {
    const auto &body = require_object(value, "observation_identity");
    exact_keys(body, {"session", "control_stream_id", "observation_sequence"},
               "observation_identity");
    return {session_identity_from_value(field(body, "session")),
            identifier(body, "control_stream_id", "observation_identity"),
            uint_field(body, "observation_sequence", "observation_identity")};
}
/// @brief Decode a delivery identity and reject revision zero.
DeliveryIdentity delivery_identity_from_value(const Value &value) {
    const auto &body = require_object(value, "delivery");
    exact_keys(body, {"robot_session_generation", "control_stream_id", "delivery_revision"},
               "delivery");
    DeliveryIdentity result{uint_field(body, "robot_session_generation", "delivery"),
                            identifier(body, "control_stream_id", "delivery"),
                            uint_field(body, "delivery_revision", "delivery")};
    if (!result.delivery_revision)
        fail("invalid_integer", "delivery_revision");
    return result;
}
} // namespace gatekeeper::robot_protocol::wire

namespace gatekeeper::robot_protocol::wire::detail {
/// @brief Test whether an optional wire field is represented by null.
bool is_null(const Value &value) {
    return std::holds_alternative<std::monostate>(value.data);
}

/// @brief Validate schedule fields and retain the stable invalid_schedule category.
void validate_schedule(const Value &value, std::string_view name) {
    const auto &body = require_object(value, name);
    exact_keys(body, {"origin_ns", "rate_hz"}, name);
    const auto &rate = field(body, "rate_hz", name);
    try {
        (void)uint_field(body, "origin_ns", name);
        double normalized_rate = 0.0;
        if (const auto *item = std::get_if<double>(&rate.data)) {
            normalized_rate = *item;
        } else if (const auto *item = std::get_if<std::uint64_t>(&rate.data)) {
            normalized_rate = static_cast<double>(*item);
        } else if (const auto *item = std::get_if<std::int64_t>(&rate.data); item && *item >= 0) {
            normalized_rate = static_cast<double>(*item);
        } else {
            fail("invalid_number", path_join(name, "rate_hz"));
        }
        if (!std::isfinite(normalized_rate) || normalized_rate <= 0.0)
            fail("invalid_number", path_join(name, "rate_hz"));
    } catch (const CodecError &error) {
        if (error.reason() == "noncanonical_encoding")
            throw;
        fail("invalid_schedule", error.what());
    }
}

/// @brief Detect integer rates where the canonical report requires a float.
bool has_noncanonical_schedule_rate(Kind kind, const Object &body) {
    std::string_view report_field;
    switch (kind) {
    case Kind::observation:
    case Kind::installation_ack:
    case Kind::playback_feedback:
        report_field = "rtc_report";
        break;
    default:
        return false;
    }
    const auto &report_value = field(body, report_field);
    if (is_null(report_value))
        return false;
    const auto &report = require_object(report_value, "rtc_report");
    const auto &schedule = object_field(report, "schedule", "rtc_report");
    return !std::holds_alternative<double>(field(schedule, "rate_hz", "schedule").data);
}

/// @brief Require request, observation, and session process generations to agree.
void validate_request_scope(const SessionIdentity &session, const RequestIdentity &request,
                            const ObservationIdentity &observation) {
    if (session != observation.session)
        fail("invalid_message", "observation belongs to a different session");
    if (session.gatekeeper_generation != request.gatekeeper_generation)
        fail("invalid_message", "request belongs to a different Gatekeeper generation");
}
/// @brief Require delivery and observation to name the same session stream.
void validate_delivery_scope(const ObservationIdentity &observation,
                             const DeliveryIdentity &delivery) {
    if (observation.session.robot_session_generation != delivery.robot_session_generation ||
        observation.control_stream_id != delivery.control_stream_id)
        fail("invalid_message", "delivery identity does not match the observation session/stream");
}

/// @brief Validate coverage fields and recompute their derived schedule facts.
void validate_coverage(const Value &value) {
    const auto &body = require_object(value, "coverage");
    static constexpr std::string_view required[] = {
        "schema",
        "observed_ns",
        "tick_origin_ns",
        "actuation_rate_hz",
        "last_attempted_sequence",
        "current_request_id",
        "current_source_observed_ns",
        "current_first_tick_sequence",
        "current_next_action_index",
        "current_action_count",
        "last_actuated_source_observed_ns",
        "last_actuated_pull_ns",
        "last_completed_request_id",
        "last_completed_source_observed_ns",
        "last_completed_enqueue_ns",
        "last_chunk_request_id",
        "last_chunk_source_observed_ns",
        "last_chunk_completion_ns",
        "last_chunk_reason",
        "ever_covered",
    };
    exact_keys(body, {required[0],  required[1],  required[2],  required[3],  required[4],
                      required[5],  required[6],  required[7],  required[8],  required[9],
                      required[10], required[11], required[12], required[13], required[14],
                      required[15], required[16], required[17], required[18], required[19]},
               "coverage");
    const auto &schema = field(body, "schema", "coverage");
    if (!std::holds_alternative<std::string>(schema.data) ||
        string_field(body, "schema", "coverage") != "action_coverage.v1")
        fail("invalid_coverage", "schema");
    (void)uint_field(body, "observed_ns", "coverage");
    (void)uint_field(body, "tick_origin_ns", "coverage");
    (void)require_finite_double(field(body, "actuation_rate_hz", "coverage"),
                                "coverage.actuation_rate_hz", true);
    const bool has_current = !is_null(field(body, "current_request_id", "coverage"));
    if (has_current)
        check_identifier(string_field(body, "current_request_id", "coverage"),
                         "coverage.current_request_id");
    const std::pair<std::string_view, bool> optional_fields[] = {
        {"current_source_observed_ns", has_current},  {"current_first_tick_sequence", has_current},
        {"current_next_action_index", has_current},   {"current_action_count", has_current},
        {"last_actuated_source_observed_ns", false},  {"last_actuated_pull_ns", false},
        {"last_completed_source_observed_ns", false}, {"last_completed_enqueue_ns", false},
        {"last_chunk_source_observed_ns", false},     {"last_chunk_completion_ns", false},
    };
    for (const auto &[name, required_when_active] : optional_fields) {
        const auto &item = field(body, name, "coverage");
        if (!is_null(item)) {
            if (name == "current_first_tick_sequence")
                (void)require_int64(item, path_join("coverage", name));
            else
                (void)uint_value(item, path_join("coverage", name));
        } else if (required_when_active) {
            fail("invalid_coverage", "active chunk fields are incomplete");
        }
    }
    if (!has_current && std::any_of(std::begin(optional_fields), std::begin(optional_fields) + 4,
                                    [&](const auto &entry) {
                                        return !is_null(field(body, entry.first, "coverage"));
                                    }))
        fail("invalid_coverage", "inactive chunk carries active coverage");
    for (const auto name : {"last_completed_request_id", "last_chunk_request_id"}) {
        const auto &item = field(body, name, "coverage");
        if (!is_null(item))
            check_identifier(require_string(item, path_join("coverage", name)),
                             path_join("coverage", name));
    }
    const auto &reason = field(body, "last_chunk_reason", "coverage");
    if (!is_null(reason))
        check_text(require_string(reason, "coverage.last_chunk_reason"),
                   "coverage.last_chunk_reason", false);
    const auto &ever_covered = field(body, "ever_covered", "coverage");
    if (!std::holds_alternative<bool>(ever_covered.data))
        fail("invalid_coverage", "ever_covered");

    /// Primitive wire fields are checked before derived arithmetic, matching
    /// Python's constructor path and preserving its invalid_integer precedence.
    const auto next_sequence =
        coverage_next_sequence(field(body, "last_attempted_sequence", "coverage"));
    if (next_sequence > static_cast<__int128_t>(UINT64_MAX))
        fail("invalid_integer", "coverage.next_tick_sequence");
    const auto origin = uint_field(body, "tick_origin_ns", "coverage");
    const double rate = require_finite_double(field(body, "actuation_rate_hz", "coverage"),
                                              "coverage.actuation_rate_hz", true);
    (void)coverage_deadline(origin, next_sequence, rate);
    if (has_current) {
        const auto count = uint_field(body, "current_action_count", "coverage");
        const auto cursor = uint_field(body, "current_next_action_index", "coverage");
        const auto first = require_int64(field(body, "current_first_tick_sequence", "coverage"),
                                         "coverage.current_first_tick_sequence");
        const auto end_sequence = static_cast<__int128_t>(first) + count - 1;
        if (end_sequence > static_cast<__int128_t>(UINT64_MAX))
            fail("invalid_integer", "coverage.current_last_covered_sequence");
        (void)coverage_deadline(origin, end_sequence, rate);
        if (count == 0 || count > max_array_elements || cursor >= count || end_sequence < 0 ||
            (first < 0 && static_cast<std::uint64_t>(-(first + 1)) + 1 > cursor))
            fail("invalid_coverage", "active chunk cursor/range");
    }
}

/// @brief Validate one guided playback report including its nullable active chunk.
void validate_rtc_report(const Value &value) {
    const auto &body = require_object(value, "rtc_report");
    exact_keys(body,
               {"delivery", "request", "model_actions", "first_tick_sequence",
                "reported_next_index", "measured_ns", "feedback_revision",
                "clock_mapping_generation", "schedule", "schema_version"},
               "rtc_report");
    const auto schema_version = uint_field(body, "schema_version", "rtc_report");
    if (schema_version < 1)
        fail("invalid_integer", "rtc_report.schema_version");
    if (schema_version != 1)
        fail("invalid_rtc", "unsupported RTC playback report schema");
    const auto &raw_actions = field(body, "model_actions", "rtc_report");
    const auto *actions_ptr = std::get_if<Array>(&raw_actions.data);
    if (!actions_ptr)
        fail("invalid_rtc", "report model_actions must be an array");
    const auto &actions = *actions_ptr;
    const auto &delivery = field(body, "delivery", "rtc_report");
    const auto &request = field(body, "request", "rtc_report");
    const auto &first_tick = field(body, "first_tick_sequence", "rtc_report");
    if (is_null(delivery) != is_null(request) || is_null(delivery) != is_null(first_tick))
        fail("invalid_rtc", "RTC report chunk identities must be present together");
    if (!is_null(delivery)) {
        (void)delivery_identity_from_value(delivery);
        (void)request_identity_from_value(request);
        const auto first = require_int64(first_tick, "rtc_report.first_tick_sequence");
        const auto cursor = uint_field(body, "reported_next_index", "rtc_report");
        if (static_cast<__int128_t>(first) + cursor < 0)
            fail("invalid_rtc", "first usable tick sequence must be nonnegative");
    }
    if (is_null(delivery) &&
        (!actions.empty() || uint_field(body, "reported_next_index", "rtc_report") != 0))
        fail("invalid_rtc", "RTC report without an active chunk must be empty at cursor zero");
    (void)uint_field(body, "reported_next_index", "rtc_report");
    (void)uint_field(body, "measured_ns", "rtc_report");
    (void)uint_field(body, "feedback_revision", "rtc_report");
    (void)uint_field(body, "clock_mapping_generation", "rtc_report");
    validate_schedule(field(body, "schedule", "rtc_report"), "schedule");
}

/// @brief Cross-check RTC and coverage identity, cursor, and schedule fields.
void validate_rtc_coverage_scope(const Value &report_value, const Value &coverage_value,
                                 std::uint64_t feedback_revision, std::uint64_t mapping_generation,
                                 const SessionIdentity &session, std::string_view stream_id) {
    const auto &report = require_object(report_value, "rtc_report");
    const auto &coverage = require_object(coverage_value, "coverage");
    if (uint_field(report, "feedback_revision", "rtc_report") != feedback_revision ||
        uint_field(report, "clock_mapping_generation", "rtc_report") != mapping_generation)
        fail("invalid_message", "RTC report differs from feedback revision or clock generation");
    const auto &schedule = object_field(report, "schedule", "rtc_report");
    if (uint_field(report, "measured_ns", "rtc_report") !=
            uint_field(coverage, "observed_ns", "coverage") ||
        uint_field(schedule, "origin_ns", "schedule") !=
            uint_field(coverage, "tick_origin_ns", "coverage") ||
        require_finite_double(field(schedule, "rate_hz", "schedule"), "schedule.rate_hz") !=
            require_finite_double(field(coverage, "actuation_rate_hz", "coverage"),
                                  "coverage.actuation_rate_hz"))
        fail("invalid_message", "coverage_snapshot_mismatch");

    const auto &active_request = field(coverage, "current_request_id", "coverage");
    const auto &report_request = field(report, "request", "rtc_report");
    const auto &report_delivery = field(report, "delivery", "rtc_report");
    const auto &first_tick = field(report, "first_tick_sequence", "rtc_report");
    const auto &actions = array_field(report, "model_actions", "rtc_report");
    if (is_null(active_request)) {
        if (!is_null(report_request) || !is_null(report_delivery) || !is_null(first_tick) ||
            !actions.empty() || uint_field(report, "reported_next_index", "rtc_report") != 0)
            fail("invalid_message", "coverage_chunk_mismatch");
        return;
    }
    if (is_null(report_request) || is_null(report_delivery) || is_null(first_tick) ||
        string_field(require_object(report_request, "request"), "request_id", "request") !=
            string_value(active_request) ||
        require_int64(first_tick, "rtc_report.first_tick_sequence") !=
            require_int64(field(coverage, "current_first_tick_sequence", "coverage"),
                          "coverage.current_first_tick_sequence") ||
        uint_field(report, "reported_next_index", "rtc_report") !=
            uint_field(coverage, "current_next_action_index", "coverage") ||
        actions.size() != uint_field(coverage, "current_action_count", "coverage") -
                              uint_field(coverage, "current_next_action_index", "coverage"))
        fail("invalid_message", "coverage_cursor_mismatch");
    const auto &request = require_object(report_request, "request");
    const auto &delivery = require_object(report_delivery, "delivery");
    if (string_field(request, "gatekeeper_generation", "request") !=
            session.gatekeeper_generation ||
        uint_field(delivery, "robot_session_generation", "delivery") !=
            session.robot_session_generation ||
        string_field(delivery, "control_stream_id", "delivery") != stream_id)
        fail("invalid_message", "RTC report belongs to a different scope");
}

/// @brief Validate stream feedback and its session/revision consistency.
void validate_feedback(const Object &body, const SessionIdentity &session, std::string_view stream,
                       Ingress *route, Kind kind) {
    const auto generation = uint_field(body, "clock_mapping_generation");
    const auto revision = uint_field(body, "feedback_revision");
    const auto &coverage = field(body, "coverage");
    validate_coverage(coverage);
    if (kind == Kind::observation)
        (void)object_field(body, "observation");
    const auto &report = field(body, "rtc_report");
    if (!is_null(report)) {
        validate_rtc_report(report);
        validate_rtc_coverage_scope(report, coverage, revision, generation, session, stream);
    }
    if (route) {
        route->mapping_generation = generation;
        route->feedback_revision = revision;
    }
}

/// @brief Validate an optional client contract object.
/// @details The object is omitted when nothing is declared, so an empty object is
/// rejected to keep one canonical encoding. Each member is optional, but a present
/// member must be a positive int64 no greater than max_client_contract_limit_ns.
/// `path` names the object in error details and `reason` is the rejection category
/// for out-of-range limits.
void validate_client_contract(const Value &value, std::string_view path, std::string_view reason) {
    constexpr std::array<std::string_view, 2> members{"max_action_age_ns",
                                                      "max_observation_to_install_ns"};
    const auto &client = require_object(value, path);
    if (client.empty())
        fail(std::string(reason), std::string(path) + " must declare a limit");
    for (const auto &[key, unused] : client) {
        (void)unused;
        if (std::find(members.begin(), members.end(), key) == members.end())
            fail("unknown_field", path_join(path, key));
    }
    for (const auto member : members) {
        if (!client.contains(member))
            continue;
        const auto limit = uint_field(client, member, path);
        if (limit == 0)
            fail(std::string(reason), path_join(path, member) + " must be positive");
        if (limit > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()))
            fail("invalid_integer", path_join(path, member));
        if (limit > static_cast<std::uint64_t>(max_client_contract_limit_ns))
            fail(std::string(reason), path_join(path, member) + " must not exceed one hour");
    }
}

/// @brief Validate the ordered roster of negotiated playback contracts.
void validate_contracts(const Value &value, const Array &roster) {
    const auto *contracts_ptr = std::get_if<Array>(&value.data);
    if (!contracts_ptr)
        fail("invalid_playback_contracts");
    const auto &contracts = *contracts_ptr;
    if (contracts.size() > 64)
        fail("invalid_playback_contracts");
    if (!contracts.empty() && contracts.size() != roster.size())
        fail("invalid_message", "playback contracts must match the ordered stream roster");
    for (std::size_t i = 0; i < contracts.size(); ++i) {
        const auto &item = require_object(contracts[i], "playback_contract");
        exact_keys(item,
                   {"control_stream_id", "tick_origin_ns", "actuation_rate_hz", "model_id",
                    "action_horizon", "action_dim", "rtc_mode"},
                   "playback_contract", {"client_contract", "model_action_dim"});
        const auto id = string_field(item, "control_stream_id", "playback_contract");
        check_identifier(id, "control_stream_id");
        if (string_value(roster[i]) != id)
            fail("invalid_message", "playback contracts must match the ordered stream roster");
        (void)uint_field(item, "tick_origin_ns", "playback_contract");
        const auto rate = require_finite_double(
            field(item, "actuation_rate_hz", "playback_contract"), "actuation_rate_hz", true);
        if (rate > 1e9)
            fail("invalid_playback_contracts", "actuation rate out of range");
        check_identifier(string_field(item, "model_id", "playback_contract"), "model_id");
        if (uint_field(item, "action_horizon", "playback_contract") == 0 ||
            uint_field(item, "action_dim", "playback_contract") == 0)
            fail("invalid_playback_contracts", "model dimensions must be positive");
        if (const auto model_dim = item.find("model_action_dim");
            model_dim != item.end() &&
            uint_field(item, "model_action_dim", "playback_contract") == 0)
            fail("invalid_playback_contracts", "model_action_dim must be positive");
        const auto &rtc = field(item, "rtc_mode", "playback_contract");
        if (!is_null(rtc) &&
            (!std::holds_alternative<std::string>(rtc.data) || string_value(rtc) != "guided"))
            fail("invalid_playback_contracts", "unsupported contracted RTC mode");
        if (const auto client = item.find("client_contract"); client != item.end())
            validate_client_contract(client->second, "playback_contract.client_contract",
                                     "invalid_playback_contracts");
    }
}

/// @brief Apply the exact per-kind schema and optionally extract ingress routing data.
void validate_schema(Kind kind, const Object &body, Ingress *route) {
    const auto name = enum_name(kind);
    switch (kind) {
    case Kind::client_hello:
    case Kind::server_welcome: {
        const bool hello = kind == Kind::client_hello;
        if (hello)
            exact_keys(body,
                       {"protocol_version", "robot_id", "client_instance_nonce",
                        "control_stream_ids", "playback_contracts"},
                       name, {"model_payload"});
        else
            exact_keys(body,
                       {"protocol_version", "session", "control_stream_ids", "playback_contracts"},
                       name, {"model_payload"});
        if (uint_field(body, "protocol_version") != protocol_version)
            fail("invalid_message", "unsupported client protocol version");
        if (hello) {
            check_identifier(string_field(body, "robot_id"), "robot_id");
            check_identifier(string_field(body, "client_instance_nonce"), "client_instance_nonce");
        } else
            (void)session_identity_from_value(field(body, "session"));
        const auto &roster_value = field(body, "control_stream_ids");
        const auto *roster_pointer = std::get_if<Array>(&roster_value.data);
        if (!roster_pointer)
            fail("invalid_roster");
        const auto &roster = *roster_pointer;
        if (roster.empty() || roster.size() > 64)
            fail("invalid_message", "control_stream_ids must be a bounded unique nonempty tuple");
        std::set<std::string_view> seen;
        for (const auto &item : roster) {
            const auto id = require_string(item, "control_stream_ids");
            check_identifier(id, "control_stream_id");
            if (!seen.insert(id).second)
                fail("invalid_message",
                     "control_stream_ids must be a bounded unique nonempty tuple");
        }
        validate_contracts(field(body, "playback_contracts"), roster);
        try {
            validate_model_payload(body);
        } catch (const std::invalid_argument &error) {
            fail("invalid_message", error.what());
        }
        break;
    }
    case Kind::clock_probe:
        exact_keys(body, {"session", "message_sequence", "probe_sequence", "gatekeeper_sent_ns"},
                   name);
        (void)session_identity_from_value(field(body, "session"));
        (void)uint_field(body, "message_sequence");
        (void)uint_field(body, "probe_sequence");
        (void)uint_field(body, "gatekeeper_sent_ns");
        break;
    case Kind::clock_probe_reply: {
        exact_keys(body,
                   {"session", "message_sequence", "probe_sequence", "gatekeeper_sent_ns",
                    "robot_received_ns", "robot_sent_ns"},
                   name);
        auto session = session_identity_from_value(field(body, "session"));
        const auto sequence = uint_field(body, "message_sequence");
        if (route) {
            route->sequence = sequence;
            route->session = std::move(session);
        }
        (void)uint_field(body, "probe_sequence");
        (void)uint_field(body, "gatekeeper_sent_ns");
        if (uint_field(body, "robot_sent_ns") < uint_field(body, "robot_received_ns"))
            fail("invalid_message", "robot clock probe send precedes receive");
        break;
    }
    case Kind::session_ready:
        exact_keys(body, {"session", "message_sequence", "clock_mapping_generation"}, name);
        (void)session_identity_from_value(field(body, "session"));
        (void)uint_field(body, "message_sequence");
        (void)uint_field(body, "clock_mapping_generation");
        break;
    case Kind::observation: {
        exact_keys(body,
                   {"identity", "message_sequence", "capture_ns", "clock_mapping_generation",
                    "feedback_revision", "coverage", "observation", "rtc_report"},
                   name, {"client_contract"});
        /// A per-request override of the stream's contract; omitted when unused.
        if (const auto client = body.find("client_contract"); client != body.end())
            validate_client_contract(client->second, "observation.client_contract",
                                     "invalid_client_contract");
        auto id = observation_identity_from_value(field(body, "identity"));
        const auto sequence = uint_field(body, "message_sequence");
        const auto capture = uint_field(body, "capture_ns");
        validate_feedback(body, id.session, id.control_stream_id, route, kind);
        if (route) {
            route->sequence = sequence;
            route->session = id.session;
            route->stream = id.control_stream_id;
            route->capture_ns = capture;
            route->observation = std::move(id);
        }
        break;
    }
    case Kind::outcome: {
        exact_keys(body,
                   {"session", "message_sequence", "request", "observation",
                    "observed_through_sequence", "status", "reason", "scheduled_ns",
                    "source_observed_ns", "dispatched_ns", "backend_completed_ns", "delivery",
                    "action_chunk"},
                   name, {"client_contract"});
        const auto session = session_identity_from_value(field(body, "session"));
        const auto request = request_identity_from_value(field(body, "request"));
        const auto observation = observation_identity_from_value(field(body, "observation"));
        validate_request_scope(session, request, observation);
        (void)uint_field(body, "message_sequence");
        const auto observed = uint_field(body, "observed_through_sequence");
        if (observed < observation.observation_sequence)
            fail("invalid_message", "observed-through sequence precedes observation");
        (void)uint_field(body, "scheduled_ns");
        (void)uint_field(body, "source_observed_ns");
        for (const auto name : {"dispatched_ns", "backend_completed_ns"}) {
            const auto &item = field(body, name);
            if (!is_null(item))
                (void)uint_value(item, name);
        }
        const auto &status_value = field(body, "status");
        const auto *status_ptr = std::get_if<std::string>(&status_value.data);
        if (!status_ptr) {
            if (std::holds_alternative<Array>(status_value.data) ||
                std::holds_alternative<Object>(status_value.data))
                fail("invalid_message", "unhashable outcome status");
            fail("invalid_status", "outcome status");
        }
        const auto &status = *status_ptr;
        const auto &reason = field(body, "reason");
        const auto &delivery = field(body, "delivery");
        const auto &chunk = field(body, "action_chunk");
        if (!is_null(reason))
            check_text(string_value(reason), "reason", false);
        if (status == "completed") {
            if (is_null(field(body, "backend_completed_ns")) || is_null(delivery) ||
                is_null(chunk) || !is_null(reason))
                fail("invalid_message",
                     "completed outcome requires completion, delivery and actions");
            validate_delivery_scope(observation, delivery_identity_from_value(delivery));
            /// The effective contract the server applied to this request; omitted
            /// when the request had none.
            if (const auto client = body.find("client_contract"); client != body.end())
                validate_client_contract(client->second, "outcome.client_contract",
                                         "invalid_client_contract");
            /// Shared model replies have a session-selected schema, checked by
            /// the model decoder before the SDK installs any of their rows.
            if (const auto *encoded = std::get_if<ModelBytes>(&chunk.data)) {
                if (encoded->data.empty())
                    fail("invalid_action_chunk", "empty shared model reply");
            } else {
                fail("invalid_action_chunk", "completed outcomes require OpenPI model bytes");
            }
        } else if (status == "skipped" || status == "superseded" || status == "expired" ||
                   status == "failed") {
            if (body.contains("client_contract"))
                fail("invalid_message", "only completed outcomes echo a client contract");
            if (!is_null(delivery) || !is_null(chunk) || is_null(reason))
                fail("invalid_message",
                     "non-completed outcome requires a reason and no delivery/actions");
        } else {
            fail("invalid_status", "outcome status");
        }
        if (!is_null(field(body, "dispatched_ns")) &&
            !is_null(field(body, "backend_completed_ns")) &&
            uint_field(body, "backend_completed_ns") < uint_field(body, "dispatched_ns"))
            fail("invalid_message", "backend completion cannot precede dispatch");
        break;
    }
    case Kind::installation_ack: {
        exact_keys(body,
                   {"session", "message_sequence", "request", "observation", "delivery",
                    "disposition", "reason", "accepted_action_count", "installed_ns",
                    "feedback_revision", "clock_mapping_generation", "coverage", "rtc_report"},
                   name);
        auto session = session_identity_from_value(field(body, "session"));
        auto request = request_identity_from_value(field(body, "request"));
        auto observation = observation_identity_from_value(field(body, "observation"));
        auto delivery = delivery_identity_from_value(field(body, "delivery"));
        validate_request_scope(session, request, observation);
        validate_delivery_scope(observation, delivery);
        const auto sequence = uint_field(body, "message_sequence");
        const auto &disposition_value = field(body, "disposition");
        const auto *disposition_ptr = std::get_if<std::string>(&disposition_value.data);
        if (!disposition_ptr)
            fail("invalid_disposition", "installation ack disposition");
        const auto &disposition = *disposition_ptr;
        const auto accepted = uint_field(body, "accepted_action_count");
        const auto &installed = field(body, "installed_ns");
        const auto &reason = field(body, "reason");
        std::optional<std::uint64_t> installed_ns;
        if (!is_null(installed))
            installed_ns = uint_value(installed, "installed_ns");
        if (!is_null(reason))
            check_text(string_value(reason), "reason");
        validate_feedback(body, session, delivery.control_stream_id, route, kind);
        if (disposition == "installed") {
            if (accepted < 1 || is_null(installed) || !is_null(reason))
                fail("invalid_message", "installed acknowledgement needs actions and install time");
        } else if (disposition == "rejected") {
            if (accepted != 0 || !is_null(installed) || is_null(reason) ||
                string_value(reason).empty())
                fail("invalid_message",
                     "rejected acknowledgement needs a reason and no install time");
        } else {
            fail("invalid_disposition", "installation ack disposition");
        }
        if (route) {
            route->sequence = sequence;
            route->session = session;
            route->stream = delivery.control_stream_id;
            route->ack = WireAck{
                std::move(session),
                std::move(request),
                std::move(observation),
                std::move(delivery),
                accepted,
                installed_ns,
                is_null(reason) ? std::nullopt : std::optional<std::string>(string_value(reason))};
        }
        break;
    }
    case Kind::playback_feedback: {
        exact_keys(body,
                   {"session", "message_sequence", "control_stream_id", "feedback_revision",
                    "clock_mapping_generation", "coverage", "rtc_report"},
                   name);
        auto session = session_identity_from_value(field(body, "session"));
        const auto sequence = uint_field(body, "message_sequence");
        const auto stream = string_field(body, "control_stream_id");
        check_identifier(stream, "control_stream_id");
        validate_feedback(body, session, stream, route, kind);
        if (route) {
            route->session = std::move(session);
            route->stream = stream;
            route->sequence = sequence;
        }
        break;
    }
    }

    /// Generic nested values are bounded independently of schema-specific
    /// checks; the converter preserves them without imposing action semantics.
    Budget budget;
    charge_node(budget, 9 + body.size());
    for (const auto key : {std::string_view("body"), std::string_view("kind"),
                           std::string_view("namespace"), std::string_view("version")})
        charge_string(budget, key.size());
    charge_string(budget, protocol_namespace.size());
    charge_string(budget, enum_name(kind).size());
    for (const auto &[key, value] : body) {
        charge_string(budget, key.size());
        validate_value_tree(value, budget, 1);
    }
}

} // namespace gatekeeper::robot_protocol::wire::detail
