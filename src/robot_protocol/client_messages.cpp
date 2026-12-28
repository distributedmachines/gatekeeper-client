/** @file client_messages.cpp
 * @brief Robot protocol client messages value types and operations.
 */

#include "gatekeeper/robot_protocol/client_messages.h"

#include <algorithm>
#include <utility>

namespace gatekeeper::robot_protocol::wire {
namespace {

/// @brief Test the wire null alternative used for absent optional fields.
bool is_null(const Value &value) {
    return std::holds_alternative<std::monostate>(value.data);
}

/// @brief Encode optional values as null or their exact wire representation.
template <typename T> Value optional_value(const std::optional<T> &value) {
    return value ? Value(*value) : Value{};
}

/// @brief Decode a nullable timestamp at the engine signed-int boundary.
std::optional<std::int64_t> optional_time(const Value &value, std::string_view name) {
    return is_null(value) ? std::nullopt : std::optional(require_engine_int64(value, name));
}

/// @brief Convert guided numeric rows to nested generic wire arrays.
Value rows_to_value(const ModelActions &rows) {
    Array result;
    result.reserve(rows.size());
    for (const auto &row : rows) {
        Array output;
        output.reserve(row.size());
        for (double value : row)
            output.emplace_back(value);
        result.emplace_back(std::move(output));
    }
    return result;
}

} // namespace

Outcome parse_outcome(const Message &message) {
    if (message.kind != Kind::outcome)
        throw CodecError("unexpected_message", "expected outcome");
    const auto get = [&](std::string_view key) -> const Value & {
        return require_field(message.body, key);
    };
    Outcome outcome;
    outcome.session = session_identity_from_value(get("session"));
    outcome.message_sequence = require_uint64(get("message_sequence"), "message_sequence");
    outcome.request = request_identity_from_value(get("request"));
    outcome.observation = observation_identity_from_value(get("observation"));
    outcome.observed_through_sequence =
        require_uint64(get("observed_through_sequence"), "observed_through_sequence");
    outcome.status = require_string(get("status"), "status");
    if (!is_null(get("reason")))
        outcome.reason = require_string(get("reason"), "reason");
    outcome.scheduled_ns = require_engine_int64(get("scheduled_ns"), "scheduled_ns");
    outcome.source_observed_ns =
        require_engine_int64(get("source_observed_ns"), "source_observed_ns");
    outcome.dispatched_ns = optional_time(get("dispatched_ns"), "dispatched_ns");
    outcome.backend_completed_ns =
        optional_time(get("backend_completed_ns"), "backend_completed_ns");
    if (!is_null(get("delivery")))
        outcome.delivery = delivery_identity_from_value(get("delivery"));
    if (const auto client = message.body.find("client_contract"); client != message.body.end())
        outcome.client_contract = client_contract_from_value(client->second);
    return outcome;
}

std::optional<ChunkCoverage> active_chunk_from_fields(const Object &fields) {
    const auto &id = require_field(fields, "current_request_id");
    const auto &source = require_field(fields, "current_source_observed_ns");
    const auto &first = require_field(fields, "current_first_tick_sequence");
    const auto &count = require_field(fields, "current_action_count");
    const auto &next = require_field(fields, "current_next_action_index");
    if (is_null(id) && is_null(source) && is_null(first) && is_null(count) && is_null(next))
        return std::nullopt;
    return ChunkCoverage{std::string(require_string(id, "current_request_id")),
                         require_int64(source, "current_source_observed_ns"),
                         require_int64(first, "current_first_tick_sequence"),
                         require_int64(count, "current_action_count"),
                         require_int64(next, "current_next_action_index")};
}

Value coverage_to_value(const ActionCoverageSnapshot &coverage) {
    coverage.validate();
    const auto &chunk = coverage.active_chunk;
    return Object{
        {"schema", std::string("action_coverage.v1")},
        {"observed_ns", coverage.observed_ns},
        {"tick_origin_ns", coverage.tick_origin_ns},
        {"actuation_rate_hz", coverage.actuation_rate_hz},
        {"last_attempted_sequence", coverage.last_attempted_sequence},
        {"current_request_id", chunk ? Value(chunk->request_id) : Value{}},
        {"current_source_observed_ns", chunk ? Value(chunk->source_observed_ns) : Value{}},
        {"current_first_tick_sequence", chunk ? Value(chunk->first_tick_sequence) : Value{}},
        {"current_next_action_index", chunk ? Value(chunk->next_index) : Value{}},
        {"current_action_count", chunk ? Value(chunk->action_count) : Value{}},
        {"last_actuated_source_observed_ns",
         optional_value(coverage.last_actuated_source_observed_ns)},
        {"last_actuated_pull_ns", optional_value(coverage.last_actuated_pull_ns)},
        {"last_completed_request_id", optional_value(coverage.last_completed_request_id)},
        {"last_completed_source_observed_ns",
         optional_value(coverage.last_completed_source_observed_ns)},
        {"last_completed_enqueue_ns", optional_value(coverage.last_completed_enqueue_ns)},
        {"last_chunk_request_id", optional_value(coverage.last_chunk_request_id)},
        {"last_chunk_source_observed_ns", optional_value(coverage.last_chunk_source_observed_ns)},
        {"last_chunk_completion_ns", optional_value(coverage.last_chunk_completion_ns)},
        {"last_chunk_reason", optional_value(coverage.last_chunk_reason)},
        {"ever_covered", coverage.ever_covered}};
}

Value rtc_report_to_value(const std::optional<RTCPlaybackReport> &report) {
    if (!report)
        return {};
    report->validate();
    return Object{
        {"schema_version", std::uint64_t{1}},
        {"delivery", report->delivery ? delivery_identity_to_value(*report->delivery) : Value{}},
        {"request", report->request ? request_identity_to_value(*report->request) : Value{}},
        {"model_actions", rows_to_value(report->model_actions)},
        {"first_tick_sequence", optional_value(report->first_tick_sequence)},
        {"reported_next_index", report->reported_next_index},
        {"measured_ns", report->measured_ns},
        {"feedback_revision", report->feedback_revision},
        {"clock_mapping_generation", report->clock_mapping_generation},
        {"schedule",
         Object{{"origin_ns", report->schedule.origin_ns}, {"rate_hz", report->schedule.rate_hz}}}};
}

ClientContract client_contract_from_value(const Value &value) {
    const auto &fields = require_object(value, "client_contract");
    const auto limit = [&](const char *key, const char *path) -> std::optional<std::int64_t> {
        const auto found = fields.find(key);
        if (found == fields.end())
            return std::nullopt;
        return require_engine_int64(found->second, path);
    };
    ClientContract result{
        limit("max_action_age_ns", "client_contract.max_action_age_ns"),
        limit("max_observation_to_install_ns", "client_contract.max_observation_to_install_ns")};
    if (result.empty())
        throw CodecError("invalid_client_contract", "client_contract must declare a limit");
    result.validate();
    return result;
}

Value client_contract_to_value(const ClientContract &contract) {
    contract.validate();
    if (contract.empty())
        throw std::invalid_argument("an empty client contract has no wire encoding");
    Object limits;
    if (contract.max_action_age_ns)
        limits.emplace("max_action_age_ns", *contract.max_action_age_ns);
    if (contract.max_observation_to_install_ns)
        limits.emplace("max_observation_to_install_ns", *contract.max_observation_to_install_ns);
    return limits;
}

std::vector<ControlStreamContract> playback_contracts_from_value(const Value &value) {
    std::vector<ControlStreamContract> contracts;
    for (const auto &item : require_array(value, "playback_contracts")) {
        const auto &body = require_object(item, "playback_contract");
        auto integer = [&](const char *key) { return require_engine_int64(body.at(key), key); };
        const auto &rtc = body.at("rtc_mode");
        std::optional<std::string> mode;
        if (!is_null(rtc))
            mode = require_string(rtc, "rtc_mode");
        ModelContract model{std::string(require_string(body.at("model_id"), "model_id")),
                            integer("action_horizon"), integer("action_dim"), std::move(mode),
                            std::nullopt};
        if (const auto it = body.find("model_action_dim"); it != body.end() && !is_null(it->second))
            model.model_action_dim = require_engine_int64(it->second, "model_action_dim");
        if (model.model_action_dim == model.action_dim)
            model.model_action_dim.reset();
        /// An omitted client_contract object means no limits are declared.
        ClientContract client;
        if (const auto found = body.find("client_contract"); found != body.end())
            client = client_contract_from_value(found->second);
        contracts.push_back(
            {std::string(require_string(body.at("control_stream_id"), "control_stream_id")),
             integer("tick_origin_ns"),
             {std::move(model),
              require_finite_double(body.at("actuation_rate_hz"), "actuation_rate_hz")},
             client});
    }
    return contracts;
}

Value playback_contract_to_value(const ControlStreamContract &contract) {
    contract.validate();
    Object result{{"control_stream_id", contract.control_stream_id},
                  {"tick_origin_ns", contract.tick_origin_ns},
                  {"actuation_rate_hz", contract.playback.actuation_rate_hz},
                  {"model_id", contract.playback.model.model_id},
                  {"action_horizon", contract.playback.model.action_horizon},
                  {"action_dim", contract.playback.model.action_dim},
                  {"rtc_mode", optional_value(contract.playback.model.rtc_mode)}};
    if (contract.playback.model.model_action_dim &&
        *contract.playback.model.model_action_dim != contract.playback.model.action_dim)
        result.emplace("model_action_dim", *contract.playback.model.model_action_dim);
    /// Omit the object entirely when nothing is declared: one canonical encoding.
    if (!contract.client_contract.empty())
        result.emplace("client_contract", client_contract_to_value(contract.client_contract));
    return result;
}

Value playback_contracts_to_value(const std::vector<ControlStreamContract> &contracts) {
    Array result;
    result.reserve(contracts.size());
    for (const auto &contract : contracts)
        result.emplace_back(playback_contract_to_value(contract));
    return result;
}

Message make_observation(const ObservationIdentity &identity, std::int64_t capture_ns,
                         std::int64_t mapping_generation, std::int64_t feedback_revision,
                         const ActionCoverageSnapshot &coverage,
                         const std::optional<RTCPlaybackReport> &report, Object observation,
                         const ClientContract &contract) {
    /// Initializer-list elements are const, so inserting this body from a
    /// temporary map copies each nested Value, including owned camera buffers.
    /// Emplace fields individually so the caller-owned observation can move
    /// directly into the validated message.
    Object body;
    body.emplace("identity", observation_identity_to_value(identity));
    body.emplace("message_sequence", std::uint64_t{0});
    body.emplace("capture_ns", capture_ns);
    body.emplace("clock_mapping_generation", mapping_generation);
    body.emplace("feedback_revision", feedback_revision);
    body.emplace("coverage", coverage_to_value(coverage));
    body.emplace("rtc_report", rtc_report_to_value(report));
    body.emplace("observation", Value(std::move(observation)));
    if (!contract.empty())
        body.emplace("client_contract", client_contract_to_value(contract));
    return make_message(Kind::observation, std::move(body));
}

Message make_playback_feedback(const SessionIdentity &session, std::string stream,
                               std::int64_t mapping_generation, std::int64_t feedback_revision,
                               const ActionCoverageSnapshot &coverage,
                               const std::optional<RTCPlaybackReport> &report) {
    return make_message(Kind::playback_feedback, {{"session", session_identity_to_value(session)},
                                                  {"control_stream_id", std::move(stream)},
                                                  {"message_sequence", std::uint64_t{0}},
                                                  {"clock_mapping_generation", mapping_generation},
                                                  {"feedback_revision", feedback_revision},
                                                  {"coverage", coverage_to_value(coverage)},
                                                  {"rtc_report", rtc_report_to_value(report)}});
}

Message make_installation_ack(const InstallationAck &ack) {
    ack.validate();
    const std::string disposition =
        ack.disposition == InstallationDisposition::installed ? "installed" : "rejected";
    return make_message(Kind::installation_ack,
                        {{"session", session_identity_to_value(ack.session)},
                         {"message_sequence", ack.message_sequence},
                         {"request", request_identity_to_value(ack.request)},
                         {"observation", observation_identity_to_value(ack.observation)},
                         {"delivery", delivery_identity_to_value(ack.delivery)},
                         {"disposition", disposition},
                         {"reason", optional_value(ack.rejection_reason)},
                         {"accepted_action_count", ack.accepted_action_count},
                         {"installed_ns", optional_value(ack.installed_ns)},
                         {"feedback_revision", ack.feedback_revision},
                         {"clock_mapping_generation", ack.clock_mapping_generation},
                         {"coverage", coverage_to_value(ack.coverage)},
                         {"rtc_report", rtc_report_to_value(ack.rtc_report)}});
}

} // namespace gatekeeper::robot_protocol::wire
