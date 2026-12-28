/** @file client_messages.h
 * @brief Robot protocol client messages value types and operations.
 */

#pragma once

#include "gatekeeper/robot_protocol/actions.h"
#include "gatekeeper/robot_protocol/codec.h"
#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/installation_ack.h"

namespace gatekeeper::robot_protocol::wire {

/// Typed robot-side view of a received outcome. Times carried by the server
/// are kept in their wire clock domains; source_observed_ns is a robot timestamp.
/// @brief Robot-side view of a validated terminal result envelope.
struct Outcome {
    /// @brief Session that received the result.
    SessionIdentity session;
    /// @brief Server-to-robot message sequence.
    std::uint64_t message_sequence{};
    /// @brief Inference request associated with the result.
    RequestIdentity request;
    /// @brief Observation that produced the request.
    ObservationIdentity observation;
    /// @brief Highest observation sequence covered by this server message.
    std::uint64_t observed_through_sequence{};
    /// @brief Terminal outcome category.
    std::string status;
    /// @brief Optional failure detail.
    std::optional<std::string> reason;
    /// @brief Time the server scheduled the request, in the server clock domain.
    std::int64_t scheduled_ns{};
    /// @brief Original observation capture time in robot clock domain.
    std::int64_t source_observed_ns{};
    /// @brief Optional backend dispatch time in server clock domain.
    std::optional<std::int64_t> dispatched_ns;
    /// @brief Optional backend completion time in server clock domain.
    std::optional<std::int64_t> backend_completed_ns;
    /// @brief Optional installation delivery identity.
    std::optional<DeliveryIdentity> delivery;
    /// @brief Effective freshness and timing limits the server applied to this
    /// request: the observation's override over the stream's welcome contract.
    /// Empty when the request had no limits. Only completed outcomes carry one.
    ClientContract client_contract{};
};

/// Read the delivery envelope after wire validation. The action value remains
/// in the message for the robot's negotiated playback decoder.
/// @brief Parse identity, status, timestamps, and delivery from a validated outcome.
/// @throws CodecError when the message is not a valid outcome.
Outcome parse_outcome(const Message &message);
/// Decode jointly nullable flat wire fields, checking integer range at the native boundary.
/// @brief Decode jointly nullable active-chunk feedback fields.
/// @return Empty when all fields are absent; partial tuples are rejected.
std::optional<ChunkCoverage> active_chunk_from_fields(const Object &fields);
/// @brief Convert action coverage into its canonical wire object.
Value coverage_to_value(const ActionCoverageSnapshot &coverage);
/// @brief Convert an optional guided playback report to its wire value.
Value rtc_report_to_value(const std::optional<RTCPlaybackReport> &report);
/// Materialize the ordered roster from a schema-validated hello or welcome.
/// Throws if unsigned wire dimensions or times exceed the SDK signed range.
/// @brief Decode ordered stream contracts from a schema-validated hello or welcome.
/// @throws CodecError when dimensions or times exceed the SDK signed range.
std::vector<ControlStreamContract> playback_contracts_from_value(const Value &value);
/// @brief Decode a schema-validated, nonempty client contract object.
/// @throws CodecError when a limit is out of range or none is declared.
ClientContract client_contract_from_value(const Value &value);
/// @brief Encode a nonempty client contract as its canonical wire object.
/// @throws std::invalid_argument when the contract is empty or invalid.
Value client_contract_to_value(const ClientContract &contract);
/// @brief Encode one validated stream contract as its canonical wire object.
/// @details The optional `client_contract` member is omitted when no limit is declared.
/// @throws std::invalid_argument when the contract is invalid.
Value playback_contract_to_value(const ControlStreamContract &contract);
/// @brief Encode stream contracts in roster order.
Value playback_contracts_to_value(const std::vector<ControlStreamContract> &contracts);

/// @brief Build an observation message with capture and current playback feedback.
/// @details The observation object is moved into the returned message. A nonempty
/// `contract` overrides the stream's contract for this request only, limit by limit.
Message make_observation(const ObservationIdentity &identity, std::int64_t capture_ns,
                         std::int64_t mapping_generation, std::int64_t feedback_revision,
                         const ActionCoverageSnapshot &coverage,
                         const std::optional<RTCPlaybackReport> &report, Object observation,
                         const ClientContract &contract = {});
/// @brief Build a feedback message for one stream and revision.
Message make_playback_feedback(const SessionIdentity &session, std::string stream,
                               std::int64_t mapping_generation, std::int64_t feedback_revision,
                               const ActionCoverageSnapshot &coverage,
                               const std::optional<RTCPlaybackReport> &report);
/// @brief Convert an installation result and its feedback into a wire message.
Message make_installation_ack(const InstallationAck &ack);

} // namespace gatekeeper::robot_protocol::wire
