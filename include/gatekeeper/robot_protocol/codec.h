/** @file codec.h
 * @brief Canonical robot protocol values and binary MessagePack codec contract.
 */

#pragma once

#include "gatekeeper/robot_protocol/identities.h"
#include "gatekeeper/robot_protocol/wire_value.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace gatekeeper::robot_protocol::wire {

/// @brief Message types in the robot WebSocket protocol.
enum class Kind {
    client_hello,      ///< Robot identity, nonce and requested stream roster.
    server_welcome,    ///< Negotiated session identity and accepted stream contracts.
    clock_probe,       ///< Server timestamp used to measure robot/server clock offset.
    clock_probe_reply, ///< Robot receive/send timestamps paired with a clock probe.
    session_ready,     ///< Robot confirmation that clock qualification is complete.
    observation,       ///< Robot observation plus current playback feedback.
    outcome,           ///< Inference result or terminal request status sent to the robot.
    installation_ack,  ///< Robot result confirming installation or rejection of an outcome.
    playback_feedback, ///< Robot playback coverage and optional guided suffix update.
};

/// @brief Decoded protocol kind and its schema-validated body.
struct Message {
    /// @brief Typed protocol message kind.
    Kind kind;
    /// @brief Canonical schema-validated body.
    Object body;
    /// @brief Structural equality.
    friend bool operator==(const Message &, const Message &) = default;
};

/// Stable rejection categories match the Python codec's public reasons.
/// @brief Protocol rejection with stable category and explanatory detail.
class CodecError : public std::runtime_error {
  public:
    /// @brief Construct a stable protocol error.
    CodecError(std::string reason, std::string detail = {});
    /// @brief Return the stable machine-readable rejection category.
    const std::string &reason() const noexcept { return reason_; }
    /// @brief Return diagnostic context, which may be empty.
    const std::string &detail() const noexcept { return detail_; }

  private:
    /// Stable machine-readable protocol rejection category.
    std::string reason_;
    /// Optional diagnostic field path or context.
    std::string detail_;
};

/// @brief Stable protocol namespace carried by every message.
inline constexpr std::string_view protocol_namespace = "gatekeeper.client";
/// @brief Base robot message schema version.
/// @details Version 2 moved freshness limits out of the playback contract and into
/// client contracts, which observations may override and outcomes echo.
inline constexpr std::uint64_t protocol_version = 2;
/// @brief Maximum complete encoded message size.
inline constexpr std::size_t max_message_bytes = 16U * 1024U * 1024U;
/// @brief Maximum size for one binary ndarray or model payload.
inline constexpr std::size_t max_binary_payload_bytes = 8U * 1024U * 1024U;
/// @brief Maximum total ndarray bytes in one message.
inline constexpr std::size_t max_message_array_bytes = 8U * 1024U * 1024U;

/// Validates canonical version 1 bytes and returns an owning Message. Invalid frames
/// throw CodecError with a stable reason. The input span is borrowed for the call.
/// @brief Validate and decode borrowed canonical version 1 bytes into owning values.
/// @throws CodecError with a stable reason for malformed, oversized, or noncanonical input.
Message decode_message(std::span<const std::uint8_t> bytes);
/// Retains validated binary ndarray fields as immutable slices of the supplied
/// frame. The caller must keep the shared frame immutable. The returned Message
/// owns those slices for its full lifetime.
/// @brief Decode a shared immutable frame while retaining bounded binary slices.
/// @throws CodecError for malformed input; null ownership is rejected.
Message decode_message(std::shared_ptr<const std::vector<std::uint8_t>> bytes);
/// Transfers caller-owned capacity into the encoded frame. This overload is
/// intended for a connection that prepared its first large frame buffer during
/// setup. The default keeps ordinary codec calls unchanged. Ownership moves to
/// the returned vector, which may outlive this call. Existing storage contents
/// are discarded while its capacity is retained.
/// @brief Validate and encode a message, optionally reusing caller capacity.
/// @throws CodecError if the value violates the protocol schema or size limits.
std::vector<std::uint8_t> encode_message(const Message &message,
                                         std::vector<std::uint8_t> initial_storage = {});

/// `make_message` applies the same exact nested schema validation as decode and
/// encode. The body remains generic so observations/actions preserve the Python
/// wire domain instead of being forced through engine numeric action records.
/// @brief Validate a typed body and construct a protocol message.
/// @throws CodecError when the body does not match the exact kind schema.
Message make_message(Kind kind, Object body);
/// @brief Return the canonical wire spelling for a known kind.
std::string_view kind_name(Kind kind);
/// @brief Parse a canonical message-kind spelling.
/// @throws CodecError for unknown names.
Kind parse_kind(std::string_view name);

/// @brief Extract an object or throw a path-aware CodecError.
const Object &require_object(const Value &value, std::string_view path);
/// @brief Extract an array or throw a path-aware CodecError.
const Array &require_array(const Value &value, std::string_view path);
/// @brief Find a required object member or report its path.
const Value &require_field(const Object &object, std::string_view name,
                           std::string_view path = "body");
/// @brief Extract a UTF-8 string without copying.
std::string_view require_string(const Value &value, std::string_view path);
/// @brief Extract a boolean without accepting integer substitutes.
bool require_bool(const Value &value, std::string_view path);
/// @brief Extract an unsigned wire integer without narrowing.
std::uint64_t require_uint64(const Value &value, std::string_view path);
/// @brief Extract a signed wire integer without accepting unsigned overflow.
std::int64_t require_int64(const Value &value, std::string_view path);
/// @brief Extract a finite double, optionally requiring a positive value.
double require_finite_double(const Value &value, std::string_view path, bool positive = false);
/// @brief Narrow an integer to the engine signed range with checked failure.
std::int64_t require_engine_int64(const Value &value, std::string_view path);

/// @brief Encode session identity.
Value session_identity_to_value(const SessionIdentity &identity);
/// @brief Decode session identity.
SessionIdentity session_identity_from_value(const Value &value);
/// @brief Encode request identity.
Value request_identity_to_value(const RequestIdentity &identity);
/// @brief Decode request identity.
RequestIdentity request_identity_from_value(const Value &value);
/// @brief Encode observation identity.
Value observation_identity_to_value(const ObservationIdentity &identity);
/// @brief Decode observation identity.
ObservationIdentity observation_identity_from_value(const Value &value);
/// @brief Encode delivery identity.
Value delivery_identity_to_value(const DeliveryIdentity &identity);
/// @brief Decode delivery identity.
DeliveryIdentity delivery_identity_from_value(const Value &value);

} // namespace gatekeeper::robot_protocol::wire
