/** @file codec.cpp
 * @brief Robot message kind parsing, construction, and canonical frame decoding.
 */

#include "robot_protocol/codec/detail.h"

namespace gatekeeper::robot_protocol::wire {
using namespace detail;

/// @brief Construct a runtime error while preserving stable reason/detail fields.
CodecError::CodecError(std::string reason, std::string detail)
    : std::runtime_error(detail.empty() ? reason : reason + ": " + detail),
      reason_(std::move(reason)), detail_(std::move(detail)) {}

/// @brief Return the protocol spelling for a typed message kind.
std::string_view kind_name(Kind kind) {
    return enum_name(kind);
}

/// @brief Parse a canonical message kind or reject the unsupported name.
Kind parse_kind(std::string_view name) {
    for (const auto kind : {Kind::client_hello, Kind::server_welcome, Kind::clock_probe,
                            Kind::clock_probe_reply, Kind::session_ready, Kind::observation,
                            Kind::outcome, Kind::installation_ack, Kind::playback_feedback}) {
        if (enum_name(kind) == name)
            return kind;
    }
    fail("unsupported_kind", std::string(name));
}

/// @brief Validate and construct one protocol message from typed fields.
Message make_message(Kind kind, Object body) {
    validate_schema(kind, body);
    return Message{kind, std::move(body)};
}

/// @brief Validate and encode a message into an optionally preallocated frame.
std::vector<std::uint8_t> encode_message(const Message &message,
                                         std::vector<std::uint8_t> initial_storage) {
    validate_schema(message.kind, message.body);
    auto result = pack_message(message, std::move(initial_storage));
    return result;
}

namespace {
/// @brief Decode one envelope, retain optional frame views, and prove canonical bytes.
Message decode_message_impl(std::span<const std::uint8_t> bytes,
                            const std::shared_ptr<const std::vector<std::uint8_t>> &owner,
                            Ingress *route = nullptr) {
    auto handle = unpack_frame(bytes, static_cast<bool>(owner));
    const auto &raw = handle.get();
    Value raw_value = from_object(raw, 0, owner);
    const auto &envelope = require_object(raw_value, "envelope");
    exact_keys(envelope, {"namespace", "version", "kind", "body"}, "envelope");
    const auto &ns_value = field(envelope, "namespace", "envelope");
    if (!std::holds_alternative<std::string>(ns_value.data) ||
        string_field(envelope, "namespace", "envelope") != protocol_namespace)
        fail("unsupported_namespace");
    const auto &version_value = field(envelope, "version", "envelope");
    const auto *version_unsigned = std::get_if<std::uint64_t>(&version_value.data);
    const auto *version_signed = std::get_if<std::int64_t>(&version_value.data);
    if ((!version_unsigned || *version_unsigned != protocol_version) &&
        (!version_signed || *version_signed != static_cast<std::int64_t>(protocol_version)))
        fail("unsupported_version");
    const auto &kind_value = field(envelope, "kind", "envelope");
    const auto *kind_text = std::get_if<std::string>(&kind_value.data);
    if (!kind_text)
        fail("invalid_kind");
    const auto kind = parse_kind(*kind_text);
    const auto &raw_body = require_object(field(envelope, "body", "envelope"), "body");
    Budget budget;
    Value decoded_body = decode_specials(field(envelope, "body", "envelope"), budget);
    (void)require_object(decoded_body, "body");
    auto body = std::move(std::get<Object>(decoded_body.data));
    validate_schema(kind, body, route);
    Message result{kind, std::move(body)};
    if (has_noncanonical_schedule_rate(kind, result.body))
        fail("noncanonical_encoding");

    /// Repack the validated parser tree and compare writes directly to the
    /// received frame, preserving the existing canonical check without a buffer.
    (void)raw_body;
    reject_uncompacted_float_sequences(raw_value);
    check_sorted_maps(raw);
    if (!packed_object_matches(raw, bytes))
        fail("noncanonical_encoding");
    return result;
}
} // namespace

/// @brief Decode an immutable message and fill its sequenced routing metadata.
Message decode_ingress(const std::shared_ptr<const std::vector<std::uint8_t>> &bytes,
                       Ingress &route) {
    // Each message kind fills only its own fields, so drop those of an earlier frame.
    route = {};
    if (!bytes)
        fail("size_limit", "message bytes");
    return decode_message_impl(*bytes, bytes, &route);
}

/// @brief Decode a borrowed frame whose binary values are copied into ownership.
Message decode_message(std::span<const std::uint8_t> bytes) {
    return decode_message_impl(bytes, {});
}

/// @brief Decode a shared immutable frame and retain safe bounded binary views.
Message decode_message(std::shared_ptr<const std::vector<std::uint8_t>> bytes) {
    if (!bytes)
        fail("size_limit", "message bytes");
    return decode_message_impl(*bytes, bytes);
}

} // namespace gatekeeper::robot_protocol::wire
