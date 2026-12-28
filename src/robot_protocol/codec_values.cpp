/** @file codec_values.cpp
 * @brief Robot protocol codec values value types and operations.
 */

#include "gatekeeper/robot_protocol/codec.h"

#include <cmath>
#include <limits>
#include <string>

namespace gatekeeper::robot_protocol::wire {
namespace {

/// @brief Throw a codec error with the supplied stable reason and detail.
/// @param reason Machine-readable validation category.
/// @param detail Optional offending field path or value description.
/// @throws CodecError Always.
[[noreturn]] void invalid(std::string reason, std::string detail = {}) {
    throw CodecError(std::move(reason), std::move(detail));
}

/// @brief Store an unsigned protocol value without narrowing it to a signed integer.
/// @param value Nonnegative value to encode.
/// @return A wire value holding the original unsigned integer.
Value nonnegative_value(std::uint64_t value) {
    return Value(value);
}

} // namespace

const Object &require_object(const Value &value, std::string_view path) {
    if (const auto *object = std::get_if<Object>(&value.data))
        return *object;
    invalid("invalid_map", std::string(path));
}

const Array &require_array(const Value &value, std::string_view path) {
    if (const auto *array = std::get_if<Array>(&value.data))
        return *array;
    invalid("invalid_array", std::string(path));
}

const Value &require_field(const Object &object, std::string_view name, std::string_view path) {
    const auto found = object.find(name);
    if (found == object.end())
        invalid("missing_field", std::string(path) + "." + std::string(name));
    return found->second;
}

std::string_view require_string(const Value &value, std::string_view path) {
    if (const auto *text = std::get_if<std::string>(&value.data))
        return *text;
    invalid("invalid_string", std::string(path));
}

bool require_bool(const Value &value, std::string_view path) {
    if (const auto *boolean = std::get_if<bool>(&value.data))
        return *boolean;
    invalid("invalid_boolean", std::string(path));
}

std::uint64_t require_uint64(const Value &value, std::string_view path) {
    if (const auto *integer = std::get_if<std::uint64_t>(&value.data))
        return *integer;
    if (const auto *integer = std::get_if<std::int64_t>(&value.data); integer && *integer >= 0)
        return static_cast<std::uint64_t>(*integer);
    invalid("invalid_integer", std::string(path));
}

std::int64_t require_int64(const Value &value, std::string_view path) {
    if (const auto *integer = std::get_if<std::int64_t>(&value.data))
        return *integer;
    if (const auto *integer = std::get_if<std::uint64_t>(&value.data);
        integer && *integer <= static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()))
        return static_cast<std::int64_t>(*integer);
    invalid("invalid_integer", std::string(path));
}

double require_finite_double(const Value &value, std::string_view path, bool positive) {
    double number{};
    if (const auto *floating = std::get_if<double>(&value.data))
        number = *floating;
    else if (const auto *integer = std::get_if<std::int64_t>(&value.data))
        number = static_cast<double>(*integer);
    else if (const auto *integer = std::get_if<std::uint64_t>(&value.data))
        number = static_cast<double>(*integer);
    else
        invalid("invalid_number", std::string(path));
    if (!std::isfinite(number) || (positive && number <= 0.0))
        invalid("invalid_number", std::string(path));
    return number;
}

std::int64_t require_engine_int64(const Value &value, std::string_view path) {
    try {
        return require_int64(value, path);
    } catch (const CodecError &) {
        throw CodecError("integer_out_of_engine_range", std::string(path));
    }
}

Value session_identity_to_value(const SessionIdentity &identity) {
    identity.validate();
    return Value(Object{
        {"gatekeeper_generation", Value(identity.gatekeeper_generation)},
        {"robot_id", Value(identity.robot_id)},
        {"robot_session_generation", nonnegative_value(identity.robot_session_generation)},
    });
}

Value request_identity_to_value(const RequestIdentity &identity) {
    identity.validate();
    return Value(Object{
        {"gatekeeper_generation", Value(identity.gatekeeper_generation)},
        {"request_id", Value(identity.request_id)},
    });
}

Value observation_identity_to_value(const ObservationIdentity &identity) {
    identity.validate();
    return Value(Object{
        {"session", session_identity_to_value(identity.session)},
        {"control_stream_id", Value(identity.control_stream_id)},
        {"observation_sequence", nonnegative_value(identity.observation_sequence)},
    });
}

Value delivery_identity_to_value(const DeliveryIdentity &identity) {
    identity.validate();
    return Value(Object{
        {"robot_session_generation", nonnegative_value(identity.robot_session_generation)},
        {"control_stream_id", Value(identity.control_stream_id)},
        {"delivery_revision", nonnegative_value(identity.delivery_revision)},
    });
}

} // namespace gatekeeper::robot_protocol::wire
