/** @file detail.h
 * @brief Robot protocol detail value types and operations.
 */

#pragma once
/// Private codec contracts shared by orchestration, representation and schemas.
/// No runtime engine dependency and no public API beyond robot_protocol/codec.h.
#include "gatekeeper/robot_protocol/ingress.h"
#include "utils/utf8.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <msgpack.hpp>
#include <set>
#include <string>
#include <type_traits>
#include <utility>

namespace gatekeeper::robot_protocol::wire::detail {
using client_detail::valid_utf8;

/// @brief Reserved marker for the canonical ndarray envelope.
inline constexpr std::string_view ndarray_tag = "$gatekeeper.ndarray.v1";
/// @brief Reserved marker for float64 action sequences.
inline constexpr std::string_view float64_tag = "$gatekeeper.float64_sequence.v1";
/// @brief Reserved marker for opaque OpenPI model bytes.
inline constexpr std::string_view model_bytes_tag = "$gatekeeper.openpi.v1";
/// @brief Maximum element count for one ndarray.
inline constexpr std::uint64_t max_array_elements = 2'000'000;
/// @brief Maximum byte count for one ndarray.
inline constexpr std::size_t max_array_bytes = max_binary_payload_bytes;
/// @brief Aggregate ndarray byte budget for one message.
inline constexpr std::size_t max_aggregate_array_bytes = max_message_array_bytes;
/// @brief Aggregate ndarray element budget for one message.
inline constexpr std::uint64_t max_aggregate_array_elements = 2'000'000;
/// @brief Maximum ndarray rank.
inline constexpr std::size_t max_array_rank = 6;
/// @brief Maximum generic object entries.
inline constexpr std::size_t max_map_entries = 64;
/// @brief Maximum generic array items.
inline constexpr std::size_t max_array_items = 256;
/// @brief Maximum recursively visited values.
inline constexpr std::size_t max_nodes = 16'384;
/// @brief Maximum nested value depth.
inline constexpr std::size_t max_depth = 16;
/// @brief Maximum UTF-8 byte length of one string.
inline constexpr std::size_t max_string_bytes = 64U * 1024U;
/// @brief Aggregate string byte budget for one message.
inline constexpr std::size_t max_aggregate_string_bytes = 2U * 1024U * 1024U;
/// @brief Maximum encoded byte length of one identifier.
inline constexpr std::size_t max_identifier_bytes = 256;
/// @brief Minimum row length eligible for compact float64 sequence encoding.
inline constexpr std::size_t float64_sequence_threshold = 16;

/// @brief Throw a CodecError with stable reason and optional detail.
[[noreturn]] inline void fail(std::string reason, std::string detail = {}) {
    throw CodecError(std::move(reason), std::move(detail));
}

/// @brief Validate UTF-8 text and its per-value size/emptiness constraints.
inline void check_text(std::string_view text, std::string_view path, bool allow_empty = true) {
    if ((!allow_empty && text.empty()) || text.size() > max_string_bytes || !valid_utf8(text))
        fail(text.size() > max_string_bytes ? "size_limit" : "invalid_string", std::string(path));
}

/// @brief Validate a nonempty, bounded protocol identifier.
inline void check_identifier(std::string_view text, std::string_view path) {
    check_text(text, path, false);
    if (text.size() > max_identifier_bytes)
        fail("size_limit", std::string(path) + " identifier");
}

/// @brief Append a field name to its dotted error path.
inline std::string path_join(std::string_view base, std::string_view field) {
    std::string path(base);
    if (!path.empty())
        path.push_back('.');
    path.append(field);
    return path;
}

/// @brief Retrieve a required value using a path-aware codec error.
inline const Value &field(const Object &object, std::string_view name,
                          std::string_view base = "body") {
    return require_field(object, name, base);
}

/// @brief Retrieve a required object member.
inline const Object &object_field(const Object &object, std::string_view name,
                                  std::string_view base = "body") {
    return require_object(field(object, name, base), path_join(base, name));
}

/// @brief Retrieve a required array member.
inline const Array &array_field(const Object &object, std::string_view name,
                                std::string_view base = "body") {
    return require_array(field(object, name, base), path_join(base, name));
}

/// @brief Retrieve a required string member without copying.
inline std::string_view string_field(const Object &object, std::string_view name,
                                     std::string_view base = "body") {
    return require_string(field(object, name, base), path_join(base, name));
}

/// @brief Retrieve a required nonnegative integer member.
inline std::uint64_t uint_field(const Object &object, std::string_view name,
                                std::string_view base = "body") {
    return require_uint64(field(object, name, base), path_join(base, name));
}

/// @brief Enforce a required key set and reject unrecognized members.
inline void exact_keys(const Object &object, std::initializer_list<std::string_view> required,
                       std::string_view name,
                       std::initializer_list<std::string_view> optional = {}) {
    std::set<std::string_view> expected(required.begin(), required.end());
    std::vector<std::string_view> missing;
    for (auto key : expected) {
        if (!object.contains(key))
            missing.push_back(key);
    }
    if (!missing.empty()) {
        std::sort(missing.begin(), missing.end());
        fail("missing_field", path_join(name, missing.front()));
    }
    for (const auto &[key, unused] : object) {
        (void)unused;
        if (!expected.contains(key) && std::ranges::find(optional, key) == optional.end())
            fail("unknown_field", path_join(name, key));
    }
}

/// @brief Extract a string value or reject it as invalid_string.
inline std::string_view string_value(const Value &value) {
    const auto *item = std::get_if<std::string>(&value.data);
    if (!item)
        fail("invalid_string");
    return *item;
}

/// @brief Extract a nonnegative signed/unsigned integer without loss.
inline std::uint64_t uint_value(const Value &value, std::string_view path) {
    if (const auto *item = std::get_if<std::uint64_t>(&value.data))
        return *item;
    if (const auto *item = std::get_if<std::int64_t>(&value.data); item && *item >= 0)
        return static_cast<std::uint64_t>(*item);
    fail("invalid_integer", std::string(path));
}

/// @brief Convert a wire uint64 to size_t with a range check.
inline std::size_t checked_size(std::uint64_t value, std::string_view name) {
    if (value > std::numeric_limits<std::size_t>::max())
        fail("size_limit", std::string(name));
    return static_cast<std::size_t>(value);
}

/// @brief Multiply ndarray dimensions under the configured element budget.
inline std::uint64_t product(const std::vector<std::uint64_t> &shape, std::string_view name) {
    std::uint64_t result = 1;
    for (const auto dimension : shape) {
        if (dimension != 0 && result > max_array_elements / dimension)
            fail("size_limit", std::string(name));
        result *= dimension;
    }
    return result;
}

/// @brief Validate and multiply ndarray dimensions using wire error categories.
inline std::uint64_t ndarray_product(const std::vector<std::uint64_t> &shape) {
    std::uint64_t result = 1;
    for (const auto dimension : shape) {
        if (dimension != 0 && result > max_array_elements / dimension)
            fail("invalid_array", "shape, dtype, or byte count mismatch");
        result *= dimension;
    }
    return result;
}

/// @brief Per-message counters enforcing aggregate string/array/node limits.
struct Budget {
    /// Aggregate UTF-8 and map-key bytes charged so far.
    std::size_t string_bytes{};
    /// Aggregate ndarray payload bytes charged so far.
    std::size_t array_bytes{};
    /// Aggregate ndarray element count charged so far.
    std::uint64_t array_elements{};
    /// Generic value/map-key nodes charged against nesting/size limits.
    std::size_t nodes{};
};

/// @brief Charge string bytes and reject any budget overrun.
inline void charge_string(Budget &budget, std::size_t bytes) {
    if (bytes > max_string_bytes || bytes > max_aggregate_string_bytes - budget.string_bytes)
        fail("size_limit", "aggregate string bytes");
    budget.string_bytes += bytes;
}

/// @brief Charge ndarray bytes and elements under aggregate limits.
inline void charge_array(Budget &budget, std::size_t bytes, std::uint64_t elements) {
    if (bytes > max_array_bytes || bytes > max_aggregate_array_bytes - budget.array_bytes)
        fail("size_limit", "aggregate ndarray bytes");
    if (elements > max_array_elements ||
        elements > max_aggregate_array_elements - budget.array_elements)
        fail("size_limit", "aggregate ndarray elements");
    budget.array_bytes += bytes;
    budget.array_elements += elements;
}

/// @brief Charge recursive node count before constructing nested values.
inline void charge_node(Budget &budget, std::size_t count = 1) {
    if (count > max_nodes - budget.nodes)
        fail("size_limit", "container node count");
    budget.nodes += count;
}

/// @brief Scan and unpack one bounded frame.
msgpack::object_handle unpack_frame(std::span<const std::uint8_t> bytes, bool referenced = false);
/// @brief Convert a MessagePack node while preserving numeric and binary types.
Value from_object(const msgpack::object &item, std::size_t depth = 0,
                  const std::shared_ptr<const std::vector<std::uint8_t>> &owner = {});
/// @brief Decode tagged ndarray, model-byte, and float-sequence envelopes.
Value decode_specials(const Value &value, Budget &budget, std::size_t depth = 0);
/// @brief Validate ndarray shape, element count, and byte count under budget.
std::uint64_t validate_ndarray(const NdArray &array, Budget &budget);
/// @brief Encode one validated message, optionally reusing output capacity.
std::vector<std::uint8_t> pack_message(const Message &message,
                                       std::vector<std::uint8_t> initial_storage = {});
/// @brief Check that source bytes already use canonical map/object representation.
bool packed_object_matches(const msgpack::object &object, std::span<const std::uint8_t> bytes);
/// @brief Reject long float arrays that must use compact encoding.
void reject_uncompacted_float_sequences(const Value &value, std::size_t depth = 0);
/// @brief Reject maps whose wire key order is noncanonical.
void check_sorted_maps(const msgpack::object &value, bool float_payload = false);
/// @brief Return the canonical wire name for a message kind.
std::string_view enum_name(Kind kind);
/// @brief Validate exact per-kind schema and optionally populate ingress routing.
void validate_schema(Kind kind, const Object &body, Ingress *route = nullptr);
/// @brief Detect schedule rates whose encoding does not preserve canonical bits.
bool has_noncanonical_schedule_rate(Kind kind, const Object &body);
} // namespace gatekeeper::robot_protocol::wire::detail
