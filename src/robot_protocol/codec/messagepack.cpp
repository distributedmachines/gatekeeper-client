/** @file messagepack.cpp
 * @brief Robot protocol messagepack value types and operations.
 */

#include "robot_protocol/codec/detail.h"

namespace gatekeeper::robot_protocol::wire::detail {
/// A no-allocation pass validates every MessagePack header and declared size
/// before msgpack-c constructs containers. Depth is bounded, so this recursive
/// walk uses a small fixed call stack and never trusts an advertised length.
/// @brief Bounds-checks one MessagePack frame before the third-party unpacker allocates.
class Scanner {
  public:
    /// @brief Borrow the frame for the duration of the prescan.
    explicit Scanner(std::span<const std::uint8_t> bytes) : bytes_(bytes) {}

    /// @brief Require exactly one complete bounded object and no trailing bytes.
    void scan() {
        if (bytes_.empty() || bytes_.size() > max_message_bytes)
            fail("size_limit", "message bytes");
        (void)scan_value(0);
        if (position_ != bytes_.size())
            fail("malformed_payload", "trailing bytes");
    }

  private:
    /// Input frame being scanned without allocation.
    std::span<const std::uint8_t> bytes_;
    /// Byte offset of the next header or payload.
    std::size_t position_{};
    /// Number of value nodes traversed.
    std::size_t nodes_{};
    /// Aggregate string bytes encountered so far.
    std::size_t strings_{};
    /// Aggregate binary bytes encountered so far.
    std::size_t binaries_{};

    /// @brief Read one byte or reject a truncated frame.
    std::uint8_t byte() {
        if (position_ >= bytes_.size())
            fail("malformed_payload", "truncated object");
        return bytes_[position_++];
    }

    /// @brief Read a bounded big-endian length/header integer.
    std::uint64_t read_be(std::size_t count) {
        if (count > bytes_.size() - position_)
            fail("malformed_payload", "truncated length");
        std::uint64_t result = 0;
        for (std::size_t i = 0; i < count; ++i)
            result = (result << 8U) | byte();
        return result;
    }

    /// @brief Validate and skip declared string/binary bytes without allocation.
    void skip(std::uint64_t count, bool binary) {
        const auto amount = checked_size(count, binary ? "binary payload" : "string");
        auto &aggregate = binary ? binaries_ : strings_;
        const auto per_item = binary ? max_array_bytes : max_string_bytes;
        const auto aggregate_limit =
            binary ? max_aggregate_array_bytes : max_aggregate_string_bytes;
        if (amount > per_item || amount > aggregate_limit - aggregate)
            fail("size_limit", binary ? "aggregate ndarray bytes" : "aggregate string bytes");
        if (amount > bytes_.size() - position_)
            fail("malformed_payload", binary ? "truncated binary payload" : "truncated string");
        aggregate += amount;
        position_ += amount;
    }

    /// @brief Check container count/depth before recursively scanning children.
    void scan_container(std::uint64_t count, std::size_t depth, bool map) {
        if ((map && count > max_map_entries) || (!map && count > max_array_items))
            fail("size_limit", map ? "map entries" : "array entries");
        if (depth + 1 > max_depth)
            fail("size_limit", "nesting depth");
        const std::uint64_t children = map ? count * 2 : count;
        for (std::uint64_t i = 0; i < children; ++i)
            scan_value(depth + 1);
    }

    /// @brief Validate one type tag and its declared payload under shared budgets.
    void scan_value(std::size_t depth) {
        if (depth > max_depth)
            fail("size_limit", "nesting depth");
        if (++nodes_ > max_nodes)
            fail("size_limit", "container node count");
        const auto code = byte();
        if (code <= 0x7f || code >= 0xe0 || code == 0xc0 || code == 0xc2 || code == 0xc3)
            return;
        if ((code & 0xf0U) == 0x80U) {
            scan_container(code & 0x0fU, depth, true);
            return;
        }
        if ((code & 0xf0U) == 0x90U) {
            scan_container(code & 0x0fU, depth, false);
            return;
        }
        if ((code & 0xe0U) == 0xa0U) {
            skip(code & 0x1fU, false);
            return;
        }
        switch (code) {
        case 0xc1:
            fail("malformed_payload", "reserved MessagePack tag");
        case 0xc4:
            skip(read_be(1), true);
            return;
        case 0xc5:
            skip(read_be(2), true);
            return;
        case 0xc6:
            skip(read_be(4), true);
            return;
        case 0xc7:
        case 0xc8:
        case 0xc9:
        case 0xd4:
        case 0xd5:
        case 0xd6:
        case 0xd7:
        case 0xd8:
            fail("unsupported_encoding", "MessagePack extensions are forbidden");
        case 0xca:
        case 0xce:
        case 0xd2:
            (void)read_be(4);
            return;
        case 0xcb:
        case 0xcf:
        case 0xd3:
            (void)read_be(8);
            return;
        case 0xcc:
        case 0xd0:
            (void)read_be(1);
            return;
        case 0xcd:
        case 0xd1:
            (void)read_be(2);
            return;
        case 0xd9:
            skip(read_be(1), false);
            return;
        case 0xda:
            skip(read_be(2), false);
            return;
        case 0xdb:
            skip(read_be(4), false);
            return;
        case 0xdc:
            scan_container(read_be(2), depth, false);
            return;
        case 0xdd:
            scan_container(read_be(4), depth, false);
            return;
        case 0xde:
            scan_container(read_be(2), depth, true);
            return;
        case 0xdf:
            scan_container(read_be(4), depth, true);
            return;
        default:
            fail("malformed_payload", "unknown MessagePack marker");
        }
    }
};

void check_sorted_maps(const msgpack::object &value, bool float_payload) {
    if (value.type == msgpack::type::MAP) {
        std::string previous;
        std::set<std::string> seen;
        for (std::uint32_t i = 0; i < value.via.map.size; ++i) {
            const auto &entry = value.via.map.ptr[i];
            if (entry.key.type != msgpack::type::STR)
                fail("invalid_map_key", "map keys must be strings");
            const std::string key(entry.key.via.str.ptr, entry.key.via.str.size);
            if (!seen.insert(key).second)
                fail("duplicate_map_key", key);
            if (i > 0 && (float_payload ? (i == 1 && previous != "shape") : !(previous < key)))
                fail("noncanonical_encoding");
            previous = key;
        }
        if (float_payload && (value.via.map.size != 2 ||
                              std::string_view(value.via.map.ptr[0].key.via.str.ptr,
                                               value.via.map.ptr[0].key.via.str.size) != "shape" ||
                              std::string_view(value.via.map.ptr[1].key.via.str.ptr,
                                               value.via.map.ptr[1].key.via.str.size) != "data"))
            fail("noncanonical_encoding");
        for (std::uint32_t i = 0; i < value.via.map.size; ++i) {
            const auto &entry = value.via.map.ptr[i];
            const bool is_float_payload =
                entry.key.type == msgpack::type::STR &&
                std::string_view(entry.key.via.str.ptr, entry.key.via.str.size) == float64_tag;
            check_sorted_maps(entry.val, is_float_payload);
        }
    } else if (value.type == msgpack::type::ARRAY) {
        for (std::uint32_t i = 0; i < value.via.array.size; ++i)
            check_sorted_maps(value.via.array.ptr[i]);
    }
}

/// A zero second dimension identifies a flat vector. Empty matrix rows cannot qualify.
/// @brief Shape of a compact float sequence; zero columns identifies a flat vector.
using FloatShape = std::array<std::uint64_t, 2>;
/// @brief Recognize sufficiently large uniform finite-type double vectors/matrices.
std::optional<FloatShape> compact_float_shape(const Array &values) {
    const auto doubles = [](const Array &row) {
        return std::ranges::all_of(
            row, [](const Value &v) { return std::holds_alternative<double>(v.data); });
    };
    if (values.size() >= float64_sequence_threshold && doubles(values))
        return FloatShape{values.size(), 0};
    if (values.empty())
        return std::nullopt;
    const auto *first = std::get_if<Array>(&values.front().data);
    if (!first || first->empty() || first->size() > max_array_items ||
        values.size() * first->size() < float64_sequence_threshold)
        return std::nullopt;
    for (const auto &item : values) {
        const auto *row = std::get_if<Array>(&item.data);
        if (!row || row->size() != first->size() || !doubles(*row))
            return std::nullopt;
    }
    return FloatShape{values.size(), first->size()};
}

/// @brief Reject long double sequences not represented by the canonical packed marker.
void reject_uncompacted_float_sequences(const Value &value, std::size_t depth) {
    if (const auto *array = std::get_if<Array>(&value.data)) {
        if (depth + 3 <= max_depth && compact_float_shape(*array))
            fail("noncanonical_encoding");
        for (const auto &child : *array)
            reject_uncompacted_float_sequences(child, depth + 1);
    } else if (const auto *object = std::get_if<Object>(&value.data)) {
        for (const auto &[key, child] : *object) {
            (void)key;
            reject_uncompacted_float_sequences(child, depth + 1);
        }
    }
}

/// @brief Convert an unpacked node while retaining exact numeric/binary alternatives.
Value from_object(const msgpack::object &item, std::size_t depth,
                  const std::shared_ptr<const std::vector<std::uint8_t>> &owner) {
    if (depth > max_depth)
        fail("size_limit", "nesting depth");
    switch (item.type) {
    case msgpack::type::NIL:
        return Value{};
    case msgpack::type::BOOLEAN:
        return Value(item.via.boolean);
    case msgpack::type::POSITIVE_INTEGER:
        return Value(static_cast<std::uint64_t>(item.via.u64));
    case msgpack::type::NEGATIVE_INTEGER:
        return Value(static_cast<std::int64_t>(item.via.i64));
    case msgpack::type::FLOAT32:
    case msgpack::type::FLOAT64:
        if (!std::isfinite(item.via.f64))
            fail("invalid_number", "non-finite float");
        return Value(item.via.f64);
    case msgpack::type::STR: {
        std::string text(item.via.str.ptr, item.via.str.size);
        if (!valid_utf8(text))
            fail("malformed_payload", "invalid UTF-8");
        return Value(std::move(text));
    }
    case msgpack::type::BIN: {
        const auto *begin = reinterpret_cast<const std::uint8_t *>(item.via.bin.ptr);
        if (item.via.bin.size == 0)
            return Value(Binary{});
        if (owner) {
            const auto base = reinterpret_cast<std::uintptr_t>(owner->data());
            const auto address = reinterpret_cast<std::uintptr_t>(begin);
            const auto length = static_cast<std::size_t>(item.via.bin.size);
            if (address >= base && address - base <= owner->size() &&
                length <= owner->size() - (address - base))
                return Value(Binary::view(owner, address - base, length));
        }
        return Value(Binary(begin, begin + item.via.bin.size));
    }
    case msgpack::type::ARRAY: {
        Array result;
        result.reserve(item.via.array.size);
        for (std::uint32_t i = 0; i < item.via.array.size; ++i)
            result.push_back(from_object(item.via.array.ptr[i], depth + 1, owner));
        return Value(std::move(result));
    }
    case msgpack::type::MAP: {
        Object result;
        for (std::uint32_t i = 0; i < item.via.map.size; ++i) {
            const auto &entry = item.via.map.ptr[i];
            if (entry.key.type != msgpack::type::STR)
                fail("invalid_map_key", "map keys must be strings");
            std::string key(entry.key.via.str.ptr, entry.key.via.str.size);
            if (!valid_utf8(key))
                fail("malformed_payload", "invalid UTF-8 map key");
            auto [unused, inserted] =
                result.emplace(std::move(key), from_object(entry.val, depth + 1, owner));
            (void)unused;
            if (!inserted)
                fail("duplicate_map_key");
        }
        return Value(std::move(result));
    }
    case msgpack::type::EXT:
        fail("unsupported_encoding", "MessagePack extensions are forbidden");
    }
    fail("malformed_payload", "unknown MessagePack value");
}

namespace {
/// Pack directly into the vector that the transport will own. Limit growth
/// during packing and keep room for small control fields without another
/// allocation immediately after appending a camera array.
/// @brief Bounded output sink that writes directly into the returned owned vector.
struct FrameWriter {
    /// Encoded frame storage, including any caller-provided reserved capacity.
    std::vector<std::uint8_t> bytes;

    FrameWriter() = default;
    /// @brief Reuse capacity while discarding any previous contents.
    explicit FrameWriter(std::vector<std::uint8_t> initial_storage)
        : bytes(std::move(initial_storage)) {
        bytes.clear();
    }

    /// @brief Append bytes while enforcing the full-message size limit.
    /// @brief Compare each emitted segment without allocating a second frame.
    void write(const char *data, std::size_t size) {
        if (size == 0)
            return;
        if (size > max_message_bytes - bytes.size())
            fail("size_limit", "encoded message");
        const auto required = bytes.size() + size;
        if (required > bytes.capacity()) {
            constexpr std::size_t initial_capacity = 8 * 1024;
            const auto grown = std::max(initial_capacity, 2 * bytes.capacity());
            bytes.reserve(std::min(max_message_bytes, std::max(required, grown)));
        }
        const auto *first = reinterpret_cast<const std::uint8_t *>(data);
        bytes.insert(bytes.end(), first, first + size);
    }
};
} // namespace

/// @brief MessagePack writer bound to the bounded vector sink.
using MessagePacker = msgpack::packer<FrameWriter>;

/// @brief Emit an unsigned integer without signed conversion.
void pack_uint(MessagePacker &packer, std::uint64_t value) {
    packer.pack_uint64(value);
}

/// @brief Emit one UTF-8 string and its byte length.
void pack_string(MessagePacker &packer, std::string_view value) {
    packer.pack_str(static_cast<std::uint32_t>(value.size()));
    packer.pack_str_body(value.data(), static_cast<std::uint32_t>(value.size()));
}

/// @brief Emit a binary payload and its byte length.
void pack_binary(MessagePacker &packer, std::span<const std::uint8_t> bytes) {
    packer.pack_bin(static_cast<std::uint32_t>(bytes.size()));
    packer.pack_bin_body(reinterpret_cast<const char *>(bytes.data()),
                         static_cast<std::uint32_t>(bytes.size()));
}

/// @brief Preserve an IEEE double's exact wire bit pattern.
std::uint64_t double_bits(double value) {
    return std::bit_cast<std::uint64_t>(value);
}

/// @brief Emit the canonical shape-before-data float64 sequence marker.
void pack_float_sequence_marker(MessagePacker &packer, std::span<const double> values,
                                std::span<const std::uint64_t> shape) {
    packer.pack_map(1);
    pack_string(packer, float64_tag);
    /// This one map is intentionally shape-before-data to match the canonical writer.
    packer.pack_map(2);
    pack_string(packer, "shape");
    packer.pack_array(static_cast<std::uint32_t>(shape.size()));
    for (const auto dimension : shape)
        pack_uint(packer, dimension);
    pack_string(packer, "data");
    if constexpr (std::endian::native == std::endian::little) {
        pack_binary(packer,
                    {reinterpret_cast<const std::uint8_t *>(values.data()), values.size_bytes()});
        return;
    }
    Binary bytes;
    bytes.reserve(values.size() * sizeof(double));
    for (const double value : values) {
        const std::uint64_t bits = double_bits(value);
        for (unsigned byte = 0; byte < 8; ++byte)
            bytes.push_back(static_cast<std::uint8_t>(bits >> (byte * 8U)));
    }
    pack_binary(packer, bytes);
}

/// @brief Validate and emit a compact large double vector or matrix.
void pack_compact_float_sequence(MessagePacker &packer, std::span<const double> values,
                                 std::span<const std::uint64_t> shape, Budget &budget) {
    if (!std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value); }))
        fail("invalid_number", "non-finite float sequence value");
    charge_array(budget, values.size_bytes(), values.size());
    const auto row_items =
        shape.size() == 2 ? checked_size(shape.front(), "float sequence rows") : 0;
    charge_node(budget, values.size() + row_items);
    charge_string(budget, float64_tag.size() + 9);
    pack_float_sequence_marker(packer, values, shape);
}

/// @brief Pack one generic value while charging recursive budgets.
void pack_value(MessagePacker &packer, const Value &value, Budget &budget, std::size_t depth);
/// @brief Pack object fields in canonical sorted order.
/// @brief Emit object keys in lexical order and account for each nested value.
void pack_object_body(MessagePacker &packer, const Object &object, Budget &budget,
                      std::size_t depth);

/// @brief Validate ndarray byte/shape agreement and charge aggregate budgets.
std::uint64_t validate_ndarray(const NdArray &array, Budget &budget) {
    if (array.dtype != ArrayDType::u8 && array.dtype != ArrayDType::f32le)
        fail("unsupported_array_dtype");
    if (array.shape.size() > max_array_rank || (array.scalar && !array.shape.empty()))
        fail("invalid_array_shape");
    const auto count = ndarray_product(array.shape);
    const std::uint64_t element_size = array.dtype == ArrayDType::u8 ? 1 : 4;
    if (count > max_array_elements ||
        count > std::numeric_limits<std::uint64_t>::max() / element_size)
        fail("size_limit", "ndarray payload");
    const auto expected_bytes = count * element_size;
    if (array.data.size() != expected_bytes)
        fail("invalid_array", "shape, dtype, or byte count mismatch");
    charge_array(budget, array.data.size(), count);
    for (std::size_t offset = 0; array.dtype == ArrayDType::f32le && offset < array.data.size();
         offset += 4) {
        const std::uint32_t bits = static_cast<std::uint32_t>(array.data[offset]) |
                                   (static_cast<std::uint32_t>(array.data[offset + 1]) << 8U) |
                                   (static_cast<std::uint32_t>(array.data[offset + 2]) << 16U) |
                                   (static_cast<std::uint32_t>(array.data[offset + 3]) << 24U);
        if (!std::isfinite(std::bit_cast<float>(bits)))
            fail("invalid_array_value", "non-finite float32");
    }
    charge_node(budget, 10 + array.shape.size());
    charge_string(budget, ndarray_tag.size() + std::string_view("data").size() +
                              std::string_view("dtype").size() + std::string_view("scalar").size() +
                              std::string_view("shape").size());
    return count;
}

/// @brief Emit an ndarray marker and its validated shape/type/bytes.
void pack_ndarray(MessagePacker &packer, const NdArray &array, Budget &budget) {
    (void)validate_ndarray(array, budget);
    packer.pack_map(1);
    pack_string(packer, ndarray_tag);
    packer.pack_map(4);
    pack_string(packer, "data");
    pack_binary(packer, {array.data.data(), array.data.size()});
    pack_string(packer, "dtype");
    pack_string(packer, array.dtype == ArrayDType::u8 ? "u8" : "f32le");
    pack_string(packer, "scalar");
    packer.pack(array.scalar);
    pack_string(packer, "shape");
    packer.pack_array(static_cast<std::uint32_t>(array.shape.size()));
    for (const auto dimension : array.shape)
        pack_uint(packer, dimension);
}

/// @brief Emit one value alternative with depth and size accounting.
void pack_value(MessagePacker &packer, const Value &value, Budget &budget, std::size_t depth) {
    if (depth > max_depth)
        fail("size_limit", "value nesting depth");
    charge_node(budget);
    std::visit(
        [&](const auto &item) {
            using T = std::decay_t<decltype(item)>;
            if constexpr (std::is_same_v<T, std::monostate>) {
                packer.pack_nil();
            } else if constexpr (std::is_same_v<T, bool>) {
                packer.pack(item);
            } else if constexpr (std::is_same_v<T, std::int64_t>) {
                packer.pack_int64(item);
            } else if constexpr (std::is_same_v<T, std::uint64_t>) {
                pack_uint(packer, item);
            } else if constexpr (std::is_same_v<T, double>) {
                if (!std::isfinite(item))
                    fail("invalid_number", "non-finite float");
                packer.pack_double(item);
            } else if constexpr (std::is_same_v<T, std::string>) {
                check_text(item, "value");
                charge_string(budget, item.size());
                pack_string(packer, item);
            } else if constexpr (std::is_same_v<T, Binary>) {
                fail("unsupported_value", "binary values require an ndarray marker");
            } else if constexpr (std::is_same_v<T, ModelBytes>) {
                if (item.data.empty())
                    fail("invalid_message", "empty OpenPI document");
                if (depth + 1 > max_depth)
                    fail("size_limit", "value nesting depth");
                charge_node(budget, 2);
                charge_string(budget, model_bytes_tag.size());
                charge_array(budget, item.data.size(), 0);
                packer.pack_map(1);
                pack_string(packer, model_bytes_tag);
                packer.pack_bin(static_cast<std::uint32_t>(item.data.size()));
                packer.pack_bin_body(reinterpret_cast<const char *>(item.data.data()),
                                     static_cast<std::uint32_t>(item.data.size()));
            } else if constexpr (std::is_same_v<T, NdArray>) {
                pack_ndarray(packer, item, budget);
            } else if constexpr (std::is_same_v<T, Array>) {
                if (item.size() > max_array_items)
                    fail("size_limit", "array entries");
                if (depth + 3 <= max_depth) {
                    if (auto shape = compact_float_shape(item)) {
                        std::vector<double> flat;
                        const auto columns = (*shape)[1];
                        flat.reserve(item.size() * (columns ? columns : 1));
                        const auto append = [&](const Array &row) {
                            for (const auto &cell : row)
                                flat.push_back(std::get<double>(cell.data));
                        };
                        if (columns)
                            for (const auto &row : item)
                                append(std::get<Array>(row.data));
                        else
                            append(item);
                        pack_compact_float_sequence(
                            packer, flat, std::span(*shape).first(columns ? 2 : 1), budget);
                        return;
                    }
                }
                charge_node(budget, item.size());
                packer.pack_array(static_cast<std::uint32_t>(item.size()));
                for (const auto &child : item)
                    pack_value(packer, child, budget, depth + 1);
            } else if constexpr (std::is_same_v<T, Object>) {
                pack_object_body(packer, item, budget, depth);
            }
        },
        value.data);
}

void pack_object_body(MessagePacker &packer, const Object &object, Budget &budget,
                      std::size_t depth) {
    if (object.size() > max_map_entries)
        fail("size_limit", "map entries");
    if (object.contains(ndarray_tag) || object.contains(float64_tag))
        fail("reserved_key",
             object.contains(ndarray_tag) ? std::string(ndarray_tag) : std::string(float64_tag));
    if (object.contains(model_bytes_tag))
        fail("reserved_key", std::string(model_bytes_tag));
    charge_node(budget, object.size());
    packer.pack_map(static_cast<std::uint32_t>(object.size()));
    for (const auto &[key, child] : object) {
        check_text(key, "map key");
        charge_string(budget, key.size());
        pack_string(packer, key);
        pack_value(packer, child, budget, depth + 1);
    }
}

/// @brief Convert validated reserved envelopes into typed ndarray/model values.
Value decode_specials(const Value &value, Budget &budget, std::size_t depth) {
    if (depth > max_depth)
        fail("size_limit", "value nesting depth");
    if (std::holds_alternative<Binary>(value.data))
        fail("unsupported_value", "binary values require an ndarray marker");
    if (const auto *object = std::get_if<Object>(&value.data)) {
        auto tag = object->find(ndarray_tag);
        if (tag != object->end()) {
            if (object->size() != 1)
                fail("invalid_array", "array tag must be the only map key");
            const auto &body = require_object(tag->second, "ndarray");
            exact_keys(body, {"dtype", "shape", "scalar", "data"}, "ndarray");
            const auto &raw_dtype = field(body, "dtype", "ndarray");
            const auto *dtype_pointer = std::get_if<std::string>(&raw_dtype.data);
            if (!dtype_pointer)
                fail("unsupported_array_dtype", "invalid dtype");
            const auto dtype = std::string_view(*dtype_pointer);
            NdArray output;
            if (dtype == "u8")
                output.dtype = ArrayDType::u8;
            else if (dtype == "f32le")
                output.dtype = ArrayDType::f32le;
            else
                fail("unsupported_array_dtype", std::string(dtype));
            const auto &shape_value = field(body, "shape", "ndarray");
            const auto *shape_pointer = std::get_if<Array>(&shape_value.data);
            if (!shape_pointer || shape_pointer->size() > max_array_rank)
                fail("invalid_array_shape");
            const auto &raw_shape = *shape_pointer;
            output.shape.reserve(raw_shape.size());
            for (const auto &dimension : raw_shape)
                output.shape.push_back(uint_value(dimension, "ndarray.shape"));
            const auto &scalar_value = field(body, "scalar", "ndarray");
            const auto *scalar_pointer = std::get_if<bool>(&scalar_value.data);
            if (!scalar_pointer)
                fail("invalid_array", "scalar marker and shape disagree");
            output.scalar = *scalar_pointer;
            if (output.scalar && !output.shape.empty())
                fail("invalid_array", "scalar marker and shape disagree");
            const auto *data = std::get_if<Binary>(&field(body, "data", "ndarray").data);
            if (!data)
                fail("invalid_array", "data must use MessagePack binary");
            output.data = *data;
            const auto elements = ndarray_product(output.shape);
            const std::uint64_t width = output.dtype == ArrayDType::u8 ? 1 : 4;
            const auto expected = elements * width;
            if (elements > max_array_elements || expected > max_array_bytes ||
                output.data.size() != expected)
                fail("invalid_array", "shape, dtype, or byte count mismatch");
            charge_array(budget, output.data.size(), elements);
            for (std::size_t offset = 0;
                 output.dtype == ArrayDType::f32le && offset < output.data.size(); offset += 4) {
                const std::uint32_t bits =
                    static_cast<std::uint32_t>(output.data[offset]) |
                    (static_cast<std::uint32_t>(output.data[offset + 1]) << 8U) |
                    (static_cast<std::uint32_t>(output.data[offset + 2]) << 16U) |
                    (static_cast<std::uint32_t>(output.data[offset + 3]) << 24U);
                if (!std::isfinite(std::bit_cast<float>(bits)))
                    fail("invalid_array_value", "non-finite float32");
            }
            return Value(std::move(output));
        }
        if (const auto tagged = object->find(model_bytes_tag); tagged != object->end()) {
            const auto *data = std::get_if<Binary>(&tagged->second.data);
            if (object->size() != 1 || !data || data->empty())
                fail("invalid_message", "invalid OpenPI document marker");
            charge_array(budget, data->size(), 0);
            return ModelBytes{*data};
        }
        auto float_tag = object->find(float64_tag);
        if (float_tag != object->end()) {
            if (object->size() != 1)
                fail("invalid_float_sequence", "tag must be the only map key");
            const auto &body = require_object(float_tag->second, "float_sequence");
            exact_keys(body, {"shape", "data"}, "float_sequence");
            const auto &shape_value = field(body, "shape", "float_sequence");
            const auto *shape_pointer = std::get_if<Array>(&shape_value.data);
            if (!shape_pointer)
                fail("invalid_float_sequence", "shape must be one or two dimensions");
            const auto &raw_shape = *shape_pointer;
            if (raw_shape.size() < 1 || raw_shape.size() > 2)
                fail("invalid_float_sequence", "shape must be one or two dimensions");
            std::vector<std::uint64_t> shape;
            for (const auto &dimension : raw_shape) {
                const auto size = uint_value(dimension, "float_sequence.shape");
                if (size < 1 || size > max_array_items)
                    fail("size_limit", "float sequence elements");
                shape.push_back(size);
            }
            const auto count = product(shape, "float sequence elements");
            if (count < float64_sequence_threshold || count > max_array_elements ||
                count > max_array_bytes / sizeof(double))
                fail("size_limit", "float sequence elements");
            const auto *data = std::get_if<Binary>(&field(body, "data", "float_sequence").data);
            if (!data)
                fail("invalid_float_sequence", "data must use MessagePack binary");
            if (data->size() != count * sizeof(double))
                fail("invalid_float_sequence", "element count does not match payload");
            charge_array(budget, data->size(), count);
            charge_node(budget, static_cast<std::size_t>(count) +
                                    (shape.size() == 2 ? static_cast<std::size_t>(shape[0]) : 0));
            Array flattened;
            flattened.reserve(static_cast<std::size_t>(count));
            for (std::size_t offset = 0; offset < data->size(); offset += 8) {
                std::uint64_t bits = 0;
                for (unsigned byte = 0; byte < 8; ++byte)
                    bits |= static_cast<std::uint64_t>((*data)[offset + byte]) << (byte * 8U);
                const double value = std::bit_cast<double>(bits);
                if (!std::isfinite(value))
                    fail("invalid_number", "non-finite float sequence value");
                flattened.emplace_back(value);
            }
            if (shape.size() == 1)
                return Value(std::move(flattened));
            Array rows;
            rows.reserve(static_cast<std::size_t>(shape[0]));
            const auto width = static_cast<std::size_t>(shape[1]);
            for (std::size_t offset = 0; offset < flattened.size(); offset += width) {
                Array row;
                row.reserve(width);
                for (std::size_t i = 0; i < width; ++i)
                    row.push_back(std::move(flattened[offset + i]));
                rows.emplace_back(std::move(row));
            }
            return Value(std::move(rows));
        }
        Object result;
        for (const auto &[key, child] : *object) {
            if (key == ndarray_tag || key == float64_tag || key == model_bytes_tag)
                fail("reserved_key", key);
            charge_string(budget, key.size());
            result.emplace(key, decode_specials(child, budget, depth + 1));
        }
        return Value(std::move(result));
    }
    if (const auto *array = std::get_if<Array>(&value.data)) {
        Array result;
        result.reserve(array->size());
        for (const auto &child : *array)
            result.push_back(decode_specials(child, budget, depth + 1));
        return Value(std::move(result));
    }
    if (const auto *text = std::get_if<std::string>(&value.data)) {
        charge_string(budget, text->size());
        return value;
    }
    return value;
}

/// @brief Emit the protocol envelope with canonical key order and body.
void pack_message_to(MessagePacker &packer, const Message &message) {
    packer.pack_map(4);
    pack_string(packer, "body");
    Budget budget;
    charge_node(budget, 8); // Envelope root, three scalar children and four map keys.
    for (const auto key : {std::string_view("body"), std::string_view("kind"),
                           std::string_view("namespace"), std::string_view("version")})
        charge_string(budget, key.size());
    charge_string(budget, protocol_namespace.size());
    charge_string(budget, enum_name(message.kind).size());
    charge_node(budget); // Count the body root without copying its object tree.
    pack_object_body(packer, message.body, budget, 1);
    pack_string(packer, "kind");
    pack_string(packer, enum_name(message.kind));
    pack_string(packer, "namespace");
    pack_string(packer, protocol_namespace);
    pack_string(packer, "version");
    pack_uint(packer, protocol_version);
}

/// @brief Streaming comparison sink for detecting canonical byte representations.
class FrameCompareStream {
  public:
    /// @brief Borrow the expected bytes for this immediate comparison.
    explicit FrameCompareStream(std::span<const std::uint8_t> expected) : expected_(expected) {}

    /// @brief Compare the next emitted byte range without retaining a second frame.
    /// @param data Encoded bytes emitted by the MessagePack packer.
    /// @param size Number of bytes in data.
    void write(const char *data, std::size_t size) {
        if (!matches_)
            return;
        if (size == 0)
            return;
        if (size > expected_.size() - offset_) {
            matches_ = false;
            return;
        }
        const auto *bytes = reinterpret_cast<const std::uint8_t *>(data);
        if (!std::equal(bytes, bytes + size, expected_.data() + offset_)) {
            matches_ = false;
            return;
        }
        offset_ += size;
    }

    /// @brief Return whether all emitted bytes exactly matched the expected frame.
    bool matches() const noexcept { return matches_ && offset_ == expected_.size(); }

  private:
    /// Borrowed canonical frame.
    std::span<const std::uint8_t> expected_;
    /// Number of equal prefix bytes consumed.
    std::size_t offset_{};
    /// Sticky mismatch bit.
    bool matches_{true};
};

/// @brief Encode a validated message into owned bounded storage.
std::vector<std::uint8_t> pack_message(const Message &message,
                                       std::vector<std::uint8_t> initial_storage) {
    FrameWriter output(std::move(initial_storage));
    MessagePacker packer(output);
    pack_message_to(packer, message);
    return std::move(output.bytes);
}

/// @brief Compare reserialized bytes to detect noncanonical source encoding.
bool packed_object_matches(const msgpack::object &object, std::span<const std::uint8_t> bytes) {
    FrameCompareStream stream(bytes);
    msgpack::packer<FrameCompareStream> packer(stream);
    packer.pack(object);
    return stream.matches();
}

namespace {
/// @brief Ask msgpack-c to reference binary slices into the immutable input frame.
bool reference_binary(msgpack::type::object_type type, std::size_t, void *) {
    return type == msgpack::type::BIN;
}
} // namespace

/// @brief Prescan, unpack, and require exactly one complete MessagePack object.
msgpack::object_handle unpack_frame(std::span<const std::uint8_t> bytes,
                                    bool allow_binary_references) {
    Scanner(bytes).scan();
    std::size_t offset = 0;
    msgpack::object_handle handle;
    bool referenced = false;
    try {
        handle = msgpack::unpack(reinterpret_cast<const char *>(bytes.data()), bytes.size(), offset,
                                 referenced, allow_binary_references ? &reference_binary : nullptr,
                                 nullptr, msgpack::unpack_limit());
    } catch (const std::exception &error) {
        fail("malformed_payload", error.what());
    }
    if (!handle.zone())
        fail("malformed_payload", "MessagePack payload did not decode");
    if (offset != bytes.size())
        fail("malformed_payload", "trailing bytes");
    return handle;
}

} // namespace gatekeeper::robot_protocol::wire::detail
