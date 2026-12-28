/** @file
 * @brief Canonical OpenPI MessagePack encoder, scanner, and decoder.
 */
#include "gatekeeper/openpi_payload/openpi.h"

#include "robot_protocol/codec/detail.h"

namespace gatekeeper::vllm_omni {
using namespace robot_protocol::wire;
namespace bounds = robot_protocol::wire::detail;
static_assert(max_observation_fields + 4 == bounds::max_map_entries);

float float32_at(const Binary &data, std::size_t offset) {
    std::uint32_t bits = 0;
    for (unsigned byte = 0; byte < 4; ++byte)
        bits |= static_cast<std::uint32_t>(data[offset + byte]) << (8U * byte);
    return std::bit_cast<float>(bits);
}

std::size_t validate_array(const NdArray &array) {
    if (array.scalar || array.shape.size() > bounds::max_array_rank ||
        (array.dtype != ArrayDType::u8 && array.dtype != ArrayDType::f32le))
        throw std::invalid_argument("unsupported OpenPI ndarray shape or dtype");
    const auto count = bounds::ndarray_product(array.shape);
    const auto width = array.dtype == ArrayDType::u8 ? 1U : 4U;
    if (count > bounds::max_array_elements || count > bounds::max_array_bytes / width ||
        array.data.size() != count * width)
        throw std::invalid_argument("OpenPI ndarray byte count does not match its shape");
    for (std::size_t offset = 0; width == 4 && offset < array.data.size(); offset += 4)
        if (!std::isfinite(float32_at(array.data, offset)))
            throw std::invalid_argument("OpenPI ndarray contains nonfinite float32");
    return static_cast<std::size_t>(count);
}

namespace {
/** Bounded recursive encoder that writes canonical OpenPI MessagePack values. */
class Writer {
  public:
    /** Reserve likely output capacity without exceeding the wire limit. */
    explicit Writer(std::size_t reserve) : packer_(*this) {
        frame.reserve(std::min(reserve, max_message_bytes));
    }

    /** MessagePack packer sink; enforce the aggregate frame size limit. */
    void write(const char *bytes, std::size_t size) {
        if (size > max_message_bytes - frame.size())
            throw std::invalid_argument("OpenPI frame size limit");
        if (size != 0) {
            const auto *data = reinterpret_cast<const std::uint8_t *>(bytes);
            frame.insert(frame.end(), data, data + size);
        }
    }

    /** Visit one value while enforcing nesting depth and node budgets. */
    void encode(const Value &value, std::size_t depth = 0) {
        if (depth > bounds::max_depth || ++nodes_ > bounds::max_nodes)
            throw std::invalid_argument("OpenPI nesting or node limit");
        std::visit([&](const auto &entry) { pack(entry, depth); }, value.data);
    }

    /** Encode a map prefix while leaving envelope sampling fields to the connector. */
    void observation_fields(const Object &value) {
        if (value.size() > max_observation_fields)
            throw std::invalid_argument("OpenPI observation map limit");
        for (const auto &[name, child] : value) {
            if (name == "sampling_params")
                continue;
            text(name);
            encode(child, 1);
        }
    }

    /** Output storage returned after the complete value has encoded. */
    Frame frame;

  private:
    /** MessagePack writer bound to this object's checked sink. */
    msgpack::packer<Writer> packer_;
    /** Recursive node count charged against the shared wire resource budget. */
    std::size_t nodes_{};

    /** Encode UTF-8 text after applying shared text length and validity checks. */
    void text(std::string_view value) {
        bounds::check_text(value, "OpenPI string");
        const auto size = static_cast<std::uint32_t>(value.size());
        packer_.pack_str(size);
        packer_.pack_str_body(value.data(), size);
    }

    /** Encode a bounded binary value. */
    void binary(std::span<const std::uint8_t> value) {
        if (value.size() > bounds::max_array_bytes)
            throw std::invalid_argument("OpenPI binary limit");
        const auto size = static_cast<std::uint32_t>(value.size());
        packer_.pack_bin(size);
        packer_.pack_bin_body(reinterpret_cast<const char *>(value.data()), size);
    }

    /** Encode OpenPI map keys as binary strings, independent of robot wire keys. */
    void key(std::string_view value) {
        binary({reinterpret_cast<const std::uint8_t *>(value.data()), value.size()});
    }

    /** Encode the OpenPI NumPy marker, byte payload, dtype, and shape map. */
    void pack(const NdArray &array, std::size_t) {
        (void)validate_array(array);
        packer_.pack_map(4);
        key("__ndarray__");
        packer_.pack_true();
        key("data");
        binary(array.data);
        key("dtype");
        text(array.dtype == ArrayDType::u8 ? "|u1" : "<f4");
        key("shape");
        packer_.pack_array(static_cast<std::uint32_t>(array.shape.size()));
        for (const auto extent : array.shape)
            packer_.pack_uint64(extent);
    }

    /** Encode absent value as MessagePack nil. */
    void pack(const std::monostate &, std::size_t) { packer_.pack_nil(); }
    /** Shared observation documents cannot be nested inside a second document. */
    void pack(const ModelBytes &, std::size_t) {
        throw std::invalid_argument("nested shared OpenPI document");
    }
    /** Preserve boolean values as MessagePack booleans. */
    void pack(bool value, std::size_t) { packer_.pack(value); }
    /** Preserve signed integer representation. */
    void pack(std::int64_t value, std::size_t) { packer_.pack_int64(value); }
    /** Preserve unsigned integer representation. */
    void pack(std::uint64_t value, std::size_t) { packer_.pack_uint64(value); }
    /** Encode finite floating-point values and reject NaN/infinity. */
    void pack(double value, std::size_t) {
        if (!std::isfinite(value))
            throw std::invalid_argument("nonfinite OpenPI number");
        packer_.pack_double(value);
    }
    /** Encode an owned string through the checked text writer. */
    void pack(const std::string &value, std::size_t) { text(value); }
    /** Encode binary bytes through the configured size check. */
    void pack(const Binary &value, std::size_t) { binary(value); }
    /** Encode a bounded list and recursively check each element. */
    void pack(const Array &value, std::size_t depth) {
        if (value.size() > bounds::max_array_items)
            throw std::invalid_argument("OpenPI list limit");
        packer_.pack_array(static_cast<std::uint32_t>(value.size()));
        for (const auto &child : value)
            encode(child, depth + 1);
    }
    /** Encode a bounded map, recursively checking names and values. */
    void pack(const Object &value, std::size_t depth) {
        if (value.size() > bounds::max_map_entries)
            throw std::invalid_argument("OpenPI map limit");
        packer_.pack_map(static_cast<std::uint32_t>(value.size()));
        for (const auto &[name, child] : value) {
            text(name);
            encode(child, depth + 1);
        }
    }
};

/** Parsed MessagePack object whose offsets refer into the retained Binary owner. */
using Packed = msgpack::object;

/** Require a binary MessagePack map key and expose its borrowed view. */
std::string_view binary_text(const Packed &value) {
    if (value.type != msgpack::type::BIN)
        throw std::invalid_argument("expected OpenPI binary map key");
    return {value.via.bin.ptr, value.via.bin.size};
}

/** Validate one OpenPI NumPy-map object and return byte slices into its owner. */
NdArray ndarray(const Packed &value, const Binary &bytes) {
    const Packed *data = nullptr, *dtype = nullptr, *shape = nullptr;
    bool marker = false;
    if (value.via.map.size != 4)
        throw std::invalid_argument("invalid OpenPI NumPy fields");
    for (std::uint32_t i = 0; i < value.via.map.size; ++i) {
        const auto &entry = value.via.map.ptr[i];
        const auto name = binary_text(entry.key);
        if (name == "__ndarray__" && !marker && entry.val.type == msgpack::type::BOOLEAN &&
            entry.val.via.boolean)
            marker = true;
        else if (name == "data" && !data)
            data = &entry.val;
        else if (name == "dtype" && !dtype)
            dtype = &entry.val;
        else if (name == "shape" && !shape)
            shape = &entry.val;
        else
            throw std::invalid_argument("invalid or duplicate OpenPI NumPy key");
    }
    if (!marker || !data || !dtype || !shape || data->type != msgpack::type::BIN ||
        dtype->type != msgpack::type::STR || shape->type != msgpack::type::ARRAY ||
        shape->via.array.size > bounds::max_array_rank)
        throw std::invalid_argument("invalid OpenPI NumPy metadata");
    NdArray array;
    const std::string_view dtype_name(dtype->via.str.ptr, dtype->via.str.size);
    if (dtype_name == "|u1")
        array.dtype = ArrayDType::u8;
    else if (dtype_name == "<f4")
        array.dtype = ArrayDType::f32le;
    else
        throw std::invalid_argument("unsupported OpenPI NumPy dtype or byte order");
    for (std::uint32_t i = 0; i < shape->via.array.size; ++i) {
        const auto &dimension = shape->via.array.ptr[i];
        if (dimension.type != msgpack::type::POSITIVE_INTEGER)
            throw std::invalid_argument("invalid OpenPI ndarray extent");
        array.shape.push_back(dimension.via.u64);
    }
    if (data->via.bin.size) {
        // The shared scanner/unpacker returns references into the received frame.
        const auto *address = reinterpret_cast<const std::uint8_t *>(data->via.bin.ptr);
        array.data =
            bytes.slice(static_cast<std::size_t>(address - bytes.data()), data->via.bin.size);
    }
    (void)validate_array(array);
    return array;
}

/** Recursively materialize one parsed value while retaining validated binary slices. */
Value decode(const Packed &value, const Binary &bytes) {
    switch (value.type) {
    case msgpack::type::MAP: {
        Object result;
        for (std::uint32_t i = 0; i < value.via.map.size; ++i) {
            const auto &entry = value.via.map.ptr[i];
            if (entry.key.type == msgpack::type::BIN)
                return ndarray(value, bytes);
            if (entry.key.type != msgpack::type::STR)
                throw std::invalid_argument("invalid OpenPI map key type");
            std::string key(entry.key.via.str.ptr, entry.key.via.str.size);
            bounds::check_text(key, "OpenPI map key");
            if (!result.emplace(std::move(key), decode(entry.val, bytes)).second)
                throw std::invalid_argument("duplicate OpenPI map key");
        }
        return result;
    }
    case msgpack::type::ARRAY: {
        Array result;
        result.reserve(value.via.array.size);
        for (std::uint32_t i = 0; i < value.via.array.size; ++i)
            result.push_back(decode(value.via.array.ptr[i], bytes));
        return result;
    }
    case msgpack::type::BIN: {
        if (value.via.bin.size == 0)
            return Binary{};
        const auto *address = reinterpret_cast<const std::uint8_t *>(value.via.bin.ptr);
        return bytes.slice(static_cast<std::size_t>(address - bytes.data()), value.via.bin.size);
    }
    case msgpack::type::EXT:
        throw std::invalid_argument("OpenPI does not use MessagePack extensions");
    default:
        return bounds::from_object(value, 0);
    }
}
} // namespace

Frame encode_openpi(const Value &value, std::size_t reserve) {
    Writer writer(reserve);
    writer.encode(value);
    return std::move(writer.frame);
}

Frame encode_observation_fields(const Object &value, std::size_t reserve, bool include_map_header) {
    Writer writer(reserve);
    if (include_map_header) {
        if (value.size() > max_observation_fields || value.contains("sampling_params"))
            throw std::invalid_argument("invalid shared map header");
        writer.frame.insert(writer.frame.end(), {0xde, 0, static_cast<std::uint8_t>(value.size())});
    }
    writer.observation_fields(value);
    return std::move(writer.frame);
}

Value decode_openpi(std::shared_ptr<const Frame> frame) {
    if (!frame)
        throw std::invalid_argument("missing OpenPI frame");
    const auto size = frame->size();
    return decode_openpi(Binary::view(std::move(frame), 0, size));
}

Value decode_openpi(const Binary &bytes) {
    // Bound structural allocation before interpreting protocol-specific markers.
    auto packed = bounds::unpack_frame(bytes, true);
    return decode(packed.get(), bytes);
}

} // namespace gatekeeper::vllm_omni
