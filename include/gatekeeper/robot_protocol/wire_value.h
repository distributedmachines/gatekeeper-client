/** @file wire_value.h
 * @brief Robot protocol wire value value types and operations.
 */

#pragma once

#include <algorithm>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace gatekeeper::robot_protocol::wire {

/// @brief Recursive generic wire value declaration.
struct Value;
/// @brief Ordered sequence of generic values.
using Array = std::vector<Value>;
/// @brief String-keyed values with transparent key lookup.
using Object = std::map<std::string, Value, std::less<>>;
/// Binary values own their bytes for ordinary construction and may reference a
/// bounded slice of an immutable received frame during validated decoding.
/// @brief Byte sequence owned locally or viewed from an immutable received frame.
/// @details Views retain the frame owner; mutators materialize a private copy first.
class Binary {
  public:
    /// @brief Byte type exposed by contiguous iteration.
    using value_type = std::uint8_t;
    /// @brief Pointer iterator over immutable bytes.
    using const_iterator = const std::uint8_t *;

    Binary() = default;
    /// @brief Copy bytes from an initializer list.
    Binary(std::initializer_list<std::uint8_t> bytes) : owned_(bytes) {}
    /// @brief Take ownership of a byte vector.
    Binary(std::vector<std::uint8_t> bytes) : owned_(std::move(bytes)) {}
    /// @brief Copy bytes from an iterator range.
    template <typename Iterator> Binary(Iterator first, Iterator last) : owned_(first, last) {}

    /// @brief Create a bounded slice that retains its immutable owner.
    /// @throws std::out_of_range if the requested range is outside the frame.
    static Binary view(std::shared_ptr<const std::vector<std::uint8_t>> owner, std::size_t offset,
                       std::size_t size) {
        if (!owner || offset > owner->size() || size > owner->size() - offset)
            throw std::out_of_range("binary view is outside its immutable owner");
        Binary result;
        result.owner_ = std::move(owner);
        result.offset_ = offset;
        result.size_ = size;
        return result;
    }

    /// @brief Return contiguous bytes; pointer validity follows this value's lifetime.
    const std::uint8_t *data() const noexcept {
        if (!owner_ || offset_ == 0)
            return owner_ ? owner_->data() : owned_.data();
        return owner_->data() + offset_;
    }
    /// @brief Return byte count.
    std::size_t size() const noexcept { return owner_ ? size_ : owned_.size(); }
    /// @brief Return whether no bytes are stored.
    bool empty() const noexcept { return size() == 0; }
    /// @brief Return a bounded subvalue, retaining shared frame storage when possible.
    /// @throws std::out_of_range if the requested range exceeds this value.
    Binary slice(std::size_t offset, std::size_t count) const {
        if (offset > size() || count > size() - offset)
            throw std::out_of_range("binary slice is outside its value");
        if (count == 0)
            return {};
        if (owner_)
            return view(owner_, offset_ + offset, count);
        return {data() + offset, data() + offset + count};
    }
    /// @brief Read a byte; index must be less than size().
    const std::uint8_t &operator[](std::size_t index) const noexcept { return data()[index]; }
    /// @brief Return the first byte iterator.
    const_iterator begin() const noexcept { return data(); }
    /// @brief Return the one-past-last byte iterator.
    const_iterator end() const noexcept { return size() == 0 ? data() : data() + size(); }
    /// @brief Ensure owned capacity, copying a frame view before mutation.
    void reserve(std::size_t size) {
        make_owned();
        owned_.reserve(size);
    }
    /// @brief Append a byte, materializing a frame view before mutation.
    void push_back(std::uint8_t value) {
        make_owned();
        owned_.push_back(value);
    }
    /// @brief Compare byte content independently of storage ownership.
    friend bool operator==(const Binary &left, const Binary &right) {
        return left.size() == right.size() && std::equal(left.begin(), left.end(), right.begin());
    }

  private:
    /// @brief Materialize an immutable view before mutation.
    void make_owned() {
        if (!owner_)
            return;
        owned_.assign(begin(), end());
        owner_.reset();
        offset_ = 0;
        size_ = 0;
    }

    /// Bytes stored directly by this value.
    std::vector<std::uint8_t> owned_;
    /// Shared immutable frame retaining viewed bytes.
    std::shared_ptr<const std::vector<std::uint8_t>> owner_;
    /// View start in the shared owner.
    std::size_t offset_{};
    /// View length in the shared owner.
    std::size_t size_{};
};

/// @brief Canonical wire element encodings supported for ndarray payloads.
enum class ArrayDType {
    u8,   ///< Unsigned 8-bit elements, one byte per row-major element.
    f32le ///< IEEE-754 binary32 elements encoded little-endian.
};

/// An ndarray payload remains distinct from an ordinary list of numbers. The
/// shape is row-major and data contains exactly the canonical little-endian
/// bytes for dtype. `scalar` is true only for an original NumPy scalar.
/// @brief Row-major ndarray with original scalar marker and canonical little-endian bytes.
struct NdArray {
    /// @brief Wire element encoding.
    ArrayDType dtype{ArrayDType::u8};
    /// @brief Row-major dimensions.
    std::vector<std::uint64_t> shape;
    /// @brief Whether input originated as a NumPy scalar.
    bool scalar{};
    /// @brief Canonical little-endian element bytes.
    Binary data;
    /// @brief Structural equality.
    friend bool operator==(const NdArray &, const NdArray &) = default;
};

/// An immutable encoded OpenPI model document. The wire codec bounds its bytes;
/// the server and SDK validate its model-specific content.
/// @brief Opaque bounded bytes for a model-specific OpenPI document.
struct ModelBytes {
    /// @brief Opaque bounded model document bytes.
    Binary data;
    /// @brief Structural equality.
    friend bool operator==(const ModelBytes &, const ModelBytes &) = default;
};

/// Generic wire values preserve Python's bool/int/float distinction and the
/// full MessagePack integer domain. Positive integers decode as uint64_t;
/// negative integers decode as int64_t. Codec boundaries reject non-finite
/// floating point values and invalid UTF-8 strings.
/// @brief Generic MessagePack value preserving bool, signed, unsigned, and float types.
struct Value {
    /// Variant alternatives supported by the canonical wire codec.
    using Storage = std::variant<std::monostate, bool, std::int64_t, std::uint64_t, double,
                                 std::string, Binary, Array, Object, NdArray, ModelBytes>;
    /// @brief Supported generic wire alternatives.
    Storage data;

    Value() = default;
    /// @brief Currently held wire value.
    template <typename T> Value(T value) : data(std::move(value)) {}
    /// @brief Structural equality preserving alternative types.
    friend bool operator==(const Value &, const Value &) = default;
};

} // namespace gatekeeper::robot_protocol::wire
