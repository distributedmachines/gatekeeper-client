/** @file values.cpp
 * @brief Conversions between Python values and robot wire values.
 */

#include "bindings.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

namespace gatekeeper::python {
namespace {

using namespace robot_protocol::wire;

/// Containers nested deeper than this are refused. The codec refuses them too; checking
/// here stops a list that contains itself from exhausting the stack.
constexpr int max_depth = 16;

/// Elements in one array, as in the codec. Checking here lets the error name the field.
constexpr std::uint64_t max_array_elements = 2'000'000;

/// @brief Borrow a contiguous buffer for the lifetime of this object.
class Buffer {
  public:
    explicit Buffer(nb::handle value) {
        if (PyObject_GetBuffer(value.ptr(), &view_, PyBUF_C_CONTIGUOUS) != 0)
            throw nb::python_error();
    }
    ~Buffer() { PyBuffer_Release(&view_); }
    Buffer(const Buffer &) = delete;
    Buffer &operator=(const Buffer &) = delete;

    /// @brief Copy the bytes.
    Binary copy() const {
        const auto *bytes = static_cast<const std::uint8_t *>(view_.buf);
        return Binary(bytes, bytes + view_.len);
    }

  private:
    Py_buffer view_{};
};

[[noreturn]] void refuse(const std::string &where, const std::string &problem) {
    throw nb::type_error((where + " " + problem).c_str());
}

/// @brief Copy a str. Python allows lone surrogates in one, but UTF-8 cannot carry them.
/// @param subject What the error message is about.
std::string to_text(nb::handle value, const std::string &subject) {
    std::string text;
    if (!nb::try_cast(value, text))
        throw nb::value_error((subject + " cannot be encoded as UTF-8").c_str());
    return text;
}

/// @brief Convert a numpy array of one of the two protocol dtypes.
NdArray to_array(nb::handle value, const nb::module_ &numpy, const std::string &where) {
    const nb::object type = value.attr("dtype");
    const auto dtype = nb::cast<std::string>(type.attr("str"));
    NdArray result;
    if (dtype == "|u1")
        result.dtype = ArrayDType::u8;
    else if (dtype == "<f4")
        result.dtype = ArrayDType::f32le;
    else
        refuse(where, "has dtype " + nb::cast<std::string>(nb::str(type)) +
                          "; use numpy.uint8 or numpy.float32");
    const auto elements = nb::cast<std::uint64_t>(value.attr("size"));
    if (elements > max_array_elements)
        throw nb::value_error((where + " has " + std::to_string(elements) +
                               " elements; the limit is " + std::to_string(max_array_elements))
                                  .c_str());
    for (const auto extent : nb::cast<nb::tuple>(value.attr("shape")))
        result.shape.push_back(nb::cast<std::uint64_t>(extent));
    result.data = Buffer(numpy.attr("ascontiguousarray")(value)).copy();
    return result;
}

Value convert(nb::handle value, const nb::module_ &numpy, const std::string &where, int depth);

Object convert_dict(nb::handle value, const nb::module_ &numpy, const std::string &where,
                    int depth) {
    Object result;
    for (const auto &[key, item] : nb::borrow<nb::dict>(value)) {
        if (!nb::isinstance<nb::str>(key))
            refuse(where, "has a key that is not a string");
        auto name = to_text(key, "a key of " + where);
        auto converted = convert(item, numpy, where + "[\"" + name + "\"]", depth + 1);
        result.emplace(std::move(name), std::move(converted));
    }
    return result;
}

Value convert(nb::handle value, const nb::module_ &numpy, const std::string &where, int depth) {
    if (depth > max_depth)
        throw nb::value_error((where + " is nested too deeply").c_str());
    if (value.is_none())
        return {};
    if (nb::isinstance(value, numpy.attr("ndarray")))
        return to_array(value, numpy, where);
    // Before the number checks: numpy.float64 is also a Python float.
    if (nb::isinstance(value, numpy.attr("generic")))
        return convert(value.attr("item")(), numpy, where, depth + 1);
    // Before int: bool is a subclass of int.
    if (nb::isinstance<nb::bool_>(value))
        return nb::cast<bool>(value);
    if (nb::isinstance<nb::int_>(value)) {
        std::int64_t signed_value{};
        std::uint64_t unsigned_value{};
        if (nb::try_cast(value, signed_value))
            return signed_value;
        if (nb::try_cast(value, unsigned_value))
            return unsigned_value;
        throw nb::value_error((where + " does not fit in 64 bits").c_str());
    }
    if (nb::isinstance<nb::float_>(value))
        return nb::cast<double>(value);
    if (nb::isinstance<nb::str>(value))
        return to_text(value, where);
    if (nb::isinstance<nb::dict>(value))
        return convert_dict(value, numpy, where, depth);
    if (nb::isinstance<nb::list>(value) || nb::isinstance<nb::tuple>(value)) {
        Array result;
        std::size_t index = 0;
        for (const auto item : value)
            result.push_back(
                convert(item, numpy, where + "[" + std::to_string(index++) + "]", depth + 1));
        return result;
    }
    // This includes bytes: the server refuses an observation that holds any.
    refuse(where, "has unsupported type " + nb::cast<std::string>(nb::str(value.type())));
}

/// @brief Hand a filled buffer to a new numpy array.
nb::object own(std::unique_ptr<double[]> data, std::initializer_list<std::size_t> shape) {
    nb::capsule owner(data.get(),
                      [](void *pointer) noexcept { delete[] static_cast<double *>(pointer); });
    return nb::cast(nb::ndarray<nb::numpy, double>(data.release(), shape, owner));
}

} // namespace

Value to_wire(nb::handle value, const std::string &where) {
    return convert(value, nb::module_::import_("numpy"), where, 0);
}

Object to_wire_object(nb::handle value, const std::string &where) {
    if (!nb::isinstance<nb::dict>(value))
        refuse(where, "must be a dict");
    return convert_dict(value, nb::module_::import_("numpy"), where, 0);
}

nb::object to_numpy(const robot_protocol::ModelActions &actions) {
    // The client checked that every row has the same width.
    const auto width = actions.empty() ? 0 : actions.front().size();
    auto data = std::make_unique<double[]>(actions.size() * width);
    auto *next = data.get();
    for (const auto &row : actions)
        next = std::copy(row.begin(), row.end(), next);
    return own(std::move(data), {actions.size(), width});
}

nb::object to_numpy(const robot_protocol::ActionVector &row) {
    auto data = std::make_unique<double[]>(row.size());
    std::copy(row.begin(), row.end(), data.get());
    return own(std::move(data), {row.size()});
}

std::chrono::milliseconds to_timeout(double seconds) {
    if (!(seconds >= 0))
        throw nb::value_error("timeout must be a nonnegative number of seconds");
    // A day outlasts any useful wait and keeps the conversion in range.
    constexpr double longest = 24.0 * 3600.0;
    return std::chrono::milliseconds(
        static_cast<std::int64_t>(std::ceil(std::min(seconds, longest) * 1000.0)));
}

} // namespace gatekeeper::python
