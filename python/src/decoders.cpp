/** @file decoders.cpp
 * @brief Native decoders for the two reply layouts the server supports.
 */

#include "bindings.h"

#include <bit>
#include <set>
#include <stdexcept>

namespace gatekeeper::python {
namespace {

using namespace robot_protocol;

/// @brief Copy a (rows, width) float32 matrix into columns [column, column + width) of result.
/// @param shape Exact shape the array must have; its last two extents are rows and width.
void copy_matrix(const wire::Value &value, const std::vector<std::uint64_t> &shape,
                 const std::string &name, std::size_t column, ModelActions &result) {
    const auto *array = std::get_if<wire::NdArray>(&value.data);
    const auto width = static_cast<std::size_t>(shape.back());
    if (!array || array->dtype != wire::ArrayDType::f32le || array->shape != shape ||
        array->data.size() != result.size() * width * sizeof(float))
        throw std::invalid_argument(name + " is not a float32 array of the expected shape");
    const auto *bytes = array->data.data();
    for (auto &row : result)
        for (std::size_t index = 0; index < width; ++index, bytes += sizeof(float)) {
            const auto bits = static_cast<std::uint32_t>(bytes[0]) |
                              static_cast<std::uint32_t>(bytes[1]) << 8U |
                              static_cast<std::uint32_t>(bytes[2]) << 16U |
                              static_cast<std::uint32_t>(bytes[3]) << 24U;
            row[column + index] = static_cast<double>(std::bit_cast<float>(bits));
        }
}

/// @brief Allocate the rows a contract asks for.
ModelActions rows_for(const ModelContract &model) {
    return ModelActions(static_cast<std::size_t>(model.action_horizon),
                        ActionVector(static_cast<std::size_t>(model.action_dim)));
}

/// @brief Run a decoder on a Python reply, so applications can check a layout offline.
template <typename Decoder>
nb::object decode(const Decoder &decoder, nb::handle reply, std::int64_t action_horizon,
                  std::int64_t action_dim) {
    const ModelContract model{"decode", action_horizon, action_dim, std::nullopt};
    model.validate();
    return to_numpy(decoder(to_wire(reply, "reply"), model));
}

/// Stub signature shared by both decode methods.
#define GATEKEEPER_DECODE_SIG                                                                      \
    nb::sig("def decode(self, reply: object, action_horizon: int, action_dim: int) -> "            \
            "numpy.typing.NDArray[numpy.float64]")

} // namespace

ModelActions DenseDecoder::operator()(const wire::Value &reply, const ModelContract &model) const {
    auto result = rows_for(model);
    copy_matrix(reply,
                {static_cast<std::uint64_t>(model.action_horizon),
                 static_cast<std::uint64_t>(model.action_dim)},
                "action reply", 0, result);
    return result;
}

ModelActions NamedArraysDecoder::operator()(const wire::Value &reply,
                                            const ModelContract &model) const {
    const auto *fields = std::get_if<wire::Object>(&reply.data);
    if (!fields || fields->size() != arrays.size())
        throw std::invalid_argument("action reply does not have exactly the configured arrays");
    std::int64_t total = 0;
    for (const auto &[key, width] : arrays)
        total += width;
    if (total != model.action_dim)
        throw std::invalid_argument("named array widths do not add up to action_dim");
    auto result = rows_for(model);
    std::size_t column = 0;
    for (const auto &[key, width] : arrays) {
        const auto found = fields->find(key);
        if (found == fields->end())
            throw std::invalid_argument("action reply is missing array " + key);
        copy_matrix(found->second,
                    {1, static_cast<std::uint64_t>(model.action_horizon),
                     static_cast<std::uint64_t>(width)},
                    "action array " + key, column, result);
        column += static_cast<std::size_t>(width);
    }
    return result;
}

void bind_decoders(nb::module_ &module) {
    nb::class_<DenseDecoder>(
        module, "DenseDecoder",
        "Decodes a reply that is one float32 array of shape (action_horizon, action_dim).\n\n"
        "Matches `layout = \"dense\"` in the server's configuration.")
        .def(nb::init<>())
        .def("decode", &decode<DenseDecoder>, nb::arg("reply"), nb::arg("action_horizon"),
             nb::arg("action_dim"), GATEKEEPER_DECODE_SIG, "Decode a reply without a server.");
    nb::class_<NamedArraysDecoder>(
        module, "NamedArraysDecoder",
        "Decodes a reply with one float32 array of shape (1, action_horizon, width) per key.\n\n"
        "Matches `layout = \"named_arrays\"` in the server's configuration. An action row holds\n"
        "the arrays side by side in the order given here.")
        .def(
            "__init__",
            [](NamedArraysDecoder *self, std::vector<std::pair<std::string, std::int64_t>> arrays) {
                std::set<std::string> keys;
                for (const auto &[key, width] : arrays)
                    if (key.empty() || width <= 0 || width > INT32_MAX || !keys.insert(key).second)
                        throw std::invalid_argument(
                            "arrays need unique nonempty keys and positive widths");
                if (arrays.empty())
                    throw std::invalid_argument("arrays must not be empty");
                new (self) NamedArraysDecoder{std::move(arrays)};
            },
            nb::arg("arrays"), "Take (key, width) pairs in action-row order.")
        .def("decode", &decode<NamedArraysDecoder>, nb::arg("reply"), nb::arg("action_horizon"),
             nb::arg("action_dim"), GATEKEEPER_DECODE_SIG, "Decode a reply without a server.");
}

} // namespace gatekeeper::python
