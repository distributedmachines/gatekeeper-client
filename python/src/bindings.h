/** @file bindings.h
 * @brief Conversions and registration functions shared by the Python module's sources.
 */

#pragma once

#include "gatekeeper/robot_client/client.h"

#include <chrono>
#include <cstdint>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/string_view.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Every source gets every nanobind/stl caster from here. A source that misses one still
// compiles, but its conversions throw std::bad_cast.

namespace gatekeeper::python {

namespace nb = nanobind;

/// @brief Convert a Python observation value, copying array contents.
/// @param where Python expression for the value, used in error messages.
/// @throws nb::type_error or nb::value_error naming the unsupported value.
robot_protocol::wire::Value to_wire(nb::handle value, const std::string &where);
/// @brief Convert a dict of observation fields.
robot_protocol::wire::Object to_wire_object(nb::handle value, const std::string &where);

/// @brief Copy action rows into a new float64 array of shape (rows, width).
nb::object to_numpy(const robot_protocol::ModelActions &actions);
/// @brief Copy one action row into a new float64 array.
nb::object to_numpy(const robot_protocol::ActionVector &row);

/// @brief Convert nonnegative Python seconds, rounding up to a whole millisecond.
/// @throws nb::value_error for negative or NaN values.
std::chrono::milliseconds to_timeout(double seconds);

/// @brief Decodes one float32 array of shape (action_horizon, action_dim).
struct DenseDecoder {
    /// @brief Return the reply's rows. Runs without the GIL on a client thread.
    robot_protocol::ModelActions operator()(const robot_protocol::wire::Value &reply,
                                            const robot_protocol::ModelContract &model) const;
};

/// @brief Decodes named float32 arrays of shape (1, action_horizon, width), joined in order.
struct NamedArraysDecoder {
    /// Reply key and width of each part of an action row.
    std::vector<std::pair<std::string, std::int64_t>> arrays;
    /// @brief Return the reply's rows. Runs without the GIL on a client thread.
    robot_protocol::ModelActions operator()(const robot_protocol::wire::Value &reply,
                                            const robot_protocol::ModelContract &model) const;
};

/// @brief The decoders a client accepts. Python callables are not among them, so client
/// threads never need the GIL.
using Decoder = std::variant<DenseDecoder, NamedArraysDecoder>;

/// @brief Register the reply decoders.
void bind_decoders(nb::module_ &module);
/// @brief Register contracts, answers, counters and both clients.
void bind_clients(nb::module_ &module);

} // namespace gatekeeper::python
