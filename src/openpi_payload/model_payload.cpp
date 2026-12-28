/** @file
 * @brief Model observation packing and action payload validation.
 */
#include "gatekeeper/openpi_payload/model_payload.h"

#include "gatekeeper/robot_protocol/codec.h"
#include "robot_protocol/codec/detail.h"

#include <utility>

namespace gatekeeper::vllm_omni {
using namespace robot_protocol;
using namespace robot_protocol::wire;
namespace {
namespace bounds = wire::detail;
/// Aggregate bound for the four raw mobile images and state vector.
constexpr std::uint64_t max_shared_observation_elements = 4'000'000;

/// Running bounds across every nested array in a single shared observation.
struct SharedObservationBudget {
    std::size_t array_bytes{};      ///< Total bytes, subject to the standard aggregate wire limit.
    std::uint64_t array_elements{}; ///< Total element count for this OpenPI document.
};

/** Retain an encoded observation frame as a model-byte view with shared ownership. */
ModelBytes own_observation_document(Frame bytes) {
    if (bytes.size() > bounds::max_array_bytes)
        throw std::invalid_argument("shared OpenPI observation exceeds the binary byte limit");
    const auto size = bytes.size();
    return {Binary::view(std::make_shared<const Frame>(std::move(bytes)), 0, size)};
}

/** Apply the shared nested-array resource budget to observation values recursively. */
void charge_observation_arrays(const Value &value, SharedObservationBudget &budget) {
    if (const auto *array = std::get_if<NdArray>(&value.data)) {
        const auto width = array->dtype == ArrayDType::f32le ? sizeof(float) : 1U;
        const auto elements = static_cast<std::uint64_t>(array->data.size() / width);
        if (array->data.size() > bounds::max_array_bytes ||
            array->data.size() > bounds::max_aggregate_array_bytes - budget.array_bytes ||
            elements > bounds::max_array_elements ||
            elements > max_shared_observation_elements - budget.array_elements)
            throw std::invalid_argument("shared OpenPI observation exceeds its array budget");
        budget.array_bytes += array->data.size();
        budget.array_elements += elements;
    } else if (const auto *object = std::get_if<Object>(&value.data)) {
        for (const auto &field : *object)
            charge_observation_arrays(field.second, budget);
    } else if (const auto *list = std::get_if<Array>(&value.data)) {
        for (const auto &item : *list)
            charge_observation_arrays(item, budget);
    } else if (std::holds_alternative<Binary>(value.data)) {
        throw std::invalid_argument("robot observation binary values must be arrays");
    }
}

/** Estimate capacity without exceeding the encoder's traversal limits. */
void reserve_array_bytes(const Value &value, std::size_t &reserve, std::size_t depth,
                         std::size_t &remaining) {
    if (remaining == 0)
        return;
    --remaining;
    if (depth > bounds::max_depth)
        return;
    if (const auto *array = std::get_if<NdArray>(&value.data)) {
        reserve += std::min(array->data.size(), max_message_bytes - reserve);
        if (reserve == max_message_bytes)
            remaining = 0;
    } else if (const auto *object = std::get_if<Object>(&value.data)) {
        for (const auto &[key, item] : *object) {
            (void)key;
            if (remaining == 0)
                break;
            reserve_array_bytes(item, reserve, depth + 1, remaining);
        }
    } else if (const auto *items = std::get_if<Array>(&value.data)) {
        for (const auto &item : *items) {
            if (remaining == 0)
                break;
            reserve_array_bytes(item, reserve, depth + 1, remaining);
        }
    }
}

} // namespace

Object pack_shared_observation(Object observation) {
    auto sampling = observation.extract("sampling_params");
    // Reserve for the model arrays without a second read of their bytes.
    std::size_t reserve = 1024;
    auto remaining = bounds::max_nodes;
    for (const auto &[name, value] : observation) {
        (void)name;
        if (remaining == 0)
            break;
        reserve_array_bytes(value, reserve, 1, remaining);
    }
    auto bytes = encode_observation_fields(observation, reserve, true);
    Object result;
    result.emplace("openpi", own_observation_document(std::move(bytes)));
    if (!sampling.empty())
        result.insert(std::move(sampling));
    return result;
}

robot_protocol::wire::Object
wrap_shared_observation(std::span<const std::uint8_t> document,
                        std::optional<robot_protocol::wire::Object> sampling_params) {
    if (document.empty())
        throw std::invalid_argument("expected an OpenPI observation map");
    // Direct OpenPI encoders typically emit a one-byte fixmap. Normalize only
    // the header so the existing Gatekeeper launch path can splice the fields.
    const bool fixmap = (document.front() & 0xf0U) == 0x80U;
    const std::size_t header = fixmap ? 1 : 3;
    if (document.size() <= header || (!fixmap && (document[0] != 0xde || document[1] != 0 ||
                                                  document[2] > max_observation_fields)))
        throw std::invalid_argument("expected an OpenPI observation map");
    if (document.size() > bounds::max_array_bytes - (3 - header))
        throw std::invalid_argument("shared OpenPI observation exceeds the binary byte limit");
    Frame bytes;
    bytes.reserve(document.size() + (3 - header));
    if (fixmap) {
        bytes.insert(bytes.end(), {0xde, 0, static_cast<std::uint8_t>(document[0] & 0x0fU)});
        document = document.subspan(header);
    }
    bytes.insert(bytes.end(), document.begin(), document.end());
    Object result{{"openpi", own_observation_document(std::move(bytes))}};
    if (sampling_params)
        result.emplace("sampling_params", std::move(*sampling_params));
    return result;
}

SharedObservation shared_observation_fields(const Object &wrapper) {
    const auto &value = require_field(wrapper, "openpi");
    const auto *document = std::get_if<ModelBytes>(&value.data);
    const auto sampling = wrapper.find("sampling_params");
    if (wrapper.size() != (sampling == wrapper.end() ? 1U : 2U) || !document)
        throw std::invalid_argument("invalid shared OpenPI observation envelope");
    const auto &bytes = document->data;
    if (bytes.size() <= 3 || bytes[0] != 0xde || bytes[1] != 0 || bytes[2] > max_observation_fields)
        throw std::invalid_argument("invalid shared OpenPI observation envelope");
    const auto *params = sampling == wrapper.end() ? nullptr : &sampling->second;
    return {bytes, params};
}

Value decode_shared_observation(const SharedObservation &packed) {
    auto decoded = decode_openpi(packed.bytes);
    // The outer scanner counts the packed document as binary. Enforce the shared
    // model budget across both nested arrays and separately wrapped parameters.
    SharedObservationBudget budget;
    charge_observation_arrays(decoded, budget);
    if (packed.sampling)
        charge_observation_arrays(*packed.sampling, budget);
    return decoded;
}

} // namespace gatekeeper::vllm_omni
