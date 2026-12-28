/** @file prepared_observation.cpp
 * @brief Prepared observation construction.
 */

#include "gatekeeper/robot_client/prepared_observation.h"
#include "gatekeeper/openpi_payload/model_payload.h"
#include "gatekeeper/openpi_payload/openpi.h"

#include <stdexcept>
#include <utility>

namespace gatekeeper::robot_client {

PreparedObservation::PreparedObservation(robot_protocol::wire::Object payload,
                                         std::int64_t capture_ns)
    : payload_(std::move(payload)), capture_ns_(capture_ns) {
    if (capture_ns < 0)
        throw std::invalid_argument("capture timestamp must be nonnegative");
}

PreparedObservation PreparedObservation::from_fields(robot_protocol::wire::Object observation,
                                                     std::int64_t capture_ns) {
    return {vllm_omni::pack_shared_observation(std::move(observation)), capture_ns};
}

PreparedObservation
PreparedObservation::from_openpi(std::span<const std::uint8_t> document, std::int64_t capture_ns,
                                 std::optional<robot_protocol::wire::Object> sampling_params) {
    return {vllm_omni::wrap_shared_observation(document, std::move(sampling_params)), capture_ns};
}

} // namespace gatekeeper::robot_client
