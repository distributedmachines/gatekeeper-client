/** @file
 * @brief OpenPI observation envelopes and validated model action views.
 * @warning For the Gatekeeper server only. Not part of the supported SDK; it can change
 * without notice.
 */
#pragma once

#include "gatekeeper/openpi_payload/openpi.h"
#include "gatekeeper/robot_protocol/contracts.h"
#include "gatekeeper/robot_protocol/rtc.h"
#include "gatekeeper/robot_protocol/wire_value.h"

#include <cstdint>
#include <optional>
#include <span>

/** @namespace gatekeeper::vllm_omni
 * @brief OpenPI payload encoding, shared with the Gatekeeper server.
 */
namespace gatekeeper::vllm_omni {

/** Add the shared binary-map prefix to validated OpenPI observation fields.
 * Sampling parameters remain separate for Gatekeeper's optional guided RTC metadata.
 */
robot_protocol::wire::Object pack_shared_observation(robot_protocol::wire::Object observation);
/** Wrap a pre-encoded observation and optional sampling parameters in shared-mode fields.
 * @param document Borrowed encoded bytes copied into the returned wire object.
 * @param sampling_params Optional sampling object moved into the returned envelope.
 */
robot_protocol::wire::Object
wrap_shared_observation(std::span<const std::uint8_t> document,
                        std::optional<robot_protocol::wire::Object> sampling_params);

/** Borrowed view of the encoded observation and optional sampling field.
 * The wrapper that owns bytes and sampling must outlive this view and its decode.
 */
struct SharedObservation {
    /** Borrowed model document bytes. */
    const robot_protocol::wire::Binary &bytes;
    /** Optional borrowed sampling parameter object. */
    const robot_protocol::wire::Value *sampling;
};
/** Extract and validate required shared-mode envelope fields. */
SharedObservation shared_observation_fields(const robot_protocol::wire::Object &wrapper);
/** Decode the borrowed shared observation into an owned validated value.
 * @param packed Borrowed document and sampling view; the owning wrapper must remain alive.
 */
robot_protocol::wire::Value decode_shared_observation(const SharedObservation &packed);

} // namespace gatekeeper::vllm_omni
