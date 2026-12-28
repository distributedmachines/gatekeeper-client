/** @file
 * @brief OpenPI MessagePack frame encoding and decoding primitives.
 * @warning For the Gatekeeper server only. Not part of the supported SDK; it can change
 * without notice.
 */
#pragma once

#include "gatekeeper/robot_protocol/wire_value.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

/** @namespace gatekeeper::vllm_omni
 * @brief OpenPI payload encoding, shared with the Gatekeeper server.
 */
namespace gatekeeper::vllm_omni {

/** Owned bytes for one OpenPI MessagePack frame. */
using Frame = std::vector<std::uint8_t>;
/** Observation map field cap, reserving four entries for launch-owned metadata. */
inline constexpr std::size_t max_observation_fields = 60;

/** Encode a wire value using OpenPI's binary NumPy-map keys.
 * @param value Value tree to encode; arrays are checked for canonical model representation.
 * @param reserve Optional output capacity reservation.
 * @return Owned canonical MessagePack frame.
 */
Frame encode_openpi(const robot_protocol::wire::Value &value, std::size_t reserve = 0);
/** Encode a validated observation prefix for launch-time map assembly.
 * @details When include_map_header is false, the connector appends the map
 * header and launch-dependent fields around the returned bytes.
 */
Frame encode_observation_fields(const robot_protocol::wire::Object &value, std::size_t reserve,
                                bool include_map_header = false);
/** Decode a frame while retaining shared immutable storage for binary slices.
 * @param frame Complete MessagePack document; arrays in the result share its bytes.
 * @return Decoded value tree.
 * @throws robot_protocol::wire::CodecError when the frame is malformed or exceeds a codec limit.
 * @throws std::invalid_argument when the frame is null or its values are not valid OpenPI.
 */
robot_protocol::wire::Value decode_openpi(std::shared_ptr<const Frame> frame);
/** Decode a borrowed binary document; returned array storage must own/copy its bytes.
 * @param bytes Complete MessagePack document.
 * @return Decoded value tree.
 * @throws robot_protocol::wire::CodecError when the document is malformed or exceeds a codec limit.
 * @throws std::invalid_argument when its values are not valid OpenPI.
 */
robot_protocol::wire::Value decode_openpi(const robot_protocol::wire::Binary &bytes);

/** Validate canonical little-endian dtype, shape, and byte count for an array.
 * @param array Array to check; float32 values must also be finite.
 * @return Number of elements.
 * @throws robot_protocol::wire::CodecError when the shape has too many elements.
 * @throws std::invalid_argument when any other check fails, including for NaN or infinite
 * float32 values.
 */
std::size_t validate_array(const robot_protocol::wire::NdArray &array);
/** Read one little-endian IEEE-754 float32 at a byte offset.
 * @pre offset + 4 <= bytes.size(). The caller checks this; the function does not.
 */
float float32_at(const robot_protocol::wire::Binary &bytes, std::size_t offset);

} // namespace gatekeeper::vllm_omni
