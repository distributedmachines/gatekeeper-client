/** @file actions.cpp
 * @brief Robot protocol actions value types and operations.
 */

#include "gatekeeper/robot_protocol/actions.h"

#include "gatekeeper/robot_protocol/codec.h"

#include <limits>
#include <stdexcept>

namespace gatekeeper::robot_protocol {

void ActionChunk::validate() const {
    if (rows == 0 || rows > static_cast<std::size_t>(std::numeric_limits<std::int64_t>::max()))
        throw std::invalid_argument("invalid action count");

    if (const auto *encoded = std::get_if<wire::ModelBytes>(&payload.data)) {
        if (encoded->data.empty() || encoded->data.size() > wire::max_binary_payload_bytes)
            throw std::invalid_argument("invalid encoded action payload size");
    } else {
        throw std::invalid_argument("missing action payload");
    }
    if (rtc)
        rtc->validate();
}

} // namespace gatekeeper::robot_protocol
