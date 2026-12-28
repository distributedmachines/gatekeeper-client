/** @file playback_actions.cpp
 * @brief Generic robot client playback action validation.
 */

#include "gatekeeper/robot_client/playback_actions.h"

#include <cmath>
#include <stdexcept>

namespace gatekeeper::robot_client {
using namespace robot_protocol;

std::size_t PlaybackActions::size() const noexcept {
    return actions.size();
}

void PlaybackActions::validate() const {
    if (actions.empty())
        throw std::invalid_argument("action chunk must contain at least one row");
    for (const auto &row : actions) {
        if (row.empty())
            throw std::invalid_argument("action rows must be nonempty");
        for (const auto value : row)
            if (!std::isfinite(value))
                throw std::invalid_argument("action values must be finite");
    }
    if (model_actions) {
        if (model_actions->size() != actions.size())
            throw std::invalid_argument("model action rows must match action count");
        for (const auto &row : *model_actions) {
            if (row.empty())
                throw std::invalid_argument("model action rows must be nonempty");
            for (const auto value : row)
                if (!std::isfinite(value))
                    throw std::invalid_argument("model action values must be finite");
        }
    }
    if (model_actions.has_value() != rtc.has_value())
        throw std::invalid_argument("RTC metadata and model actions must appear together");
    if (rtc)
        rtc->validate();
}

void validate_stream_contract(const ControlStreamContract &contract) {
    contract.validate();
}

} // namespace gatekeeper::robot_client
