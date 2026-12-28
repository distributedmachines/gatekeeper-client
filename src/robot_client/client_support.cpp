/** @file client_support.cpp
 * @brief Private helpers shared by the robot SDK clients.
 */

#include "client_support.h"
#include "gatekeeper/openpi_payload/openpi.h"
#include "gatekeeper/robot_protocol/codec.h"

#include <random>
#include <stdexcept>

namespace gatekeeper::robot_client::detail {

using namespace robot_protocol;
using namespace robot_protocol::wire;

std::string make_nonce() {
    constexpr std::string_view digits = "0123456789abcdef";
    std::random_device random;
    std::string result(32, '0');
    for (auto &character : result)
        character = digits[static_cast<std::size_t>(random()) % digits.size()];
    return result;
}

std::chrono::steady_clock::time_point deadline_after(std::chrono::milliseconds timeout) {
    using Clock = std::chrono::steady_clock;
    const auto now = Clock::now();
    // Compare in milliseconds: converting a large timeout to nanoseconds overflows.
    const auto room =
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::time_point::max() - now);
    return timeout >= room ? Clock::time_point::max() : now + timeout;
}

PlaybackActions decode_application_actions(const Binary &bytes, const ModelContract &model,
                                           std::string_view request_id,
                                           const ActionDecoder &decoder) {
    const auto decoded = vllm_omni::decode_openpi(bytes);
    PlaybackActions result;
    const auto decode = [&](const Value &value, std::int64_t width) {
        try {
            // Existing decoders use action_dim to validate whichever dense matrix is passed.
            auto matrix_contract = model;
            matrix_contract.action_dim = width;
            auto rows = decoder(value, matrix_contract);
            if (rows.size() != static_cast<std::size_t>(model.action_horizon))
                throw std::invalid_argument(
                    "application decoder returned an incorrect action horizon");
            for (const auto &row : rows)
                if (row.size() != static_cast<std::size_t>(width))
                    throw std::invalid_argument(
                        "application decoder returned an incorrect action width");
            return rows;
        } catch (const std::exception &) {
            throw;
        } catch (...) {
            throw std::runtime_error("application action decoder threw a non-standard exception");
        }
    };
    if (!model.rtc_mode) {
        result.actions = decode(decoded, model.action_dim);
        return result;
    }

    const auto &body = require_object(decoded, "guided action response");
    if (body.size() != 3 || !body.contains("actions") || !body.contains("model_actions") ||
        !body.contains("rtc"))
        throw std::invalid_argument("invalid guided action response fields");
    const auto &metadata = require_object(body.at("rtc"), "rtc metadata");
    if (metadata.size() != 3 ||
        require_engine_int64(require_field(metadata, "schema_version"), "schema_version") != 1 ||
        require_string(require_field(metadata, "mode"), "mode") != *model.rtc_mode)
        throw std::invalid_argument("invalid guided RTC metadata");
    const auto &wire_correlation =
        require_object(require_field(metadata, "correlation"), "RTC correlation");
    RTCCorrelation correlation;
    const auto generation =
        require_engine_int64(require_field(wire_correlation, "generation"), "generation");
    if (generation < 0)
        throw std::invalid_argument("invalid RTC generation");
    correlation.emplace("generation", generation);
    const auto correlated_request =
        std::string(require_string(require_field(wire_correlation, "request_id"), "request_id"));
    if (correlated_request != request_id)
        throw std::invalid_argument("guided response names a different request");
    correlation.emplace("request_id", correlated_request);
    if (const auto previous = wire_correlation.find("previous_request_id");
        previous != wire_correlation.end())
        correlation.emplace("previous_request_id",
                            std::string(require_string(previous->second, "previous_request_id")));
    if (correlation.size() != wire_correlation.size())
        throw std::invalid_argument("invalid RTC correlation fields");

    result.actions = decode(body.at("actions"), model.action_dim);
    result.model_actions =
        decode(body.at("model_actions"), model.model_action_dim.value_or(model.action_dim));
    result.rtc = RTCResponseMetadata{*model.rtc_mode, std::move(correlation)};
    return result;
}

} // namespace gatekeeper::robot_client::detail
