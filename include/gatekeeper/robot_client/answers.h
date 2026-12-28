/** @file answers.h
 * @brief Server answers and per-stream counters shared by both robot clients.
 */

#pragma once

#include "gatekeeper/robot_client/playback_actions.h"
#include "gatekeeper/robot_protocol/contracts.h"

#include <cstdint>
#include <optional>
#include <string>

namespace gatekeeper::robot_client {

/// @brief One server answer, with everything needed to judge and use it.
struct InferenceAnswer {
    /// @brief What the server returned and whether it met its contract.
    enum class Status {
        completed, ///< Actions arrived within the limits that applied to them.
        rejected,  ///< Actions arrived but broke a limit; see reason.
        failed,    ///< The server ended the request without actions; it does not send these today.
    };
    /// Stream the answered observation was sent on.
    std::string control_stream_id;
    /// Sequence send() returned for the answered observation.
    std::uint64_t observation_sequence{};
    /// Whether the actions are usable.
    Status status{Status::completed};
    /// Stable detail, such as `timing_contract_exceeded`; absent when completed.
    std::optional<std::string> reason;
    /// Server request that answered the observation.
    std::string request_id;
    /// Robot-monotonic capture time of the observation.
    std::int64_t capture_ns{};
    /// Robot-monotonic time the SDK received the answer.
    std::int64_t received_ns{};
    /// Limits the server applied to this observation; empty when it had none or failed.
    robot_protocol::ClientContract contract;
    /// Decoded rows; present unless failed.
    std::optional<PlaybackActions> actions;
    /// Server-clock time the request was sent to the model.
    std::optional<std::int64_t> dispatched_ns;
    /// Server-clock time the model finished.
    std::optional<std::int64_t> backend_completed_ns;
};

/// @brief Observations sent and answers received on one stream.
/// @details The client does not follow individual requests, so an observation the
/// server never answered shows only as the gap between `sent` and the answers.
struct StreamCounters {
    /// Compare counters structurally.
    friend bool operator==(const StreamCounters &, const StreamCounters &) = default;
    std::uint64_t sent{};      ///< Observations handed to the transport.
    std::uint64_t completed{}; ///< Answers within their limits.
    std::uint64_t rejected{};  ///< Answers with actions that were refused.
    std::uint64_t failed{};    ///< Answers without actions.
    /// Robot-monotonic time of the last answer; absent before the first.
    std::optional<std::int64_t> last_answer_ns;
    /// Sent observations that a newer one replaced before transmission.
    std::uint64_t replaced{};
};

} // namespace gatekeeper::robot_client
