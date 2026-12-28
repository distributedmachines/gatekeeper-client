/** @file stream_delivery.h
 * @brief Private seam deciding what a client does with completed action chunks.
 */

#pragma once

#include "gatekeeper/robot_client/playback.h"
#include "gatekeeper/robot_protocol/client_messages.h"

#include <cstdint>
#include <string>

namespace gatekeeper::robot_client::detail {

/// @brief Turns completed outcomes into robot state and reports that state.
/// @details The ClientCore owns the connection, sequences, feedback revisions and
/// installation ACKs. A delivery decides what "installed" means for each stream
/// and what coverage the server sees. InferenceClient's hands rows to the
/// application and reports no queued playback; PlaybackClient's installs rows into
/// an aligned playback queue. The core serializes both calls under its delivery
/// lock.
class StreamDelivery {
  public:
    virtual ~StreamDelivery() = default;
    /// @brief Return coverage and optional RTC state to attach to a message.
    /// @param stream Negotiated control-stream ID.
    /// @param now_ns Robot-monotonic sample time.
    /// @param revision Feedback revision the message will carry.
    /// @param generation Clock-mapping generation the message will carry.
    [[nodiscard]] virtual PlaybackFeedbackSnapshot feedback(const std::string &stream,
                                                            std::int64_t now_ns,
                                                            std::int64_t revision,
                                                            std::int64_t generation) = 0;
    /// @brief Deliver one completed chunk and return the result with matching feedback.
    /// @details Zero accepted rows means the chunk was rejected, and the feedback's
    /// coverage must name the request and give the reason in `last_chunk_reason`.
    [[nodiscard]] virtual PlaybackInstallFeedback
    deliver(const std::string &stream, const PlaybackActions &actions,
            const robot_protocol::wire::Outcome &outcome, std::int64_t now_ns,
            std::int64_t revision, std::int64_t generation) = 0;
};

} // namespace gatekeeper::robot_client::detail
