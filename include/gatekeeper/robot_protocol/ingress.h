/** @file ingress.h
 * @brief Robot protocol ingress value types and operations.
 * @warning For the Gatekeeper server only. Not part of the supported SDK; it can change
 * without notice.
 */

#pragma once
#include "gatekeeper/robot_protocol/codec.h"
#include "gatekeeper/robot_protocol/identities.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace gatekeeper::robot_protocol::wire {
/// @brief Canonically decoded installation ACK fields used by the server.
struct WireAck {
    /// Robot session named by the ACK.
    SessionIdentity session;
    /// Inference request whose result was installed or rejected.
    RequestIdentity request;
    /// Observation that produced the action chunk.
    ObservationIdentity observation;
    /// Stream-local delivery revision being acknowledged.
    DeliveryIdentity delivery;
    /// Number of action rows accepted into playback.
    std::uint64_t accepted{};
    /// Robot-monotonic installation time, absent when rejected.
    std::optional<std::uint64_t> installed_ns;
    /// Rejection category, absent when installed.
    std::optional<std::string> rejection_reason;
};
/// Filled during canonical decode. Only sequenced client messages are routed.
/// @brief Routing metadata extracted during decode without rebuilding the message body.
struct Ingress {
    /// Session attached to the decoded sequenced client message.
    SessionIdentity session;
    /// Control stream extracted from the protocol body.
    std::string stream;
    /// Monotone client message sequence used for replay/order checks.
    std::uint64_t sequence{};
    /// Observation identity when routing an observation message.
    std::optional<ObservationIdentity> observation;
    /// Installation ACK fields when routing an ACK message.
    std::optional<WireAck> ack;
    /// Robot-monotonic observation capture time when present.
    std::uint64_t capture_ns{};
    /// Per-stream feedback revision carried by observations or feedback messages.
    std::uint64_t feedback_revision{};
    /// Clock mapping generation used by the attached feedback values.
    std::uint64_t mapping_generation{};
};
/// @brief Decode an immutable frame and collect sequenced client routing fields.
/// @details Clears route first, so one Ingress can be reused for several frames.
/// @throws CodecError when the frame is null or the frame or ingress schema is invalid.
/// @post When this throws, the contents of route are unspecified; do not use them.
Message decode_ingress(const std::shared_ptr<const std::vector<std::uint8_t>> &bytes,
                       Ingress &route);
} // namespace gatekeeper::robot_protocol::wire
