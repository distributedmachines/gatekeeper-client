/** @file identities.h
 * @brief Robot protocol identities value types and operations.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace gatekeeper::robot_protocol {

/// Python's len(str) counts Unicode code points, so bounded identifiers use
/// UTF-8 code points rather than encoded bytes.
/// @brief Count Unicode scalar values in canonical UTF-8.
/// @throws std::invalid_argument for malformed UTF-8.
std::size_t unicode_codepoint_length(const std::string &value);

/// @brief Names a robot session under one Gatekeeper process generation.
struct SessionIdentity {
    /// Process generation assigned by Gatekeeper.
    std::string gatekeeper_generation;
    /// Authenticated robot identifier.
    std::string robot_id;
    /// Robot-local generation separating reconnects.
    std::uint64_t robot_session_generation{};
    /// @brief Require bounded valid identity fields.
    void validate() const;
    /// @brief Structural identity equality.
    bool operator==(const SessionIdentity &) const = default;
};

/// @brief Identifies an ordered observation within one session and stream.
struct ObservationIdentity {
    /// Session to which this observation belongs.
    SessionIdentity session;
    /// Stream containing this observation.
    std::string control_stream_id;
    /// Robot-assigned ordered sequence within the stream.
    std::uint64_t observation_sequence{};
    /// @brief Require valid session, stream, and observation sequence.
    void validate() const;
    /// @brief Return the stable source key used to correlate resulting actions.
    std::string source_id() const;
    /// @brief Structural identity equality.
    bool operator==(const ObservationIdentity &) const = default;
};

/// @brief Names one backend request within a Gatekeeper process generation.
struct RequestIdentity {
    /// Gatekeeper process generation that issued the request.
    std::string gatekeeper_generation;
    /// Request identifier unique within the Gatekeeper generation.
    std::string request_id;
    /// @brief Require bounded nonempty generation and request identifiers.
    void validate() const;
    /// @brief Structural identity equality.
    bool operator==(const RequestIdentity &) const = default;
};

/// @brief Names an action delivery revision within a robot session and stream.
struct DeliveryIdentity {
    /// Robot-local session generation that owns this delivery attempt.
    std::uint64_t robot_session_generation{};
    /// Control stream on which action rows are installed.
    std::string control_stream_id;
    /// Monotone revision for this stream's installed-result attempts.
    std::uint64_t delivery_revision{};
    /// @brief Require valid session generation, stream, and delivery revision.
    void validate() const;
    /// @brief Structural identity equality.
    bool operator==(const DeliveryIdentity &) const = default;
};

} // namespace gatekeeper::robot_protocol
