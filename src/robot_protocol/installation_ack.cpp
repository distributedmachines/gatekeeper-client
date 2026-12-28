/** @file installation_ack.cpp
 * @brief Robot protocol installation ack value types and operations.
 */

#include "gatekeeper/robot_protocol/installation_ack.h"

namespace gatekeeper::robot_protocol {
namespace {

/// @brief Reject a negative signed value in an installation ACK.
/// @param value Value checked for protocol nonnegativity.
/// @param field Diagnostic field label used in the exception text.
/// @throws std::invalid_argument when value is negative.
void require_nonnegative(std::int64_t value, const char *field) {
    if (value < 0)
        throw std::invalid_argument(std::string(field) + " must be nonnegative");
}

/// @brief Ensure optional guided playback feedback belongs to this ACK scope.
/// @param report Guided suffix report attached to the ACK.
/// @param session Session identity being acknowledged.
/// @param observation Source observation for the acknowledged request.
/// @throws std::invalid_argument if report identities are partial or out of scope.
void require_rtc_scope(const RTCPlaybackReport &report, const SessionIdentity &session,
                       const ObservationIdentity &observation) {
    if (!report.request && !report.delivery)
        return;
    if (!report.request || !report.delivery ||
        report.request->gatekeeper_generation != session.gatekeeper_generation ||
        report.delivery->robot_session_generation != session.robot_session_generation ||
        report.delivery->control_stream_id != observation.control_stream_id)
        throw std::invalid_argument("RTC report belongs to a different session/request scope");
}

} // namespace

void InstallationAck::validate() const {
    session.validate();
    request.validate();
    observation.validate();
    delivery.validate();
    if (!(observation.session == session))
        throw std::invalid_argument("ack observation belongs to a different session");
    if (request.gatekeeper_generation != session.gatekeeper_generation)
        throw std::invalid_argument("ack request belongs to a different Gatekeeper generation");
    if (delivery.robot_session_generation != session.robot_session_generation ||
        delivery.control_stream_id != observation.control_stream_id)
        throw std::invalid_argument("ack delivery does not match session/stream");
    require_nonnegative(message_sequence, "ack message sequence");
    require_nonnegative(accepted_action_count, "accepted action count");
    require_nonnegative(feedback_revision, "feedback revision");
    require_nonnegative(clock_mapping_generation, "clock mapping generation");
    if (installed_ns)
        require_nonnegative(*installed_ns, "installed time");
    coverage.validate();
    if (rtc_report) {
        if (rtc_report->feedback_revision != feedback_revision ||
            rtc_report->clock_mapping_generation != clock_mapping_generation)
            throw std::invalid_argument("RTC report acknowledgement revision/map mismatch");
        validate_rtc_report_matches_coverage(*rtc_report, coverage);
        require_rtc_scope(*rtc_report, session, observation);
    }
    if (disposition == InstallationDisposition::installed) {
        if (accepted_action_count < 1 || !installed_ns || rejection_reason)
            throw std::invalid_argument("installed ack requires actions/time without rejection");
    } else if (disposition == InstallationDisposition::rejected) {
        if (accepted_action_count != 0 || installed_ns || !rejection_reason ||
            rejection_reason->empty())
            throw std::invalid_argument("rejected ack requires a reason and no installed actions");
    } else {
        throw std::invalid_argument("unsupported installation disposition");
    }
}

} // namespace gatekeeper::robot_protocol
