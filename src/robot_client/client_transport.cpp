/** @file client_transport.cpp
 * @brief Robot client client transport implementation.
 */

#include "client_transport.h"
#include "client_support.h"
#include "gatekeeper/host_clock.h"
#include "gatekeeper/robot_client/connection.h"
#include "gatekeeper/robot_protocol/client_messages.h"
#include "gatekeeper/robot_protocol/model_payload.h"

#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace gatekeeper::robot_client {
namespace net = boost::asio;
namespace beast = boost::beast;
namespace websocket = beast::websocket;
/// @brief TCP socket types used by the WebSocket transport.
using tcp = net::ip::tcp;
/// @brief Error type returned by Boost.Asio operations.
using Error = boost::system::error_code;
using robot_protocol::wire::Kind;
using robot_protocol::wire::Message;
using robot_protocol::wire::Object;
using robot_protocol::wire::Value;

namespace {

/// @brief Return whether the welcome accepted exactly the hello's contracts.
/// @details Stream identity, tick origin and playback must match. The server may
/// fill client limits the hello left out, but must echo every declared limit.
bool welcome_matches_hello(const std::vector<robot_protocol::ControlStreamContract> &welcome,
                           const std::vector<robot_protocol::ControlStreamContract> &hello) {
    if (welcome.size() != hello.size())
        return false;
    for (std::size_t index = 0; index < hello.size(); ++index) {
        const auto &sent = hello[index];
        const auto &echo = welcome[index];
        if (echo.control_stream_id != sent.control_stream_id ||
            echo.tick_origin_ns != sent.tick_origin_ns || echo.playback != sent.playback ||
            sent.client_contract.merged_over(echo.client_contract) != echo.client_contract)
            return false;
    }
    return true;
}
/// @brief Parsed ws endpoint components required by the resolver and handshake.
struct Url {
    /// DNS name or IPv4/IPv6 host text passed to the resolver.
    std::string host;
    /// Decimal TCP port text.
    std::string port;
    /// WebSocket request target, including the leading slash.
    std::string target;
};

/// @brief Parse and validate the supported plain WebSocket URL form.
Url parse_url(std::string_view input) {
    constexpr std::string_view scheme = "ws://";
    if (!input.starts_with(scheme))
        throw std::invalid_argument("native Gatekeeper client currently requires a ws:// URL");
    input.remove_prefix(scheme.size());
    const auto path = input.find('/');
    const auto authority = input.substr(0, path);
    if (authority.empty() || authority.find('@') != std::string_view::npos)
        throw std::invalid_argument("Gatekeeper URL has an invalid authority");
    const auto port_colon = authority.rfind(':');
    const auto host =
        port_colon == std::string_view::npos ? authority : authority.substr(0, port_colon);
    const auto port = port_colon == std::string_view::npos ? std::string_view("80")
                                                           : authority.substr(port_colon + 1);
    if (host.empty() || port.empty())
        throw std::invalid_argument("Gatekeeper URL has an invalid host or port");
    const auto target = path == std::string_view::npos ? std::string_view("/") : input.substr(path);
    if (target.find('#') != std::string_view::npos)
        throw std::invalid_argument("Gatekeeper URL fragments are not supported");
    return {std::string(host), std::string(port), std::string(target)};
}

/// @brief Read a required wire field from a transport message.
const Value &field(const Object &object, std::string_view key) {
    return robot_protocol::wire::require_field(object, key);
}

/// @brief Extract the unsigned sequence ordering inbound server messages.
std::uint64_t sequence(const Message &message) {
    return robot_protocol::wire::require_uint64(field(message.body, "message_sequence"),
                                                "message_sequence");
}

/// @brief Extract stream identity for latest-slot or ACK correlation.
std::string stream_of(const Message &message) {
    const auto &body = message.body;
    const Value *identity = nullptr;
    if (message.kind == Kind::observation)
        identity = &field(body, "identity");
    else if (message.kind == Kind::playback_feedback)
        return std::string(robot_protocol::wire::require_string(field(body, "control_stream_id"),
                                                                "control_stream_id"));
    else if (message.kind == Kind::installation_ack)
        identity = &field(body, "delivery");
    else
        throw std::invalid_argument("only observation, feedback, and ACK messages have streams");
    return std::string(robot_protocol::wire::require_string(
        field(robot_protocol::wire::require_object(*identity, "identity"), "control_stream_id"),
        "control_stream_id"));
}

/// @brief Match duplicate outcome and retained ACK by all four identity fields.
bool exact_ack_target(const Message &outcome, const Message &ack) {
    for (const auto key : {"session", "request", "observation", "delivery"}) {
        const auto outcome_it = outcome.body.find(key);
        const auto ack_it = ack.body.find(key);
        if (outcome_it == outcome.body.end() || ack_it == ack.body.end() ||
            outcome_it->second != ack_it->second)
            return false;
    }
    return true;
}

} // namespace

/// @brief Owns the connection strand, I/O thread, bounded queues, and lifecycle.
struct RobotClientTransport::Impl : std::enable_shared_from_this<Impl> {
    /// @brief Queued frame plus retry and feedback-refresh metadata.
    struct Pending {
        /// Protocol message retained until it is written or coalesced away.
        Message message;
        /// Whether this frame is a duplicate ACK retransmission.
        bool retransmission{};
        /// Encoded frame storage, shared with ACK-retention state when applicable.
        std::shared_ptr<const std::vector<std::uint8_t>> bytes;
        /// Stream whose latest slot should be refreshed immediately before send.
        std::optional<std::string> acknowledgement_stream;
    };
    /// Keep only the wire identities needed to correlate an ACK. Structural
    /// equality preserves the same exact wire-value comparison for each field.
    /// @brief Exact identity tuple used to retain/replay one installation ACK.
    struct AckTarget {
        /// Robot session identity from the original outcome.
        Value session;
        /// Inference request identity from the original outcome.
        Value request;
        /// Source observation identity from the original outcome.
        Value observation;
        /// Delivery revision from the original outcome.
        Value delivery;
        /// Compare the complete structural identity tuple.
        bool operator==(const AckTarget &) const = default;

        /// Check whether a duplicate outcome exactly matches this ACK's scope.
        bool matches(const Message &message) const {
            const auto &body = message.body;
            return session == field(body, "session") && request == field(body, "request") &&
                   observation == field(body, "observation") && delivery == field(body, "delivery");
        }
    };
    /// @brief Feedback revision installed on the wire for one stream.
    struct FeedbackWritten {
        /// Stream whose playback feedback was put on the wire.
        std::string stream;
        /// Feedback revision represented by the write.
        std::uint64_t revision{};
        /// ACK identity retained if the write corresponds to an installation ACK.
        std::optional<AckTarget> acknowledgement;
    };
    /// @brief Facts committed when a queued message becomes an active write.
    struct WriteMetadata {
        /// Feedback revision whose bytes became the active write.
        std::optional<FeedbackWritten> feedback;
        /// Stream for which an ACK retransmission became the active write.
        std::optional<std::string> retransmitted_stream;
    };
    /// @brief ACK payload retained for an identical duplicate outcome.
    struct AckRecord {
        /// Exact session/request/observation/delivery scope for this ACK.
        AckTarget target;
        /// Populated after the initial write completes. Before that the queued
        /// or in-progress write already covers duplicate outcomes.
        std::shared_ptr<const std::vector<std::uint8_t>> bytes;
        /// True while a retransmission is queued or currently being written.
        bool retransmission_queued{};
    };

    /// Extract the four-field identity required to replay an ACK safely.
    static AckTarget ack_target(const Message &message) {
        const auto &body = message.body;
        return {field(body, "session"), field(body, "request"), field(body, "observation"),
                field(body, "delivery")};
    }

    /// Transport limits, endpoint, roster, and timestamp callback.
    ClientTransportConfig config;
    /// Parsed endpoint used for DNS resolution and the WebSocket handshake.
    Url url;
    /// Single-threaded executor for all socket operations and callbacks.
    net::io_context io{1};
    /// Keeps the executor alive until explicit shutdown.
    net::executor_work_guard<net::io_context::executor_type> work{net::make_work_guard(io)};
    /// Resolves the endpoint hostname on the transport executor.
    tcp::resolver resolver{io};
    /// Bounds connection setup before welcome completes.
    net::steady_timer connect_timer{io};
    /// WebSocket socket; asynchronous operations run through io.
    websocket::stream<beast::tcp_stream> socket{io};
    /// Protects mutable state shared by caller threads and executor callbacks.
    std::mutex mutex;
    /// Serializes close attempts while permitting bounded waits.
    std::timed_mutex close_mutex;
    /// Wakes callers waiting on readiness, inbound data, or lifecycle changes.
    std::condition_variable changed;
    /// Wakes close callers when the executor thread exits.
    std::condition_variable io_done_changed;
    /// Bounded priority queue for control messages and installation ACKs.
    std::deque<Pending> control;
    /// FIFO order for per-stream replaceable latest-value slots.
    std::deque<std::string> latest_order;
    /// Unsent messages per stream, oldest first. Holds one message, or up to
    /// unsent_observation_capacity observations. Feedback is only ever the sole entry.
    std::map<std::string, std::deque<Message>, std::less<>> latest;
    /// Highest playback-feedback revision successfully written per stream.
    std::map<std::string, std::uint64_t, std::less<>> sent_feedback_revision;
    /// Bounded server messages awaiting consumption by the robot client.
    std::deque<Message> inbound;
    /// Most recent installation ACK per stream for exact duplicate replay.
    std::map<std::string, AckRecord, std::less<>> ack_by_stream;
    /// Negotiated server session, absent until welcome validation succeeds.
    std::optional<robot_protocol::SessionIdentity> session;
    /// Effective stream contracts accepted from the welcome.
    std::vector<robot_protocol::ControlStreamContract> welcome_contracts;
    /// Clock-mapping generation set after all required probes complete.
    std::optional<std::int64_t> mapping_generation;
    /// Optional pre-reserved storage for encoding the first observation frame.
    std::optional<std::vector<std::uint8_t>> first_observation_encode_storage;
    /// Previous inbound frame retained for duplicate-sequence integrity checks.
    robot_protocol::wire::Binary previous_frame;
    /// Sequence value associated with previous_frame, when available.
    std::optional<std::uint64_t> previous_sequence;
    /// Next message sequence assigned to outbound protocol frames.
    std::uint64_t outbound_sequence{};
    /// Total clock probes required before the client becomes ready.
    std::size_t expected_probe{};
    /// Number of probe replies committed to the priority writer.
    std::size_t probe_replies_started{};
    /// First fatal transport error surfaced to waiting callers.
    std::string failure;
    /// Callback that rebuilds latest messages from current queue feedback.
    std::function<Message(Message)> latest_refresher;
    /// DNS/TCP/WebSocket connection has completed.
    bool is_connected{};
    /// Welcome and clock qualification have completed.
    bool is_ready{};
    /// Close was posted or the socket is no longer usable.
    bool is_closed{};
    /// A WebSocket frame write is currently active.
    bool write_active{};
    /// Exactly one writer pump callback is queued on the executor.
    bool writer_wakeup_pending{};
    /// The io_context thread has started.
    bool started{};
    /// Connection setup has completed or failed.
    bool connect_done{};
    /// The io_context thread has exited.
    bool io_done{};
    /// The asynchronous close handler has been posted.
    bool close_posted{};
    /// Owns the io_context worker thread.
    std::thread thread;
    /// Bounded buffer for an inbound protocol frame.
    beast::flat_buffer read_buffer{robot_protocol::wire::max_message_bytes};
    /// Bounded buffer used for the server welcome frame.
    beast::flat_buffer welcome_buffer{robot_protocol::wire::max_message_bytes};

    /// @brief Validate settings and initialize socket framing/time callbacks.
    explicit Impl(ClientTransportConfig value)
        : config(std::move(value)), url(parse_url(config.url)) {
        if (config.first_observation_encode_reserve_bytes > robot_protocol::wire::max_message_bytes)
            throw std::invalid_argument("first observation encode reserve exceeds message limit");
        if (config.robot_id.empty() || config.expected_control_stream_ids.empty() ||
            config.clock_probe_count == 0 || config.max_pending_control_messages == 0 ||
            config.max_terminal_messages == 0 || config.connect_timeout.count() <= 0 ||
            config.close_timeout.count() <= 0)
            throw std::invalid_argument("client transport configuration is incomplete");
        if (!config.clock_ns)
            config.clock_ns = [] { return steady_now_ns(); };
        socket.read_message_max(robot_protocol::wire::max_message_bytes);
        socket.binary(true);
        /// Camera messages are much larger than Beast's 4 KiB masking buffer.
        /// Bound per-client memory while avoiding hundreds of tiny writes.
        socket.write_buffer_bytes(256 * 1024);
        socket.set_option(
            websocket::stream_base::decorator([this](websocket::request_type &request) {
                request.set(boost::beast::http::field::user_agent, "native-gatekeeper-client");
                if (!config.authorization.empty())
                    request.set(boost::beast::http::field::authorization, config.authorization);
            }));
    }

    /// @brief Read the shared host-monotonic timestamp domain.
    static std::int64_t steady_now_ns() { return gatekeeper::host_monotonic_ns(); }

    /// @brief Post one writer wake while bounded queues contain unsent work.
    void request_writer_locked() {
        /// Multiple producers may replace one latest slot. Match that bound
        /// on the executor by posting at most one writer wake at a time.
        /// An active write's completion clears write_active and checks for
        /// queued work under this same mutex.
        if (write_active) {
            return;
        }
        if (control.empty() && latest.empty()) {
            return;
        }
        if (writer_wakeup_pending) {
            return;
        }
        writer_wakeup_pending = true;
        net::post(io, [self = shared_from_this()] { self->pump_write(); });
    }

    /// @brief Resolve, connect, negotiate WebSocket, and exchange the hello frame.
    void begin_connect(Message hello) {
        connect_timer.expires_after(config.connect_timeout);
        connect_timer.async_wait([self = shared_from_this()](Error error) {
            if (!error) {
                self->fail("Gatekeeper connection deadline exceeded");
                self->finish_connect();
            }
        });
        resolver.async_resolve(
            url.host, url.port,
            [self = shared_from_this(),
             hello = std::move(hello)](Error error, tcp::resolver::results_type endpoints) mutable {
                if (error) {
                    self->fail("Gatekeeper DNS resolution failed: " + error.message());
                    self->finish_connect();
                    return;
                }
                net::async_connect(
                    beast::get_lowest_layer(self->socket).socket(), endpoints,
                    [self, hello = std::move(hello)](Error connect_error,
                                                     const tcp::endpoint &) mutable {
                        if (connect_error) {
                            self->fail("Gatekeeper TCP connect failed: " + connect_error.message());
                            self->finish_connect();
                            return;
                        }
                        /// A second stream observation and its delivery ACK must
                        /// each leave promptly even when a small write is unacknowledged.
                        Error option_error;
                        beast::get_lowest_layer(self->socket)
                            .socket()
                            .set_option(tcp::no_delay(true), option_error);
                        if (option_error) {
                            self->fail("Gatekeeper TCP_NODELAY failed: " + option_error.message());
                            self->finish_connect();
                            return;
                        }
                        self->socket.set_option(websocket::stream_base::timeout{
                            self->config.connect_timeout, std::chrono::seconds(30), true});
                        self->socket.read_message_max(robot_protocol::wire::max_message_bytes);
                        self->socket.binary(true);
                        const auto host = self->url.host + ":" + self->url.port;
                        self->socket.async_handshake(
                            host, self->url.target,
                            [self, hello = std::move(hello)](Error handshake_error) mutable {
                                if (handshake_error) {
                                    self->fail("Gatekeeper WebSocket handshake failed: " +
                                               handshake_error.message());
                                    self->finish_connect();
                                    return;
                                }
                                auto frame = std::make_shared<const std::vector<std::uint8_t>>(
                                    robot_protocol::wire::encode_message(hello));
                                self->socket.async_write(
                                    net::buffer(*frame),
                                    [self, frame](Error write_error, std::size_t) {
                                        if (write_error) {
                                            self->fail("client hello write failed: " +
                                                       write_error.message());
                                            self->finish_connect();
                                            return;
                                        }
                                        self->socket.async_read(
                                            self->welcome_buffer,
                                            [self](Error read_error, std::size_t count) {
                                                self->finish_welcome(read_error, count);
                                            });
                                    });
                            });
                    });
            });
    }

    /// @brief Publish connection-attempt completion to waiting callers.
    void finish_connect() {
        std::lock_guard lock(mutex);
        connect_done = true;
        changed.notify_all();
    }

    /// @brief Validate welcome identity/roster, prepare first frame storage, then read.
    void finish_welcome(Error error, std::size_t count) {
        if (error) {
            fail("server welcome read failed: " + error.message());
            finish_connect();
            return;
        }
        try {
            if (!socket.got_binary())
                throw std::invalid_argument("server welcome must be binary");
            std::vector<std::uint8_t> bytes(count);
            net::buffer_copy(net::buffer(bytes), welcome_buffer.data());
            welcome_buffer.consume(count);
            auto welcome = robot_protocol::wire::decode_message(bytes);
            if (welcome.kind != Kind::server_welcome)
                throw std::invalid_argument("expected server welcome after client hello");
            robot_protocol::validate_model_payload(welcome.body);
            auto welcome_session =
                robot_protocol::wire::session_identity_from_value(field(welcome.body, "session"));
            if (welcome_session.robot_id != config.robot_id)
                throw std::invalid_argument("server welcome robot identity mismatch");
            auto accepted = robot_protocol::wire::playback_contracts_from_value(
                field(welcome.body, "playback_contracts"));
            if (!welcome_matches_hello(accepted, config.expected_playback_contracts))
                throw std::invalid_argument("server welcome playback contract mismatch");
            const auto &roster = robot_protocol::wire::require_array(
                field(welcome.body, "control_stream_ids"), "control_stream_ids");
            if (roster.size() != config.expected_control_stream_ids.size())
                throw std::invalid_argument("server welcome roster mismatch");
            for (std::size_t index = 0; index < roster.size(); ++index)
                if (robot_protocol::wire::require_string(roster[index], "control_stream_ids") !=
                    config.expected_control_stream_ids[index])
                    throw std::invalid_argument("server welcome roster mismatch");
            std::optional<std::vector<std::uint8_t>> prepared_encode_storage;
            if (config.first_observation_encode_reserve_bytes != 0) {
                /// Resize initializes and touches every page before timed robot
                /// publication. The vector moves into the first frame and stays
                /// owned until its asynchronous write completes.
                std::vector<std::uint8_t> storage;
                storage.resize(config.first_observation_encode_reserve_bytes);
                storage.clear();
                prepared_encode_storage.emplace(std::move(storage));
            }
            {
                std::lock_guard lock(mutex);
                if (is_closed)
                    throw std::runtime_error("client closed before server welcome");
                session = welcome_session;
                welcome_contracts = std::move(accepted);
                first_observation_encode_storage = std::move(prepared_encode_storage);
                is_connected = true;
                connect_done = true;
                changed.notify_all();
            }
            connect_timer.cancel();
            start_read();
        } catch (const std::exception &exception) {
            fail(exception.what());
            finish_connect();
        }
    }

    /// @brief Maintain exactly one outstanding WebSocket read.
    void start_read() {
        socket.async_read(read_buffer, [self = shared_from_this()](Error error, std::size_t count) {
            self->on_read(error, count);
        });
    }

    /// @brief Validate one frame, enforce sequence order, and route its control effect.
    void on_read(Error error, std::size_t count) {
        {
            std::lock_guard lock(mutex);
            if (is_closed)
                return;
        }
        if (error) {
            fail("websocket_read_failed: " + error.message());
            return;
        }
        if (!socket.got_binary()) {
            fail("binary WebSocket frame required");
            return;
        }
        try {
            const auto received_ns = now_ns();
            std::vector<std::uint8_t> received(count);
            net::buffer_copy(net::buffer(received), read_buffer.data());
            read_buffer.consume(count);
            robot_protocol::wire::Binary frame;
            Message message;
            /// Duplicate identity and model-byte slices share the immutable frame.
            auto owner = std::make_shared<const std::vector<std::uint8_t>>(std::move(received));
            message = robot_protocol::wire::decode_message(owner);
            frame = robot_protocol::wire::Binary::view(std::move(owner), 0, count);
            const auto seq = sequence(message);
            bool duplicate = false;
            {
                std::lock_guard lock(mutex);
                if (previous_sequence && seq <= *previous_sequence) {
                    if (seq == *previous_sequence && frame == previous_frame) {
                        duplicate = true;
                    } else {
                        throw std::invalid_argument("server message sequence is out of order");
                    }
                } else {
                    previous_sequence = seq;
                    previous_frame = std::move(frame);
                }
            }
            if (duplicate) {
                retransmit_matching_ack(message);
                start_read();
                return;
            }
            if (message.kind == Kind::clock_probe) {
                handle_probe(message, received_ns);
            } else if (message.kind == Kind::session_ready) {
                handle_ready(message);
            } else {
                std::lock_guard lock(mutex);
                if (is_closed)
                    return;
                if (!is_ready)
                    throw std::invalid_argument("server data arrived before session readiness");
                if (message.kind != Kind::outcome)
                    throw std::invalid_argument("unexpected server message kind");
                if (inbound.size() >= config.max_terminal_messages)
                    throw std::runtime_error("native client inbound queue is full");
                inbound.push_back(std::move(message));
                changed.notify_all();
            }
            start_read();
        } catch (const std::exception &exception) {
            fail(exception.what());
        }
    }

    /// @brief Answer a clock probe using receipt/send times from the robot clock.
    void handle_probe(const Message &probe, std::int64_t received_ns) {
        const auto incoming_session =
            robot_protocol::wire::session_identity_from_value(field(probe.body, "session"));
        if (!session || incoming_session != *session)
            throw std::invalid_argument("clock probe belongs to a different session");
        const auto probe_sequence = robot_protocol::wire::require_uint64(
            field(probe.body, "probe_sequence"), "probe_sequence");
        if (probe_sequence != expected_probe || expected_probe >= config.clock_probe_count)
            throw std::invalid_argument("clock probe sequence is out of order");
        const auto sent = robot_protocol::wire::require_engine_int64(
            field(probe.body, "gatekeeper_sent_ns"), "gatekeeper_sent_ns");
        const auto now = received_ns;
        Object body{{"session", robot_protocol::wire::session_identity_to_value(*session)},
                    {"message_sequence", std::uint64_t{0}},
                    {"probe_sequence", probe_sequence},
                    {"gatekeeper_sent_ns", sent},
                    {"robot_received_ns", now},
                    {"robot_sent_ns", now}};
        {
            std::lock_guard lock(mutex);
            if (is_closed)
                throw std::runtime_error("client closed during clock handshake");
            ++expected_probe;
            control.push_back(
                {robot_protocol::wire::make_message(Kind::clock_probe_reply, std::move(body)),
                 false,
                 {},
                 std::nullopt});
            request_writer_locked();
        }
    }

    /// @brief Complete setup after the server confirms clock qualification.
    void handle_ready(const Message &message) {
        const auto ready_session =
            robot_protocol::wire::session_identity_from_value(field(message.body, "session"));
        const auto generation = robot_protocol::wire::require_uint64(
            field(message.body, "clock_mapping_generation"), "clock_mapping_generation");
        std::lock_guard lock(mutex);
        if (is_closed || !session || ready_session != *session)
            throw std::invalid_argument("session-ready belongs to a different session");
        if (is_ready || expected_probe != config.clock_probe_count ||
            probe_replies_started != config.clock_probe_count)
            throw std::invalid_argument("session-ready arrived before all clock replies");
        if (generation > static_cast<std::uint64_t>(INT64_MAX))
            throw std::invalid_argument("clock mapping generation exceeds int64");
        mapping_generation = static_cast<std::int64_t>(generation);
        is_ready = true;
        changed.notify_all();
    }

    /// @brief Read the configured timestamp clock for protocol messages.
    std::int64_t now_ns() const { return config.clock_ns(); }

    /// @brief Append a priority control message and request a serialized write.
    void enqueue_control(Message message) {
        std::lock_guard lock(mutex);
        if (is_closed || !failure.empty())
            throw std::runtime_error(failure.empty() ? "client transport is closed" : failure);
        if (control.size() >= config.max_pending_control_messages)
            throw std::runtime_error("native client control queue is full");
        control.push_back({std::move(message), false, {}, std::nullopt});
        request_writer_locked();
    }

    /// @brief Queue one message within the stream's bound, coalescing where allowed.
    Publication publish_latest(std::string stream, Message message) {
        std::lock_guard lock(mutex);
        if (is_closed || !failure.empty())
            throw std::runtime_error(failure.empty() ? "client transport is closed" : failure);
        if (stream.empty() || stream_of(message) != stream)
            throw std::invalid_argument("latest message stream does not match its slot");
        if (message.kind != Kind::observation && message.kind != Kind::playback_feedback)
            throw std::invalid_argument("latest slots accept only observations or feedback");
        const auto existing = latest.find(stream);
        auto result = Publication::queued;
        if (existing == latest.end()) {
            latest_order.push_back(stream);
            latest[std::move(stream)].push_back(std::move(message));
        } else if (auto &unsent = existing->second; unsent.back().kind != Kind::observation) {
            unsent.back() = std::move(message);
            result = Publication::coalesced;
        } else if (message.kind == Kind::playback_feedback) {
            for (const auto key :
                 {"feedback_revision", "clock_mapping_generation", "coverage", "rtc_report"})
                unsent.back().body.insert_or_assign(key, std::move(message.body.at(key)));
            result = Publication::coalesced;
        } else if (config.unsent_observation_capacity == 0) {
            unsent.back() = std::move(message);
            result = Publication::replaced_observation;
        } else if (unsent.size() >= config.unsent_observation_capacity) {
            throw UnsentQueueFull("unsent observation queue is full");
        } else {
            unsent.push_back(std::move(message));
        }
        request_writer_locked();
        return result;
    }

    /// @brief Install callback that refreshes feedback just before encoding.
    void set_latest_refresher(std::function<Message(Message)> refresher) {
        std::lock_guard lock(mutex);
        latest_refresher = std::move(refresher);
    }

    /// @brief Select one priority/latest message and begin its asynchronous write.
    void pump_write() {
        Pending pending;
        std::optional<std::string> selected_stream;
        bool has_pending = true;
        {
            std::lock_guard lock(mutex);
            writer_wakeup_pending = false;
            if (write_active) {
                return;
            }
            if (is_closed)
                return;
            if (!control.empty()) {
                pending = std::move(control.front());
                control.pop_front();
            } else if (!latest_order.empty()) {
                selected_stream = std::move(latest_order.front());
                latest_order.pop_front();
                const auto item = latest.find(*selected_stream);
                if (item == latest.end()) {
                    has_pending = false;
                } else {
                    pending.message = std::move(item->second.front());
                    item->second.pop_front();
                    // Other streams take their turn before this one's next observation.
                    if (item->second.empty())
                        latest.erase(item);
                    else
                        latest_order.push_back(*selected_stream);
                }
            } else {
                return;
            }
            write_active = has_pending;
        }
        if (!has_pending) {
            pump_write();
            return;
        }
        if (selected_stream) {
            std::function<Message(Message)> refresher;
            std::uint64_t revision = 0;
            {
                std::lock_guard lock(mutex);
                refresher = latest_refresher;
                const auto sent = sent_feedback_revision.find(*selected_stream);
                if (sent != sent_feedback_revision.end())
                    revision = sent->second;
            }
            if (refresher) {
                const auto message_revision = robot_protocol::wire::require_uint64(
                    field(pending.message.body, "feedback_revision"), "feedback_revision");
                if (message_revision <= revision) {
                    /// An ACK can overtake a queued observation. Refresh the
                    /// playback fields while preserving the original source.
                    try {
                        pending.message = refresher(std::move(pending.message));
                    } catch (const std::exception &exception) {
                        fail(std::string("playback snapshot refresh failed: ") + exception.what());
                        return;
                    }
                }
            }
        }
        if (pending.retransmission) {
            WriteMetadata metadata;
            metadata.retransmitted_stream = std::move(pending.acknowledgement_stream);
            async_write(std::move(pending.bytes), std::move(metadata));
            return;
        }
        if (outbound_sequence >= static_cast<std::uint64_t>(INT64_MAX)) {
            fail("client message sequence exhausted");
            return;
        }
        ++outbound_sequence;
        pending.message.body.insert_or_assign("message_sequence", outbound_sequence);
        if (pending.message.kind == Kind::clock_probe_reply)
            pending.message.body.insert_or_assign("robot_sent_ns", now_ns());
        if (pending.message.kind == Kind::clock_probe_reply)
            ++probe_replies_started;
        try {
            std::vector<std::uint8_t> initial_storage;
            if (pending.message.kind == Kind::observation &&
                config.first_observation_encode_reserve_bytes != 0) {
                std::lock_guard lock(mutex);
                if (first_observation_encode_storage) {
                    initial_storage = std::move(*first_observation_encode_storage);
                    first_observation_encode_storage.reset();
                }
            }
            auto encoded =
                robot_protocol::wire::encode_message(pending.message, std::move(initial_storage));
            auto bytes = std::make_shared<const std::vector<std::uint8_t>>(std::move(encoded));
            WriteMetadata metadata;
            if (pending.message.kind == Kind::installation_ack ||
                pending.message.kind == Kind::observation ||
                pending.message.kind == Kind::playback_feedback) {
                metadata.feedback = FeedbackWritten{
                    stream_of(pending.message),
                    robot_protocol::wire::require_uint64(
                        field(pending.message.body, "feedback_revision"), "feedback_revision"),
                    std::nullopt};
                if (pending.message.kind == Kind::installation_ack)
                    metadata.feedback->acknowledgement = ack_target(pending.message);
            }
            async_write(std::move(bytes), std::move(metadata));
        } catch (const std::exception &exception) {
            fail(exception.what());
        }
    }

    /// @brief Write an owned immutable frame and commit completion metadata.
    void async_write(std::shared_ptr<const std::vector<std::uint8_t>> owned,
                     WriteMetadata metadata) {
        socket.async_write(
            net::buffer(*owned), [self = shared_from_this(), owned, metadata = std::move(metadata)](
                                     Error error, [[maybe_unused]] std::size_t count) {
                if (error) {
                    self->fail("websocket_write_failed: " + error.message());
                    return;
                }
                {
                    std::lock_guard lock(self->mutex);
                    if (metadata.feedback) {
                        const auto &[stream, revision, acknowledgement] = *metadata.feedback;
                        auto &sent = self->sent_feedback_revision[stream];
                        sent = std::max(sent, revision);
                        /// A newer delivery can replace the cache while this
                        /// write is in flight. Publish bytes only to its owner.
                        if (acknowledgement) {
                            const auto current = self->ack_by_stream.find(stream);
                            if (current != self->ack_by_stream.end() &&
                                current->second.target == *acknowledgement)
                                current->second.bytes = owned;
                        }
                    }
                    if (metadata.retransmitted_stream) {
                        const auto current =
                            self->ack_by_stream.find(*metadata.retransmitted_stream);
                        if (current != self->ack_by_stream.end() && current->second.bytes == owned)
                            current->second.retransmission_queued = false;
                    }
                    self->write_active = false;
                    self->request_writer_locked();
                }
            });
    }

    /// @brief Retry a retained ACK only when duplicate outcome identities match.
    void retransmit_matching_ack(const Message &outcome) {
        if (outcome.kind != Kind::outcome)
            return;
        const auto stream = std::string(robot_protocol::wire::require_string(
            field(robot_protocol::wire::require_object(field(outcome.body, "observation"),
                                                       "observation"),
                  "control_stream_id"),
            "observation.control_stream_id"));
        std::lock_guard lock(mutex);
        const auto record = ack_by_stream.find(stream);
        if (record == ack_by_stream.end() || !record->second.bytes ||
            record->second.retransmission_queued ||
            control.size() >= config.max_pending_control_messages)
            return;
        if (!record->second.target.matches(outcome))
            return;
        auto bytes = record->second.bytes;
        record->second.retransmission_queued = true;
        Pending pending{Message{}, true, bytes, stream};
        control.push_front(std::move(pending));
        request_writer_locked();
    }

    /// @brief Retain an exact encoded ACK against the outcome it answers.
    void remember_ack(const Message &outcome, const Message &acknowledgement) {
        if (outcome.kind != Kind::outcome || acknowledgement.kind != Kind::installation_ack ||
            !exact_ack_target(outcome, acknowledgement))
            throw std::invalid_argument("installation ACK does not identify its outcome");
        const auto stream = stream_of(acknowledgement);
        auto target = ack_target(outcome);
        std::lock_guard lock(mutex);
        auto current = ack_by_stream.find(stream);
        if (current != ack_by_stream.end() && current->second.target == target) {
            if (!current->second.bytes || current->second.retransmission_queued ||
                control.size() >= config.max_pending_control_messages)
                return;
            auto bytes = current->second.bytes;
            current->second.retransmission_queued = true;
            Pending pending{Message{}, true, std::move(bytes), stream};
            control.push_front(std::move(pending));
            request_writer_locked();
            return;
        }
        if (is_closed || !failure.empty())
            throw std::runtime_error(failure.empty() ? "client transport is closed" : failure);
        if (control.size() >= config.max_pending_control_messages)
            throw std::runtime_error("native client control queue is full");
        ack_by_stream.insert_or_assign(stream, AckRecord{std::move(target), {}, false});
        control.push_back({acknowledgement, false, {}, std::nullopt});
        request_writer_locked();
    }

    /// Run on the I/O executor. Beast's idle timer has its own outstanding
    /// work, so cancel it as well as the underlying socket before draining.
    /// @brief Cancel socket and timer work on the connection executor.
    void cancel_io() {
        Error ignored;
        connect_timer.cancel();
        resolver.cancel();
        const auto none = websocket::stream_base::none();
        socket.set_option(websocket::stream_base::timeout{none, none, false});
        auto &transport = beast::get_lowest_layer(socket).socket();
        transport.cancel(ignored);
        transport.shutdown(tcp::socket::shutdown_both, ignored);
        transport.close(ignored);
        work.reset();
    }

    /// @brief Record the first transport failure and notify all waiters.
    void fail(std::string reason) {
        {
            std::lock_guard lock(mutex);
            if (!failure.empty() || is_closed)
                return;
            failure = std::move(reason);
            is_closed = true;
            is_connected = false;
            is_ready = false;
            changed.notify_all();
        }
        cancel_io();
    }
};

RobotClientTransport::RobotClientTransport(ClientTransportConfig config)
    : impl_(std::make_shared<Impl>(std::move(config))) {}

RobotClientTransport::~RobotClientTransport() {
    if (impl_)
        (void)close(std::chrono::hours(24));
}

robot_protocol::SessionIdentity
RobotClientTransport::connect(const std::string &client_instance_nonce) {
    auto impl = impl_;
    robot_protocol::wire::Array roster;
    for (const auto &id : impl->config.expected_control_stream_ids)
        roster.emplace_back(id);
    auto hello = robot_protocol::wire::make_message(
        Kind::client_hello,
        {{"protocol_version", robot_protocol::wire::protocol_version},
         {"robot_id", impl->config.robot_id},
         {"client_instance_nonce", client_instance_nonce},
         {"control_stream_ids", std::move(roster)},
         {"playback_contracts", robot_protocol::wire::playback_contracts_to_value(
                                    impl->config.expected_playback_contracts)},
         {"model_payload", std::string(robot_protocol::model_payload_format)}});
    {
        std::lock_guard close_lock(impl->close_mutex);
        std::lock_guard lock(impl->mutex);
        if (impl->started || impl->is_closed)
            throw std::logic_error("client transport can connect only once");
        impl->started = true;
        net::post(impl->io, [impl, hello = std::move(hello)]() mutable {
            impl->begin_connect(std::move(hello));
        });
        impl->thread = std::thread([impl] {
            try {
                impl->io.run();
            } catch (const std::exception &exception) {
                impl->fail(std::string("native client I/O failed: ") + exception.what());
            }
            std::lock_guard thread_lock(impl->mutex);
            impl->io_done = true;
            if (!impl->connect_done) {
                impl->connect_done = true;
                if (impl->failure.empty())
                    impl->failure = "client I/O stopped before server welcome";
            }
            impl->io_done_changed.notify_all();
            impl->changed.notify_all();
        });
    }
    std::unique_lock lock(impl->mutex);
    if (!impl->changed.wait_for(lock, impl->config.connect_timeout,
                                [&] { return impl->connect_done; })) {
        lock.unlock();
        (void)close(impl->config.close_timeout);
        throw std::runtime_error("Gatekeeper connection deadline exceeded");
    }
    if (!impl->failure.empty())
        throw std::runtime_error(impl->failure);
    if (!impl->session)
        throw std::runtime_error("server welcome did not assign a session");
    return *impl->session;
}

void RobotClientTransport::wait_until_ready(std::chrono::milliseconds timeout) {
    if (timeout.count() <= 0)
        throw std::invalid_argument("readiness timeout must be positive");
    std::unique_lock lock(impl_->mutex);
    if (!impl_->changed.wait_for(lock, timeout, [&] {
            return impl_->is_ready || impl_->is_closed || !impl_->failure.empty();
        }))
        throw std::runtime_error("Gatekeeper clock-probe handshake timed out");
    if (!impl_->failure.empty())
        throw std::runtime_error(impl_->failure);
    if (!impl_->is_ready)
        throw std::runtime_error("client transport closed before readiness");
}

bool RobotClientTransport::ready() const {
    std::lock_guard lock(impl_->mutex);
    return impl_->is_ready;
}

std::optional<robot_protocol::SessionIdentity> RobotClientTransport::session() const {
    std::lock_guard lock(impl_->mutex);
    return impl_->session;
}

std::optional<std::int64_t> RobotClientTransport::clock_mapping_generation() const {
    std::lock_guard lock(impl_->mutex);
    return impl_->mapping_generation;
}

std::vector<robot_protocol::ControlStreamContract> RobotClientTransport::welcome_contracts() const {
    std::lock_guard lock(impl_->mutex);
    return impl_->welcome_contracts;
}

Publication RobotClientTransport::publish_latest(std::string stream_id, Message message) {
    return impl_->publish_latest(std::move(stream_id), std::move(message));
}

void RobotClientTransport::set_latest_refresher(std::function<Message(Message)> refresher) {
    impl_->set_latest_refresher(std::move(refresher));
}

void RobotClientTransport::enqueue_control(Message message) {
    impl_->enqueue_control(std::move(message));
}

void RobotClientTransport::remember_ack(const Message &outcome, const Message &acknowledgement) {
    impl_->remember_ack(outcome, acknowledgement);
}

std::optional<Message> RobotClientTransport::next_message(std::chrono::milliseconds timeout) {
    if (timeout.count() < 0)
        throw std::invalid_argument("message wait timeout cannot be negative");
    std::unique_lock lock(impl_->mutex);
    impl_->changed.wait_for(lock, timeout, [&] {
        return !impl_->inbound.empty() || !impl_->failure.empty() || impl_->is_closed;
    });
    if (!impl_->failure.empty())
        throw std::runtime_error(impl_->failure);
    if (impl_->inbound.empty())
        return std::nullopt;
    auto message = std::move(impl_->inbound.front());
    impl_->inbound.pop_front();
    return message;
}

bool RobotClientTransport::close(std::chrono::milliseconds timeout) {
    if (timeout.count() < 0)
        throw std::invalid_argument("close timeout cannot be negative");
    auto impl = impl_;
    if (!impl)
        return true;
    const auto deadline = detail::deadline_after(timeout);
    std::unique_lock<std::timed_mutex> close_lock(impl->close_mutex, std::defer_lock);
    if (!close_lock.try_lock_until(deadline))
        return false;
    bool post_close = false;
    {
        std::lock_guard lock(impl->mutex);
        if (!impl->is_closed) {
            impl->is_closed = true;
            impl->is_connected = false;
            impl->is_ready = false;
            if (!impl->connect_done) {
                impl->connect_done = true;
                if (impl->failure.empty())
                    impl->failure = "client transport closed during connect";
            }
            impl->changed.notify_all();
        }
        if (impl->started && !impl->io_done && !impl->close_posted) {
            impl->close_posted = true;
            post_close = true;
        }
    }
    if (impl->thread.joinable()) {
        if (impl->thread.get_id() == std::this_thread::get_id())
            return false;
        if (post_close)
            net::post(impl->io, [impl] { impl->cancel_io(); });
        {
            std::unique_lock lock(impl->mutex);
            if (!impl->io_done_changed.wait_until(lock, deadline, [&] { return impl->io_done; }))
                return false;
        }
        impl->thread.join();
    }
    return true;
}

} // namespace gatekeeper::robot_client
