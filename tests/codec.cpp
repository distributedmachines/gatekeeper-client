/** @file
 * @brief Wire canonicalization, typed schema rejection and negotiated playback contract checks.
 */
#include "gatekeeper/robot_protocol/codec.h"
#include "gatekeeper/openpi_payload/openpi.h"
#include "gatekeeper/robot_client/playback_actions.h"
#include "gatekeeper/robot_protocol/client_messages.h"
#include "gatekeeper/robot_protocol/ingress.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include <algorithm>
#include <bit>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gatekeeper::robot_protocol;
namespace wire = gatekeeper::robot_protocol::wire;

namespace {

/// Build a complete clock-probe message with the selected unsigned sequence.
wire::Message probe(std::uint64_t sequence = 9) {
    return wire::make_message(
        wire::Kind::clock_probe,
        {{"session", wire::Value(wire::Object{
                         {"gatekeeper_generation", wire::Value(std::string("g"))},
                         {"robot_id", wire::Value(std::string("r"))},
                         {"robot_session_generation", wire::Value(std::uint64_t{2})},
                     })},
         {"message_sequence", wire::Value(sequence)},
         {"probe_sequence", wire::Value(std::uint64_t{3})},
         {"gatekeeper_sent_ns", wire::Value(std::uint64_t{100})}});
}

/// Construct a canonical empty wire coverage record for schema-boundary tests.
wire::Object empty_coverage() {
    return {{"schema", wire::Value(std::string("action_coverage.v1"))},
            {"observed_ns", wire::Value(std::uint64_t{100})},
            {"tick_origin_ns", wire::Value(std::uint64_t{0})},
            {"actuation_rate_hz", wire::Value(30.0)},
            {"last_attempted_sequence", wire::Value(std::int64_t{-1})},
            {"current_request_id", wire::Value{}},
            {"current_source_observed_ns", wire::Value{}},
            {"current_first_tick_sequence", wire::Value{}},
            {"current_next_action_index", wire::Value{}},
            {"current_action_count", wire::Value{}},
            {"last_actuated_source_observed_ns", wire::Value{}},
            {"last_actuated_pull_ns", wire::Value{}},
            {"last_completed_request_id", wire::Value{}},
            {"last_completed_source_observed_ns", wire::Value{}},
            {"last_completed_enqueue_ns", wire::Value{}},
            {"last_chunk_request_id", wire::Value{}},
            {"last_chunk_source_observed_ns", wire::Value{}},
            {"last_chunk_completion_ns", wire::Value{}},
            {"last_chunk_reason", wire::Value{}},
            {"ever_covered", wire::Value(false)}};
}

/// Build an observation envelope with explicit payload and playback feedback values.
wire::Message observation_message(wire::Object observation, wire::Object coverage) {
    return wire::make_message(
        wire::Kind::observation,
        {{"identity",
          wire::Value(wire::Object{
              {"session", wire::Value(wire::Object{
                              {"gatekeeper_generation", wire::Value(std::string("g"))},
                              {"robot_id", wire::Value(std::string("r"))},
                              {"robot_session_generation", wire::Value(std::uint64_t{2})}})},
              {"control_stream_id", wire::Value(std::string("arm"))},
              {"observation_sequence", wire::Value(std::uint64_t{8})}})},
         {"message_sequence", wire::Value(std::uint64_t{7})},
         {"capture_ns", wire::Value(std::uint64_t{100})},
         {"clock_mapping_generation", wire::Value(std::uint64_t{1})},
         {"feedback_revision", wire::Value(std::uint64_t{2})},
         {"coverage", wire::Value(std::move(coverage))},
         {"observation", wire::Value(std::move(observation))},
         {"rtc_report", wire::Value{}}});
}

/// Decode independent hexadecimal reference bytes; reject malformed fixture characters.
std::vector<std::uint8_t> hex_bytes(std::string_view text) {
    std::vector<std::uint8_t> result;
    for (std::size_t i = 0; i < text.size(); i += 2) {
        const auto digit = [](char value) -> std::uint8_t {
            if (value >= '0' && value <= '9')
                return static_cast<std::uint8_t>(value - '0');
            if (value >= 'a' && value <= 'f')
                return static_cast<std::uint8_t>(value - 'a' + 10);
            return static_cast<std::uint8_t>(value - 'A' + 10);
        };
        result.push_back(static_cast<std::uint8_t>((digit(text[i]) << 4U) | digit(text[i + 1])));
    }
    return result;
}

} // namespace

/// @test wire codec preserves full unsigned integers and scalar distinctions.
TEST_CASE("wire codec preserves full unsigned integers and scalar distinctions") {
    auto message = probe(std::numeric_limits<std::uint64_t>::max());
    auto &session = std::get<wire::Object>(message.body.at("session").data);
    session.at("robot_session_generation") = wire::Value(std::numeric_limits<std::uint64_t>::max());
    message.body.at("gatekeeper_sent_ns") = wire::Value(std::numeric_limits<std::uint64_t>::max());
    const auto bytes = wire::encode_message(message);
    const auto decoded = wire::decode_message(bytes);
    CHECK(decoded == message);
    CHECK(wire::require_uint64(decoded.body.at("message_sequence"), "message_sequence") ==
          std::numeric_limits<std::uint64_t>::max());
    CHECK(wire::require_uint64(decoded.body.at("gatekeeper_sent_ns"), "gatekeeper_sent_ns") ==
          std::numeric_limits<std::uint64_t>::max());

    const auto negative_zero = std::bit_cast<double>(std::uint64_t{0x8000000000000000ULL});
    wire::Value values = wire::Array{wire::Value(false), wire::Value(std::int64_t{-1}),
                                     wire::Value(std::uint64_t{1}), wire::Value(negative_zero)};
    wire::Object body{{"payload", values},
                      {"robot_id", wire::Value(std::string("r"))},
                      {"client_instance_nonce", wire::Value(std::string("nonce"))},
                      {"protocol_version", wire::Value(std::uint64_t{1})},
                      {"control_stream_ids", wire::Array{wire::Value(std::string("arm"))}},
                      {"playback_contracts", wire::Array{}},
                      {"model_payload", "openpi.v1"}};
    // An unrelated field is intentionally rejected by the exact schema.
    CHECK_THROWS_AS(wire::make_message(wire::Kind::client_hello, std::move(body)),
                    wire::CodecError);
}

/// @test the robot wire rejects prior hello and welcome revisions.
TEST_CASE("robot hello and welcome require the current base protocol version") {
    for (const auto version : {std::uint64_t{1}, std::uint64_t{6}}) {
        wire::Object hello{
            {"protocol_version", version},         {"robot_id", "robot"},
            {"client_instance_nonce", "nonce"},    {"control_stream_ids", wire::Array{"arm"}},
            {"playback_contracts", wire::Array{}}, {"model_payload", "openpi.v1"}};
        CHECK_THROWS_AS(wire::make_message(wire::Kind::client_hello, std::move(hello)),
                        wire::CodecError);
    }
    wire::Object hello{
        {"protocol_version", std::uint64_t{6}}, {"robot_id", "robot"},
        {"client_instance_nonce", "nonce"},     {"control_stream_ids", wire::Array{"arm"}},
        {"playback_contracts", wire::Array{}},  {"model_payload", "openpi.v1"}};
    CHECK_THROWS_AS(wire::make_message(wire::Kind::client_hello, std::move(hello)),
                    wire::CodecError);
    wire::Object welcome{{"protocol_version", std::uint64_t{6}},
                         {"session", wire::session_identity_to_value({"g", "robot", 1})},
                         {"control_stream_ids", wire::Array{"arm"}},
                         {"playback_contracts", wire::Array{}},
                         {"model_payload", "openpi.v1"}};
    CHECK_THROWS_AS(wire::make_message(wire::Kind::server_welcome, std::move(welcome)),
                    wire::CodecError);
}

/// @test wire codec compact float sequences retain negative zero and binary arrays.
TEST_CASE("wire codec compact float sequences retain negative zero and binary arrays") {
    wire::Array sequence;
    sequence.reserve(16);
    for (std::size_t i = 0; i < 16; ++i)
        sequence.emplace_back(i == 0 ? std::bit_cast<double>(std::uint64_t{0x8000000000000000ULL})
                                     : static_cast<double>(i) / 7.0);
    const double negative_zero = std::get<double>(sequence.front().data);
    wire::NdArray ndarray{wire::ArrayDType::u8, {4}, false, {1, 2, 3, 4}};
    wire::Object coverage{{"schema", wire::Value(std::string("action_coverage.v1"))},
                          {"observed_ns", wire::Value(std::uint64_t{100})},
                          {"tick_origin_ns", wire::Value(std::uint64_t{0})},
                          {"actuation_rate_hz", wire::Value(30.0)},
                          {"last_attempted_sequence", wire::Value(std::int64_t{-1})},
                          {"current_request_id", wire::Value{}},
                          {"current_source_observed_ns", wire::Value{}},
                          {"current_first_tick_sequence", wire::Value{}},
                          {"current_next_action_index", wire::Value{}},
                          {"current_action_count", wire::Value{}},
                          {"last_actuated_source_observed_ns", wire::Value{}},
                          {"last_actuated_pull_ns", wire::Value{}},
                          {"last_completed_request_id", wire::Value{}},
                          {"last_completed_source_observed_ns", wire::Value{}},
                          {"last_completed_enqueue_ns", wire::Value{}},
                          {"last_chunk_request_id", wire::Value{}},
                          {"last_chunk_source_observed_ns", wire::Value{}},
                          {"last_chunk_completion_ns", wire::Value{}},
                          {"last_chunk_reason", wire::Value{}},
                          {"ever_covered", wire::Value(false)}};
    wire::Object observation{
        {"identity",
         wire::Value(wire::Object{
             {"session", wire::Value(wire::Object{
                             {"gatekeeper_generation", wire::Value(std::string("g"))},
                             {"robot_id", wire::Value(std::string("r"))},
                             {"robot_session_generation", wire::Value(std::uint64_t{2})}})},
             {"control_stream_id", wire::Value(std::string("arm"))},
             {"observation_sequence", wire::Value(std::uint64_t{8})}})},
        {"message_sequence", wire::Value(std::uint64_t{7})},
        {"capture_ns", wire::Value(std::uint64_t{100})},
        {"clock_mapping_generation", wire::Value(std::uint64_t{1})},
        {"feedback_revision", wire::Value(std::uint64_t{2})},
        {"coverage", wire::Value(coverage)},
        {"observation", wire::Value(wire::Object{{"compact", wire::Value(sequence)},
                                                 {"camera", wire::Value(ndarray)}})},
        {"rtc_report", wire::Value{}}};
    const auto message = wire::make_message(wire::Kind::observation, observation);
    const auto encoded = wire::encode_message(message);
    const auto decoded = wire::decode_message(encoded);
    CHECK(decoded == message);
    const auto &obj = std::get<wire::Object>(decoded.body.at("observation").data);
    CHECK(std::signbit(std::get<double>(std::get<wire::Array>(obj.at("compact").data)[0].data)));
    CHECK(std::get<wire::NdArray>(obj.at("camera").data).data.size() == 4);
    CHECK(std::signbit(negative_zero));

    auto frame = std::make_shared<const std::vector<std::uint8_t>>(encoded);
    std::weak_ptr<const std::vector<std::uint8_t>> frame_lifetime = frame;
    auto owned_decode = wire::decode_message(frame);
    const auto &owned_object = std::get<wire::Object>(owned_decode.body.at("observation").data);
    const auto &owned_bytes = std::get<wire::NdArray>(owned_object.at("camera").data).data;
    const auto frame_start = reinterpret_cast<std::uintptr_t>(frame->data());
    const auto frame_end = frame_start + frame->size();
    const auto payload_start = reinterpret_cast<std::uintptr_t>(owned_bytes.data());
    CHECK(payload_start >= frame_start);
    CHECK(payload_start + owned_bytes.size() <= frame_end);
    frame.reset();
    CHECK_FALSE(frame_lifetime.expired());
}

/// @test wire codec preserves typed UTF-8 rejection at encode and decode boundaries.
TEST_CASE("wire codec preserves typed UTF-8 rejection at encode and decode boundaries") {
    auto invalid_value = probe();
    auto &session = std::get<wire::Object>(invalid_value.body.at("session").data);
    session.at("robot_id") = wire::Value(std::string("\xff", 1));
    try {
        (void)wire::encode_message(invalid_value);
        FAIL("expected invalid UTF-8 encode rejection");
    } catch (const wire::CodecError &error) {
        CHECK(error.reason() == "invalid_string");
    }

    auto malformed_frame = wire::encode_message(probe());
    const std::uint8_t robot_id_string[] = {0xa1, static_cast<std::uint8_t>('r')};
    const auto found = std::search(malformed_frame.begin(), malformed_frame.end(),
                                   std::begin(robot_id_string), std::end(robot_id_string));
    REQUIRE(found != malformed_frame.end());
    *(found + 1) = 0xff;
    try {
        (void)wire::decode_message(malformed_frame);
        FAIL("expected invalid UTF-8 decode rejection");
    } catch (const wire::CodecError &error) {
        CHECK(error.reason() == "malformed_payload");
        CHECK(error.detail() == "invalid UTF-8");
    }
}

/// @test wire codec rejects duplicate keys, trailing bytes, extensions and noncanonical order.
TEST_CASE("wire codec rejects duplicate keys, trailing bytes, extensions and noncanonical order") {
    // Minimal clock_probe envelope encoded in canonical sorted key order.
    const auto canonical = wire::encode_message(probe());
    REQUIRE(canonical.size() > 2);
    auto trailing = canonical;
    trailing.push_back(0xc0);
    CHECK_THROWS_AS(wire::decode_message(trailing), wire::CodecError);

    // Canonical empty body envelope with duplicate namespace keys.
    const auto duplicate_key =
        hex_bytes("84a4626f647980a4626f647980a46b696e64ab636c6f636b5f70726f6265a96e616d657370616365"
                  "af676174656b65657065722e636c69656e74a776657273696f6e06");
    CHECK_THROWS_AS(wire::decode_message(duplicate_key), wire::CodecError);

    const auto extension = hex_bytes("d40000");
    CHECK_THROWS_AS(wire::decode_message(extension), wire::CodecError);

    auto unordered = canonical;
    std::reverse(unordered.begin(), unordered.end());
    CHECK_THROWS_AS(wire::decode_message(unordered), wire::CodecError);
}

/// @test wire schema checks exact keys and unsigned timestamps.
TEST_CASE("wire schema checks exact keys and unsigned timestamps") {
    auto message = probe();
    message.body.at("gatekeeper_sent_ns") = wire::Value(std::uint64_t{0});
    CHECK(wire::decode_message(wire::encode_message(message)) == message);
    message.body.emplace("unexpected", wire::Value(true));
    CHECK_THROWS_AS(wire::encode_message(message), wire::CodecError);
    CHECK_THROWS_AS(wire::require_uint64(wire::Value(std::int64_t{-1}), "time"), wire::CodecError);
    CHECK_THROWS_AS(
        wire::require_engine_int64(wire::Value(std::numeric_limits<std::uint64_t>::max()), "time"),
        wire::CodecError);
}

/// @test wire coverage rejects inactive cursor facts and complete envelope budgets.
TEST_CASE("wire coverage rejects inactive cursor facts and complete envelope budgets") {
    auto coverage = empty_coverage();
    coverage.at("current_source_observed_ns") = wire::Value(std::uint64_t{0});
    bool inactive_reason = false;
    try {
        (void)observation_message({}, std::move(coverage));
    } catch (const wire::CodecError &error) {
        inactive_reason = error.reason() == "invalid_coverage";
    }
    CHECK(inactive_reason);

    // Each array and object remains below its local cap, while their aggregate
    // node count exceeds the codec budget once envelope overhead is included.
    wire::Object large_observation;
    wire::Array row;
    row.reserve(255);
    for (std::uint64_t value = 0; value < 255; ++value)
        row.emplace_back(value);
    for (std::size_t index = 0; index < 64; ++index)
        large_observation.emplace("field-" + std::to_string(index), wire::Value(row));
    bool node_limit_reason = false;
    try {
        (void)observation_message(std::move(large_observation), empty_coverage());
    } catch (const wire::CodecError &error) {
        node_limit_reason = error.reason() == "size_limit";
    }
    CHECK(node_limit_reason);
}

/// @test reusing an Ingress keeps nothing from the previous frame.
TEST_CASE("reusing an Ingress keeps nothing from the previous frame") {
    const auto frame = [](const wire::Message &message) {
        return std::make_shared<const std::vector<std::uint8_t>>(wire::encode_message(message));
    };
    wire::Ingress route;
    (void)wire::decode_ingress(frame(observation_message({}, empty_coverage())), route);
    REQUIRE(route.observation);
    REQUIRE(route.stream == "arm");
    // A clock probe has no routing fields.
    (void)wire::decode_ingress(frame(probe()), route);
    CHECK_FALSE(route.observation);
    CHECK_FALSE(route.ack);
    CHECK(route.stream.empty());
    CHECK(route.sequence == 0);
    CHECK(route.capture_ns == 0);
}

/// @test array validation reports an oversized shape and a wrong byte count as documented.
TEST_CASE("array validation reports an oversized shape and a wrong byte count as documented") {
    wire::NdArray array;
    array.shape = {2'000'001};
    CHECK_THROWS_AS(gatekeeper::vllm_omni::validate_array(array), wire::CodecError);
    array.shape = {1};
    CHECK_THROWS_AS(gatekeeper::vllm_omni::validate_array(array), std::invalid_argument);
}

/// @test both shared-frame decoders reject a null frame.
TEST_CASE("shared-frame decoders reject a null frame") {
    const std::shared_ptr<const std::vector<std::uint8_t>> missing;
    wire::Ingress route;
    CHECK_THROWS_AS(wire::decode_message(missing), wire::CodecError);
    CHECK_THROWS_AS(wire::decode_ingress(missing, route), wire::CodecError);
}

/// @test wire schema preserves validation order and Python rejection reasons.
TEST_CASE("wire schema preserves validation order and Python rejection reasons") {
    auto message = observation_message({}, empty_coverage());
    auto &coverage = std::get<wire::Object>(message.body.at("coverage").data);

    // Python's optional last-chunk reason is nonempty text when present.
    coverage.at("last_chunk_reason") = wire::Value(std::string{});
    bool invalid_string = false;
    try {
        (void)wire::make_message(message.kind, message.body);
    } catch (const wire::CodecError &error) {
        invalid_string = error.reason() == "invalid_string";
    }
    CHECK(invalid_string);

    coverage.at("last_chunk_reason") = wire::Value{};
    coverage.at("ever_covered") = wire::Value(wire::Array{});
    bool invalid_coverage = false;
    try {
        (void)wire::make_message(message.kind, message.body);
    } catch (const wire::CodecError &error) {
        invalid_coverage = error.reason() == "invalid_coverage";
    }
    CHECK(invalid_coverage);

    coverage.at("ever_covered") = wire::Value(false);
    coverage.at("current_request_id") = wire::Value(std::string("request"));
    coverage.at("current_source_observed_ns") = wire::Value(std::uint64_t{10});
    coverage.at("current_first_tick_sequence") = wire::Value(std::int64_t{1});
    coverage.at("current_next_action_index") = wire::Value(std::uint64_t{0});
    coverage.at("current_action_count") = wire::Value(std::numeric_limits<std::uint64_t>::max());
    bool invalid_integer = false;
    try {
        (void)wire::make_message(message.kind, message.body);
    } catch (const wire::CodecError &error) {
        invalid_integer = error.reason() == "invalid_integer";
    }
    CHECK(invalid_integer);
}

/// @test observation builder preserves base version bytes while moving nested payload values.
TEST_CASE("observation builder preserves base version bytes while moving nested payload values") {
    const SessionIdentity session{"g", "robot", 2};
    const ObservationIdentity identity{session, "arm", 5};
    ActionCoverageSnapshot coverage;
    coverage.observed_ns = 100;
    coverage.tick_origin_ns = 0;
    coverage.actuation_rate_hz = 30.0;

    wire::Binary image(std::vector<std::uint8_t>(1024 * 1024, 17));
    wire::Object observation;
    observation.emplace("image", wire::Value(wire::NdArray{
                                     wire::ArrayDType::u8, {1024, 1024}, false, std::move(image)}));
    observation.emplace("state", wire::Value(wire::Array{-0.0, 0.25, 1.0}));

    auto expected_observation = observation;
    const auto actual =
        wire::make_observation(identity, 100, 1, 2, coverage, std::nullopt, std::move(observation));
    const auto expected = wire::make_message(
        wire::Kind::observation, {{"identity", wire::observation_identity_to_value(identity)},
                                  {"message_sequence", std::uint64_t{0}},
                                  {"capture_ns", std::int64_t{100}},
                                  {"clock_mapping_generation", std::int64_t{1}},
                                  {"feedback_revision", std::int64_t{2}},
                                  {"coverage", wire::coverage_to_value(coverage)},
                                  {"rtc_report", wire::rtc_report_to_value(std::nullopt)},
                                  {"observation", std::move(expected_observation)}});

    CHECK(actual == expected);
    const auto expected_bytes = wire::encode_message(expected);
    CHECK(wire::encode_message(actual) == expected_bytes);

    std::vector<std::uint8_t> prepared_storage;
    prepared_storage.resize(2 * 1024 * 1024);
    const auto prepared_bytes = wire::encode_message(actual, std::move(prepared_storage));
    CHECK(prepared_bytes == expected_bytes);
}

/// @test Completed action payloads carry a model-independent row count.
TEST_CASE("Completed action payloads carry a model-independent row count") {
    ActionChunk chunk{wire::ModelBytes{wire::Binary{0x80}}, 7, std::nullopt};
    CHECK(chunk.size() == 7);
    CHECK_NOTHROW(chunk.validate());
    chunk.rows = 0;
    CHECK_THROWS_AS(chunk.validate(), std::invalid_argument);
    chunk.rows = 7;
    chunk.payload = wire::ModelBytes{};
    CHECK_THROWS_AS(chunk.validate(), std::invalid_argument);
}

/// @test robot outcomes require model bytes and reject retired action shapes.
TEST_CASE("robot outcomes require model bytes and reject retired action shapes") {
    const SessionIdentity session{"g", "robot", 1};
    auto message = wire::make_message(
        wire::Kind::outcome,
        {{"session", wire::session_identity_to_value(session)},
         {"message_sequence", std::uint64_t{2}},
         {"request", wire::request_identity_to_value({"g", "request"})},
         {"observation", wire::observation_identity_to_value({session, "arm", 1})},
         {"observed_through_sequence", std::uint64_t{1}},
         {"status", "completed"},
         {"reason", wire::Value{}},
         {"scheduled_ns", std::uint64_t{10}},
         {"source_observed_ns", std::uint64_t{9}},
         {"dispatched_ns", std::uint64_t{10}},
         {"backend_completed_ns", std::uint64_t{11}},
         {"delivery", wire::delivery_identity_to_value({1, "arm", 1})},
         {"action_chunk", wire::ModelBytes{wire::Binary{0x80}}}});
    auto owner = std::make_shared<const std::vector<std::uint8_t>>(wire::encode_message(message));
    const auto decoded = wire::decode_message(owner);
    const auto &bytes = std::get<wire::ModelBytes>(decoded.body.at("action_chunk").data).data;
    CHECK(bytes.data() >= owner->data());
    CHECK(bytes.data() + bytes.size() <= owner->data() + owner->size());
    message.body["action_chunk"] = wire::Object{{"actions", wire::Array{wire::Array{1.0}}},
                                                {"model_actions", wire::Value{}},
                                                {"rtc", wire::Value{}}};
    CHECK_THROWS_AS(wire::encode_message(message), wire::CodecError);
}
/// @test observations may override the contract per request and outcomes echo it.
TEST_CASE("observations may override the contract per request and outcomes echo it") {
    const SessionIdentity session{"g", "robot", 1};
    const ObservationIdentity identity{session, "arm", 3};
    ActionCoverageSnapshot coverage;
    coverage.observed_ns = 100;
    coverage.tick_origin_ns = 0;
    coverage.actuation_rate_hz = 30.0;
    const ClientContract override_limits{std::nullopt, 150'000'000};

    // Without an override the observation encodes exactly as before.
    const auto plain = wire::make_observation(identity, 100, 1, 2, coverage, std::nullopt, {});
    CHECK_FALSE(plain.body.contains("client_contract"));
    const auto overridden =
        wire::make_observation(identity, 100, 1, 2, coverage, std::nullopt, {}, override_limits);
    const auto decoded = wire::decode_message(wire::encode_message(overridden));
    CHECK(wire::client_contract_from_value(decoded.body.at("client_contract")) == override_limits);

    const auto over_limit = static_cast<std::uint64_t>(max_client_contract_limit_ns) + 1;
    for (const auto &invalid : {wire::Value(wire::Object{}),
                                wire::Value(wire::Object{{"max_action_age_ns", std::uint64_t{0}}}),
                                wire::Value(wire::Object{{"max_action_age_ns", over_limit}}),
                                wire::Value(wire::Object{{"deadline_ns", std::uint64_t{5}}})}) {
        auto body = plain.body;
        body["client_contract"] = invalid;
        CHECK_THROWS_AS(wire::make_message(wire::Kind::observation, std::move(body)),
                        wire::CodecError);
    }

    wire::Object outcome{{"session", wire::session_identity_to_value(session)},
                         {"message_sequence", std::uint64_t{2}},
                         {"request", wire::request_identity_to_value({"g", "request"})},
                         {"observation", wire::observation_identity_to_value(identity)},
                         {"observed_through_sequence", std::uint64_t{3}},
                         {"status", "completed"},
                         {"reason", wire::Value{}},
                         {"scheduled_ns", std::uint64_t{10}},
                         {"source_observed_ns", std::uint64_t{9}},
                         {"dispatched_ns", std::uint64_t{10}},
                         {"backend_completed_ns", std::uint64_t{11}},
                         {"delivery", wire::delivery_identity_to_value({1, "arm", 1})},
                         {"action_chunk", wire::ModelBytes{wire::Binary{0x80}}}};
    CHECK(wire::parse_outcome(wire::make_message(wire::Kind::outcome, outcome)).client_contract ==
          ClientContract{});
    const ClientContract effective{2'000'000'000, 150'000'000};
    outcome["client_contract"] = wire::client_contract_to_value(effective);
    CHECK(wire::parse_outcome(wire::make_message(wire::Kind::outcome, outcome)).client_contract ==
          effective);
    // Only completed outcomes carry limits.
    outcome["status"] = "expired";
    outcome["reason"] = "source_expired";
    outcome["delivery"] = wire::Value{};
    outcome["action_chunk"] = wire::Value{};
    CHECK_THROWS_AS(wire::make_message(wire::Kind::outcome, outcome), wire::CodecError);
}

/// @test robot handshakes reject missing legacy and direction-only formats.
TEST_CASE("robot handshakes reject missing legacy and direction-only formats") {
    for (const auto kind : {wire::Kind::client_hello, wire::Kind::server_welcome}) {
        wire::Object body{{"protocol_version", wire::protocol_version},
                          {"control_stream_ids", wire::Array{"arm"}},
                          {"playback_contracts", wire::Array{}},
                          {"model_payload", "openpi.v1"}};
        if (kind == wire::Kind::client_hello) {
            body.emplace("robot_id", "robot");
            body.emplace("client_instance_nonce", "nonce");
        } else
            body.emplace("session", wire::session_identity_to_value({"g", "robot", 1}));
        CHECK_NOTHROW(wire::make_message(kind, body));
        for (const auto name : {"legacy", "openpi_request.v1", "openpi_reply.v1", "unknown"}) {
            body["model_payload"] = name;
            CHECK_THROWS_AS(wire::make_message(kind, body), wire::CodecError);
        }
        body.erase("model_payload");
        CHECK_THROWS_AS(wire::make_message(kind, body), wire::CodecError);
    }
}

/// @test Negotiated playback contracts compare in SDK units and retain their roster order.
TEST_CASE("Negotiated playback contracts compare in SDK units and retain their roster order") {
    using namespace gatekeeper::robot_protocol;
    ControlStreamContract arm{"arm", 51, {{"pi05", 50, 7, "guided"}, 30.0}};
    ControlStreamContract hand{"hand", 0, {{"gr00t", 16, 6, std::nullopt}, 20.0}};
    const std::vector expected{arm, hand};
    auto encoded = wire::playback_contracts_to_value(expected);
    auto &rows = std::get<wire::Array>(encoded.data);
    auto &first = std::get<wire::Object>(rows.front().data);
    first["actuation_rate_hz"] = std::uint64_t{30};
    CHECK(wire::playback_contracts_from_value(encoded) == expected);
    first["tick_origin_ns"] = UINT64_MAX;
    CHECK_THROWS(wire::playback_contracts_from_value(encoded));
    first["tick_origin_ns"] = std::uint64_t{51};
    std::ranges::reverse(rows);
    CHECK(wire::playback_contracts_from_value(encoded) != expected);
}

namespace {
/// Build a hello whose roster matches the supplied encoded playback contracts.
wire::Object hello_with_contracts(wire::Value contracts) {
    wire::Array roster;
    for (const auto &item : std::get<wire::Array>(contracts.data))
        roster.emplace_back(std::get<wire::Object>(item.data).at("control_stream_id"));
    return {{"protocol_version", wire::protocol_version}, {"robot_id", "robot"},
            {"client_instance_nonce", "nonce"},           {"control_stream_ids", std::move(roster)},
            {"playback_contracts", std::move(contracts)}, {"model_payload", "openpi.v1"}};
}
} // namespace

/// @test client contracts are optional and round-trip through hello and welcome.
TEST_CASE("client contracts are optional and round-trip through hello and welcome") {
    ControlStreamContract arm{"arm", 51, {{"pi05", 50, 7, std::nullopt}, 30.0}};
    arm.client_contract = {500'000'000, 250'000'000};
    const ControlStreamContract hand{"hand", 0, {{"gr00t", 16, 6, std::nullopt}, 20.0}};
    ControlStreamContract wrist{"wrist", 0, {{"pi05", 50, 7, std::nullopt}, 30.0}};
    wrist.client_contract.max_observation_to_install_ns = 300'000'000;
    const std::vector expected{arm, hand, wrist};
    const auto encoded = wire::playback_contracts_to_value(expected);
    const auto &rows = std::get<wire::Array>(encoded.data);
    const auto &arm_wire = std::get<wire::Object>(rows[0].data);
    const auto &hand_wire = std::get<wire::Object>(rows[1].data);
    const auto &wrist_wire = std::get<wire::Object>(rows[2].data);
    // Protocol 2 retired the playback contract's group limit.
    CHECK_FALSE(arm_wire.contains("max_observation_age_ns"));
    const auto &arm_client = std::get<wire::Object>(arm_wire.at("client_contract").data);
    CHECK(arm_client.at("max_action_age_ns") == wire::Value(std::int64_t{500'000'000}));
    CHECK(arm_client.at("max_observation_to_install_ns") == wire::Value(std::int64_t{250'000'000}));
    // Only declared limits are encoded.
    const auto &wrist_client = std::get<wire::Object>(wrist_wire.at("client_contract").data);
    CHECK(wrist_client.size() == 1);
    CHECK(wrist_client.contains("max_observation_to_install_ns"));
    // No declared limit encodes exactly as an older client: the key is omitted.
    CHECK_FALSE(hand_wire.contains("client_contract"));
    CHECK(wire::playback_contracts_from_value(encoded) == expected);

    const auto hello = wire::make_message(wire::Kind::client_hello, hello_with_contracts(encoded));
    const auto bytes = wire::encode_message(hello);
    const auto decoded = wire::decode_message(bytes);
    CHECK(wire::encode_message(decoded) == bytes);
    CHECK(wire::playback_contracts_from_value(decoded.body.at("playback_contracts")) == expected);

    wire::Object welcome{{"protocol_version", wire::protocol_version},
                         {"session", wire::session_identity_to_value({"g", "robot", 1})},
                         {"control_stream_ids", wire::Array{"arm", "hand", "wrist"}},
                         {"playback_contracts", encoded},
                         {"model_payload", "openpi.v1"}};
    const auto welcome_message = wire::make_message(wire::Kind::server_welcome, welcome);
    const auto welcome_bytes = wire::encode_message(welcome_message);
    const auto welcome_decoded = wire::decode_message(welcome_bytes);
    CHECK(wire::encode_message(welcome_decoded) == welcome_bytes);
    CHECK(wire::playback_contracts_from_value(welcome_decoded.body.at("playback_contracts")) ==
          expected);
}

/// @test invalid client contract values are rejected with typed reasons naming the field.
TEST_CASE("invalid client contract values are rejected with typed reasons naming the field") {
    const ControlStreamContract arm{"arm", 0, {{"pi05", 50, 7, std::nullopt}, 30.0}};
    const auto rejection = [&](const wire::Value &client) {
        auto contracts = wire::playback_contracts_to_value({arm});
        std::get<wire::Object>(std::get<wire::Array>(contracts.data)[0].data)["client_contract"] =
            client;
        try {
            (void)wire::make_message(wire::Kind::client_hello, hello_with_contracts(contracts));
        } catch (const wire::CodecError &error) {
            return std::pair{error.reason(), error.detail()};
        }
        FAIL("client contract was accepted");
        return std::pair{std::string{}, std::string{}};
    };
    const std::string path = "playback_contract.client_contract";
    for (const std::string member : {"max_action_age_ns", "max_observation_to_install_ns"}) {
        CAPTURE(member);
        const auto field = path + "." + member;
        const auto zero = rejection(wire::Object{{member, std::uint64_t{0}}});
        CHECK(zero.first == "invalid_playback_contracts");
        CHECK(zero.second.starts_with(field));
        const auto negative = rejection(wire::Object{{member, std::int64_t{-1}}});
        CHECK(negative.first == "invalid_integer");
        CHECK(negative.second == field);
        const auto overflow =
            rejection(wire::Object{{member, std::numeric_limits<std::uint64_t>::max()}});
        CHECK(overflow.first == "invalid_integer");
        CHECK(overflow.second == field);
        const auto fractional = rejection(wire::Object{{member, 1.5}});
        CHECK(fractional.first == "invalid_integer");
        // One hour is the largest limit. A larger int64 value is refused by name.
        const auto over_limit = rejection(
            wire::Object{{member, static_cast<std::uint64_t>(max_client_contract_limit_ns) + 1}});
        CHECK(over_limit.first == "invalid_playback_contracts");
        CHECK(over_limit.second.starts_with(field));
    }
    // Omission is the only encoding of "not declared"; empty and null are rejected.
    const auto empty = rejection(wire::Object{});
    CHECK(empty.first == "invalid_playback_contracts");
    CHECK(empty.second.starts_with(path));
    CHECK_FALSE(rejection(wire::Value{}).first.empty());
    const auto unknown = rejection(
        wire::Object{{"max_action_age_ns", std::uint64_t{1}}, {"latency_ns", std::uint64_t{1}}});
    CHECK(unknown.first == "unknown_field");
    CHECK(unknown.second == "playback_contract.client_contract.latency_ns");
}

/// @test client limits up to one hour are valid, and the retired group limit is rejected.
TEST_CASE("client limits up to one hour are valid, and the retired group limit is rejected") {
    ControlStreamContract contract{"arm", 0, {{"pi05", 50, 7, std::nullopt}, 30.0}};
    // Stricter, equal and looser client limits are all valid and encodable, up to the
    // one-hour maximum.
    for (const std::int64_t age : {std::int64_t{500'000'000}, std::int64_t{2'000'000'000},
                                   std::int64_t{2'000'000'001}, max_client_contract_limit_ns}) {
        contract.client_contract.max_action_age_ns = age;
        CHECK_NOTHROW(contract.validate());
        CHECK_NOTHROW(wire::playback_contract_to_value(contract));
        CHECK_NOTHROW(gatekeeper::robot_client::validate_stream_contract(contract));
    }
    contract.client_contract.max_action_age_ns = 500'000'000;
    auto encoded = wire::playback_contracts_to_value({contract});
    std::get<wire::Object>(std::get<wire::Array>(encoded.data)[0].data)["client_contract"] =
        wire::Object{{"max_action_age_ns", std::uint64_t{3'000'000'000}}};
    CHECK_NOTHROW(wire::make_message(wire::Kind::client_hello, hello_with_contracts(encoded)));

    // Zero, negative and over-limit values are invalid. The largest int64 is the value
    // that once overflowed the server's capture-plus-limit sum.
    const auto invalid_limits = {std::int64_t{0}, std::int64_t{-1},
                                 max_client_contract_limit_ns + 1,
                                 std::numeric_limits<std::int64_t>::max()};
    for (const std::int64_t invalid : invalid_limits) {
        contract.client_contract.max_action_age_ns = invalid;
        CHECK_THROWS_AS(contract.validate(), std::invalid_argument);
    }
    contract.client_contract.max_action_age_ns.reset();
    for (const std::int64_t invalid : invalid_limits) {
        contract.client_contract.max_observation_to_install_ns = invalid;
        CHECK_THROWS_AS(contract.validate(), std::invalid_argument);
    }
    contract.client_contract.max_observation_to_install_ns.reset();

    // A protocol 1 hello still carrying the group limit is rejected by name.
    contract.client_contract.max_action_age_ns = 3'000'000'000;
    CHECK_NOTHROW(contract.validate());
    auto retired = wire::playback_contracts_to_value({contract});
    std::get<wire::Object>(std::get<wire::Array>(retired.data)[0].data)["max_observation_age_ns"] =
        std::uint64_t{2'000'000'000};
    try {
        (void)wire::make_message(wire::Kind::client_hello, hello_with_contracts(retired));
        FAIL("retired group limit was accepted");
    } catch (const wire::CodecError &error) {
        CHECK(error.reason() == "unknown_field");
        CHECK(error.detail() == "playback_contract.max_observation_age_ns");
    }
}

/// @test the merge and stricter-limit helpers follow the documented precedence.
TEST_CASE("client contract merge and stricter-limit helpers follow precedence") {
    const ClientContract base{2'000'000'000, 300'000'000};
    CHECK(ClientContract{}.merged_over(base) == base);
    CHECK(ClientContract{5'000'000'000, std::nullopt}.merged_over(base) ==
          ClientContract{5'000'000'000, 300'000'000});
    CHECK(ClientContract{std::nullopt, 100'000'000}.merged_over(base) ==
          ClientContract{2'000'000'000, 100'000'000});
    CHECK(base.source_age_limit_ns() == 300'000'000);
    CHECK(ClientContract{100'000'000, 300'000'000}.source_age_limit_ns() == 100'000'000);
    CHECK(ClientContract{std::nullopt, 300'000'000}.source_age_limit_ns() == 300'000'000);
    CHECK_FALSE(ClientContract{}.source_age_limit_ns().has_value());
}

/// @test A guided handshake accepts a different optional model width while retaining legacy keys.
TEST_CASE("playback contracts optionally negotiate guided model action width") {
    using namespace gatekeeper::robot_protocol;
    ControlStreamContract arm{"arm", 0, {{"mobile", 50, 21, "guided", 32}, 30.0}};
    auto encoded = wire::playback_contracts_to_value({arm});
    CHECK(wire::playback_contracts_from_value(encoded) == std::vector{arm});
    auto &row = std::get<wire::Object>(std::get<wire::Array>(encoded.data).front().data);
    const auto hello = [&] {
        return wire::make_message(wire::Kind::client_hello,
                                  {{"protocol_version", wire::protocol_version},
                                   {"robot_id", "robot"},
                                   {"client_instance_nonce", "test"},
                                   {"model_payload", "openpi.v1"},
                                   {"control_stream_ids", wire::Array{"arm"}},
                                   {"playback_contracts", encoded}});
    };
    CHECK_NOTHROW(hello());
    row["model_action_dim"] = std::uint64_t{0};
    CHECK_THROWS_AS(hello(), wire::CodecError);
    auto narrow = arm;
    narrow.playback.model.model_action_dim = 20;
    row["model_action_dim"] = std::uint64_t{20};
    CHECK_NOTHROW(narrow.validate());
    CHECK_NOTHROW(hello());
    CHECK(wire::playback_contracts_from_value(encoded) == std::vector{narrow});
    row.erase("model_action_dim");
    CHECK_NOTHROW(hello());
    auto legacy = arm;
    legacy.playback.model.model_action_dim.reset();
    CHECK(wire::playback_contracts_from_value(encoded) == std::vector{legacy});
}
