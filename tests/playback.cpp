/** @file
 * @brief Aligned robot action suffix installation, freshness, pull semantics and negotiated
 * feedback.
 */
#include "gatekeeper/robot_client/playback.h"
#include "gatekeeper/robot_client/playback_client.h"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <stdexcept>

using namespace gatekeeper::robot_client;
using namespace gatekeeper::robot_protocol;

namespace {

/// Create a 10 Hz playback contract with optional freshness and guided-RTC constraints.
ControlStreamContract contract(std::optional<std::int64_t> max_age = std::nullopt,
                               bool guided = false) {
    return {
        "arm",
        0,
        {ModelContract{"pi05", 8, 2, guided ? std::optional<std::string>{"guided"} : std::nullopt},
         10.0},
        ClientContract{max_age, std::nullopt}};
}

/// Construct a deterministic action chunk with an optional distinct model-space suffix.
PlaybackActions chunk(double first, std::optional<double> model_first = std::nullopt) {
    PlaybackActions result;
    result.actions = {{first, first + 1}, {first + 2, first + 3}, {first + 4, first + 5}};
    if (model_first) {
        result.model_actions = ModelActions{{*model_first, *model_first + 1},
                                            {*model_first + 2, *model_first + 3},
                                            {*model_first + 4, *model_first + 5}};
        result.rtc = RTCResponseMetadata{};
    }
    return result;
}

/// Generate ordered action rows whose first values identify their aligned source positions.
PlaybackActions consecutive_actions(double first, int row_count) {
    PlaybackActions result;
    for (int index = 0; index < row_count; ++index) {
        const double value = first + 2 * index;
        result.actions.push_back({value, value + 1});
    }
    return result;
}

} // namespace

/// @test aligned playback installs and pulls the action assigned to a tick.
TEST_CASE("aligned playback installs and pulls the action assigned to a tick") {
    AlignedActionQueue queue(contract());
    auto installed = queue.install(chunk(1), "r1", "s1", 100'000'000, 150'000'000);
    REQUIRE(installed.enqueue.accepted_actions == 3);
    REQUIRE(installed.enqueue.enqueued_ns == 150'000'000);
    REQUIRE(installed.feedback.coverage.active_chunk->first_tick_sequence == 2);
    REQUIRE(installed.feedback.coverage.active_chunk->next_index == 0);
    REQUIRE(installed.feedback.coverage.runway_ticks == 0);
    REQUIRE(installed.feedback.coverage.queued_usable_action_count == 3);

    const auto pull = queue.pull(2, 200'000'000, 200'000'000);
    REQUIRE(pull.status == ActionPull::Status::available);
    REQUIRE(pull.action == ActionVector{1, 2});
    REQUIRE(pull.action_index == 0);
    REQUIRE(pull.request_id == "r1");
    REQUIRE(pull.queue_depth_after == 2);
    REQUIRE(pull.queue_transition_sequence == 2);
    REQUIRE(pull.queue_depth_before == 3);
}

/// @test aligned playback treats application-decoded rows generically.
TEST_CASE("aligned playback treats application-decoded rows generically") {
    ControlStreamContract contract{
        "arm", 0, {ModelContract{"arbitrary-policy", 40, 17, std::nullopt}, 10.0}};
    PlaybackActions actions;
    actions.actions = {ActionVector(17, 2.0), ActionVector(17, 3.0)};

    AlignedActionQueue queue(contract);
    REQUIRE(queue.install(actions, "r1", "s1", 0, 0).enqueue.accepted_actions == 2);
    const auto pulled = queue.pull(1, 100'000'000, 100'000'000);
    REQUIRE(pulled.status == ActionPull::Status::available);
    REQUIRE(pulled.action.has_value());
    CHECK(*pulled.action == ActionVector(17, 2.0));
}

/// @test aligned replacement preserves the original signed schedule anchor.
TEST_CASE("aligned replacement preserves the original signed schedule anchor") {
    AlignedActionQueue queue(contract());
    const auto installed = queue.install(chunk(1), "r1", "s1", 50'000'000, 250'000'000);
    REQUIRE(installed.enqueue.accepted_actions == 2);
    REQUIRE(installed.feedback.coverage.active_chunk->first_tick_sequence == 1);
    REQUIRE(installed.feedback.coverage.active_chunk->next_index == 1);
    REQUIRE(installed.feedback.coverage.active_chunk->action_count == 3);
    REQUIRE(installed.feedback.coverage.queued_usable_action_count == 2);
    REQUIRE(installed.feedback.coverage.next_tick_sequence == 0);
    REQUIRE(installed.feedback.coverage.next_tick_ns == 0);
}

/// @test a chunk observed before the tick origin keeps its action index at tick zero.
TEST_CASE("a chunk observed before the tick origin keeps its action index at tick zero") {
    const ControlStreamContract stream{
        "arm", 2'000'000'000, {ModelContract{"trace-model", 50, 2, std::nullopt}, 10.0}};
    AlignedActionQueue queue(stream);

    // The chunk is anchored at signed tick -19. Rows before tick zero expire on
    // arrival, but row 19 still belongs to tick zero.
    const auto installed =
        queue.install(consecutive_actions(30, 50), "signed", "signed-source", 0, 0);
    CHECK(installed.enqueue.accepted_actions == 31);
    CHECK(installed.enqueue.enqueued_ns == 0);
    const auto coverage = queue.feedback_snapshot(0).coverage;
    CHECK(coverage == installed.feedback.coverage);
    CHECK(coverage.active_chunk->first_tick_sequence == -19);
    CHECK(coverage.active_chunk->next_index == 19);
    CHECK(coverage.current_last_covered_sequence == 30);
    CHECK(coverage.next_tick_sequence == 0);
    CHECK(coverage.next_tick_ns == stream.tick_origin_ns);
    CHECK(coverage.runway_ticks == 31);

    const auto pulled = queue.pull(0, stream.tick_origin_ns, stream.tick_origin_ns);
    REQUIRE(pulled.status == ActionPull::Status::available);
    CHECK(pulled.action_index == 19);
    CHECK(pulled.action == ActionVector{68, 69});
    CHECK(pulled.elapsed_actions == 0);
    CHECK(pulled.queue_depth_after == 30);
    const auto after = queue.feedback_snapshot(stream.tick_origin_ns).coverage;
    CHECK(after.active_chunk->first_tick_sequence == -19);
    CHECK(after.active_chunk->next_index == 20);
    CHECK(after.next_tick_ns == 2'100'000'000);
    CHECK(after.runway_ticks == 30);
    CHECK(pulled.queue_depth_before == 31);
}

/// @test replacement, skip and stale arrival retain the same playback cursor.
TEST_CASE("replacement, skip and stale arrival retain the same playback cursor") {
    AlignedActionQueue queue(contract(1'000'000'000));
    REQUIRE(queue.install(consecutive_actions(1, 6), "r1", "s1", 0, 0).enqueue.accepted_actions ==
            6);
    REQUIRE(queue.pull(1, 100'000'000, 100'000'000).action == ActionVector{1, 2});

    const auto installed =
        queue.install(consecutive_actions(10, 6), "r2", "s2", 150'000'000, 250'000'000);
    CHECK(installed.enqueue.accepted_actions == 6);
    CHECK(installed.feedback.coverage.active_chunk->first_tick_sequence == 2);
    CHECK(installed.feedback.coverage.runway_ticks == 6);
    CHECK(installed.enqueue.accepted_actions == 6);

    const auto late = queue.pull(2, 300'000'000, 200'000'000);
    CHECK(late.action == ActionVector{10, 11});
    CHECK(late.queue_transition_sequence == 4);
    const auto skipped = queue.skip_tick(3, 300'000'000);
    CHECK(skipped.status == ActionPull::Status::skipped);
    CHECK(skipped.elapsed_actions == 1);
    CHECK(skipped.elapsed_request_id == "r2");
    CHECK(skipped.queue_transition_sequence == 5);
    const auto pulled = queue.pull(5, 500'000'000, 500'000'000);
    CHECK(pulled.action_index == 3);
    CHECK(pulled.action == ActionVector{16, 17});
    CHECK(pulled.elapsed_actions == 1);
    CHECK(pulled.elapsed_request_id == "r2");
    CHECK(pulled.queue_transition_sequence == 6);

    const auto rejected =
        queue.install(consecutive_actions(20, 6), "stale", "s0", 150'000'000, 550'000'000);
    CHECK(rejected.enqueue.accepted_actions == 0);
    const auto coverage = queue.feedback_snapshot(550'000'000).coverage;
    CHECK(coverage == rejected.feedback.coverage);
    CHECK(coverage.last_chunk_reason == "older_observation");
    CHECK(coverage.last_completed_request_id == "r2");
    CHECK(coverage.active_chunk->request_id == "r2");
    CHECK(coverage.active_chunk->next_index == 4);
    CHECK(coverage.last_attempted_sequence == 5);
    CHECK(coverage.next_tick_sequence == 6);
    CHECK(coverage.queued_usable_action_count == 2);
    CHECK(pulled.queue_depth_before == 4);
}

/// @test skip and a late pull account for elapsed and unattempted ticks separately.
TEST_CASE("skip and a late pull account for elapsed and unattempted ticks separately") {
    AlignedActionQueue queue(contract());
    (void)queue.install(chunk(1), "r1", "s1", 100'000'000, 100'000'000);
    const auto skipped = queue.skip_tick(2, 200'000'000);
    REQUIRE(skipped.status == ActionPull::Status::skipped);
    REQUIRE(skipped.elapsed_actions == 1);
    REQUIRE(skipped.elapsed_request_id == "r1");
    REQUIRE(skipped.queue_depth_after == 2);

    const auto late = queue.pull(4, 450'000'000, 400'000'000);
    REQUIRE(late.status == ActionPull::Status::available);
    REQUIRE(late.action_index == 2);
    REQUIRE(late.elapsed_actions == 1);
    REQUIRE(late.queue_depth_after == 0);
    REQUIRE(late.elapsed_actions == 1);
}

/// @test older chunks are rejected and newer chunks replace only the future.
TEST_CASE("older chunks are rejected and newer chunks replace only the future") {
    AlignedActionQueue queue(contract());
    (void)queue.install(chunk(1), "r1", "s1", 100'000'000, 100'000'000);
    const auto older = queue.install(chunk(10), "r0", "s0", 100'000'000, 150'000'000);
    REQUIRE(older.enqueue.accepted_actions == 0);
    REQUIRE(older.feedback.coverage.last_chunk_reason == "older_observation");
    REQUIRE(older.feedback.coverage.last_chunk_request_id == "r0");
    REQUIRE(older.feedback.coverage.last_chunk_completion_ns == 150'000'000);
    REQUIRE(older.feedback.coverage.last_completed_request_id == "r1");
    REQUIRE(older.feedback.coverage.last_completed_enqueue_ns == 100'000'000);
    REQUIRE(older.feedback.coverage.active_chunk->request_id == "r1");

    const auto newer = queue.install(chunk(20), "r2", "s2", 200'000'000, 200'000'000);
    REQUIRE(newer.enqueue.accepted_actions == 3);
    REQUIRE(newer.feedback.coverage.active_chunk->request_id == "r2");
    REQUIRE(newer.feedback.coverage.last_chunk_reason == std::nullopt);
}

/// @test freshness expires stale suffix atomically and keeps it out of coverage.
TEST_CASE("freshness expires stale suffix atomically and keeps it out of coverage") {
    AlignedActionQueue queue(contract(250'000'000));
    auto installed = queue.install(chunk(1), "r1", "s1", 100'000'000, 100'000'000);
    REQUIRE(installed.feedback.coverage.active_chunk->action_count == 2);
    REQUIRE(installed.feedback.coverage.queued_usable_action_count == 2);

    const auto expired = queue.pull(4, 500'000'000, 400'000'000);
    REQUIRE(expired.status == ActionPull::Status::unavailable);
    REQUIRE(expired.queue_depth_after == 0);
    // All three rows are discarded: ticks 2 and 3 passed unpulled, and the row for
    // tick 4 is dropped for freshness, so it is also the one stale row.
    REQUIRE(expired.elapsed_actions == 3);
    REQUIRE(expired.stale_actions == 1);
    REQUIRE(expired.elapsed_request_id == "r1");
    REQUIRE(queue.feedback_snapshot(500'000'000).coverage.active_chunk == std::nullopt);
    CHECK(queue.contract_counters() == ContractCounters{1, 1, 0});
}

/// @test elapsed and skipped ticks never count as freshness drops.
TEST_CASE("elapsed and skipped ticks never count as freshness drops") {
    AlignedActionQueue queue(contract(900'000'000));
    (void)queue.install(chunk(1), "r1", "s1", 100'000'000, 100'000'000);
    const auto skipped = queue.skip_tick(2, 200'000'000);
    CHECK(skipped.elapsed_actions == 1);
    CHECK(skipped.stale_actions == 0);
    const auto late = queue.pull(4, 450'000'000, 400'000'000);
    CHECK(late.status == ActionPull::Status::available);
    CHECK(late.elapsed_actions == 1);
    CHECK(late.stale_actions == 0);
    CHECK(queue.contract_counters() == ContractCounters{});
}

/// @test a chunk's echoed limits override the stream's, and late chunks are rejected.
TEST_CASE("a chunk's echoed limits override the stream's, and late chunks are rejected") {
    AlignedActionQueue queue(contract(250'000'000));
    // The request's override loosens freshness, so the row at tick 4 is still fresh.
    const ClientContract loose{1'000'000'000, std::nullopt};
    REQUIRE(queue
                .install(chunk(1), "r1", "s1", 100'000'000, 100'000'000, std::nullopt, std::nullopt,
                         0, 0, loose)
                .enqueue.accepted_actions == 3);
    CHECK(queue.pull(4, 450'000'000, 400'000'000).status == ActionPull::Status::available);

    // A timing limit rejects a chunk that arrives too long after its capture.
    const ClientContract timed{std::nullopt, 50'000'000};
    const auto late = queue.install(chunk(5), "r2", "s2", 500'000'000, 560'000'000, std::nullopt,
                                    std::nullopt, 0, 0, timed);
    CHECK(late.enqueue.accepted_actions == 0);
    CHECK(late.feedback.coverage.last_chunk_reason == "timing_contract_exceeded");
    const auto in_time = queue.install(chunk(5), "r3", "s3", 600'000'000, 640'000'000, std::nullopt,
                                       std::nullopt, 0, 0, timed);
    CHECK(in_time.enqueue.accepted_actions > 0);
    CHECK(queue.contract_counters() == ContractCounters{0, 0, 1});
}

/// @test a chunk too old to play any row is rejected at installation and replaces nothing.
TEST_CASE("chunks that will be stale before they can play are rejected at installation") {
    // Ticks fall every 100 ms. Each source is captured at 300 ms.
    const auto install = [](AlignedActionQueue &queue, std::int64_t now_ns, std::int64_t age_ns) {
        return queue.install(consecutive_actions(1, 8), "new", "new-source", 300'000'000, now_ns,
                             std::nullopt, std::nullopt, 0, 0,
                             ClientContract{age_ns, std::nullopt});
    };
    const std::optional<std::string> stale{"freshness_contract_exceeded"};

    SECTION("a stale arrival is not installed, and its limit stops the older active chunk") {
        AlignedActionQueue queue(contract());
        REQUIRE(
            queue.install(consecutive_actions(1, 8), "old", "old-source", 100'000'000, 100'000'000)
                .enqueue.accepted_actions == 8);
        REQUIRE(queue.pull(6, 600'000'000).status == ActionPull::Status::available);
        const auto rejected = install(queue, 710'000'000, 300'000'000);
        CHECK(rejected.enqueue.accepted_actions == 0);
        CHECK_FALSE(rejected.enqueue.enqueued_ns.has_value());
        CHECK(rejected.feedback.coverage.last_chunk_reason == stale);
        // The active chunk had no limit of its own, and its source is older still.
        CHECK_FALSE(rejected.feedback.coverage.active_chunk.has_value());
        const auto pull = queue.pull(8, 800'000'000);
        CHECK(pull.status == ActionPull::Status::unavailable);
        CHECK(pull.elapsed_request_id == "old");
        CHECK(pull.stale_actions > 0);
        CHECK(queue.contract_counters() ==
              ContractCounters{2, static_cast<std::uint64_t>(pull.stale_actions), 0});
    }
    SECTION("a chunk still fresh on arrival but not at its first tick is rejected") {
        AlignedActionQueue queue(contract());
        // Tick 6 was already consumed, so tick 7 at 700 ms is the first this chunk could play.
        (void)queue.skip_tick(6, 600'000'000);
        CHECK(install(queue, 650'000'000, 399'999'999).feedback.coverage.last_chunk_reason ==
              stale);
    }
    SECTION("a chunk exactly at its limit on its first tick installs and plays") {
        AlignedActionQueue queue(contract());
        (void)queue.skip_tick(6, 600'000'000);
        CHECK(install(queue, 650'000'000, 400'000'000).enqueue.accepted_actions > 0);
        CHECK(queue.pull(7, 700'000'000).status == ActionPull::Status::available);
        CHECK(queue.contract_counters() == ContractCounters{});
    }
    SECTION("a chunk past its limit is rejected even while a fresh-dated tick is due") {
        AlignedActionQueue queue(contract());
        // Tick 6 is due and dated 300 ms after capture, but it would be pulled at 350 ms.
        CHECK(install(queue, 650'000'000, 320'000'000).feedback.coverage.last_chunk_reason ==
              stale);
    }
    SECTION("the timing limit is reported when both limits are broken") {
        AlignedActionQueue queue(contract());
        const auto rejected = queue.install(consecutive_actions(1, 8), "new", "new-source",
                                            300'000'000, 710'000'000, std::nullopt, std::nullopt, 0,
                                            0, ClientContract{300'000'000, 300'000'000});
        CHECK(rejected.feedback.coverage.last_chunk_reason == "timing_contract_exceeded");
        CHECK(queue.contract_counters() == ContractCounters{0, 0, 1});
    }
}

/// @test the playback client snapshot reports counters for every configured stream.
TEST_CASE("the playback client snapshot reports counters for every configured stream") {
    auto arm = contract(1'000'000'000);
    arm.client_contract.max_action_age_ns = 500'000'000;
    auto hand = contract();
    hand.control_stream_id = "hand";
    PlaybackClientConfig config;
    config.connection.url = "ws://127.0.0.1:1/";
    config.connection.authorization = "playback-test-token";
    config.connection.robot_id = "robot";
    config.connection.streams = {arm, hand};
    config.connection.action_decoder = [](const auto &, const auto &) { return ModelActions{}; };
    config.connection.clock_policy = {3, 1'000'000'000, 100'000'000, 30'000'000'000, 0};
    PlaybackClient client(config);
    const auto snapshot = client.snapshot();
    REQUIRE(snapshot.contracts.size() == 2);
    CHECK(snapshot.contracts.at("arm") == ContractCounters{});
    CHECK(snapshot.contracts.at("hand") == ContractCounters{});
    CHECK(snapshot.pulls.at("arm") == PullCounters{});
    CHECK(snapshot.pulls.at("hand") == PullCounters{});
    CHECK(client.close(std::chrono::seconds(1)));

    // A client limit looser than the group's is also accepted at construction.
    config.connection.streams.front().client_contract.max_action_age_ns = 1'000'000'001;
    PlaybackClient loose(config);
    CHECK(loose.close(std::chrono::seconds(1)));
}

/// @test a rejected newer request tightens, and never loosens, the active chunk's freshness.
TEST_CASE("a rejected chunk's tighter freshness limit applies to the active chunk") {
    AlignedActionQueue queue(contract(500'000'000));
    REQUIRE(queue.install(consecutive_actions(1, 8), "old", "old-source", 100'000'000, 100'000'000)
                .enqueue.accepted_actions == 8);
    // Every arrival here breaks its own 10 ms timing limit, so none is installed.
    const auto reject = [&](std::int64_t source_ns, std::optional<std::int64_t> age_ns) {
        return queue.install(consecutive_actions(1, 8), "new", "new-source", source_ns, 250'000'000,
                             std::nullopt, std::nullopt, 0, 0, ClientContract{age_ns, 10'000'000});
    };

    SECTION("a tighter limit lets fresh rows play and drops the rest") {
        CHECK(reject(200'000'000, 300'000'000).feedback.coverage.last_chunk_reason ==
              std::optional<std::string>{"timing_contract_exceeded"});
        CHECK(queue.pull(4, 400'000'000).status == ActionPull::Status::available);
        const auto stale = queue.pull(5, 500'000'000);
        CHECK(stale.status == ActionPull::Status::unavailable);
        CHECK(stale.stale_actions > 0);
    }
    SECTION("a looser limit or none leaves the active chunk's own limit in force") {
        (void)reject(200'000'000, 5'000'000'000);
        (void)reject(210'000'000, std::nullopt);
        CHECK(queue.pull(6, 600'000'000).status == ActionPull::Status::available);
        CHECK(queue.pull(7, 700'000'000).stale_actions > 0);
    }
    SECTION("an answer to an older observation does not change the active chunk") {
        CHECK(reject(50'000'000, 300'000'000).feedback.coverage.last_chunk_reason ==
              std::optional<std::string>{"older_observation"});
        CHECK(queue.pull(6, 600'000'000).status == ActionPull::Status::available);
    }
}

/// @test guided RTC suffix and report share the installed queue cursor.
TEST_CASE("guided RTC suffix and report share the installed queue cursor") {
    AlignedActionQueue queue(contract(std::nullopt, true));
    const RequestIdentity request{"generation", "r1"};
    const DeliveryIdentity delivery{3, "arm", 7};
    const auto installed =
        queue.install(chunk(1, 101), "r1", "s1", 100'000'000, 100'000'000, request, delivery, 4, 2);
    REQUIRE(installed.feedback.rtc_report->model_actions.size() == 3);
    REQUIRE(installed.feedback.rtc_report->reported_next_index == 0);
    REQUIRE(installed.feedback.rtc_report->feedback_revision == 4);

    (void)queue.pull(2, 200'000'000, 200'000'000);
    const auto feedback = queue.feedback_snapshot(210'000'000, 5, 2);
    REQUIRE(feedback.rtc_report->model_actions.size() == 2);
    REQUIRE(feedback.rtc_report->model_actions.front() == ActionVector{103, 104});
    REQUIRE(feedback.rtc_report->reported_next_index == 1);
    REQUIRE(feedback.rtc_report->model_actions.size() == 2);
}

/// @test A freshness limit trims the guided report exactly as it trims coverage.
TEST_CASE("guided RTC report covers only the rows coverage reports as fresh") {
    AlignedActionQueue queue(contract(std::nullopt, true));
    const auto matches = [](const PlaybackFeedbackSnapshot &feedback) {
        REQUIRE(feedback.rtc_report.has_value());
        CHECK_NOTHROW(
            validate_rtc_report_matches_coverage(*feedback.rtc_report, feedback.coverage));
        return feedback.rtc_report->model_actions.size();
    };
    // Rows play at ticks 2, 3 and 4. The limit passes at 350 ms, before tick 4.
    const auto installed = queue.install(
        chunk(1, 101), "r1", "s1", 100'000'000, 100'000'000, RequestIdentity{"generation", "r1"},
        DeliveryIdentity{3, "arm", 7}, 4, 2, ClientContract{250'000'000, std::nullopt});
    CHECK(matches(installed.feedback) == 2);

    // A refused newer request tightens the limit until no row of the active chunk is fresh.
    REQUIRE(queue.pull(2, 200'000'000).status == ActionPull::Status::available);
    const auto refused = queue.install(
        chunk(1, 101), "r2", "s2", 110'000'000, 210'000'000, RequestIdentity{"generation", "r2"},
        DeliveryIdentity{3, "arm", 8}, 5, 2, ClientContract{50'000'000, std::nullopt});
    CHECK(refused.enqueue.accepted_actions == 0);
    CHECK_FALSE(refused.feedback.coverage.active_chunk.has_value());
    CHECK(matches(refused.feedback) == 0);
}

/// @test The playback queue validates both contracted row widths independently.
TEST_CASE("guided model action rows use the optional model-space width") {
    auto configured = contract(std::nullopt, true);
    configured.playback.model.model_action_dim = 3;
    AlignedActionQueue queue(configured);
    PlaybackActions actions;
    actions.actions = {{1, 2}, {3, 4}};
    actions.model_actions = ModelActions{{5, 6, 7}, {8, 9, 10}};
    actions.rtc = RTCResponseMetadata{};
    const auto installed =
        queue.install(std::move(actions), "r1", "s1", 100'000'000, 100'000'000,
                      RequestIdentity{"g", "r1"}, DeliveryIdentity{1, "arm", 1}, 1, 1);
    REQUIRE(installed.feedback.rtc_report->model_actions.front().size() == 3);
}

/// @test contracted queue rejects early or out-of-order tick without advancing.
TEST_CASE("contracted queue rejects early or out-of-order tick without advancing") {
    AlignedActionQueue queue(contract());
    REQUIRE_THROWS_AS(queue.pull(1, 99'999'999, 100'000'000), std::invalid_argument);
    (void)queue.skip_tick(0, 100'000'000);
    REQUIRE_THROWS_AS(queue.skip_tick(0, 100'000'000), std::invalid_argument);
    REQUIRE(queue.feedback_snapshot(100'000'000).coverage.last_attempted_sequence == 0);
}
