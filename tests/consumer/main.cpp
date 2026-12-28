/** @file
 * @brief Client-only installed package smoke consumer.
 */
#include <gatekeeper/host_clock.h>
#include <gatekeeper/robot_client/inference_client.h>
#include <gatekeeper/robot_client/playback_client.h>

#include <chrono>
#include <exception>
#include <iostream>
#include <optional>
#include <utility>

/// Link every client library and construct both clients without a server.
int main() {
    using namespace gatekeeper;
    const robot_protocol::ControlStreamContract stream{
        "arm", 0, {{"pi0.5", 50, 32, std::nullopt}, 30.0}, {1'000'000'000, std::nullopt}};
    robot_client::AlignedActionQueue playback(stream);
    robot_client::PlaybackClientConfig config;
    config.connection.url = "ws://127.0.0.1:1/";
    config.connection.authorization = "client-consumer-test-token";
    config.connection.robot_id = "robot";
    config.connection.streams = {stream};
    config.connection.action_decoder = [](const auto &, const auto &model) {
        return robot_protocol::ModelActions(
            static_cast<std::size_t>(model.action_horizon),
            robot_protocol::ActionVector(static_cast<std::size_t>(model.action_dim), 0.0));
    };
    config.connection.clock_policy = {3, 1'000'000'000, 100'000'000, 30'000'000'000, 0};
    config.connection.client_instance_nonce = "client-consumer";
    robot_client::PlaybackClient client(std::move(config));
    // Exercise the private OpenPI payload library without opening sockets.
    try {
        (void)robot_client::PreparedObservation::from_openpi({}, host_monotonic_ns());
        return 1;
    } catch (const std::exception &) {
    }
    if (!client.close(std::chrono::milliseconds(1000)))
        return 2;
    robot_client::ConnectionConfig inference;
    inference.url = "ws://127.0.0.1:1/";
    inference.authorization = "client-consumer-test-token";
    inference.robot_id = "robot";
    inference.streams = {stream};
    inference.action_decoder = [](const auto &, const auto &) {
        return robot_protocol::ModelActions{};
    };
    inference.clock_policy = {3, 1'000'000'000, 100'000'000, 30'000'000'000, 0};
    robot_client::InferenceClient requests(std::move(inference));
    if (!requests.close(std::chrono::milliseconds(1000)))
        return 2;
    std::cout << playback.feedback_snapshot(0).coverage.queued_usable_action_count << '\n';
}
