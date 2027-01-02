// Copyright 2026 Sudarshan Sridhar
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gmock/gmock.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <thread>
#include <utility>

#include "rclcpp/generic_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosbag2_transport/player_service_client.hpp"
#include "test_msgs/srv/basic_types.hpp"

using namespace std::chrono_literals;
using rosbag2_transport::PlayerServiceClientManager;

namespace
{
rclcpp::GenericClient::FutureAndRequestId make_future_and_request_id(
  std::promise<rclcpp::GenericClient::SharedResponse> & promise, int64_t request_id)
{
  return rclcpp::GenericClient::FutureAndRequestId(promise.get_future(), request_id);
}

// Runs the call on a detached thread so a deadlock makes the test fail instead of hanging.
// The detached thread owns the manager, so nothing it uses is destroyed while it is blocked.
bool run_with_timeout(
  std::shared_ptr<PlayerServiceClientManager> manager,
  std::function<bool(PlayerServiceClientManager &)> call,
  bool & result)
{
  auto done = std::make_shared<std::promise<bool>>();
  auto done_future = done->get_future();
  std::thread(
    [manager, call = std::move(call), done]() {
      done->set_value(call(*manager));
    }).detach();
  if (done_future.wait_for(5s) != std::future_status::ready) {
    return false;
  }
  result = done_future.get();
  return true;
}
}  // namespace

TEST(TestPlayerServiceClientManager, queue_is_full_with_pending_request_does_not_deadlock)
{
  auto manager = std::make_shared<PlayerServiceClientManager>(30s, 1);
  auto pending_promise = std::make_shared<std::promise<rclcpp::GenericClient::SharedResponse>>();
  ASSERT_TRUE(
    manager->register_request_future(make_future_and_request_id(*pending_promise, 1), {}));

  // The queue is at its limit, so this goes through the cleanup path.
  bool is_full = false;
  ASSERT_TRUE(
    run_with_timeout(
      manager, [](PlayerServiceClientManager & m) {return m.request_future_queue_is_full();},
      is_full)) << "request_future_queue_is_full() did not return (deadlock)";
  EXPECT_TRUE(is_full);
}

TEST(TestPlayerServiceClientManager, register_when_queue_is_full_drops_completed_request)
{
  auto manager = std::make_shared<PlayerServiceClientManager>(30s, 1);
  auto completed_promise = std::make_shared<std::promise<rclcpp::GenericClient::SharedResponse>>();
  ASSERT_TRUE(
    manager->register_request_future(make_future_and_request_id(*completed_promise, 1), {}));
  completed_promise->set_value(nullptr);

  // The completed request is removed, so there is room for the new one.
  auto new_promise = std::make_shared<std::promise<rclcpp::GenericClient::SharedResponse>>();
  auto new_future_and_request_id = std::make_shared<rclcpp::GenericClient::FutureAndRequestId>(
    make_future_and_request_id(*new_promise, 2));
  bool registered = false;
  ASSERT_TRUE(
    run_with_timeout(
      manager, [new_future_and_request_id](PlayerServiceClientManager & m) {
        return m.register_request_future(std::move(*new_future_and_request_id), {});
      },
      registered)) << "register_request_future() did not return (deadlock)";
  EXPECT_TRUE(registered);
}

TEST(TestPlayerServiceClientManager, queue_cleanup_drops_every_timed_out_request)
{
  // With a zero timeout, every request registered before the cleanup has timed out.
  auto manager = std::make_shared<PlayerServiceClientManager>(0s, 2);
  std::promise<rclcpp::GenericClient::SharedResponse> older_promise;
  std::promise<rclcpp::GenericClient::SharedResponse> newer_promise;
  ASSERT_TRUE(
    manager->register_request_future(make_future_and_request_id(older_promise, 1), {}));
  std::this_thread::sleep_for(2ms);
  ASSERT_TRUE(
    manager->register_request_future(make_future_and_request_id(newer_promise, 2), {}));
  std::this_thread::sleep_for(2ms);

  // The queue is at its limit, so this runs the cleanup and drops both pending requests.
  EXPECT_FALSE(manager->request_future_queue_is_full());
  // Nothing is left to wait for, including the newest timed out request.
  EXPECT_TRUE(manager->wait_for_sent_requests_to_finish(nullptr, 10ms));
}

TEST(TestPlayerServiceClientManager, rejected_request_is_removed_from_client)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>("test_player_service_client_manager");
    // There is no server for this service, so the requests stay pending in the client.
    auto client = node->create_generic_client("no_server", "test_msgs/srv/BasicTypes");
    auto manager = std::make_shared<PlayerServiceClientManager>(30s, 1);
    test_msgs::srv::BasicTypes::Request request;

    auto tracked = client->async_send_request(&request);
    const int64_t tracked_id = tracked.request_id;
    EXPECT_TRUE(manager->register_request_future(std::move(tracked), client));

    auto rejected = client->async_send_request(&request);
    const int64_t rejected_id = rejected.request_id;
    EXPECT_FALSE(manager->register_request_future(std::move(rejected), client));

    // remove_pending_request() returns false if the client no longer has the request.
    EXPECT_FALSE(client->remove_pending_request(rejected_id));
    EXPECT_TRUE(client->remove_pending_request(tracked_id));
  }
  rclcpp::shutdown();
}
