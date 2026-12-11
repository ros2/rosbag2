// Copyright 2021 Amazon.com, Inc. or its affiliates. All Rights Reserved.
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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/duration.hpp"
#include <rclcpp/executors.hpp>
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rcpputils/scope_exit.hpp"
#include "rosbag2_transport/player.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "test_msgs/message_fixtures.hpp"
#include "test_msgs/msg/basic_types.hpp"

#include "mock_player.hpp"
#include "mock_sequential_reader.hpp"
#include "rcutils/time.h"
#include "rosbag2_play_test_fixture.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/topic_metadata.hpp"

using namespace ::testing;  // NOLINT

namespace
{
rcutils_duration_value_t period_for_frequency(double frequency)
{
  return static_cast<rcutils_duration_value_t>(RCUTILS_S_TO_NS(1) / frequency);
}
}  // namespace

class ClockPublishFixture : public RosBag2PlayTestFixture
{
public:
  void run_test()
  {
    // Fake bag setup
    auto topic_types = std::vector<rosbag2_storage::TopicMetadata>{
      {1u, "topic1", "test_msgs/BasicTypes", "", {}, ""},
    };

    std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>> messages;
    for (size_t i = 0; i < messages_to_play_; i++) {
      auto message = get_messages_basic_types()[0];
      message->int32_value = static_cast<int32_t>(i);
      messages.push_back(
        serialize_test_message("topic1", milliseconds_between_messages_ * i, message));
    }

    // Player setup
    auto prepared_mock_reader = std::make_unique<MockSequentialReader>();
    prepared_mock_reader->prepare(messages, topic_types);
    auto reader = std::make_unique<rosbag2_cpp::Reader>(std::move(prepared_mock_reader));

    auto player = std::make_shared<MockPlayer>(std::move(reader), storage_options_, play_options_);

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(player);
    auto spin_thread = std::thread(
      [&exec]() {
        exec.spin();
      });

    sub_->add_subscription<test_msgs::msg::BasicTypes>("/topic1", messages.size());
    sub_->add_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", expected_clock_messages_, rclcpp::ClockQoS());

    ASSERT_TRUE(
      sub_->spin_and_wait_for_matched(player->get_list_of_publishers(), std::chrono::seconds(30)));

    auto await_received_messages = sub_->spin_subscriptions();

    player->play();
    player->wait_for_playback_to_finish();

    await_received_messages.get();
    exec.cancel();
    spin_thread.join();

    // Check that we got enough messages
    auto received_clock = sub_->get_received_messages<rosgraph_msgs::msg::Clock>("/clock");
    ASSERT_THAT(received_clock, SizeIs(Ge(expected_clock_messages_)));

    if (play_options_.clock_publish_frequency > 0.f) {
      // Only check time deltas between messages when publishing at fixed rate
      const auto expect_clock_delta =
        period_for_frequency(play_options_.clock_publish_frequency) * play_options_.rate;
      const auto allowed_error = static_cast<rcutils_duration_value_t>(
        expect_clock_delta * error_tolerance_);
      // The OS can delay the publication of a clock message, which makes the delta before that
      // message longer and the delta after it shorter. On Windows, the first couple of messages
      // also seem to be published late. Check the median delta, which a few such delays don't
      // change, instead of each delta.
      std::vector<rcutils_duration_value_t> deltas;
      for (size_t i = 0; i < expected_clock_messages_ - 1; i++) {
        auto current = rclcpp::Time(received_clock[i]->clock).nanoseconds();
        auto next = rclcpp::Time(received_clock[i + 1]->clock).nanoseconds();
        deltas.push_back(next - current);
      }
      ASSERT_FALSE(deltas.empty());
      std::sort(deltas.begin(), deltas.end());
      const auto median_delta = deltas[deltas.size() / 2];
      EXPECT_LE(std::abs(median_delta - expect_clock_delta), allowed_error) <<
        "Deltas between clock messages in ns: " << PrintToString(deltas);
    }
  }

  // Number of bag messages to publish
  size_t messages_to_play_ = 15;
  const int64_t milliseconds_between_messages_ = 50;

  // Amount of error allowed between expected and actual clock deltas (expected to be much smaller)
  const double error_tolerance_ = 0.3;

  // Wait for just a few clock messages, we're checking the time between them, not the total count.
  // Playback has to last long enough to publish this many.
  size_t expected_clock_messages_ = 11;
};

TEST_F(ClockPublishFixture, clock_is_published_at_chosen_frequency)
{
  play_options_.clock_publish_frequency = 20;
  run_test();
}

TEST_F(ClockPublishFixture, clock_respects_playback_rate)
{
  play_options_.clock_publish_frequency = 20;
  play_options_.rate = 0.5;
  messages_to_play_ = 8;
  run_test();
}

TEST_F(ClockPublishFixture, clock_stops_after_playback_and_restarts_on_next_play)
{
  constexpr double clock_publish_frequency = 20.0;
  const auto clock_publish_period = std::chrono::milliseconds(50);

  auto topic_types = std::vector<rosbag2_storage::TopicMetadata>{
    {1u, "topic1", "test_msgs/BasicTypes", "", {}, ""},
  };

  std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>> messages;
  for (size_t i = 0; i < messages_to_play_; i++) {
    auto message = get_messages_basic_types()[0];
    message->int32_value = static_cast<int32_t>(i);
    messages.push_back(
      serialize_test_message("topic1", milliseconds_between_messages_ * i, message));
  }

  auto prepared_mock_reader = std::make_unique<MockSequentialReader>();
  prepared_mock_reader->prepare(messages, topic_types);
  auto reader = std::make_unique<rosbag2_cpp::Reader>(std::move(prepared_mock_reader));

  play_options_.clock_publish_frequency = clock_publish_frequency;
  play_options_.playback_duration = rclcpp::Duration(0, 250000000);
  auto player = std::make_shared<MockPlayer>(std::move(reader), storage_options_, play_options_);

  std::atomic<size_t> received_clock_messages{0};
  auto clock_subscriber = std::make_shared<rclcpp::Node>("clock_after_playback_subscriber");
  auto clock_subscription = clock_subscriber->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::ClockQoS(),
    [&received_clock_messages](rosgraph_msgs::msg::Clock::ConstSharedPtr) {
      received_clock_messages.fetch_add(1, std::memory_order_relaxed);
    });

  auto publishers = player->get_list_of_publishers();
  auto clock_publisher = std::find_if(
    publishers.begin(), publishers.end(),
    [](const auto * publisher) {return publisher->get_topic_name() == std::string("/clock");});
  ASSERT_NE(clock_publisher, publishers.end());

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(player);
  exec.add_node(clock_subscriber);
  auto spin_thread = std::thread([&exec]() {exec.spin();});
  auto cleanup_spin_thread = rcpputils::make_scope_exit([&]() {
        exec.cancel();
        if (spin_thread.joinable()) {
          spin_thread.join();
        }
    });

  const auto discovery_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
  while ((*clock_publisher)->get_subscription_count() == 0 &&
    std::chrono::steady_clock::now() < discovery_deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  const bool clock_subscription_matched = (*clock_publisher)->get_subscription_count() > 0;
  ASSERT_TRUE(clock_subscription_matched);

  ASSERT_TRUE(player->play());
  ASSERT_TRUE(player->wait_for_playback_to_finish(std::chrono::seconds(30)));

  // Allow an in-flight timer callback or DDS sample to arrive before taking the snapshot.
  std::this_thread::sleep_for(clock_publish_period * 2);
  const auto clock_messages_after_playback =
    received_clock_messages.load(std::memory_order_relaxed);
  EXPECT_GT(clock_messages_after_playback, 0u);

  std::this_thread::sleep_for(clock_publish_period * 5);
  EXPECT_EQ(
    received_clock_messages.load(std::memory_order_relaxed),
    clock_messages_after_playback);

  ASSERT_TRUE(player->play());
  ASSERT_TRUE(player->wait_for_playback_to_finish(std::chrono::seconds(30)));
  EXPECT_GT(
    received_clock_messages.load(std::memory_order_relaxed),
    clock_messages_after_playback);
}

TEST_F(ClockPublishFixture, clock_is_published_from_topic_trigger)
{
  play_options_.clock_publish_on_topic_publish = true;
  run_test();
}
