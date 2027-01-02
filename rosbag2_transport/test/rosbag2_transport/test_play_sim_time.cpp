// Copyright 2026 Open Source Robotics Foundation, Inc.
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

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "rcpputils/scope_exit.hpp"
#include "rcutils/logging.h"
#include "rosbag2_transport/player.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "test_msgs/message_fixtures.hpp"
#include "test_msgs/msg/basic_types.hpp"

#include "mock_player.hpp"
#include "mock_sequential_reader.hpp"
#include "rosbag2_play_test_fixture.hpp"
#include "rosbag2_storage/topic_metadata.hpp"

using namespace ::testing;  // NOLINT
using namespace std::chrono_literals;  // NOLINT

namespace
{
std::mutex g_warnings_mutex;
std::vector<std::string> g_warnings;
rcutils_logging_output_handler_t g_previous_log_handler = nullptr;

void capture_warnings(
  const rcutils_log_location_t * location, int severity, const char * name,
  rcutils_time_point_value_t timestamp, const char * format, va_list * args)
{
  if (severity >= RCUTILS_LOG_SEVERITY_WARN) {
    va_list args_copy;
    va_copy(args_copy, *args);
    char buffer[1024];
    vsnprintf(buffer, sizeof(buffer), format, args_copy);
    va_end(args_copy);
    std::lock_guard<std::mutex> lock(g_warnings_mutex);
    g_warnings.emplace_back(buffer);
  }
  g_previous_log_handler(location, severity, name, timestamp, format, args);
}

// Bag timestamps are absolute and start well after zero, so that a player which wrongly used
// wall or steady time would behave differently from one following /clock.
constexpr int64_t kBagStartMs = 1000 * 1000;
constexpr int64_t kMessageSpacingMs = 100;
constexpr auto kTimeout = 30s;
}  // namespace

class PlaySimTimeFixture : public RosBag2PlayTestFixture
{
public:
  PlaySimTimeFixture()
  {
    play_options_.use_sim_time = true;
  }

  ~PlaySimTimeFixture() override
  {
    stop_spinning();
  }

  std::shared_ptr<MockPlayer> make_player(size_t message_count = 3, bool clock_in_bag = false)
  {
    auto topic_types = std::vector<rosbag2_storage::TopicMetadata>{
      {1u, "/topic1", "test_msgs/BasicTypes", "", {}, ""},
    };
    std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>> messages;
    if (clock_in_bag) {
      topic_types.push_back({2u, "/clock", "rosgraph_msgs/Clock", "", {}, ""});
      auto clock = std::make_shared<rosgraph_msgs::msg::Clock>();
      messages.push_back(serialize_test_message("/clock", kBagStartMs, clock));
    }
    for (size_t i = 0; i < message_count; i++) {
      auto message = get_messages_basic_types()[0];
      message->int32_value = static_cast<int32_t>(i);
      messages.push_back(
        serialize_test_message(
          "/topic1", kBagStartMs + static_cast<int64_t>(i) * kMessageSpacingMs, message));
    }
    auto prepared_mock_reader = std::make_unique<MockSequentialReader>();
    prepared_mock_reader->prepare(messages, topic_types);
    auto reader = std::make_unique<rosbag2_cpp::Reader>(std::move(prepared_mock_reader));
    return std::make_shared<MockPlayer>(std::move(reader), storage_options_, play_options_);
  }

  // Spin the player and the helper nodes, and wait until /clock is wired up in both directions.
  void start_spinning(const std::shared_ptr<MockPlayer> & player)
  {
    helper_node_ = std::make_shared<rclcpp::Node>("sim_time_test_helper");
    clock_publisher_ = helper_node_->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
    subscription_ = helper_node_->create_subscription<test_msgs::msg::BasicTypes>(
      "/topic1", rclcpp::QoS(100),
      [this](test_msgs::msg::BasicTypes::ConstSharedPtr msg) {
        received_values_.push_back(msg->int32_value);
        received_count_++;
      });

    executor_.add_node(player);
    executor_.add_node(helper_node_);
    spin_thread_ = std::thread([this]() {executor_.spin();});

    wait_for([this]() {
        return clock_publisher_->get_subscription_count() > 0 &&
               subscription_->get_publisher_count() > 0;
      });
  }

  void stop_spinning()
  {
    if (spin_thread_.joinable()) {
      executor_.cancel();
      spin_thread_.join();
    }
  }

  void publish_clock_ms(int64_t milliseconds)
  {
    rosgraph_msgs::msg::Clock clock;
    clock.clock = rclcpp::Time(milliseconds * 1'000'000, RCL_ROS_TIME);
    clock_publisher_->publish(clock);
  }

  // /clock uses best effort delivery, so keep publishing the same time until the player has
  // reacted instead of relying on a single sample arriving.
  bool publish_clock_ms_until_received(int64_t milliseconds, size_t count)
  {
    const auto give_up = std::chrono::steady_clock::now() + kTimeout;
    while (received_count_ < count) {
      if (std::chrono::steady_clock::now() > give_up) {
        return false;
      }
      publish_clock_ms(milliseconds);
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }

  // Make sure the player has seen the time before it starts playing, so that it does not depend
  // on how fast the sample travels.
  void publish_clock_ms_until_player_has(
    const std::shared_ptr<MockPlayer> & player, int64_t milliseconds)
  {
    ASSERT_TRUE(
      wait_for(
        [this, &player, milliseconds]() {
          publish_clock_ms(milliseconds);
          return player->get_clock()->now().nanoseconds() >= milliseconds * 1'000'000;
        }));
  }

  // Same, for an exact time, to be sure that a step backwards has reached the player.
  void publish_clock_ms_until_player_is_at(
    const std::shared_ptr<MockPlayer> & player, int64_t milliseconds)
  {
    ASSERT_TRUE(
      wait_for(
        [this, &player, milliseconds]() {
          publish_clock_ms(milliseconds);
          return player->get_clock()->now().nanoseconds() == milliseconds * 1'000'000;
        }));
  }

  template<typename Predicate>
  bool wait_for(Predicate predicate)
  {
    const auto give_up = std::chrono::steady_clock::now() + kTimeout;
    while (!predicate()) {
      if (std::chrono::steady_clock::now() > give_up) {
        return false;
      }
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }

  bool wait_for_received(size_t count)
  {
    return wait_for([this, count]() {return received_count_ >= count;});
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;
  std::shared_ptr<rclcpp::Node> helper_node_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher_;
  rclcpp::Subscription<test_msgs::msg::BasicTypes>::SharedPtr subscription_;
  std::atomic<size_t> received_count_{0};
  std::vector<int32_t> received_values_;
};

TEST_F(PlaySimTimeFixture, messages_are_released_as_the_clock_reaches_their_timestamps)
{
  auto player = make_player(3);
  start_spinning(player);
  player->play();

  // Nothing has been published on /clock yet, so nothing may be played.
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(received_count_, 0u);

  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs, 1));

  // The clock is half way to the second message.
  publish_clock_ms(kBagStartMs + kMessageSpacingMs / 2);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(received_count_, 1u);

  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 2));
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(received_count_, 2u);

  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 2 * kMessageSpacingMs, 3));

  player->wait_for_playback_to_finish();
  EXPECT_THAT(received_values_, ElementsAre(0, 1, 2));
}

TEST_F(PlaySimTimeFixture, joining_in_the_middle_of_the_bag_continues_from_the_clock)
{
  auto player = make_player(5);
  start_spinning(player);

  // Messages 0, 1 and 2 are due, the clock is between messages 2 and 3.
  publish_clock_ms_until_player_has(player, kBagStartMs + 2 * kMessageSpacingMs + 50);
  player->play();

  // Nothing is published for the part of the bag that the clock has already passed.
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 3 * kMessageSpacingMs, 1));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 4 * kMessageSpacingMs, 2));
  player->wait_for_playback_to_finish();
  EXPECT_THAT(received_values_, ElementsAre(3, 4));
}

TEST_F(PlaySimTimeFixture, a_clock_past_the_end_of_the_bag_ends_playback)
{
  auto player = make_player(3);
  start_spinning(player);

  publish_clock_ms_until_player_has(player, kBagStartMs + 100 * kMessageSpacingMs);
  player->play();

  EXPECT_TRUE(player->wait_for_playback_to_finish(kTimeout));
  EXPECT_EQ(received_count_, 0u);
}

TEST_F(PlaySimTimeFixture, start_offset_is_applied_in_bag_time)
{
  play_options_.start_offset = kMessageSpacingMs * 1'000'000;
  auto player = make_player(3);
  start_spinning(player);
  player->play();

  // The first message lies before the offset, so the clock only has to reach the second one.
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 1));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 2 * kMessageSpacingMs, 2));
  player->wait_for_playback_to_finish();
  EXPECT_THAT(received_values_, ElementsAre(1, 2));
}

TEST_F(PlaySimTimeFixture, a_backwards_jump_of_the_clock_is_reported)
{
  g_previous_log_handler = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(capture_warnings);
  auto restore_handler = rcpputils::make_scope_exit(
    []() {rcutils_logging_set_output_handler(g_previous_log_handler);});

  auto player = make_player(3);
  start_spinning(player);
  player->play();
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs, 1));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 2));

  const auto warned = wait_for([this]() {
        publish_clock_ms(kBagStartMs);
        std::lock_guard<std::mutex> lock(g_warnings_mutex);
        for (const auto & warning : g_warnings) {
          if (warning.find("jumped backwards") != std::string::npos) {
            return true;
          }
        }
        return false;
      });
  EXPECT_TRUE(warned);
}

TEST_F(PlaySimTimeFixture, a_backwards_jump_to_the_middle_of_the_bag_plays_from_there_again)
{
  auto player = make_player(5);
  start_spinning(player);
  player->play();
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs, 1));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 2));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 2 * kMessageSpacingMs, 3));

  // Message 1 is due at the new time, so it is published again right away.
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 4));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 2 * kMessageSpacingMs, 5));
  EXPECT_THAT(received_values_, ElementsAre(0, 1, 2, 1, 2));
}

TEST_F(PlaySimTimeFixture, a_backwards_jump_before_the_bag_plays_it_again_from_the_start)
{
  auto player = make_player(3);
  start_spinning(player);
  player->play();
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs, 1));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 2));

  // The simulation is reset to zero, which is before the bag begins.
  publish_clock_ms_until_player_is_at(player, 0);
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs, 3));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 4));
  EXPECT_THAT(received_values_, ElementsAre(0, 1, 0, 1));
}

TEST_F(PlaySimTimeFixture, a_backwards_jump_before_the_start_offset_plays_from_the_offset)
{
  play_options_.start_offset = kMessageSpacingMs * 1'000'000;
  auto player = make_player(4);
  start_spinning(player);
  player->play();
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 1));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 2 * kMessageSpacingMs, 2));

  publish_clock_ms_until_player_is_at(player, 0);
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 3));
  EXPECT_THAT(received_values_, ElementsAre(1, 2, 1));
}

TEST_F(PlaySimTimeFixture, a_small_backwards_step_does_not_publish_anything_twice)
{
  auto player = make_player(3);
  start_spinning(player);
  player->play();
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs, 1));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + kMessageSpacingMs, 2));

  publish_clock_ms_until_player_has(player, kBagStartMs + kMessageSpacingMs + 50);
  // The step back stays after the last message that was published.
  publish_clock_ms_until_player_is_at(player, kBagStartMs + kMessageSpacingMs + 20);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(received_count_, 2u);

  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 2 * kMessageSpacingMs, 3));
  EXPECT_THAT(received_values_, ElementsAre(0, 1, 2));
}

TEST_F(PlaySimTimeFixture, stop_returns_while_the_clock_is_stalled)
{
  auto player = make_player(3);
  start_spinning(player);
  player->play();
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs, 1));

  // The clock now stalls at the first message, the player is waiting for the second one.
  auto stopped = std::async(std::launch::async, [&player]() {player->stop();});
  EXPECT_EQ(stopped.wait_for(kTimeout), std::future_status::ready);
  stopped.get();
  EXPECT_EQ(received_count_, 1u);
}

TEST_F(PlaySimTimeFixture, the_clock_topic_of_the_bag_is_not_played)
{
  auto player = make_player(1, true);
  const auto publishers = player->get_list_of_publishers();
  ASSERT_THAT(publishers, SizeIs(1));
  EXPECT_EQ(std::string(publishers[0]->get_topic_name()), "/topic1");
}

TEST_F(PlaySimTimeFixture, pause_and_seek_are_refused)
{
  auto player = make_player(3);
  start_spinning(player);
  player->play();

  player->pause();
  EXPECT_FALSE(player->is_paused());

  // A seek that was honoured would skip the first two messages.
  player->seek((kBagStartMs + 2 * kMessageSpacingMs) * 1'000'000);

  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs, 1));
  ASSERT_TRUE(publish_clock_ms_until_received(kBagStartMs + 2 * kMessageSpacingMs, 3));
  EXPECT_THAT(received_values_, ElementsAre(0, 1, 2));
}

TEST_F(PlaySimTimeFixture, rate_other_than_one_is_rejected)
{
  play_options_.rate = 2.0;
  EXPECT_THROW(make_player(), std::invalid_argument);
}

TEST_F(PlaySimTimeFixture, start_paused_is_rejected)
{
  play_options_.start_paused = true;
  EXPECT_THROW(make_player(), std::invalid_argument);
}

TEST_F(PlaySimTimeFixture, loop_is_rejected)
{
  play_options_.loop = true;
  EXPECT_THROW(make_player(), std::invalid_argument);
}

TEST_F(PlaySimTimeFixture, publishing_the_clock_is_rejected)
{
  play_options_.clock_publish_frequency = 10.0;
  EXPECT_THROW(make_player(), std::invalid_argument);
}

TEST_F(PlaySimTimeFixture, publishing_the_clock_on_topic_publish_is_rejected)
{
  play_options_.clock_publish_on_topic_publish = true;
  EXPECT_THROW(make_player(), std::invalid_argument);
}

TEST_F(PlaySimTimeFixture, ordering_by_sent_timestamp_is_rejected)
{
  play_options_.message_order = rosbag2_transport::MessageOrder::SENT_TIMESTAMP;
  EXPECT_THROW(make_player(), std::invalid_argument);
}
