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

#include <chrono>
#include <cstddef>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <utility>
#include <condition_variable>
#include <mutex>

#include "mock_sequential_reader.hpp"
#include "rclcpp/client.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/utilities.hpp"
#include "mock_player.hpp"
#include "rosbag2_interfaces/srv/get_rate.hpp"
#include "rosbag2_interfaces/srv/is_paused.hpp"
#include "rosbag2_interfaces/srv/pause.hpp"
#include "rosbag2_interfaces/srv/play.hpp"
#include "rosbag2_interfaces/srv/play_next.hpp"
#include "rosbag2_interfaces/srv/resume.hpp"
#include "rosbag2_interfaces/srv/set_rate.hpp"
#include "rosbag2_interfaces/srv/stop.hpp"
#include "rosbag2_interfaces/srv/toggle_paused.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_storage/topic_metadata.hpp"
#include "rosbag2_test_common/wait_for.hpp"
#include "rosbag2_transport/play_options.hpp"
#include "rosbag2_transport/player.hpp"
#include "test_msgs/msg/basic_types.hpp"
#include "test_msgs/message_fixtures.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"

#include "rosbag2_play_test_fixture.hpp"

#if !defined(__PRETTY_FUNCTION__) && !defined(__GNUC__)
#define __PRETTY_FUNCTION__ __FUNCSIG__
#endif

using namespace ::testing;  // NOLINT
using namespace std::chrono_literals;  // NOLINT

class PlaySrvsTest : public RosBag2PlayTestFixture
{
public:
  using Pause = rosbag2_interfaces::srv::Pause;
  using Resume = rosbag2_interfaces::srv::Resume;
  using TogglePaused = rosbag2_interfaces::srv::TogglePaused;
  using IsPaused = rosbag2_interfaces::srv::IsPaused;
  using GetRate = rosbag2_interfaces::srv::GetRate;
  using SetRate = rosbag2_interfaces::srv::SetRate;
  using PlayNext = rosbag2_interfaces::srv::PlayNext;
  using Stop = rosbag2_interfaces::srv::Stop;

  PlaySrvsTest()
  : RosBag2PlayTestFixture(),
    client_node_(std::make_shared<rclcpp::Node>("test_play_client"))
  {}

  ~PlaySrvsTest() override
  {
    exec_.cancel();
    rclcpp::shutdown();
    if (spin_thread_.joinable()) {spin_thread_.join();}
  }

  /// Use SetUp instead of ctor because we want to ASSERT some preconditions for the tests
  void SetUp() override
  {
    setup_player();

    const std::string ns = "/" + player_name_;
    cli_pause_ = client_node_->create_client<Pause>(ns + "/pause");
    cli_resume_ = client_node_->create_client<Resume>(ns + "/resume");
    cli_toggle_paused_ = client_node_->create_client<TogglePaused>(ns + "/toggle_paused");
    cli_is_paused_ = client_node_->create_client<IsPaused>(ns + "/is_paused");
    cli_get_rate_ = client_node_->create_client<GetRate>(ns + "/get_rate");
    cli_set_rate_ = client_node_->create_client<SetRate>(ns + "/set_rate");
    cli_play_next_ = client_node_->create_client<PlayNext>(ns + "/play_next");
    cli_stop_ = client_node_->create_client<Stop>(ns + "/stop");
    topic_sub_ = client_node_->create_subscription<test_msgs::msg::BasicTypes>(
      test_topic_, 10,
      std::bind(&PlaySrvsTest::topic_callback, this, std::placeholders::_1));

    exec_.add_node(player_);
    exec_.add_node(client_node_);
    spin_thread_ = std::thread(
      [this]() {
        exec_.spin();
      });

    // Wait for the executor to start spinning in the newly spawned thread to avoid race conditions
    if (!wait_until_condition([this]() {return exec_.is_spinning();}, std::chrono::seconds(5))) {
      std::cerr << "Failed to start spinning nodes: '" <<
        player_->get_name() << ", " << client_node_->get_name() << "'" << std::endl;
      throw std::runtime_error("Failed to start spinning nodes");
    }

    // Make sure all expected services are present before starting any test
    ASSERT_TRUE(cli_resume_->wait_for_service(service_wait_timeout_));
    ASSERT_TRUE(cli_pause_->wait_for_service(service_wait_timeout_));
    ASSERT_TRUE(cli_is_paused_->wait_for_service(service_wait_timeout_));
    ASSERT_TRUE(cli_toggle_paused_->wait_for_service(service_wait_timeout_));
    ASSERT_TRUE(cli_get_rate_->wait_for_service(service_wait_timeout_));
    ASSERT_TRUE(cli_set_rate_->wait_for_service(service_wait_timeout_));
    ASSERT_TRUE(cli_play_next_->wait_for_service(service_wait_timeout_));
    ASSERT_TRUE(cli_stop_->wait_for_service(service_wait_timeout_));

    // Topic discovery is separate from service discovery. Wait for the player publisher and our
    // subscription to match, or the first message (e.g. from play_next) is dropped.
    ASSERT_TRUE(
      wait_until_condition(
        [this]() {
          auto publishers = player_->get_list_of_publishers();
          return topic_sub_->get_publisher_count() > 0 &&
                 !publishers.empty() && publishers[0]->get_subscription_count() > 0;
        }, service_wait_timeout_)) << "Player publisher and test subscription did not match";
  }

  void TearDown() override
  {
    // Gracefully stop player before calling rclcpp::shutdown() in destructor
    player_->stop();
  }

  /// Call a service client, and expect it to successfully return within a reasonable timeout
  template<typename Srv>
  typename Srv::Response::SharedPtr successful_call(
    typename rclcpp::Client<Srv>::SharedPtr cli,
    typename Srv::Request::SharedPtr request,
    const char * function_name,
    int line_number)
  {
    auto future = cli->async_send_request(request);
    EXPECT_TRUE(future.valid());
    auto result = std::make_shared<typename Srv::Response>();
    if (future.wait_for(service_call_timeout_) != std::future_status::ready) {
      // future.get() after a timeout would block forever; fail and return a default response.
      ADD_FAILURE() << "Service call timed out after " << service_call_timeout_.count() <<
        "s in " << function_name << ", line : " << line_number;
      return result;
    }
    EXPECT_NO_THROW({result = future.get();});
    EXPECT_TRUE(result);
    return result;
  }

  template<typename Srv>
  typename Srv::Response::SharedPtr successful_call(
    typename rclcpp::Client<Srv>::SharedPtr cli, const char * function_name, int line_number)
  {
    auto request = std::make_shared<typename Srv::Request>();
    return successful_call<Srv>(cli, request, function_name, line_number);
  }

  bool is_paused(const char * function_name, int line_number)
  {
    auto result = successful_call<IsPaused>(cli_is_paused_, function_name, line_number);
    return result->paused;
  }

#define service_call_play_next() \
  successful_call<PlayNext>(cli_play_next_, __PRETTY_FUNCTION__, __LINE__)

#define service_call_stop() \
  successful_call<Stop>(cli_stop_, __PRETTY_FUNCTION__, __LINE__)

#define service_call_set_rate(set_request) \
  successful_call<SetRate>(cli_set_rate_, set_request, __PRETTY_FUNCTION__, __LINE__)

#define service_call_get_rate() \
  successful_call<GetRate>(cli_get_rate_, __PRETTY_FUNCTION__, __LINE__)

#define service_call_toggle_paused() \
  successful_call<TogglePaused>(cli_toggle_paused_, __PRETTY_FUNCTION__, __LINE__);

#define service_call_resume() \
  successful_call<Resume>(cli_resume_, __PRETTY_FUNCTION__, __LINE__);

#define service_call_pause() \
  successful_call<Pause>(cli_pause_, __PRETTY_FUNCTION__, __LINE__);

#define service_call_is_paused() is_paused(__PRETTY_FUNCTION__, __LINE__)

  /// Forget any messages received so far
  void reset_messages()
  {
    std::lock_guard<std::mutex> lock(got_msg_mutex_);
    message_counter_ = 0;
  }

  /// Wait for a message to arrive since the last reset_messages()
  bool wait_for_messages()
  {
    // Not too worried about the exact timing in this test, give a lot of leeway
    std::unique_lock<std::mutex> lock(got_msg_mutex_);
    return got_msg_.wait_for(
      lock, std::chrono::milliseconds(ms_between_msgs_ * 100),
      [this]() {return message_counter_ > 0;});
  }

  /// Wait until no message has arrived for a few message periods, which also drains any
  /// message that was already in flight. Returns false if messages keep arriving.
  bool wait_for_quiet()
  {
    const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(ms_between_msgs_ * 100);
    std::unique_lock<std::mutex> lock(got_msg_mutex_);
    while (std::chrono::steady_clock::now() < deadline) {
      const auto seen = message_counter_;
      if (!got_msg_.wait_for(
          lock, std::chrono::milliseconds(ms_between_msgs_ * 10),
          [this, seen]() {return message_counter_ != seen;}))
      {
        return true;
      }
    }
    return false;
  }

private:
  /// Create a player with some messages to play back, and start it on loop
  void setup_player()
  {
    rosbag2_storage::StorageOptions storage_options;
    rosbag2_transport::PlayOptions play_options;
    play_options.loop = true;

    auto message = get_messages_basic_types()[0];
    message->int32_value = 42;

    auto topic_types = std::vector<rosbag2_storage::TopicMetadata>{
      {1u, test_topic_, "test_msgs/BasicTypes", "", {}, ""},
    };
    std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>> messages;
    for (size_t i = 0; i < num_msgs_to_publish_; i++) {
      messages.push_back(serialize_test_message(test_topic_, i * ms_between_msgs_, message));
    }

    auto prepared_mock_reader = std::make_unique<MockSequentialReader>();
    prepared_mock_reader->prepare(messages, topic_types);
    auto reader = std::make_unique<rosbag2_cpp::Reader>(std::move(prepared_mock_reader));
    player_ = std::make_shared<MockPlayer>(
      std::move(reader), storage_options, play_options, player_name_);
    player_->pause();  // Start playing in pause mode. Require for play_next test. For all other
    // tests we will resume playback via explicit call to start_playback().
    player_->play();
    player_->wait_for_playback_to_start();
  }

  void topic_callback(std::shared_ptr<const test_msgs::msg::BasicTypes>/* msg */)
  {
    {
      std::lock_guard<std::mutex> lk(got_msg_mutex_);
      message_counter_++;
    }
    got_msg_.notify_all();
  }

protected:
/// \brief  Wait for paused == false to know that playback has begun
  void start_playback()
  {
    player_->resume();
    bool is_playing = false;
    for (size_t retry = 0; retry < 3 && rclcpp::ok(); retry++) {
      if (!player_->is_paused()) {
        is_playing = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    ASSERT_TRUE(is_playing);
  }

public:
  // Basic configuration
  const std::string player_name_ = "rosbag2_player_for_test_srvs";
  const std::chrono::seconds service_wait_timeout_ {6};
  const std::chrono::seconds service_call_timeout_ {6};
  const std::string test_topic_ = "/player_srvs_test_topic";
  // publishing at 50hz
  const size_t ms_between_msgs_ = 20;
  const size_t num_msgs_to_publish_ = 200;

  // Orchestration
  std::thread spin_thread_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<MockPlayer> player_;

  // Service clients
  rclcpp::Node::SharedPtr client_node_;
  rclcpp::Client<Pause>::SharedPtr cli_pause_;
  rclcpp::Client<Resume>::SharedPtr cli_resume_;
  rclcpp::Client<TogglePaused>::SharedPtr cli_toggle_paused_;
  rclcpp::Client<IsPaused>::SharedPtr cli_is_paused_;
  rclcpp::Client<GetRate>::SharedPtr cli_get_rate_;
  rclcpp::Client<SetRate>::SharedPtr cli_set_rate_;
  rclcpp::Client<PlayNext>::SharedPtr cli_play_next_;
  rclcpp::Client<Stop>::SharedPtr cli_stop_;

  // Mechanism to check on playback status
  rclcpp::Subscription<test_msgs::msg::BasicTypes>::SharedPtr topic_sub_;
  std::mutex got_msg_mutex_;
  std::condition_variable got_msg_;
  size_t message_counter_ = 0;
};

TEST_F(PlaySrvsTest, pause_resume)
{
  start_playback();
  // No matter how many times we call pause, it's paused
  for (size_t i = 0; i < 3; i++) {
    service_call_pause();
    ASSERT_TRUE(player_->is_paused());
  }
  EXPECT_TRUE(wait_for_quiet());

  // No matter how many times we call resume, it's resumed
  for (size_t i = 0; i < 3; i++) {
    service_call_resume();
    ASSERT_FALSE(player_->is_paused());
  }
  reset_messages();
  EXPECT_TRUE(wait_for_messages());

  // Let's do pause again to make sure back-and-forth works
  for (size_t i = 0; i < 3; i++) {
    service_call_pause();
    ASSERT_TRUE(player_->is_paused());
  }
  EXPECT_TRUE(wait_for_quiet());

  // resume to make sure we exit
  for (size_t i = 0; i < 3; i++) {
    service_call_resume();
    ASSERT_FALSE(player_->is_paused());
  }
}

TEST_F(PlaySrvsTest, toggle_paused)
{
  start_playback();
  service_call_toggle_paused();
  ASSERT_TRUE(player_->is_paused());
  EXPECT_TRUE(wait_for_quiet());

  service_call_toggle_paused();
  ASSERT_FALSE(player_->is_paused());
  reset_messages();
  EXPECT_TRUE(wait_for_messages());

  service_call_toggle_paused();
  ASSERT_TRUE(player_->is_paused());
  EXPECT_TRUE(wait_for_quiet());

  service_call_toggle_paused();
  ASSERT_FALSE(player_->is_paused());
  reset_messages();
  EXPECT_TRUE(wait_for_messages());
}

TEST_F(PlaySrvsTest, toggle_paused_message_already_in_flight)
{
  // A successful toggle_paused() response only guarantees the player's internal "paused" flag
  // flipped - it says nothing about a message already in flight through the publish pipeline
  // when the request was serviced. Hold one message "in flight" (inside the pre-publish
  // callback) until after toggle_paused() is acknowledged, so it's guaranteed to land just
  // after the player reports paused - reproducing the race deterministically instead of
  // depending on timing or system load.
  std::mutex release_mutex;
  std::condition_variable release_cv;
  bool message_in_flight = false;
  bool release_message = false;

  auto hold_first_message =
    [&](std::shared_ptr<rosbag2_storage::SerializedBagMessage>/* msg */) {
      std::unique_lock<std::mutex> lk(release_mutex);
      message_in_flight = true;
      release_cv.notify_one();
      release_cv.wait(lk, [&] {return release_message;});
    };
  auto pre_callback_handle = player_->add_on_play_message_pre_callback(hold_first_message);
  ASSERT_NE(pre_callback_handle, rosbag2_transport::Player::invalid_callback_handle);

  start_playback();

  // Wait until the first message is held "in flight" inside the callback above.
  {
    std::unique_lock<std::mutex> lk(release_mutex);
    ASSERT_TRUE(release_cv.wait_for(lk, 2s, [&] {return message_in_flight;}));
  }

  // Pause while that message is still held - this is the race window. A successful response
  // here only means the "paused" flag flipped; the held message hasn't published yet.
  service_call_toggle_paused();
  ASSERT_TRUE(player_->is_paused());

  // Let the held message through. It was already in flight when we paused, so it must still
  // land - but nothing published after it should.
  {
    std::lock_guard<std::mutex> lk(release_mutex);
    release_message = true;
  }
  release_cv.notify_one();

  EXPECT_TRUE(wait_for_quiet());
}

TEST_F(PlaySrvsTest, is_paused)
{
  start_playback();
  player_->toggle_paused();
  ASSERT_TRUE(service_call_is_paused());
  EXPECT_TRUE(wait_for_quiet());

  player_->toggle_paused();
  ASSERT_FALSE(service_call_is_paused());
  reset_messages();
  EXPECT_TRUE(wait_for_messages());

  player_->toggle_paused();
  ASSERT_TRUE(service_call_is_paused());
  EXPECT_TRUE(wait_for_quiet());

  player_->toggle_paused();
  ASSERT_FALSE(service_call_is_paused());
  reset_messages();
  EXPECT_TRUE(wait_for_messages());
}

TEST_F(PlaySrvsTest, set_rate_good_values)
{
  start_playback();
  auto set_request = std::make_shared<SetRate::Request>();
  SetRate::Response::SharedPtr set_response;
  GetRate::Response::SharedPtr get_response;

  set_request->rate = 2.0;
  set_response = service_call_set_rate(set_request);
  ASSERT_TRUE(set_response->success);
  get_response = service_call_get_rate();
  ASSERT_EQ(get_response->rate, 2.0);

  set_request->rate = 0.5;
  set_response = service_call_set_rate(set_request);
  ASSERT_TRUE(set_response->success);
  get_response = service_call_get_rate();
  ASSERT_EQ(get_response->rate, 0.5);
}

TEST_F(PlaySrvsTest, set_rate_bad_values)
{
  start_playback();
  auto set_request = std::make_shared<SetRate::Request>();
  SetRate::Response::SharedPtr set_response;

  set_request->rate = 0.0;
  set_response = service_call_set_rate(set_request);
  ASSERT_FALSE(set_response->success);

  set_request->rate = -1.0;
  set_response = service_call_set_rate(set_request);
  ASSERT_FALSE(set_response->success);
}

TEST_F(PlaySrvsTest, play_next) {
  ASSERT_TRUE(player_->is_paused());
  PlayNext::Response::SharedPtr play_next_response;
  // Check that we will be able to play all messages via play_next
  for (size_t i = 0; i < num_msgs_to_publish_; i++) {
    reset_messages();
    play_next_response = service_call_play_next();
    ASSERT_TRUE(play_next_response->success);
    EXPECT_TRUE(wait_for_messages());
  }

  // Check that when no more messages to play, play_next will return false
  reset_messages();
  play_next_response = service_call_play_next();
  ASSERT_FALSE(play_next_response->success);
  EXPECT_TRUE(wait_for_quiet());

  // Check that play_next will return false when player not in pause mode.
  start_playback();
  ASSERT_FALSE(player_->is_paused());
  play_next_response = service_call_play_next();
  ASSERT_FALSE(play_next_response->success);
  reset_messages();
  EXPECT_TRUE(wait_for_messages());
}

TEST_F(PlaySrvsTest, stop_in_pause) {
  ASSERT_TRUE(player_->is_paused());
  // Make sure that player reached out main play loop
  player_->wait_for_playback_to_start();
  Stop::Response::SharedPtr stop_response = service_call_stop();
  ASSERT_EQ(stop_response->return_code, 0);
  // playback shall successfully finish after "Stop" without rclcpp::shutdown()
  player_->wait_for_playback_to_finish();
  EXPECT_TRUE(wait_for_quiet());
}

TEST_F(PlaySrvsTest, stop_in_active_play) {
  auto num_calls = 0;
  std::mutex calls_counter_update_mutex;
  std::condition_variable calls_counter_update_cv;
  ASSERT_TRUE(player_->is_paused());

  const auto callback = [&](std::shared_ptr<rosbag2_storage::SerializedBagMessage>) {
      std::unique_lock<std::mutex> lk{calls_counter_update_mutex};
      ++num_calls;
      lk.unlock();
      calls_counter_update_cv.notify_one();
      std::this_thread::sleep_for(50ms);
    };
  const auto pre_callback_handle = player_->add_on_play_message_pre_callback(callback);
  ASSERT_NE(pre_callback_handle, rosbag2_transport::Player::invalid_callback_handle);

  player_->wait_for_playback_to_start(10s);
  ASSERT_TRUE(player_->is_paused());

  // Lock calls_counter_update_mutex to avoid missing the first message published after resume
  std::unique_lock<std::mutex> lk{calls_counter_update_mutex};
  player_->resume();
  ASSERT_FALSE(player_->is_paused());
  // Wait until first message is going to be published in active playback mode
  ASSERT_TRUE(calls_counter_update_cv.wait_for(lk, 2s, [&] {return num_calls == 1;}));
  // Unlock calls_counter_update_mutex before calling stop() to avoid deadlock in the callback
  // if we happened to call stop() after the next message started being processed in the callback
  lk.unlock();
  // Now call stop() while player is in active playback mode
  Stop::Response::SharedPtr stop_response = service_call_stop();
  ASSERT_EQ(stop_response->return_code, 0);
  // playback shall successfully finish after "Stop" without rclcpp::shutdown()
  player_->wait_for_playback_to_finish(10s);
  // The second stop() call after playback has already stopped shall return return_code = 1
  stop_response = service_call_stop();
  ASSERT_EQ(stop_response->return_code, 1);
}

class PlayServiceRangeTest : public RosBag2PlayTestFixture
{
public:
  using Play = rosbag2_interfaces::srv::Play;

  /// Play 10 messages, 100 ms apart, with int32_value set to their index, once.
  void SetUp() override
  {
    auto topic_types = std::vector<rosbag2_storage::TopicMetadata>{
      {1u, test_topic_, "test_msgs/BasicTypes", "", {}, ""},
    };
    std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>> messages;
    for (int32_t i = 0; i < 10; i++) {
      auto message = get_messages_basic_types()[0];
      message->int32_value = i;
      messages.push_back(serialize_test_message(test_topic_, i * 100, message));
    }
    auto prepared_mock_reader = std::make_unique<MockSequentialReader>();
    prepared_mock_reader->prepare(messages, topic_types);
    auto reader = std::make_unique<rosbag2_cpp::Reader>(std::move(prepared_mock_reader));
    rosbag2_transport::PlayOptions play_options;
    play_options.disable_keyboard_controls = true;
    player_ = std::make_shared<MockPlayer>(
      std::move(reader), rosbag2_storage::StorageOptions{}, play_options, player_name_);

    client_node_ = std::make_shared<rclcpp::Node>("test_play_range_client");
    cli_play_ = client_node_->create_client<Play>("/" + player_name_ + "/play");
    sub_ = client_node_->create_subscription<test_msgs::msg::BasicTypes>(
      test_topic_, 10,
      [this](std::shared_ptr<const test_msgs::msg::BasicTypes> msg) {
        std::lock_guard<std::mutex> lk(received_mutex_);
        received_.push_back(msg->int32_value);
      });
    exec_.add_node(player_);
    exec_.add_node(client_node_);
    spin_thread_ = std::thread([this]() {exec_.spin();});
    ASSERT_TRUE(cli_play_->wait_for_service(5s));
    ASSERT_TRUE(
      wait_until_condition(
        [this]() {return sub_->get_publisher_count() > 0;}, std::chrono::seconds(5)));
  }

  void TearDown() override
  {
    player_->stop();
    exec_.cancel();
    if (spin_thread_.joinable()) {spin_thread_.join();}
  }

  /// Play the whole bag once, then call ~/play with the request and return what it published.
  std::vector<int32_t> replay(const Play::Request::SharedPtr & request)
  {
    EXPECT_TRUE(player_->play());
    EXPECT_TRUE(player_->wait_for_playback_to_finish(10s));
    // Let the last messages of the first playback arrive before forgetting them
    std::this_thread::sleep_for(300ms);
    {
      std::lock_guard<std::mutex> lk(received_mutex_);
      received_.clear();
    }
    auto future = cli_play_->async_send_request(request);
    EXPECT_EQ(future.wait_for(5s), std::future_status::ready);
    EXPECT_TRUE(future.get()->success);
    player_->wait_for_playback_to_start(5s);
    EXPECT_TRUE(player_->wait_for_playback_to_finish(10s));
    // Let the last messages arrive
    std::this_thread::sleep_for(300ms);
    std::lock_guard<std::mutex> lk(received_mutex_);
    return received_;
  }

  const std::string player_name_ = "rosbag2_player_for_test_play_range";
  const std::string test_topic_ = "/player_play_range_test_topic";
  std::shared_ptr<MockPlayer> player_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp::Client<Play>::SharedPtr cli_play_;
  rclcpp::Subscription<test_msgs::msg::BasicTypes>::SharedPtr sub_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::thread spin_thread_;
  std::mutex received_mutex_;
  std::vector<int32_t> received_;
};

TEST_F(PlayServiceRangeTest, play_applies_start_offset_and_zero_means_no_limit)
{
  // start_offset is an offset from the start of the bag; no duration or end time means no limit.
  auto request = std::make_shared<Play::Request>();
  request->start_offset.nanosec = 450000000;
  EXPECT_THAT(replay(request), ElementsAre(5, 6, 7, 8, 9));
}

TEST_F(PlayServiceRangeTest, play_with_playback_duration)
{
  auto request = std::make_shared<Play::Request>();
  request->start_offset.nanosec = 250000000;
  request->playback_duration.nanosec = 300000000;
  EXPECT_THAT(replay(request), ElementsAre(3, 4, 5));
}
