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
#include <future>
#include <memory>
#include <stdexcept>
#include <thread>

#include "rcl/time.h"
#include "rclcpp/clock.hpp"
#include "rosbag2_cpp/clocks/sim_time_player_clock.hpp"

using namespace testing;  // NOLINT
using namespace std::chrono_literals;  // NOLINT

namespace
{
// The tests never depend on how long a wall-clock wait takes. The sleeping thread is given a
// slice far longer than any test should run, so a wake-up that fails to arrive shows up as the
// call taking about this long instead of returning promptly.
constexpr auto kLongSlice = 60s;
constexpr auto kPromptly = 30s;
}  // namespace

class SimTimePlayerClockTest : public Test
{
public:
  SimTimePlayerClockTest()
  : ros_clock(std::make_shared<rclcpp::Clock>(RCL_ROS_TIME))
  {
    EXPECT_EQ(RCL_RET_OK, rcl_enable_ros_time_override(ros_clock->get_clock_handle()));
    set_sim_time(0);
  }

  void set_sim_time(int64_t nanoseconds)
  {
    ASSERT_EQ(
      RCL_RET_OK, rcl_set_ros_time_override(ros_clock->get_clock_handle(), nanoseconds));
  }

  static void wait_until_sleeping(rosbag2_cpp::SimTimePlayerClock & clock)
  {
    const auto give_up = std::chrono::steady_clock::now() + kPromptly;
    while (!clock.is_sleeping()) {
      ASSERT_LT(std::chrono::steady_clock::now(), give_up) << "clock never started sleeping";
      std::this_thread::yield();
    }
  }

  // Run clock.sleep_until(until) on another thread and report the result and how long it took.
  struct SleepResult
  {
    bool reached;
    std::chrono::steady_clock::duration elapsed;
  };

  static std::future<SleepResult> sleep_in_background(
    rosbag2_cpp::SimTimePlayerClock & clock, rcutils_time_point_value_t until)
  {
    return std::async(
      std::launch::async, [&clock, until]() {
        const auto begin = std::chrono::steady_clock::now();
        const bool reached = clock.sleep_until(until);
        return SleepResult{reached, std::chrono::steady_clock::now() - begin};
      });
  }

  std::shared_ptr<rclcpp::Clock> ros_clock;
};

TEST_F(SimTimePlayerClockTest, rejects_missing_or_non_ros_clock)
{
  EXPECT_THROW(rosbag2_cpp::SimTimePlayerClock(nullptr), std::invalid_argument);
  EXPECT_THROW(
    rosbag2_cpp::SimTimePlayerClock(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)),
    std::invalid_argument);
  EXPECT_THROW(
    rosbag2_cpp::SimTimePlayerClock(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME)),
    std::invalid_argument);
}

TEST_F(SimTimePlayerClockTest, now_follows_the_ros_clock)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock);

  EXPECT_EQ(clock.now(), 0);
  set_sim_time(1'500'000'000);
  EXPECT_EQ(clock.now(), 1'500'000'000);
  // Time may move backwards, the clock reports whatever the ROS clock says.
  set_sim_time(200);
  EXPECT_EQ(clock.now(), 200);
}

TEST_F(SimTimePlayerClockTest, ros_to_steady_is_relative_to_the_current_time)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock);
  set_sim_time(10'000'000'000);

  const auto before = std::chrono::steady_clock::now();
  const auto estimate = clock.ros_to_steady(12'000'000'000);
  const auto after = std::chrono::steady_clock::now();

  EXPECT_GE(estimate, before + 2s);
  EXPECT_LE(estimate, after + 2s);
}

TEST_F(SimTimePlayerClockTest, sleep_until_returns_true_when_time_already_reached)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock, kLongSlice);
  set_sim_time(5'000);

  const auto begin = std::chrono::steady_clock::now();
  EXPECT_TRUE(clock.sleep_until(5'000));
  EXPECT_TRUE(clock.sleep_until(4'000));
  EXPECT_LT(std::chrono::steady_clock::now() - begin, kPromptly);
  EXPECT_FALSE(clock.is_sleeping());
}

TEST_F(SimTimePlayerClockTest, sleep_until_returns_false_when_time_is_not_reached)
{
  // A stalled /clock must not block the caller for longer than one slice.
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock, 1ms);
  set_sim_time(1'000);

  EXPECT_FALSE(clock.sleep_until(2'000));
  EXPECT_FALSE(clock.is_sleeping());
}

TEST_F(SimTimePlayerClockTest, new_clock_sample_releases_sleep_until)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock, kLongSlice);
  set_sim_time(1'000);

  auto result = sleep_in_background(clock, 2'000);
  wait_until_sleeping(clock);
  set_sim_time(2'000);

  const auto outcome = result.get();
  EXPECT_TRUE(outcome.reached);
  EXPECT_LT(outcome.elapsed, kPromptly);
}

TEST_F(SimTimePlayerClockTest, clock_sample_before_the_target_does_not_release_sleep_until)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock, 200ms);
  set_sim_time(1'000);

  auto result = sleep_in_background(clock, 3'000);
  wait_until_sleeping(clock);
  set_sim_time(2'000);

  EXPECT_FALSE(result.get().reached);
}

TEST_F(SimTimePlayerClockTest, backwards_jump_wakes_sleep_until)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock, kLongSlice);
  set_sim_time(5'000);

  auto result = sleep_in_background(clock, 6'000);
  wait_until_sleeping(clock);
  set_sim_time(1'000);

  const auto outcome = result.get();
  EXPECT_FALSE(outcome.reached);
  EXPECT_LT(outcome.elapsed, kPromptly);
}

TEST_F(SimTimePlayerClockTest, wakeup_releases_sleep_until_while_the_clock_is_stalled)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock, kLongSlice);
  set_sim_time(1'000);

  auto result = sleep_in_background(clock, 2'000);
  wait_until_sleeping(clock);
  clock.wakeup();

  const auto outcome = result.get();
  EXPECT_FALSE(outcome.reached);
  EXPECT_LT(outcome.elapsed, kPromptly);
}

TEST_F(SimTimePlayerClockTest, wakeup_before_sleep_until_is_not_lost)
{
  // Covers stop() racing with the player entering sleep_until while /clock is stalled.
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock, kLongSlice);
  set_sim_time(1'000);

  clock.wakeup();
  const auto begin = std::chrono::steady_clock::now();
  EXPECT_FALSE(clock.sleep_until(2'000));
  EXPECT_LT(std::chrono::steady_clock::now() - begin, kPromptly);
}

TEST_F(SimTimePlayerClockTest, wakeup_is_consumed_by_one_sleep_until)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock, kLongSlice);
  set_sim_time(1'000);

  clock.wakeup();
  EXPECT_FALSE(clock.sleep_until(2'000));

  // The second call has to wait for a sample again instead of returning at once.
  auto result = sleep_in_background(clock, 2'000);
  wait_until_sleeping(clock);
  EXPECT_EQ(result.wait_for(50ms), std::future_status::timeout);
  set_sim_time(2'000);
  EXPECT_TRUE(result.get().reached);
}

TEST_F(SimTimePlayerClockTest, playback_controls_that_do_not_apply_are_inert)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock);

  EXPECT_DOUBLE_EQ(clock.get_rate(), 1.0);
  EXPECT_TRUE(clock.set_rate(1.0));
  EXPECT_FALSE(clock.set_rate(2.0));
  EXPECT_FALSE(clock.set_rate(0.5));
  EXPECT_FALSE(clock.set_rate(-1.0));
  EXPECT_DOUBLE_EQ(clock.get_rate(), 1.0);

  clock.pause();
  EXPECT_FALSE(clock.is_paused());
  clock.resume();
  EXPECT_FALSE(clock.is_paused());

  set_sim_time(7'000);
  clock.jump(100'000);
  clock.jump(rclcpp::Time(int64_t{100'000}, RCL_ROS_TIME));
  EXPECT_EQ(clock.now(), 7'000);
}

TEST_F(SimTimePlayerClockTest, jump_callbacks_are_registered_on_the_ros_clock)
{
  rosbag2_cpp::SimTimePlayerClock clock(ros_clock);
  set_sim_time(1'000);

  std::atomic<int> post_calls{0};
  rcl_jump_threshold_t threshold{};
  threshold.on_clock_change = false;
  threshold.min_forward.nanoseconds = 1;
  threshold.min_backward.nanoseconds = -1;
  auto handler = clock.create_jump_callback(
    nullptr, [&post_calls](const rcl_time_jump_t &) {++post_calls;}, threshold);
  ASSERT_NE(handler, nullptr);

  set_sim_time(2'000);
  set_sim_time(500);
  EXPECT_EQ(post_calls, 2);
}
