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

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

#include "rosbag2_cpp/clocks/sim_time_player_clock.hpp"

namespace rosbag2_cpp
{

class SimTimePlayerClockImpl
{
public:
  SimTimePlayerClockImpl(rclcpp::Clock::SharedPtr clock, std::chrono::milliseconds slice)
  : ros_clock(std::move(clock)), max_wait_slice(slice)
  {
    // Any change of ROS time, forwards or backwards, ends the current wait early so that the
    // caller does not have to wait for the end of the slice to notice a new sample.
    rcl_jump_threshold_t threshold{};
    threshold.on_clock_change = true;
    threshold.min_forward.nanoseconds = 1;
    threshold.min_backward.nanoseconds = -1;
    jump_handler = ros_clock->create_jump_callback(
      nullptr,
      [this](const rcl_time_jump_t &) noexcept {on_time_change();},
      threshold);
  }

  void on_time_change()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++time_changes;
    }
    cv.notify_all();
  }

  const rclcpp::Clock::SharedPtr ros_clock;
  const std::chrono::milliseconds max_wait_slice;

  std::mutex mutex;
  std::condition_variable cv;
  // Incremented on every change of ROS time. A waiter compares it with the value it saw before
  // it read the time, so a sample that lands in between cannot be missed.
  uint64_t time_changes = 0;
  bool sleeping = false;
  bool wake_up = false;
  // Declared last so that it is destroyed first, before the members the callback touches.
  rclcpp::JumpHandler::SharedPtr jump_handler;
};

SimTimePlayerClock::SimTimePlayerClock(
  rclcpp::Clock::SharedPtr ros_clock, std::chrono::milliseconds max_wait_slice)
{
  if (ros_clock == nullptr || ros_clock->get_clock_type() != RCL_ROS_TIME) {
    throw std::invalid_argument("SimTimePlayerClock requires a clock of type RCL_ROS_TIME.");
  }
  impl_ = std::make_unique<SimTimePlayerClockImpl>(std::move(ros_clock), max_wait_slice);
}

SimTimePlayerClock::~SimTimePlayerClock() = default;

rcutils_time_point_value_t SimTimePlayerClock::now() const
{
  return impl_->ros_clock->now().nanoseconds();
}

std::chrono::steady_clock::time_point
SimTimePlayerClock::ros_to_steady(rcutils_time_point_value_t ros_time) const
{
  return std::chrono::steady_clock::now() + std::chrono::nanoseconds(ros_time - now());
}

bool SimTimePlayerClock::sleep_until(rcutils_time_point_value_t until)
{
  uint64_t changes_seen;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    changes_seen = impl_->time_changes;
    impl_->sleeping = true;
  }

  // The time is read without holding the mutex, which keeps the lock order trivial: nothing is
  // called while the mutex is held except the condition variable itself.
  if (now() < until) {
    std::unique_lock<std::mutex> lock(impl_->mutex);
    impl_->cv.wait_for(
      lock, impl_->max_wait_slice, [this, changes_seen]() {
        return impl_->wake_up || impl_->time_changes != changes_seen;
      });
  }

  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->sleeping = false;
    impl_->wake_up = false;
  }
  return now() >= until;
}

bool SimTimePlayerClock::sleep_until(rclcpp::Time until)
{
  return sleep_until(until.nanoseconds());
}

bool SimTimePlayerClock::is_sleeping()
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->sleeping;
}

void SimTimePlayerClock::wakeup()
{
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->wake_up = true;
  }
  impl_->cv.notify_all();
}

bool SimTimePlayerClock::set_rate(double rate)
{
  return rate == 1.0;
}

double SimTimePlayerClock::get_rate() const
{
  return 1.0;
}

void SimTimePlayerClock::pause() {}

void SimTimePlayerClock::resume() {}

bool SimTimePlayerClock::is_paused() const
{
  return false;
}

void SimTimePlayerClock::jump(rcutils_time_point_value_t) {}

void SimTimePlayerClock::jump(rclcpp::Time) {}

rclcpp::JumpHandler::SharedPtr SimTimePlayerClock::create_jump_callback(
  rclcpp::JumpHandler::pre_callback_t pre_callback,
  rclcpp::JumpHandler::post_callback_t post_callback,
  const rcl_jump_threshold_t & threshold)
{
  return impl_->ros_clock->create_jump_callback(pre_callback, post_callback, threshold);
}

}  // namespace rosbag2_cpp
