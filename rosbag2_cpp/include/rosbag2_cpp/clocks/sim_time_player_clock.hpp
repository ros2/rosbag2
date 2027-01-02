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

#ifndef ROSBAG2_CPP__CLOCKS__SIM_TIME_PLAYER_CLOCK_HPP_
#define ROSBAG2_CPP__CLOCKS__SIM_TIME_PLAYER_CLOCK_HPP_

#include <chrono>
#include <memory>

#include "rcl/time.h"
#include "rclcpp/clock.hpp"
#include "rclcpp/time.hpp"
#include "rcutils/time.h"
#include "rosbag2_cpp/clocks/player_clock.hpp"
#include "rosbag2_cpp/visibility_control.hpp"

namespace rosbag2_cpp
{

class SimTimePlayerClockImpl;

/**
 * Version of the PlayerClock interface that follows an external ROS time source (usually the
 * /clock topic published by a simulator) instead of a steady clock.
 *
 * The clock does not subscribe to anything itself. It wraps an `rclcpp::Clock` of type
 * RCL_ROS_TIME, typically the clock of a node that has `use_sim_time` set, and relies on that
 * node's time source to feed it. Until the first sample arrives the wrapped clock reports 0.
 *
 * Time is owned by the external source, so the controls that only make sense when the player
 * owns time are inert: the rate is fixed at 1.0, pause and resume do nothing, and jump does
 * nothing. The caller is expected to reject those requests before they reach the clock.
 */
class SimTimePlayerClock : public PlayerClock
{
public:
  /**
   * Constructor.
   *
   * \param ros_clock Clock of type RCL_ROS_TIME with ROS time override enabled, which is the
   *   state a node with `use_sim_time` leaves its clock in. With the override disabled the
   *   wrapped clock reports system time.
   * \param max_wait_slice Longest time a single `sleep_until` call blocks. A call returns false
   *   at the end of the slice when the target time was not reached, so the caller can re-check
   *   its own stop conditions while /clock is stalled or missing.
   * \throws std::invalid_argument if `ros_clock` is null or is not of type RCL_ROS_TIME.
   */
  ROSBAG2_CPP_PUBLIC
  explicit SimTimePlayerClock(
    rclcpp::Clock::SharedPtr ros_clock,
    std::chrono::milliseconds max_wait_slice = std::chrono::milliseconds{100});

  ROSBAG2_CPP_PUBLIC
  virtual ~SimTimePlayerClock();

  /// Current time of the wrapped ROS clock.
  ROSBAG2_CPP_PUBLIC
  rcutils_time_point_value_t now() const override;

  /**
   * Best-effort conversion to a steady time point, assuming ROS time advances at the pace of
   * the steady clock. The external source gives no guarantee about this, so use the result
   * only as an estimate.
   */
  ROSBAG2_CPP_PUBLIC
  std::chrono::steady_clock::time_point
  ros_to_steady(rcutils_time_point_value_t ros_time) const override;

  /**
   * Block the current thread until ROS time reaches `until`, a new clock sample arrives,
   * `wakeup` is called, or the maximum wait slice elapses, whichever comes first.
   *
   * \return true if ROS time has reached `until`, false otherwise. A `wakeup` that arrives while
   *   no thread is sleeping makes the next call return false once.
   */
  ROSBAG2_CPP_PUBLIC
  bool sleep_until(rcutils_time_point_value_t until) override;

  ROSBAG2_CPP_PUBLIC
  bool sleep_until(rclcpp::Time until) override;

  ROSBAG2_CPP_PUBLIC
  bool is_sleeping() override;

  ROSBAG2_CPP_PUBLIC
  void wakeup() override;

  /// The rate cannot be changed. Return true only for 1.0, which is the rate time already has.
  ROSBAG2_CPP_PUBLIC
  bool set_rate(double rate) override;

  /// Always 1.0.
  ROSBAG2_CPP_PUBLIC
  double get_rate() const override;

  /// No effect, the external time source cannot be paused.
  ROSBAG2_CPP_PUBLIC
  void pause() override;

  /// No effect, the external time source cannot be paused.
  ROSBAG2_CPP_PUBLIC
  void resume() override;

  /// Always false.
  ROSBAG2_CPP_PUBLIC
  bool is_paused() const override;

  /// No effect, the external time source cannot be moved.
  ROSBAG2_CPP_PUBLIC
  void jump(rcutils_time_point_value_t time_point) override;

  /// No effect, the external time source cannot be moved.
  ROSBAG2_CPP_PUBLIC
  void jump(rclcpp::Time time) override;

  /// Forwarded to the wrapped ROS clock.
  ROSBAG2_CPP_PUBLIC
  rclcpp::JumpHandler::SharedPtr create_jump_callback(
    rclcpp::JumpHandler::pre_callback_t pre_callback,
    rclcpp::JumpHandler::post_callback_t post_callback,
    const rcl_jump_threshold_t & threshold) override;

private:
  std::unique_ptr<SimTimePlayerClockImpl> impl_;
};

}  // namespace rosbag2_cpp

#endif  // ROSBAG2_CPP__CLOCKS__SIM_TIME_PLAYER_CLOCK_HPP_
