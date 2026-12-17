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

#include <gtest/gtest.h>

#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "rosbag2_performance_benchmarking/byte_producer.hpp"
#include "rosbag2_performance_benchmarking/message_queue.hpp"

using ByteArray = rosbag2_performance_benchmarking_msgs::msg::ByteArray;

class ByteProducerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  // Time it takes to produce `count` messages at `frequency` Hz.
  static double produce(unsigned int frequency, unsigned int count)
  {
    ProducerConfig config;
    config.frequency = frequency;
    config.max_count = count;
    config.message_size = 10;
    unsigned int produced = 0;
    ByteProducer producer(
      config, [] {}, [&produced](std::shared_ptr<ByteArray>) {++produced;}, [] {});
    const auto start = std::chrono::steady_clock::now();
    producer.run();
    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
    EXPECT_EQ(produced, count);
    return elapsed.count();
  }
};

// The producer must not send faster than the configured rate. It used to wait a whole number of
// milliseconds between messages, so 600 Hz waited 1 ms (1000 Hz) and 2000 Hz didn't wait at all.
TEST_F(ByteProducerTest, keeps_rates_that_are_not_a_whole_number_of_milliseconds)
{
  EXPECT_GE(produce(600, 120), 0.19);
  EXPECT_GE(produce(2000, 200), 0.095);
}

TEST(MessageQueueTest, holds_at_most_max_size_messages)
{
  ByteMessageQueue queue(2, "topic");
  for (int i = 0; i < 5; ++i) {
    queue.push(std::make_shared<ByteArray>());
  }
  EXPECT_EQ(queue.get_missed_elements_count(), 3u);
  queue.pop_and_return();
  queue.pop_and_return();
  EXPECT_TRUE(queue.is_empty());
}
