// Copyright 2020-2021, Robotec.ai sp. z o.o.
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

#include <chrono>
#include <cstddef>
#include <exception>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rosbag2_performance_benchmarking/byte_producer.hpp"
#include "rosbag2_performance_benchmarking/config_utils.hpp"
#include "rosbag2_performance_benchmarking/publisher_group_config.hpp"
#include "rosbag2_performance_benchmarking/thread_pool.hpp"

#include "msg_utils/message_producer.hpp"
#include "msg_utils/message_producer_factory.hpp"

#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/utilities.hpp"

class BenchmarkPublishers : public rclcpp::Node
{
public:
  explicit BenchmarkPublishers(const std::string & name)
  : rclcpp::Node(name)
  {
    create_benchmark_producers();
    wait_for_subscriptions();
  }

  void run()
  {
    thread_pool_.start(number_of_threads_);

    for (auto & producer : producers_) {
      const auto finished_future = producer->promise_finished.get_future();
      // Stop waiting on shutdown (Ctrl+C or SIGTERM).
      while (rclcpp::ok() &&
        finished_future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready)
      {
      }
    }

    // Let running parent benchmark_launch.py know that producers finished
    RCLCPP_INFO(get_logger(), "Producer threads finished");
    thread_pool_.terminate();
    // Wait for 1 second to let benchmark_launch.py measure CPU load
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }

private:
  struct BenchmarkProducer
  {
    std::shared_ptr<msg_utils::ProducerBase> msg_producer;
    std::promise<void> promise_finished;
    std::chrono::microseconds period{0};
    size_t produced_messages = 0;
    size_t max_messages = 0;

    void produce()
    {
      this->msg_producer->produce();
      ++this->produced_messages;
    }
  };

  void wait_for_subscriptions()
  {
    if (config_utils::wait_for_subscriptions_from_node_parameters(*this)) {
      for (const auto & producer : producers_) {
        producer->msg_producer->wait_for_matched();
      }
    }
  }

  void create_benchmark_producers()
  {
    const auto configurations = config_utils::publisher_groups_from_node_parameters(*this);

    if (configurations.empty()) {
      RCLCPP_ERROR(get_logger(), "No publishers/producers found in node parameters");
      return;
    }

    const std::string node_name(get_fully_qualified_name());
    const auto when_to_start = std::chrono::high_resolution_clock::now() + std::chrono::seconds(1);

    size_t total_producers_number = 0U;
    for (auto & config : configurations) {
      for (unsigned int i = 0; i < config.count; ++i) {
        const std::string topic = node_name + "/" + config.topic_root + "_" + std::to_string(i + 1);
        auto producer = create_benchmark_producer(topic, config, when_to_start);
        producers_.push_back(producer);
        total_producers_number++;
      }
    }

    number_of_threads_ = config_utils::get_number_of_threads_from_node_parameters(*this);
    // by default the number of threads is equal to the number of producers
    if (number_of_threads_ == 0) {
      number_of_threads_ = total_producers_number;
    }
  }

  std::shared_ptr<BenchmarkProducer> create_benchmark_producer(
    std::string topic,
    const PublisherGroupConfig & config,
    std::chrono::time_point<std::chrono::high_resolution_clock> initial_time)
  {
    const auto & producer_config = config.producer_config;
    auto producer = std::make_shared<BenchmarkProducer>();

    producer->msg_producer = msg_utils::create(producer_config.message_type, *this, topic, config);
    producer->max_messages = producer_config.max_count;
    // Note: The std::chrono::microseconds::period::den == 1,000,000
    producer->period = std::chrono::microseconds(producer_config.frequency ?
      std::chrono::microseconds::period::den / producer_config.frequency : 1);

    if (producer->max_messages > 0) {
      thread_pool_.queue(
        [this, initial_time, producer] {
          producer_job(initial_time, producer);
        });
    } else {
      // Nothing to publish, so this producer is already finished.
      producer->promise_finished.set_value();
    }

    return producer;
  }

  void producer_job(
    std::chrono::time_point<std::chrono::high_resolution_clock> when,
    std::shared_ptr<BenchmarkProducer> producer)
  {
    std::this_thread::sleep_until(when);
    if (!rclcpp::ok()) {
      producer->promise_finished.set_value();
      return;
    }
    producer->produce();

    if (producer->produced_messages < producer->max_messages) {
      thread_pool_.queue(
        [this, next_timestamp = when + producer->period,
        producer] {
          producer_job(next_timestamp, producer);
        });
    } else {
      producer->promise_finished.set_value();
    }
  }

  ThreadPool thread_pool_;
  size_t number_of_threads_;
  std::vector<std::shared_ptr<BenchmarkProducer>> producers_;
};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  std::shared_ptr<BenchmarkPublishers> publishers_node;
  try {
    publishers_node = std::make_shared<BenchmarkPublishers>(
      "rosbag2_performance_benchmarking_node");
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("benchmark_publishers"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(publishers_node);

  // The benchmark has its own control loop but uses spinning for parameters
  std::thread spin_thread([&executor]() {executor.spin();});
  publishers_node->run();
  RCLCPP_INFO(publishers_node->get_logger(), "Benchmark terminated");
  rclcpp::shutdown();
  spin_thread.join();

  return 0;
}
