// Copyright 2022 Apex.AI, Inc.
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

#ifndef MSG_UTILS__MESSAGE_PRODUCER_HPP_
#define MSG_UTILS__MESSAGE_PRODUCER_HPP_

#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <stdexcept>
#include <thread>

#include "helpers.hpp"
#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rclcpp/utilities.hpp"
#include "rosbag2_performance_benchmarking/publisher_group_config.hpp"
#include "rosbag2_performance_benchmarking_msgs/msg/byte_array.hpp"
#include "rosidl_runtime_cpp/traits.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace msg_utils
{
class ProducerBase
{
public:
  virtual ~ProducerBase() = default;
  virtual void produce() = 0;
  virtual void wait_for_matched() = 0;
};

class GenericProducer : public ProducerBase
{
public:
  GenericProducer(
    rclcpp::Node & node, const std::string & topic,
    const std::string & topic_type, const PublisherGroupConfig & config);

  void produce() override;
  void wait_for_matched() override;

protected:
  rclcpp::SerializedMessage serialized_msg_;

private:
  std::shared_ptr<rclcpp::GenericPublisher> publisher_;
};

template<typename T>
class MessageProducer final : public GenericProducer
{
public:
  MessageProducer(rclcpp::Node & node, std::string topic, const PublisherGroupConfig & config);

private:
  static void resize(T & message, size_t size);
};

inline GenericProducer::GenericProducer(
  rclcpp::Node & node, const std::string & topic,
  const std::string & topic_type, const PublisherGroupConfig & config)
: publisher_(node.create_generic_publisher(topic, topic_type, config.qos))
{
}

template<typename T>
MessageProducer<T>::MessageProducer(
  rclcpp::Node & node, std::string topic,
  const PublisherGroupConfig & config)
: GenericProducer(node, topic, rosidl_generator_traits::name<T>(), config)
{
  T message;
  if (config.producer_config.message_size > 0) {
    resize(message, config.producer_config.message_size);
  }
  rclcpp::Serialization<T> serializer;
  serializer.serialize_message(&message, &serialized_msg_);
}

inline void GenericProducer::wait_for_matched()
{
  const double max_subscription_wait_time = 5.0;
  auto start_time = std::chrono::high_resolution_clock::now();
  while (publisher_->get_subscription_count() == 0U) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto current_time = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = current_time - start_time;
    if (elapsed.count() >= max_subscription_wait_time) {
      throw std::runtime_error("Waited too long for subscription");
    }
  }
}

inline void GenericProducer::produce()
{
  if (!rclcpp::ok()) {
    return;
  }
  publisher_->publish(serialized_msg_);
}

template<typename T>
void MessageProducer<T>::resize(T &, size_t size)
{
  (void)size;
  throw std::runtime_error(
          "Resize not implemented for type: " +
          std::string(rosidl_generator_traits::data_type<T>()));
}

template<>
inline void MessageProducer<rosbag2_performance_benchmarking_msgs::msg::ByteArray>::resize(
  rosbag2_performance_benchmarking_msgs::msg::ByteArray & message, size_t size)
{
  helpers::generate_data(message, size);
}

template<>
inline void MessageProducer<sensor_msgs::msg::Image>::resize(
  sensor_msgs::msg::Image & message, size_t size)
{
  helpers::generate_data(message, size);
}

template<>
inline void MessageProducer<sensor_msgs::msg::PointCloud2>::resize(
  sensor_msgs::msg::PointCloud2 & message, size_t size)
{
  helpers::generate_data(message, size);
}

}  // namespace msg_utils

#endif  // MSG_UTILS__MESSAGE_PRODUCER_HPP_
