// Copyright 2024 Sony Group Corporation.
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
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/executors.hpp"
#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp/utilities.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_transport/reader_writer_factory.hpp"

using namespace std::chrono_literals;

class SimpleBagReader : public rclcpp::Node
{
public:
  explicit SimpleBagReader(const std::string & bag_filename)
  : Node("simple_bag_reader")
  {
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = bag_filename;
    reader_ = rosbag2_transport::ReaderWriterFactory::make_reader(storage_options);
    reader_->open(storage_options);

    // Publish /chatter with the type it was recorded with.
    std::string type;
    for (const auto & topic : reader_->get_all_topics_and_types()) {
      if (topic.name == "/chatter") {
        type = topic.type;
      }
    }
    if (type.empty()) {
      throw std::runtime_error("The bag has no /chatter topic");
    }
    publisher_ = this->create_generic_publisher("chatter", type, 10);

    timer_ = this->create_wall_timer(
      100ms,
      [this]() {return this->timer_callback();}
    );
  }

private:
  void timer_callback()
  {
    while (reader_->has_next()) {
      rosbag2_storage::SerializedBagMessageSharedPtr msg = reader_->read_next();

      if (msg->topic_name != "/chatter") {
        continue;
      }
      rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);
      std::cout << "Publish serialized data to " << msg->topic_name << ".\n";
      publisher_->publish(serialized_msg);
      return;
    }
    std::cout << "No more messages, stopping.\n";
    rclcpp::shutdown();
  }
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<rclcpp::GenericPublisher> publisher_;

  std::unique_ptr<rosbag2_cpp::Reader> reader_;
};

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "Usage: " << argv[0] << " <bag>" << std::endl;
    return 1;
  }
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimpleBagReader>(argv[1]));
  rclcpp::shutdown();
  return 0;
}
