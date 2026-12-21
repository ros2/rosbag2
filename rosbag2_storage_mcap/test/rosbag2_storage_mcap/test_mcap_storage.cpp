// Copyright 2022, Foxglove Technologies. All rights reserved.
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

#include "rclcpp/qos.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rcutils/logging.h"
#include "rcutils/logging_macros.h"
#include "rcutils/time.h"
#include "rcutils/types/uint8_array.h"
#include "rmw/ret_types.h"
#include "rmw/serialized_message.h"
#include "rosbag2_storage/bag_metadata.hpp"
#include "rosbag2_storage/message_definition.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/storage_factory.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_storage/topic_metadata.hpp"
#include "rosbag2_test_common/temporary_directory_fixture.hpp"
#include "std_msgs/msg/string.hpp"

#include <gmock/gmock.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using namespace ::testing;  // NOLINT
using TemporaryDirectoryFixture = rosbag2_test_common::TemporaryDirectoryFixture;

class McapStorageTestFixture : public rosbag2_test_common::TemporaryDirectoryFixture
{
public:
  McapStorageTestFixture() = default;

  std::shared_ptr<rcutils_uint8_array_t> make_serialized_message(const std::string & message)
  {
    rclcpp::Serialization<std_msgs::msg::String> serialization;

    std_msgs::msg::String std_string_msg;
    std_string_msg.data = message;
    auto serialized_msg = std::make_shared<rclcpp::SerializedMessage>();
    serialization.serialize_message(&std_string_msg, serialized_msg.get());

    auto msg = new rcutils_uint8_array_t;
    *msg = serialized_msg->release_rcl_serialized_message();
    return std::shared_ptr<rcutils_uint8_array_t>(msg, [](rmw_serialized_message_t * msg) {
      EXPECT_EQ(rmw_serialized_message_fini(msg), RMW_RET_OK);
      delete msg;
    });
  }

  std::shared_ptr<rosbag2_storage::storage_interfaces::ReadWriteInterface> write_messages_to_mcap(
    std::vector<std::tuple<std::string, int64_t, rosbag2_storage::TopicMetadata,
                           rosbag2_storage::MessageDefinition>> & messages,
    std::shared_ptr<rosbag2_storage::storage_interfaces::ReadWriteInterface> rw_storage = nullptr)
  {
    if (nullptr == rw_storage) {
      rosbag2_storage::StorageFactory factory;
      rosbag2_storage::StorageOptions options;
      auto uri = std::filesystem::path(temporary_dir_path_) / "bag";
      options.uri = uri.generic_string();
      options.storage_id = "mcap";
      rw_storage = factory.open_read_write(options);
    }

    for (auto msg : messages) {
      const rosbag2_storage::TopicMetadata & topic_metadata = std::get<2>(msg);
      rw_storage->create_topic(topic_metadata, std::get<3>(msg));
      auto bag_message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
      bag_message->serialized_data = make_serialized_message(std::get<0>(msg));
      bag_message->recv_timestamp = std::get<1>(msg);
      bag_message->topic_name = topic_metadata.name;
      EXPECT_TRUE(rw_storage->write_message(bag_message));
    }
    return rw_storage;
  }
};

namespace rosbag2_storage
{
bool operator==(const TopicInformation & lhs, const TopicInformation & rhs)
{
  return lhs.topic_metadata == rhs.topic_metadata && lhs.message_count == rhs.message_count;
}
}  // namespace rosbag2_storage

TEST_F(McapStorageTestFixture, can_store_and_read_metadata_correctly)
{
  const std::string storage_id = "mcap";
  auto uri = (std::filesystem::path(temporary_dir_path_) / "rosbag").generic_string();
  auto expected_bag = std::filesystem::path(temporary_dir_path_) / "rosbag.mcap";
  const rosbag2_storage::MessageDefinition definition = {"std_msgs/msg/String", "ros2msg",
                                                         "string data", ""};

  std::vector<std::string> string_messages = {"first message", "second message", "third message"};
  std::vector<std::string> topics = {"topic1", "topic2"};

  rosbag2_storage::TopicMetadata topic_metadata_1 = {0,     topics[0],        "std_msgs/msg/String",
                                                     "cdr", {rclcpp::QoS(1)}, "type_hash1"};
  rosbag2_storage::TopicMetadata topic_metadata_2 = {0,     topics[1],        "std_msgs/msg/String",
                                                     "cdr", {rclcpp::QoS(2)}, "type_hash2"};

  std::vector<std::tuple<std::string, int64_t, rosbag2_storage::TopicMetadata,
                         rosbag2_storage::MessageDefinition>>
    messages = {
      std::make_tuple(string_messages[0], static_cast<int64_t>(1e9), topic_metadata_1, definition),
      std::make_tuple(string_messages[1], static_cast<int64_t>(2e9), topic_metadata_1, definition),
      std::make_tuple(string_messages[2], static_cast<int64_t>(3e9), topic_metadata_2, definition),
    };

  rosbag2_storage::StorageFactory factory;
  rosbag2_storage::StorageOptions options;
  options.uri = uri;
  options.storage_id = storage_id;

  {
    auto writer = factory.open_read_write(options);
    writer->create_topic({0u, "topic1", "type1", "rmw1", {rclcpp::QoS(1)}, "type_hash1"}, {});
    writer->create_topic({0u, "topic2", "type2", "rmw2", {rclcpp::QoS(2)}, "type_hash2"}, {});
    (void)write_messages_to_mcap(messages, writer);
    auto metadata = writer->get_metadata();
    metadata.ros_distro = "rolling";
    metadata.custom_data["key1"] = "value1";
    writer->update_metadata(metadata);
  }

  options.uri = expected_bag.generic_string();
  options.storage_id = storage_id;
  auto reader = factory.open_read_only(options);
  const auto metadata = reader->get_metadata();

  EXPECT_THAT(metadata.storage_identifier, Eq("mcap"));
  EXPECT_THAT(metadata.relative_file_paths, ElementsAreArray({expected_bag.generic_string()}));

  EXPECT_THAT(metadata.topics_with_message_count,
              UnorderedElementsAreArray({
                rosbag2_storage::TopicInformation{
                  rosbag2_storage::TopicMetadata{
                    2u, "topic2", "type2", "rmw2", {rclcpp::QoS(2)}, "type_hash2"},
                  1u},
                rosbag2_storage::TopicInformation{
                  rosbag2_storage::TopicMetadata{
                    1u, "topic1", "type1", "rmw1", {rclcpp::QoS(1)}, "type_hash1"},
                  2u},
              }));
  EXPECT_THAT(metadata.message_count, Eq(3u));

  const auto current_distro = "rolling";
  EXPECT_EQ(metadata.ros_distro, current_distro);

  EXPECT_THAT(
    metadata.starting_time,
    Eq(std::chrono::time_point<std::chrono::high_resolution_clock>(std::chrono::seconds(1))));
  EXPECT_THAT(metadata.duration, Eq(std::chrono::seconds(2)))
    << "metadata.duration=" << metadata.duration.count();

  EXPECT_EQ(metadata.custom_data.size(), 1);
  EXPECT_THAT(metadata.custom_data,
              UnorderedElementsAreArray({std::pair<std::string, std::string>("key1", "value1")}));
}

TEST_F(TemporaryDirectoryFixture, can_write_and_read_basic_mcap_file)
{
  auto uri = std::filesystem::path(temporary_dir_path_) / "bag";
  auto expected_bag = std::filesystem::path(temporary_dir_path_) / "bag.mcap";
  const int64_t timestamp_nanos = 100;  // arbitrary value
  rcutils_time_point_value_t time_stamp{timestamp_nanos};
  const std::string topic_name = "test_topic";
  const std::string message_data = "Test Message 1";
  const std::string storage_id = "mcap";
  const rosbag2_storage::MessageDefinition definition = {"std_msgs/msg/String", "ros2msg",
                                                         "string data", ""};
  rclcpp::Serialization<std_msgs::msg::String> serialization;
  rosbag2_storage::StorageFactory factory;

  {
    rosbag2_storage::TopicMetadata topic_metadata;
    topic_metadata.name = topic_name;
    topic_metadata.type = "std_msgs/msg/String";
    topic_metadata.serialization_format = "cdr";
    topic_metadata.offered_qos_profiles = {rclcpp::QoS(1)};
    topic_metadata.type_description_hash = "type_hash1";

    std_msgs::msg::String msg;
    msg.data = message_data;

    rosbag2_storage::StorageOptions options;
    options.uri = uri.generic_string();
    options.storage_id = storage_id;
    auto writer = factory.open_read_write(options);
    writer->create_topic(topic_metadata, definition);

    auto serialized_msg = std::make_shared<rclcpp::SerializedMessage>();
    serialization.serialize_message(&msg, serialized_msg.get());

    // This is really kludgy, it's due to a mismatch between types in the rclcpp serialization API
    // and the historical Foxy serialized APIs. Prevents the hacked shared ptr from deleting the
    // data that `serialized_bag_msg` should reasonably expect to continue existing.
    // For this example it wouldn't matter, but in case anybody extends this test, it's for safety.
    auto serialized_bag_msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
    serialized_bag_msg->serialized_data = std::shared_ptr<rcutils_uint8_array_t>(
      const_cast<rcutils_uint8_array_t *>(&serialized_msg->get_rcl_serialized_message()),
      [](rcutils_uint8_array_t * /* data */) {});
    serialized_bag_msg->recv_timestamp = time_stamp;
    serialized_bag_msg->topic_name = topic_name;
    EXPECT_TRUE(writer->write_message(serialized_bag_msg));
  }
  EXPECT_TRUE(std::filesystem::is_regular_file(expected_bag));
  {
    rosbag2_storage::StorageOptions options;
    options.uri = expected_bag.generic_string();
    options.storage_id = storage_id;
    auto reader = factory.open_read_only(options);
    auto topics_and_types = reader->get_all_topics_and_types();

    EXPECT_THAT(topics_and_types,
                ElementsAreArray({rosbag2_storage::TopicMetadata{
                  1u, topic_name, "std_msgs/msg/String", "cdr", {rclcpp::QoS(1)}, "type_hash1"}}));

    const auto metadata = reader->get_metadata();

    EXPECT_THAT(metadata.storage_identifier, Eq("mcap"));
    EXPECT_THAT(metadata.relative_file_paths, ElementsAreArray({expected_bag.generic_string()}));
    EXPECT_THAT(metadata.topics_with_message_count,
                ElementsAreArray({rosbag2_storage::TopicInformation{
                  rosbag2_storage::TopicMetadata{
                    1u, topic_name, "std_msgs/msg/String", "cdr", {rclcpp::QoS(1)}, "type_hash1"},
                  1u}}));
    EXPECT_THAT(metadata.message_count, Eq(1u));

    EXPECT_TRUE(reader->has_next());

    std_msgs::msg::String msg;
    auto serialized_bag_msg = reader->read_next();
    EXPECT_EQ(serialized_bag_msg->topic_name, topic_name);
    EXPECT_EQ(serialized_bag_msg->serialization_format, "cdr");
    rclcpp::SerializedMessage extracted_serialized_msg(*serialized_bag_msg->serialized_data);
    serialization.deserialize_message(&extracted_serialized_msg, &msg);
    EXPECT_EQ(msg.data, message_data);
    std::vector<rosbag2_storage::MessageDefinition> definitions;
    reader->get_all_message_definitions(definitions);
    EXPECT_THAT(definitions, ElementsAreArray({definition}));
  }
}

TEST_F(TemporaryDirectoryFixture, can_write_mcap_with_zstd_configured_from_yaml)
{
  auto uri = std::filesystem::path(temporary_dir_path_) / "bag";
  auto expected_bag = std::filesystem::path(temporary_dir_path_) / "bag.mcap";
  const int64_t timestamp_nanos = 100;  // arbitrary value
  rcutils_time_point_value_t time_stamp{timestamp_nanos};
  const std::string topic_name = "test_topic";
  const std::string message_data = "Test Message 1";
  const std::string storage_id = "mcap";
  const std::string config_path = _TEST_RESOURCES_DIR_PATH;
  const rosbag2_storage::MessageDefinition definition = {"std_msgs/msg/String", "ros2msg",
                                                         "string data", ""};
  rclcpp::Serialization<std_msgs::msg::String> serialization;

  {
    rosbag2_storage::StorageOptions options;
    options.uri = uri.generic_string();
    options.storage_id = storage_id;
    options.storage_config_uri = config_path + "/mcap_writer_options_zstd.yaml";
    rosbag2_storage::TopicMetadata topic_metadata;
    topic_metadata.name = topic_name;
    topic_metadata.type = "std_msgs/msg/String";
    topic_metadata.serialization_format = "cdr";

    std_msgs::msg::String msg;
    msg.data = message_data;

    rosbag2_storage::StorageFactory factory;
    auto writer = factory.open_read_write(options);
    writer->create_topic(topic_metadata, definition);

    auto serialized_msg = std::make_shared<rclcpp::SerializedMessage>();
    serialization.serialize_message(&msg, serialized_msg.get());

    // This is really kludgy, it's due to a mismatch between types in the rclcpp serialization API
    // and the historical Foxy serialized APIs. Prevents the hacked shared ptr from deleting the
    // data that `serialized_bag_msg` should reasonably expect to continue existing.
    // For this example it wouldn't matter, but in case anybody extends this test, it's for safety.
    auto serialized_bag_msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
    serialized_bag_msg->serialized_data = std::shared_ptr<rcutils_uint8_array_t>(
      const_cast<rcutils_uint8_array_t *>(&serialized_msg->get_rcl_serialized_message()),
      [](rcutils_uint8_array_t * /* data */) {});
    serialized_bag_msg->recv_timestamp = time_stamp;
    serialized_bag_msg->topic_name = topic_name;
    EXPECT_TRUE(writer->write_message(serialized_bag_msg));
    EXPECT_TRUE(writer->write_message(serialized_bag_msg));
    EXPECT_TRUE(std::filesystem::is_regular_file(expected_bag));
  }
  {
    rosbag2_storage::StorageOptions options;
    options.uri = expected_bag.generic_string();
    options.storage_id = storage_id;

    rosbag2_storage::StorageFactory factory;
    auto reader = factory.open_read_only(options);
    EXPECT_TRUE(reader->has_next());

    std_msgs::msg::String msg;
    auto serialized_bag_msg = reader->read_next();
    EXPECT_EQ(serialized_bag_msg->topic_name, topic_name);
    EXPECT_EQ(serialized_bag_msg->serialization_format, "cdr");
    rclcpp::SerializedMessage extracted_serialized_msg(*serialized_bag_msg->serialized_data);
    serialization.deserialize_message(&extracted_serialized_msg, &msg);
    EXPECT_EQ(msg.data, message_data);
    std::vector<rosbag2_storage::MessageDefinition> definitions;
    reader->get_all_message_definitions(definitions);
    EXPECT_THAT(definitions, ElementsAreArray({definition}));
  }
}

namespace
{
// Messages logged while a LogCapture exists.
std::vector<std::string> g_log_messages;

void capture_log(const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
                 const char * format, va_list * args)
{
  char buffer[1024];
  va_list args_copy;
  va_copy(args_copy, *args);
  vsnprintf(buffer, sizeof(buffer), format, args_copy);
  va_end(args_copy);
  g_log_messages.emplace_back(buffer);
}

class LogCapture
{
public:
  LogCapture()
  {
    EXPECT_EQ(RCUTILS_RET_OK, rcutils_logging_initialize());
    previous_handler_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(capture_log);
    g_log_messages.clear();
  }
  ~LogCapture()
  {
    rcutils_logging_set_output_handler(previous_handler_);
  }

  bool contains(const std::string & text) const
  {
    for (const auto & message : g_log_messages) {
      if (message.find(text) != std::string::npos) {
        return true;
      }
    }
    return false;
  }

private:
  rcutils_logging_output_handler_t previous_handler_;
};

std::shared_ptr<rosbag2_storage::storage_interfaces::ReadWriteInterface> open_with_config(
  const std::filesystem::path & dir, const std::string & config_file)
{
  rosbag2_storage::StorageOptions options;
  options.uri = (dir / "bag").generic_string();
  options.storage_id = "mcap";
  options.storage_config_uri = std::string(_TEST_RESOURCES_DIR_PATH) + "/" + config_file;
  rosbag2_storage::StorageFactory factory;
  return factory.open_read_write(options);
}
}  // namespace

TEST_F(TemporaryDirectoryFixture, storage_config_warns_about_unknown_keys)
{
  LogCapture log;
  auto writer = open_with_config(temporary_dir_path_, "mcap_writer_options_unknown_key.yaml");
  EXPECT_NE(writer, nullptr);
  EXPECT_TRUE(log.contains("Ignoring unknown key 'compresion'"));
}

TEST_F(TemporaryDirectoryFixture, storage_config_with_only_known_keys_does_not_warn)
{
  LogCapture log;
  auto writer = open_with_config(temporary_dir_path_, "mcap_writer_options_zstd.yaml");
  EXPECT_NE(writer, nullptr);
  EXPECT_FALSE(log.contains("unknown key"));
}

TEST_F(TemporaryDirectoryFixture, storage_config_invalid_value_lists_valid_values)
{
  LogCapture log;
  auto writer = open_with_config(temporary_dir_path_, "mcap_writer_options_invalid_value.yaml");
  EXPECT_EQ(writer, nullptr);
  EXPECT_TRUE(log.contains("invalid value 'zstd', valid values are: None, Lz4, Zstd"));
}
