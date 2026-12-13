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

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "composition_interfaces/srv/load_node.hpp"
#include "composition_interfaces/srv/unload_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp_components/component_manager_isolated.hpp"
#include "rcpputils/scope_exit.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_interfaces/srv/record.hpp"
#include "rosbag2_interfaces/srv/resume.hpp"
#include "rosbag2_storage/storage_filter.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_storage/topic_metadata.hpp"
#include "rosbag2_test_common/bag_files_helpers.hpp"
#include "rosbag2_test_common/process_execution_helpers.hpp"
#include "rosbag2_test_common/publication_manager.hpp"
#include "rosbag2_test_common/subscription_manager.hpp"
#include "rosbag2_test_common/temporary_directory_fixture.hpp"
#include "rosbag2_test_common/tested_storage_ids.hpp"
#include "rosbag2_test_common/wait_for.hpp"
#include "test_msgs/msg/basic_types.hpp"

using namespace ::testing;  // NOLINT
using namespace std::chrono_literals;  // NOLINT
using namespace rosbag2_test_common;  // NOLINT

namespace fs = std::filesystem;

namespace
{
constexpr char kTopic[] = "/test_topic";
constexpr size_t kNumMessages = 5;

/// QoS used to write the test bag and to subscribe to the played messages. Transient local
/// keeps the played messages available for a subscription matched late on the player side.
rclcpp::QoS played_topic_qos()
{
  return rclcpp::QoS{kNumMessages}.reliable().transient_local();
}

/// Test message number i: int32_value is used to check content and order after a round trip.
test_msgs::msg::BasicTypes make_message(size_t i)
{
  test_msgs::msg::BasicTypes msg;
  msg.int32_value = static_cast<int32_t>(100 + i);
  return msg;
}

std::vector<int32_t> int32_values(
  const std::vector<std::shared_ptr<test_msgs::msg::BasicTypes>> & messages)
{
  std::vector<int32_t> values;
  for (const auto & msg : messages) {
    values.push_back(msg->int32_value);
  }
  return values;
}

std::vector<int32_t> expected_int32_values()
{
  std::vector<int32_t> values;
  for (size_t i = 0; i < kNumMessages; ++i) {
    values.push_back(make_message(i).int32_value);
  }
  return values;
}
}  // namespace

class ComposableNodesTestFixture : public ParametrizedTemporaryDirectoryFixture
{
public:
  using LoadNode = composition_interfaces::srv::LoadNode;
  using UnloadNode = composition_interfaces::srv::UnloadNode;
  using Resume = rosbag2_interfaces::srv::Resume;

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    input_bag_path_ = fs::path(temporary_dir_path_) / "input_bag";
    output_bag_path_ = fs::path(temporary_dir_path_) / "output_bag";

    exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    client_node_ = std::make_shared<rclcpp::Node>("test_composable_nodes_client");
    exec_->add_node(client_node_);
    spin_thread_ = std::thread([this]() {exec_->spin();});
    ASSERT_TRUE(wait_until_condition([this]() {return exec_->is_spinning();}, 5s));
  }

  void TearDown() override
  {
    exec_->cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    // Destroy the component manager, and with it the composed nodes, before shutting down.
    component_manager_.reset();
    rclcpp::shutdown();
  }

  void start_component_manager()
  {
    using ComponentManagerIsolated =
      rclcpp_components::ComponentManagerIsolated<rclcpp::executors::SingleThreadedExecutor>;
    component_manager_ = std::make_shared<ComponentManagerIsolated>(exec_);
    exec_->add_node(component_manager_);
    load_node_client_ = client_node_->create_client<LoadNode>(
      "/ComponentManager/_container/load_node");
    unload_node_client_ = client_node_->create_client<UnloadNode>(
      "/ComponentManager/_container/unload_node");
    ASSERT_TRUE(load_node_client_->wait_for_service(service_timeout_));
    ASSERT_TRUE(unload_node_client_->wait_for_service(service_timeout_));
  }

  /// Load a component from the rosbag2 package in the component manager.
  /// \return Unique id of the loaded node.
  uint64_t load_rosbag2_component(
    const std::string & plugin_name,
    const std::string & expected_node_name,
    const std::vector<rclcpp::Parameter> & parameters)
  {
    auto request = std::make_shared<LoadNode::Request>();
    request->package_name = "rosbag2";
    request->plugin_name = plugin_name;
    for (const auto & parameter : parameters) {
      request->parameters.push_back(parameter.to_parameter_msg());
    }
    auto future = load_node_client_->async_send_request(request);
    if (future.wait_for(service_timeout_) != std::future_status::ready) {
      ADD_FAILURE() << "Timed out loading " << plugin_name;
      return 0;
    }
    auto result = future.get();
    EXPECT_TRUE(result->success) << result->error_message;
    EXPECT_EQ(result->full_node_name, expected_node_name);
    return result->unique_id;
  }

  void unload_component(uint64_t unique_id)
  {
    auto request = std::make_shared<UnloadNode::Request>();
    request->unique_id = unique_id;
    auto future = unload_node_client_->async_send_request(request);
    ASSERT_EQ(future.wait_for(service_timeout_), std::future_status::ready);
    auto result = future.get();
    EXPECT_TRUE(result->success) << result->error_message;
  }

  /// Path of an executable installed by the rosbag2 package (player or recorder).
  static std::string rosbag2_executable(const std::string & name)
  {
    fs::path prefix;
    ament_index_cpp::get_package_prefix("rosbag2", prefix);
    return (prefix / "lib" / "rosbag2" / name).generic_string();
  }

  std::vector<rclcpp::Parameter> player_parameters() const
  {
    return {
      rclcpp::Parameter("storage.uri", input_bag_path_.generic_string()),
      rclcpp::Parameter("storage.storage_id", GetParam()),
      rclcpp::Parameter("play.start_paused", true),
    };
  }

  std::vector<rclcpp::Parameter> recorder_parameters() const
  {
    return {
      rclcpp::Parameter("storage.uri", output_bag_path_.generic_string()),
      rclcpp::Parameter("storage.storage_id", GetParam()),
      rclcpp::Parameter("record.topics", std::vector<std::string>{kTopic}),
    };
  }

  /// Turn parameters into "-p name:=value" command line arguments.
  static std::string to_ros_args(const std::vector<rclcpp::Parameter> & parameters)
  {
    std::string args = " --ros-args";
    for (const auto & parameter : parameters) {
      std::string value = parameter.value_to_string();
      if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
        value.erase(std::remove(value.begin(), value.end(), ' '), value.end());
      }
      args += " -p " + parameter.get_name() + ":=" + value;
    }
    return args;
  }

  void write_input_bag() const
  {
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = input_bag_path_.generic_string();
    storage_options.storage_id = GetParam();

    rosbag2_cpp::Writer writer;
    writer.open(storage_options);
    rosbag2_storage::TopicMetadata topic;
    topic.name = kTopic;
    topic.type = "test_msgs/msg/BasicTypes";
    topic.serialization_format = "cdr";
    topic.offered_qos_profiles = {played_topic_qos()};
    writer.create_topic(topic);
    const rclcpp::Time start_time(1'000'000'000LL, RCL_SYSTEM_TIME);
    for (size_t i = 0; i < kNumMessages; ++i) {
      writer.write(make_message(i), kTopic, start_time + rclcpp::Duration(10ms * i));
    }
    writer.close();
  }

  /// Subscribe to the played topic, resume the player started paused and check that all the
  /// messages of the input bag were received in order.
  void resume_player_and_check_played_messages()
  {
    SubscriptionManager sub;
    sub.add_subscription<test_msgs::msg::BasicTypes>(kTopic, kNumMessages, played_topic_qos());
    ASSERT_TRUE(sub.spin_and_wait_for_matched({kTopic}, service_timeout_));
    auto subscription_future = sub.spin_subscriptions(service_timeout_);

    // The service can be visible on the graph before the player's executor spins. Retry until a
    // request is served, resuming an already running player is harmless.
    auto resume_client = client_node_->create_client<Resume>("/rosbag2_player/resume");
    ASSERT_TRUE(resume_client->wait_for_service(service_timeout_));
    ASSERT_TRUE(
      wait_until_condition(
        [&resume_client]() {
          auto future = resume_client->async_send_request(std::make_shared<Resume::Request>());
          if (future.wait_for(200ms) == std::future_status::ready) {
            return true;
          }
          resume_client->remove_pending_request(future);
          return false;
        }, service_timeout_));

    subscription_future.get();
    auto messages = sub.get_received_messages<test_msgs::msg::BasicTypes>(kTopic);
    EXPECT_THAT(int32_values(messages), ElementsAreArray(expected_int32_values()));
  }

  /// Publish the test messages on the recorded topic and wait until the recorder acked them.
  void publish_messages_to_recorder()
  {
    PublicationManager pub_manager;
    auto publisher = pub_manager.setup_publisher(kTopic, make_message(0), 0);
    ASSERT_TRUE(pub_manager.wait_for_matched(kTopic, service_timeout_)) <<
      "Recorder didn't subscribe to " << kTopic;
    for (size_t i = 0; i < kNumMessages; ++i) {
      publisher->publish(make_message(i));
    }
    EXPECT_TRUE(publisher->wait_for_all_acked(service_timeout_));
  }

  /// Read the bag written by the recorder and check that it holds all the published messages.
  void check_recorded_messages() const
  {
    ASSERT_NO_THROW(wait_for_metadata(output_bag_path_, service_timeout_));

    rosbag2_cpp::Reader reader;
    reader.open(output_bag_path_.generic_string());
    rosbag2_storage::StorageFilter filter;
    filter.topics = {kTopic};
    reader.set_filter(filter);

    rclcpp::Serialization<test_msgs::msg::BasicTypes> serialization;
    std::vector<std::shared_ptr<test_msgs::msg::BasicTypes>> messages;
    while (reader.has_next()) {
      auto bag_message = reader.read_next();
      rclcpp::SerializedMessage serialized(*bag_message->serialized_data);
      auto msg = std::make_shared<test_msgs::msg::BasicTypes>();
      serialization.deserialize_message(&serialized, msg.get());
      messages.push_back(msg);
    }
    EXPECT_THAT(int32_values(messages), ElementsAreArray(expected_int32_values()));
  }

protected:
  const std::chrono::seconds service_timeout_{10};
  fs::path input_bag_path_;
  fs::path output_bag_path_;
  rclcpp::Node::SharedPtr client_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  std::thread spin_thread_;
  std::shared_ptr<rclcpp_components::ComponentManager> component_manager_;
  rclcpp::Client<LoadNode>::SharedPtr load_node_client_;
  rclcpp::Client<UnloadNode>::SharedPtr unload_node_client_;
};

TEST_P(ComposableNodesTestFixture, player_component_plays_bag)
{
  write_input_bag();
  ASSERT_NO_FATAL_FAILURE(start_component_manager());

  const auto node_id = load_rosbag2_component(
    "rosbag2::Player", "/rosbag2_player", player_parameters());
  ASSERT_NE(node_id, 0u);

  ASSERT_NO_FATAL_FAILURE(resume_player_and_check_played_messages());

  unload_component(node_id);
}

TEST_P(ComposableNodesTestFixture, recorder_component_records_topic)
{
  ASSERT_NO_FATAL_FAILURE(start_component_manager());

  const auto node_id = load_rosbag2_component(
    "rosbag2::Recorder", "/rosbag2_recorder", recorder_parameters());
  ASSERT_NE(node_id, 0u);

  ASSERT_NO_FATAL_FAILURE(publish_messages_to_recorder());

  // Unloading the recorder destroys it, which closes the bag and writes its metadata.
  unload_component(node_id);
  check_recorded_messages();
}

TEST_P(ComposableNodesTestFixture, recorder_component_defers_recording_until_requested)
{
  ASSERT_NO_FATAL_FAILURE(start_component_manager());

  auto parameters = recorder_parameters();
  parameters.emplace_back("record.start_recording", false);
  const auto node_id = load_rosbag2_component("rosbag2::Recorder", "/rosbag2_recorder", parameters);
  ASSERT_NE(node_id, 0u);
  ASSERT_FALSE(fs::exists(output_bag_path_));

  using Record = rosbag2_interfaces::srv::Record;
  auto record_client = client_node_->create_client<Record>("/rosbag2_recorder/record");
  ASSERT_TRUE(record_client->wait_for_service(service_timeout_));
  auto future = record_client->async_send_request(std::make_shared<Record::Request>());
  ASSERT_EQ(future.wait_for(service_timeout_), std::future_status::ready);
  auto response = future.get();
  ASSERT_EQ(response->return_code, 0) << response->error_string;
  EXPECT_TRUE(fs::is_directory(output_bag_path_));

  unload_component(node_id);
  EXPECT_NO_THROW(wait_for_metadata(output_bag_path_, service_timeout_));
}

TEST_P(ComposableNodesTestFixture, player_executable_plays_bag)
{
  write_input_bag();

  auto process_handle = start_execution(
    rosbag2_executable("player") + to_ros_args(player_parameters()));
  auto cleanup_process_handle = rcpputils::make_scope_exit(
    [process_handle]() {
      stop_execution(process_handle);
    });

  ASSERT_NO_FATAL_FAILURE(resume_player_and_check_played_messages());
}

TEST_P(ComposableNodesTestFixture, recorder_executable_records_topic)
{
  auto process_handle = start_execution(
    rosbag2_executable("recorder") + to_ros_args(recorder_parameters()));
  auto cleanup_process_handle = rcpputils::make_scope_exit(
    [process_handle]() {
      stop_execution(process_handle);
    });

  ASSERT_NO_FATAL_FAILURE(publish_messages_to_recorder());

  // SIGINT makes the recorder close the bag and write its metadata.
  stop_execution(process_handle);
  cleanup_process_handle.cancel();
  check_recorded_messages();
}

INSTANTIATE_TEST_SUITE_P(
  ParametrizedComposableNodesTests,
  ComposableNodesTestFixture,
  ValuesIn(rosbag2_test_common::kTestedStorageIDs)
);
