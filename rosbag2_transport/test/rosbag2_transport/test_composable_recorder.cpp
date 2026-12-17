// Copyright 2023 Patrick Roncagliolo and Michael Orlov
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
#include <cstdarg>
#include <cstdio>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "composition_interfaces/srv/load_node.hpp"
#include "composition_manager_test_fixture.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/future_return_code.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/utilities.hpp"
#include "rcutils/logging.h"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/writers/sequential_writer.hpp"
#include "rosbag2_storage/metadata_io.hpp"
#include "rosbag2_storage/storage_filter.hpp"
#include "rosbag2_test_common/publication_manager.hpp"
#include "rosbag2_test_common/memory_management.hpp"
#include "rosbag2_test_common/tested_storage_ids.hpp"
#include "rosbag2_test_common/temporary_directory_fixture.hpp"
#include "rosbag2_transport/recorder.hpp"
#include "test_msgs/message_fixtures.hpp"
#include "test_msgs/msg/strings.hpp"

using namespace std::chrono_literals;  // NOLINT
using namespace ::testing;  // NOLINT
using namespace rosbag2_test_common;  // NOLINT

namespace fs = std::filesystem;

class ComposableRecorderIntegrationTests : public CompositionManagerTestFixture
{
public:
  void wait_for_metadata(std::chrono::duration<float> timeout = std::chrono::seconds(10)) const
  {
    rosbag2_storage::MetadataIo metadata_io;
    const auto start_time = std::chrono::steady_clock::now();
    const auto bag_path = root_bag_path_.generic_string();

    while (std::chrono::steady_clock::now() - start_time < timeout && rclcpp::ok()) {
      if (metadata_io.metadata_file_exists(bag_path)) {
        return;
      }
      std::this_thread::sleep_for(50ms);
    }
    ASSERT_EQ(metadata_io.metadata_file_exists(bag_path), true)
      << "Could not find metadata file: \"" << bag_path.c_str() << "\"";
  }

  void wait_for_storage_file(std::chrono::duration<float> timeout = std::chrono::seconds(10)) const
  {
    using rosbag2_cpp::writers::TIMESTAMP_PATTERN;
    std::string dir_name = root_bag_path_.filename().generic_string();
    // Remove timestamp pattern if present (same logic as format_storage_uri() in SequentialWriter)
    static std::regex timestamp_pattern("_" + std::string(TIMESTAMP_PATTERN) + "$");
    const std::string bag_base_dir = std::regex_replace(dir_name, timestamp_pattern, "");

    const auto storage_id = GetParam();
    // Build regex pattern for first file:0_{bag_base_dir}_{timestamp}.{ext}
    // Escape dot in extension for regex (replace . with \\.)
    const auto extension = rosbag2_test_common::kTestedStorageIDsToExtensions.at(storage_id);
    const std::string escaped_extension = "\\" + extension;

    std::stringstream pattern_ss;
    pattern_ss << R"(0_)" << bag_base_dir << R"(_)" << TIMESTAMP_PATTERN << escaped_extension;
    std::regex file_pattern(pattern_ss.str());

    const auto start_time = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start_time < timeout && rclcpp::ok()) {
      // Search for matching file in directory
      if (fs::exists(root_bag_path_) && fs::is_directory(root_bag_path_)) {
        for (const auto & entry : fs::directory_iterator(root_bag_path_)) {
          if (entry.is_regular_file()) {
            if (std::regex_match(entry.path().filename().generic_string(), file_pattern)) {
              return;  // Found matching file
            }
          }
        }
      }
      std::this_thread::sleep_for(50ms);
    }
    ASSERT_TRUE(false) << "Could not find storage file in directory: \"" <<
      root_bag_path_.generic_string() << "\"";
  }

  template<typename MessageT>
  std::vector<std::shared_ptr<MessageT>> get_messages_for_topic(const std::string & topic)
  {
    auto filter = rosbag2_storage::StorageFilter{};
    filter.topics.push_back(topic);

    std::unique_ptr<rosbag2_cpp::Reader> reader = std::make_unique<rosbag2_cpp::Reader>();
    reader->open(root_bag_path_.generic_string());
    reader->set_filter(filter);

    auto messages = std::vector<std::shared_ptr<MessageT>>{};
    while (reader->has_next()) {
      auto msg = reader->read_next();
      messages.push_back(memory_management_.deserialize_message<MessageT>(msg->serialized_data));
    }
    return messages;
  }

protected:
  MemoryManagement memory_management_{};
};

class ComposableRecorderTests
  : public rosbag2_test_common::ParametrizedTemporaryDirectoryFixture
{
public:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    auto bag_name = get_test_name() + "_" + GetParam();
    root_bag_path_ = fs::path(temporary_dir_path_) / bag_name;

    // Clean up potentially leftover bag files.
    // There may be leftovers if the system reallocates a temp directory
    // used by a previous test execution and the test did not have a clean exit.
    fs::remove_all(root_bag_path_);
  }

  void TearDown() override
  {
    rclcpp::shutdown();
    fs::remove_all(root_bag_path_);
  }

  std::string get_test_name() const
  {
    const auto * test_info = UnitTest::GetInstance()->current_test_info();
    std::string test_name = test_info->name();
    // Replace any slashes in the test name, since it is used in paths
    std::replace(test_name.begin(), test_name.end(), '/', '_');
    return test_name;
  }

  rclcpp::NodeOptions recorder_node_options(bool select_topics = true) const
  {
    auto options = rclcpp::NodeOptions()
      .use_global_arguments(false)
      .append_parameter_override("storage.uri", root_bag_path_.generic_string())
      .append_parameter_override("storage.storage_id", GetParam())
      .append_parameter_override("record.disable_keyboard_controls", true)
      .append_parameter_override("record.is_discovery_disabled", true);
    if (select_topics) {
      options.append_parameter_override("record.all_topics", true);
    }
    return options;
  }

  fs::path root_bag_path_;
};

class MockComposableRecorder : public rosbag2_transport::Recorder
{
public:
  static const char demo_attribute_name_[];
  bool demo_attribute_value{false};

  explicit MockComposableRecorder(
    const rclcpp::NodeOptions & node_options = rclcpp::NodeOptions(),
    const std::string & node_name = "rosbag2_mock_composable_recorder",
    bool start_recording = true)
  : Recorder(node_name, node_options, start_recording)
  {
    // Declare demo attribute parameter for the underlying node with default value equal to false.
    // However, if node was created with option to override this parameter it will be settled up
    // to what was specified in parameter_overrides value.
    demo_attribute_value = this->declare_parameter<bool>(
      demo_attribute_name_, /*default_value=*/ false,
      rcl_interfaces::msg::ParameterDescriptor(), /*ignore_override=*/ false);
  }

  bool get_value_of_bool_parameter(const std::string & parameter_name)
  {
    bool ret_value{false};
    bool parameter_was_set = this->get_parameter(parameter_name, ret_value);
    if (!parameter_was_set) {
      throw std::runtime_error("Parameter `" + parameter_name + "` hasn't been set.");
    }
    return ret_value;
  }

  using rosbag2_transport::Recorder::get_storage_options;
  using rosbag2_transport::Recorder::get_record_options;
};
const char MockComposableRecorder::demo_attribute_name_[] = "demo_attribute";

TEST_P(ComposableRecorderTests, recorder_can_defer_recording_until_record_is_called)
{
  const auto initial_uri = (root_bag_path_ / "initial_name").generic_string();
  const auto recording_uri = (root_bag_path_ / "custom_name").generic_string();
  auto options = rclcpp::NodeOptions().use_global_arguments(false);
  options.parameter_overrides({
    {"storage.uri", initial_uri},
    {"storage.storage_id", GetParam()},
    {"record.disable_keyboard_controls", true},
    {"record.is_discovery_disabled", true},
    {"record.topics", std::vector<std::string>{"topic"}},
    {MockComposableRecorder::demo_attribute_name_, true}
  });
  options.start_parameter_event_publisher(true);

  size_t recording_started_count = 0;
  auto recorder = std::make_shared<MockComposableRecorder>(options, "deferred_recorder", false);
  recorder->set_on_start_recording_callback([&recording_started_count]() {
      ++recording_started_count;
  });

  EXPECT_FALSE(fs::exists(root_bag_path_));
  EXPECT_FALSE(recorder->is_discovery_running());
  EXPECT_TRUE(recorder->demo_attribute_value);
  EXPECT_TRUE(recorder->get_node_options().start_parameter_event_publisher());
  EXPECT_EQ(recorder->get_storage_options().uri, initial_uri);
  EXPECT_EQ(recorder->get_storage_options().storage_id, GetParam());
  EXPECT_THAT(recorder->get_record_options().topics, ElementsAre("/topic"));
  EXPECT_EQ(recording_started_count, 0u);

  recorder->record(recording_uri);

  EXPECT_TRUE(fs::is_directory(recording_uri));
  EXPECT_FALSE(fs::exists(initial_uri));
  EXPECT_EQ(recording_started_count, 1u);
  recorder->stop();

  rosbag2_storage::MetadataIo metadata_io;
  ASSERT_TRUE(metadata_io.metadata_file_exists(recording_uri));
  EXPECT_EQ(metadata_io.read_metadata(recording_uri).storage_identifier, GetParam());
}

TEST_P(ComposableRecorderTests, recorder_node_options_constructor_starts_recording)
{
  // Test of the deprecated Recorder(const rclcpp::NodeOptions &) constructor.
  // Called directly instead of through std::make_shared, so that the deprecation warning is
  // raised, and suppressed, here and not in the standard library.
#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4996)
#else
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
  std::shared_ptr<rosbag2_transport::Recorder> recorder(
    new rosbag2_transport::Recorder(recorder_node_options()));
#ifdef _MSC_VER
#pragma warning(pop)
#else
#pragma GCC diagnostic pop
#endif

  EXPECT_STREQ(recorder->get_name(), "rosbag2_recorder");
  EXPECT_TRUE(fs::is_directory(root_bag_path_));
  recorder->stop();

  rosbag2_storage::MetadataIo metadata_io;
  EXPECT_TRUE(metadata_io.metadata_file_exists(root_bag_path_.generic_string()));
}

TEST_P(ComposableRecorderTests, recorder_named_constructor_starts_recording)
{
  auto recorder = std::make_shared<rosbag2_transport::Recorder>(
    "named_recorder", recorder_node_options());

  EXPECT_STREQ(recorder->get_name(), "named_recorder");
  EXPECT_TRUE(fs::is_directory(root_bag_path_));
  recorder->stop();

  rosbag2_storage::MetadataIo metadata_io;
  EXPECT_TRUE(metadata_io.metadata_file_exists(root_bag_path_.generic_string()));
}

TEST_P(ComposableRecorderTests, recorder_inner_params_passed_as_append_override)
{
  std::vector<rclcpp::Parameter> parameters;
  parameters.emplace_back(MockComposableRecorder::demo_attribute_name_, true);
  parameters.emplace_back("storage.uri", rclcpp::ParameterValue(root_bag_path_.generic_string()));
  parameters.emplace_back("record.all_topics", true);
  auto options = rclcpp::NodeOptions()
    .use_global_arguments(false)
    .parameter_overrides(parameters);

  auto recorder = std::make_shared<MockComposableRecorder>(options);
  // Check that rosbag2_transport::Recorder inner params will not erase our
  // parameter_overrides options
  ASSERT_TRUE(recorder->get_value_of_bool_parameter(recorder->demo_attribute_name_));
  ASSERT_TRUE(recorder->demo_attribute_value);
  EXPECT_TRUE(fs::is_directory(root_bag_path_));
}

TEST_P(ComposableRecorderTests, recorder_without_topic_selection_throws)
{
  try {
    auto recorder = std::make_shared<rosbag2_transport::Recorder>(
      "no_selection_recorder", recorder_node_options(false));
    FAIL() << "A recorder without anything to record was created";
  } catch (const std::invalid_argument & e) {
    EXPECT_THAT(e.what(), HasSubstr("Nothing to record"));
  }
  EXPECT_FALSE(fs::exists(root_bag_path_));
}

namespace
{
std::vector<std::string> g_log_messages;

void capture_log(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  char buffer[1024];
  va_list args_copy;
  va_copy(args_copy, *args);
  vsnprintf(buffer, sizeof(buffer), format, args_copy);
  va_end(args_copy);
  g_log_messages.emplace_back(buffer);
}
}  // namespace

TEST_P(ComposableRecorderTests, recorder_warns_about_unknown_parameters)
{
  auto options = recorder_node_options();
  options.append_parameter_override("record.all", true);
  options.append_parameter_override("other.all", true);

  g_log_messages.clear();
  auto previous_handler = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(capture_log);
  auto recorder = std::make_shared<rosbag2_transport::Recorder>("unknown_params_recorder", options);
  rcutils_logging_set_output_handler(previous_handler);
  recorder->stop();

  EXPECT_THAT(g_log_messages, Contains(HasSubstr("Ignoring unknown parameter 'record.all'")));
  EXPECT_THAT(g_log_messages, Not(Contains(HasSubstr("other.all"))));
}

TEST_P(ComposableRecorderTests, recorder_can_parse_parameters_from_file) {
  // _SRC_RESOURCES_DIR_PATH defined in CMakeLists.txt
  rclcpp::NodeOptions opts;
  opts.arguments(
  {
    "--ros-args",
    "--params-file", _SRC_RESOURCES_DIR_PATH "/recorder_node_params.yaml"
  });
  opts.append_parameter_override(
    "record.qos_profile_overrides_path",
    _SRC_RESOURCES_DIR_PATH "/qos_profile_overrides.yaml");
  opts.append_parameter_override("storage.uri", root_bag_path_.generic_string());
  opts.append_parameter_override("storage.storage_id", GetParam());

  auto recorder = std::make_shared<MockComposableRecorder>(opts, "recorder_params_node", false);
  EXPECT_FALSE(fs::exists(root_bag_path_));
  auto record_options = recorder->get_record_options();
  auto storage_options = recorder->get_storage_options();

  EXPECT_EQ(record_options.all_topics, true);
  EXPECT_EQ(record_options.all_services, true);
  EXPECT_EQ(record_options.is_discovery_disabled, true);
  std::vector<std::string> topics {"/topic", "/other_topic"};
  EXPECT_EQ(record_options.topics, topics);
  std::vector<std::string> topic_types {"std_msgs/msg/Header", "geometry_msgs/msg/Pose"};
  EXPECT_EQ(record_options.topic_types, topic_types);
  std::vector<std::string> exclude_topic_types {"sensor_msgs/msg/Image"};
  EXPECT_EQ(record_options.exclude_topic_types, exclude_topic_types);
  std::vector<std::string> services {"/service/_service_event", "/other_service/_service_event"};
  EXPECT_EQ(record_options.services, services);
  EXPECT_EQ(record_options.input_serialization_format, "cdr");
  EXPECT_EQ(record_options.output_serialization_format, "cdr");
  EXPECT_TRUE(record_options.topic_polling_interval == 0.01s);
  EXPECT_EQ(record_options.regex, "[xyz]/topic");
  EXPECT_EQ(record_options.exclude_regex, "(.*)");
  std::vector<std::string> exclude_topics {"/exclude_topic", "/other_exclude_topic"};
  EXPECT_EQ(record_options.exclude_topics, exclude_topics);
  std::vector<std::string> exclude_services {
    "/exclude_service/_service_event", "/other_exclude_service/_service_event"};
  EXPECT_EQ(record_options.exclude_service_events, exclude_services);
  EXPECT_EQ(record_options.node_prefix, "prefix");
  EXPECT_EQ(record_options.compression_mode, "file");
  EXPECT_EQ(record_options.compression_format, "zstd");
  EXPECT_EQ(record_options.compression_queue_size, 10);
  EXPECT_EQ(record_options.compression_threads, 2);
  EXPECT_EQ(record_options.compression_threads_priority, -1);
  std::unordered_map<std::string, rclcpp::QoS> topic_qos_profile_overrides{
    std::pair{
      "/overrided_topic_qos",
      rclcpp::QoS{rclcpp::KeepLast(10)}.reliable().durability_volatile()}
  };
  EXPECT_EQ(record_options.topic_qos_profile_overrides, topic_qos_profile_overrides);
  EXPECT_EQ(record_options.include_hidden_topics, true);
  EXPECT_EQ(record_options.include_unpublished_topics, true);
  EXPECT_EQ(record_options.ignore_leaf_topics, false);
  EXPECT_EQ(record_options.start_paused, false);
  EXPECT_EQ(record_options.disable_keyboard_controls, true);
  EXPECT_EQ(record_options.statistics_max_publishing_rate, 0.5);
  EXPECT_EQ(record_options.use_sim_time, false);

  EXPECT_EQ(storage_options.uri, root_bag_path_.generic_string());
  EXPECT_EQ(storage_options.storage_id, GetParam());
  EXPECT_EQ(storage_options.storage_config_uri, "");
  EXPECT_EQ(storage_options.max_bagfile_size, 2147483646);
  EXPECT_EQ(storage_options.max_bagfile_duration, 2147483646);
  EXPECT_EQ(storage_options.max_cache_size, 989888);
  EXPECT_EQ(storage_options.max_cache_duration, 30);
  EXPECT_EQ(storage_options.storage_preset_profile, "none");
  EXPECT_EQ(storage_options.snapshot_mode, false);
  std::unordered_map<std::string, std::string> custom_data{
    std::pair{"key1", "value1"},
    std::pair{"key2", "value2"}
  };
  EXPECT_EQ(storage_options.custom_data, custom_data);
  EXPECT_EQ(storage_options.start_time_ns, 0);
  EXPECT_EQ(storage_options.end_time_ns, 100000);
}

TEST_P(
  ComposableRecorderIntegrationTests,
  recorder_can_automatically_start_recording_after_composition) {
  const size_t num_messages_to_publish = 5;
  auto string_message = get_messages_strings()[0];
  string_message->string_value = "Hello World";
  const std::string test_topic_name = "/composable_recorder_test_string_topic";

  rosbag2_test_common::PublicationManager pub_manager;
  pub_manager.setup_publisher(test_topic_name, string_message, num_messages_to_publish);

  // Load composable recorder node
  auto load_node_request = std::make_shared<composition_interfaces::srv::LoadNode::Request>();
  load_node_request->package_name = "rosbag2_transport";
  load_node_request->plugin_name = "rosbag2_transport::Recorder";

  rclcpp::Parameter uri("storage.uri", rclcpp::ParameterValue(root_bag_path_.generic_string()));
  rclcpp::Parameter storage_id("storage.storage_id", GetParam());
  rclcpp::Parameter disable_all("record.all", false);
  rclcpp::Parameter topics("record.topics", std::vector{test_topic_name});

  load_node_request->parameters.push_back(uri.to_parameter_msg());
  load_node_request->parameters.push_back(storage_id.to_parameter_msg());
  load_node_request->parameters.push_back(disable_all.to_parameter_msg());
  load_node_request->parameters.push_back(topics.to_parameter_msg());

  auto load_node_future = load_node_client_->async_send_request(load_node_request);
  // Wait for the response
  auto load_node_ret = exec_->spin_until_future_complete(load_node_future, 10s);
  ASSERT_EQ(load_node_ret, rclcpp::FutureReturnCode::SUCCESS);
  auto load_node_response = load_node_future.get();
  EXPECT_EQ(load_node_response->success, true);
  EXPECT_EQ(load_node_response->error_message, "");
  EXPECT_EQ(load_node_response->full_node_name, "/rosbag2_recorder");

  ASSERT_TRUE(pub_manager.wait_for_matched(test_topic_name.c_str())) <<
    "Expected to find " << test_topic_name.c_str() << " subscription";

  wait_for_storage_file();

  pub_manager.run_publishers();

  // Unload composed recorder node
  unload_node(load_node_response->unique_id);

  wait_for_metadata();
  auto test_topic_messages = get_messages_for_topic<test_msgs::msg::Strings>(test_topic_name);
  // We shutdown node right after publishing messages. We can't guarantee that all published
  // messages will be delivered and recorded. Some messages could be still in the DDS or pub/sub
  // queues. Make sure that we recorded at least one.
  EXPECT_THAT(test_topic_messages, SizeIs(Ge(1)));
}

INSTANTIATE_TEST_SUITE_P(
  ParametrizedComposableRecorderIntegrationTests,
  ComposableRecorderIntegrationTests,
  ValuesIn(rosbag2_test_common::kTestedStorageIDs)
);

INSTANTIATE_TEST_SUITE_P(
  ParametrizedComposableRecorderTests,
  ComposableRecorderTests,
  ValuesIn(rosbag2_test_common::kTestedStorageIDs)
);
