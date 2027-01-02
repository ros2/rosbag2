// Copyright 2021, Bosch Software Innovations GmbH.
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
#include <cstddef>
#include <future>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "rcl/guard_condition.h"
#include "rclcpp/event.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rosbag2_cpp/action_utils.hpp"
#include "rosbag2_transport/record_options.hpp"
#include "rosbag2_transport/topic_filter.hpp"

using namespace ::testing;  // NOLINT

// Test class to expose protected methods for testing
class TopicFilterForTest : public rosbag2_transport::TopicFilter
{
public:
  explicit TopicFilterForTest(
    rosbag2_transport::RecordOptions record_options,
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph = nullptr,
    bool allow_unknown_types = false)
  : TopicFilter(std::move(record_options), node_graph, allow_unknown_types) {}

  // Expose protected methods
  using TopicFilter::topic_selected_by_lists_or_regex;
  using TopicFilter::take_topic;
  using TopicFilter::type_is_known;

  // Getter for the caches to verify caching functionality
  std::unordered_map<std::string, bool> & get_topic_selected_by_lists_or_regex_cache()
  {
    return topic_selected_by_lists_or_regex_cache_;
  }

  // Getter for the delimiter constant
  static std::string get_topic_name_and_type_delimiter()
  {
    return kTopicNameTypeDelimiter_;
  }

  std::unordered_map<std::string, bool> & get_known_topic_types_cache()
  {
    return known_topic_types_cache_;
  }

  const std::unordered_set<std::string> & get_already_warned_unknown_types() const
  {
    return already_warned_unknown_types_;
  }
};

class TestTopicFilter : public Test
{
protected:
  std::map<std::string, std::vector<std::string>> topics_services_actions_with_types_ = {
    {"/planning1", {"planning_topic_type"}},
    {"/planning2", {"planning_topic_type"}},
    {"/invalid_topic", {"invalid_topic_type"}},
    {"/invalidated_topic", {"invalidated_topic_type"}},
    {"/localization", {"localization_topic_type"}},
    {"/invisible", {"invisible_topic_type"}},
    {"/status", {"status_topic_type"}},
    // For services
    {"/invalid_service/_service_event", {"service/srv/invalid_service_Event"}},
    {"/invalidated_service/_service_event", {"service/srv/invalidated_service_Event"}},
    {"/planning_service/_service_event", {"service/srv/planning_service_Event"}},
    // invalid_action
    {"/invalid_action/_action/send_goal/_service_event",
      {"test_msgs/action/Invalid_SendGoal_Event"}},
    {"/invalid_action/_action/get_result/_service_event",
      {"test_msgs/action/Invalid_GetResult_Event"}},
    {"/invalid_action/_action/cancel_goal/_service_event", {"action_msgs/srv/CancelGoal_Event"}},
    {"/invalid_action/_action/feedback", {"test_msgs/action/Invalid_FeedbackMessage"}},
    {"/invalid_action/_action/status", {"action_msgs/msg/GoalStatusArray"}},
    // invalidated_action
    {"/invalidated_action/_action/send_goal/_service_event",
      {"test_msgs/action/Invalidated_SendGoal_Event"}},
    {"/invalidated_action/_action/get_result/_service_event",
      {"test_msgs/action/Invalidated_GetResult_Event"}},
    {"/invalidated_action/_action/cancel_goal/_service_event",
      {"action_msgs/srv/CancelGoal_Event"}},
    {"/invalidated_action/_action/feedback", {"test_msgs/action/Invalidated_FeedbackMessage"}},
    {"/invalidated_action/_action/status", {"action_msgs/msg/GoalStatusArray"}},
    // planning_action
    {"/planning_action/_action/send_goal/_service_event",
      {"unknown_pkg/action/Planning_SendGoal_Event"}},
    {"/planning_action/_action/get_result/_service_event",
      {"unknown_pkg/action/Planning_GetResult_Event"}},
    {"/planning_action/_action/cancel_goal/_service_event", {"action_msgs/srv/CancelGoal_Event"}},
    {"/planning_action/_action/feedback", {"unknown_pkg/action/Planning_FeedbackMessage"}},
    {"/planning_action/_action/status", {"action_msgs/msg/GoalStatusArray"}},
  };

  void check_action_interfaces_exist(
    std::unordered_map<std::string, std::string> & filtered_topics,
    const std::string action_name)
  {
    EXPECT_TRUE(filtered_topics.find(action_name + "/_action/send_goal/_service_event") !=
      filtered_topics.end());
    EXPECT_TRUE(filtered_topics.find(action_name + "/_action/get_result/_service_event") !=
      filtered_topics.end());
    EXPECT_TRUE(filtered_topics.find(action_name + "/_action/cancel_goal/_service_event") !=
      filtered_topics.end());
    EXPECT_TRUE(filtered_topics.find(action_name + "/_action/feedback") != filtered_topics.end());
    EXPECT_TRUE(filtered_topics.find(action_name + "/_action/status") != filtered_topics.end());
  }
};

TEST_F(TestTopicFilter, filter_hidden_topics) {
  std::map<std::string, std::vector<std::string>> topics_and_types {
    {"topic/a", {"type_a"}},
    {"topic/b", {"type_b"}},
    {"topic/c", {"type_c"}},
    {"_/topic/a", {"type_a"}},
    {"_/topic/b", {"type_b"}},
    {"_/topic/c", {"type_c"}},
  };

  {
    rosbag2_transport::RecordOptions record_options;
    record_options.all_topics = true;
    record_options.include_hidden_topics = true;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(topics_and_types.size(), filtered_topics.size());
  }
  {
    rosbag2_transport::RecordOptions record_options;
    record_options.all_topics = true;
    record_options.include_hidden_topics = false;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(topics_and_types.size() - 3, filtered_topics.size());
  }
}

TEST_F(TestTopicFilter, filter_topics_with_more_than_one_type) {
  std::map<std::string, std::vector<std::string>> topics_and_types {
    {"topic/a", {"type_a", "type_a", "type_a"}},
    {"topic/b", {"type_b"}},
    {"topic/c", {"type_c", "type_c2"}},
    {"topic/d", {"type_d", "type_d", "type_d2"}},
  };
  rosbag2_transport::RecordOptions record_options;
  record_options.all_topics = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_and_types);
  EXPECT_THAT(filtered_topics, SizeIs(2));
  for (const auto & topic :
    {"topic/a", "topic/b"})
  {
    EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end());
  }
}

TEST_F(TestTopicFilter, filter_topics_with_known_type_invalid) {
  std::map<std::string, std::vector<std::string>> topics_and_types {
    {"topic/a", {"type_a"}},
    {"topic/b", {"type_b"}},
    {"topic/c", {"type_c"}}
  };
  rosbag2_transport::RecordOptions record_options;
  record_options.all_topics = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr};
  auto filtered_topics = filter.filter_topics(topics_and_types);
  ASSERT_EQ(0u, filtered_topics.size());
}

TEST_F(TestTopicFilter, filter_topics_with_known_type_valid) {
  std::map<std::string, std::vector<std::string>> topics_and_types {
    {"topic/a", {"test_msgs/BasicTypes"}},
    {"topic/b", {"test_msgs/BasicTypes"}},
    {"topic/c", {"test_msgs/BasicTypes"}}
  };
  rosbag2_transport::RecordOptions record_options;
  record_options.all_topics = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr};
  auto filtered_topics = filter.filter_topics(topics_and_types);
  ASSERT_EQ(3u, filtered_topics.size());
}

TEST_F(TestTopicFilter, filter_topics_with_missing_type_in_known_package) {
  // test_msgs can be found, but it does not contain the DoesNotExist types
  std::map<std::string, std::vector<std::string>> topics_and_types {
    {"/known_topic", {"test_msgs/msg/BasicTypes"}},
    {"/known_service/_service_event", {"test_msgs/srv/BasicTypes_Event"}},
    {"/known_action/_action/send_goal/_service_event",
      {"test_msgs/action/Fibonacci_SendGoal_Event"}},
    {"/known_action/_action/get_result/_service_event",
      {"test_msgs/action/Fibonacci_GetResult_Event"}},
    {"/known_action/_action/cancel_goal/_service_event", {"action_msgs/srv/CancelGoal_Event"}},
    {"/known_action/_action/feedback", {"test_msgs/action/Fibonacci_FeedbackMessage"}},
    {"/known_action/_action/status", {"action_msgs/msg/GoalStatusArray"}},
    {"/missing_topic", {"test_msgs/msg/DoesNotExist"}},
    {"/missing_service/_service_event", {"test_msgs/srv/DoesNotExist_Event"}},
    {"/missing_action/_action/feedback", {"test_msgs/action/DoesNotExist_FeedbackMessage"}},
  };
  rosbag2_transport::RecordOptions record_options;
  record_options.all_topics = true;
  record_options.all_services = true;
  record_options.all_actions = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr};

  testing::internal::CaptureStderr();
  auto filtered_topics = filter.filter_topics(topics_and_types);
  std::string output = testing::internal::GetCapturedStderr();

  EXPECT_THAT(filtered_topics, SizeIs(7));
  for (const auto & [topic_name, topic_types] : topics_and_types) {
    const bool is_known = topic_name.rfind("/known_", 0) == 0;
    EXPECT_EQ(filtered_topics.count(topic_name), is_known ? 1u : 0u) << topic_name;
    const std::string warning =
      "Topic '" + topic_name + "' has unknown type '" + topic_types[0] + "'";
    EXPECT_EQ(output.find(warning) == std::string::npos, is_known) << topic_name;
  }
}

TEST_F(TestTopicFilter, filter_topics) {
  std::map<std::string, std::vector<std::string>> topics_and_types {
    {"topic/a", {"type_a"}},
    {"topic/b", {"type_b"}},
    {"topic/c", {"type_c"}},
    {"/service/a/_service_event", {"service/srv/type_a_Event"}},
  };

  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"topic/a"};
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(1u, filtered_topics.size());
    ASSERT_EQ("topic/a", filtered_topics.begin()->first);
  }

  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"topic/a", "topic/b", "topic/c"};
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(3u, filtered_topics.size());
    for (const auto & topic : {"topic/a", "topic/b", "topic/c"}) {
      EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) <<
        "Expected topic:" << topic;
    }
  }

  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"topic/d", "topic/e", "topic/f"};
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(0u, filtered_topics.size());
  }

  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"topic/a", "topic/b", "topic/d"};
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(2u, filtered_topics.size());
    for (const auto & topic : {"topic/a", "topic/b"}) {
      EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) <<
        "Expected topic:" << topic;
    }
  }
}

TEST_F(TestTopicFilter, filter_services) {
  std::map<std::string, std::vector<std::string>> topics_and_types{
    {"topic/a", {"type_a"}},
    {"/service/a/_service_event", {"service/srv/type_a_Event"}},
    {"/service/b/_service_event", {"service/srv/type_b_Event"}},
    {"/service/c/_service_event", {"service/srv/type_c_Event"}},
  };

  {
    rosbag2_transport::RecordOptions record_options;
    record_options.services = {"/service/a/_service_event"};
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(1u, filtered_topics.size());
    EXPECT_EQ("/service/a/_service_event", filtered_topics.begin()->first);
  }

  {
    rosbag2_transport::RecordOptions record_options;
    record_options.services = {
      "/service/a/_service_event",
      "/service/b/_service_event",
      "/service/d/_service_event"};
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(2u, filtered_topics.size());
    for (const auto & topic :
      {"/service/a/_service_event", "/service/b/_service_event"})
    {
      EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) <<
        "Expected topic:" << topic;
    }
  }
}

TEST_F(TestTopicFilter, filter_actions) {
  std::map<std::string, std::vector<std::string>> topics_and_types{
    {"topic/a", {"type_a"}},
    {"/service/a/_service_event", {"service/srv/type_a_Event"}},
    // action/a
    {"/action/a/_action/send_goal/_service_event", {"test_msgs/action/TypeA_SendGoal_Event"}},
    {"/action/a/_action/get_result/_service_event", {"test_msgs/action/TypeA_GetResult_Event"}},
    {"/action/a/_action/cancel_goal/_service_event", {"action_msgs/srv/CancelGoal_Event"}},
    {"/action/a/_action/feedback", {"test_msgs/action/TypeA_FeedbackMessage"}},
    {"/action/a/_action/status", {"action_msgs/msg/GoalStatusArray"}},
    // action/b
    {"/action/b/_action/send_goal/_service_event", {"test_msgs/action/TypeB_SendGoal_Event"}},
    {"/action/b/_action/get_result/_service_event", {"test_msgs/action/TypeB_GetResult_Event"}},
    {"/action/b/_action/cancel_goal/_service_event", {"action_msgs/srv/CancelGoal_Event"}},
    {"/action/b/_action/feedback", {"test_msgs/action/TypeB_FeedbackMessage"}},
    {"/action/b/_action/status", {"action_msgs/msg/GoalStatusArray"}},
    // action/c
    {"/action/c/_action/send_goal/_service_event", {"test_msgs/action/TypeC_SendGoal_Event"}},
    {"/action/c/_action/get_result/_service_event", {"test_msgs/action/TypeC_GetResult_Event"}},
    {"/action/c/_action/cancel_goal/_service_event", {"action_msgs/srv/CancelGoal_Event"}},
    {"/action/c/_action/feedback", {"test_msgs/action/TypeC_FeedbackMessage"}},
    {"/action/c/_action/status", {"action_msgs/msg/GoalStatusArray"}},
  };

  {
    rosbag2_transport::RecordOptions record_options;

    record_options.actions = {
      "/action/a"
    };
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(5u, filtered_topics.size());
    auto expected_action_interface_names =
      rosbag2_cpp::action_name_to_action_interface_names(record_options.actions[0]);
    for (auto & topic : expected_action_interface_names) {
      EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) <<
        "Expected topic:" << topic;
    }
  }

  {
    rosbag2_transport::RecordOptions record_options;
    record_options.actions = {
      "/action/a",
      "/action/b",
      "/action/d"
    };
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);

    // all action interface names for /action/a and /action/b
    std::vector<std::string> expected_action_interfaces_name;
    auto expected_action_a_interface_names =
      rosbag2_cpp::action_name_to_action_interface_names(record_options.actions[0]);
    auto expected_action_b_interface_names =
      rosbag2_cpp::action_name_to_action_interface_names(record_options.actions[1]);
    std::copy(expected_action_a_interface_names.begin(),
      expected_action_a_interface_names.end(),
      std::back_inserter(expected_action_interfaces_name));
    std::copy(expected_action_b_interface_names.begin(),
      expected_action_b_interface_names.end(),
      std::back_inserter(expected_action_interfaces_name));

    ASSERT_EQ(10u, filtered_topics.size());

    for (auto & topic : expected_action_interfaces_name) {
      EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) <<
        "Expected topic:" << topic;
    }
  }
}

TEST_F(TestTopicFilter, filter_individual_action_interface_topic_by_topics_list) {
  std::map<std::string, std::vector<std::string>> topics_and_types{
    {"topic/a", {"type_a"}},
    // action/a
    {"/action/a/_action/send_goal/_service_event", {"test_msgs/action/TypeA_SendGoal_Event"}},
    {"/action/a/_action/get_result/_service_event", {"test_msgs/action/TypeA_GetResult_Event"}},
    {"/action/a/_action/cancel_goal/_service_event", {"action_msgs/srv/CancelGoal_Event"}},
    {"/action/a/_action/feedback", {"test_msgs/action/TypeA_FeedbackMessage"}},
    {"/action/a/_action/status", {"action_msgs/msg/GoalStatusArray"}},
  };

  // An exact match in the topics list selects an individual action interface
  // topic (e.g. only the status topic) without pulling in the whole action.
  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"/action/a/_action/status"};
    record_options.include_hidden_topics = true;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(1u, filtered_topics.size());
    EXPECT_TRUE(
      filtered_topics.find("/action/a/_action/status") != filtered_topics.end());
  }

  // A regular topic and an individual action interface topic can be mixed.
  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"topic/a", "/action/a/_action/status"};
    record_options.include_hidden_topics = true;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(2u, filtered_topics.size());
    EXPECT_TRUE(filtered_topics.find("topic/a") != filtered_topics.end());
    EXPECT_TRUE(
      filtered_topics.find("/action/a/_action/status") != filtered_topics.end());
  }

  // Action interface topics are hidden: without --include-hidden-topics an
  // exact topics-list match must not select them.
  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"/action/a/_action/status"};
    record_options.include_hidden_topics = false;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    EXPECT_TRUE(filtered_topics.empty());
  }

  // exclude_topics takes precedence over an exact topics-list match.
  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"/action/a/_action/status"};
    record_options.exclude_topics = {"/action/a/_action/status"};
    record_options.include_hidden_topics = true;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    EXPECT_TRUE(filtered_topics.empty());
  }

  // exclude_regex is matched against the topic name (parity with regular
  // topic handling) and takes precedence over an exact topics-list match.
  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"/action/a/_action/status"};
    record_options.exclude_regex = ".*/_action/status";
    record_options.include_hidden_topics = true;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    EXPECT_TRUE(filtered_topics.empty());
  }

  // Whole-action selection via the include regex takes precedence over an
  // exact topics-list match: the topic keeps action semantics (no hidden-topic
  // gating) even though it is also listed in topics.
  {
    rosbag2_transport::RecordOptions record_options;
    record_options.topics = {"/action/a/_action/status"};
    record_options.regex = "/action/a";
    record_options.include_hidden_topics = false;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
    auto filtered_topics = filter.filter_topics(topics_and_types);
    ASSERT_EQ(5u, filtered_topics.size());
    EXPECT_TRUE(
      filtered_topics.find("/action/a/_action/status") != filtered_topics.end());
  }
}

TEST_F(TestTopicFilter, all_topics_and_exclude_regex)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.exclude_regex = "/inv.*";
  record_options.all_topics = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(4));
  for (const auto & topic : {"/planning1", "/planning2", "/localization", "/status"}) {
    EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) << "Expected topic:" << topic;
  }
}

TEST_F(TestTopicFilter, all_topics_and_exclude_topics)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.exclude_topics = {
    "/invalid_topic",
    "/invalidated_topic",
    "/invisible"};
  record_options.all_topics = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(4));
  for (const auto & topic : {"/planning1", "/planning2", "/localization", "/status"}) {
    EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) << "Expected topic:" << topic;
  }
}

TEST_F(TestTopicFilter, all_topics_and_exclude_type_topics)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.exclude_topic_types = {
    "localization_topic_type",
    "status_topic_type"};
  record_options.all_topics = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(5));
  for (const auto & topic :
    {"/planning1", "/planning2", "/invisible", "/invalidated_topic", "/invalid_topic"})
  {
    EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) << "Expected topic:" << topic;
  }

  EXPECT_TRUE(filtered_topics.find("/localization") == filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/status") == filtered_topics.end());
}

TEST_F(TestTopicFilter, all_services_and_exclude_regex)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.exclude_regex = "/inv.*";
  record_options.all_topics = false;
  record_options.all_services = true;
  record_options.all_actions = false;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(1));
  EXPECT_EQ("/planning_service/_service_event", filtered_topics.begin()->first);
}

TEST_F(TestTopicFilter, all_services_and_exclude_service_events)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.exclude_service_events = {
    "/invalid_service/_service_event",
    "/invalidated_service/_service_event"
  };
  record_options.all_services = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(1));
  EXPECT_EQ("/planning_service/_service_event", filtered_topics.begin()->first);
}

TEST_F(TestTopicFilter, all_topics_all_services_and_exclude_regex)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.all_topics = true;
  record_options.all_services = true;
  record_options.exclude_regex = "/inv.*";
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(5));
  for (const auto & topic :
    {"/planning1", "/planning2", "/localization", "/status", "/planning_service/_service_event"})
  {
    EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) << "Expected topic:" << topic;
  }
}

TEST_F(TestTopicFilter, regex_and_exclude_regex)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.regex = "/invalid.*";
  record_options.exclude_regex = ".invalidated.*";
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(7));
  // Matched topic
  EXPECT_TRUE(filtered_topics.find("/invalid_topic") != filtered_topics.end());
  // Matched service
  EXPECT_TRUE(filtered_topics.find("/invalid_service/_service_event") != filtered_topics.end());
  // Matched action
  check_action_interfaces_exist(filtered_topics, "/invalid_action");
}

TEST_F(TestTopicFilter, regex_and_exclude_topics)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.regex = "/invalid.*";
  record_options.exclude_topics = {"/invalidated_topic"};
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(13));
  // Matched topic
  EXPECT_TRUE(filtered_topics.find("/invalid_topic") != filtered_topics.end());
  // Matched service
  EXPECT_TRUE(filtered_topics.find("/invalid_service/_service_event") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/invalidated_service/_service_event") != filtered_topics.end());
  // Matched action
  check_action_interfaces_exist(filtered_topics, "/invalid_action");
  check_action_interfaces_exist(filtered_topics, "/invalidated_action");
}

TEST_F(TestTopicFilter, regex_and_exclude_service_events)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.regex = "/invalid.*";
  record_options.exclude_service_events = {"/invalidated_service/_service_event"};
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(13));
  // Matched topic
  EXPECT_TRUE(filtered_topics.find("/invalid_topic") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/invalidated_topic") != filtered_topics.end());
  // Matched service
  EXPECT_TRUE(filtered_topics.find("/invalid_service/_service_event") != filtered_topics.end());
  // Matched action
  check_action_interfaces_exist(filtered_topics, "/invalid_action");
  check_action_interfaces_exist(filtered_topics, "/invalidated_action");
}

TEST_F(TestTopicFilter, regex_and_exclude_actions)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.regex = "/invalid.*";
  record_options.exclude_actions = {
    "/invalidated_action"
  };
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(9));
  // Matched topic
  EXPECT_TRUE(filtered_topics.find("/invalid_topic") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/invalidated_topic") != filtered_topics.end());
  // Matched service
  EXPECT_TRUE(filtered_topics.find("/invalid_service/_service_event") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/invalidated_service/_service_event") != filtered_topics.end());
  // Matched action
  check_action_interfaces_exist(filtered_topics, "/invalid_action");
}

TEST_F(TestTopicFilter, regex_filter)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.regex = "^/inval";
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);

  EXPECT_THAT(filtered_topics, SizeIs(14));

  // Matched topic and service
  for (const auto & topic :
    {"/invalid_topic", "/invalidated_topic", "/invalid_service/_service_event",
      "/invalidated_service/_service_event"})
  {
    EXPECT_TRUE(filtered_topics.find(topic) != filtered_topics.end()) << "Expected topic:" << topic;
  }

  // Matched action
  check_action_interfaces_exist(filtered_topics, "/invalid_action");
  check_action_interfaces_exist(filtered_topics, "/invalidated_action");
}

TEST_F(TestTopicFilter, all_topics_overrides_regex)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.regex = "/status";
  record_options.all_topics = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics, SizeIs(7));
}

TEST_F(TestTopicFilter, topic_types)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.topic_types = {{"planning_topic_type"}};
  record_options.all_topics = false;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics, SizeIs(2));
  EXPECT_TRUE(filtered_topics.find("/planning1") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/planning2") != filtered_topics.end());
}

TEST_F(TestTopicFilter, topic_types_topic_names_and_regex)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.topic_types = {{"planning_topic_type"}};
  record_options.topics = {{"/localization"}};
  record_options.regex = "^/stat";
  record_options.all_topics = false;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics, SizeIs(4));
  EXPECT_TRUE(filtered_topics.find("/planning1") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/planning2") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/localization") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/status") != filtered_topics.end());
}

TEST_F(TestTopicFilter, topic_types_do_not_overlap_with_services)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.topic_types = {{"planning_topic_type"}, {"service/srv/planning_service_Event"}};
  record_options.all_topics = false;
  record_options.all_services = false;
  record_options.services = {"/invalidated_service/_service_event"};
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics, SizeIs(3));
  EXPECT_TRUE(filtered_topics.find("/planning1") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/planning2") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find(record_options.services[0]) != filtered_topics.end());
}

TEST_F(TestTopicFilter, all_topics_overrides_topic_types)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.topic_types = {{"planning_topic_type"}};
  record_options.all_topics = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics, SizeIs(7));
}

TEST_F(TestTopicFilter, all_services_overrides_topic_types)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.topic_types = {{"planning_topic_type"}, {"service/srv/planning_service_Event"}};
  record_options.all_topics = false;
  record_options.all_services = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics, SizeIs(5));
  EXPECT_TRUE(filtered_topics.find("/planning1") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/planning2") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/invalidated_service/_service_event") != filtered_topics.end());
}

TEST_F(TestTopicFilter, do_not_print_warning_about_unknown_types_if_topic_is_not_selected) {
  {  // Check for topics explicitly selected via "topics" list
    rosbag2_transport::RecordOptions record_options;
    // Select only one topic with name "/planning1" via topic list
    record_options.topics = {"/planning1"};
    record_options.all_topics = false;
    record_options.all_services = false;
    record_options.all_actions = false;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, false};
    testing::internal::CaptureStderr();
    auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
    std::string test_output = testing::internal::GetCapturedStderr();
    ASSERT_EQ(0u, filtered_topics.size());
    EXPECT_TRUE(
      test_output.find(
        "Topic '/invalid_topic' has unknown type 'invalid_topic_type'") == std::string::npos);
    EXPECT_TRUE(
      test_output.find(
        "Topic '/planning1' has unknown type 'planning_topic_type'") != std::string::npos);
  }

  {  // Check for topics selected via regex
    rosbag2_transport::RecordOptions record_options;
    // Select topics wth name starting from "/planning" via regex
    record_options.regex = "^/planning";
    record_options.all_topics = false;
    record_options.all_services = false;
    record_options.all_actions = false;
    rosbag2_transport::TopicFilter filter{record_options, nullptr, false};
    testing::internal::CaptureStderr();
    auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
    std::string test_output = testing::internal::GetCapturedStderr();

    ASSERT_EQ(2u, filtered_topics.size());
    EXPECT_TRUE(
      filtered_topics.find("/planning_action/_action/cancel_goal/_service_event") !=
      filtered_topics.end());
    EXPECT_TRUE(
        filtered_topics.find("/planning_action/_action/status") != filtered_topics.end());

    EXPECT_TRUE(
      test_output.find(
        "Topic '/invalid_topic' has unknown type 'invalid_topic_type'") == std::string::npos);
    EXPECT_TRUE(
      test_output.find(
        "Topic '/planning1' has unknown type 'planning_topic_type'") != std::string::npos);
    // Expected to print warning only once for the same topic type
    EXPECT_TRUE(
      test_output.find(
        "Topic '/planning2' has unknown type 'planning_topic_type'") == std::string::npos);

    EXPECT_TRUE(
      test_output.find(
        "Topic '/planning_service/_service_event' has unknown type "
        "'service/srv/planning_service_Event'") != std::string::npos);

    EXPECT_TRUE(test_output.find("'/planning_action/_action/feedback' has unknown type "
      "'unknown_pkg/action/Planning_FeedbackMessage'") != std::string::npos);
    EXPECT_TRUE(test_output.find("'/planning_action/_action/get_result/_service_event' has "
      "unknown type 'unknown_pkg/action/Planning_GetResult_Event'") != std::string::npos);
    EXPECT_TRUE(test_output.find("'/planning_action/_action/send_goal/_service_event'"
      " has unknown type 'unknown_pkg/action/Planning_SendGoal_Event'") != std::string::npos);
  }
}

TEST_F(TestTopicFilter, all_services_overrides_regex)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.regex = "/no_exist_service";
  record_options.all_services = true;

  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics, SizeIs(3));
}

TEST_F(TestTopicFilter, all_topics_and_all_services_overrides_regex)
{
  rosbag2_transport::RecordOptions record_options;
  record_options.regex = "/status";
  record_options.all_topics = true;
  record_options.all_services = true;
  rosbag2_transport::TopicFilter filter{record_options, nullptr, true};
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics, SizeIs(10));
}

TEST_F(TestTopicFilter, test_topic_selected_by_lists_or_regex_caching) {
  // Create a TopicFilterForTest with simple options
  rosbag2_transport::RecordOptions record_options{};
  record_options.all_topics = true;
  TopicFilterForTest filter{record_options, nullptr, true};

  const std::string topic_name1 = "/planning1";
  const std::string topic_name2 = "/planning2";
  const std::string topic_type = "planning_topic_type";
  const std::string topic_name_type_delimiter = filter.get_topic_name_and_type_delimiter();

  // Initial cache should be empty
  EXPECT_TRUE(filter.get_topic_selected_by_lists_or_regex_cache().empty());

  // First take_topic call should add to cache
  // Note: We are not using topic_selected_by_lists_or_regex(...) directly here because the caching
  // for the selected topics implemented in the take_topic(...)
  EXPECT_TRUE(filter.take_topic(topic_name1, {topic_type}));
  EXPECT_EQ(filter.get_topic_selected_by_lists_or_regex_cache().size(), 1);
  auto find_in_cache_it =
    filter.get_topic_selected_by_lists_or_regex_cache().find(
      topic_name1 + topic_name_type_delimiter + topic_type);
  ASSERT_TRUE(find_in_cache_it != filter.get_topic_selected_by_lists_or_regex_cache().end());
  ASSERT_TRUE(find_in_cache_it->second);

  // Second call with same parameters should use cache
  find_in_cache_it->second = false;  // Modify cached value to test that cache being used
  EXPECT_FALSE(filter.take_topic(topic_name1, {topic_type}));
  EXPECT_EQ(filter.get_topic_selected_by_lists_or_regex_cache().size(), 1);  // Cache size unchanged

  // Call with different parameters should add new entry
  EXPECT_TRUE(filter.take_topic(topic_name2, {topic_type}));
  EXPECT_EQ(filter.get_topic_selected_by_lists_or_regex_cache().size(), 2);
}

TEST_F(TestTopicFilter, test_type_is_known_caching) {
  // Create a TopicFilterForTest with allow_unknown_types = true
  rosbag2_transport::RecordOptions record_options{};
  TopicFilterForTest filter{record_options, nullptr, true};

  // Initial cache should be empty
  EXPECT_TRUE(filter.get_known_topic_types_cache().empty());
  EXPECT_TRUE(filter.get_already_warned_unknown_types().empty());

  // First call for unknown type should add to cache and set already_warned_unknown_types
  testing::internal::CaptureStderr();
  EXPECT_FALSE(filter.type_is_known("/planning1", "planning_topic_type"));
  std::string output = testing::internal::GetCapturedStderr();
  EXPECT_EQ(filter.get_already_warned_unknown_types().size(), 1);
  EXPECT_THAT(output, HasSubstr("Topic '/planning1' has unknown type 'planning_topic_type'"));

  EXPECT_EQ(filter.get_known_topic_types_cache().size(), 1);
  auto find_in_cache_it = filter.get_known_topic_types_cache().find("planning_topic_type");
  ASSERT_TRUE(find_in_cache_it != filter.get_known_topic_types_cache().end());
  ASSERT_FALSE(find_in_cache_it->second);

  // Second call with same type should use cache and not warn again
  find_in_cache_it->second = true;  // Modify cached value to true to test that cache being used
  testing::internal::CaptureStderr();
  EXPECT_TRUE(filter.type_is_known("/planning2", "planning_topic_type"));
  std::string output2 = testing::internal::GetCapturedStderr();
  EXPECT_TRUE(output2.empty());
  EXPECT_EQ(filter.get_known_topic_types_cache().size(), 1);  // Cache size unchanged
}

TEST_F(TestTopicFilter, test_filter_topics_uses_caching) {
  rosbag2_transport::RecordOptions record_options{};
  record_options.all_topics = true;
  TopicFilterForTest filter{record_options, nullptr, false};

  // Initial caches should be empty
  EXPECT_TRUE(filter.get_topic_selected_by_lists_or_regex_cache().empty());
  EXPECT_TRUE(filter.get_known_topic_types_cache().empty());

  // First call should populate caches
  auto filtered_topics = filter.filter_topics(topics_services_actions_with_types_);
  // No known topic types, so no topics pass filter
  EXPECT_THAT(filtered_topics, SizeIs(0));

  // Should have entries in both caches now
  EXPECT_FALSE(filter.get_topic_selected_by_lists_or_regex_cache().empty());
  EXPECT_FALSE(filter.get_known_topic_types_cache().empty());

  // Test that calling filter_topics again uses the caches
  for (auto & [topic_type, is_known] : filter.get_known_topic_types_cache()) {
    EXPECT_FALSE(is_known) << "topic_type: " << topic_type;  // Expect that all types are unknown
    // Set all types to known to test that caching is used and some topics are returned
    is_known = true;
  }

  auto filtered_topics2 = filter.filter_topics(topics_services_actions_with_types_);
  EXPECT_THAT(filtered_topics2, SizeIs(Gt(0)));  // Should have some topics now
}

TEST_F(TestTopicFilter, topic_selected_by_lists_or_regex_service_topics) {
  // Test specifically for service topic selection with regex
  rosbag2_transport::RecordOptions record_options{};
  record_options.regex = "^/planning_service";
  TopicFilterForTest filter{record_options, nullptr, true};

  EXPECT_TRUE(filter.topic_selected_by_lists_or_regex(
    "/planning_service/_service_event", "service/srv/planning_service_Event"));
  EXPECT_FALSE(filter.topic_selected_by_lists_or_regex(
    "/invalid_service/_service_event", "service/srv/planning_service_Event"));
}

TEST_F(TestTopicFilter, topic_selected_by_lists_or_regex_action_topics) {
  // Test specifically for action topic selection with regex
  rosbag2_transport::RecordOptions record_options{};
  record_options.regex = "^/planning_action";
  TopicFilterForTest filter{record_options, nullptr, true};

  EXPECT_TRUE(filter.topic_selected_by_lists_or_regex(
    "/planning_action/_action/status", "action_msgs/msg/GoalStatusArray"));
  EXPECT_TRUE(filter.topic_selected_by_lists_or_regex(
    "/planning_action/_action/feedback", "unknown_pkg/action/Planning_FeedbackMessage"));
  EXPECT_FALSE(filter.topic_selected_by_lists_or_regex(
    "/invalid_action/_action/status", "action_msgs/msg/GoalStatusArray"));
}

TEST_F(TestTopicFilter, take_topic_uses_cache) {
  rosbag2_transport::RecordOptions record_options{};
  record_options.all_topics = true;
  TopicFilterForTest filter{record_options, nullptr, false};

  const std::string topic_name = "/planning_service";
  const std::string topic_type = "planning_topic_type";
  const std::string topic_name_type_delimiter = filter.get_topic_name_and_type_delimiter();

  // Initial caches should be empty
  EXPECT_TRUE(filter.get_topic_selected_by_lists_or_regex_cache().empty());
  EXPECT_TRUE(filter.get_known_topic_types_cache().empty());

  // First call should populate caches
  EXPECT_FALSE(filter.take_topic(topic_name, {topic_type}));

  // Should have entries in both caches now
  EXPECT_FALSE(filter.get_topic_selected_by_lists_or_regex_cache().empty());
  EXPECT_FALSE(filter.get_known_topic_types_cache().empty());

  auto find_in_known_topics_cache_it = filter.get_known_topic_types_cache().find(topic_type);
  ASSERT_TRUE(find_in_known_topics_cache_it != filter.get_known_topic_types_cache().end());
  ASSERT_FALSE(find_in_known_topics_cache_it->second);
  find_in_known_topics_cache_it->second = true;  // Set to known type to allow topic to pass filter

  // Check that calling again should use the known topic types cache
  EXPECT_TRUE(filter.take_topic(topic_name, {topic_type}));

  // Check that topic_selected_by_lists_or_regex_cache is used
  auto find_in_selected_topics_cache_it =
    filter.get_topic_selected_by_lists_or_regex_cache().find(
     topic_name + topic_name_type_delimiter + topic_type);
  ASSERT_TRUE(find_in_selected_topics_cache_it !=
              filter.get_topic_selected_by_lists_or_regex_cache().end());
  EXPECT_TRUE(find_in_selected_topics_cache_it->second);
  // Modify cached value to test that cache being used
  find_in_selected_topics_cache_it->second = false;
  EXPECT_FALSE(filter.take_topic(topic_name, {topic_type}));
}

// Minimal stub for NodeGraphInterface to simulate unpublished topics
class UnpublishedNodeGraphStub : public rclcpp::node_interfaces::NodeGraphInterface
{
public:
  // Return empty publishers for any topic to mark it unpublished
  std::vector<rclcpp::TopicEndpointInfo> get_publishers_info_by_topic(
    const std::string & /*topic_name*/,
    bool /*no_mangle*/ = false) const override
  {
    return {};
  }

  // Return empty subscriptions; not relevant for this test
  std::vector<rclcpp::TopicEndpointInfo> get_subscriptions_info_by_topic(
    const std::string & /*topic_name*/,
    bool /*no_mangle*/ = false) const override
  {
    return {};
  }

  // Topics/services names and types
  std::map<std::string, std::vector<std::string>> get_topic_names_and_types(
    bool /*no_demangle*/ = false) const override
  {
    return {};
  }

  std::map<std::string, std::vector<std::string>> get_service_names_and_types() const override
  {
    return {};
  }

  std::map<std::string, std::vector<std::string>> get_service_names_and_types_by_node(
    const std::string & /*node_name*/,
    const std::string & /*namespace_*/) const override
  {
    return {};
  }

  std::map<std::string, std::vector<std::string>> get_client_names_and_types_by_node(
    const std::string & /*node_name*/,
    const std::string & /*namespace_*/) const override
  {
    return {};
  }

  std::map<std::string, std::vector<std::string>> get_publisher_names_and_types_by_node(
    const std::string & /*node_name*/,
    const std::string & /*namespace_*/,
    bool /*no_demangle*/ = false) const override
  {
    return {};
  }

  std::map<std::string, std::vector<std::string>> get_subscriber_names_and_types_by_node(
    const std::string & /*node_name*/,
    const std::string & /*namespace_*/,
    bool /*no_demangle*/ = false) const override
  {
    return {};
  }

  // Node names related APIs
  std::vector<std::string> get_node_names() const override {return {};}

  std::vector<std::tuple<std::string, std::string, std::string>>
  get_node_names_with_enclaves() const override {return {};}

  std::vector<std::pair<std::string, std::string>>
  get_node_names_and_namespaces() const override {return {};}

  // Counts
  size_t count_publishers(const std::string & /*topic_name*/) const override {return 0;}
  size_t count_subscribers(const std::string & /*topic_name*/) const override {return 0;}
  size_t count_clients(const std::string & /*service_name*/) const override {return 0;}
  size_t count_services(const std::string & /*service_name*/) const override {return 0;}

  // Graph condition/event APIs
  const rcl_guard_condition_t * get_graph_guard_condition() const override {return nullptr;}
  void notify_graph_change() override {}
  void notify_shutdown() override {}
  rclcpp::Event::SharedPtr get_graph_event() override {return nullptr;}
  void wait_for_graph_change(
    rclcpp::Event::SharedPtr /*event*/,
    std::chrono::nanoseconds /*timeout*/) override {}
  size_t count_graph_users() const override {return 0;}

  // Parameter/service endpoint info APIs
  std::vector<rclcpp::ServiceEndpointInfo> get_clients_info_by_service(
    const std::string & /*service_name*/, bool /*no_mangle*/ = false) const override
  {
    return {};
  }

  std::vector<rclcpp::ServiceEndpointInfo> get_servers_info_by_service(
    const std::string & /*service_name*/, bool /*no_mangle*/ = false) const override
  {
    return {};
  }
};

TEST_F(TestTopicFilter, static_topics_are_not_filtered_by_unpublished_option)
{
  // Prepare topics: one static and one regular
  std::map<std::string, std::vector<std::string>> topics_and_types {
    {"/static_topic1", {"test_msgs/BasicTypes"}},
    {"/static_topic2", {"test_msgs/BasicTypes"}},
    {"/regular_topic1", {"test_msgs/BasicTypes"}},
    {"/regular_topic2", {"test_msgs/BasicTypes"}},
  };

  rosbag2_transport::RecordOptions record_options;
  record_options.topics = {"/static_topic", "/regular_topic"};
  record_options.include_unpublished_topics = false;  // filter unpublished topics

  // Provide static topic list; "/static_topic" should bypass unpublished filtering
  std::vector<std::pair<std::string, std::string>> static_topics_and_types = {
    {"/static_topic1", "test_msgs/BasicTypes"},
    {"/static_topic2", "test_msgs/BasicTypes"},
  };

  auto node_graph = std::make_shared<UnpublishedNodeGraphStub>();

  rosbag2_transport::TopicFilter filter{
    record_options,
    node_graph,
    true,    // allow unknown types to avoid type filtering noise
    static_topics_and_types
  };

  auto filtered_topics = filter.filter_topics(topics_and_types);

  // Expect static topic remains, regular unpublished topics are filtered out
  ASSERT_EQ(2u, filtered_topics.size());
  EXPECT_TRUE(filtered_topics.find("/static_topic1") != filtered_topics.end());
  EXPECT_TRUE(filtered_topics.find("/static_topic2") != filtered_topics.end());
  EXPECT_FALSE(filtered_topics.find("/regular_topic1") != filtered_topics.end());
  EXPECT_FALSE(filtered_topics.find("/regular_topic2") != filtered_topics.end());
}
