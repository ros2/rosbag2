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

#include <algorithm>
#include <map>
#include <regex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <unordered_map>

#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rcpputils/split.hpp"
#include "rosbag2_cpp/action_utils.hpp"
#include "rosbag2_cpp/service_utils.hpp"
#include "rclcpp/typesupport_helpers.hpp"

#include "logging.hpp"
#include "rcutils/logging_macros.h"
#include "rosbag2_transport/topic_filter.hpp"

namespace
{
inline bool has_single_type(
  const std::string & topic_name, const std::vector<std::string> & topic_types)
{
  if (topic_types.empty()) {
    ROSBAG2_TRANSPORT_LOG_WARN_STREAM(
      "Topic " << topic_name << " has no associated types. "
        "This case shouldn't occur.");
    return false;
  }
  auto it = topic_types.begin();
  const std::string & reference_type = *it;
  for (; it != topic_types.end(); it++) {
    if (reference_type != *it) {
      ROSBAG2_TRANSPORT_LOG_ERROR_STREAM(
        "Topic '" << topic_name <<
          "' has more than one type associated. Only topics with one type are supported");
      return false;
    }
  }
  return true;
}

/// \brief Determine if a topic is hidden i.e. starting any token of the name with an underscore.
/// @param topic_name - the name of the topic to check
/// @return Return true if the topic is hidden, false otherwise
inline bool topic_is_hidden(const std::string & topic_name)
{
  // According to rclpy's implementation, the indicator for a hidden topic is a leading '_'
  // https://github.com/ros2/rclpy/blob/master/rclpy/rclpy/topic_or_service_is_hidden.py#L15
  auto tokens = rcpputils::split(topic_name, '/', true);  // skip empty
  auto hidden_it = std::find_if(
    tokens.begin(), tokens.end(), [](const auto & token) -> bool {
      return token[0] == '_';
    });
  return hidden_it != tokens.end();
}

inline bool topic_in_list(const std::string & topic_name, const std::vector<std::string> & topics)
{
  auto it = std::find(topics.begin(), topics.end(), topic_name);
  return it != topics.end();
}

inline
bool topic_type_in_list(const std::string & type_name, const std::vector<std::string> & topic_types)
{
  auto it = std::find(topic_types.begin(), topic_types.end(), type_name);
  return it != topic_types.end();
}

inline bool topic_is_unpublished(
  const std::string & topic_name, rclcpp::node_interfaces::NodeGraphInterface & node_graph)
{
  auto publishers_info = node_graph.get_publishers_info_by_topic(topic_name);
  return publishers_info.empty();
}

/// \brief Determine if a topic is a leaf topic (i.e. has no subscribers).
/// @param topic_name - the name of the topic to check
/// @param node_graph  - the node graph interface to use for checking
/// @return Return true if the topic is a leaf topic (has no subscribers), false otherwise
inline bool is_leaf_topic(
  const std::string & topic_name, rclcpp::node_interfaces::NodeGraphInterface & node_graph)
{
  auto subscriptions_info = node_graph.get_subscriptions_info_by_topic(topic_name);
  return subscriptions_info.empty();
}
}  // namespace

namespace rosbag2_transport
{

TopicFilter::TopicFilter(
  RecordOptions record_options,
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr node_graph,
  bool allow_unknown_types,
  const std::vector<std::pair<std::string, std::string>> & static_topic_names_and_types)
: record_options_(std::move(record_options)),
  allow_unknown_types_(allow_unknown_types),
  node_graph_(std::move(node_graph))
{
  if (record_options_.actions.size() > 0) {
    for ( auto & action_name : record_options_.actions ) {
      auto action_interface_names =
        rosbag2_cpp::action_name_to_action_interface_names(action_name);
      include_action_interface_names_.insert(
        action_interface_names.begin(), action_interface_names.end());
    }
  }

  if (record_options_.exclude_actions.size() > 0) {
    for ( auto & action_name : record_options_.exclude_actions ) {
      auto action_interface_names =
        rosbag2_cpp::action_name_to_action_interface_names(action_name);
      exclude_action_interface_names_.insert(
        action_interface_names.begin(), action_interface_names.end());
    }
  }

  static_topics_and_services_.reserve(static_topic_names_and_types.size());
  for (const auto & [static_topic_name, _] : static_topic_names_and_types) {
    static_topics_and_services_.push_back(static_topic_name);
  }
}

TopicFilter::~TopicFilter() = default;

std::unordered_map<std::string, std::string> TopicFilter::filter_topics(
  const std::map<std::string, std::vector<std::string>> & all_topic_names_and_types)
{
  std::unordered_map<std::string, std::string> filtered_topics;
  for (const auto & [topic_name, topic_types] : all_topic_names_and_types) {
    if (take_topic(topic_name, topic_types)) {
      filtered_topics.insert(std::make_pair(topic_name, topic_types[0]));
    }
  }
  return filtered_topics;
}

bool TopicFilter::topic_selected_by_lists_or_regex(
  const std::string & topic_name,
  const std::string & topic_type)
{
  bool is_action_topic = rosbag2_cpp::is_topic_belong_to_action(topic_name, topic_type);
  bool is_service_event_topic = false;
  if (!is_action_topic) {
    is_service_event_topic = rosbag2_cpp::is_service_event_topic(topic_name, topic_type);
  }

  if (!is_service_event_topic && !is_action_topic) {
    // Regular topic
    if (!record_options_.all_topics &&
      record_options_.topics.empty() &&
      static_topics_and_services_.empty() &&
      record_options_.topic_types.empty() &&
      record_options_.regex.empty() &&
      !record_options_.include_hidden_topics)
    {
      // Note: This check is needed to avoid extra checks in case if only services (not topics)
      // needs to be selected.
      return false;
    }

    if (!record_options_.all_topics) {
      // Not in include topic list. Note: all_topics shall override include topic lists
      if (!topic_in_list(topic_name, record_options_.topics) &&
        !topic_in_list(topic_name, static_topics_and_services_) &&
        !topic_type_in_list(topic_type, record_options_.topic_types))
      {
        // Not match include regex
        if (!record_options_.regex.empty()) {
          std::regex include_regex(record_options_.regex);
          if (!std::regex_search(topic_name, include_regex)) {
            return false;
          }
        } else {
          return false;
        }
      }
    }

    if (topic_type_in_list(topic_type, record_options_.exclude_topic_types)) {
      return false;
    }

    if (topic_in_list(topic_name, record_options_.exclude_topics)) {
      return false;
    }

    if (!record_options_.exclude_regex.empty()) {
      std::regex exclude_regex(record_options_.exclude_regex);
      if (std::regex_search(topic_name, exclude_regex)) {
        return false;
      }
    }

    if (!record_options_.include_hidden_topics && topic_is_hidden(topic_name)) {
      RCUTILS_LOG_WARN_ONCE_NAMED(
        ROSBAG2_TRANSPORT_PACKAGE_NAME,
        "Hidden topics are not recorded. Enable them with --include-hidden-topics");
      return false;
    }
  } else if (is_service_event_topic) {
    // Service event topic
    if (!record_options_.all_services &&
      record_options_.services.empty() &&
      static_topics_and_services_.empty() &&
      record_options_.regex.empty())
    {
      // Note: This check is needed to avoid extra checks and service name conversion in case
      // if only topics (not services) needs to be selected.
      return false;
    }

    // Convert service event topic name to service name
    auto service_name = rosbag2_cpp::service_event_topic_name_to_service_name(topic_name);

    if (!record_options_.all_services) {
      // Not in include service list
      if (!topic_in_list(topic_name, record_options_.services) &&
        !topic_in_list(topic_name, static_topics_and_services_))
      {
        // Not match include regex
        if (!record_options_.regex.empty()) {
          std::regex include_regex(record_options_.regex);
          if (!std::regex_search(service_name, include_regex)) {
            return false;
          }
        } else {
          return false;
        }
      }
    }

    if (topic_in_list(topic_name, record_options_.exclude_service_events)) {
      return false;
    }

    if (!record_options_.exclude_regex.empty()) {
      std::regex exclude_regex(record_options_.exclude_regex);
      if (std::regex_search(service_name, exclude_regex)) {
        return false;
      }
    }
  } else if (is_action_topic) {
    // action topic

    // Check if topics for action need to be recorded
    if (!record_options_.all_actions &&
      static_topics_and_services_.empty() &&
      record_options_.actions.empty() &&
      record_options_.topics.empty() &&
      record_options_.regex.empty())
    {
      return false;
    }

    // Convert topic name to action name
    auto action_name = rosbag2_cpp::action_interface_name_to_action_name(topic_name);

    bool selected_as_topic = false;
    if (!record_options_.all_actions &&
      !topic_in_list(topic_name, static_topics_and_services_))
    {
      // Not in include action interface list
      if (include_action_interface_names_.find(topic_name) ==
        include_action_interface_names_.end())
      {
        bool selected_by_regex = false;
        if (!record_options_.regex.empty()) {
          std::regex include_regex(record_options_.regex);
          selected_by_regex = std::regex_search(action_name, include_regex);
        }
        if (!selected_by_regex) {
          // An exact match in the topics list selects an individual action
          // interface topic (e.g. only the status topic of an action). Whole-action
          // selection takes precedence over this fallback.
          selected_as_topic = topic_in_list(topic_name, record_options_.topics);
          if (!selected_as_topic) {
            return false;
          }
        }
      }
    }

    if (selected_as_topic) {
      // Keep parity with regular topic handling when selected via the topics
      // list: honor hidden-topic gating and topic exclusions.
      if (!record_options_.include_hidden_topics && topic_is_hidden(topic_name)) {
        RCUTILS_LOG_WARN_ONCE_NAMED(
          ROSBAG2_TRANSPORT_PACKAGE_NAME,
          "Hidden topics are not recorded. Enable them with --include-hidden-topics");
        return false;
      }
      if (topic_in_list(topic_name, record_options_.exclude_topics)) {
        return false;
      }
      // Apply exclude_regex against the topic name (not the action name) for
      // parity with regular topic handling.
      if (!record_options_.exclude_regex.empty()) {
        std::regex exclude_regex(record_options_.exclude_regex);
        if (std::regex_search(topic_name, exclude_regex)) {
          return false;
        }
      }
    }

    if (exclude_action_interface_names_.find(topic_name) !=
      exclude_action_interface_names_.end())
    {
      return false;
    }

    if (!record_options_.exclude_regex.empty()) {
      std::regex exclude_regex(record_options_.exclude_regex);
      if (std::regex_search(action_name, exclude_regex)) {
        return false;
      }
    }
  }
  return true;
}

bool TopicFilter::take_topic(
  const std::string & topic_name, const std::vector<std::string> & topic_types)
{
  if (!has_single_type(topic_name, topic_types)) {
    return false;
  }

  const std::string & topic_type = topic_types[0];

  bool topic_selected = false;
  // Check cache first
  auto lists_or_regex_cache_it =
    topic_selected_by_lists_or_regex_cache_.find(
      topic_name + kTopicNameTypeDelimiter_ + topic_type);

  if (lists_or_regex_cache_it != topic_selected_by_lists_or_regex_cache_.end()) {
    topic_selected = lists_or_regex_cache_it->second;
  } else {
    topic_selected = topic_selected_by_lists_or_regex(topic_name, topic_type);
    topic_selected_by_lists_or_regex_cache_[topic_name + kTopicNameTypeDelimiter_ + topic_type] =
      topic_selected;
  }

  if (!topic_selected) {
    return false;
  }

  if (!allow_unknown_types_ && !type_is_known(topic_name, topic_type)) {
    return false;
  }

  if (!topic_in_list(topic_name, static_topics_and_services_) &&
    !record_options_.include_unpublished_topics && node_graph_ &&
    topic_is_unpublished(topic_name, *node_graph_))
  {
    return false;
  }

  if (record_options_.ignore_leaf_topics && node_graph_ &&
    is_leaf_topic(topic_name, *node_graph_))
  {
    return false;
  }

  return true;
}

bool TopicFilter::type_is_known(const std::string & topic_name, const std::string & topic_type)
{
  bool type_known = false;
  // Check cache first
  auto cache_it = known_topic_types_cache_.find(topic_type);
  if (cache_it != known_topic_types_cache_.end()) {
    type_known = cache_it->second;
  } else {
    try {
      // The package may be found but not contain this type, e.g. if it is an older version.
      // Look up the type itself, as creating the subscription would throw if it is missing.
      auto library = rclcpp::get_typesupport_library(topic_type, "rosidl_typesupport_cpp");
      (void)rclcpp::get_message_typesupport_handle(topic_type, "rosidl_typesupport_cpp", *library);
      type_known = true;
    } catch (std::runtime_error & e) {
      if (already_warned_unknown_types_.find(topic_type) == already_warned_unknown_types_.end()) {
        already_warned_unknown_types_.emplace(topic_type);
        ROSBAG2_TRANSPORT_LOG_WARN_STREAM(
          "Topic '" << topic_name <<
            "' has unknown type '" << topic_type <<
            "' . Only topics with known type are supported. Reason: '" << e.what());
      }
    }
    known_topic_types_cache_[topic_type] = type_known;
  }
  return type_known;
}

}  // namespace rosbag2_transport
