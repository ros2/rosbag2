// Copyright 2023 Open Source Robotics Foundation, Inc.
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

#ifndef ROSBAG2_TRANSPORT__CONFIG_OPTIONS_FROM_NODE_PARAMS_HPP_
#define ROSBAG2_TRANSPORT__CONFIG_OPTIONS_FROM_NODE_PARAMS_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/node.hpp"
#include "rosbag2_transport/play_options.hpp"
#include "rosbag2_transport/record_options.hpp"
#include "rosbag2_storage/storage_options.hpp"

namespace rosbag2_transport
{
rosbag2_transport::PlayOptions
get_play_options_from_node_params(rclcpp::Node & node);

rosbag2_transport::RecordOptions
get_record_options_from_node_params(rclcpp::Node & node);

rosbag2_storage::StorageOptions
get_storage_options_from_node_params(rclcpp::Node & node);

/// Return true if the record options select something to record: all topics, services or
/// actions, a list of topics, topic types, services or actions, a regex or static topics.
bool
has_record_selection(const rosbag2_transport::RecordOptions & record_options);

/// Log a warning for each parameter override of the node that starts with one of the given
/// prefixes (for example "record.") but was not declared, as those are ignored.
void
warn_about_undeclared_parameters(
  rclcpp::Node & node, const std::vector<std::string> & prefixes);
}  // namespace rosbag2_transport

#endif  // ROSBAG2_TRANSPORT__CONFIG_OPTIONS_FROM_NODE_PARAMS_HPP_
