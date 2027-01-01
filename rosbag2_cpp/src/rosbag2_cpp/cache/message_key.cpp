// Copyright 2027 Nirvik Mazumdar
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

#include "message_key.hpp"

#include <cstddef>
#include <cstdint>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

#include "rclcpp/typesupport_helpers.hpp"
#include "rcutils/allocator.h"
#include "rmw/error_handling.h"
#include "rmw/rmw.h"
#include "rosbag2_cpp/converter.hpp"
#include "rosbag2_cpp/logging.hpp"
#include "rosbag2_cpp/types/introspection_message.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

namespace rosbag2_cpp
{
namespace cache
{
namespace
{
namespace intro = rosidl_typesupport_introspection_cpp;

// Keys are compared only within one topic in this process. Encode individual values
// without struct padding and prefix variable-length fields to avoid ambiguous joins.
void append_size(std::string & key, size_t size)
{
  key.append(reinterpret_cast<const char *>(&size), sizeof(size));
}

void append_fields(std::string & key, const intro::MessageMembers & members, const void * data);

void append_value(std::string & key, const intro::MessageMember & field, const void * value)
{
  const auto * bytes = static_cast<const char *>(value);
  switch (field.type_id_) {
    case intro::ROS_TYPE_BOOLEAN:
    case intro::ROS_TYPE_OCTET:
    case intro::ROS_TYPE_CHAR:
    case intro::ROS_TYPE_INT8:
    case intro::ROS_TYPE_UINT8:
      key.append(bytes, 1);
      break;
    case intro::ROS_TYPE_WCHAR:
    case intro::ROS_TYPE_INT16:
    case intro::ROS_TYPE_UINT16:
      key.append(bytes, 2);
      break;
    case intro::ROS_TYPE_FLOAT:
    case intro::ROS_TYPE_INT32:
    case intro::ROS_TYPE_UINT32:
      key.append(bytes, 4);
      break;
    case intro::ROS_TYPE_DOUBLE:
    case intro::ROS_TYPE_INT64:
    case intro::ROS_TYPE_UINT64:
      key.append(bytes, 8);
      break;
    case intro::ROS_TYPE_LONG_DOUBLE: {
        // A long double may contain padding bytes.
        std::ostringstream stream;
        stream.imbue(std::locale::classic());
        stream << std::hexfloat << *static_cast<const long double *>(value);
        const auto text = stream.str();
        append_size(key, text.size());
        key.append(text);
        break;
      }
    case intro::ROS_TYPE_STRING: {
        const auto & text = *static_cast<const std::string *>(value);
        append_size(key, text.size());
        key.append(text);
        break;
      }
    case intro::ROS_TYPE_WSTRING: {
        const auto & text = *static_cast<const std::u16string *>(value);
        append_size(key, text.size());
        key.append(reinterpret_cast<const char *>(text.data()), text.size() * sizeof(char16_t));
        break;
      }
    case intro::ROS_TYPE_MESSAGE:
      append_fields(key, *static_cast<const intro::MessageMembers *>(field.members_->data), value);
      break;
    default:
      throw std::runtime_error("Unsupported key field type");
  }
}

void append_fields(std::string & key, const intro::MessageMembers & members, const void * data)
{
  for (uint32_t i = 0; i < members.member_count_; ++i) {
    const auto & field = members.members_[i];
    // A nested struct selected as a key contributes all its fields if none are annotated.
    if (members.has_any_key_member_ && !field.is_key_) {
      continue;
    }
    const auto * value = static_cast<const char *>(data) + field.offset_;
    if (!field.is_array_) {
      append_value(key, field, value);
      continue;
    }
    const auto size = field.size_function(value);
    append_size(key, size);
    for (size_t j = 0; j < size; ++j) {
      // std::vector<bool> has no addressable elements.
      if (field.type_id_ == intro::ROS_TYPE_BOOLEAN) {
        bool bit = false;
        field.fetch_function(value, j, &bit);
        key.push_back(bit ? 1 : 0);
      } else {
        append_value(key, field, field.get_const_function(value, j));
      }
    }
  }
}

std::string extract_key(
  const ConverterTypeSupport & support, const rosbag2_storage::SerializedBagMessage & message)
{
  const auto & data = message.serialized_data;
  if (!data || !data->buffer || data->buffer_length == 0 ||
    data->buffer_length > data->buffer_capacity)
  {
    throw std::runtime_error("Invalid serialized message");
  }
  auto allocator = rcutils_get_default_allocator();
  auto decoded = allocate_introspection_message(support.introspection_type_support, &allocator);
  if (rmw_deserialize(data.get(), support.rmw_type_support, decoded->message) != RMW_RET_OK) {
    const std::string reason = rmw_get_error_string().str;
    rmw_reset_error();
    throw std::runtime_error(reason);
  }
  std::string key;
  const auto * members = static_cast<const intro::MessageMembers *>(
    support.introspection_type_support->data);
  append_fields(key, *members, decoded->message);
  return key;
}

}  // namespace

KeyExtractor make_key_extractor(const rosbag2_storage::TopicMetadata & topic)
{
  if (topic.type.empty() || topic.serialization_format != rmw_get_serialization_format()) {
    return {};
  }

  ConverterTypeSupport support{};
  try {
    support.introspection_type_support_library = rclcpp::get_typesupport_library(
      topic.type, "rosidl_typesupport_introspection_cpp");
    support.introspection_type_support = rclcpp::get_message_typesupport_handle(
      topic.type, "rosidl_typesupport_introspection_cpp",
      *support.introspection_type_support_library);
    const auto * members = static_cast<const intro::MessageMembers *>(
      support.introspection_type_support->data);
    if (!members->has_any_key_member_) {
      return {};
    }
    support.type_support_library = rclcpp::get_typesupport_library(
      topic.type, "rosidl_typesupport_cpp");
    support.rmw_type_support = rclcpp::get_message_typesupport_handle(
      topic.type, "rosidl_typesupport_cpp", *support.type_support_library);
  } catch (const std::runtime_error & e) {
    ROSBAG2_CPP_LOG_WARN(
      "Cannot inspect keys on '%s', using per-topic retention: %s", topic.name.c_str(), e.what());
    return {};
  }

  // Keep both libraries alive as long as their type support handles are in use.
  return [support](const auto & message) {return extract_key(support, message);};
}

}  // namespace cache
}  // namespace rosbag2_cpp
