// Copyright 2026 Dexory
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

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rcutils/time.h"
#include "rosbag2_cpp/cache/transient_local_messages_cache.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_test_common/memory_management.hpp"
#include "test_msgs/msg/complex_nested_key.hpp"
#include "test_msgs/msg/keyed_string.hpp"
#include "test_msgs/msg/non_keyed_with_nested_key.hpp"

using namespace testing;  // NOLINT

namespace
{
std::shared_ptr<rosbag2_storage::SerializedBagMessage> make_message(
  const std::string & topic,
  rcutils_time_point_value_t recv_timestamp,
  rcutils_time_point_value_t send_timestamp)
{
  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = topic;
  message->recv_timestamp = recv_timestamp;
  message->send_timestamp = send_timestamp;
  return message;
}

template<typename T>
auto serialize(const T & sample, int stamp)
{
  auto msg = make_message("/sensor", stamp, stamp);
  rosbag2_test_common::MemoryManagement memory;
  msg->serialized_data = memory.serialize_message(std::make_shared<T>(sample));
  return msg;
}

auto keyed_string(const std::string & key, int stamp)
{
  test_msgs::msg::KeyedString sample;
  sample.key = key;
  sample.value = std::to_string(stamp);
  return serialize(sample, stamp);
}
}  // namespace

TEST(TransientLocalMessagesCacheTest, keeps_only_last_n_messages_per_topic)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  cache.add_topic("/map", 2);

  cache.push("/map", make_message("/map", 1, 1));
  cache.push("/map", make_message("/map", 2, 2));
  cache.push("/map", make_message("/map", 3, 3));

  auto messages = cache.get_messages_sorted_by_timestamp();
  ASSERT_THAT(messages.size(), Eq(2u));
  EXPECT_THAT(messages[0]->recv_timestamp, Eq(2));
  EXPECT_THAT(messages[1]->recv_timestamp, Eq(3));
}

TEST(TransientLocalMessagesCacheTest, returns_messages_sorted_across_topics)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  cache.add_topic("/tf_static", 2);
  cache.add_topic("/map", 2);

  cache.push("/tf_static", make_message("/tf_static", 30, 30));
  cache.push("/map", make_message("/map", 10, 10));
  cache.push("/tf_static", make_message("/tf_static", 20, 20));

  auto messages = cache.get_messages_sorted_by_timestamp();
  ASSERT_THAT(messages.size(), Eq(3u));
  EXPECT_THAT(messages[0]->recv_timestamp, Eq(10));
  EXPECT_THAT(messages[1]->recv_timestamp, Eq(20));
  EXPECT_THAT(messages[2]->recv_timestamp, Eq(30));
}

TEST(TransientLocalMessagesCacheTest, throws_on_push_to_unregistered_topic)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  cache.add_topic("/tf_static", 1);

  EXPECT_THROW(
    cache.push("/map", make_message("/map", 1, 1)),
    std::runtime_error);

  auto messages = cache.get_messages_sorted_by_timestamp();
  EXPECT_THAT(messages, IsEmpty());
}

TEST(TransientLocalMessagesCacheTest, resize_and_eviction_are_per_instance)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  const rosbag2_storage::TopicMetadata topic{
    0u, "/sensor", "test_msgs/msg/KeyedString", "cdr", {}, ""};
  EXPECT_THROW(cache.add_topic(topic, 1, 0), std::invalid_argument);
  cache.add_topic(topic, 2, 2);
  cache.push(topic.name, keyed_string("a", 1));
  cache.push(topic.name, keyed_string("b", 2));
  cache.push(topic.name, keyed_string("a", 3));
  cache.push(topic.name, keyed_string("a", 4));
  EXPECT_EQ(cache.size(), 3u);
  cache.add_topic(topic, 1, 2);
  EXPECT_EQ(cache.size(), 2u);
  cache.push(topic.name, keyed_string("", 5));  // Evicts b, the least recently updated key.
  auto messages = cache.get_messages_sorted_by_timestamp();
  ASSERT_EQ(messages.size(), 2u);
  EXPECT_EQ(messages[0]->recv_timestamp, 4);
  EXPECT_EQ(messages[1]->recv_timestamp, 5);
  cache.clear();
  EXPECT_EQ(cache.size(), 0u);
  cache.push(topic.name, keyed_string("a", 6));
  cache.push(topic.name, keyed_string("b", 7));
  EXPECT_EQ(cache.size(), 2u);
  cache.remove_topic(topic.name);
  EXPECT_EQ(cache.size(), 0u);
}

TEST(TransientLocalMessagesCacheTest, uses_only_key_fields_of_nested_messages)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  cache.add_topic({0u, "/sensor", "test_msgs/msg/ComplexNestedKey", "cdr", {}, ""}, 1);
  test_msgs::msg::ComplexNestedKey sample;
  sample.nested_keys.nested_data.key = "x";
  cache.push("/sensor", serialize(sample, 1));
  sample.float64_value = 42.0;
  sample.nested_keys.nested_data.value = "payload";
  cache.push("/sensor", serialize(sample, 2));
  EXPECT_EQ(cache.size(), 1u);
  sample.nested_keys.some_int = 1;
  cache.push("/sensor", serialize(sample, 3));
  sample.nested_keys.nested_data.key = "y";
  cache.push("/sensor", serialize(sample, 4));
  sample.uint32_key = 1;
  cache.push("/sensor", serialize(sample, 5));
  EXPECT_EQ(cache.size(), 4u);
}

TEST(TransientLocalMessagesCacheTest, unkeyed_outer_type_retains_topic_depth)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  cache.add_topic({0u, "/sensor", "test_msgs/msg/NonKeyedWithNestedKey", "cdr", {}, ""}, 1);
  test_msgs::msg::NonKeyedWithNestedKey sample;
  sample.nested_data.key = "a";
  cache.push("/sensor", serialize(sample, 1));
  sample.nested_data.key = "b";
  cache.push("/sensor", serialize(sample, 2));
  auto messages = cache.get_messages_sorted_by_timestamp();
  ASSERT_EQ(messages.size(), 1u);
  EXPECT_EQ(messages[0]->recv_timestamp, 2);
}

TEST(TransientLocalMessagesCacheTest, invalid_key_does_not_evict_valid_history)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  cache.add_topic({0u, "/sensor", "test_msgs/msg/KeyedString", "cdr", {}, ""}, 1);
  cache.push("/sensor", keyed_string("a", 1));
  cache.push("/sensor", make_message("/sensor", 2, 2));
  auto truncated = keyed_string("b", 3);
  truncated->serialized_data->buffer_length = 1;
  cache.push("/sensor", truncated);
  auto messages = cache.get_messages_sorted_by_timestamp();
  ASSERT_EQ(messages.size(), 1u);
  EXPECT_EQ(messages[0]->recv_timestamp, 1);
}

TEST(TransientLocalMessagesCacheTest, non_native_serialization_uses_topic_history)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  cache.add_topic({0u, "/sensor", "test_msgs/msg/KeyedString", "other", {}, ""}, 1);
  cache.push("/sensor", keyed_string("a", 1));
  cache.push("/sensor", keyed_string("b", 2));
  auto messages = cache.get_messages_sorted_by_timestamp();
  ASSERT_EQ(messages.size(), 1u);
  EXPECT_EQ(messages[0]->recv_timestamp, 2);
}

TEST(TransientLocalMessagesCacheTest, caches_converted_payloads_in_arrival_order_on_timestamp_ties)
{
  rosbag2_cpp::cache::TransientLocalMessagesCache cache;
  cache.add_topic({0u, "/sensor", "test_msgs/msg/KeyedString", "cdr", {}, ""}, 1);
  for (const auto i : {1, 2, 3}) {
    auto converted = make_message("/sensor", 42, 42);
    converted->sequence_number = i;
    cache.push("/sensor", converted, *keyed_string(i == 2 ? "b" : "a", i));
  }
  auto messages = cache.get_messages_sorted_by_timestamp();
  ASSERT_EQ(messages.size(), 2u);
  EXPECT_EQ(messages[0]->sequence_number, 2u);
  EXPECT_EQ(messages[1]->sequence_number, 3u);
}
