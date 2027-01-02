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

#ifndef ROSBAG2_CPP__CACHE__TRANSIENT_LOCAL_MESSAGES_CACHE_HPP_
#define ROSBAG2_CPP__CACHE__TRANSIENT_LOCAL_MESSAGES_CACHE_HPP_

#include <cstddef>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "rosbag2_cpp/visibility_control.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/topic_metadata.hpp"

namespace rosbag2_cpp
{
namespace cache
{

/// \brief Thread-safe FIFO history for transient-local topics and keyed instances.
///
/// Retains the last N messages per instance for bag splits and snapshots.
class ROSBAG2_CPP_PUBLIC TransientLocalMessagesCache
{
public:
  /// \brief Add a topic to the cache with a specified queue depth.
  /// If the topic already exists, its queue depth will be updated. If the new depth is smaller
  /// than the current number of cached messages, the oldest messages will be discarded.
  /// \param topic_name The name of the topic.
  /// \param queue_depth The maximum number of messages to store for this topic.
  /// \throws std::invalid_argument if the queue depth is zero.
  void add_topic(const std::string & topic_name, size_t queue_depth);

  /// \brief Register a typed topic. Apply the depth per instance when key fields are available.
  /// At the instance limit, a new key replaces the least recently updated instance.
  /// \throws std::invalid_argument if queue_depth or max_instances is zero.
  void add_topic(
    const rosbag2_storage::TopicMetadata & topic, size_t queue_depth, size_t max_instances = 1024);

  /// \brief Remove a topic and all its cached messages from the cache.
  /// \param topic_name The name of the topic to remove. No-op if the topic does not exist.
  void remove_topic(const std::string & topic_name);

  /// \brief Check whether a topic is registered in the cache.
  /// \param topic_name The name of the topic.
  /// \return true if the topic exists in the cache, false otherwise.
  bool has_topic(const std::string & topic_name) const;

  /// \brief Push a message into the cache for a given topic.
  /// If the queue is full, the oldest message will be discarded.
  /// \param topic_name The name of the topic.
  /// \param message The serialized message to cache.
  /// \throws std::runtime_error if the topic has not been registered via add_topic().
  void push(
    const std::string & topic_name,
    rosbag2_storage::SerializedBagMessageConstSharedPtr message);

  /// \brief Use the original input for key extraction when caching a converted message.
  void push(
    const std::string & topic_name,
    rosbag2_storage::SerializedBagMessageConstSharedPtr message,
    const rosbag2_storage::SerializedBagMessage & input);

  /// \brief Retrieve all cached messages across all topics, sorted by timestamp.
  /// Messages are sorted by recv_timestamp first, then send_timestamp, then topic_name.
  /// \return A vector of cached messages sorted by timestamp.
  std::vector<rosbag2_storage::SerializedBagMessageSharedPtr>
  get_messages_sorted_by_timestamp() const;

  /// \brief Clear all cached messages from all topics without removing the topic registrations.
  void clear();

  /// \brief Get the total number of cached messages across all topics.
  /// \return The total number of cached messages.
  size_t size() const;

private:
  struct InstanceIndex;
  using Messages = std::list<rosbag2_storage::SerializedBagMessageConstSharedPtr>;

  struct TopicQueue
  {
    size_t max_depth{0};
    Messages messages;
    std::shared_ptr<InstanceIndex> instances;
  };

  mutable std::mutex mutex_;
  std::unordered_map<std::string, TopicQueue> topic_queues_;
};

}  // namespace cache
}  // namespace rosbag2_cpp

#endif  // ROSBAG2_CPP__CACHE__TRANSIENT_LOCAL_MESSAGES_CACHE_HPP_
