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

#include "rosbag2_cpp/cache/transient_local_messages_cache.hpp"

#include <algorithm>
#include <deque>
#include <stdexcept>
#include <utility>

#include "message_key.hpp"
#include "rosbag2_cpp/logging.hpp"

namespace rosbag2_cpp
{
namespace cache
{

// Keep a single arrival-ordered list per topic so that equal timestamps retain their order.
// Only keyed topics need this secondary index into the list.
struct TransientLocalMessagesCache::InstanceIndex
{
  struct History
  {
    std::list<std::string>::iterator last_use;
    std::deque<Messages::iterator> samples;

    void trim(Messages & messages, size_t depth)
    {
      while (samples.size() > depth) {
        messages.erase(samples.front());
        samples.pop_front();
      }
    }
  };

  KeyExtractor extract;
  std::string type;
  size_t limit{0};
  std::list<std::string> recent;
  std::unordered_map<std::string, History> histories;
  bool warned_limit{false};
  bool warned_decode{false};

  void evict(Messages & messages)
  {
    auto oldest = histories.find(recent.front());
    oldest->second.trim(messages, 0);
    histories.erase(oldest);
    recent.pop_front();
  }

  void push(
    TopicQueue & queue, rosbag2_storage::SerializedBagMessageConstSharedPtr message,
    const rosbag2_storage::SerializedBagMessage & input)
  {
    std::string key;
    try {
      key = extract(input);
    } catch (const std::runtime_error & e) {
      if (!warned_decode) {
        ROSBAG2_CPP_LOG_WARN(
          "Cannot extract key on '%s'. Recording but not repeating this sample: %s",
          input.topic_name.c_str(), e.what());
        warned_decode = true;
      }
      return;
    }

    auto [it, inserted] = histories.try_emplace(key);
    auto & history = it->second;
    if (inserted) {
      if (histories.size() > limit) {
        if (!warned_limit) {
          ROSBAG2_CPP_LOG_WARN(
            "Transient-local history on '%s' reached %zu keys. Evicting the least recent key.",
            input.topic_name.c_str(), limit);
          warned_limit = true;
        }
        evict(queue.messages);
      }
      history.last_use = recent.insert(recent.end(), std::move(key));
    } else {
      recent.splice(recent.end(), recent, history.last_use);
    }
    history.samples.push_back(queue.messages.insert(queue.messages.end(), std::move(message)));
    history.trim(queue.messages, queue.max_depth);
  }
};

void TransientLocalMessagesCache::add_topic(const std::string & topic_name, size_t queue_depth)
{
  rosbag2_storage::TopicMetadata topic{};
  topic.name = topic_name;
  add_topic(topic, queue_depth);
}

void TransientLocalMessagesCache::add_topic(
  const rosbag2_storage::TopicMetadata & topic, size_t queue_depth, size_t max_instances)
{
  if (queue_depth == 0) {
    throw std::invalid_argument("Transient-local queue depth must be greater than 0");
  }
  if (max_instances == 0) {
    throw std::invalid_argument("Transient-local instance limit must be greater than 0");
  }

  auto extract = make_key_extractor(topic);
  std::lock_guard<std::mutex> lock(mutex_);
  auto & topic_queue = topic_queues_[topic.name];
  topic_queue.max_depth = queue_depth;
  if (topic_queue.instances && !topic.type.empty() &&
    (topic_queue.instances->type != topic.type || !extract))
  {
    topic_queue.instances.reset();
    topic_queue.messages.clear();
  }
  if (extract && !topic_queue.instances) {
    topic_queue.messages.clear();
    topic_queue.instances = std::make_shared<InstanceIndex>();
    topic_queue.instances->type = topic.type;
    topic_queue.instances->extract = std::move(extract);
  }
  if (topic_queue.instances) {
    auto & index = *topic_queue.instances;
    index.limit = max_instances;
    while (index.histories.size() > max_instances) {
      index.evict(topic_queue.messages);
    }
    for (auto & [_, history] : index.histories) {
      history.trim(topic_queue.messages, queue_depth);
    }
    return;
  }
  while (topic_queue.messages.size() > topic_queue.max_depth) {
    topic_queue.messages.pop_front();
  }
}

void TransientLocalMessagesCache::remove_topic(const std::string & topic_name)
{
  std::lock_guard<std::mutex> lock(mutex_);
  topic_queues_.erase(topic_name);
}

bool TransientLocalMessagesCache::has_topic(const std::string & topic_name) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return topic_queues_.count(topic_name) > 0;
}

void TransientLocalMessagesCache::push(
  const std::string & topic_name,
  rosbag2_storage::SerializedBagMessageConstSharedPtr message)
{
  if (!message) {
    throw std::invalid_argument("Cannot cache a null message");
  }
  push(topic_name, message, *message);
}

void TransientLocalMessagesCache::push(
  const std::string & topic_name,
  rosbag2_storage::SerializedBagMessageConstSharedPtr message,
  const rosbag2_storage::SerializedBagMessage & input)
{
  if (!message) {
    throw std::invalid_argument("Cannot cache a null message");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = topic_queues_.find(topic_name);
  if (it == topic_queues_.end()) {
    throw std::runtime_error(
            "Cannot push message to unregistered topic '" + topic_name +
            "'. Call add_topic() first.");
  }

  auto & queue = it->second;
  if (queue.instances) {
    queue.instances->push(queue, std::move(message), input);
    return;
  }
  queue.messages.push_back(std::move(message));
  while (queue.messages.size() > queue.max_depth) {
    queue.messages.pop_front();
  }
}

std::vector<rosbag2_storage::SerializedBagMessageSharedPtr>
TransientLocalMessagesCache::get_messages_sorted_by_timestamp() const
{
  std::vector<rosbag2_storage::SerializedBagMessageSharedPtr> messages;
  messages.reserve(this->size());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & [_, topic_queue] : topic_queues_) {
      for (const auto & msg : topic_queue.messages) {
        messages.emplace_back(std::make_shared<rosbag2_storage::SerializedBagMessage>(*msg));
      }
    }
  }

  std::stable_sort(
    messages.begin(), messages.end(),
    [](const auto & left, const auto & right) {
      if (left->recv_timestamp != right->recv_timestamp) {
        return left->recv_timestamp < right->recv_timestamp;
      }
      if (left->send_timestamp != right->send_timestamp) {
        return left->send_timestamp < right->send_timestamp;
      }
      return left->topic_name < right->topic_name;
    });

  return messages;
}

void TransientLocalMessagesCache::clear()
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & [_, topic_queue] : topic_queues_) {
    if (topic_queue.instances) {
      topic_queue.instances->histories.clear();
      topic_queue.instances->recent.clear();
    }
    topic_queue.messages.clear();
  }
}

size_t TransientLocalMessagesCache::size() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  size_t total_size = 0;
  for (const auto & [_, topic_queue] : topic_queues_) {
    total_size += topic_queue.messages.size();
  }
  return total_size;
}

}  // namespace cache
}  // namespace rosbag2_cpp
