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

#ifndef ROSBAG2_CPP__CACHE__MESSAGE_KEY_HPP_
#define ROSBAG2_CPP__CACHE__MESSAGE_KEY_HPP_

#include <functional>
#include <string>

#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/topic_metadata.hpp"

namespace rosbag2_cpp
{
namespace cache
{

using KeyExtractor = std::function<std::string(const rosbag2_storage::SerializedBagMessage &)>;

// An empty function selects the original topic-wide queue.
KeyExtractor make_key_extractor(const rosbag2_storage::TopicMetadata & topic);

}  // namespace cache
}  // namespace rosbag2_cpp

#endif  // ROSBAG2_CPP__CACHE__MESSAGE_KEY_HPP_
