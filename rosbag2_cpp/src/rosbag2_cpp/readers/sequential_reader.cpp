// Copyright 2019 Amazon.com, Inc. or its affiliates. All Rights Reserved.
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

#include <cassert>
#include <exception>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcpputils/asserts.hpp"
#include "rcpputils/scope_exit.hpp"

#include "rosbag2_cpp/logging.hpp"
#include "rosbag2_cpp/readers/sequential_reader.hpp"

namespace fs = std::filesystem;

namespace rosbag2_cpp
{
namespace readers
{
namespace details
{
std::vector<std::string> resolve_relative_paths(
  const std::string & base_folder, std::vector<std::string> relative_files, const int version = 4)
{
  auto base_path = fs::path(base_folder);
  if (version < 4) {
    // In older rosbags (version <=3) relative files are prefixed with the rosbag folder name
    base_path = fs::path(base_folder).parent_path();
  }

  rcpputils::require_true(
    fs::exists(base_path), "base folder does not exist: " + base_folder);
  rcpputils::require_true(
    fs::is_directory(base_path), "base folder has to be a directory: " + base_folder);

  for (auto & file : relative_files) {
    auto path = fs::path(file);
    if (path.is_absolute()) {
      continue;
    }
    file = (base_path / path).generic_string();
  }

  return relative_files;
}
}  // namespace details

static const rosbag2_storage::ReadOrder kFallbackOrder(rosbag2_storage::ReadOrder::SortBy::File,
  false);

SequentialReader::SequentialReader(
  std::unique_ptr<rosbag2_storage::StorageFactoryInterface> storage_factory,
  std::shared_ptr<SerializationFormatConverterFactoryInterface> converter_factory,
  std::unique_ptr<rosbag2_storage::MetadataIo> metadata_io)
: storage_factory_(std::move(storage_factory)),
  converter_(nullptr),
  metadata_io_(std::move(metadata_io)),
  converter_factory_(std::move(converter_factory))
{}

SequentialReader::~SequentialReader()
{
  close();
}

void SequentialReader::close()
{
  if (storage_) {
    storage_.reset();
  }
}

void SequentialReader::open(
  const rosbag2_storage::StorageOptions & storage_options,
  const ConverterOptions & converter_options)
{
  if (storage_options.uri.empty()) {
    throw std::runtime_error("Can't open rosbag2_cpp::SequentialReader. The input URI is empty");
  }

  storage_options_ = storage_options;
  base_folder_ = storage_options.uri;

  // If there is a metadata.yaml file present, load it.
  // If not, assume a single storage file, attempt to load, and ask storage for metadata.
  if (metadata_io_->metadata_file_exists(storage_options.uri)) {
    metadata_ = metadata_io_->read_metadata(storage_options.uri);
    if (storage_options_.storage_id.empty()) {
      storage_options_.storage_id = metadata_.storage_identifier;
    }
    if (metadata_.relative_file_paths.empty()) {
      ROSBAG2_CPP_LOG_WARN("No file paths were found in metadata.");
      return;
    }
    file_paths_ = details::resolve_relative_paths(
      storage_options.uri, metadata_.relative_file_paths, metadata_.version);
    current_file_iterator_ = file_paths_.begin();
    load_current_file();
  } else {
    storage_ = storage_factory_->open_read_only(storage_options_);
    if (!storage_) {
      throw std::runtime_error("No storage could be initialized for the input URI: " +
            storage_options.uri);
    }
    if (!set_read_order(read_order_)) {
      ROSBAG2_CPP_LOG_WARN(
        "Could not set read order on open(), falling back to file order");
      if (!set_read_order(kFallbackOrder)) {
        throw std::runtime_error("Could not set read order on open()");
      }
    }
    metadata_ = storage_->get_metadata();
    if (metadata_.relative_file_paths.empty()) {
      ROSBAG2_CPP_LOG_WARN("No file paths were found in metadata.");
      return;
    }
    file_paths_ = metadata_.relative_file_paths;
    current_file_iterator_ = file_paths_.begin();
  }
  auto topics = metadata_.topics_with_message_count;
  if (topics.empty()) {
    ROSBAG2_CPP_LOG_WARN("No topics were listed in metadata.");
    return;
  }
  fill_topics_metadata();

  std::set<std::string> storage_serialization_formats;
  topic_serialization_formats_.clear();
  for (const auto & topic : topics) {
    storage_serialization_formats.insert(topic.topic_metadata.serialization_format);
    topic_serialization_formats_[topic.topic_metadata.name] =
      topic.topic_metadata.serialization_format;
  }
  // Conversion is needed if an output serialization format was requested and no topic is
  // stored in it, and is only possible when all topics have the same serialization format.
  output_serialization_format_ = converter_options.output_serialization_format;
  if (!output_serialization_format_.empty() &&
    storage_serialization_formats.count(output_serialization_format_) == 0)
  {
    if (storage_serialization_formats.size() > 1u) {
      throw std::runtime_error(
              "The bag contains topics with mixed serialization formats, and none of them "
              "matches the requested output serialization format '" +
              output_serialization_format_ + "'. Conversion of a bag with mixed serialization "
              "formats is not supported.");
    }
    converter_ = std::make_unique<Converter>(
      *storage_serialization_formats.begin(), output_serialization_format_, converter_factory_);
    for (const auto & topic : topics) {
      converter_->add_topic(topic.topic_metadata.name, topic.topic_metadata.type);
    }
  }
  // Messages already stored in the requested output serialization format (or all messages,
  // when no output serialization format is requested) are returned as stored, without
  // conversion. In a bag with mixed serialization formats, topics which are not stored in the
  // requested output serialization format have to be filtered out by the consumer;
  // finalize_message() throws if a message from such a topic is read nevertheless.
}

bool SequentialReader::set_read_order(const rosbag2_storage::ReadOrder & order)
{
  if (!storage_) {
    throw std::runtime_error("read order can only be set after open()");
  }
  read_order_ = order;
  return storage_->set_read_order(read_order_);
}

bool SequentialReader::has_next()
{
  if (storage_) {
    // If there's no new message, check if there's at least another file to read and update storage
    // to read from there. Otherwise, check if there's another message.
    bool current_storage_has_next = storage_->has_next();
    if (!current_storage_has_next) {
      if (!read_order_.reverse && has_next_file()) {
        load_next_file();
        return has_next();
      }
      if (read_order_.reverse && has_prev_file()) {
        load_prev_file();
        return has_next();
      }
    }
    return current_storage_has_next;
  }
  throw std::runtime_error("Bag is not open. Call open() before reading.");
}

// Note: if files in the bag are not time
// normalized, it's possible to read messages that have a timestamp
// before the timestamp of the last read upon a file roll-over.
std::shared_ptr<rosbag2_storage::SerializedBagMessage> SequentialReader::read_next()
{
  if (storage_) {
    // performs rollover if necessary
    if (has_next()) {
      return finalize_message(storage_->read_next());
    }
    throw std::runtime_error("Bag is at end. No next message.");
  }
  throw std::runtime_error("Bag is not open. Call open() before reading.");
}

std::shared_ptr<rosbag2_storage::SerializedBagMessage> SequentialReader::finalize_message(
  std::shared_ptr<rosbag2_storage::SerializedBagMessage> message)
{
  if (message->serialization_format.empty()) {
    const auto it = topic_serialization_formats_.find(message->topic_name);
    if (it != topic_serialization_formats_.end()) {
      message->serialization_format = it->second;
    }
  }
  if (converter_) {
    return converter_->convert(message);
  }
  if (!output_serialization_format_.empty() &&
    message->serialization_format != output_serialization_format_)
  {
    throw std::runtime_error(
            "Message on topic '" + message->topic_name + "' is stored in serialization format '" +
            message->serialization_format + "', which differs from the requested output "
            "serialization format '" + output_serialization_format_ + "', and cannot be "
            "converted because the bag contains topics with mixed serialization formats. "
            "Exclude this topic from reading by setting a filter.");
  }
  return message;
}

const rosbag2_storage::BagMetadata & SequentialReader::get_metadata() const
{
  rcpputils::check_true(storage_ != nullptr, "Bag is not open. Call open() before reading.");
  return metadata_;
}

std::vector<rosbag2_storage::TopicMetadata> SequentialReader::get_all_topics_and_types() const
{
  rcpputils::check_true(storage_ != nullptr, "Bag is not open. Call open() before reading.");
  return topics_metadata_;
}

std::vector<rosbag2_storage::TopicMetadata> SequentialReader::get_undeliverable_topics() const
{
  rcpputils::check_true(storage_ != nullptr, "Bag is not open. Call open() before reading.");
  std::vector<rosbag2_storage::TopicMetadata> undeliverable_topics;
  if (output_serialization_format_.empty() || converter_) {
    // Messages are returned as stored or converted; finalize_message() delivers all of them.
    return undeliverable_topics;
  }
  for (const auto & topic : topics_metadata_) {
    if (topic.serialization_format != output_serialization_format_) {
      undeliverable_topics.push_back(topic);
    }
  }
  return undeliverable_topics;
}

void SequentialReader::get_all_message_definitions(
  std::vector<rosbag2_storage::MessageDefinition> & definitions)
{
  rcpputils::check_true(storage_ != nullptr, "Bag is not open. Call open() before reading.");
  storage_->get_all_message_definitions(definitions);
  if (file_paths_.size() < 2) {
    return;
  }

  // Topic metadata covers the whole bag, but storage only knows about its own split.
  // Keep a placeholder as a fallback until a split supplies the recorded definition.
  const auto is_placeholder = [](const rosbag2_storage::MessageDefinition & definition) {
      return definition.encoding.empty() && definition.encoded_message_definition.empty();
    };
  std::map<std::string, std::optional<size_t>> missing_types;
  for (const auto & topic : topics_metadata_) {
    missing_types.try_emplace(topic.type);
  }
  for (size_t i = 0; i < definitions.size(); ++i) {
    const auto & definition = definitions[i];
    auto entry = missing_types.find(definition.topic_type);
    if (entry == missing_types.end()) {
      continue;
    }
    if (is_placeholder(definition)) {
      entry->second = i;
    } else {
      missing_types.erase(entry);
    }
  }

  // Output topics are registered for the entire bag, even for a bounded rewrite.
  // Probe other splits without moving the active reader or firing split callbacks.
  auto options = storage_options_;
  for (auto file = file_paths_.begin(); file != file_paths_.end(); ++file) {
    if (missing_types.empty()) {
      break;
    }
    if (file == current_file_iterator_) {
      continue;
    }

    std::vector<rosbag2_storage::MessageDefinition> split_definitions;
    try {
      prepare_file(file);
      options.uri = *file;
      auto split = storage_factory_->open_read_only(options);
      if (!split) {
        ROSBAG2_CPP_LOG_WARN("Could not open '%s' for message definitions.", file->c_str());
        continue;
      }
      split->get_all_message_definitions(split_definitions);
    } catch (const std::exception & error) {
      // Keep definitions from readable splits. Normal playback still reports read failures.
      ROSBAG2_CPP_LOG_WARN(
        "Could not read message definitions from '%s': %s", file->c_str(), error.what());
      continue;
    }
    for (auto & definition : split_definitions) {
      auto entry = missing_types.find(definition.topic_type);
      if (entry == missing_types.end()) {
        continue;
      }
      auto & index = entry->second;
      if (is_placeholder(definition)) {
        if (!index) {
          index = definitions.size();
          definitions.push_back(std::move(definition));
        }
        continue;
      }
      if (index) {
        auto & placeholder = definitions[*index];
        if (!placeholder.type_hash.empty() && placeholder.type_hash != definition.type_hash) {
          continue;
        }
        placeholder = std::move(definition);
      } else {
        definitions.push_back(std::move(definition));
      }
      missing_types.erase(entry);
    }
  }
}

void SequentialReader::set_filter(
  const rosbag2_storage::StorageFilter & storage_filter)
{
  topics_filter_ = storage_filter;
  if (storage_) {
    storage_->set_filter(topics_filter_);
    return;
  }
  throw std::runtime_error(
          "Bag is not open. Call open() before setting filter.");
}

void SequentialReader::reset_filter()
{
  set_filter(rosbag2_storage::StorageFilter());
}

void SequentialReader::seek(const rcutils_time_point_value_t & timestamp)
{
  seek_time_ = timestamp;
  if (!storage_) {
    throw std::runtime_error(
            "Bag is not open. Call open() before seeking time.");
  }

  auto metadata = storage_->get_metadata();
  auto start_time = metadata.starting_time.time_since_epoch().count();
  auto end_time = (metadata.starting_time + metadata.duration).time_since_epoch().count();

  if (timestamp < start_time && has_prev_file()) {
    // Check back a file if the timestamp is before the beginning of the current file
    load_prev_file();
    return seek(timestamp);
  } else if (timestamp > end_time && has_next_file()) {
    // Check forward a file if the timestamp is after the end of the current file
    load_next_file();
    return seek(timestamp);
  } else {
    // The timestamp lies in the range of this file, or there are no files left to go to
    storage_->seek(timestamp);
  }
  return;
}

bool SequentialReader::has_next_file() const
{
  return (current_file_iterator_ + 1) != file_paths_.end();
}

bool SequentialReader::has_prev_file() const
{
  return current_file_iterator_ != file_paths_.begin();
}

void SequentialReader::prepare_file(std::vector<std::string>::iterator file)
{
  if (preprocessed_file_paths_.find(*file) != preprocessed_file_paths_.end()) {
    return;
  }
  // Compression readers use the current iterator and may replace the path on decompression.
  const auto saved_file = current_file_iterator_;
  RCPPUTILS_SCOPE_EXIT(current_file_iterator_ = saved_file);
  current_file_iterator_ = file;
  preprocess_current_file();
  preprocessed_file_paths_.insert(*file);
}

void SequentialReader::load_current_file()
{
  prepare_file(current_file_iterator_);
  // open and check storage exists
  storage_options_.uri = get_current_file();
  storage_ = storage_factory_->open_read_only(storage_options_);
  if (!storage_) {
    throw std::runtime_error{"No storage could be initialized. Abort"};
  }
  // set filters
  storage_->set_read_order(read_order_);
  storage_->seek(seek_time_);
  set_filter(topics_filter_);
}

void SequentialReader::load_next_file()
{
  assert(current_file_iterator_ != file_paths_.end());
  auto info = std::make_shared<bag_events::BagSplitInfo>();
  info->closed_file = get_current_file();
  current_file_iterator_++;
  info->opened_file = get_current_file();
  load_current_file();
  callback_manager_.execute_callbacks(bag_events::BagEvent::READ_SPLIT, info);
}

void SequentialReader::load_prev_file()
{
  assert(current_file_iterator_ != file_paths_.begin());
  auto info = std::make_shared<bag_events::BagSplitInfo>();
  info->closed_file = get_current_file();
  current_file_iterator_--;
  info->opened_file = get_current_file();
  load_current_file();
  callback_manager_.execute_callbacks(bag_events::BagEvent::READ_SPLIT, info);
}

std::string SequentialReader::get_current_file() const
{
  return *current_file_iterator_;
}

std::string SequentialReader::get_current_uri() const
{
  auto current_file = get_current_file();
  auto current_uri = fs::path(current_file).stem();
  return current_uri.generic_string();
}

void SequentialReader::fill_topics_metadata()
{
  rcpputils::check_true(storage_ != nullptr, "Bag is not open. Call open() before reading.");
  topics_metadata_.clear();
  topics_metadata_.reserve(metadata_.topics_with_message_count.size());
  for (const auto & topic_information : metadata_.topics_with_message_count) {
    topics_metadata_.push_back(topic_information.topic_metadata);
  }
}

void SequentialReader::add_event_callbacks(const bag_events::ReaderEventCallbacks & callbacks)
{
  if (callbacks.read_split_callback) {
    callback_manager_.add_event_callback(
      callbacks.read_split_callback,
      bag_events::BagEvent::READ_SPLIT);
  }
}

bool SequentialReader::has_callback_for_event(bag_events::BagEvent event) const
{
  return callback_manager_.has_callback_for_event(event);
}

}  // namespace readers
}  // namespace rosbag2_cpp
