// Copyright 2020 DCS Corporation, All Rights Reserved.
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
//
// DISTRIBUTION A. Approved for public release; distribution unlimited.
// OPSEC #4584.
//
// Delivered to the U.S. Government with Unlimited Rights, as defined in DFARS
// Part 252.227-7013 or 7014 (Feb 2014).
//
// This notice must appear in all copies of this file and its derivatives.

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "rcpputils/asserts.hpp"

#include "rosbag2_cpp/converter_options.hpp"
#include "rosbag2_cpp/logging.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/reindexer.hpp"

#include "rosbag2_storage/storage_options.hpp"

namespace fs = std::filesystem;

namespace rosbag2_cpp
{
Reindexer::Reindexer(
  std::unique_ptr<rosbag2_storage::StorageFactoryInterface> storage_factory,
  std::unique_ptr<rosbag2_storage::MetadataIo> metadata_io)
: storage_factory_(std::move(storage_factory)),
  metadata_io_(std::move(metadata_io))
{
}

/// Determine which path should be placed first in a vector ordered by file number.
/**
 * Used to re-order discovered bag files, since the filesystem discovery functions
 * don't guarantee a preserved order
 */
bool Reindexer::compare_relative_file(
  const fs::path & first_path,
  const fs::path & second_path)
{
  std::regex new_format_rule(kNewFileFormatRegexStr, std::regex_constants::ECMAScript);
  std::regex old_format_rule(kOldFileFormatRegexStr, std::regex_constants::ECMAScript);

  std::smatch first_match;
  std::smatch second_match;

  auto first_path_string = first_path.generic_string();
  auto second_path_string = second_path.generic_string();

  // Try new format first, then old format
  auto first_regex_good = std::regex_match(first_path_string, first_match, new_format_rule);
  auto first_is_new_format = first_regex_good;

  if (!first_regex_good) {
    first_regex_good = std::regex_match(first_path_string, first_match, old_format_rule);
  }

  auto second_regex_good = std::regex_match(second_path_string, second_match, new_format_rule);
  auto second_is_new_format = second_regex_good;

  if (!second_regex_good) {
    second_regex_good = std::regex_match(second_path_string, second_match, old_format_rule);
  }

  if (!first_regex_good) {
    std::stringstream ss;
    ss << "Path " << first_path.generic_string() <<
      " didn't match any expected naming convention";
    std::string error_text = ss.str();
    throw std::runtime_error(error_text.c_str());
  } else if (!second_regex_good) {
    std::stringstream ss;
    ss << "Path " << second_path.generic_string() <<
      " didn't match any expected naming convention";
    std::string error_text = ss.str();
    throw std::runtime_error(error_text.c_str());
  }

  // Extract file number - new format uses group 1, old format uses group 2
  uint64_t first_file_num = 0;
  uint64_t second_file_num = 0;

  if (first_is_new_format) {
    first_file_num = std::stoull(first_match.str(1), nullptr, 10);
  } else {
    first_file_num = std::stoull(first_match.str(2), nullptr, 10);
  }

  if (second_is_new_format) {
    second_file_num = std::stoull(second_match.str(1), nullptr, 10);
  } else {
    second_file_num = std::stoull(second_match.str(2), nullptr, 10);
  }

  return first_file_num < second_file_num;
}

/// Retrieve bag storage files from the bag directory.
/**
 * @param base_folder: The bag directory that contains all the bag storage files
 * @param output: A vector to save the discovered files inside of.
 *    If standard numbered files are found, they are appended and sorted by file number.
 *    Otherwise, `output` is populated with all regular non-metadata candidate files sorted by name.
 * @return True if files matched the standard numbered naming convention, false if fallback
 *    discovery was used.
 */
bool Reindexer::get_bag_files(
  const fs::path & base_folder,
  std::vector<fs::path> & output)
{
  // Make sure there are files in the directory
  if (fs::is_empty(base_folder)) {
    throw std::runtime_error("Empty directory.");
  }

  std::regex new_format_rule(kNewFileFormatRegexStr, std::regex_constants::ECMAScript);
  std::regex old_format_rule(kOldFileFormatRegexStr, std::regex_constants::ECMAScript);
  std::vector<fs::path> fallback_files;

  // Get all file names in directory
  for (const auto & entry : fs::directory_iterator(base_folder)) {
    std::error_code ec;
    if (!entry.is_regular_file(ec) || ec) {
      continue;
    }
    auto found_file = entry.path().filename();
    auto filename_str = found_file.generic_string();
    ROSBAG2_CPP_LOG_DEBUG_STREAM("Found file: " << filename_str);

    if (std::regex_match(filename_str, new_format_rule) ||
      std::regex_match(filename_str, old_format_rule))
    {
      output.emplace_back(base_folder / found_file);
    } else if (filename_str != rosbag2_storage::MetadataIo::metadata_filename) {
      fallback_files.emplace_back(base_folder / found_file);
    }
  }

  if (!output.empty()) {
    // Sort relative file path by number
    std::sort(output.begin(), output.end(),
      [&, this](const fs::path & a, const fs::path & b) {
        return compare_relative_file(a, b);
      }
    );
    return true;
  }

  // Fallback: no files matched standard numbered naming conventions.
  // Collect candidate regular files and let aggregate_metadata validate and order them.
  std::sort(fallback_files.begin(), fallback_files.end(),
    [](const fs::path & a, const fs::path & b) {
      return a.filename().generic_string() < b.filename().generic_string();
    }
  );
  output = std::move(fallback_files);
  return false;
}

/// Prepare a fresh BagMetadata object for reindexing.
/**
 * Creates a new `BagMetadata` object with the `storage_identifier` and `relative_file_paths` filled in
 * Also fills in `starting_time` with a dummy default value. Important for later functions
 */
void Reindexer::init_metadata(
  const std::vector<fs::path> & files,
  const rosbag2_storage::StorageOptions & storage_options)
{
  metadata_ = rosbag2_storage::BagMetadata{};

  metadata_.storage_identifier = storage_options.storage_id;
  metadata_.starting_time = std::chrono::time_point<std::chrono::high_resolution_clock>(
    std::chrono::nanoseconds::max());

  // Record the relative paths to the metadata
  for (const auto & path : files) {
    auto cleaned_path = path.filename().generic_string();
    metadata_.relative_file_paths.push_back(cleaned_path);
  }
}

/// Iterate through the bag files to collect various metadata parameters
/**
 * Collects the topic metadata, `starting_time`, and `duration` portions of the `BagMetadata`
 * being constructed
 * @param files: The list of bag files to reindex
 * @param bag_reader: The `SequentialReader` used to parse the bag files
 * @param storage_options: Used to configure the `Reader` needed to parse the bag files
 * @param matched_naming_convention: True if `files` matched standard numbered naming conventions;
 *    false if fallback discovery was used (allowing unrecognized or mismatched-format files to be
 *    skipped and ordering valid files chronologically)
 */
void Reindexer::aggregate_metadata(
  const std::vector<fs::path> & files,
  const std::unique_ptr<rosbag2_cpp::readers::SequentialReader> & bag_reader,
  const rosbag2_storage::StorageOptions & storage_options,
  bool matched_naming_convention)
{
  std::map<std::string, rosbag2_storage::TopicInformation> temp_topic_info;
  std::chrono::time_point<std::chrono::high_resolution_clock> latest_log_start =
    std::chrono::time_point<std::chrono::high_resolution_clock>::min();
  std::chrono::time_point<std::chrono::high_resolution_clock> ending_time =
    std::chrono::time_point<std::chrono::high_resolution_clock>::min();
  bool has_timestamp_bounds = false;
  using FileWithStartTime =
    std::pair<std::chrono::time_point<std::chrono::high_resolution_clock>, std::string>;
  std::vector<FileWithStartTime> fallback_valid_files;
  std::vector<std::string> skipped_files;
  std::string expected_storage_id = storage_options.storage_id;

  // In order to most accurately reconstruct the metadata, we need to
  // visit each of the contained relative files files in the bag,
  // open them, read the info, and write it into an aggregated metadata object.
  ROSBAG2_CPP_LOG_DEBUG_STREAM("Extracting metadata from bag file(s)");
  for (const auto & f_ : files) {
    ROSBAG2_CPP_LOG_DEBUG_STREAM("Extracting from file: " + f_.generic_string());

    // Set up reader
    rosbag2_storage::StorageOptions temp_so = storage_options;
    temp_so.uri = f_.string();

    // We aren't actually interested in reading messages, so use a blank converter option
    rosbag2_cpp::ConverterOptions blank_converter_options {};
    if (matched_naming_convention) {
      bag_reader->open(temp_so, blank_converter_options);
    } else {
      try {
        bag_reader->open(temp_so, blank_converter_options);
      } catch (const std::exception & e) {
        bag_reader->close();
        static constexpr std::string_view kNoStoragePrefix =
          "No storage could be initialized for the input URI:";
        if (std::string_view(e.what()).rfind(kNoStoragePrefix, 0) != 0) {
          throw;
        }
        ROSBAG2_CPP_LOG_WARN_STREAM(
          "Skipping unrecognized or unreadable file '" << f_.generic_string() << "': " <<
            e.what());
        skipped_files.push_back(f_.filename().generic_string());
        continue;
      }
    }

    auto temp_metadata = bag_reader->get_metadata();
    const bool is_empty_fallback_file =
      !matched_naming_convention && temp_metadata.message_count == 0;
    if (!matched_naming_convention) {
      if (expected_storage_id.empty()) {
        expected_storage_id = temp_metadata.storage_identifier;
      } else if (temp_metadata.storage_identifier != expected_storage_id) {
        ROSBAG2_CPP_LOG_WARN_STREAM(
          "Skipping file '" << f_.generic_string() << "' with storage format '" <<
            temp_metadata.storage_identifier << "' (expected '" << expected_storage_id << "').");
        skipped_files.push_back(f_.filename().generic_string());
        bag_reader->close();
        continue;
      }
      const auto sort_key = is_empty_fallback_file ?
        std::chrono::time_point<std::chrono::high_resolution_clock>::max() :
        temp_metadata.starting_time;
      fallback_valid_files.emplace_back(sort_key, f_.filename().generic_string());
    }
    metadata_.bag_size += fs::file_size(f_);
    metadata_.storage_identifier = temp_metadata.storage_identifier;

    // try to find the last log for the most complete custom data section
    if (latest_log_start < temp_metadata.starting_time) {
      latest_log_start = temp_metadata.starting_time;
      if (!temp_metadata.custom_data.empty()) {
        metadata_.custom_data = temp_metadata.custom_data;
      }
      if (!temp_metadata.ros_distro.empty()) {
        metadata_.ros_distro = temp_metadata.ros_distro;
      }
    }

    if (!is_empty_fallback_file) {
      metadata_.starting_time = std::min(temp_metadata.starting_time, metadata_.starting_time);
      ending_time = std::max(ending_time, temp_metadata.starting_time + temp_metadata.duration);
      has_timestamp_bounds = true;
    }
    ROSBAG2_CPP_LOG_DEBUG_STREAM("New duration: " + std::to_string(metadata_.duration.count()));
    metadata_.message_count += temp_metadata.message_count;

    // Add the topic metadata
    for (const auto & topic : temp_metadata.topics_with_message_count) {
      auto found_topic = temp_topic_info.find(topic.topic_metadata.name);
      if (found_topic == temp_topic_info.end()) {
        // It's a new topic. Add it.
        temp_topic_info[topic.topic_metadata.name] = topic;
      } else {
        ROSBAG2_CPP_LOG_DEBUG_STREAM("Found topic!");
        // Merge in the new information
        found_topic->second.message_count += topic.message_count;
        if (!topic.topic_metadata.offered_qos_profiles.empty()) {
          found_topic->second.topic_metadata.offered_qos_profiles =
            topic.topic_metadata.offered_qos_profiles;
        }
        if (topic.topic_metadata.serialization_format != "") {
          found_topic->second.topic_metadata.serialization_format =
            topic.topic_metadata.serialization_format;
        }
        if (topic.topic_metadata.type != "") {
          found_topic->second.topic_metadata.type = topic.topic_metadata.type;
        }
      }
    }

    bag_reader->close();
  }

  if (!matched_naming_convention) {
    if (!skipped_files.empty()) {
      std::stringstream ss;
      for (size_t i = 0; i < skipped_files.size(); ++i) {
        if (i > 0) {
          ss << ", ";
        }
        ss << "'" << skipped_files[i] << "'";
      }
      ROSBAG2_CPP_LOG_WARN_STREAM(
        "Skipped " << skipped_files.size() << " file(s) during reindexing: " << ss.str());
    }
    if (fallback_valid_files.empty()) {
      throw std::runtime_error("No storage files found for reindexing. Abort");
    }
    std::sort(fallback_valid_files.begin(), fallback_valid_files.end());
    metadata_.relative_file_paths.clear();
    metadata_.relative_file_paths.reserve(fallback_valid_files.size());
    for (const auto & entry : fallback_valid_files) {
      metadata_.relative_file_paths.push_back(entry.second);
    }
  }

  if (!has_timestamp_bounds) {
    metadata_.starting_time = std::chrono::time_point<std::chrono::high_resolution_clock>{};
    ending_time = metadata_.starting_time;
  }
  metadata_.duration = ending_time - metadata_.starting_time;

  // Convert the topic map into topic metadata
  for (auto & topic : temp_topic_info) {
    metadata_.topics_with_message_count.emplace_back(topic.second);
  }
}

/// Reconstruct a bag's `metadata.yaml` file from the enclosed bag files.
/**
 * The reindexer opens the files within the bag directory and uses the metadata of the files to
 * reconstruct the metadata file. Currently does not support compressed bags.
 * @param: storage_options The best-guess original storage options for the bag
 */
void Reindexer::reindex(const rosbag2_storage::StorageOptions & storage_options)
{
  base_folder_ = storage_options.uri;
  ROSBAG2_CPP_LOG_INFO_STREAM("Beginning reindexing bag in directory: " << base_folder_);

  auto metadata_io_default = std::make_unique<rosbag2_storage::MetadataIo>();
  auto bag_reader = std::make_unique<rosbag2_cpp::readers::SequentialReader>(
    std::move(storage_factory_), converter_factory_, std::move(metadata_io_default));

  // Identify all bag files
  std::vector<fs::path> files;
  const bool matched_naming_convention = get_bag_files(base_folder_, files);
  if (files.empty()) {
    throw std::runtime_error("No storage files found for reindexing. Abort");
  }

  init_metadata(matched_naming_convention ? files : std::vector<fs::path>{}, storage_options);
  ROSBAG2_CPP_LOG_DEBUG_STREAM("Completed init_metadata");

  // Collect all metadata from files
  aggregate_metadata(files, bag_reader, storage_options, matched_naming_convention);
  ROSBAG2_CPP_LOG_DEBUG_STREAM("Completed aggregate_metadata");

  metadata_io_->write_metadata(base_folder_.generic_string(), metadata_);
  ROSBAG2_CPP_LOG_INFO("Reindexing complete.");
}
}  // namespace rosbag2_cpp
