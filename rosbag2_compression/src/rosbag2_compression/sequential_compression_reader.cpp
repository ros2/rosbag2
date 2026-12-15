// Copyright 2020 Amazon.com, Inc. or its affiliates. All Rights Reserved.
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

#include "rosbag2_compression/sequential_compression_reader.hpp"

#include <filesystem>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcpputils/asserts.hpp"
#include "rcpputils/filesystem_helper.hpp"

#include "rosbag2_compression/compression_factory.hpp"
#include "rosbag2_compression/compression_options.hpp"

#include "logging.hpp"

namespace fs = std::filesystem;

namespace rosbag2_compression
{
SequentialCompressionReader::SequentialCompressionReader(
  std::unique_ptr<rosbag2_compression::CompressionFactory> compression_factory,
  std::unique_ptr<rosbag2_storage::StorageFactoryInterface> storage_factory,
  std::shared_ptr<rosbag2_cpp::SerializationFormatConverterFactoryInterface> converter_factory,
  std::unique_ptr<rosbag2_storage::MetadataIo> metadata_io)
: SequentialReader(std::move(storage_factory), converter_factory, std::move(metadata_io)),
  compression_factory_{std::move(compression_factory)}
{}

SequentialCompressionReader::~SequentialCompressionReader()
{
  // The base class destructor can't call the close() of this class
  close();
}

void SequentialCompressionReader::close()
{
  // Close the storage first, so that the decompressed files are not in use anymore
  SequentialReader::close();
  remove_decompressed_files();
}

void SequentialCompressionReader::remove_decompressed_files()
{
  std::error_code ec;
  for (const auto & file : decompressed_files_) {
    if (!fs::remove(file, ec) && ec) {
      ROSBAG2_COMPRESSION_LOG_WARN_STREAM(
        "Could not delete decompressed file " << file.string() << ": " << ec.message());
    }
  }
  decompressed_files_.clear();
  for (const auto & directory : temporary_directories_) {
    fs::remove_all(directory, ec);
    if (ec) {
      ROSBAG2_COMPRESSION_LOG_WARN_STREAM(
        "Could not delete temporary directory " << directory.string() << ": " << ec.message());
    }
  }
  temporary_directories_.clear();
}

std::string SequentialCompressionReader::decompress_file(const std::string & file)
{
  // Decompressors write the file next to the compressed one, without its last extension.
  // Only delete it later if this reader created it.
  const auto expected = fs::path{file}.replace_extension();
  const bool existed = fs::exists(expected);
  try {
    const auto decompressed = decompressor_->decompress_uri(file);
    if (!existed && fs::path{decompressed} == expected) {
      decompressed_files_.push_back(decompressed);
    }
    return decompressed;
  } catch (const std::exception & e) {
    // For example, the bag directory is read-only: decompress a copy in a temporary directory
    ROSBAG2_COMPRESSION_LOG_WARN_STREAM(
      "Could not decompress " << file << " next to it (" << e.what() <<
        "). Decompressing it in a temporary directory.");
  }
  const auto directory = rcpputils::fs::create_temporary_directory("rosbag2_decompressed_");
  temporary_directories_.push_back(directory);
  const auto copy = directory / fs::path{file}.filename();
  fs::copy_file(file, copy);
  return decompressor_->decompress_uri(copy.string());
}

void SequentialCompressionReader::setup_decompression()
{
  if (decompressor_) {
    return;
  }

  compression_mode_ = compression_mode_from_string(metadata_.compression_mode);
  rcpputils::require_true(
    compression_mode_ != rosbag2_compression::CompressionMode::NONE,
    "SequentialCompressionReader should not be initialized with NONE compression mode.");

  decompressor_ = compression_factory_->create_decompressor(metadata_.compression_format);
  rcpputils::check_true(decompressor_ != nullptr, "Couldn't initialize decompressor.");
}

void SequentialCompressionReader::preprocess_current_file()
{
  setup_decompression();

  if (metadata_.version == 4) {
    /*
     * Rosbag2 was released with incorrect relative file naming for compressed bags
     * which were written as v4, using v3 logic which had the bag name prefixed on the file path.
     * Because we have no way to check whether the bag was written correctly,
     * check for the existence of the prefixed file as a fallback.
     */
    const fs::path base{base_folder_};
    const fs::path relative{get_current_file()};
    const auto resolved = base / relative;
    if (!fs::exists(resolved)) {
      const auto base_stripped = relative.filename();
      const auto resolved_stripped = base / base_stripped;
      ROSBAG2_COMPRESSION_LOG_DEBUG_STREAM(
        "Unable to find specified bagfile " << resolved.string() <<
          ". Falling back to checking for " << resolved_stripped.string());
      rcpputils::require_true(
        fs::exists(resolved_stripped),
        "Unable to resolve relative file path either as a V3 or V4 relative path");
      *current_file_iterator_ = resolved_stripped.string();
    }
  }

  if (compression_mode_ == CompressionMode::FILE) {
    ROSBAG2_COMPRESSION_LOG_INFO_STREAM("Decompressing " << get_current_file().c_str());
    *current_file_iterator_ = decompress_file(get_current_file());
  }
}

void SequentialCompressionReader::open(
  const rosbag2_storage::StorageOptions & storage_options,
  const rosbag2_cpp::ConverterOptions & converter_options)
{
  if (!metadata_io_->metadata_file_exists(storage_options.uri)) {
    std::stringstream errmsg;
    errmsg << "Could not find metadata for bag: \"" << storage_options.uri <<
      "\". Bags without metadata (such as from ROS 1) not supported by rosbag2 decompression.";
    throw std::runtime_error{errmsg.str()};
  }
  SequentialReader::open(storage_options, converter_options);
}

std::shared_ptr<rosbag2_storage::SerializedBagMessage> SequentialCompressionReader::read_next()
{
  if (storage_ && decompressor_) {
    // roll over if necessary
    has_next();
    auto message = storage_->read_next();
    if (compression_mode_ == rosbag2_compression::CompressionMode::MESSAGE) {
      decompressor_->decompress_serialized_bag_message(message.get());
    }
    return finalize_message(message);
  }
  throw std::runtime_error{"Bag is not open. Call open() before reading."};
}

}  // namespace rosbag2_compression
