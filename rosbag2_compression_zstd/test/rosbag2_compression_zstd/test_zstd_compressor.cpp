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

#include <zstd.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <ios>
#include <memory>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "rclcpp/utilities.hpp"
#include "rcutils/allocator.h"
#include "rcutils/types/uint8_array.h"

#include "rosbag2_compression_zstd/zstd_compressor.hpp"
#include "rosbag2_compression_zstd/zstd_decompressor.hpp"

#include "rosbag2_storage/ros_helper.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"

#include "rosbag2_test_common/temporary_directory_fixture.hpp"

#include "gmock/gmock.h"

namespace fs = std::filesystem;

namespace
{
constexpr const char kGarbageStatement[] = "garbage";
constexpr const int kDefaultGarbageFileSize = 10;  // MiB
constexpr const size_t kExpectedCompressedDataSize = 976;  // manually calculated, could change
                                                           // if compression params change

/**
 * Writes 1M * size garbage data to a stream.
 * \param out The stream to write to.
 * \param size The number of times to write.
 */
void write_garbage_stream(std::ostream & out, int size = kDefaultGarbageFileSize)
{
  const auto output_size = size * 1024 * 1024;
  const auto num_iterations = output_size / static_cast<int>(strlen(kGarbageStatement));

  for (int i = 0; i < num_iterations; i++) {
    out << kGarbageStatement;
  }
}

/**
 * Creates a text file of a certain size.
 * \param uri File path to write file.
 * \param size Size of file in MiB.
 */
void create_garbage_file(const std::string & uri, int size = kDefaultGarbageFileSize)
{
  auto out = std::ofstream{uri};
  out.exceptions(std::ifstream::failbit | std::ifstream::badbit);

  write_garbage_stream(out, size);
}

/**
 * Creates a string of a certain size.
 * \param size Size of the string in MiB.
 * \return The string.
 */
std::string create_garbage_string(int size = kDefaultGarbageFileSize)
{
  std::stringstream output;
  write_garbage_stream(output, size);
  return output.str();
}

std::vector<char> read_file(const std::string & uri)
{
  auto infile = std::ifstream{uri, std::ios_base::binary | std::ios::ate};
  infile.exceptions(std::ifstream::failbit | std::ifstream::badbit);

  const auto file_size = infile.tellg();
  // Initialize contents with size = file_size
  // Uniform initialization cannot be used here since it will choose
  // the initializer list constructor instead.
  auto contents = std::vector<char>(file_size);

  infile.seekg(0, std::ios_base::beg);
  infile.read(contents.data(), file_size);

  return contents;
}
}  // namespace

class CompressionHelperFixture : public rosbag2_test_common::TemporaryDirectoryFixture
{
protected:
  CompressionHelperFixture() = default;

  void SetUp() override
  {
    allocator_ = rcutils_get_default_allocator();
    message_ = create_garbage_string();

    rclcpp::init(0, nullptr);
  }

  void TearDown() override
  {
    rclcpp::shutdown();
  }

  std::string deserialize_message(std::shared_ptr<rcutils_uint8_array_t> serialized_message)
  {
    std::unique_ptr<uint8_t[]> copied(new uint8_t[serialized_message->buffer_length + 1]);
    std::copy(
      serialized_message->buffer,
      serialized_message->buffer + serialized_message->buffer_length,
      copied.get());
    copied.get()[serialized_message->buffer_length] = '\0';
    std::string message_content(reinterpret_cast<char *>(copied.get()));
    return message_content;
  }

  rcutils_allocator_t allocator_;
  std::string message_;
  size_t compressed_length_{kExpectedCompressedDataSize};
};

TEST_F(CompressionHelperFixture, zstd_compress_file_uri)
{
  const auto uri = (fs::path(temporary_dir_path_) / "file1.txt").generic_string();
  create_garbage_file(uri);

  ASSERT_TRUE(fs::exists(uri)) <<
    "Expected uncompressed URI: \"" << uri << "\" to exist.";

  auto zstd_compressor = rosbag2_compression_zstd::ZstdCompressor{};
  const auto compressed_uri = zstd_compressor.compress_uri(uri);

  ASSERT_TRUE(fs::exists(compressed_uri)) <<
    "Expected compressed URI: \"" << compressed_uri << "\" to exist.";

  const auto expected_compressed_uri = uri + "." + zstd_compressor.get_compression_identifier();
  const auto uncompressed_file_size = fs::file_size(fs::path(uri));
  const auto compressed_file_size =
    fs::file_size(fs::path{compressed_uri});

  EXPECT_NE(compressed_uri, uri);
  EXPECT_EQ(compressed_uri, expected_compressed_uri);
  EXPECT_LT(compressed_file_size, uncompressed_file_size);
  EXPECT_GT(compressed_file_size, 0u);
  EXPECT_TRUE(fs::exists(compressed_uri)) <<
    "Expected compressed path: \"" << compressed_uri << "\" to exist!";
}

TEST_F(CompressionHelperFixture, zstd_decompress_file_uri)
{
  const auto uri = (fs::path(temporary_dir_path_) / "file1.txt").generic_string();
  create_garbage_file(uri);

  const auto initial_file_path = fs::path{uri};

  ASSERT_TRUE(fs::exists(initial_file_path)) <<
    "Expected initial file: \"" << initial_file_path.generic_string() <<
    "\" to exist.";

  const auto initial_file_size = fs::file_size(initial_file_path);

  auto zstd_compressor = rosbag2_compression_zstd::ZstdCompressor{};
  const auto compressed_uri = zstd_compressor.compress_uri(uri);

  // The test is invalid if the initial file is not deleted
  ASSERT_TRUE(fs::remove(initial_file_path)) <<
    "Removal of \"" << initial_file_path.generic_string() <<
    "\" failed! The remaining tests require \"" <<
    initial_file_path.generic_string() << "\" to be deleted!";

  auto zstd_decompressor = rosbag2_compression_zstd::ZstdDecompressor{};
  const auto decompressed_uri = zstd_decompressor.decompress_uri(compressed_uri);
  const auto decompressed_file_path = fs::path{decompressed_uri};
  const auto expected_decompressed_uri = uri;

  ASSERT_TRUE(fs::exists(decompressed_file_path)) <<
    "Expected decompressed file: \"" << decompressed_file_path.generic_string() <<
    "\" to exist.";

  const auto decompressed_file_size = fs::file_size(decompressed_file_path);

  EXPECT_NE(compressed_uri, uri);
  EXPECT_NE(decompressed_uri, compressed_uri);
  EXPECT_EQ(uri, expected_decompressed_uri);
  EXPECT_EQ(initial_file_size, decompressed_file_size);
}

TEST_F(CompressionHelperFixture, zstd_decompress_file_contents)
{
  const auto uri = (fs::path(temporary_dir_path_) / "file2.txt").generic_string();
  create_garbage_file(uri);

  const auto initial_file_path = fs::path{uri};
  ASSERT_TRUE(fs::exists(initial_file_path)) <<
    "Expected initial file: \"" << uri << "\" to exist!";

  const auto initial_data = read_file(uri);
  const auto initial_file_size = fs::file_size(initial_file_path);

  EXPECT_EQ(
    initial_data.size() * sizeof(decltype(initial_data)::value_type),
    initial_file_size) << "Expected data contents of file to equal file size!";

  auto compressor = rosbag2_compression_zstd::ZstdCompressor{};
  const auto compressed_uri = compressor.compress_uri(uri);

  ASSERT_TRUE(fs::exists(compressed_uri)) <<
    "Expected compressed file: \"" << compressed_uri << "\" to exist!";

  ASSERT_EQ(0, std::remove(uri.c_str())) <<
    "Removal of initial file: \"" << uri <<
    "\" failed! The remaining tests require \"" << uri << "\" to be deleted.";

  auto decompressor = rosbag2_compression_zstd::ZstdDecompressor{};
  const auto decompressed_uri = decompressor.decompress_uri(compressed_uri);
  const auto decompressed_file_path = fs::path{decompressed_uri};

  ASSERT_TRUE(fs::exists(decompressed_file_path)) <<
    "Decompressed file: \"" << decompressed_file_path.generic_string() << "\" must exist!";

  EXPECT_EQ(uri, decompressed_uri) <<
    "Expected decompressed file name to be same as initial!";

  const auto decompressed_data = read_file(decompressed_uri);
  const auto decompressed_file_size = fs::file_size(decompressed_file_path);

  EXPECT_EQ(
    decompressed_data.size() * sizeof(decltype(initial_data)::value_type),
    decompressed_file_size) <<
    "Expected data contents of compressed file to equal compressed file size!";

  ASSERT_EQ(initial_file_size, decompressed_file_size) <<
    "Initial file size must be same as decompressed file size!";

  EXPECT_EQ(initial_data, decompressed_data);
}

TEST_F(CompressionHelperFixture, zstd_decompress_fails_on_bad_file)
{
  const auto uri = (fs::path(temporary_dir_path_) / "file3.txt").generic_string();
  create_garbage_file(uri);

  auto decompressor = rosbag2_compression_zstd::ZstdDecompressor{};
  EXPECT_THROW(decompressor.decompress_uri(uri), std::runtime_error) <<
    "Expected decompress(\"" << uri << "\") to fail!";
}

TEST_F(CompressionHelperFixture, zstd_decompress_fails_on_bad_uri)
{
  const auto bad_uri = (fs::path(temporary_dir_path_) / "bad_uri.txt").generic_string();
  auto decompressor = rosbag2_compression_zstd::ZstdDecompressor{};

  EXPECT_THROW(decompressor.decompress_uri(bad_uri), std::runtime_error) <<
    "Expected decompress_uri(\"" << bad_uri << "\") to fail!";
}

// Expect `function` to throw a std::runtime_error whose message names `expected_uri`
template<typename F>
void expect_error_names_file(F function, const std::string & expected_uri)
{
  try {
    function();
    FAIL() << "Expected a std::runtime_error";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string{e.what()}.find("\"" + expected_uri + "\" for binary writing"),
      std::string::npos) << e.what();
  }
}

TEST_F(CompressionHelperFixture, zstd_compress_error_names_the_output_file)
{
  const auto uri = (fs::path(temporary_dir_path_) / "file4.txt").generic_string();
  create_garbage_file(uri);
  auto compressor = rosbag2_compression_zstd::ZstdCompressor{};
  // A directory with the name of the output file can't be opened for writing
  const auto compressed_uri = uri + "." + compressor.get_compression_identifier();
  fs::create_directory(compressed_uri);

  expect_error_names_file([&]() {compressor.compress_uri(uri);}, compressed_uri);
}

TEST_F(CompressionHelperFixture, zstd_decompress_error_names_the_output_file)
{
  const auto uri = (fs::path(temporary_dir_path_) / "file5.txt").generic_string();
  create_garbage_file(uri);
  auto compressor = rosbag2_compression_zstd::ZstdCompressor{};
  const auto compressed_uri = compressor.compress_uri(uri);
  // A directory with the name of the output file can't be opened for writing
  fs::remove(uri);
  fs::create_directory(uri);

  auto decompressor = rosbag2_compression_zstd::ZstdDecompressor{};
  expect_error_names_file([&]() {decompressor.decompress_uri(compressed_uri);}, uri);
}

TEST_F(CompressionHelperFixture, zstd_compress_serialized_bag_message)
{
  auto msg = std::make_unique<rosbag2_storage::SerializedBagMessage>();
  msg->serialized_data.reset(new rcutils_uint8_array_t);
  msg->serialized_data = rosbag2_storage::make_serialized_message(
    message_.data(), message_.length());

  auto compressed_msg = std::make_unique<rosbag2_storage::SerializedBagMessage>();
  rosbag2_compression_zstd::ZstdCompressor compressor;
  compressor.compress_serialized_bag_message(msg.get(), compressed_msg.get());

  ASSERT_EQ(compressed_length_, compressed_msg->serialized_data->buffer_length);
}

TEST_F(CompressionHelperFixture, zstd_decompress_serialized_bag_message)
{
  auto msg = std::make_unique<rosbag2_storage::SerializedBagMessage>();
  msg->serialized_data.reset(new rcutils_uint8_array_t);
  msg->serialized_data = rosbag2_storage::make_serialized_message(
    message_.data(), message_.length());

  auto compressed_msg = std::make_unique<rosbag2_storage::SerializedBagMessage>();
  rosbag2_compression_zstd::ZstdCompressor compressor;
  compressor.compress_serialized_bag_message(msg.get(), compressed_msg.get());

  const auto compressed_length = compressed_msg->serialized_data->buffer_length;
  EXPECT_EQ(compressed_length_, compressed_length);

  rosbag2_compression_zstd::ZstdDecompressor decompressor;
  EXPECT_NO_THROW(decompressor.decompress_serialized_bag_message(compressed_msg.get()));
  std::string new_msg = deserialize_message(msg->serialized_data);
  EXPECT_EQ(new_msg, message_);
}

TEST_F(CompressionHelperFixture, zstd_compress_file_uri_ends_frame_on_buffer_boundary)
{
  // compress_uri() reads the file in chunks of ZSTD_CStreamInSize() bytes
  const size_t buffer_size = ZSTD_CStreamInSize();
  const std::vector<size_t> file_sizes{
    0, buffer_size - 1, buffer_size, buffer_size + 1, 8 * buffer_size};

  for (const auto file_size : file_sizes) {
    SCOPED_TRACE("file size: " + std::to_string(file_size));
    const auto uri =
      (fs::path(temporary_dir_path_) / (std::to_string(file_size) + ".bin")).generic_string();

    std::vector<char> initial_data(file_size);
    for (size_t i = 0; i < file_size; i++) {
      initial_data[i] = static_cast<char>(i % 251);
    }
    {
      auto out = std::ofstream{uri, std::ios_base::binary};
      out.exceptions(std::ofstream::failbit | std::ofstream::badbit);
      out.write(initial_data.data(), static_cast<std::streamsize>(initial_data.size()));
    }

    auto compressor = rosbag2_compression_zstd::ZstdCompressor{};
    const auto compressed_uri = compressor.compress_uri(uri);
    const auto compressed_data = read_file(compressed_uri);
    // An empty input file still has to give a complete (empty) frame, not an empty file
    EXPECT_FALSE(compressed_data.empty());
    if (compressed_data.empty()) {
      continue;
    }

    // ZSTD_decompress() fails if the compressed data does not end with a complete frame
    std::vector<char> decompressed_data(file_size);
    const auto result = ZSTD_decompress(
      decompressed_data.data(), decompressed_data.size(),
      compressed_data.data(), compressed_data.size());
    if (ZSTD_isError(result)) {
      ADD_FAILURE() << "ZSTD_decompress() failed: " << ZSTD_getErrorName(result);
      continue;
    }

    EXPECT_EQ(file_size, result);
    EXPECT_EQ(initial_data, decompressed_data);

    // decompress_uri() writes its output under the name of the initial file. Remove that file
    // first, so that what is read back below can only come from the decompressor.
    ASSERT_TRUE(fs::remove(fs::path{uri}));
    auto decompressor = rosbag2_compression_zstd::ZstdDecompressor{};
    const auto decompressed_uri = decompressor.decompress_uri(compressed_uri);
    EXPECT_EQ(initial_data, read_file(decompressed_uri));
  }
}
