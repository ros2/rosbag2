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

#include <gmock/gmock.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcpputils/asserts.hpp"

#include "rosbag2_compression/compression_factory.hpp"
#include "rosbag2_compression/compression_options.hpp"
#include "rosbag2_compression/sequential_compression_reader.hpp"

#include "rosbag2_cpp/converter_options.hpp"
#include "rosbag2_cpp/reader.hpp"

#include "mock_converter_factory.hpp"
#include "mock_metadata_io.hpp"
#include "mock_storage.hpp"
#include "mock_storage_factory.hpp"

#include "mock_compression.hpp"
#include "mock_compression_factory.hpp"
#include "rosbag2_storage/bag_metadata.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_storage/topic_metadata.hpp"

using namespace testing;  // NOLINT

namespace fs = std::filesystem;

static constexpr const char * DefaultTestCompressor = "fake_comp";

class SequentialCompressionReaderTest : public Test
{
public:
  SequentialCompressionReaderTest()
  : storage_factory_{std::make_unique<NiceMock<MockStorageFactory>>()},
    storage_{std::make_shared<NiceMock<MockStorage>>()},
    converter_factory_{std::make_shared<StrictMock<MockConverterFactory>>()},
    metadata_io_{std::make_unique<NiceMock<MockMetadataIo>>()},
    storage_serialization_format_{"rmw1_format"},
    tmp_dir_{fs::temp_directory_path() / bag_name_},
    converter_options_{"", storage_serialization_format_}
  {
    fs::remove_all(tmp_dir_);
    storage_options_.uri = tmp_dir_.string();
    topic_with_type_ = rosbag2_storage::TopicMetadata{
      0U, "topic", "test_msgs/BasicTypes", storage_serialization_format_, {}, ""};
    auto topics_and_types = std::vector<rosbag2_storage::TopicMetadata>{topic_with_type_};
    auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
    message->topic_name = topic_with_type_.name;

    metadata_ = construct_default_bag_metadata();
    ON_CALL(*metadata_io_, read_metadata).WillByDefault(
      [this](auto /*uri*/) {
        return metadata_;
      });
    ON_CALL(*metadata_io_, metadata_file_exists(_)).WillByDefault(Return(true));

    ON_CALL(*storage_, get_all_topics_and_types()).WillByDefault(Return(topics_and_types));
    ON_CALL(*storage_, read_next()).WillByDefault(Return(message));
    ON_CALL(*storage_, set_read_order).WillByDefault(Return(true));
    ON_CALL(*storage_factory_, open_read_only(_)).WillByDefault(Return(storage_));

    initialize_dummy_storage_files();
  }

  rosbag2_storage::BagMetadata construct_default_bag_metadata() const
  {
    rosbag2_storage::BagMetadata metadata;
    metadata.version = 4;
    metadata.relative_file_paths = {
      "bagfile_0." + std::string(DefaultTestCompressor),
      "bagfile_1." + std::string(DefaultTestCompressor)
    };
    metadata.topics_with_message_count.push_back({{topic_with_type_}, 1});
    metadata.compression_format = DefaultTestCompressor;
    metadata.compression_mode =
      rosbag2_compression::compression_mode_to_string(rosbag2_compression::CompressionMode::FILE);
    return metadata;
  }

  void initialize_dummy_storage_files()
  {
    // Initialize some dummy files so that they can be found
    fs::create_directories(tmp_dir_);
    for (auto relative : metadata_.relative_file_paths) {
      std::ofstream output((tmp_dir_ / relative).string());
      output << "Fake storage data" << std::endl;
    }
  }

  std::unique_ptr<rosbag2_compression::SequentialCompressionReader> create_reader()
  {
    auto decompressor = std::make_unique<NiceMock<MockDecompressor>>();
    ON_CALL(*decompressor, decompress_uri).WillByDefault(
      [](auto uri) {
        auto path = fs::path(uri);
        EXPECT_TRUE(fs::exists(path));
        return path.replace_extension().generic_string();
      });
    auto compression_factory = std::make_unique<NiceMock<MockCompressionFactory>>();
    ON_CALL(*compression_factory, create_decompressor(_))
    .WillByDefault(Return(ByMove(std::move(decompressor))));
    return std::make_unique<rosbag2_compression::SequentialCompressionReader>(
      std::move(compression_factory),
      std::move(storage_factory_),
      converter_factory_,
      std::move(metadata_io_));
  }

  std::unique_ptr<MockStorageFactory> storage_factory_;
  std::shared_ptr<MockStorage> storage_;
  std::shared_ptr<MockConverterFactory> converter_factory_;
  std::unique_ptr<MockMetadataIo> metadata_io_;
  std::unique_ptr<rosbag2_cpp::Reader> reader_;
  std::string storage_serialization_format_;
  rosbag2_storage::TopicMetadata topic_with_type_;
  const std::string bag_name_ = "SequentialCompressionReaderTest";
  fs::path tmp_dir_;
  rosbag2_storage::StorageOptions storage_options_;
  rosbag2_storage::BagMetadata metadata_;
  rosbag2_cpp::ConverterOptions converter_options_;
};

TEST_F(SequentialCompressionReaderTest, open_throws_if_unsupported_compressor)
{
  metadata_.compression_format = "bad_format";
  EXPECT_CALL(*metadata_io_, read_metadata(_)).Times(1);
  EXPECT_CALL(*metadata_io_, metadata_file_exists(_)).Times(AtLeast(1));
  auto compression_factory = std::make_unique<rosbag2_compression::CompressionFactory>();

  auto sequential_reader = std::make_unique<rosbag2_compression::SequentialCompressionReader>(
    std::move(compression_factory),
    std::move(storage_factory_),
    converter_factory_,
    std::move(metadata_io_));

  EXPECT_THROW(
    sequential_reader->open(storage_options_, converter_options_),
    rcpputils::IllegalStateException);
}

TEST_F(SequentialCompressionReaderTest, returns_all_topics_and_types)
{
  auto decompressor = std::make_unique<NiceMock<MockDecompressor>>();
  auto compression_factory = std::make_unique<StrictMock<MockCompressionFactory>>();

  ON_CALL(*compression_factory, create_decompressor(_))
  .WillByDefault(Return(ByMove(std::move(decompressor))));
  EXPECT_CALL(*compression_factory, create_decompressor(_)).Times(1);
  EXPECT_CALL(*storage_factory_, open_read_only(_)).Times(1);

  auto compression_reader = std::make_unique<rosbag2_compression::SequentialCompressionReader>(
    std::move(compression_factory),
    std::move(storage_factory_),
    converter_factory_,
    std::move(metadata_io_));

  compression_reader->open(storage_options_, converter_options_);

  auto topics_and_types = compression_reader->get_all_topics_and_types();
  EXPECT_FALSE(topics_and_types.empty());
}

TEST_F(SequentialCompressionReaderTest, compressor_factory_creates_callable_compressor)
{
  auto compression_factory = std::make_unique<rosbag2_compression::CompressionFactory>();

  auto sequential_reader = std::make_unique<rosbag2_compression::SequentialCompressionReader>(
    std::move(compression_factory),
    std::move(storage_factory_),
    converter_factory_,
    std::move(metadata_io_));

  reader_ = std::make_unique<rosbag2_cpp::Reader>(std::move(sequential_reader));
  EXPECT_NO_THROW(reader_->open(storage_options_, converter_options_));
}

TEST_F(SequentialCompressionReaderTest, reader_calls_create_decompressor)
{
  auto decompressor = std::make_unique<NiceMock<MockDecompressor>>();
  ON_CALL(*decompressor, decompress_uri(_)).WillByDefault(Return("some/path"));
  EXPECT_CALL(*decompressor, decompress_uri(_)).Times(1);

  auto compression_factory = std::make_unique<StrictMock<MockCompressionFactory>>();
  ON_CALL(*compression_factory, create_decompressor(_))
  .WillByDefault(Return(ByMove(std::move(decompressor))));
  EXPECT_CALL(*compression_factory, create_decompressor(_)).Times(1);
  EXPECT_CALL(*storage_factory_, open_read_only(_)).Times(1);

  auto sequential_reader = std::make_unique<rosbag2_compression::SequentialCompressionReader>(
    std::move(compression_factory),
    std::move(storage_factory_),
    converter_factory_,
    std::move(metadata_io_));

  reader_ = std::make_unique<rosbag2_cpp::Reader>(std::move(sequential_reader));
  reader_->open(storage_options_, converter_options_);
}

TEST_F(SequentialCompressionReaderTest, compression_called_when_loading_split_bagfile)
{
  metadata_.topics_with_message_count.push_back({{topic_with_type_}, 10});
  metadata_.bag_size = 512000;

  auto decompressor = std::make_unique<NiceMock<MockDecompressor>>();
  // We are mocking two splits, so file decompression should occur twice
  EXPECT_CALL(*decompressor, decompress_uri(_)).Times(2)
  .WillOnce(Return(metadata_.relative_file_paths[0]))
  .WillOnce(Return(metadata_.relative_file_paths[1]));
  EXPECT_CALL(*decompressor, decompress_serialized_bag_message(_)).Times(0);

  auto compression_factory = std::make_unique<StrictMock<MockCompressionFactory>>();
  ON_CALL(*compression_factory, create_decompressor(_))
  .WillByDefault(Return(ByMove(std::move(decompressor))));
  EXPECT_CALL(*compression_factory, create_decompressor(_)).Times(1);
  // open_read_only should be called twice when opening 2 split bags
  EXPECT_CALL(*storage_factory_, open_read_only(_)).Times(2);
  EXPECT_CALL(*storage_, has_next()).Times(3)
  .WillOnce(Return(false))  // Load the next file
  .WillOnce(Return(true))
  .WillOnce(Return(true));

  auto compression_reader = std::make_unique<rosbag2_compression::SequentialCompressionReader>(
    std::move(compression_factory),
    std::move(storage_factory_),
    converter_factory_,
    std::move(metadata_io_));

  compression_reader->open(storage_options_, converter_options_);
  EXPECT_EQ(compression_reader->has_next_file(), true);
  EXPECT_EQ(compression_reader->has_next(), true);  // false then true
  compression_reader->read_next();  // calls has_next true
}

TEST_F(SequentialCompressionReaderTest, can_find_v4_names)
{
  auto reader = create_reader();
  reader->open(storage_options_, converter_options_);
  EXPECT_TRUE(reader->has_next_file());
}

TEST_F(SequentialCompressionReaderTest, throws_on_incorrect_filenames)
{
  for (auto & relative_file_path : metadata_.relative_file_paths) {
    relative_file_path = (
      fs::path(bag_name_) / (relative_file_path + ".something")).string();
  }
  auto reader = create_reader();
  EXPECT_THROW(reader->open(storage_options_, converter_options_), std::invalid_argument);
}

TEST_F(SequentialCompressionReaderTest, can_find_prefixed_filenames)
{
  // By prefixing the bag name, this imitates the V3 filename logic
  for (auto & relative_file_path : metadata_.relative_file_paths) {
    relative_file_path = (fs::path(bag_name_) / relative_file_path).string();
  }
  auto reader = create_reader();

  EXPECT_NO_THROW(reader->open(storage_options_, converter_options_));
  EXPECT_TRUE(reader->has_next_file());
}

TEST_F(SequentialCompressionReaderTest, can_find_prefixed_filenames_in_renamed_bag)
{
  // By prefixing a _different_ path than the bagname, we imitate the situation where the bag
  // was recorded using V3 logic, then the directory was moved to be a new name - this is the
  // use case the V4 relative path logic was intended to fix
  for (auto & relative_file_path : metadata_.relative_file_paths) {
    relative_file_path = (fs::path("OtherBagName") / relative_file_path).string();
  }
  auto reader = create_reader();

  EXPECT_NO_THROW(reader->open(storage_options_, converter_options_));
  EXPECT_TRUE(reader->has_next_file());
}

TEST_F(SequentialCompressionReaderTest, does_not_decompress_again_on_seek)
{
  auto decompressor = std::make_unique<NiceMock<MockDecompressor>>();
  ON_CALL(*decompressor, decompress_uri(_)).WillByDefault(Return("some/path"));
  EXPECT_CALL(*decompressor, decompress_uri(_)).Times(1);

  auto compression_factory = std::make_unique<NiceMock<MockCompressionFactory>>();
  ON_CALL(*compression_factory, create_decompressor(_))
  .WillByDefault(Return(ByMove(std::move(decompressor))));

  ON_CALL(*storage_, has_next()).WillByDefault(Return(true));

  auto sequential_reader = std::make_unique<rosbag2_compression::SequentialCompressionReader>(
    std::move(compression_factory),
    std::move(storage_factory_),
    converter_factory_,
    std::move(metadata_io_));

  reader_ = std::make_unique<rosbag2_cpp::Reader>(std::move(sequential_reader));
  reader_->open(storage_options_, converter_options_);
  reader_->seek(0);
}

// Decompressor that writes the decompressed file next to the compressed one, like zstd does.
// It fails for files in `failing_directory`, like when the bag directory is read-only.
static std::unique_ptr<NiceMock<MockDecompressor>> make_file_decompressor(
  std::vector<std::string> & outputs, const fs::path & failing_directory = {})
{
  auto decompressor = std::make_unique<NiceMock<MockDecompressor>>();
  ON_CALL(*decompressor, decompress_uri).WillByDefault(
    [&outputs, failing_directory](const std::string & uri) {
      const auto input = fs::path{uri};
      if (!failing_directory.empty() && input.parent_path() == failing_directory) {
        throw std::runtime_error("Failed to open file for binary writing! errno(13)");
      }
      auto output = input;
      output.replace_extension();
      std::ofstream(output.string()) << "Decompressed data" << std::endl;
      outputs.push_back(output.string());
      return output.generic_string();
    });
  return decompressor;
}

std::unique_ptr<rosbag2_compression::SequentialCompressionReader> make_reader(
  std::unique_ptr<NiceMock<MockDecompressor>> decompressor,
  std::unique_ptr<MockStorageFactory> storage_factory,
  std::shared_ptr<MockConverterFactory> converter_factory,
  std::unique_ptr<MockMetadataIo> metadata_io)
{
  auto compression_factory = std::make_unique<NiceMock<MockCompressionFactory>>();
  ON_CALL(*compression_factory, create_decompressor(_))
  .WillByDefault(Return(ByMove(std::move(decompressor))));
  return std::make_unique<rosbag2_compression::SequentialCompressionReader>(
    std::move(compression_factory), std::move(storage_factory), converter_factory,
    std::move(metadata_io));
}

TEST_F(SequentialCompressionReaderTest, close_deletes_decompressed_files)
{
  std::vector<std::string> outputs;
  auto reader = make_reader(
    make_file_decompressor(outputs), std::move(storage_factory_), converter_factory_,
    std::move(metadata_io_));
  reader->open(storage_options_, converter_options_);
  ASSERT_EQ(outputs.size(), 1u);
  EXPECT_TRUE(fs::exists(outputs[0]));

  reader->close();
  EXPECT_FALSE(fs::exists(outputs[0]));
  // The compressed files are kept
  for (const auto & relative : metadata_.relative_file_paths) {
    EXPECT_TRUE(fs::exists(tmp_dir_ / relative));
  }
}

TEST_F(SequentialCompressionReaderTest, destructor_deletes_decompressed_files)
{
  std::vector<std::string> outputs;
  auto reader = make_reader(
    make_file_decompressor(outputs), std::move(storage_factory_), converter_factory_,
    std::move(metadata_io_));
  reader->open(storage_options_, converter_options_);
  ASSERT_EQ(outputs.size(), 1u);

  reader.reset();
  EXPECT_FALSE(fs::exists(outputs[0]));
}

TEST_F(SequentialCompressionReaderTest, close_keeps_files_that_existed_before)
{
  // For example, a file decompressed by the user
  const auto existing = tmp_dir_ / fs::path{metadata_.relative_file_paths[0]}.replace_extension();
  std::ofstream(existing.string()) << "Decompressed by the user" << std::endl;

  std::vector<std::string> outputs;
  auto reader = make_reader(
    make_file_decompressor(outputs), std::move(storage_factory_), converter_factory_,
    std::move(metadata_io_));
  reader->open(storage_options_, converter_options_);
  reader->close();
  EXPECT_TRUE(fs::exists(existing));
}

TEST_F(SequentialCompressionReaderTest, decompresses_in_temporary_directory_if_bag_is_not_writable)
{
  std::vector<std::string> outputs;
  auto reader = make_reader(
    make_file_decompressor(outputs, tmp_dir_), std::move(storage_factory_), converter_factory_,
    std::move(metadata_io_));
  EXPECT_NO_THROW(reader->open(storage_options_, converter_options_));
  ASSERT_EQ(outputs.size(), 1u);
  const auto decompressed = fs::path{outputs[0]};
  EXPECT_NE(decompressed.parent_path(), tmp_dir_);
  EXPECT_EQ(reader->get_current_file(), decompressed.generic_string());
  EXPECT_TRUE(fs::exists(decompressed));

  reader->close();
  // The temporary directory is deleted with its files
  EXPECT_FALSE(fs::exists(decompressed.parent_path()));
  for (const auto & relative : metadata_.relative_file_paths) {
    EXPECT_TRUE(fs::exists(tmp_dir_ / relative));
  }
}
