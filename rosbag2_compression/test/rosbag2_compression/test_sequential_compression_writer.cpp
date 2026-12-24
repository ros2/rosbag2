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

#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <ostream>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcpputils/asserts.hpp"

#include "rosbag2_compression/compression_factory.hpp"
#include "rosbag2_compression/compression_options.hpp"
#include "rosbag2_compression/sequential_compression_writer.hpp"

#include "rosbag2_cpp/bag_events.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_cpp/writers/sequential_writer.hpp"

#include "rosbag2_storage/bag_metadata.hpp"
#include "rosbag2_storage/ros_helper.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/storage_interfaces/base_write_interface.hpp"
#include "rosbag2_storage/storage_options.hpp"

#include "mock_converter_factory.hpp"
#include "mock_metadata_io.hpp"
#include "mock_storage.hpp"
#include "mock_storage_factory.hpp"

#include "mock_compression_factory.hpp"
#include "fake_compression_factory.hpp"

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/time.h>
#include <sys/resource.h>
#endif

using namespace testing;  // NOLINT

namespace fs = std::filesystem;

static constexpr const char * DefaultTestCompressor = "fake_comp";

class SequentialCompressionWriterTest : public TestWithParam<uint64_t>
{
public:
  SequentialCompressionWriterTest()
  : storage_factory_{std::make_unique<StrictMock<MockStorageFactory>>()},
    storage_{std::make_shared<NiceMock<MockStorage>>()},
    converter_factory_{std::make_shared<StrictMock<MockConverterFactory>>()},
    metadata_io_{std::make_unique<NiceMock<MockMetadataIo>>()},
    tmp_dir_{fs::temp_directory_path() / "SequentialCompressionWriterTest"},
    tmp_dir_storage_options_{},
    serialization_format_{"rmw_format"}
  {
    tmp_dir_storage_options_.uri = (tmp_dir_ / bag_base_dir_).string();
    fs::remove_all(tmp_dir_);
    ON_CALL(*storage_factory_, open_read_write(_)).WillByDefault(Return(storage_));
    EXPECT_CALL(*storage_factory_, open_read_write(_)).Times(AtLeast(0));
    // intercept the metadata write so we can analyze it.
    ON_CALL(*metadata_io_, write_metadata).WillByDefault(
      [this](const std::string &, const rosbag2_storage::BagMetadata & metadata) {
        intercepted_write_metadata_ = metadata;
      });
    ON_CALL(*storage_, update_metadata).WillByDefault(
      [this](const rosbag2_storage::BagMetadata & metadata) {
        v_intercepted_update_metadata_.emplace_back(metadata);
      });
    ON_CALL(*storage_, set_read_order).WillByDefault(Return(true));
  }

  ~SequentialCompressionWriterTest() override
  {
    fs::remove_all(tmp_dir_);
  }

  void initializeFakeFileStorage()
  {
    // Create mock implementation of the storage, using files and a size of 1 per message
    // initialize values when opening a new bagfile
    ON_CALL(*storage_factory_, open_read_write(_)).WillByDefault(
      DoAll(
        [this](const rosbag2_storage::StorageOptions & storage_options) {
          fake_storage_size_.store(0);
          fake_storage_uri_ = storage_options.uri;
            // Touch the file
          std::ofstream output(storage_options.uri);
          ASSERT_TRUE(output.is_open());
            // Put some arbitrary bytes in the file so it isn't interpreted as being empty
          output << "Fake storage data" << std::endl;
          output.close();
          },
        Return(storage_)));
    ON_CALL(*storage_,
            write_message(An<std::shared_ptr<const rosbag2_storage::SerializedBagMessage>>()))
    .WillByDefault(
      [this](std::shared_ptr<const rosbag2_storage::SerializedBagMessage> serialized_message) {
        (void)serialized_message;
        fake_storage_size_.fetch_add(1);
        return true;
      }
    );
    ON_CALL(*storage_, get_bagfile_size).WillByDefault(
      [this]() {
        return fake_storage_size_.load();
      });
    ON_CALL(*storage_, get_relative_file_path).WillByDefault(
      [this]() {
        return fake_storage_uri_;
      });
  }

  void initializeWriter(
    const rosbag2_compression::CompressionOptions & compression_options,
    std::unique_ptr<rosbag2_compression::CompressionFactory> custom_compression_factory = nullptr)
  {
    auto compression_factory = std::move(custom_compression_factory);
    if (!compression_factory) {
      compression_factory = std::make_unique<rosbag2_compression::CompressionFactory>();
    }
    auto sequential_writer = std::make_unique<rosbag2_compression::SequentialCompressionWriter>(
      compression_options,
      std::move(compression_factory),
      std::move(storage_factory_),
      converter_factory_,
      std::move(metadata_io_));
    writer_ = std::make_unique<rosbag2_cpp::Writer>(std::move(sequential_writer));
  }

  /// \brief Validate that the given path matches the expected regex for compressed files.
  bool path_match_expected_compressed_file_regex(const std::string & path) const
  {
    // New filename format: {counter}_{bag_base_dir}_{timestamp}.{compressor}
    // Timestamp is generated at runtime, so validate using regex
    // Use static to avoid recompiling regex on each test run
    static const std::string file_pattern_str =
      R"(\d+_)" + bag_base_dir_ + R"(_)" +
      std::string(rosbag2_cpp::writers::TIMESTAMP_PATTERN) +
      R"(\.)" + std::string(DefaultTestCompressor);
    static const std::regex file_pattern(file_pattern_str);
    return std::regex_match(path, file_pattern);
  }

  /// \brief Validate that the given path matches the expected regex for uncompressed files.
  bool path_match_expected_file_regex(const std::string & path) const
  {
    // New filename format: {counter}_{bag_base_dir}_{timestamp}
    // Timestamp is generated at runtime, so validate using regex
    // Use static to avoid recompiling regex on each test run
    static const std::string file_pattern_str =
      R"(\d+_)" + bag_base_dir_ + R"(_)" +
      std::string(rosbag2_cpp::writers::TIMESTAMP_PATTERN);
    static const std::regex file_pattern(file_pattern_str);
    return std::regex_match(path, file_pattern);
  }

  /// \brief Validate that the given file name starts with the expected counter and bag base
  /// directory.
  ::testing::AssertionResult file_counter_at_start(const std::string & path, size_t counter) const
  {
    std::stringstream expected_prefix;
    expected_prefix << counter << "_" << bag_base_dir_ << "_";
    if (path.find(expected_prefix.str()) == 0) {
      return ::testing::AssertionSuccess();
    }
    return ::testing::AssertionFailure() << "Path '" << path <<
           "' does not start with expected prefix '" << expected_prefix.str() << "'";
  }

  std::unique_ptr<StrictMock<MockStorageFactory>> storage_factory_;
  std::shared_ptr<NiceMock<MockStorage>> storage_;
  std::shared_ptr<StrictMock<MockConverterFactory>> converter_factory_;
  std::unique_ptr<MockMetadataIo> metadata_io_;

  fs::path tmp_dir_;
  rosbag2_storage::StorageOptions tmp_dir_storage_options_;
  rosbag2_storage::BagMetadata intercepted_write_metadata_;
  std::vector<rosbag2_storage::BagMetadata> v_intercepted_update_metadata_;
  std::unique_ptr<rosbag2_cpp::Writer> writer_;

  std::string serialization_format_;
  std::atomic<uint64_t> fake_storage_size_{0};  // Need to be atomic for cache update since it
  // uses in callback from cache_consumer thread
  std::string fake_storage_uri_;
  const std::string bag_base_dir_ = "test_bag";

  const uint64_t kDefaultCompressionQueueSize = 1;
  const uint64_t kDefaultCompressionQueueThreads = 4;
  const int32_t kDefaultCompressionQueueThreadsPriority = 0;
};

TEST_F(SequentialCompressionWriterTest, open_throws_on_empty_storage_options_uri)
{
  rosbag2_compression::CompressionOptions compression_options{
    DefaultTestCompressor, rosbag2_compression::CompressionMode::FILE,
    kDefaultCompressionQueueSize, kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority};
  initializeWriter(compression_options);

  EXPECT_THROW(
    writer_->open(
      rosbag2_storage::StorageOptions(),
      {serialization_format_, serialization_format_}),
    std::runtime_error);
}

TEST_F(SequentialCompressionWriterTest, open_throws_on_bad_compression_format)
{
  rosbag2_compression::CompressionOptions compression_options{
    "bad_format", rosbag2_compression::CompressionMode::FILE,
    kDefaultCompressionQueueSize, kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority};
  initializeWriter(compression_options);

  EXPECT_THROW(
    writer_->open(tmp_dir_storage_options_, {serialization_format_, serialization_format_}),
    rcpputils::IllegalStateException);
}

TEST_F(SequentialCompressionWriterTest, open_throws_on_invalid_splitting_size)
{
  rosbag2_compression::CompressionOptions compression_options{
    DefaultTestCompressor, rosbag2_compression::CompressionMode::FILE,
    kDefaultCompressionQueueSize, kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority};

  // Set minimum file size greater than max bagfile size option
  const uint64_t min_split_file_size = 10;
  const uint64_t max_bagfile_size = 5;
  ON_CALL(*storage_, get_minimum_split_file_size()).WillByDefault(Return(min_split_file_size));
  auto storage_options = rosbag2_storage::StorageOptions{};
  storage_options.max_bagfile_size = max_bagfile_size;
  storage_options.uri = "foo.bar";

  initializeWriter(compression_options);

  EXPECT_THROW(
    writer_->open(storage_options, {serialization_format_, serialization_format_}),
    std::runtime_error);
}

TEST_F(SequentialCompressionWriterTest, open_succeeds_on_supported_compression_format)
{
  rosbag2_compression::CompressionOptions compression_options{
    DefaultTestCompressor, rosbag2_compression::CompressionMode::FILE,
    kDefaultCompressionQueueSize, kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority};
  initializeWriter(compression_options);

  auto tmp_dir = tmp_dir_ / "path_not_empty";
  auto storage_options = rosbag2_storage::StorageOptions();
  storage_options.uri = tmp_dir.string();

  EXPECT_NO_THROW(
    writer_->open(tmp_dir_storage_options_, {serialization_format_, serialization_format_}));
}

TEST_F(SequentialCompressionWriterTest, open_succeeds_twice)
{
  rosbag2_compression::CompressionOptions compression_options{
    DefaultTestCompressor, rosbag2_compression::CompressionMode::FILE,
    kDefaultCompressionQueueSize, kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority};
  initializeWriter(compression_options);

  auto tmp_dir = tmp_dir_ / "path_not_empty";
  auto tmp_dir_next = tmp_dir_ / "path_not_empty_next";

  auto storage_options = rosbag2_storage::StorageOptions();
  auto storage_options_next = rosbag2_storage::StorageOptions();

  storage_options.uri = tmp_dir.string();
  storage_options_next.uri = tmp_dir_next.string();

  EXPECT_NO_THROW(
    writer_->open(storage_options, {serialization_format_, serialization_format_}));

  writer_->close();
  EXPECT_NO_THROW(
    writer_->open(storage_options_next, {serialization_format_, serialization_format_}));
}

TEST_F(SequentialCompressionWriterTest, writer_calls_create_compressor)
{
  rosbag2_compression::CompressionOptions compression_options{
    DefaultTestCompressor, rosbag2_compression::CompressionMode::FILE,
    kDefaultCompressionQueueSize, kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority};
  auto compression_factory = std::make_unique<StrictMock<MockCompressionFactory>>();
  EXPECT_CALL(*compression_factory, create_compressor(_)).Times(1);

  initializeWriter(compression_options, std::move(compression_factory));

  // This will throw an exception because the MockCompressionFactory does not actually create
  // a compressor.
  EXPECT_THROW(
    writer_->open(tmp_dir_storage_options_, {serialization_format_, serialization_format_}),
    rcpputils::IllegalStateException);
}

TEST_F(SequentialCompressionWriterTest, writer_creates_correct_metadata_relative_filepaths)
{
  // In this test, check that the SequentialCompressionWriter creates relative filepaths correctly
  // Check both the first path, which is created in init_metadata,
  // and subsequent paths, which are created in the splitting logic
  const std::string test_topic_name = "test_topic";
  const std::string test_topic_type = "test_msgs/BasicTypes";
  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::FILE,
    kDefaultCompressionQueueSize,
    kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority
  };

  initializeFakeFileStorage();
  initializeWriter(compression_options);

  tmp_dir_storage_options_.max_bagfile_size = 1;
  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, test_topic_name, test_topic_type, "", {}, ""});

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = test_topic_name;

  writer_->write(message);
  // bag size == max_bagfile_size, split
  writer_->write(message);
  // bag size == max_bagfile_size, split
  writer_->write(message);
  writer_.reset();

  EXPECT_EQ(intercepted_write_metadata_.relative_file_paths.size(), 3u);

  size_t counter = 0;
  for (const auto & path : intercepted_write_metadata_.relative_file_paths) {
    // Verify that filename matches expected format
    EXPECT_TRUE(path_match_expected_compressed_file_regex(path)) <<
      "Path '" << path << "' does not match expected pattern for file " << counter;
    // Verify that counter is at the correct position
    EXPECT_TRUE(file_counter_at_start(path, counter));
    counter++;
  }
}

TEST_F(SequentialCompressionWriterTest, writer_call_metadata_update_on_open_and_destruction)
{
  const std::string test_topic_name = "test_topic";
  const std::string test_topic_type = "test_msgs/BasicTypes";

  // queue size should be 0 or at least the number of remaining messages to prevent message loss
  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::MESSAGE,
    0,
    kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority
  };

  initializeFakeFileStorage();
  initializeWriter(compression_options);

  EXPECT_CALL(*storage_, update_metadata(_)).Times(2);
  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, test_topic_name, test_topic_type, "", {}, ""});

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = test_topic_name;

  const size_t kNumMessagesToWrite = 5;
  for (size_t i = 0; i < kNumMessagesToWrite; i++) {
    writer_->write(message);
  }
  writer_.reset();  // reset will call writer destructor

  EXPECT_EQ(v_intercepted_update_metadata_.size(), 2u);
  using rosbag2_compression::compression_mode_from_string;
  auto compression_mode =
    compression_mode_from_string(v_intercepted_update_metadata_[0].compression_mode);
  EXPECT_EQ(compression_mode, rosbag2_compression::CompressionMode::MESSAGE);
  EXPECT_EQ(v_intercepted_update_metadata_[0].message_count, 0u);
  EXPECT_EQ(v_intercepted_update_metadata_[1].message_count, kNumMessagesToWrite);
}

TEST_F(SequentialCompressionWriterTest, writer_call_metadata_update_on_bag_split)
{
  const std::string test_topic_name = "test_topic";
  const std::string test_topic_type = "test_msgs/BasicTypes";

  // queue size should be 0 or at least the number of remaining messages to prevent message loss
  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::MESSAGE,
    0,
    kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority
  };

  initializeFakeFileStorage();
  initializeWriter(compression_options);

  EXPECT_CALL(*storage_, update_metadata(_)).Times(4);
  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, test_topic_name, test_topic_type, "", {}, ""});

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = test_topic_name;

  const size_t kNumMessagesToWrite = 5;
  for (size_t i = 0; i < kNumMessagesToWrite; i++) {
    writer_->write(message);
  }

  writer_->split_bagfile();

  for (size_t i = 0; i < kNumMessagesToWrite; i++) {
    writer_->write(message);
  }
  writer_.reset();  // reset will call writer destructor

  ASSERT_EQ(v_intercepted_update_metadata_.size(), 4u);
  using rosbag2_compression::compression_mode_from_string;
  auto compression_mode =
    compression_mode_from_string(v_intercepted_update_metadata_[0].compression_mode);
  EXPECT_EQ(compression_mode, rosbag2_compression::CompressionMode::MESSAGE);
  EXPECT_EQ(v_intercepted_update_metadata_[0].message_count, 0u);  // On opening first bag file
  EXPECT_EQ(v_intercepted_update_metadata_[1].files.size(), 1u);   // On closing first bag file
  EXPECT_EQ(v_intercepted_update_metadata_[2].files.size(), 2u);   // On opening second bag file
  EXPECT_EQ(v_intercepted_update_metadata_[3].files.size(), 2u);   // On writer destruction
  EXPECT_EQ(v_intercepted_update_metadata_[3].message_count, 2 * kNumMessagesToWrite);
}

TEST_P(SequentialCompressionWriterTest, writer_writes_with_compression_queue_sizes)
{
  const std::string test_topic_name = "test_topic";
  const std::string test_topic_type = "test_msgs/BasicTypes";
  const uint64_t kCompressionQueueSize = GetParam();

  // queue size should be 0 or at least the number of remaining messages to prevent message loss
  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::MESSAGE,
    kCompressionQueueSize,
    kDefaultCompressionQueueThreads,
    kDefaultCompressionQueueThreadsPriority
  };

  initializeFakeFileStorage();
  initializeWriter(compression_options);

  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, test_topic_name, test_topic_type, "", {}, ""});

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = test_topic_name;

  const size_t kNumMessagesToWrite = 5;
  for (size_t i = 0; i < kNumMessagesToWrite; i++) {
    writer_->write(message);
  }
  writer_.reset();  // reset will call writer destructor

  EXPECT_EQ(fake_storage_size_.load(), kNumMessagesToWrite);
}

TEST_P(SequentialCompressionWriterTest, writer_sets_threads_priority)
{
  const std::string test_topic_name = "test_topic";
  const std::string test_topic_type = "test_msgs/BasicTypes";
  const uint64_t kCompressionQueueSize = GetParam();
#ifndef _WIN32
  const int32_t wanted_thread_priority = 10;
  errno = 0;
  int cur_nice_value = getpriority(PRIO_PROCESS, 0);
  ASSERT_TRUE(!(cur_nice_value == -1 && errno != 0));
#else
  const int32_t wanted_thread_priority = THREAD_PRIORITY_LOWEST;
  auto current_thread_priority = GetThreadPriority(GetCurrentThread());
  ASSERT_NE(current_thread_priority, THREAD_PRIORITY_ERROR_RETURN);
  ASSERT_NE(current_thread_priority, wanted_thread_priority);
#endif

  // queue size should be 0 or at least the number of remaining messages to prevent message loss
  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::MESSAGE,
    kCompressionQueueSize,
    kDefaultCompressionQueueThreads,
    wanted_thread_priority
  };

#ifndef _WIN32
  // nice values are in the range from -20 to +19, so this value will never be read
  int32_t detected_thread_priority = 100;
#else
  int32_t detected_thread_priority = THREAD_PRIORITY_ERROR_RETURN;
#endif

  initializeFakeFileStorage();
  initializeWriter(
    compression_options,
    std::make_unique<FakeCompressionFactory>(detected_thread_priority));

  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, test_topic_name, test_topic_type, "", {}, ""});

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = test_topic_name;

  const size_t kNumMessagesToWrite = 5;
  for (size_t i = 0; i < kNumMessagesToWrite; i++) {
    writer_->write(message);
  }
  writer_.reset();    // reset will call writer destructor

  EXPECT_EQ(detected_thread_priority, *compression_options.thread_priority);
  EXPECT_EQ(fake_storage_size_.load(), kNumMessagesToWrite);
}

TEST_P(SequentialCompressionWriterTest, split_event_calls_callback_with_msg_compression)
{
  const uint64_t max_bagfile_size = 3;
  const size_t num_splits = 2;
  const int message_count = max_bagfile_size * num_splits + max_bagfile_size - 1;  // 8

  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::MESSAGE,
    0,
    1,
    kDefaultCompressionQueueThreadsPriority
  };

  initializeFakeFileStorage();
  initializeWriter(compression_options);

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = "test_topic";

  tmp_dir_storage_options_.max_bagfile_size = max_bagfile_size;

  std::vector<std::string> closed_files;
  std::vector<std::string> opened_files;
  rosbag2_cpp::bag_events::WriterEventCallbacks callbacks;
  callbacks.write_split_callback =
    [&closed_files, &opened_files](rosbag2_cpp::bag_events::BagSplitInfo & info) {
      closed_files.emplace_back(info.closed_file);
      opened_files.emplace_back(info.opened_file);
    };
  writer_->add_event_callbacks(callbacks);

  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, "test_topic", "test_msgs/BasicTypes", "", {}, ""});

  for (auto i = 0; i < message_count; ++i) {
    writer_->write(message);
  }
  writer_->close();

  EXPECT_EQ(intercepted_write_metadata_.relative_file_paths.size(), num_splits + 1);

  EXPECT_THAT(closed_files.size(), num_splits + 1);
  EXPECT_THAT(opened_files.size(), num_splits + 1);

  if (!((closed_files.size() == opened_files.size()) && (opened_files.size() == num_splits + 1))) {
    // Output debug info
    for (size_t i = 0; i < opened_files.size(); i++) {
      std::cout << "opened_file[" << i << "] = '" << opened_files[i] <<
        "'; closed_file[" << i << "] = '" << closed_files[i] << "';" << std::endl;
    }
    for (size_t i = 0; i < intercepted_write_metadata_.relative_file_paths.size(); i++) {
      std::cout << "metadata file path [" << i << "] = '" <<
        intercepted_write_metadata_.relative_file_paths[i] << "'\n";
    }
  }

  ASSERT_GE(opened_files.size(), num_splits + 1);
  ASSERT_GE(closed_files.size(), num_splits + 1);

  for (size_t i = 0; i < num_splits + 1; i++) {
    // Verify closed file format
    fs::path closed_path(closed_files[i]);
    std::string closed_filename = closed_path.filename().generic_string();
    EXPECT_TRUE(path_match_expected_file_regex(closed_filename)) <<
      "Closed file '" << closed_filename << "' does not match expected pattern for file " << i;
    EXPECT_TRUE(file_counter_at_start(closed_filename, i));

    // Verify opened file format
    if (i == num_splits) {
      // The last opened file shall be empty string when we do "writer->close();"
      EXPECT_EQ(opened_files[i], "") << "i = " << i;
    } else {
      fs::path opened_path(opened_files[i]);
      std::string opened_filename = opened_path.filename().generic_string();
      EXPECT_TRUE(path_match_expected_file_regex(opened_filename)) <<
        "Opened file '" << opened_filename << "' does not match expected pattern for file " << i;
      EXPECT_TRUE(file_counter_at_start(opened_filename, i + 1));
    }
  }
}

TEST_P(SequentialCompressionWriterTest, split_event_calls_callback_with_file_compression)
{
  const uint64_t max_bagfile_size = 3;
  const size_t num_splits = 2;
  const int message_count = max_bagfile_size * num_splits + max_bagfile_size - 1;  // 8

  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::FILE,
    0,
    1,
    kDefaultCompressionQueueThreadsPriority
  };

  initializeFakeFileStorage();
  initializeWriter(compression_options);

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = "test_topic";

  tmp_dir_storage_options_.max_bagfile_size = max_bagfile_size;

  std::vector<std::string> closed_files;
  std::vector<std::string> opened_files;
  rosbag2_cpp::bag_events::WriterEventCallbacks callbacks;
  callbacks.write_split_callback =
    [&closed_files, &opened_files](rosbag2_cpp::bag_events::BagSplitInfo & info) {
      closed_files.emplace_back(info.closed_file);
      opened_files.emplace_back(info.opened_file);
    };
  writer_->add_event_callbacks(callbacks);

  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, "test_topic", "test_msgs/BasicTypes", "", {}, ""});

  for (auto i = 0; i < message_count; ++i) {
    writer_->write(message);
  }
  writer_->close();

  EXPECT_EQ(intercepted_write_metadata_.relative_file_paths.size(), num_splits + 1);

  EXPECT_THAT(closed_files.size(), num_splits + 1);
  EXPECT_THAT(opened_files.size(), num_splits + 1);

  if (!((closed_files.size() == opened_files.size()) && (opened_files.size() == num_splits + 1))) {
    // Output debug info
    for (size_t i = 0; i < opened_files.size(); i++) {
      std::cout << "opened_file[" << i << "] = '" << opened_files[i] <<
        "'; closed_file[" << i << "] = '" << closed_files[i] << "';" << std::endl;
    }
    for (size_t i = 0; i < intercepted_write_metadata_.relative_file_paths.size(); i++) {
      std::cout << "metadata file path [" << i << "] = '" <<
        intercepted_write_metadata_.relative_file_paths[i] << "'\n";
    }
  }

  ASSERT_GE(opened_files.size(), num_splits + 1);
  ASSERT_GE(closed_files.size(), num_splits + 1);

  for (size_t i = 0; i < num_splits + 1; i++) {
    // Verify closed file format
    fs::path closed_path(closed_files[i]);
    std::string closed_filename = closed_path.filename().generic_string();
    EXPECT_TRUE(path_match_expected_compressed_file_regex(closed_filename)) <<
      "Closed file '" << closed_filename << "' does not match expected pattern for file " << i;
    EXPECT_TRUE(file_counter_at_start(closed_filename, i));

    // Verify opened file format
    if (i == num_splits) {
      // The last opened file shall be empty string when we do "writer->close();"
      EXPECT_EQ(opened_files[i], "") << "i = " << i;
    } else {
      fs::path opened_path(opened_files[i]);
      std::string opened_filename = opened_path.filename().generic_string();
      EXPECT_TRUE(path_match_expected_file_regex(opened_filename)) <<
        "Opened file '" << opened_filename << "' does not match expected pattern for file " << i;
      EXPECT_TRUE(file_counter_at_start(opened_filename, i + 1));
    }
  }
}

TEST_F(SequentialCompressionWriterTest, split_bagfile_to_new_uri_compresses_the_closed_file)
{
  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::FILE,
    0,
    1,
    kDefaultCompressionQueueThreadsPriority
  };

  initializeFakeFileStorage();
  initializeWriter(compression_options);

  std::vector<std::string> closed_files;
  std::vector<std::string> opened_files;
  rosbag2_cpp::bag_events::WriterEventCallbacks callbacks;
  callbacks.write_split_callback =
    [&closed_files, &opened_files](rosbag2_cpp::bag_events::BagSplitInfo & info) {
      closed_files.emplace_back(info.closed_file);
      opened_files.emplace_back(info.opened_file);
    };
  writer_->add_event_callbacks(callbacks);

  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, "test_topic", "test_msgs/BasicTypes", "", {}, ""});

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = "test_topic";
  for (auto i = 0; i < 3; ++i) {
    writer_->write(message);
  }

  const std::string new_bag_dir = "new_bag";
  const auto new_uri = (tmp_dir_ / new_bag_dir).string();
  writer_->split_bagfile(new_uri);

  EXPECT_NO_THROW(writer_->write(message));
  EXPECT_TRUE(fs::is_directory(new_uri));

  ASSERT_EQ(closed_files.size(), 1u);
  ASSERT_EQ(opened_files.size(), 1u);

  // The closed file must be reported under its compressed name
  const std::string closed_filename = fs::path(closed_files[0]).filename().generic_string();
  EXPECT_TRUE(path_match_expected_compressed_file_regex(closed_filename)) <<
    "Closed file '" << closed_filename << "' is not the compressed file";
  EXPECT_TRUE(file_counter_at_start(closed_filename, 0));

  EXPECT_EQ(fs::path(opened_files[0]).parent_path().generic_string(),
            fs::path(new_uri).generic_string());
  EXPECT_EQ(fs::path(opened_files[0]).filename().generic_string().find("0_" + new_bag_dir + "_"),
            0u);

  writer_->close();
}

TEST_F(SequentialCompressionWriterTest,
  circular_logging_limits_number_of_files_by_max_bag_files_with_file_compression)
{
  const uint64_t max_bagfile_size = 3;   // split frequently
  const uint64_t max_bag_files = 3;      // retain at most 3 files
  const int message_count = 40;

  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::FILE,
    0,
    1,
    kDefaultCompressionQueueThreadsPriority
  };

  initializeFakeFileStorage();
  initializeWriter(compression_options);

  tmp_dir_storage_options_.max_cache_size = 0;
  tmp_dir_storage_options_.max_bagfile_size = max_bagfile_size;
  tmp_dir_storage_options_.max_bag_files = max_bag_files;

  writer_->open(tmp_dir_storage_options_);
  writer_->create_topic({0u, "test_topic", "test_msgs/BasicTypes", "", {}, ""});

  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = "test_topic";
  for (int i = 0; i < message_count; ++i) {
    writer_->write(message);
  }
  writer_.reset();

  ASSERT_LE(intercepted_write_metadata_.files.size(), max_bag_files);
  ASSERT_EQ(
    intercepted_write_metadata_.files.size(),
    intercepted_write_metadata_.relative_file_paths.size());

  // Only the files listed in the metadata shall be left on disk, in their compressed form.
  const auto bag_dir = fs::path(tmp_dir_storage_options_.uri);
  std::vector<std::string> files_on_disk;
  for (const auto & entry : fs::directory_iterator(bag_dir)) {
    files_on_disk.push_back(entry.path().filename().generic_string());
  }
  EXPECT_THAT(
    files_on_disk, UnorderedElementsAreArray(intercepted_write_metadata_.relative_file_paths));
  for (const auto & file : files_on_disk) {
    EXPECT_EQ(fs::path(file).extension().generic_string(), ".fake_comp") << file;
  }
}

TEST_F(SequentialCompressionWriterTest, snapshot_writes_to_new_file_with_file_compression)
{
  tmp_dir_storage_options_.max_bagfile_size = 0;
  tmp_dir_storage_options_.max_cache_size = 700;
  tmp_dir_storage_options_.snapshot_mode = true;

  initializeFakeFileStorage();
  // Expect a single write_messages call when the snapshot is triggered
  EXPECT_CALL(*storage_,
              write_messages(An<const rosbag2_storage::SerializedBagMessages &>())).Times(1);

  rosbag2_compression::CompressionOptions compression_options {
    DefaultTestCompressor,
    rosbag2_compression::CompressionMode::FILE,
    1,
    1,
    kDefaultCompressionQueueThreadsPriority
  };
  initializeWriter(compression_options);

  std::vector<std::string> closed_files;
  std::vector<std::string> opened_files;
  rosbag2_cpp::bag_events::WriterEventCallbacks callbacks;
  callbacks.write_split_callback =
    [&closed_files, &opened_files](rosbag2_cpp::bag_events::BagSplitInfo & info) {
      closed_files.emplace_back(info.closed_file);
      opened_files.emplace_back(info.opened_file);
    };
  writer_->add_event_callbacks(callbacks);

  std::string rmw_format = "rmw_format";

  std::string msg_content = "Hello";
  auto msg_length = msg_content.length();
  auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  message->topic_name = "test_topic";
  message->serialized_data =
    rosbag2_storage::make_serialized_message(msg_content.c_str(), msg_length);

  writer_->open(tmp_dir_storage_options_, {rmw_format, rmw_format});
  writer_->create_topic({0u, "test_topic", "test_msgs/BasicTypes", "", {}, ""});

  for (size_t i = 0; i < 100; i++) {
    writer_->write(message);
  }
  writer_->take_snapshot();
  writer_->close();

  EXPECT_THAT(closed_files.size(), 2);
  EXPECT_THAT(opened_files.size(), 2);

  if (!((closed_files.size() == opened_files.size()) && (opened_files.size() == 2))) {
    // Output debug info
    for (size_t i = 0; i < opened_files.size(); i++) {
      std::cout << "opened_file[" << i << "] = '" << opened_files[i] <<
        "'; closed_file[" << i << "] = '" << closed_files[i] << "';" << std::endl;
    }
  }

  ASSERT_EQ(opened_files.size(), 2);
  ASSERT_EQ(closed_files.size(), 2);

  for (size_t i = 0; i < 2; i++) {
    // Verify closed file format
    fs::path closed_path(closed_files[i]);
    std::string closed_filename = closed_path.filename().generic_string();
    EXPECT_TRUE(path_match_expected_compressed_file_regex(closed_filename)) <<
      "Closed file '" << closed_filename << "' does not match expected pattern for file " << i;
    EXPECT_TRUE(file_counter_at_start(closed_filename, i));

    // Verify opened file format
    if (i == 1) {
      // The last opened file shall be empty string when we do "writer->close();"
      EXPECT_EQ(opened_files[i], "") << "i = " << i;
    } else {
      fs::path opened_path(opened_files[i]);
      std::string opened_filename = opened_path.filename().generic_string();
      EXPECT_TRUE(path_match_expected_file_regex(opened_filename)) <<
        "Opened file '" << opened_filename << "' does not match expected pattern for file " << i;
      EXPECT_TRUE(file_counter_at_start(opened_filename, i + 1));
    }
  }
}

INSTANTIATE_TEST_SUITE_P(
  SequentialCompressionWriterTestQueueSizes,
  SequentialCompressionWriterTest,
  ::testing::Values(
    0ul, 5ul
));
