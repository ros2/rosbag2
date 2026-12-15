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

#include <gmock/gmock.h>

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_cpp/readers/sequential_reader.hpp"

#include "rosbag2_storage/bag_metadata.hpp"
#include "rosbag2_storage/serialized_bag_message.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_storage/topic_metadata.hpp"

#include "mock_converter_factory.hpp"
#include "mock_metadata_io.hpp"
#include "mock_storage.hpp"
#include "mock_storage_factory.hpp"

using namespace testing;  // NOLINT
namespace fs = std::filesystem;

class MultifileReaderTest : public Test
{
public:
  MultifileReaderTest()
  : storage_(std::make_shared<NiceMock<MockStorage>>()),
    converter_factory_(std::make_shared<StrictMock<MockConverterFactory>>()),
    storage_serialization_format_("rmw1_format"),
    storage_uri_(fs::temp_directory_path().generic_string()),
    relative_path_1_("some_relative_path_1"),
    relative_path_2_("some_relative_path_2"),
    absolute_path_1_((fs::path(storage_uri_) / "some/folder").generic_string()),
    default_storage_options_({storage_uri_, ""})
  {}

  virtual void init()
  {
    auto metadata = get_metadata();

    auto topic_with_type = rosbag2_storage::TopicMetadata{
      0u, "topic", "test_msgs/BasicTypes", storage_serialization_format_, {}, ""};
    auto topics_and_types = std::vector<rosbag2_storage::TopicMetadata>{topic_with_type};
    metadata.topics_with_message_count.push_back({topic_with_type, 10});

    auto message = std::make_shared<rosbag2_storage::SerializedBagMessage>();
    message->topic_name = topic_with_type.name;

    auto storage_factory = std::make_unique<StrictMock<MockStorageFactory>>();
    auto metadata_io = std::make_unique<NiceMock<MockMetadataIo>>();
    ON_CALL(*metadata_io, read_metadata(_)).WillByDefault(Return(metadata));
    EXPECT_CALL(*metadata_io, metadata_file_exists(_)).WillRepeatedly(Return(true));

    EXPECT_CALL(*storage_, get_all_topics_and_types())
    .Times(AtMost(1)).WillRepeatedly(Return(topics_and_types));
    ON_CALL(*storage_, set_read_order).WillByDefault(Return(true));
    ON_CALL(*storage_, read_next()).WillByDefault(Return(message));
    EXPECT_CALL(*storage_factory, open_read_only(_)).WillRepeatedly(Return(storage_));

    auto sequential_reader = std::make_unique<rosbag2_cpp::readers::SequentialReader>(
      std::move(storage_factory), converter_factory_, std::move(metadata_io));
    reader_ = std::make_unique<rosbag2_cpp::Reader>(std::move(sequential_reader));
  }

  virtual ~MultifileReaderTest() = default;

  virtual rosbag2_storage::BagMetadata get_metadata() const
  {
    rosbag2_storage::BagMetadata metadata;

    metadata.relative_file_paths =
    {relative_path_1_, relative_path_2_, absolute_path_1_};
    metadata.version = 4;

    return metadata;
  }

  std::shared_ptr<NiceMock<MockStorage>> storage_;
  std::shared_ptr<StrictMock<MockConverterFactory>> converter_factory_;
  std::unique_ptr<rosbag2_cpp::Reader> reader_;
  std::string storage_serialization_format_;
  std::string storage_uri_;
  std::string relative_path_1_;
  std::string relative_path_2_;
  std::string absolute_path_1_;
  rosbag2_storage::StorageOptions default_storage_options_;
};

class MultifileReaderTestVersion3 : public MultifileReaderTest
{
public:
  MultifileReaderTestVersion3()
  : MultifileReaderTest()
  {
    relative_path_1_ = "rosbag_name/some_relative_path_1";
    relative_path_2_ = "rosbag_name/some_relative_path_2";
    absolute_path_1_ = (fs::path(storage_uri_) / "some/folder").generic_string();
  }

  rosbag2_storage::BagMetadata get_metadata() const override
  {
    auto metadata = MultifileReaderTest::get_metadata();
    metadata.version = 3;

    return metadata;
  }
};

TEST_F(MultifileReaderTest, has_next_reads_next_file)
{
  init();

  EXPECT_CALL(*storage_, has_next()).Times(5)
  .WillOnce(Return(false))
  .WillOnce(Return(true))
  .WillOnce(Return(false))
  .WillOnce(Return(true))
  .WillOnce(Return(true));
  EXPECT_CALL(*converter_factory_, load_deserializer(storage_serialization_format_)).Times(0);
  EXPECT_CALL(*converter_factory_, load_serializer(storage_serialization_format_)).Times(0);
  reader_->open(default_storage_options_, {"", storage_serialization_format_});

  auto & sr = static_cast<rosbag2_cpp::readers::SequentialReader &>(
    reader_->get_implementation_handle());

  auto resolved_relative_path_1 =
    (fs::path(storage_uri_) / relative_path_1_).generic_string();
  auto resolved_relative_path_2 =
    (fs::path(storage_uri_) / relative_path_2_).generic_string();
  auto resolved_absolute_path_1 =
    fs::path(absolute_path_1_).generic_string();
  EXPECT_EQ(sr.get_current_file(), resolved_relative_path_1);
  reader_->read_next();  // calls has_next false then true
  EXPECT_EQ(sr.get_current_file(), resolved_relative_path_2);
  reader_->has_next();  // calls has_next false then true
  reader_->read_next();  // calls has_next true
  EXPECT_EQ(sr.get_current_file(), resolved_absolute_path_1);
}

TEST_F(MultifileReaderTestVersion3, has_next_reads_next_file_version3)
{
  init();

  EXPECT_CALL(*storage_, has_next()).Times(5)
  .WillOnce(Return(false))
  .WillOnce(Return(true))
  .WillOnce(Return(false))
  .WillOnce(Return(true))
  .WillOnce(Return(true));
  EXPECT_CALL(*converter_factory_, load_deserializer(storage_serialization_format_)).Times(0);
  EXPECT_CALL(*converter_factory_, load_serializer(storage_serialization_format_)).Times(0);
  reader_->open(default_storage_options_, {"", storage_serialization_format_});

  auto & sr = static_cast<rosbag2_cpp::readers::SequentialReader &>(
    reader_->get_implementation_handle());

  // Legacy version <=3 have a parent_path() prefixed in the relative files
  auto resolved_relative_path_1 =
    (fs::path(storage_uri_).parent_path() / relative_path_1_).generic_string();
  auto resolved_relative_path_2 =
    (fs::path(storage_uri_).parent_path() / relative_path_2_).generic_string();
  auto resolved_absolute_path_1 =
    fs::path(absolute_path_1_).generic_string();
  EXPECT_EQ(sr.get_current_file(), resolved_relative_path_1);
  reader_->read_next();  // calls has_next false then true
  EXPECT_EQ(sr.get_current_file(), resolved_relative_path_2);
  reader_->has_next();  // calls has_next false then true
  reader_->read_next();  // calls has_next true
  EXPECT_EQ(sr.get_current_file(), resolved_absolute_path_1);
}

TEST_F(MultifileReaderTest, has_next_throws_if_no_storage)
{
  init();

  EXPECT_ANY_THROW(reader_->has_next());
}

TEST_F(MultifileReaderTest, read_next_throws_if_no_storage)
{
  init();

  EXPECT_ANY_THROW(reader_->read_next());
}

TEST_F(MultifileReaderTest, get_metadata_throws_if_not_open)
{
  init();
  EXPECT_ANY_THROW(reader_->get_metadata());
}

TEST_F(MultifileReaderTest, get_all_topics_and_types_throws_if_not_open)
{
  init();
  EXPECT_ANY_THROW(reader_->get_all_topics_and_types());
}

TEST_F(MultifileReaderTest, get_metadata_returns_metadata_from_io)
{
  init();
  reader_->open(default_storage_options_, {"", storage_serialization_format_});
  const auto & metadata = reader_->get_metadata();
  EXPECT_FALSE(metadata.topics_with_message_count.empty());
}

TEST_F(MultifileReaderTest, get_all_topics_and_types_returns_from_io_metadata)
{
  init();
  reader_->open(default_storage_options_, {"", storage_serialization_format_});
  const auto all_topics_and_types = reader_->get_all_topics_and_types();
  EXPECT_FALSE(all_topics_and_types.empty());
}

TEST(MultifileReaderSeekTest, seek_to_gap_between_files_ends)
{
  // Two files with a gap between them: [10 s, 20 s] and [30 s, 40 s]. Seeking to 25 s used to
  // go forward and back between the two files forever.
  using std::chrono::seconds;
  const std::string uri = fs::temp_directory_path().generic_string();
  const std::string first_file = "first_file";
  const std::string second_file = "second_file";

  rosbag2_storage::BagMetadata bag_metadata;
  bag_metadata.version = 4;
  bag_metadata.relative_file_paths = {first_file, second_file};
  auto topic = rosbag2_storage::TopicMetadata{0u, "topic", "test_msgs/BasicTypes", "cdr", {}, ""};
  bag_metadata.topics_with_message_count.push_back({topic, 2});

  auto file_metadata = [](seconds start) {
      rosbag2_storage::BagMetadata metadata;
      metadata.starting_time =
        std::chrono::time_point<std::chrono::high_resolution_clock>(start);
      metadata.duration = seconds(10);
      return metadata;
    };

  auto storage = std::make_shared<NiceMock<MockStorage>>();
  auto current_uri = std::make_shared<std::string>();
  ON_CALL(*storage, get_all_topics_and_types())
  .WillByDefault(Return(std::vector<rosbag2_storage::TopicMetadata>{topic}));
  ON_CALL(*storage, set_read_order).WillByDefault(Return(true));
  ON_CALL(*storage, get_metadata()).WillByDefault(
    [current_uri, first_file, file_metadata]() {
      const bool first = fs::path(*current_uri).filename() == first_file;
      return file_metadata(first ? seconds(10) : seconds(30));
    });

  auto storage_factory = std::make_unique<NiceMock<MockStorageFactory>>();
  ON_CALL(*storage_factory, open_read_only(_)).WillByDefault(
    [storage, current_uri](const rosbag2_storage::StorageOptions & options) {
      *current_uri = options.uri;
      return storage;
    });
  auto metadata_io = std::make_unique<NiceMock<MockMetadataIo>>();
  ON_CALL(*metadata_io, read_metadata(_)).WillByDefault(Return(bag_metadata));
  ON_CALL(*metadata_io, metadata_file_exists(_)).WillByDefault(Return(true));

  rosbag2_cpp::Reader reader(std::make_unique<rosbag2_cpp::readers::SequentialReader>(
      std::move(storage_factory), std::make_shared<NiceMock<MockConverterFactory>>(),
      std::move(metadata_io)));
  reader.open({uri, ""}, {"", "cdr"});

  const auto gap = std::chrono::duration_cast<std::chrono::nanoseconds>(seconds(25)).count();
  // The reader stays in the second file, whose first message is the first one after 25 s.
  // Each file that is loaded is also seeked to the requested time.
  EXPECT_CALL(*storage, seek(gap)).Times(AtLeast(1));
  reader.seek(gap);
  EXPECT_EQ(fs::path(*current_uri).filename(), second_file);

  // Seeking to the gap from the second file ends in the second file too.
  reader.seek(gap);
  EXPECT_EQ(fs::path(*current_uri).filename(), second_file);
}

TEST_F(MultifileReaderTest, seek_bag)
{
  init();
  reader_->open(default_storage_options_, {"", storage_serialization_format_});
  EXPECT_CALL(*storage_, has_next()).Times(1).WillRepeatedly(Return(false));
  EXPECT_CALL(*storage_, seek(_)).Times(3);
  reader_->seek(9999999999999);
  reader_->has_next();
}
