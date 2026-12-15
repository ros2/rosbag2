// Copyright 2021 DCS Corporation, All Rights Reserved.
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

#include <gmock/gmock.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rcpputils/asserts.hpp"

#include "rosbag2_cpp/readers/sequential_reader.hpp"
#include "rosbag2_cpp/reindexer.hpp"
#include "rosbag2_cpp/writer.hpp"

#include "rosbag2_storage/bag_metadata.hpp"
#include "rosbag2_storage/metadata_io.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_storage/topic_metadata.hpp"
#include "rosbag2_storage/message_definition.hpp"

#include "rosbag2_test_common/temporary_directory_fixture.hpp"
#include "rosbag2_test_common/tested_storage_ids.hpp"

#include "std_msgs/msg/string.hpp"

using namespace testing;  // NOLINT
using namespace rosbag2_test_common;  // NOLINT

namespace fs = std::filesystem;

class ReindexTestFixture : public ParametrizedTemporaryDirectoryFixture
{
public:
  void SetUp() override
  {
    auto bag_name = get_test_name() + "_" + GetParam();
    root_bag_path_ = fs::path(temporary_dir_path_) / bag_name;
  }

  void TearDown() override
  {
    fs::remove_all(root_bag_path_);
  }

  std::string get_test_name() const
  {
    const auto * test_info = UnitTest::GetInstance()->current_test_info();
    std::string test_name = test_info->name();
    // Replace any slashes in the test name, since it is used in paths
    std::replace(test_name.begin(), test_name.end(), '/', '_');
    return test_name;
  }

  void create_test_bag(int messages_per_file, int num_files)
  {
    {
      rosbag2_cpp::Writer writer;
      rosbag2_storage::StorageOptions storage_options;
      storage_options.storage_id = GetParam();
      storage_options.uri = root_bag_path_.string();
      storage_options.custom_data["name"] = "value";
      writer.open(storage_options);
      rosbag2_storage::TopicMetadata topic;
      topic.name = "/test_topic";
      topic.type = "std_msgs/msg/String";
      topic.type_description_hash = "type_hash_msg_string";
      writer.create_topic(topic);

      std_msgs::msg::String msg;
      rclcpp::Time stamp;
      auto dt = rclcpp::Duration::from_nanoseconds(10 * 1000 * 1000);

      for (int file_i = 0; file_i < num_files; file_i++) {
        for (int msg_i = 0; msg_i < messages_per_file; msg_i++) {
          std::stringstream ss;
          ss << "file" << file_i << "msg" << msg_i;
          msg.data = ss.str();
          writer.write(msg, topic.name, stamp);
          stamp += dt;
        }
        writer.split_bagfile();
      }
    }

    rosbag2_storage::MetadataIo metadata_io;
    original_metadata_ = metadata_io.read_metadata(root_bag_path_.generic_string());
    fs::remove(root_bag_path_ / "metadata.yaml");
  }

  fs::path root_bag_path_;
  rosbag2_storage::BagMetadata original_metadata_;
};

TEST_P(ReindexTestFixture, test_multiple_files) {
  create_test_bag(16, 3);

  rosbag2_storage::MetadataIo metadata_io{};
  rosbag2_cpp::Reindexer reindexer{};


  rosbag2_storage::StorageOptions storage_options{};
  storage_options.uri = root_bag_path_.string();

  ASSERT_FALSE(metadata_io.metadata_file_exists(root_bag_path_.string()));
  reindexer.reindex(storage_options);
  ASSERT_TRUE(metadata_io.metadata_file_exists(root_bag_path_.string()));

  auto generated_metadata = metadata_io.read_metadata(root_bag_path_.string());
  auto target_metadata = original_metadata_;

  EXPECT_EQ(generated_metadata.storage_identifier, GetParam());
  EXPECT_EQ(generated_metadata.version, target_metadata.version);
  EXPECT_EQ(generated_metadata.ros_distro, target_metadata.ros_distro);
  EXPECT_EQ(generated_metadata.custom_data, target_metadata.custom_data);

  for (const auto & gen_rel_path : generated_metadata.relative_file_paths) {
    EXPECT_TRUE(
      std::find(
        target_metadata.relative_file_paths.begin(),
        target_metadata.relative_file_paths.end(),
        gen_rel_path) != target_metadata.relative_file_paths.end());
  }

  EXPECT_EQ(generated_metadata.message_count, target_metadata.message_count);

  // Reindexer can only reconstruct topics that had messages, so not all topics may exist
  for (const auto & gen_topic : generated_metadata.topics_with_message_count) {
    EXPECT_TRUE(
      std::find_if(
        target_metadata.topics_with_message_count.begin(),
        target_metadata.topics_with_message_count.end(),
        [&gen_topic](rosbag2_storage::TopicInformation & t) {
          // *INDENT-OFF*
          return (t.topic_metadata.name == gen_topic.topic_metadata.name) &&
                 (t.message_count == gen_topic.message_count) &&
                 (t.topic_metadata.offered_qos_profiles ==
                 gen_topic.topic_metadata.offered_qos_profiles) &&
                 (t.topic_metadata.type == gen_topic.topic_metadata.type);
          // *INDENT-ON*
        }
      ) != target_metadata.topics_with_message_count.end()
    );
  }
}

TEST_P(ReindexTestFixture, test_single_unnumbered_file) {
  create_test_bag(10, 1);

  // create_test_bag calls split_bagfile() after the last file, leaving a trailing empty file
  ASSERT_GE(original_metadata_.relative_file_paths.size(), 1u);
  for (size_t i = 1; i < original_metadata_.relative_file_paths.size(); ++i) {
    fs::remove(root_bag_path_ / original_metadata_.relative_file_paths[i]);
  }
  auto original_file = root_bag_path_ / original_metadata_.relative_file_paths[0];
  auto renamed_filename = "renamed_bag" + original_file.extension().string();
  fs::rename(original_file, root_bag_path_ / renamed_filename);

  // Add an unrelated non-storage file to ensure it is skipped gracefully
  {
    std::ofstream notes(root_bag_path_ / "notes.txt");
    notes << "not a bag file";
  }

  rosbag2_storage::MetadataIo metadata_io{};
  rosbag2_cpp::Reindexer reindexer{};
  rosbag2_storage::StorageOptions storage_options{};
  storage_options.uri = root_bag_path_.string();

  ASSERT_FALSE(metadata_io.metadata_file_exists(root_bag_path_.string()));
  reindexer.reindex(storage_options);
  ASSERT_TRUE(metadata_io.metadata_file_exists(root_bag_path_.string()));

  auto generated_metadata = metadata_io.read_metadata(root_bag_path_.string());
  EXPECT_EQ(generated_metadata.storage_identifier, GetParam());
  EXPECT_EQ(generated_metadata.relative_file_paths, std::vector<std::string>{renamed_filename});
  EXPECT_EQ(generated_metadata.message_count, original_metadata_.message_count);
}

TEST_P(ReindexTestFixture, test_multiple_unnumbered_files_ordered_by_start_time) {
  create_test_bag(10, 3);

  ASSERT_GE(original_metadata_.relative_file_paths.size(), 3u);
  for (size_t i = 3; i < original_metadata_.relative_file_paths.size(); ++i) {
    fs::remove(root_bag_path_ / original_metadata_.relative_file_paths[i]);
  }
  // Rename files in reverse alphabetical order relative to their chronological order
  std::vector<std::string> renamed_names;
  const std::vector<std::string> prefixes = {"c_first", "b_second", "a_third"};
  for (size_t i = 0; i < 3; ++i) {
    auto original_file = root_bag_path_ / original_metadata_.relative_file_paths[i];
    auto new_name = prefixes[i] + original_file.extension().string();
    fs::rename(original_file, root_bag_path_ / new_name);
    renamed_names.push_back(new_name);
  }

  rosbag2_storage::MetadataIo metadata_io{};
  rosbag2_cpp::Reindexer reindexer{};
  rosbag2_storage::StorageOptions storage_options{};
  storage_options.uri = root_bag_path_.string();

  reindexer.reindex(storage_options);
  ASSERT_TRUE(metadata_io.metadata_file_exists(root_bag_path_.string()));

  auto generated_metadata = metadata_io.read_metadata(root_bag_path_.string());
  EXPECT_EQ(generated_metadata.storage_identifier, GetParam());
  EXPECT_EQ(generated_metadata.relative_file_paths, renamed_names);
  EXPECT_EQ(generated_metadata.message_count, original_metadata_.message_count);
}

TEST_P(ReindexTestFixture, test_no_valid_storage_files_throws) {
  fs::create_directories(root_bag_path_);
  {
    std::ofstream notes(root_bag_path_ / "notes.txt");
    notes << "not a bag file";
  }

  rosbag2_cpp::Reindexer reindexer{};
  rosbag2_storage::StorageOptions storage_options{};
  storage_options.uri = root_bag_path_.string();

  EXPECT_THROW(reindexer.reindex(storage_options), std::runtime_error);
}

TEST_F(TemporaryDirectoryFixture, test_mixed_storage_formats_not_merged) {
  auto mcap_dir = fs::path(temporary_dir_path_) / "src_mcap";
  auto sqlite_dir = fs::path(temporary_dir_path_) / "src_sqlite";
  auto mixed_dir = fs::path(temporary_dir_path_) / "mixed_bag";
  fs::create_directories(mixed_dir);

  auto write_single_bag = [](const fs::path & dir, const std::string & storage_id, int count) {
      rosbag2_cpp::Writer writer;
      rosbag2_storage::StorageOptions opts;
      opts.storage_id = storage_id;
      opts.uri = dir.string();
      writer.open(opts);
      rosbag2_storage::TopicMetadata topic;
      topic.name = "/test_topic";
      topic.type = "std_msgs/msg/String";
      writer.create_topic(topic);
      std_msgs::msg::String msg;
      msg.data = storage_id;
      rclcpp::Time stamp(1000, 0);
      for (int i = 0; i < count; ++i) {
        writer.write(msg, topic.name, stamp);
        stamp += rclcpp::Duration::from_nanoseconds(10 * 1000 * 1000);
      }
    };

  write_single_bag(mcap_dir, "mcap", 5);
  write_single_bag(sqlite_dir, "sqlite3", 7);

  rosbag2_storage::MetadataIo metadata_io{};
  auto mcap_meta = metadata_io.read_metadata(mcap_dir.string());
  auto sqlite_meta = metadata_io.read_metadata(sqlite_dir.string());
  ASSERT_EQ(mcap_meta.relative_file_paths.size(), 1u);
  ASSERT_EQ(sqlite_meta.relative_file_paths.size(), 1u);

  fs::copy_file(mcap_dir / mcap_meta.relative_file_paths[0], mixed_dir / "a_rec.mcap");
  fs::copy_file(sqlite_dir / sqlite_meta.relative_file_paths[0], mixed_dir / "b_rec.db3");

  // Auto-detect picks first valid file's storage format (mcap) and skips sqlite3
  {
    rosbag2_cpp::Reindexer reindexer{};
    rosbag2_storage::StorageOptions opts{};
    opts.uri = mixed_dir.string();
    reindexer.reindex(opts);
    auto meta = metadata_io.read_metadata(mixed_dir.string());
    EXPECT_EQ(meta.storage_identifier, "mcap");
    EXPECT_EQ(meta.relative_file_paths, std::vector<std::string>{"a_rec.mcap"});
    EXPECT_EQ(meta.message_count, 5u);
    fs::remove(mixed_dir / "metadata.yaml");
  }

  // Explicit storage_id = "sqlite3" keeps only sqlite3 and skips mcap
  {
    rosbag2_cpp::Reindexer reindexer{};
    rosbag2_storage::StorageOptions opts{};
    opts.uri = mixed_dir.string();
    opts.storage_id = "sqlite3";
    reindexer.reindex(opts);
    auto meta = metadata_io.read_metadata(mixed_dir.string());
    EXPECT_EQ(meta.storage_identifier, "sqlite3");
    EXPECT_EQ(meta.relative_file_paths, std::vector<std::string>{"b_rec.db3"});
    EXPECT_EQ(meta.message_count, 7u);
  }
}

INSTANTIATE_TEST_SUITE_P(
  ParametrizedReindexerTests,
  ReindexTestFixture,
  ValuesIn(rosbag2_test_common::kTestedStorageIDs)
);
