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

#include <cstddef>
#include <sstream>
#include <string>
#include <vector>

#include "rcl/graph.h"
#include "rcl/types.h"
#include "rclcpp/duration.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/qos.hpp"
#include "rcutils/allocator.h"
#include "rmw/time.h"
#include "rmw/topic_endpoint_info.h"
#include "rmw/types.h"

#include "rosbag2_storage/qos.hpp"
#include "yaml-cpp/yaml.h"

TEST(TestQoS, serialization)
{
  rosbag2_storage::Rosbag2QoS expected_qos;
  YAML::Node offered_qos_profiles;
  offered_qos_profiles.push_back(expected_qos);

  std::string serialized = YAML::Dump(offered_qos_profiles);
  YAML::Node loaded_node = YAML::Load(serialized);
  auto deserialized_profiles = loaded_node.as<std::vector<rosbag2_storage::Rosbag2QoS>>();
  ASSERT_EQ(deserialized_profiles.size(), 1u);

  rosbag2_storage::Rosbag2QoS actual_qos = deserialized_profiles[0];
  EXPECT_EQ(actual_qos, expected_qos);
}

TEST(TestQoS, partial_profile_keeps_other_values)
{
  // Policies that are not in the profile keep the values of the QoS it is decoded into
  YAML::Node node = YAML::Load(
    "history: keep_last\n"
    "depth: 5\n"
    "reliability: best_effort\n");
  rosbag2_storage::Rosbag2QoS qos = node.as<rosbag2_storage::Rosbag2QoS>();
  rosbag2_storage::Rosbag2QoS expected;
  expected.keep_last(5).best_effort();
  EXPECT_EQ(qos, expected);

  node = YAML::Load("durability: transient_local\n");
  qos = node.as<rosbag2_storage::Rosbag2QoS>();
  expected = rosbag2_storage::Rosbag2QoS{};
  expected.transient_local();
  EXPECT_EQ(qos, expected);
}

TEST(TestQoS, supports_version_4)
{
  // This test shows how this data looks at the time of introduction
  // Bags created by this version of rosbag2 look like this and must be able to be read
  std::string serialized_profiles =
    "- history: 1\n"
    "  depth: 10\n"
    "  reliability: 1\n"
    "  durability: 2\n"
    "  deadline:\n"
    "    sec: 0\n"
    "    nsec: 0\n"
    "  lifespan:\n"
    "    sec: 0\n"
    "    nsec: 0\n"
    "  liveliness: 0\n"
    "  liveliness_lease_duration:\n"
    "    sec: 0\n"
    "    nsec: 0\n"
    "  avoid_ros_namespace_conventions: false\n";

  YAML::Node loaded_node = YAML::Load(serialized_profiles);
  // Intentionally use loaded_node.as<..> to make sure that old format will be automatically
  // detected and properly decoded by yaml parser.
  auto deserialized_profiles = loaded_node.as<std::vector<rosbag2_storage::Rosbag2QoS>>();
  ASSERT_EQ(deserialized_profiles.size(), 1u);
  auto actual_qos = deserialized_profiles[0].get_rmw_qos_profile();

  rmw_time_t zerotime{0, 0};
  // Explicitly set up the same QoS profile in case defaults change
  auto expected_qos = rosbag2_storage::Rosbag2QoS{}
  .default_history()
  .reliable()
  .durability_volatile()
  .deadline(zerotime)
  .lifespan(zerotime)
  .liveliness(RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT)
  .liveliness_lease_duration(zerotime).get_rmw_qos_profile();

  EXPECT_EQ(actual_qos.reliability, expected_qos.reliability);
  EXPECT_EQ(actual_qos.durability, expected_qos.durability);
}

TEST(TestQoS, to_rclcpp_qos_vector_tolerates_unknown_format)
{
  // QoS profiles in a format unknown to this version (e.g. written by a newer rosbag2)
  // must not throw, but fall back to an empty vector
  const std::string serialized_profiles =
    "- history: unknown\n"
    "  depth: 0\n"
    "  reliability: reliable\n"
    "  durability: transient_local\n"
    "  deadline: infinite\n";

  std::vector<rclcpp::QoS> profiles;
  ASSERT_NO_THROW(profiles = rosbag2_storage::to_rclcpp_qos_vector(serialized_profiles, 9));
  EXPECT_TRUE(profiles.empty());
}

TEST(TestQoS, detect_new_qos_fields)
{
  // By trying to construct a profile explicitly by fields, the build fails if policies are added
  // This build failure indicates that we need to update QoS serialization in rosbag2_transport
  rmw_time_t notime{0, 0};
  rmw_qos_profile_t profile{
    RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT,
    10,
    RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT,
    RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT,
    notime,
    notime,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    notime,
    false,
  };
  EXPECT_EQ(profile.history, RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT);  // fix "unused variable"
}

TEST(TestQoS, translates_bad_infinity_values)
{
  // Copied from hidden symbols in qos.cpp
  const rmw_time_t bad_infinities[3] {
    rmw_time_from_nsec(0x7FFFFFFFFFFFFFFFll),  // cyclone
    {0x7FFFFFFFll, 0xFFFFFFFFll},  // fastrtps
    {0x7FFFFFFFll, 0x7FFFFFFFll}  // connext
  };
  rmw_time_t infinity = RMW_DURATION_INFINITE;
  const auto expected_qos = rosbag2_storage::Rosbag2QoS{}
  .default_history()
  .reliable()
  .durability_volatile()
  .deadline(infinity)
  .lifespan(infinity)
  .liveliness(RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT)
  .liveliness_lease_duration(infinity)
  .get_rmw_qos_profile();

  for (const auto & infinity : bad_infinities) {
    std::ostringstream serialized_profile;
    serialized_profile <<
      "history: system_default\n"
      "depth: 10\n"
      "reliability: reliable\n"
      "durability: volatile\n"
      "deadline:\n"
      "  sec: " << infinity.sec << "\n"
      "  nsec: " << infinity.nsec << "\n"
      "lifespan:\n"
      "  sec: " << infinity.sec << "\n"
      "  nsec: " << infinity.nsec << "\n"
      "liveliness: system_default\n"
      "liveliness_lease_duration:\n"
      "  sec: " << infinity.sec << "\n"
      "  nsec: " << infinity.nsec << "\n"
      "avoid_ros_namespace_conventions: false\n";
    const YAML::Node loaded_node = YAML::Load(serialized_profile.str());
    const auto deserialized_profile = loaded_node.as<rosbag2_storage::Rosbag2QoS>();
    const auto actual_qos = deserialized_profile.get_rmw_qos_profile();
    EXPECT_TRUE(rmw_time_equal(actual_qos.lifespan, expected_qos.lifespan));
    EXPECT_TRUE(rmw_time_equal(actual_qos.deadline, expected_qos.deadline));
    EXPECT_TRUE(
      rmw_time_equal(
        actual_qos.liveliness_lease_duration, expected_qos.liveliness_lease_duration));
  }
}

class AdaptiveQoSTest : public ::testing::Test
{
public:
  using Rosbag2QoS = rosbag2_storage::Rosbag2QoS;
  AdaptiveQoSTest() = default;

  rclcpp::TopicEndpointInfo make_endpoint(const rclcpp::QoS & qos)
  {
    auto allocator = rcutils_get_default_allocator();
    rcl_topic_endpoint_info_t info = rmw_get_zero_initialized_topic_endpoint_info();
    rcl_ret_t ret = rmw_topic_endpoint_info_set_node_name(&info, "some_node_name", &allocator);
    ret |= rmw_topic_endpoint_info_set_node_namespace(&info, "some_node_namespace", &allocator);
    ret |= rmw_topic_endpoint_info_set_topic_type(&info, "some_topic_type", &allocator);
    ret |= rmw_topic_endpoint_info_set_endpoint_type(&info, RMW_ENDPOINT_PUBLISHER);
    ret |= rmw_topic_endpoint_info_set_qos_profile(&info, &qos.get_rmw_qos_profile());
    EXPECT_EQ(ret, RCL_RET_OK);
    rclcpp::TopicEndpointInfo endpoint(info);
    EXPECT_EQ(rmw_topic_endpoint_info_fini(&info, &allocator), RMW_RET_OK);
    return endpoint;
  }

  void add_endpoint(const rclcpp::QoS & qos)
  {
    endpoints_.push_back(make_endpoint(qos));
  }

  const std::string topic_name_{"/topic"};
  std::vector<rclcpp::TopicEndpointInfo> endpoints_{};
  const Rosbag2QoS default_offer_{};
  const Rosbag2QoS default_request_{};
};

TEST_F(AdaptiveQoSTest, adapt_request_empty_returns_default)
{
  auto adapted_request = Rosbag2QoS::adapt_request_to_offers(topic_name_, endpoints_);
  EXPECT_EQ(default_request_, adapted_request);
}

TEST_F(AdaptiveQoSTest, adapt_request_single_offer_returns_same_values)
{
  // Set up this offer to use nondefault reliability and durability,
  // expect to see those values in the output
  auto nondefault_offer = Rosbag2QoS{}.best_effort().transient_local();
  nondefault_offer.keep_last(115);
  add_endpoint(nondefault_offer);

  auto adapted_request = Rosbag2QoS::adapt_request_to_offers(topic_name_, endpoints_);

  auto expected = nondefault_offer.get_rmw_qos_profile();
  auto actual = adapted_request.get_rmw_qos_profile();
  EXPECT_EQ(expected.reliability, actual.reliability);
  EXPECT_EQ(expected.durability, actual.durability);
  EXPECT_EQ(expected.depth, actual.depth);
}

TEST_F(AdaptiveQoSTest, adapt_request_multiple_similar_offers_returns_same_values)
{
  auto nondefault_offer = Rosbag2QoS{}.best_effort().transient_local();
  const size_t num_endpoints{3};
  for (size_t i = 0; i < num_endpoints; i++) {
    add_endpoint(nondefault_offer);
  }

  auto adapted_request = Rosbag2QoS::adapt_request_to_offers(topic_name_, endpoints_);

  auto expected = nondefault_offer.get_rmw_qos_profile();
  auto actual = adapted_request.get_rmw_qos_profile();
  EXPECT_EQ(expected.reliability, actual.reliability);
  EXPECT_EQ(expected.durability, actual.durability);
}

TEST_F(AdaptiveQoSTest, adapt_request_mixed_reliability_offers_return_best_effort)
{
  add_endpoint(Rosbag2QoS{}.best_effort());
  add_endpoint(Rosbag2QoS{}.reliable());
  auto adapted_request = Rosbag2QoS::adapt_request_to_offers(topic_name_, endpoints_);
  EXPECT_EQ(
    adapted_request.get_rmw_qos_profile().reliability, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
}

TEST_F(AdaptiveQoSTest, adapt_request_mixed_durability_offers_return_volatile)
{
  add_endpoint(Rosbag2QoS{}.transient_local());
  add_endpoint(Rosbag2QoS{}.durability_volatile());
  auto adapted_request = Rosbag2QoS::adapt_request_to_offers(topic_name_, endpoints_);
  EXPECT_EQ(adapted_request.get_rmw_qos_profile().durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

TEST_F(AdaptiveQoSTest, adapt_offer_empty_returns_default)
{
  auto adapted_offer = Rosbag2QoS::adapt_offer_to_recorded_offers(topic_name_, {});
  EXPECT_EQ(adapted_offer, default_offer_);
}

TEST_F(AdaptiveQoSTest, adapt_offer_single_offer_returns_same_values)
{
  // Set up this offer to use nondefault reliability and durability,
  // expect to see those values in the output
  auto nondefault_offer = Rosbag2QoS{Rosbag2QoS{}.best_effort().transient_local()};
  std::vector<Rosbag2QoS> offers = {nondefault_offer};

  auto adapted_offer = Rosbag2QoS::adapt_offer_to_recorded_offers(topic_name_, offers);
  EXPECT_EQ(nondefault_offer, adapted_offer);
}

TEST_F(AdaptiveQoSTest, adapt_offer_multiple_offers_with_same_settings_return_identical)
{
  auto nondefault_offer = Rosbag2QoS{Rosbag2QoS{}.best_effort().transient_local()};
  auto adapted_offer = Rosbag2QoS::adapt_offer_to_recorded_offers(
    topic_name_, {nondefault_offer, nondefault_offer, nondefault_offer});
  EXPECT_EQ(nondefault_offer, adapted_offer);
}

TEST_F(AdaptiveQoSTest, adapt_offer_mixed_compatibility_returns_default)
{
  // When the offers have mixed values for policies that affect compatibility,
  // it should fall back to the default.
  std::vector<Rosbag2QoS> offers = {
    Rosbag2QoS{Rosbag2QoS{}.best_effort()},
    Rosbag2QoS{Rosbag2QoS{}.reliable()},
  };
  auto adapted_offer = Rosbag2QoS::adapt_offer_to_recorded_offers(topic_name_, offers);
  EXPECT_EQ(adapted_offer, default_offer_);
}

TEST_F(AdaptiveQoSTest, adapt_offer_mixed_non_compatibility_returns_first)
{
  // Some QoS policies don't affect compatibility, so even if their values are mixed we should
  // receive the first value.
  rclcpp::Duration nonstandard_duration(12, 34);
  size_t nonstandard_history{20};
  std::vector<Rosbag2QoS> offers = {
    Rosbag2QoS{Rosbag2QoS{}.lifespan(nonstandard_duration)},
    Rosbag2QoS{Rosbag2QoS{}.keep_last(nonstandard_history)},
  };
  auto adapted_offer = Rosbag2QoS::adapt_offer_to_recorded_offers(topic_name_, offers);
  EXPECT_EQ(adapted_offer, offers[0]);
}

TEST_F(AdaptiveQoSTest, adapt_request_uses_maximum_depth)
{
  add_endpoint(Rosbag2QoS{}.keep_last(10));
  add_endpoint(Rosbag2QoS{}.keep_last(20));
  auto adapted_request = Rosbag2QoS::adapt_request_to_offers(topic_name_, endpoints_);
  EXPECT_EQ(adapted_request.get_rmw_qos_profile().depth, 20u);
}

TEST_F(AdaptiveQoSTest, adapt_request_uses_keep_all_if_depth_zero)
{
  add_endpoint(Rosbag2QoS{}.keep_last(0));
  add_endpoint(Rosbag2QoS{}.keep_last(0));
  auto adapted_request = Rosbag2QoS::adapt_request_to_offers(topic_name_, endpoints_);
  EXPECT_EQ(adapted_request.get_rmw_qos_profile().history, RMW_QOS_POLICY_HISTORY_KEEP_ALL);
}
