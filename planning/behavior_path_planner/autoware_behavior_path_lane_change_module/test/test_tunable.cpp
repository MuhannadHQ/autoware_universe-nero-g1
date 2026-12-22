// Copyright 2026 Nero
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

// Every tunable of the decision classes says what it is and what it may be.

#include "autoware/behavior_path_lane_change_module/manager.hpp"
#include "autoware_test_utils/autoware_test_utils.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

using autoware::behavior_path_planner::LaneChangeModuleManager;
using autoware::test_utils::get_absolute_path_to_config;

class TunableTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }

  /// The planner node with the module's own yaml, and `overrides` on top.
  static rclcpp::Node make_node(const std::vector<rclcpp::Parameter> & overrides = {})
  {
    rclcpp::NodeOptions options;
    autoware::test_utils::updateNodeOptions(
      options, {get_absolute_path_to_config("autoware_test_utils", "test_common.param.yaml"),
                get_absolute_path_to_config(
                  "autoware_behavior_path_lane_change_module", "lane_change.param.yaml")});
    options.parameter_overrides(overrides);
    return rclcpp::Node("test_tunable", options);
  }

  /// The parameters of the decision classes begin like this; the others are upstream's.
  const std::vector<std::string> groups_{
    "angled_before_turn.",
    "cancel.firm_return.",
    "cancel.gentle_return.",
    "decision_trace.",
    "finish_before_next_change.",
    "gap_decision.",
    "gentle_shape.",
    "hidden_lane.",
    "lean.",
    "missed_change.",
    "parked_car_margin",
    "passed_object_margin",
    "passing_car.",
    "rear_view.",
    "standing_car_margin",
    "start_zone.",
    "trajectory.slow_changing_velocity",
    "waiting."};
};

TEST_F(TunableTest, eachOneIsDescribedAndTheYamlIsInsideItsLimits)
{
  auto node = make_node();
  ASSERT_NO_THROW(LaneChangeModuleManager::set_params(&node, node.get_name()));
  const auto names = node.list_parameters({"lane_change"}, 10).names;
  for (const auto & group : groups_) {
    int described = 0;
    for (const auto & name : names) {
      if (name.rfind("lane_change." + group, 0) != 0) continue;
      ++described;
      const auto descriptor = node.describe_parameter(name);
      EXPECT_FALSE(descriptor.description.empty()) << name;
      if (node.get_parameter(name).get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) continue;
      ASSERT_EQ(descriptor.floating_point_range.size(), 1U) << name;
      const auto & range = descriptor.floating_point_range.front();
      EXPECT_LT(range.from_value, range.to_value) << name;
      EXPECT_EQ(descriptor.description.back(), ']') << name;  // the unit
    }
    EXPECT_GT(described, 0) << group;
  }
}

TEST_F(TunableTest, aValueOutsideItsLimitsDoesNotStart)
{
  using rclcpp::exceptions::InvalidParameterValueException;
  const std::vector<rclcpp::Parameter> wrong{
    {"lane_change.gap_decision.safe_time", -0.5},
    {"lane_change.gap_decision.start.follower_brake", 50.0},
    {"lane_change.passing_car.finish.lateral_jerk", 0.0},
    {"lane_change.gentle_shape.max_headings", std::vector<double>{5.0, 700.0}}};
  for (const auto & parameter : wrong) {
    auto node = make_node({parameter});
    EXPECT_THROW(
      LaneChangeModuleManager::set_params(&node, node.get_name()), InvalidParameterValueException)
      << parameter.get_name();
  }
}
