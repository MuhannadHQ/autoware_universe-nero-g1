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

// The shift pull-out with the car's size and the car's settings (their environment: CMakeLists.txt), started from beside the lane.
// Map: road_shoulder of autoware_test_utils, lanelet 7: straight north, 4.00 m wide, nothing mapped within 3 m of its right edge.

#include "autoware/behavior_path_start_planner_module/shift_pull_out.hpp"
#include "start_planner_test_helper.hpp"

#include <autoware_utils/geometry/geometry.hpp>

#include <gtest/gtest.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

namespace autoware::behavior_path_planner
{
using autoware::behavior_path_planner::testing::StartPlannerTestHelper;

class ShiftPullOutCar : public ::testing::Test
{
protected:
  static constexpr double FRONT = 1.25, REAR = -0.35, HALF = 0.4105;  // the body from base_link [m]
  static constexpr double EDGE_X = 194.0715, CENTRE_X = EDGE_X - 2.0, Y = 150.0;

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    auto options = StartPlannerTestHelper::make_node_options();
    options.append_parameter_override("wheel_base", 0.85)
      .append_parameter_override("wheel_tread", 0.645)
      .append_parameter_override("front_overhang", 0.40)
      .append_parameter_override("rear_overhang", 0.35)
      .append_parameter_override("left_overhang", 0.088)
      .append_parameter_override("right_overhang", 0.088);
    node_ = rclcpp::Node::make_shared("shift_pull_out_car", options);
    auto parameters = StartPlannerParameters::init(*node_);
    planner_ = std::make_shared<ShiftPullOut>(*node_, parameters);
    planner_->setCollisionCheckMargin(1.0);
  }
  void TearDown() override { rclcpp::shutdown(); }

  // right_m: how far right of the lane's middle; toward_deg: the heading, + = toward the lane when the robot stands right of it
  std::optional<PullOutPath> plan(const double right_m, const double toward_deg)
  {
    pose_.position = autoware_utils::create_point(CENTRE_X + right_m, Y, 100.0);
    pose_.orientation = autoware_utils::create_quaternion_from_yaw((90.0 + toward_deg) * M_PI / 180.0);
    auto data = std::make_shared<PlannerData>();
    data->init_parameters(*node_);
    StartPlannerTestHelper::set_odometry(data, pose_);
    StartPlannerTestHelper::set_route(data, 7, 1105);
    debug_ = PlannerDebugData{};
    return planner_->plan(pose_, data->route_handler->getGoalPose(), data, debug_);
  }

  // east is outward here. The outermost corner of the body [m, x]
  static double outermost(const geometry_msgs::msg::Pose & p)
  {
    const double yaw = tf2::getYaw(p.orientation);
    return p.position.x + HALF * std::sin(yaw) + std::max(FRONT * std::cos(yaw), REAR * std::cos(yaw));
  }
  double swing(const PullOutPath & path) const
  {
    double out = 0.0;
    for (const auto & p : path.partial_paths.front().points) {
      if (p.point.pose.position.y < Y - 0.01) continue;
      out = std::max(out, outermost(p.point.pose) - outermost(pose_));
    }
    return out;
  }
  std::string why() const { return debug_.conditions_evaluation.empty() ? "" : debug_.conditions_evaluation.back(); }

  geometry_msgs::msg::Pose pose_;
  PlannerDebugData debug_;
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<ShiftPullOut> planner_;
};

// the customer of 2026-12-30, 14:50: the middle 0.36 m outside the lane, pointing 10.93 deg away, nothing around. The car stood
// there for good with "no path found"
TEST_F(ShiftPullOutCar, OutsideTheLanePointingAwayHasAWayOut)
{
  const auto path = plan(2.36, -10.93);
  ASSERT_TRUE(path.has_value()) << why();
  EXPECT_EQ(why(), "success");
  const auto & first = path->partial_paths.front().points.front().point.pose.position;
  EXPECT_NEAR(first.x, pose_.position.x, 0.01);
  EXPECT_NEAR(first.y, pose_.position.y, 0.01);
  EXPECT_LE(swing(*path), 0.05 + 0.02) << "the body gets farther out than it stood";  // 0.02: the path has a point every metre
}

// the same place, turned toward the lane: a way today and then
TEST_F(ShiftPullOutCar, OutsideTheLanePointingToTheLane)
{
  const auto path = plan(2.36, 5.87);
  ASSERT_TRUE(path.has_value()) << why();
  EXPECT_LE(swing(*path), 0.02);
}

// the body over the right edge, the middle inside, pointing away: refused in the same way
TEST_F(ShiftPullOutCar, BodyOverTheRightEdgePointingAway)
{
  const auto path = plan(1.80, -10.93);
  ASSERT_TRUE(path.has_value()) << why();
  EXPECT_LE(swing(*path), 0.05 + 0.02);
}

// more room never means fewer ways: the same heading from the middle of the lane to 0.36 m outside it. What decides whether the body
// reaches over the edge is its outermost corner: at 10.93 deg the front corner is 0.23 m farther out than half the width. One place a
// case (centimetres right of the middle), because the planner's parameters are declared once per node.
// Beside the straight body are left: 59, 29, 20, 15 cm (a way before the repair as well); 7, 4, 0 cm; over the edge, on the edge, outside
class ShiftPullOutCarPointingAway : public ShiftPullOutCar, public ::testing::WithParamInterface<int>
{
};
TEST_P(ShiftPullOutCarPointingAway, HasAWayOut)
{
  const auto path = plan(GetParam() / 100.0, -10.93);
  EXPECT_TRUE(path.has_value()) << why();
}
INSTANTIATE_TEST_SUITE_P(
  CentimetresRightOfTheMiddle, ShiftPullOutCarPointingAway,
  ::testing::Values(100, 130, 139, 144, 152, 155, 159, 180, 200, 220, 236),
  [](const auto & info) { return "cm" + std::to_string(info.param); });

// far turned away: no curve keeps the body where it stands
TEST_F(ShiftPullOutCar, FarTurnedAwayStaysRefused)
{
  EXPECT_FALSE(plan(2.36, -25.0).has_value());
  EXPECT_EQ(why(), "no path found");
}

// the LEFT side stays as it is until it is settled who watches the oncoming cars there
TEST_F(ShiftPullOutCar, LeftSidePointingAwayStaysRefused)
{
  EXPECT_FALSE(plan(-1.80, -10.93 * -1.0).has_value());
  EXPECT_EQ(why(), "no path found");
}
}  // namespace autoware::behavior_path_planner
