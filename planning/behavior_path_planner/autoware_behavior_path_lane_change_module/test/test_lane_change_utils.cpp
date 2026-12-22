// Copyright 2022 TIER IV, Inc.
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
#include "autoware/behavior_path_lane_change_module/decision/rear_view.hpp"
#include "autoware/behavior_path_lane_change_module/structs/data.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/path.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"

#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/unit_conversion.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

constexpr double epsilon = 1e-6;

TEST(BehaviorPathPlanningLaneChangeUtilsTest, projectCurrentPoseToTarget)
{
  geometry_msgs::msg::Pose ego_pose;
  const auto ego_yaw = autoware_utils::deg2rad(0.0);
  ego_pose.orientation = autoware_utils::create_quaternion_from_yaw(ego_yaw);
  ego_pose.position = autoware_utils::create_point(0, 0, 0);

  geometry_msgs::msg::Pose obj_pose;
  const auto obj_yaw = autoware_utils::deg2rad(0.0);
  obj_pose.orientation = autoware_utils::create_quaternion_from_yaw(obj_yaw);
  obj_pose.position = autoware_utils::create_point(-4, 3, 0);

  const auto result = autoware_utils::inverse_transform_pose(obj_pose, ego_pose);

  EXPECT_NEAR(result.position.x, -4, epsilon);
  EXPECT_NEAR(result.position.y, 3, epsilon);
}

TEST(BehaviorPathPlanningLaneChangeUtilsTest, TESTLateralAccelerationMap)
{
  autoware::behavior_path_planner::LateralAccelerationMap lat_acc_map;
  lat_acc_map.add(0.0, 0.2, 0.315);
  lat_acc_map.add(3.0, 0.2, 0.315);
  lat_acc_map.add(5.0, 0.2, 0.315);
  lat_acc_map.add(6.0, 0.315, 0.40);
  lat_acc_map.add(10.0, 0.315, 0.50);

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(-1.0);
    EXPECT_NEAR(min_acc, 0.2, epsilon);
    EXPECT_NEAR(max_acc, 0.315, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(0.0);
    EXPECT_NEAR(min_acc, 0.2, epsilon);
    EXPECT_NEAR(max_acc, 0.315, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(1.0);
    EXPECT_NEAR(min_acc, 0.2, epsilon);
    EXPECT_NEAR(max_acc, 0.315, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(3.0);
    EXPECT_NEAR(min_acc, 0.2, epsilon);
    EXPECT_NEAR(max_acc, 0.315, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(5.0);
    EXPECT_NEAR(min_acc, 0.2, epsilon);
    EXPECT_NEAR(max_acc, 0.315, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(5.5);
    EXPECT_NEAR(min_acc, 0.2575, epsilon);
    EXPECT_NEAR(max_acc, 0.3575, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(6.0);
    EXPECT_NEAR(min_acc, 0.315, epsilon);
    EXPECT_NEAR(max_acc, 0.4, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(8.0);
    EXPECT_NEAR(min_acc, 0.315, epsilon);
    EXPECT_NEAR(max_acc, 0.45, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(10.0);
    EXPECT_NEAR(min_acc, 0.315, epsilon);
    EXPECT_NEAR(max_acc, 0.50, epsilon);
  }

  {
    const auto [min_acc, max_acc] = lat_acc_map.find(11.0);
    EXPECT_NEAR(min_acc, 0.315, epsilon);
    EXPECT_NEAR(max_acc, 0.50, epsilon);
  }
}

TEST(BehaviorPathPlanningLaneChangeUtilsTest, phaseDurationIsTheInverseOfPhaseLength)
{
  using autoware::behavior_path_planner::utils::lane_change::calculation::calc_phase_duration;
  using autoware::behavior_path_planner::utils::lane_change::calculation::calc_phase_length;
  constexpr double max_velocity = 5.56;
  for (const double velocity : {0.0, 1.0, 3.0, 5.0}) {
    for (const double acceleration : {0.2, 0.7}) {
      for (const double length : {10.0, 30.0, 80.0}) {
        const double duration = calc_phase_duration(velocity, max_velocity, acceleration, length);
        EXPECT_NEAR(
          calc_phase_length(velocity, max_velocity, acceleration, duration), length, 1e-6);
      }
    }
  }
  EXPECT_NEAR(calc_phase_duration(4.0, max_velocity, 0.0, 20.0), 5.0, 1e-9);
  EXPECT_NEAR(calc_phase_duration(0.0, max_velocity, 0.0, 20.0), 20.0, 1e-9);
}

TEST(BehaviorPathPlanningLaneChangeUtilsTest, theSlowShapeCostsLittleRoadAtWalkingPace)
{
  // 16:27 on 20 December: 1.8 m/s, 32 m to the last place to start, and another change after this
  // one
  autoware::behavior_path_planner::lane_change::Parameters p;
  p.trajectory.lateral_jerk = 1.0;
  p.trajectory.lat_acc_map.add(0.0, 0.5, 1.0);
  p.trajectory.lat_acc_map.add(10.0, 0.5, 1.0);
  const auto longer = [&](const double velocity) {
    return autoware::behavior_path_planner::utils::lane_change::calculation::
      calc_length_for_slow_shape(p, 3.3, velocity);
  };
  EXPECT_LT(longer(1.8), p.gentle_shape.max_share_before_next * 32.0);
  EXPECT_GT(longer(5.5), p.gentle_shape.max_share_before_next * 32.0);
}

TEST(BehaviorPathPlanningLaneChangeUtilsTest, aLongChangeFromAStandIsDrivenAsFastAsTheRoad)
{
  // 17:17 in the simulator, build k30: planned from a stand over 57 m and 18 s. The robot stayed at
  // 4.2 m/s on a free road until the change was done, the speed the path was drawn for.
  autoware::behavior_path_planner::lane_change::Parameters p;
  p.trajectory.lateral_jerk = 1.0;
  p.trajectory.lat_acc_map.add(0.0, 0.5, 1.0);
  p.trajectory.lat_acc_map.add(10.0, 0.5, 1.0);
  using autoware::behavior_path_planner::utils::lane_change::calculation::calc_speed_limit_on_change;
  EXPECT_GT(calc_speed_limit_on_change(p, 3.16, 57.0, 4.2), 5.56);
  EXPECT_GT(calc_speed_limit_on_change(p, -3.16, 57.0, 4.2), 5.56);
  // the shortest one is as firm as it may get: no faster than it was drawn for
  EXPECT_DOUBLE_EQ(calc_speed_limit_on_change(p, 3.16, 9.0, 2.0), 2.0);
  EXPECT_DOUBLE_EQ(calc_speed_limit_on_change(p, 0.0, 9.0, 2.0), 2.0);
}

TEST(BehaviorPathPlanningLaneChangeUtilsTest, aStopOfTheModuleBeforeIsNotBuiltIntoTheChange)
{
  // 22 December, 18:18 in the simulator: static avoidance waited 0.3 m ahead, the change was
  // approved and kept that stop for good
  autoware_internal_planning_msgs::msg::PathWithLaneId road;
  for (int i = 0; i < 10; ++i) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose.position.x = i;
    point.point.longitudinal_velocity_mps = i < 9 ? 5.0F : 0.0F;
    road.points.push_back(point);
  }
  auto path = road;
  path.points.at(1).point.longitudinal_velocity_mps = 2.0F;
  for (std::size_t i = 2; i < path.points.size(); ++i) {
    path.points.at(i).point.longitudinal_velocity_mps = 0.0F;
  }
  const auto approach =
    autoware::behavior_path_planner::utils::lane_change::without_stops(path, road);
  EXPECT_FLOAT_EQ(approach.points.at(1).point.longitudinal_velocity_mps, 2.0F);
  EXPECT_FLOAT_EQ(approach.points.at(2).point.longitudinal_velocity_mps, 5.0F);
  EXPECT_FLOAT_EQ(approach.points.at(9).point.longitudinal_velocity_mps, 0.0F);  // the goal
}

namespace
{
/// a car of 4.5 m x 1.9 m on the map, far from its origin like every street of the city
autoware_perception_msgs::msg::PredictedObject car_on_map(
  const double x, const double y, const double yaw)
{
  autoware_perception_msgs::msg::PredictedObject car;
  auto & pose = car.kinematics.initial_pose_with_covariance.pose;
  pose.position = autoware_utils::create_point(x, y, 0.0);
  pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  car.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  car.shape.dimensions.x = 4.5;
  car.shape.dimensions.y = 1.9;
  car.shape.dimensions.z = 1.5;
  return car;
}
}  // namespace

TEST(BehaviorPathPlanningLaneChangeUtilsTest, cornersOnMapAreTheFourOfTheCar)
{
  using autoware::behavior_path_planner::utils::lane_change::corners_on_map;
  constexpr double x = 72777.6;
  constexpr double y = 41450.3;
  for (const double yaw : {0.0, 1.0, -2.6}) {
    std::size_t count = 0;
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const auto & corner : corners_on_map(car_on_map(x, y, yaw))) {
      EXPECT_NEAR(std::hypot(corner.x - x, corner.y - y), std::hypot(2.25, 0.95), 1e-3);
      sum_x += corner.x - x;
      sum_y += corner.y - y;
      ++count;
    }
    EXPECT_EQ(count, 4U);
    EXPECT_NEAR(sum_x, 0.0, 1e-3);
    EXPECT_NEAR(sum_y, 0.0, 1e-3);
  }
}

TEST(BehaviorPathPlanningLaneChangeUtilsTest, aFollowerDoesNotHideTheLaneBesideTheRobot)
{
  // 16 Dec, scene 84: a car 12 m behind in the robot's own lane, the robot at the line
  namespace decision = autoware::behavior_path_planner::lane_change::decision;
  using autoware::behavior_path_planner::utils::lane_change::corners_on_map;
  constexpr double yaw = -2.67;
  constexpr double lane_width = 3.1;
  const auto on_map = [&](const double along, const double left) {
    return decision::Point{
      72767.3 + along * std::cos(yaw) - left * std::sin(yaw),
      41443.5 + along * std::sin(yaw) + left * std::cos(yaw)};
  };
  const std::vector<decision::LaneFrame> left_lane{
    decision::LaneFrame({on_map(-100.0, lane_width), on_map(100.0, lane_width)}, 0)};
  const auto place = on_map(-12.0, 0.0);
  decision::SeenObject follower;
  follower.id = "follower";
  follower.outline = corners_on_map(car_on_map(place.x, place.y, yaw));

  const auto view = decision::look_back(
    left_lane, 99.65, -1.0, {decision::Eye{on_map(0.43, 0.3), 60.0}}, {follower}, {});
  EXPECT_EQ(view.hidden_by, "follower");
  EXPECT_GT(view.length, 10.0);
}
