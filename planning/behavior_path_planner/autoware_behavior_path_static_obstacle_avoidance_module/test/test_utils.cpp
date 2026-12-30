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

#include "../src/utils.cpp"  // NOLINT
#include "autoware/behavior_path_static_obstacle_avoidance_module/data_structs.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/helper.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/shift_line_generator.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/type_alias.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/utils.hpp"
#include "autoware_test_utils/autoware_test_utils.hpp"
#include "autoware_test_utils/mock_data_parser.hpp"
#include "autoware_utils/math/unit_conversion.hpp"

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <limits>
#include <memory>

namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance
{

using autoware::behavior_path_planner::AvoidanceParameters;
using autoware::behavior_path_planner::ObjectData;
using autoware::behavior_path_planner::helper::static_obstacle_avoidance::AvoidanceHelper;
using autoware::route_handler::Direction;
using autoware_utils::create_point;
using autoware_utils::create_quaternion_from_rpy;
using autoware_utils::create_vector3;
using autoware_utils::deg2rad;
using autoware_utils::generate_uuid;

constexpr double epsilon = 1e-6;

ObjectData create_test_object(
  const Pose & pose, const Vector3 & velocity, const Shape & shape, const uint8_t type)
{
  ObjectData object_data;
  object_data.object.shape = shape;
  object_data.object.kinematics.initial_pose_with_covariance.pose = pose;
  object_data.object.kinematics.initial_twist_with_covariance.twist.linear = velocity;
  object_data.object.classification.emplace_back(
    autoware_perception_msgs::build<ObjectClassification>().label(type).probability(1.0));
  return object_data;
}

auto get_planner_data() -> std::shared_ptr<PlannerData>
{
  PlannerData planner_data;

  // set odometry.
  Odometry odometry;
  odometry.pose.pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                         .position(create_point(0.0, 0.0, 0.0))
                         .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));
  odometry.twist.twist.linear = create_vector3(0.0, 0.0, 0.0);

  planner_data.self_odometry = std::make_shared<Odometry>(odometry);

  // set vehicle info.
  planner_data.parameters.vehicle_width = 2.0;

  return std::make_shared<PlannerData>(planner_data);
}

auto get_parameters() -> std::shared_ptr<AvoidanceParameters>
{
  AvoidanceParameters parameters;

  parameters.object_check_backward_distance = 1.0;
  parameters.object_check_goal_distance = 2.0;
  parameters.object_check_yaw_deviation = deg2rad(20);
  parameters.object_check_backward_distance = 1.0;
  parameters.object_check_goal_distance = 2.0;
  parameters.object_check_shiftable_ratio = 0.6;
  parameters.object_check_min_road_shoulder_width = 0.5;
  parameters.object_last_seen_threshold = 0.2;
  parameters.threshold_distance_object_is_on_center = 1.0;
  parameters.hard_drivable_bound_margin = 0.1;
  parameters.soft_drivable_bound_margin = 0.5;
  parameters.lateral_execution_threshold = 0.5;

  parameters.min_prepare_distance = 1.5;
  parameters.max_prepare_time = 3.0;
  parameters.nominal_avoidance_speed = 8.0;
  parameters.velocity_map = {1.0, 3.0, 10.0};
  parameters.lateral_min_jerk_map = {0.1, 1.0, 10.0};
  parameters.lateral_max_jerk_map = {0.4, 1.5, 15.0};
  parameters.lateral_max_accel_map = {0.7, 0.8, 0.9};

  const auto get_truck_param = []() {
    ObjectParameter param{};
    param.is_avoidance_target = true;
    param.is_safety_check_target = true;
    param.moving_time_threshold = 0.5;
    param.moving_speed_threshold = 1.0;
    param.lateral_soft_margin = 0.7;
    param.lateral_hard_margin = 0.2;
    param.lateral_hard_margin_for_parked_vehicle = 0.7;
    param.envelope_buffer_margin = 0.0;
    param.th_error_eclipse_long_radius = 2.0;
    return param;
  };

  parameters.object_parameters.emplace(ObjectClassification::TRUCK, get_truck_param());

  const auto get_unknown_param = []() {
    ObjectParameter param{};
    param.is_avoidance_target = false;
    param.is_safety_check_target = false;
    param.moving_time_threshold = 0.5;
    param.moving_speed_threshold = 1.0;
    param.lateral_soft_margin = 0.7;
    param.lateral_hard_margin = 0.2;
    param.lateral_hard_margin_for_parked_vehicle = 0.7;
    param.envelope_buffer_margin = 0.0;
    param.th_error_eclipse_long_radius = 2.0;
    return param;
  };

  parameters.object_parameters.emplace(ObjectClassification::UNKNOWN, get_unknown_param());

  return std::make_shared<AvoidanceParameters>(parameters);
}

TEST(TestUtils, isMovingObject)
{
  {
    ObjectData object_data;
    object_data.move_time = 0.49;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));

    EXPECT_FALSE(filtering_utils::isMovingObject(object_data, get_parameters()));
  }

  {
    ObjectData object_data;
    object_data.move_time = 0.51;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));

    EXPECT_TRUE(filtering_utils::isMovingObject(object_data, get_parameters()));
  }
}

TEST(TestUtils, getObjectBehavior)
{
  const auto parameters = get_parameters();

  lanelet::LineString3d left_bound;
  lanelet::LineString3d right_bound;

  left_bound.push_back(lanelet::Point3d{lanelet::InvalId, -1, -1});
  left_bound.push_back(lanelet::Point3d{lanelet::InvalId, 0, -1});
  left_bound.push_back(lanelet::Point3d{lanelet::InvalId, 1, -1});
  right_bound.push_back(lanelet::Point3d{lanelet::InvalId, -1, 1});
  right_bound.push_back(lanelet::Point3d{lanelet::InvalId, 0, 1});
  right_bound.push_back(lanelet::Point3d{lanelet::InvalId, 1, 1});

  lanelet::Lanelet lanelet{lanelet::InvalId, left_bound, right_bound};

  lanelet::LineString3d centerline;
  centerline.push_back(lanelet::Point3d{lanelet::InvalId, -1, 0});
  centerline.push_back(lanelet::Point3d{lanelet::InvalId, 0, 0});
  centerline.push_back(lanelet::Point3d{lanelet::InvalId, 1, 0});

  lanelet.setCenterline(centerline);

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::LEFT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, 0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::NONE);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::RIGHT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, -0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(170)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::NONE);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::LEFT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, 0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(30)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::DEVIATING);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::RIGHT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, -0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(30)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::MERGING);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::LEFT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, 0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(-150)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::DEVIATING);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::RIGHT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, -0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(-150)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::MERGING);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::LEFT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, 0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(-30)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::MERGING);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::RIGHT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, -0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(-30)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::DEVIATING);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::LEFT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, 0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(150)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::MERGING);
  }

  {
    ObjectData object_data;
    object_data.overhang_lanelet = lanelet;
    object_data.direction = Direction::RIGHT;
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(0.0, -0.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(150)));

    EXPECT_EQ(
      filtering_utils::getObjectBehavior(object_data, parameters), ObjectData::Behavior::DEVIATING);
  }
}

TEST(TestUtils, isNoNeedAvoidanceBehavior)
{
  const auto parameters = get_parameters();

  const auto path = autoware::test_utils::generateTrajectory<PathWithLaneId>(
    50L, 1.0, 20.0, 0.0, 0.0, std::numeric_limits<size_t>::max());

  const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                             .position(create_point(0.0, 0.0, 0.0))
                             .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

  const auto nearest_path_pose =
    path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
      .point.pose;

  const auto shape = autoware_perception_msgs::build<Shape>()
                       .type(Shape::BOUNDING_BOX)
                       .footprint(geometry_msgs::msg::Polygon{})
                       .dimensions(create_vector3(2.8284271247461901, 1.41421356237309505, 2.0));

  auto object_data = create_test_object(
    object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::CAR);

  // object is NOT avoidable. but there is possibility that the ego has to avoid it.
  {
    object_data.avoid_margin = std::nullopt;

    EXPECT_FALSE(filtering_utils::isNoNeedAvoidanceBehavior(object_data, parameters));
  }

  // don't have to avoid.
  {
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(2.5, 3.6, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));
    object_data.direction = Direction::LEFT;
    object_data.avoid_margin = 2.0;
    object_data.envelope_poly = createEnvelopePolygon(object_data, nearest_path_pose, 0.0);
    object_data.overhang_points = calcEnvelopeOverhangDistance(object_data, path);

    EXPECT_TRUE(filtering_utils::isNoNeedAvoidanceBehavior(object_data, parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::ENOUGH_LATERAL_DISTANCE);
  }

  // smaller than execution threshold.
  {
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(2.5, 3.4, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));
    object_data.direction = Direction::LEFT;
    object_data.avoid_margin = 2.0;
    object_data.envelope_poly = createEnvelopePolygon(object_data, nearest_path_pose, 0.0);
    object_data.overhang_points = calcEnvelopeOverhangDistance(object_data, path);

    EXPECT_TRUE(filtering_utils::isNoNeedAvoidanceBehavior(object_data, parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::LESS_THAN_EXECUTION_THRESHOLD);
  }

  // larger than execution threshold.
  {
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(2.5, 2.9, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));
    object_data.direction = Direction::LEFT;
    object_data.avoid_margin = 2.0;
    object_data.envelope_poly = createEnvelopePolygon(object_data, nearest_path_pose, 0.0);
    object_data.overhang_points = calcEnvelopeOverhangDistance(object_data, path);

    EXPECT_FALSE(filtering_utils::isNoNeedAvoidanceBehavior(object_data, parameters));
  }
}

TEST(TestUtils, getAvoidMargin)
{
  const auto parameters = get_parameters();

  const auto planner_data = get_planner_data();

  // wide road
  {
    ObjectData object_data;
    object_data.is_parked = false;
    object_data.distance_factor = 1.0;
    object_data.to_road_shoulder_distance = 5.0;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));

    const auto output = filtering_utils::getAvoidMargin(object_data, planner_data, parameters);
    ASSERT_TRUE(output.has_value());
    EXPECT_DOUBLE_EQ(output.value(), 1.9);
  }

  // narrow road (relax lateral soft margin)
  {
    ObjectData object_data;
    object_data.is_parked = false;
    object_data.distance_factor = 1.0;
    object_data.to_road_shoulder_distance = 3.0;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));

    const auto output = filtering_utils::getAvoidMargin(object_data, planner_data, parameters);
    ASSERT_TRUE(output.has_value());
    EXPECT_DOUBLE_EQ(output.value(), 1.5);
  }

  // narrow road (relax drivable bound margin)
  {
    ObjectData object_data;
    object_data.is_parked = false;
    object_data.distance_factor = 1.0;
    object_data.to_road_shoulder_distance = 2.5;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));

    const auto output = filtering_utils::getAvoidMargin(object_data, planner_data, parameters);
    ASSERT_TRUE(output.has_value());
    EXPECT_DOUBLE_EQ(output.value(), 1.2);
  }

  // road width is not enough.
  {
    ObjectData object_data;
    object_data.is_parked = true;
    object_data.distance_factor = 1.0;
    object_data.to_road_shoulder_distance = 2.5;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));

    const auto output = filtering_utils::getAvoidMargin(object_data, planner_data, parameters);
    EXPECT_FALSE(output.has_value());
  }
}

TEST(TestUtils, isSafetyCheckTargetObjectType)
{
  const auto parameters = get_parameters();

  {
    ObjectData object_data;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));

    EXPECT_TRUE(filtering_utils::isSafetyCheckTargetObjectType(object_data.object, parameters));
    EXPECT_TRUE(filtering_utils::isVehicleTypeObject(object_data));
    EXPECT_FALSE(filtering_utils::isUnknownTypeObject(object_data));
  }

  {
    ObjectData object_data;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::UNKNOWN)
        .probability(1.0));

    EXPECT_FALSE(filtering_utils::isSafetyCheckTargetObjectType(object_data.object, parameters));
    EXPECT_TRUE(filtering_utils::isVehicleTypeObject(object_data));
    EXPECT_TRUE(filtering_utils::isUnknownTypeObject(object_data));
  }

  {
    ObjectData object_data;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::PEDESTRIAN)
        .probability(1.0));

    EXPECT_FALSE(filtering_utils::isSafetyCheckTargetObjectType(object_data.object, parameters));
    EXPECT_FALSE(filtering_utils::isVehicleTypeObject(object_data));
    EXPECT_FALSE(filtering_utils::isUnknownTypeObject(object_data));
  }
}

TEST(TestUtils, isSatisfiedWithCommonCondition)
{
  constexpr double forward_detection_range = 5.5;

  const auto path = autoware::test_utils::generateTrajectory<PathWithLaneId>(
    50L, 1.0, 20.0, 0.0, 0.0, std::numeric_limits<size_t>::max());

  const auto parameters = get_parameters();

  // no configuration for this object.
  {
    ObjectData object_data;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::PEDESTRIAN)
        .probability(1.0));

    EXPECT_FALSE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 4.0, create_point(0.0, 0.0, 0.0), false,
      parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::IS_NOT_TARGET_OBJECT);
  }

  // not target object.
  {
    ObjectData object_data;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::UNKNOWN)
        .probability(1.0));

    EXPECT_FALSE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 4.0, create_point(0.0, 0.0, 0.0), false,
      parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::IS_NOT_TARGET_OBJECT);
  }

  // moving object.
  {
    ObjectData object_data;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));
    object_data.move_time = 0.6;

    EXPECT_FALSE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 4.0, create_point(0.0, 0.0, 0.0), false,
      parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::MOVING_OBJECT);
  }

  // object behind the ego.
  {
    const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                               .position(create_point(2.5, 1.0, 0.0))
                               .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    ObjectData object_data;
    object_data.object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    object_data.object.shape.dimensions.x = 2.8284271247461901;
    object_data.object.shape.dimensions.y = 1.41421356237309505;
    object_data.object.kinematics.initial_pose_with_covariance.pose = object_pose;
    object_data.direction = Direction::LEFT;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));
    object_data.move_time = 0.4;

    constexpr double margin = 0.0;
    const auto pose =
      path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
        .point.pose;

    object_data.envelope_poly = createEnvelopePolygon(object_data, pose, margin);

    EXPECT_FALSE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 4.0, create_point(8.0, 0.5, 0.0), false,
      parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::FURTHER_THAN_THRESHOLD);
  }

  // farther than detection range.
  {
    const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                               .position(create_point(7.5, 1.0, 0.0))
                               .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    ObjectData object_data;
    object_data.object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    object_data.object.shape.dimensions.x = 2.8284271247461901;
    object_data.object.shape.dimensions.y = 1.41421356237309505;
    object_data.object.kinematics.initial_pose_with_covariance.pose = object_pose;
    object_data.direction = Direction::LEFT;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));
    object_data.move_time = 0.4;

    constexpr double margin = 0.0;
    const auto pose =
      path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
        .point.pose;

    object_data.envelope_poly = createEnvelopePolygon(object_data, pose, margin);

    EXPECT_FALSE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 4.0, create_point(0.0, 0.0, 0.0), false,
      parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::FURTHER_THAN_THRESHOLD);
  }

  // farther than goal position.
  {
    const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                               .position(create_point(7.0, 1.0, 0.0))
                               .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    ObjectData object_data;
    object_data.object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    object_data.object.shape.dimensions.x = 2.8284271247461901;
    object_data.object.shape.dimensions.y = 1.41421356237309505;
    object_data.object.kinematics.initial_pose_with_covariance.pose = object_pose;
    object_data.direction = Direction::LEFT;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));
    object_data.move_time = 0.4;

    constexpr double margin = 0.0;
    const auto pose =
      path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
        .point.pose;

    object_data.envelope_poly = createEnvelopePolygon(object_data, pose, margin);

    EXPECT_FALSE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 4.0, create_point(0.0, 0.0, 0.0), false,
      parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::FURTHER_THAN_GOAL);
  }

  // within detection range.
  {
    const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                               .position(create_point(4.5, 1.0, 0.0))
                               .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    ObjectData object_data;
    object_data.object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    object_data.object.shape.dimensions.x = 2.8284271247461901;
    object_data.object.shape.dimensions.y = 1.41421356237309505;
    object_data.object.kinematics.initial_pose_with_covariance.pose = object_pose;
    object_data.direction = Direction::LEFT;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));
    object_data.move_time = 0.4;

    constexpr double margin = 0.0;
    const auto pose =
      path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
        .point.pose;

    object_data.envelope_poly = createEnvelopePolygon(object_data, pose, margin);

    EXPECT_FALSE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 6.4, create_point(0.0, 0.0, 0.0), false,
      parameters));
    EXPECT_EQ(object_data.info, ObjectInfo::TOO_NEAR_TO_GOAL);
  }

  // within detection range.
  {
    const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                               .position(create_point(4.5, 1.0, 0.0))
                               .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    ObjectData object_data;
    object_data.object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    object_data.object.shape.dimensions.x = 2.8284271247461901;
    object_data.object.shape.dimensions.y = 1.41421356237309505;
    object_data.object.kinematics.initial_pose_with_covariance.pose = object_pose;
    object_data.direction = Direction::LEFT;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));
    object_data.move_time = 0.4;

    constexpr double margin = 0.0;
    const auto pose =
      path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
        .point.pose;

    object_data.envelope_poly = createEnvelopePolygon(object_data, pose, margin);

    EXPECT_TRUE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 6.6, create_point(0.0, 0.0, 0.0), false,
      parameters));
  }

  // within detection range.
  {
    const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                               .position(create_point(4.5, 1.0, 0.0))
                               .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    ObjectData object_data;
    object_data.object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    object_data.object.shape.dimensions.x = 2.8284271247461901;
    object_data.object.shape.dimensions.y = 1.41421356237309505;
    object_data.object.kinematics.initial_pose_with_covariance.pose = object_pose;
    object_data.direction = Direction::LEFT;
    object_data.object.classification.emplace_back(
      autoware_perception_msgs::build<ObjectClassification>()
        .label(ObjectClassification::TRUCK)
        .probability(1.0));
    object_data.move_time = 0.4;

    constexpr double margin = 0.0;
    const auto pose =
      path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
        .point.pose;

    object_data.envelope_poly = createEnvelopePolygon(object_data, pose, margin);

    EXPECT_TRUE(filtering_utils::isSatisfiedWithCommonCondition(
      object_data, path, forward_detection_range, 4.0, create_point(0.0, 0.0, 0.0), true,
      parameters));
  }
}

TEST(TestUtils, isSameDirectionShift)
{
  constexpr double negative_shift_length = -1.0;
  constexpr double positive_shift_length = 1.0;

  {
    ObjectData object;
    object.direction = Direction::RIGHT;

    EXPECT_TRUE(isSameDirectionShift(isOnRight(object), negative_shift_length));
    EXPECT_FALSE(isSameDirectionShift(isOnRight(object), positive_shift_length));
  }

  {
    ObjectData object;
    object.direction = Direction::LEFT;
    EXPECT_TRUE(isSameDirectionShift(isOnRight(object), positive_shift_length));
    EXPECT_FALSE(isSameDirectionShift(isOnRight(object), negative_shift_length));
  }

  {
    ObjectData object;
    object.direction = Direction::NONE;
    EXPECT_THROW(isSameDirectionShift(isOnRight(object), positive_shift_length), std::logic_error);
  }
}

TEST(TestUtils, isShiftNecessary)
{
  constexpr double negative_shift_length = -1.0;
  constexpr double positive_shift_length = 1.0;

  {
    ObjectData object;
    object.direction = Direction::RIGHT;

    EXPECT_TRUE(isShiftNecessary(isOnRight(object), positive_shift_length));
    EXPECT_FALSE(isShiftNecessary(isOnRight(object), negative_shift_length));
  }

  {
    ObjectData object;
    object.direction = Direction::LEFT;
    EXPECT_TRUE(isShiftNecessary(isOnRight(object), negative_shift_length));
    EXPECT_FALSE(isShiftNecessary(isOnRight(object), positive_shift_length));
  }

  {
    ObjectData object;
    object.direction = Direction::NONE;
    EXPECT_THROW(isShiftNecessary(isOnRight(object), positive_shift_length), std::logic_error);
  }
}

TEST(TestUtils, calcShiftLength)
{
  {
    constexpr bool is_on_right = true;
    constexpr double overhang = -1.0;
    constexpr double margin = 1.5;

    const auto output = calcShiftLength(is_on_right, overhang, margin);
    EXPECT_DOUBLE_EQ(output, 0.5);
  }

  {
    constexpr bool is_on_right = false;
    constexpr double overhang = -1.0;
    constexpr double margin = 1.5;

    const auto output = calcShiftLength(is_on_right, overhang, margin);
    EXPECT_DOUBLE_EQ(output, -2.5);
  }
}

namespace
{
constexpr double point_interval = 0.3;  // [m]

/// a straight lane, 4 m wide
lanelet::ConstLanelets create_straight_lane(const double length)
{
  const auto bound = [&](const double y) {
    return lanelet::LineString3d(
      lanelet::utils::getId(), {lanelet::Point3d(lanelet::utils::getId(), -10.0, y, 0.0),
                                lanelet::Point3d(lanelet::utils::getId(), length + 10.0, y, 0.0)});
  };
  return {lanelet::Lanelet(lanelet::utils::getId(), bound(2.0), bound(-2.0))};
}

/// along the middle of that lane, from out_from on so far aside that the body is not entirely in it
std::vector<PathPointWithLaneId> create_path(const double length, const double out_from)
{
  std::vector<PathPointWithLaneId> points;
  for (double x = 0.0; x < length; x += point_interval) {
    PathPointWithLaneId p;
    p.point.pose.position = create_point(x, x < out_from ? 0.0 : 1.7, 0.0);
    p.point.pose.orientation = create_quaternion_from_rpy(0.0, 0.0, 0.0);
    points.push_back(p);
  }
  return points;
}

/// The question as it was asked until 29 Dec 2026: every point up to the end of the path. 1 m before the last one inside the
/// vehicle stands with 1.0 m/s2
bool is_hold_reachable_by_all_points(
  const std::vector<PathPointWithLaneId> & points, const Point & ego, const size_t ego_idx,
  const double v, const lanelet::ConstLanelets & lanes, const BehaviorPathPlannerParameters & p)
{
  size_t stop_idx = points.size() - 1;
  for (size_t idx = ego_idx; idx < points.size(); ++idx) {
    if (!utils::isEgoWithinOriginalLane(lanes, points.at(idx).point.pose, p)) {
      stop_idx = idx > ego_idx ? idx - 1 : ego_idx;
      break;
    }
  }
  const double dist = autoware::motion_utils::calcSignedArcLength(points, ego, stop_idx) - 1.0;
  return dist > 0.0 && v * v <= 2.0 * 1.0 * dist;
}
}  // namespace

TEST(TestUtils, findFirstPointOutOfLanes)
{
  BehaviorPathPlannerParameters p;
  p.base_link2front = 1.5;
  p.base_link2rear = 0.5;
  p.vehicle_width = 1.0;
  p.vehicle_length = 2.0;
  const auto lanes = create_straight_lane(60.0);
  const auto points = create_path(60.0, 20.0);
  const auto out_idx = static_cast<size_t>(std::ceil(20.0 / point_interval));

  EXPECT_EQ(findFirstPointOutOfLanes(points, 0, points.size(), lanes, p), out_idx);
  EXPECT_EQ(findFirstPointOutOfLanes(points, 0, out_idx, lanes, p), std::nullopt);
  EXPECT_EQ(findFirstPointOutOfLanes(points, 0, out_idx + 1, lanes, p), out_idx);
  EXPECT_EQ(findFirstPointOutOfLanes(points, out_idx + 3, points.size(), lanes, p), out_idx + 3);
}

TEST(TestUtils, calcDistanceInsideLanes)
{
  BehaviorPathPlannerParameters p;
  p.base_link2front = 1.5;
  p.base_link2rear = 0.5;
  p.vehicle_width = 1.0;
  p.vehicle_length = 2.0;

  // whether the vehicle can still stand in its lane: as when every point up to the end of the path was asked, wherever the path
  // leaves the lane: at the vehicle, before, at and behind the place that decides, and never
  size_t num_reachable = 0;
  size_t num_not_reachable = 0;
  for (const double length : {3.0, 12.0, 60.0}) {
    const auto lanes = create_straight_lane(length);
    for (double out_from = 0.0; out_from < length + 1.0; out_from += point_interval) {
      const auto points = create_path(length, out_from);
      for (const double x : {0.0, 0.1, 1.4}) {
        const auto ego = create_point(x, 0.0, 0.0);
        const auto ego_idx = autoware::motion_utils::findNearestIndex(points, ego);
        for (const double v : {0.0, 0.5, 1.4, 2.6, 4.2, 5.6}) {
          const double distance = calcDistanceInsideLanes(points, ego, ego_idx, 1.0 + v * v / 2.0, lanes, p);
          const bool is_reachable = distance - 1.0 > 0.0 && v * v <= 2.0 * (distance - 1.0);
          EXPECT_EQ(is_reachable, is_hold_reachable_by_all_points(points, ego, ego_idx, v, lanes, p))
            << "path of " << length << " m, out from " << out_from << " m, ego at " << x << " m, " << v << " m/s";
          ++(is_reachable ? num_reachable : num_not_reachable);
        }
      }
    }
  }
  EXPECT_GT(num_reachable, size_t{500});
  EXPECT_GT(num_not_reachable, size_t{500});

  // what lies beyond the distance that matters is not looked at: the same for a goal at 150 m and at 300 m
  const auto ego = create_point(0.0, 0.0, 0.0);
  const double needed = 4.38;
  for (const double length : {150.0, 300.0}) {
    const double distance = calcDistanceInsideLanes(
      create_path(length, length + 1.0), ego, 0, needed, create_straight_lane(length), p);
    EXPECT_GT(distance, needed);
    EXPECT_LE(distance, needed + point_interval + epsilon);
  }
}

TEST(TestUtils, insertDecelPoint)
{
  // invalid target decel point
  {
    auto path = autoware::test_utils::generateTrajectory<PathWithLaneId>(
      50L, 1.0, 20.0, 0.0, 0.0, std::numeric_limits<size_t>::max());

    const auto ego_position = create_point(2.5, 0.5, 0.0);
    constexpr double offset = 100.0;
    constexpr double velocity = 1.0;

    PoseWithDetailOpt p_out{std::nullopt};
    insertDecelPoint(ego_position, offset, velocity, path, p_out);

    EXPECT_FALSE(p_out.has_value());
    std::for_each(path.points.begin(), path.points.end(), [](const auto & p) {
      EXPECT_DOUBLE_EQ(p.point.longitudinal_velocity_mps, 20.0);
    });
  }

  // nominal case
  {
    auto path = autoware::test_utils::generateTrajectory<PathWithLaneId>(
      50L, 1.0, 20.0, 0.0, 0.0, std::numeric_limits<size_t>::max());

    const auto ego_position = create_point(3.5, 0.5, 0.0);
    constexpr double offset = 3.0;
    constexpr double velocity = 1.0;

    PoseWithDetailOpt p_out{std::nullopt};
    insertDecelPoint(ego_position, offset, velocity, path, p_out);

    ASSERT_TRUE(p_out.has_value());
    EXPECT_DOUBLE_EQ(p_out.value().pose.position.x, 6.5);
    EXPECT_DOUBLE_EQ(p_out.value().pose.position.y, 0.0);
    EXPECT_DOUBLE_EQ(p_out.value().pose.position.z, 0.0);
    for (size_t i = 7; i < path.points.size(); i++) {
      EXPECT_DOUBLE_EQ(path.points.at(i).point.longitudinal_velocity_mps, 1.0);
    }
  }
}

TEST(TestUtils, DISABLED_fillObjectMovingTime)
{
  using namespace std::literals::chrono_literals;

  const auto parameters = get_parameters();

  const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                             .position(create_point(0.0, 0.0, 0.0))
                             .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

  const auto shape = autoware_perception_msgs::build<Shape>()
                       .type(Shape::BOUNDING_BOX)
                       .footprint(geometry_msgs::msg::Polygon{})
                       .dimensions(create_vector3(2.0, 1.0, 2.0));

  const auto uuid = generate_uuid();

  auto old_object = create_test_object(
    object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::TRUCK);

  // set previous object data.
  {
    old_object.object.object_id = uuid;
    old_object.last_move = rclcpp::Clock{RCL_ROS_TIME}.now();
    old_object.last_stop = rclcpp::Clock{RCL_ROS_TIME}.now();
    old_object.move_time = 0.0;
    old_object.object.kinematics.initial_twist_with_covariance.twist.linear =
      create_vector3(0.0, 0.0, 0.0);
  }

  rclcpp::sleep_for(490ms);

  auto new_object = create_test_object(
    object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::TRUCK);

  // find new stop object
  {
    new_object.object.object_id = generate_uuid();
    new_object.object.kinematics.initial_twist_with_covariance.twist.linear =
      create_vector3(0.99, 0.0, 0.0);

    ObjectDataArray buffer{};
    fillObjectMovingTime(new_object, buffer, parameters);
    EXPECT_NEAR(new_object.stop_time, 0.0, 1e-3);
    EXPECT_NEAR(new_object.move_time, 0.0, 1e-3);
    EXPECT_FALSE(buffer.empty());
  }

  // find new move object
  {
    new_object.object.object_id = generate_uuid();
    new_object.object.kinematics.initial_twist_with_covariance.twist.linear =
      create_vector3(1.01, 0.0, 0.0);

    ObjectDataArray buffer{};
    fillObjectMovingTime(new_object, buffer, parameters);
    EXPECT_NEAR(new_object.stop_time, 0.0, 1e-3);
    EXPECT_TRUE(buffer.empty());
  }

  // stop to move (moving time < threshold)
  {
    new_object.object.object_id = uuid;
    new_object.object.kinematics.initial_twist_with_covariance.twist.linear =
      create_vector3(1.01, 0.0, 0.0);

    ObjectDataArray buffer{old_object};
    fillObjectMovingTime(new_object, buffer, parameters);

    EXPECT_NEAR(new_object.stop_time, 0.0, 1e-3);
    EXPECT_NEAR(new_object.move_time, 0.49, 1e-3);
    EXPECT_FALSE(buffer.empty());
  }

  // stop to stop
  {
    new_object.object.object_id = uuid;
    new_object.object.kinematics.initial_twist_with_covariance.twist.linear =
      create_vector3(0.99, 0.0, 0.0);

    ObjectDataArray buffer{old_object};
    fillObjectMovingTime(new_object, buffer, parameters);

    EXPECT_NEAR(new_object.stop_time, 0.49, 1e-3);
    EXPECT_NEAR(new_object.move_time, 0.0, 1e-3);
    EXPECT_FALSE(buffer.empty());
  }

  rclcpp::sleep_for(20ms);

  // stop to move (threshold < moving time)
  {
    new_object.object.object_id = uuid;
    new_object.object.kinematics.initial_twist_with_covariance.twist.linear =
      create_vector3(1.01, 0.0, 0.0);

    ObjectDataArray buffer{old_object};
    fillObjectMovingTime(new_object, buffer, parameters);

    EXPECT_NEAR(new_object.stop_time, 0.0, 1e-3);
    EXPECT_NEAR(new_object.move_time, 0.51, 1e-3);
    EXPECT_TRUE(buffer.empty());
  }
}

TEST(TestUtils, calcEnvelopeOverhangDistance)
{
  const auto path = autoware::test_utils::generateTrajectory<PathWithLaneId>(
    50L, 1.0, 20.0, 0.0, 0.0, std::numeric_limits<size_t>::max());

  const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                             .position(create_point(0.0, 0.0, 0.0))
                             .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

  const auto nearest_path_pose =
    path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
      .point.pose;

  const auto shape = autoware_perception_msgs::build<Shape>()
                       .type(Shape::BOUNDING_BOX)
                       .footprint(geometry_msgs::msg::Polygon{})
                       .dimensions(create_vector3(2.8284271247461901, 1.41421356237309505, 2.0));

  auto object_data = create_test_object(
    object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::TRUCK);

  {
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(2.5, 1.0, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));
    object_data.direction = Direction::LEFT;
    object_data.envelope_poly = createEnvelopePolygon(object_data, nearest_path_pose, 0.0);

    const auto output = calcEnvelopeOverhangDistance(object_data, path);

    ASSERT_EQ(output.size(), 5);
    EXPECT_NEAR(output.at(0).first, -0.5, epsilon);
    EXPECT_NEAR(output.at(1).first, -0.5, epsilon);
    EXPECT_NEAR(output.at(2).first, -0.5, epsilon);
    EXPECT_NEAR(output.at(3).first, 2.5, epsilon);
    EXPECT_NEAR(output.at(4).first, 2.5, epsilon);
  }

  {
    object_data.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(2.5, -1.0, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));
    object_data.direction = Direction::RIGHT;
    object_data.envelope_poly = createEnvelopePolygon(object_data, nearest_path_pose, 0.0);

    const auto output = calcEnvelopeOverhangDistance(object_data, path);

    ASSERT_EQ(output.size(), 5);
    EXPECT_NEAR(output.at(0).first, 0.5, epsilon);
    EXPECT_NEAR(output.at(1).first, 0.5, epsilon);
    EXPECT_NEAR(output.at(2).first, -2.5, epsilon);
    EXPECT_NEAR(output.at(3).first, -2.5, epsilon);
    EXPECT_NEAR(output.at(4).first, -2.5, epsilon);
  }
}

TEST(TestUtils, createEnvelopePolygon)
{
  Polygon2d footprint;
  footprint.outer() = {
    Point2d{1.0, 0.0}, Point2d{3.0, 0.0}, Point2d{3.0, 1.0}, Point2d{1.0, 1.0}, Point2d{1.0, 0.0}};

  constexpr double margin = 0.353553390593273762;
  const auto pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                      .position(create_point(0.0, 0.0, 0.0))
                      .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

  const auto output = createEnvelopePolygon(footprint, pose, margin);

  ASSERT_EQ(output.outer().size(), 5);
  EXPECT_NEAR(output.outer().at(0).x(), 2.0, epsilon);
  EXPECT_NEAR(output.outer().at(0).y(), -1.5, epsilon);
  EXPECT_NEAR(output.outer().at(1).x(), 0.0, epsilon);
  EXPECT_NEAR(output.outer().at(1).y(), 0.5, epsilon);
  EXPECT_NEAR(output.outer().at(2).x(), 2.0, epsilon);
  EXPECT_NEAR(output.outer().at(2).y(), 2.5, epsilon);
  EXPECT_NEAR(output.outer().at(3).x(), 4.0, epsilon);
  EXPECT_NEAR(output.outer().at(3).y(), 0.5, epsilon);
  EXPECT_NEAR(output.outer().at(4).x(), 2.0, epsilon);
  EXPECT_NEAR(output.outer().at(4).y(), -1.5, epsilon);
}

TEST(TestUtils, generateObstaclePolygonsForDrivableArea)
{
  const auto create_params = [](
                               const double envelope_buffer, const double hard, const double soft) {
    ObjectParameter param{};
    param.envelope_buffer_margin = envelope_buffer;
    param.lateral_soft_margin = soft;
    param.lateral_hard_margin = hard;
    return param;
  };

  constexpr double vehicle_width = 1.0;
  constexpr double envelope_buffer = 0.353553390593273762;
  constexpr double lateral_soft_margin = 0.707106781186547524;

  const auto parameters = std::make_shared<AvoidanceParameters>();
  parameters->object_parameters.emplace(
    ObjectClassification::TRUCK, create_params(envelope_buffer, 0.5, lateral_soft_margin));

  const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                             .position(create_point(0.0, 0.0, 0.0))
                             .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

  const auto shape = autoware_perception_msgs::build<Shape>()
                       .type(Shape::BOUNDING_BOX)
                       .footprint(geometry_msgs::msg::Polygon{})
                       .dimensions(create_vector3(2.0, 1.0, 2.0));

  auto object_data = create_test_object(
    object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::TRUCK);

  // empty
  {
    ObjectDataArray objects{};
    const auto output = generateObstaclePolygonsForDrivableArea(objects, parameters, vehicle_width);
    EXPECT_TRUE(output.empty());
  }

  // invalid margin
  {
    const auto object_type = utils::getHighestProbLabel(object_data.object.classification);
    const auto object_parameter = parameters->object_parameters.at(object_type);
    object_data.avoid_margin = std::nullopt;

    Polygon2d footprint;
    footprint.outer() = {
      Point2d{1.0, 0.0}, Point2d{3.0, 0.0}, Point2d{3.0, 1.0}, Point2d{1.0, 1.0},
      Point2d{1.0, 0.0}};

    object_data.envelope_poly =
      createEnvelopePolygon(footprint, object_pose, object_parameter.envelope_buffer_margin);

    ObjectDataArray objects{object_data};
    const auto output = generateObstaclePolygonsForDrivableArea(objects, parameters, vehicle_width);
    EXPECT_TRUE(output.empty());
  }

  // invalid envelope polygon
  {
    const auto object_type = utils::getHighestProbLabel(object_data.object.classification);
    const auto object_parameter = parameters->object_parameters.at(object_type);
    object_data.avoid_margin = object_parameter.lateral_soft_margin + 0.5 * vehicle_width;
    object_data.envelope_poly = {};

    ObjectDataArray objects{object_data};
    const auto output = generateObstaclePolygonsForDrivableArea(objects, parameters, vehicle_width);
    EXPECT_TRUE(output.empty());
  }

  // nominal case
  {
    object_data.direction = Direction::RIGHT;
    const auto object_type = utils::getHighestProbLabel(object_data.object.classification);
    const auto object_parameter = parameters->object_parameters.at(object_type);
    object_data.avoid_margin = object_parameter.lateral_soft_margin + 0.5 * vehicle_width;

    Polygon2d footprint;
    footprint.outer() = {
      Point2d{1.0, 0.0}, Point2d{3.0, 0.0}, Point2d{3.0, 1.0}, Point2d{1.0, 1.0},
      Point2d{1.0, 0.0}};

    object_data.envelope_poly =
      createEnvelopePolygon(footprint, object_pose, object_parameter.envelope_buffer_margin);

    ObjectDataArray objects{object_data};
    const auto output = generateObstaclePolygonsForDrivableArea(objects, parameters, vehicle_width);
    EXPECT_FALSE(output.empty());

    ASSERT_EQ(output.front().poly.outer().size(), 5);
    EXPECT_NEAR(output.front().poly.outer().at(0).x(), 2.0, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(0).y(), -2.0, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(1).x(), -0.5, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(1).y(), 0.5, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(2).x(), 2.0, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(2).y(), 3.0, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(3).x(), 4.5, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(3).y(), 0.5, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(4).x(), 2.0, epsilon);
    EXPECT_NEAR(output.front().poly.outer().at(4).y(), -2.0, epsilon);
  }
}

TEST(TestUtils, fillLongitudinalAndLengthByClosestEnvelopeFootprint)
{
  const auto path = autoware::test_utils::generateTrajectory<PathWithLaneId>(
    50L, 1.0, 20.0, 0.0, 0.0, std::numeric_limits<size_t>::max());

  const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                             .position(create_point(2.5, 1.0, 0.0))
                             .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

  const auto nearest_path_pose =
    path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
      .point.pose;

  const auto shape = autoware_perception_msgs::build<Shape>()
                       .type(Shape::BOUNDING_BOX)
                       .footprint(geometry_msgs::msg::Polygon{})
                       .dimensions(create_vector3(2.8284271247461901, 1.41421356237309505, 2.0));

  auto object_data = create_test_object(
    object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::TRUCK);
  object_data.direction = Direction::LEFT;
  object_data.envelope_poly = createEnvelopePolygon(object_data, nearest_path_pose, 0.0);

  fillLongitudinalAndLengthByClosestEnvelopeFootprint(
    path, create_point(0.0, 0.0, 0.0), object_data);
  EXPECT_NEAR(object_data.longitudinal, 1.0, epsilon);
  EXPECT_NEAR(object_data.length, 3.0, epsilon);
}

namespace
{
/// the vehicle of the tests below: 1.6 m long, 0.82 m wide, its base 0.35 m before its rear
auto get_small_vehicle_data() -> std::shared_ptr<PlannerData>
{
  auto planner_data = get_planner_data();
  planner_data->parameters.vehicle_width = 0.82;
  planner_data->parameters.base_link2front = 1.25;
  planner_data->parameters.base_link2rear = 0.35;
  return planner_data;
}

/// a standing thing by the corners of its outline, x along the lane and y left of its middle
ObjectData create_thing(const std::vector<std::pair<double, double>> & corners, const uint8_t type)
{
  Shape shape;
  shape.type = Shape::POLYGON;
  for (const auto & [x, y] : corners) {
    shape.footprint.points.push_back(
      geometry_msgs::build<geometry_msgs::msg::Point32>().x(x).y(y).z(0.0));
  }
  const auto pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                      .position(create_point(0.0, 0.0, 0.0))
                      .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));
  auto thing = create_test_object(pose, create_vector3(0.0, 0.0, 0.0), shape, type);
  thing.envelope_poly = createEnvelopePolygon(thing, pose, 0.0);
  thing.direction = Direction::RIGHT;
  return thing;
}

/// the concrete wall of 28 Dec 2026, 16:45:27, as the car had it on its list: 10 m behind the vehicle to 9.6 m ahead of it, straight
/// beside it at -0.35 m and from 5 m on across the lane, to 2.19 m left of its middle
ObjectData create_wall()
{
  return create_thing(
    {{-10.0, -0.30},
     {5.0, -0.26},
     {6.0, 0.0},
     {7.0, 0.37},
     {8.0, 1.05},
     {9.0, 1.78},
     {9.6, 2.19},
     {9.0, 1.51},
     {8.0, 0.82},
     {7.0, 0.19},
     {5.0, -0.48},
     {-10.0, -0.60}},
    ObjectClassification::UNKNOWN);
}

auto get_wall_parameters() -> std::shared_ptr<AvoidanceParameters>
{
  auto parameters = get_parameters();
  parameters->object_parameters.at(ObjectClassification::UNKNOWN).lateral_hard_margin = 0.3;
  parameters->object_parameters.at(ObjectClassification::UNKNOWN).is_avoidance_target = true;
  parameters->object_check_backward_distance = 10.0;
  auto person = parameters->object_parameters.at(ObjectClassification::UNKNOWN);
  person.lateral_hard_margin = 0.5;
  parameters->object_parameters.emplace(ObjectClassification::PEDESTRIAN, person);
  return parameters;
}

/// the middle of the lane, 20 m behind the vehicle to 60 m ahead of it
PathWithLaneId create_lane_middle()
{
  PathWithLaneId path;
  for (double x = -20.0; x < 60.0; x += 1.0) {
    PathPointWithLaneId p;
    p.point.pose.position = create_point(x, 0.0, 0.0);
    p.point.pose.orientation = create_quaternion_from_rpy(0.0, 0.0, 0.0);
    path.points.push_back(p);
  }
  return path;
}
}  // namespace

TEST(TestUtils, laneRuler)
{
  // along a bend: 20 m straight on, then to the left
  PathWithLaneId path;
  for (double x = 0.0; x <= 20.0; x += 1.0) {
    PathPointWithLaneId p;
    p.point.pose.position = create_point(x, 0.0, 0.0);
    path.points.push_back(p);
  }
  for (double y = 1.0; y <= 20.0; y += 1.0) {
    PathPointWithLaneId p;
    p.point.pose.position = create_point(20.0, y, 0.0);
    path.points.push_back(p);
  }
  // 1 m left of the straight and, after the bend, 1 m right of the path
  const auto left = create_thing({{4.0, 1.0}, {6.0, 1.0}, {6.0, 2.0}}, ObjectClassification::UNKNOWN);
  const auto right =
    create_thing({{21.0, 5.0}, {22.0, 5.0}, {21.0, 7.0}}, ObjectClassification::UNKNOWN);
  const auto ego = create_point(2.0, 0.5, 0.0);

  const auto a = LaneRuler(path, ego).measure(left.object);
  ASSERT_FALSE(a.empty());
  EXPECT_NEAR(a.front().s, 2.0, epsilon);
  EXPECT_NEAR(a.front().l, 1.0, epsilon);
  const auto b = LaneRuler(path, ego).measure(right.object);
  ASSERT_FALSE(b.empty());
  EXPECT_NEAR(b.front().s, 23.0, epsilon);
  EXPECT_NEAR(b.front().l, -1.0, epsilon);
  for (const auto & q : b) EXPECT_LT(q.l, 0.0);

  // kept for the cycle by its number
  LaneRuler ruler(path, ego);
  auto one = left;
  one.object.object_id = generate_uuid();
  const auto & kept = ruler.outline(one.object);
  ASSERT_EQ(kept.size(), a.size());
  for (size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(kept.at(i).s, a.at(i).s);
    EXPECT_EQ(kept.at(i).l, a.at(i).l);
  }
  EXPECT_EQ(&ruler.outline(one.object), &kept);

  path.points.resize(1);
  EXPECT_TRUE(LaneRuler(path, ego).measure(left.object).empty());
}

TEST(TestUtils, longThingIsBehindWhenItsFarEndIs)
{
  const auto path = create_lane_middle();
  const auto parameters = get_wall_parameters();
  const auto ask = [&](ObjectData thing, const double ego_x) {
    return filtering_utils::isSatisfiedWithCommonCondition(
      thing, path, 50.0, 100.0, create_point(ego_x, 0.85, 0.0), true, parameters);
  };
  EXPECT_TRUE(ask(create_wall(), -0.5));
  EXPECT_TRUE(ask(create_wall(), 1.0));  // its near end 11 m behind, its far end 8.6 m ahead
  EXPECT_FALSE(ask(create_wall(), 10.0));
}

TEST(TestUtils, isRoomBetween)
{
  const auto path = create_lane_middle();
  const auto parameters = get_wall_parameters();
  const auto ego = create_point(0.0, 0.85, 0.0);
  const auto outline = [&](const std::vector<std::pair<double, double>> & corners) {
    return LaneRuler(path, ego).measure(create_thing(corners, ObjectClassification::UNKNOWN).object);
  };
  // 28 Dec 2026, 16:45:10: the thing called a person at the end of the wall, and the end of the wall, 1.0 m behind it
  const auto person = outline({{17.5, 1.6}, {18.1, 1.6}, {18.1, 2.45}, {17.5, 2.45}});
  const auto wall_end = outline({{19.1, -1.2}, {20.5, 2.0}, {20.5, -1.2}});
  const double width = 0.82 + 0.5 + 0.3;
  EXPECT_FALSE(isRoomBetween(person, wall_end, width, 1.6, parameters));
  // 30 m further on there is time to change over
  const auto far = outline({{49.1, -1.2}, {50.5, 2.0}, {50.5, -1.2}});
  EXPECT_TRUE(isRoomBetween(person, far, width, 1.6, parameters));
  // beside each other: 1.62 m are needed
  const auto right = outline({{17.0, -1.0}, {19.0, -1.0}, {19.0, -0.1}, {17.0, -0.1}});
  EXPECT_TRUE(isRoomBetween(person, right, width, 1.6, parameters));
  const auto nearer = outline({{17.0, -1.0}, {19.0, -1.0}, {19.0, 0.1}, {17.0, 0.1}});
  EXPECT_FALSE(isRoomBetween(person, nearer, width, 1.6, parameters));
}

TEST(TestUtils, getSideBeside)
{
  const auto path = create_lane_middle();
  const auto p = get_small_vehicle_data()->parameters;
  const auto ego = create_point(0.0, 0.85, 0.0);
  // its middle may lie left of the lane's middle further ahead, the vehicle has it on its right
  const auto wall = LaneRuler(path, ego).measure(create_wall().object);
  EXPECT_EQ(getSideBeside(wall, 0.85, p), Direction::RIGHT);
  EXPECT_EQ(getSideBeside(wall, -1.5, p), Direction::LEFT);
  const auto ahead = create_thing({{3.0, -1.0}, {4.0, 1.0}, {4.0, -1.0}}, ObjectClassification::UNKNOWN);
  EXPECT_FALSE(getSideBeside(LaneRuler(path, ego).measure(ahead.object), 0.85, p).has_value());
}

namespace
{
/// a lane of the test map with free road beside it, things given by s [m] ahead of the vehicle and l [m] left of the lane's middle
class PassTogetherTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    planner_data_ = get_small_vehicle_data();
    auto route_handler = std::make_shared<RouteHandler>(autoware::test_utils::make_map_bin_msg(
      autoware::test_utils::get_absolute_path_to_lanelet_map("autoware_test_utils", "2km_test.osm"),
      1.0));
    const auto route =
      autoware::test_utils::parse<std::optional<autoware_planning_msgs::msg::LaneletRoute>>(
        autoware::test_utils::get_absolute_path_to_route(
          "autoware_route_handler", "lane_change_test_route.yaml"));
    ASSERT_TRUE(route);
    route_handler->setRoute(*route);
    planner_data_->route_handler = route_handler;
    data_.reference_path =
      route_handler->getCenterLinePath(route_handler->getPreferredLanelets(), 0.0, 100.0);
    ASSERT_GT(data_.reference_path.points.size(), 60U);
    ego_ = data_.reference_path.points.at(20).point.pose;

    parameters_ = get_wall_parameters();
    parameters_->hard_drivable_bound_margin = 0.3;
    parameters_->soft_drivable_bound_margin = 0.3;
    auto car = parameters_->object_parameters.at(ObjectClassification::UNKNOWN);
    parameters_->object_parameters.emplace(ObjectClassification::CAR, car);
    set_road(-1.5, 6.5);
  }

  void set_road(const double right, const double left)
  {
    data_.left_bound = {at(-15.0, left), at(60.0, left)};
    data_.right_bound = {at(-15.0, right), at(60.0, right)};
  }

  Point at(const double s, const double l) const
  {
    return autoware_utils::calc_offset_pose(ego_, s, l, 0.0).position;
  }

  ObjectData thing(
    const std::vector<std::pair<double, double>> & corners, const uint8_t type,
    const Direction direction) const
  {
    auto o = create_thing(corners, type);
    o.object.kinematics.initial_pose_with_covariance.pose = ego_;
    o.object.object_id = generate_uuid();
    o.envelope_poly = createEnvelopePolygon(o, ego_, 0.0);
    o.direction = direction;
    o.overhang_points = calcEnvelopeOverhangDistance(o, data_.reference_path);
    return o;
  }

  /// 28 Dec 2026, 16:45:10: the end of the concrete wall, passed on its left
  ObjectData wall_end() const
  {
    auto o = thing(
      {{19.1, -1.2}, {20.5, 2.0}, {20.5, -1.2}}, ObjectClassification::UNKNOWN, Direction::RIGHT);
    o.to_road_shoulder_distance = filtering_utils::getRoadShoulderDistance(o, data_, planner_data_);
    o.avoid_margin = filtering_utils::getAvoidMargin(o, planner_data_, parameters_);
    return o;
  }

  /// and what the list called a person beside it, its middle left of the lane's
  ObjectData person() const
  {
    auto o = thing(
      {{17.5, 1.6}, {18.1, 1.6}, {18.1, 2.45}, {17.5, 2.45}}, ObjectClassification::PEDESTRIAN,
      Direction::LEFT);
    o.info = ObjectInfo::ENOUGH_LATERAL_DISTANCE;
    return o;
  }

  ObjectDataArray pass(const double way = 0.0)
  {
    LaneRuler ruler(data_.reference_path, at(0.0, 0.85));
    return passTogether(
      data_, ruler, at(0.0, 0.85), [way](const Point &) { return way; }, planner_data_, parameters_);
  }

  std::shared_ptr<PlannerData> planner_data_;
  std::shared_ptr<AvoidanceParameters> parameters_;
  AvoidancePlanningData data_;
  Pose ego_;
};
}  // namespace

TEST_F(PassTogetherTest, whatStandsAtTheEndOfAWallIsPassedWithIt)
{
  data_.target_objects = {wall_end()};
  data_.other_objects = {person()};
  pass();
  ASSERT_EQ(data_.target_objects.size(), 2U);
  EXPECT_TRUE(data_.other_objects.empty());
  EXPECT_EQ(data_.target_objects.at(0).direction, Direction::RIGHT);
  const auto & with_it = data_.target_objects.at(1);
  EXPECT_EQ(with_it.direction, Direction::RIGHT);
  ASSERT_TRUE(with_it.avoid_margin.has_value());
  // its left edge and at least its hard margin: the vehicle's middle 2.45 + 0.5 + 0.41 m out
  EXPECT_NEAR(with_it.overhang_points.front().first, 2.45, 0.05);
  EXPECT_GE(with_it.avoid_margin.value(), 0.5 + 0.41);
}

TEST_F(PassTogetherTest, whatIsPassedAlongIsStillWatched)
{
  // the safety check gets the same things as if nothing were passed together: whoever stands by the wall, and whoever starts to walk
  // there (for its first second a walking person is still "standing" for the list, isMovingObject)
  parameters_->check_other_object = true;
  parameters_->check_shift_side_lane = true;
  parameters_->check_current_lane = true;
  for (auto & [type, p] : parameters_->object_parameters) p.is_safety_check_target = true;
  parameters_->ego_predicted_path_params.time_resolution = 0.5;
  parameters_->ego_predicted_path_params.time_horizon_for_front_object = 8.0;
  parameters_->ego_predicted_path_params.time_horizon_for_rear_object = 10.0;
  data_.current_lanelets = planner_data_->route_handler->getPreferredLanelets();
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose = ego_;
  planner_data_->self_odometry = odometry;
  const auto ask = [this](const ObjectDataArray & passed_along) {
    DebugData debug;
    return getSafetyCheckTargetObjects(data_, planner_data_, parameters_, true, false, debug, passed_along);
  };
  for (const double speed : {0.0, 1.2}) {
    auto who = person();
    who.object.kinematics.initial_twist_with_covariance.twist.linear.y = -speed;
    who.object.kinematics.predicted_paths.resize(1);
    who.object.kinematics.predicted_paths.front().path = {ego_, ego_};
    who.object.kinematics.predicted_paths.front().time_step = rclcpp::Duration::from_seconds(0.5);
    data_.target_objects = {wall_end()};
    data_.other_objects = {who};
    const auto before = ask({});
    ASSERT_EQ(before.size(), 1U);
    const auto passed_along = pass();
    ASSERT_EQ(data_.target_objects.size(), 2U);  // it is passed with the wall
    const auto after = ask(passed_along);
    ASSERT_EQ(after.size(), 1U);  // and watched as before
    EXPECT_EQ(after.front().uuid, who.object.object_id);
    EXPECT_EQ(after.front().uuid, before.front().uuid);
    EXPECT_NEAR(after.front().initial_twist.linear.y, -speed, epsilon);
    EXPECT_EQ(after.front().predicted_paths.size(), before.front().predicted_paths.size());
  }
}

TEST_F(PassTogetherTest, onlyWithAReasonThatAllowsIt)
{
  parameters_->object_parameters.emplace(
    ObjectClassification::BICYCLE, parameters_->object_parameters.at(ObjectClassification::PEDESTRIAN));
  const auto is_passed = [this](ObjectData o, const ObjectInfo info, const uint8_t type) {
    o.info = info;
    o.object.classification.front().label = type;
    data_.target_objects = {wall_end()};
    data_.other_objects = {o};
    pass();
    return data_.target_objects.size() == 2U;
  };
  EXPECT_TRUE(is_passed(person(), ObjectInfo::ENOUGH_LATERAL_DISTANCE, ObjectClassification::PEDESTRIAN));
  EXPECT_TRUE(is_passed(person(), ObjectInfo::TOO_NEAR_TO_CENTERLINE, ObjectClassification::UNKNOWN));
  // somebody in the middle of the lane; no reason given: somebody in an intersection, or not at the edge of the road
  for (const auto type : {ObjectClassification::PEDESTRIAN, ObjectClassification::BICYCLE}) {
    EXPECT_FALSE(is_passed(person(), ObjectInfo::TOO_NEAR_TO_CENTERLINE, type));
    EXPECT_FALSE(is_passed(person(), ObjectInfo::NONE, type));
    EXPECT_FALSE(is_passed(person(), ObjectInfo::CROSSWALK_USER, type));
  }
  EXPECT_FALSE(is_passed(person(), ObjectInfo::NONE, ObjectClassification::UNKNOWN));
}

TEST_F(PassTogetherTest, bothTargetsOneTooFarOnTheOtherSide)
{
  // the same with the wall's end counted as standing on the left: there is no room to the right of it
  auto end = wall_end();
  end.direction = Direction::LEFT;
  auto wall = thing(
    {{5.0, -1.4}, {18.0, -1.4}, {18.0, -0.1}, {5.0, -0.1}}, ObjectClassification::UNKNOWN,
    Direction::RIGHT);
  data_.target_objects = {wall, end};
  pass();
  ASSERT_EQ(data_.target_objects.size(), 2U);
  EXPECT_EQ(data_.target_objects.at(0).direction, Direction::RIGHT);
  EXPECT_EQ(data_.target_objects.at(1).direction, Direction::RIGHT);
}

TEST_F(PassTogetherTest, whatStandsInTheWayTheVehicleIsOn)
{
  // the wall has a new number and is not trusted yet, the way round it, 3.3 m out, is there: the person is passed as the way does
  auto young = wall_end();
  young.direction = Direction::LEFT;
  young.info = ObjectInfo::UNSTABLE_OBJECT;
  data_.other_objects = {young, person()};
  pass(3.3);
  ASSERT_EQ(data_.target_objects.size(), 1U);
  EXPECT_EQ(
    data_.target_objects.front().object.classification.front().label, ObjectClassification::PEDESTRIAN);
  EXPECT_EQ(data_.target_objects.front().direction, Direction::RIGHT);
  ASSERT_EQ(data_.other_objects.size(), 1U);
  EXPECT_EQ(data_.other_objects.front().direction, Direction::RIGHT);
  // on no way round anything, or on one that clears it, it is let alone
  for (const double way : {0.0, 5.0}) {
    data_.target_objects.clear();
    data_.other_objects = {person()};
    pass(way);
    EXPECT_TRUE(data_.target_objects.empty());
    EXPECT_EQ(data_.other_objects.front().direction, Direction::LEFT);
  }
}

TEST_F(PassTogetherTest, theWayDoesNotChangeSidesForANewNumber)
{
  // drive 1230-221825: the way led 2.5 m to the left round the end of the wall, which came back on the list with its middle left of
  // the lane's, and the way went 0.7 m to the right, into the wall. There is room on both sides of this piece alone
  set_road(-6.0, 6.5);
  auto end = wall_end();
  end.direction = Direction::LEFT;
  data_.target_objects = {end};
  pass(2.5);
  ASSERT_EQ(data_.target_objects.size(), 1U);
  EXPECT_EQ(data_.target_objects.front().direction, Direction::RIGHT);
  // on no way yet its own side counts, and where the way has no room any more too
  data_.target_objects = {end};
  pass(0.0);
  EXPECT_EQ(data_.target_objects.front().direction, Direction::LEFT);
  set_road(-6.0, 2.6);
  data_.target_objects = {end};
  pass(2.5);
  EXPECT_EQ(data_.target_objects.front().direction, Direction::LEFT);
}

TEST_F(PassTogetherTest, notThroughWhereThereIsNoRoom)
{
  set_road(-1.5, 3.3);  // 0.85 m between the person and the edge
  data_.target_objects = {wall_end()};
  data_.other_objects = {person()};
  pass();
  EXPECT_EQ(data_.target_objects.size(), 1U);
  ASSERT_EQ(data_.other_objects.size(), 1U);
  EXPECT_EQ(data_.other_objects.front().direction, Direction::LEFT);
}

TEST_F(PassTogetherTest, notRoundAStandingCarOnTheOtherSide)
{
  // a car that waits in the other lane beside the end of the wall is waited for, as before
  data_.target_objects = {wall_end()};
  auto car = thing(
    {{15.0, 1.8}, {19.0, 1.8}, {19.0, 3.5}, {15.0, 3.5}}, ObjectClassification::CAR, Direction::LEFT);
  data_.other_objects = {car, person()};
  pass();
  EXPECT_EQ(data_.target_objects.size(), 1U);
  ASSERT_EQ(data_.other_objects.size(), 2U);
  EXPECT_EQ(data_.other_objects.at(0).direction, Direction::LEFT);
  EXPECT_EQ(data_.other_objects.at(1).direction, Direction::LEFT);
}

TEST_F(PassTogetherTest, twoThingsWithRoomBetweenKeepTheirSides)
{
  auto far = thing(
    {{45.0, 1.2}, {46.0, 1.2}, {46.0, 2.0}, {45.0, 2.0}}, ObjectClassification::UNKNOWN,
    Direction::LEFT);
  far.info = ObjectInfo::ENOUGH_LATERAL_DISTANCE;
  data_.target_objects = {wall_end()};
  data_.other_objects = {far};
  pass();
  EXPECT_EQ(data_.target_objects.size(), 1U);
  ASSERT_EQ(data_.other_objects.size(), 1U);
  EXPECT_EQ(data_.other_objects.front().direction, Direction::LEFT);
}

TEST_F(PassTogetherTest, aThingNotTrustedYetIsNoTargetButOnTheSideWhereItIsPassed)
{
  auto young = person();
  young.info = ObjectInfo::UNSTABLE_OBJECT;
  auto moving = person();
  moving.move_time = 10.0;
  data_.target_objects = {wall_end()};
  data_.other_objects = {young, moving};
  pass();
  EXPECT_EQ(data_.target_objects.size(), 1U);
  ASSERT_EQ(data_.other_objects.size(), 2U);
  EXPECT_EQ(data_.other_objects.at(0).direction, Direction::RIGHT);
  EXPECT_EQ(data_.other_objects.at(0).info, ObjectInfo::UNSTABLE_OBJECT);
  EXPECT_EQ(data_.other_objects.at(1).direction, Direction::LEFT);
}

TEST(TestUtils, fillObjectEnvelopePolygon)
{
  const auto path = autoware::test_utils::generateTrajectory<PathWithLaneId>(
    50L, 1.0, 20.0, 0.0, 0.0, std::numeric_limits<size_t>::max());

  const auto parameters = get_parameters();

  const auto uuid = generate_uuid();

  const auto object_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                             .position(create_point(2.5, 1.0, 0.0))
                             .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

  const auto nearest_path_pose =
    path.points.at(autoware::motion_utils::findNearestIndex(path.points, object_pose.position))
      .point.pose;

  const auto shape = autoware_perception_msgs::build<Shape>()
                       .type(Shape::BOUNDING_BOX)
                       .footprint(geometry_msgs::msg::Polygon{})
                       .dimensions(create_vector3(2.8284271247461901, 1.41421356237309505, 2.0));

  auto stored_object = create_test_object(
    object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::TRUCK);
  stored_object.object.object_id = uuid;
  stored_object.envelope_poly = createEnvelopePolygon(stored_object, nearest_path_pose, 0.0);
  stored_object.object.kinematics.initial_pose_with_covariance =
    geometry_msgs::build<geometry_msgs::msg::PoseWithCovariance>()
      .pose(object_pose)
      .covariance({1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
                   0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                   0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
  stored_object.error_eclipse_max =
    calcErrorEclipseLongRadius(stored_object.object.kinematics.initial_pose_with_covariance);
  stored_object.direction = Direction::LEFT;

  auto object_data = create_test_object(
    object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::TRUCK);

  // new object.
  {
    ObjectDataArray stored_objects{};

    object_data.object.object_id = generate_uuid();
    object_data.object.kinematics.initial_pose_with_covariance =
      geometry_msgs::build<geometry_msgs::msg::PoseWithCovariance>()
        .pose(object_pose)
        .covariance({1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
                     0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                     0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
    object_data.direction = Direction::LEFT;
    fillObjectEnvelopePolygon(object_data, stored_objects, nearest_path_pose, parameters);

    ASSERT_EQ(object_data.envelope_poly.outer().size(), 5);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).y(), -0.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).y(), 2.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).x(), 4.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).y(), 2.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).x(), 4.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).y(), -0.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).y(), -0.5, epsilon);
  }

  // update envelope polygon by new pose.
  {
    ObjectDataArray stored_objects{stored_object};

    const auto new_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                            .position(create_point(3.0, 0.5, 0.0))
                            .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    object_data.object.object_id = uuid;
    object_data.object.kinematics.initial_pose_with_covariance =
      geometry_msgs::build<geometry_msgs::msg::PoseWithCovariance>().pose(new_pose).covariance(
        {1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
         0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
    object_data.direction = Direction::LEFT;
    fillObjectEnvelopePolygon(object_data, stored_objects, nearest_path_pose, parameters);

    ASSERT_EQ(object_data.envelope_poly.outer().size(), 5);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).y(), -1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).y(), 2.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).x(), 4.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).y(), 2.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).x(), 4.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).y(), -1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).y(), -1.0, epsilon);
  }

  // use previous envelope polygon because new pose's error eclipse long radius is larger than
  // threshold. error eclipse long radius: 2.1213203435596
  {
    ObjectDataArray stored_objects{stored_object};

    const auto new_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                            .position(create_point(3.0, 0.5, 0.0))
                            .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    object_data.object.object_id = uuid;
    object_data.object.kinematics.initial_pose_with_covariance =
      geometry_msgs::build<geometry_msgs::msg::PoseWithCovariance>().pose(new_pose).covariance(
        {2.5, 2.0, 0.0, 0.0, 0.0, 0.0, 2.0, 2.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
         0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
    object_data.direction = Direction::LEFT;
    fillObjectEnvelopePolygon(object_data, stored_objects, nearest_path_pose, parameters);

    ASSERT_EQ(object_data.envelope_poly.outer().size(), 5);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).y(), -0.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).y(), 2.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).x(), 4.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).y(), 2.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).x(), 4.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).y(), -0.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).y(), -0.5, epsilon);
  }

  // use new envelope polygon because new pose's error eclipse long radius is smaller than
  // threshold.
  {
    auto huge_covariance_object = create_test_object(
      object_pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::TRUCK);
    huge_covariance_object.object.object_id = uuid;
    huge_covariance_object.object.kinematics.initial_pose_with_covariance =
      geometry_msgs::build<geometry_msgs::msg::PoseWithCovariance>()
        .pose(object_pose)
        .covariance({5.0, 4.0, 0.0, 0.0, 0.0, 0.0, 4.0, 5.0, 0.0, 0.0, 0.0, 0.0,
                     0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                     0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
    huge_covariance_object.error_eclipse_max = calcErrorEclipseLongRadius(
      huge_covariance_object.object.kinematics.initial_pose_with_covariance);
    huge_covariance_object.direction = Direction::LEFT;

    huge_covariance_object.envelope_poly =
      createEnvelopePolygon(huge_covariance_object, nearest_path_pose, 0.0);

    ObjectDataArray stored_objects{huge_covariance_object};

    const auto new_pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                            .position(create_point(3.0, 0.5, 0.0))
                            .orientation(create_quaternion_from_rpy(0.0, 0.0, deg2rad(45)));

    object_data.object.object_id = uuid;
    object_data.object.kinematics.initial_pose_with_covariance =
      geometry_msgs::build<geometry_msgs::msg::PoseWithCovariance>().pose(new_pose).covariance(
        {2.5, 2.0, 0.0, 0.0, 0.0, 0.0, 2.0, 2.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
         0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
    object_data.direction = Direction::LEFT;
    fillObjectEnvelopePolygon(object_data, stored_objects, nearest_path_pose, parameters);

    ASSERT_EQ(object_data.envelope_poly.outer().size(), 5);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).x(), 1.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).y(), -1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).x(), 1.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).y(), 2.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).x(), 4.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).y(), 2.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).x(), 4.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).y(), -1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).x(), 1.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).y(), -1.0, epsilon);
  }

  // use previous envelope polygon because the new one is within old one.
  {
    ObjectDataArray stored_objects{stored_object};

    object_data.object.object_id = uuid;
    object_data.object.kinematics.initial_pose_with_covariance =
      geometry_msgs::build<geometry_msgs::msg::PoseWithCovariance>()
        .pose(object_pose)
        .covariance({1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
                     0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                     0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
    object_data.direction = Direction::LEFT;
    fillObjectEnvelopePolygon(object_data, stored_objects, nearest_path_pose, parameters);

    ASSERT_EQ(object_data.envelope_poly.outer().size(), 5);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(0).y(), -0.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(1).y(), 2.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).x(), 4.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(2).y(), 2.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).x(), 4.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(3).y(), -0.5, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).x(), 1.0, epsilon);
    EXPECT_NEAR(object_data.envelope_poly.outer().at(4).y(), -0.5, epsilon);
  }
}

/// the wall of 30 Dec 2026 (1230-222507) as it was on the list of two moments, beside the bend of its lane; places from (73505, 41315)
class WallBesideABendTest : public ::testing::Test
{
protected:
  using Corners = std::vector<std::pair<double, double>>;

  static PathWithLaneId lane()
  {
    const Corners middle = {
      {25.44, 8.80},   {21.83, 7.08},   {18.22, 5.36},   {14.61, 3.64},   {10.99, 1.92},   {7.38, 0.20},    {3.77, -1.51},
      {1.95, -2.35},   {0.11, -3.12},   {-1.75, -3.85},  {-3.63, -4.55},  {-5.60, -4.88},  {-7.59, -4.72},  {-9.52, -4.21},
      {-11.38, -3.47}, {-13.13, -2.51}, {-14.73, -1.31}, {-16.05, 0.19},  {-16.99, 1.94},  {-17.85, 3.75},  {-19.56, 7.37}};
    PathWithLaneId path;
    for (size_t i = 0; i + 1 < middle.size(); ++i) {
      const auto & [ax, ay] = middle.at(i);
      const auto & [bx, by] = middle.at(i + 1);
      const int parts = static_cast<int>(std::ceil(std::hypot(bx - ax, by - ay) / 0.5));
      for (int k = 0; k < parts; ++k) {
        PathPointWithLaneId p;
        p.point.pose.position = create_point(ax + (bx - ax) * k / parts, ay + (by - ay) * k / parts, 0.0);
        p.point.pose.orientation = create_quaternion_from_rpy(0.0, 0.0, std::atan2(by - ay, bx - ax));
        path.points.push_back(p);
      }
    }
    return path;
  }

  static ObjectData thing(const Corners & corners, const std::pair<double, double> & place)
  {
    Shape shape;
    shape.type = Shape::POLYGON;
    for (const auto & [x, y] : corners) {
      shape.footprint.points.push_back(
        geometry_msgs::build<geometry_msgs::msg::Point32>().x(x - place.first).y(y - place.second).z(0.0));
    }
    const auto pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                        .position(create_point(place.first, place.second, 0.0))
                        .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));
    auto wall = create_test_object(pose, create_vector3(0.0, 0.0, 0.0), shape, ObjectClassification::UNKNOWN);
    wall.direction = Direction::RIGHT;
    return wall;
  }

  static ObjectData earlier()
  {
    return thing(
      {{-5.50, -0.25}, {1.44, 2.89},   {8.24, 2.91},   {7.45, 1.89},   {-0.65, -1.74}, {-1.59, -2.10}, {-7.41, -4.88}, {-9.36, -5.52},
       {-9.64, -5.36}, {-9.39, -5.85}, {-2.70, -2.97}, {8.99, 2.51},   {8.02, 4.56},   {6.42, 7.47},   {6.25, 7.61},   {3.31, 5.91},
       {-1.22, 3.94},  {-5.34, 2.49},  {-7.02, 1.53},  {-5.89, -0.35}, {-11.26, -2.80}, {-12.39, -3.74}, {-11.76, -3.91}, {-7.33, -1.17}},
      {-1.33, 0.33});
  }
  static ObjectData later()
  {
    return thing(
      {{9.60, 8.82},   {10.65, 9.14},  {10.07, 9.14},   {-6.44, 1.39},   {-6.01, 0.56},   {-2.02, 3.12}, {-1.37, 2.02},
       {-6.93, -0.90}, {-10.70, -2.54}, {-12.17, -3.44}, {-12.25, -3.99}, {-11.76, -4.00}, {2.14, 3.01},  {8.32, 2.70},
       {-1.03, -1.64}, {-8.64, -5.48}, {-10.81, -5.93}, {-11.32, -5.87}, {-10.43, -5.97}, {-9.67, -6.00}, {-2.72, -2.96},
       {8.99, 2.51},   {6.35, 5.46},   {8.29, 8.16}},
      {-2.10, 0.40});
  }

  /// is all of what is seen of it in its envelope
  static bool isAllIn(const ObjectData & o)
  {
    const auto outline = autoware_utils::to_polygon2d(o.object);
    return std::all_of(outline.outer().begin(), outline.outer().end(), [&](const auto & q) {
      return boost::geometry::distance(q, o.envelope_poly) < 0.02;
    });
  }

  /// how far it reaches past the lane's middle [m]
  double reach(ObjectData & object, const ObjectDataArray & registered = {}) const
  {
    const auto idx = autoware::motion_utils::findNearestIndex(path_.points, object.getPosition());
    fillObjectEnvelopePolygon(object, registered, path_.points.at(idx).point.pose, parameters_);
    return calcEnvelopeOverhangDistance(object, path_).front().first;
  }

  PathWithLaneId path_{lane()};
  std::shared_ptr<AvoidanceParameters> parameters_{get_wall_parameters()};
};

TEST_F(WallBesideABendTest, itReachesAsFarAsItsOutline)
{
  const double buffer = parameters_->object_parameters.at(ObjectClassification::UNKNOWN).envelope_buffer_margin;
  auto a = earlier();
  auto b = later();
  EXPECT_NEAR(reach(a), 1.55 + buffer, 0.1);
  EXPECT_NEAR(reach(b), 2.21 + buffer, 0.1);
  EXPECT_TRUE(isAllIn(a));
  EXPECT_TRUE(isAllIn(b));
}

TEST_F(WallBesideABendTest, whatIsThereNowIsAlwaysInIt)
{
  // the next list has the same number 3 m further on: nothing of the new one may be lost for the old one
  const Corners stone = {{-9.5, -3.2}, {-9.0, -3.1}, {-9.1, -2.7}, {-9.6, -2.8}};
  auto before = thing(stone, {-9.3, -3.0});
  before.object.object_id = generate_uuid();
  reach(before);
  auto moved = stone;
  for (auto & [x, y] : moved) x += 3.0;
  auto now = thing(moved, {-6.3, -3.0});
  now.object.object_id = before.object.object_id;
  reach(now, {before});
  EXPECT_TRUE(isAllIn(now));
}

TEST_F(WallBesideABendTest, whatHasNoOutlineIsMeasuredByItsBoxAsBefore)
{
  for (const auto type : {Shape::BOUNDING_BOX, Shape::CYLINDER}) {
    auto o = thing({}, {-6.0, -2.0});
    o.object.shape.type = type;
    o.object.shape.dimensions = create_vector3(0.8, 0.6, 1.7);
    reach(o);
    const auto idx = autoware::motion_utils::findNearestIndex(path_.points, o.getPosition());
    const auto box = createEnvelopePolygon(o, path_.points.at(idx).point.pose, 0.0);
    ASSERT_EQ(o.envelope_poly.outer().size(), box.outer().size());
    for (size_t i = 0; i < box.outer().size(); ++i) {
      EXPECT_NEAR(boost::geometry::distance(o.envelope_poly.outer().at(i), box.outer().at(i)), 0.0, epsilon);
    }
  }
}

TEST(TestUtils, compensateLostTargetObjects)
{
  using namespace std::literals::chrono_literals;

  const auto parameters = get_parameters();

  const auto planner_data = get_planner_data();

  const auto uuid = generate_uuid();

  const auto init_time = rclcpp::Clock{RCL_ROS_TIME}.now();

  ObjectData stored_object;
  stored_object.object.object_id = uuid;
  stored_object.last_seen = init_time;
  stored_object.object.kinematics.initial_pose_with_covariance.pose =
    geometry_msgs::build<geometry_msgs::msg::Pose>()
      .position(create_point(1.0, 1.0, 0.0))
      .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));

  rclcpp::sleep_for(100ms);

  // add stored objects.
  {
    const auto now = rclcpp::Clock{RCL_ROS_TIME}.now();

    ObjectDataArray stored_objects{};

    ObjectData new_object;
    new_object.object.object_id = generate_uuid();
    new_object.last_seen = now;
    new_object.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(2.0, 5.0, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));

    AvoidancePlanningData avoidance_planning_data;
    avoidance_planning_data.target_objects = {new_object};
    avoidance_planning_data.other_objects = {};

    compensateLostTargetObjects(
      stored_objects, avoidance_planning_data, now, planner_data, parameters);
    ASSERT_FALSE(stored_objects.empty());
    EXPECT_EQ(stored_objects.front().object.object_id, new_object.object.object_id);
  }

  // compensate detection lost.
  {
    const auto now = rclcpp::Clock{RCL_ROS_TIME}.now();

    ObjectDataArray stored_objects{stored_object};

    AvoidancePlanningData avoidance_planning_data;
    avoidance_planning_data.target_objects = {};
    avoidance_planning_data.other_objects = {};

    compensateLostTargetObjects(
      stored_objects, avoidance_planning_data, now, planner_data, parameters);
    ASSERT_FALSE(avoidance_planning_data.target_objects.empty());
    EXPECT_EQ(
      avoidance_planning_data.target_objects.front().object.object_id,
      stored_object.object.object_id);
  }

  // update stored objects (same uuid).
  {
    const auto now = rclcpp::Clock{RCL_ROS_TIME}.now();

    ObjectDataArray stored_objects{stored_object};

    ObjectData detected_object;
    detected_object.object.object_id = uuid;
    detected_object.last_seen = now;
    detected_object.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(1.0, 1.0, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));

    AvoidancePlanningData avoidance_planning_data;
    avoidance_planning_data.target_objects = {detected_object};
    avoidance_planning_data.other_objects = {};

    compensateLostTargetObjects(
      stored_objects, avoidance_planning_data, now, planner_data, parameters);
    ASSERT_FALSE(stored_objects.empty());
    EXPECT_EQ(stored_objects.front().last_seen, detected_object.last_seen);
  }

  // update stored objects (detected near the stored object).
  {
    const auto now = rclcpp::Clock{RCL_ROS_TIME}.now();

    ObjectDataArray stored_objects{stored_object};

    ObjectData detected_object;
    detected_object.object.object_id = generate_uuid();
    detected_object.last_seen = now;
    detected_object.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(1.1, 1.1, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));

    AvoidancePlanningData avoidance_planning_data;
    avoidance_planning_data.target_objects = {detected_object};
    avoidance_planning_data.other_objects = {};

    compensateLostTargetObjects(
      stored_objects, avoidance_planning_data, now, planner_data, parameters);
    ASSERT_FALSE(stored_objects.empty());
    EXPECT_EQ(stored_objects.front().last_seen, detected_object.last_seen);
  }

  // don't update stored object because there is no matched object.
  {
    const auto now = rclcpp::Clock{RCL_ROS_TIME}.now();

    ObjectDataArray stored_objects{stored_object};

    ObjectData detected_object;
    detected_object.object.object_id = generate_uuid();
    detected_object.last_seen = now;
    detected_object.object.kinematics.initial_pose_with_covariance.pose =
      geometry_msgs::build<geometry_msgs::msg::Pose>()
        .position(create_point(3.0, 3.0, 0.0))
        .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));

    AvoidancePlanningData avoidance_planning_data;
    avoidance_planning_data.target_objects = {detected_object};
    avoidance_planning_data.other_objects = {};

    compensateLostTargetObjects(
      stored_objects, avoidance_planning_data, now, planner_data, parameters);
    ASSERT_FALSE(stored_objects.empty());
    EXPECT_EQ(stored_objects.front().last_seen, init_time);
  }

  rclcpp::sleep_for(200ms);

  // don't compensate detection lost because time elapses more than threshold.
  {
    const auto now = rclcpp::Clock{RCL_ROS_TIME}.now();

    ObjectDataArray stored_objects{stored_object};

    AvoidancePlanningData avoidance_planning_data;
    avoidance_planning_data.target_objects = {};
    avoidance_planning_data.other_objects = {};

    compensateLostTargetObjects(
      stored_objects, avoidance_planning_data, now, planner_data, parameters);
    EXPECT_TRUE(avoidance_planning_data.target_objects.empty());
  }
}

TEST(TestUtils, calcErrorEclipseLongRadius)
{
  const auto pose = geometry_msgs::build<geometry_msgs::msg::Pose>()
                      .position(create_point(3.0, 3.0, 0.0))
                      .orientation(create_quaternion_from_rpy(0.0, 0.0, 0.0));
  const auto pose_with_covariance =
    geometry_msgs::build<geometry_msgs::msg::PoseWithCovariance>().pose(pose).covariance(
      {5.0, 4.0, 0.0, 0.0, 0.0, 0.0, 4.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
       0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});

  EXPECT_DOUBLE_EQ(calcErrorEclipseLongRadius(pose_with_covariance), 3.0);
}
}  // namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance
