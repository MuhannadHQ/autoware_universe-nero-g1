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

#include <boost/uuid/random_generator.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <thread>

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

TEST(TestUtils, getFullLevelPlace)
{
  const auto path = create_lane_middle();
  const auto parameters = get_wall_parameters();
  const auto planner_data = get_small_vehicle_data();
  constexpr double PREPARE = 1.0;
  constexpr double CONSTANT = 1.45;
  const auto ask = [&](ObjectData thing, const double ego_l, const double room = 15.0) {
    const auto ego = create_point(0.0, ego_l, 0.0);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(path, ego, thing);
    const double far_end = thing.longitudinal + thing.length;
    thing.longitudinal = getFullLevelPlace(
      thing, LaneRuler(path, ego).measure(thing.object), path, ego, {PREPARE, room - PREPARE - CONSTANT, CONSTANT}, planner_data,
      parameters);
    thing.length = far_end - thing.longitudinal;
    return thing;
  };
  // the least room beside the thing's right or left flank on the way that is at its full level where the thing begins now
  const auto least_room = [&](const ObjectData & thing, const double ego_l, const double margin) {
    const double side = thing.direction == Direction::RIGHT ? 1.0 : -1.0;
    const auto outline = LaneRuler(path, create_point(0.0, ego_l, 0.0)).measure(thing.object);
    double level = side * ego_l;
    for (const auto & q : outline) level = std::max(level, side * q.l + 0.41 + margin);
    const double length = thing.longitudinal - CONSTANT - PREPARE;
    double least = std::numeric_limits<double>::max();
    for (const auto & q : outline) {
      if (q.s < 1.25) continue;
      const double x = std::clamp((q.s - CONSTANT - PREPARE) / length, 0.0, 1.0);
      const double across = x < 0.25   ? x / 3.0
                            : x < 0.75 ? 1.0 / 12.0 + (x - 0.25) / 0.6
                                       : 11.0 / 12.0 + (x - 0.75) / 3.0;
      least = std::min(least, side * ego_l + across * (level - side * ego_l) - 0.41 - side * q.l);
    }
    return least;
  };
  // where the car stood, 0.85 m left of the lane's middle: too near to the wall 0.3 m short of it about 6.5 m ahead if it went on. The
  // way out clears all of it and is at its full level only where the wall reaches furthest. (Drive 1230-224857: with the full level
  // asked for where it gets too near, 2.6 m aside within 3.8 m, no way was found from there.)
  {
    const auto wall = ask(create_wall(), 0.85);
    EXPECT_GT(wall.longitudinal, 9.0);
    EXPECT_NEAR(wall.longitudinal + wall.length, 9.6, epsilon);
    EXPECT_GT(least_room(wall, 0.85, 0.3), 0.3 - 0.01);
    auto whole = create_wall();
    whole.avoid_margin = 0.5 + 0.41;
    EXPECT_GT(least_room(ask(whole, 0.85), 0.85, 0.5), 0.5 - 0.01);
  }
  // so far out that it clears all of it: nothing to go round, its near end stays
  EXPECT_NEAR(ask(create_wall(), 3.0).longitudinal, -10.0, epsilon);
  // beside a straight wall with 0.4 m, 4 to 5 m ahead it comes 0.3 m nearer: out to the whole margin there (sim 1230-232549, the way out)
  {
    auto hump = create_thing(
      {{-10.0, -0.3}, {4.0, -0.3}, {5.0, 0.0}, {6.0, -0.3}, {6.0, -0.6}, {-10.0, -0.6}}, ObjectClassification::UNKNOWN);
    hump.avoid_margin = 0.5 + 0.41;
    const auto near = ask(hump, 0.51);
    EXPECT_NEAR(near.longitudinal, 5.0, 0.3);
    EXPECT_GT(least_room(near, 0.51, 0.5), 0.3 - 0.01);
    // with the whole margin everywhere as it goes on: nothing to do, its near end stays
    EXPECT_NEAR(ask(hump, 0.95).longitudinal, -10.0, epsilon);
  }
  // too near to it already where it stands: no way begins there, as before
  EXPECT_NEAR(ask(create_wall(), 0.2).longitudinal, -10.0, epsilon);
  // a thing ahead begins at its near end while the way round it fits before that, else where it comes across the lane
  {
    const auto ahead = create_thing(
      {{3.0, -2.0}, {10.0, 1.0}, {10.0, -2.0}}, ObjectClassification::UNKNOWN);
    EXPECT_NEAR(ask(ahead, 0.85, 2.0).longitudinal, 3.0, epsilon);
    const auto near = ask(ahead, 0.85);
    EXPECT_GT(near.longitudinal, 9.0);
    EXPECT_NEAR(near.longitudinal + near.length, 10.0, epsilon);
    EXPECT_GT(least_room(near, 0.85, 0.3), 0.3 - 0.01);
  }
  // one that stands steep across the lane asks for the full level soon
  {
    const auto steep = create_thing(
      {{-3.0, -0.6}, {5.0, -0.6}, {5.4, 1.2}, {12.0, 1.4}, {12.0, -0.6}}, ObjectClassification::UNKNOWN);
    const auto near = ask(steep, 0.85);
    // at (5.4, 1.2) 1.06 of the 1.26 m have to be done, which the way has behind it after 0.705 of its length: 2.45 + 2.95 / 0.705
    EXPECT_NEAR(near.longitudinal, 6.63, 0.05);
    EXPECT_GT(least_room(near, 0.85, 0.3), 0.3 - 0.01);
  }
  // a parked car straight ahead begins at its near end, near or far
  {
    const auto car = create_thing(
      {{3.0, -0.5}, {7.0, -0.5}, {7.0, 0.9}, {3.0, 0.9}}, ObjectClassification::UNKNOWN);
    EXPECT_NEAR(ask(car, 0.0).longitudinal, 3.0, epsilon);
  }
  // the same on the left
  {
    auto left = create_thing(
      {{-5.0, 1.5}, {4.0, 1.5}, {8.0, -1.0}, {8.0, 2.0}, {-5.0, 2.0}}, ObjectClassification::UNKNOWN);
    left.direction = Direction::LEFT;
    left = ask(left, 0.0);
    EXPECT_GT(left.longitudinal, 7.0);
    EXPECT_GT(least_room(left, 0.0, 0.3), 0.3 - 0.01);
  }
}

TEST(TestUtils, getLeastRoom)
{
  // the car's settings: 0.3 m to the envelope of an unrecognised thing, which is 0.1 m wider than its outline; 0.5 and 0.5 m of a person
  auto parameters = get_wall_parameters();
  parameters->object_parameters.at(ObjectClassification::UNKNOWN).envelope_buffer_margin = 0.1;
  parameters->object_parameters.at(ObjectClassification::PEDESTRIAN).envelope_buffer_margin = 0.5;
  auto wall = create_wall();
  wall.distance_factor = 1.0;  // near
  EXPECT_NEAR(getLeastRoom(wall, parameters), 0.4, epsilon);
  auto person = create_thing({{0.0, 0.0}, {0.5, 0.0}, {0.5, 0.5}}, ObjectClassification::PEDESTRIAN);
  person.distance_factor = 1.0;
  EXPECT_NEAR(getLeastRoom(person, parameters), 1.0, epsilon);
  // and the last question asks for that: 0.6 m beside a person is 0.4 m short, not 0.1 m more than enough
  const auto vehicle = get_small_vehicle_data()->parameters;
  const std::vector<double> arc{0.0, 0.3, 0.6}, way{2.0, 2.0, 2.0};
  const double room = getLeastRoom(person, parameters);
  const auto got = getShortfall(way, arc, 0, {{0.3, 2.0 - 0.41 - 0.6, true, room, room + 0.7}}, vehicle);
  EXPECT_NEAR(got.hard.at(1), 0.4, 1.0e-3);
}

TEST(TestUtils, getShortfall)
{
  const auto vehicle = get_small_vehicle_data()->parameters;  // half 0.41 m wide
  std::vector<double> arc, straight, out;
  for (int i = 0; i < 100; ++i) {
    arc.push_back(0.3 * i);
    straight.push_back(1.0);
    out.push_back(std::min(0.3 * arc.back(), 3.0));  // 0.3 m aside for each metre
  }
  const auto worst = [](const std::vector<double> & v) { return *std::max_element(v.begin(), v.end()); };
  // a flank 0.2 m left of the lane's middle at 10 m, 0.39 m beside the robot: the hard margin (0.3) is there, 0.11 m of the whole missing
  const std::vector<Flank> wall{{10.0, 0.2, true, 0.3, 0.5}};
  auto got = getShortfall(straight, arc, 0, wall, vehicle);
  EXPECT_NEAR(worst(got.hard), 0.0, epsilon);
  EXPECT_NEAR(worst(got.whole), 0.11, 1.0e-3);
  // it is missing while the body is beside it, from the front on until the rear is past
  for (size_t i = 0; i < arc.size(); ++i) {
    const bool is_beside = arc.at(i) >= 10.0 - vehicle.base_link2front && arc.at(i) <= 10.0 + vehicle.base_link2rear;
    EXPECT_EQ(got.whole.at(i) > 0.0, is_beside) << arc.at(i);
  }
  // the same thing on the other side is passed on the wrong side
  EXPECT_GT(worst(getShortfall(straight, arc, 0, {{10.0, 0.2, false, 0.3, 0.5}}, vehicle).hard), 1.0);
  // on a slanted way the body is slanted too: 0.7 m from the line at 5 m along the lane is 0.7 cos(16.7 deg) from it across the body
  const std::vector<Flank> left{{5.0, 2.2, false, 0.3, 0.5}};
  EXPECT_NEAR(worst(getShortfall(out, arc, 0, left, vehicle).hard), 0.3 - (0.7 / std::hypot(1.0, 0.3) - 0.41), 1.0e-3);
}

TEST(TestUtils, betweenTwoWallsOnOppositeSides)
{
  // 28 Dec 2026 at (73484, 41320), the way back, as four judged drives had it: the first wall reaches 2.35 m over the lane's middle, 3 m
  // after it something on the other side begins 3.5 m from it. 3.1 m aside, and 3 m further on at most 2.8: the way back begins behind
  // the one and is far enough back at the other, on the finished path
  const auto vehicle = get_small_vehicle_data()->parameters;
  constexpr double HARD = 0.3, WHOLE = 0.5;
  const double half = 0.5 * vehicle.vehicle_width;
  std::vector<Flank> flanks;
  std::vector<AlongPath> passed, limits;
  for (const auto & [s, l] : std::vector<std::pair<double, double>>{{6.0, 1.5}, {7.0, 2.1}, {8.0, 2.35}, {9.0, 2.25}, {10.0, 1.1}}) {
    flanks.push_back({s, l, true, HARD, WHOLE});
    passed.push_back({s + vehicle.base_link2rear, l + half + WHOLE});
  }
  for (const auto & [s, l] : std::vector<std::pair<double, double>>{{13.0, 3.55}, {14.0, 3.5}, {15.0, 3.4}, {17.0, 3.25}}) {
    flanks.push_back({s, l, false, HARD, WHOLE});
    limits.push_back({s - vehicle.base_link2front, l - half - HARD});
  }
  const double level = 2.35 + half + WHOLE;
  const auto end_of = [&](const double from) { return getReturnEnd(from, level, from + 25.0, 4.0, limits); };
  const double from = getReturnStart(0.0, 13.0 - vehicle.base_link2front, level, passed, end_of);
  const double end = end_of(from);
  std::vector<double> arc, levels, stays;
  for (double s = 0.0; s < 30.0; s += 0.3) {
    arc.push_back(s);
    levels.push_back(level * (1.0 - getPartAcross(std::max(0.0, s - from) / (end - from))));
    stays.push_back(level);
  }
  const auto got = getShortfall(levels, arc, 0, flanks, vehicle);
  EXPECT_LT(*std::max_element(got.hard.begin(), got.hard.end()), 0.02) << "from " << from << " to " << end;
  // the way that stays out is short at the second one, by what the drives had there (0.59 m in 1230-234246)
  const auto too_far = getShortfall(stays, arc, 0, flanks, vehicle);
  EXPECT_GT(*std::max_element(too_far.hard.begin(), too_far.hard.end()), 0.5);
  const auto never = [](const size_t, const double) { return false; };
  EXPECT_FALSE(isWorseWay(got, too_far, 0.05, never));
  EXPECT_TRUE(isWorseWay(too_far, got, 0.05, never));
}

TEST(TestUtils, canBeRepaired)
{
  const auto at = [](const double speed) {
    return [speed](const double across) { return speed * 4.0 * std::cbrt(across / (2.0 * 0.6)) * 1.05 + 0.3; };
  };
  // 23 Dec 2026, driven again in the simulator (1231-213934): 0.16 m short of the hard margin to the next wall 6.7 m ahead, 1.3 m/s. The way
  // came back by 1.3 m until there as sharply as it may: there is no later way that comes back by more. The robot stood before that wall
  // for 6 s, every way that had the room was refused for less beside the first one
  EXPECT_FALSE(canBeRepaired(6.7, 1.34, -0.6, 0.01, 0.16, 1.0, at(1.3)));
  EXPECT_FALSE(canBeRepaired(4.7, 0.84, -0.5, 0.0, 0.22, 1.0, at(1.0)));  // and while it stood
  // (1231-203041) 0.06 m short 25 m ahead, at 2.0 m/s: any later way can have that
  EXPECT_TRUE(canBeRepaired(24.6, 2.0, -0.6, -0.6, 0.56, 1.0, at(2.0)));
}

TEST(TestUtils, isWorseWay)
{
  const auto way = [](const std::vector<double> & hard, const std::vector<double> & whole) { return Shortfall{hard, whole}; };
  const auto never = [](const size_t, const double) { return false; };
  const auto clear = way({0, 0, 0, 0}, {0, 0, 0, 0});
  // what clears everything is good, whatever it replaces: the way comes back into the lane
  EXPECT_FALSE(isWorseWay(clear, clear, 0.05, never));
  EXPECT_FALSE(isWorseWay(clear, way({0, 0.6, 0, 0}, {0, 0.8, 0, 0}), 0.05, never));
  EXPECT_TRUE(isWorseWay(way({0, 0.6, 0, 0}, {0, 0.8, 0, 0}), clear, 0.05, never));
  // sim 1230-235448, 13.45 s: the registered way 0.35 m short at the wall ahead, the new one clears it and is short at the thing after it
  EXPECT_FALSE(isWorseWay(way({0, 0, 0, 0.2}, {0, 0, 0, 0.4}), way({0, 0.35, 0, 0}, {0, 0.55, 0, 0}), 0.05, never));
  // and 0.5 s before: the new one had less room at the wall than the one it replaced
  EXPECT_TRUE(isWorseWay(way({0, 0.35, 0, 0}, {0, 0.55, 0, 0}), way({0, 0.02, 0, 0.2}, {0, 0.2, 0, 0.4}), 0.05, never));
  // the hard margin is there on both: the whole one counts
  EXPECT_TRUE(isWorseWay(way({0, 0, 0, 0}, {0, 0.15, 0, 0}), way({0, 0, 0, 0}, {0, 0, 0.2, 0}), 0.05, never));
  EXPECT_FALSE(isWorseWay(way({0, 0, 0, 0}, {0, 0.04, 0, 0}), clear, 0.05, never));

  // 23 Dec 2026, driven again in the simulator (1231-203041): the new way has 0.35 m less room at the wall beside the robot, the one it
  // replaces is 0.06 m short of the hard margin 25 m ahead. That is laid anew before the robot is there
  const auto far = [](const size_t i, const double) { return i == 3; };
  const auto short_beside = way({0, 0, 0, 0}, {0, 0.4, 0, 0});
  const auto short_ahead = way({0, 0, 0, 0.06}, {0, 0.05, 0, 0.56});
  EXPECT_TRUE(isWorseWay(short_beside, short_ahead, 0.05, far));
  EXPECT_FALSE(isWorseWay(short_ahead, short_beside, 0.05, far));
  // the hard margin beside the robot counts before all, and what is far ahead where nothing else differs
  EXPECT_TRUE(isWorseWay(way({0, 0.1, 0, 0}, {0, 0.6, 0, 0}), way({0, 0, 0, 0.5}, {0, 0.5, 0, 1.0}), 0.05, far));
  EXPECT_TRUE(isWorseWay(way({0, 0, 0, 0.5}, {0, 0.1, 0, 1.0}), way({0, 0, 0, 0}, {0, 0.1, 0, 0.4}), 0.05, far));
}

/// 24 Dec 2026, driven again in the simulator (0101-025523, 37.8 to 41.4 s): past the wall on the right the robot comes back from 1.05 m and goes on to
/// -0.5 m, past the one on the left. Too sharp, that line was not made as sharp as is comfortable, like every other one that leads back: the
/// whole plan was refused, 43 times, and the robot stood
TEST(TestUtils, leadsBack)
{
  EXPECT_TRUE(leadsBack(1.05, -0.50));
  EXPECT_TRUE(leadsBack(-1.05, 0.50));
  EXPECT_TRUE(leadsBack(1.05, 0.30));
  EXPECT_TRUE(leadsBack(-0.60, -0.50));
  EXPECT_TRUE(leadsBack(1.05, 0.0));
  // a way out, from the lane's middle or further out
  EXPECT_FALSE(leadsBack(0.0, -0.50));
  EXPECT_FALSE(leadsBack(0.05, -0.50));
  EXPECT_FALSE(leadsBack(0.50, 1.05));
  EXPECT_FALSE(leadsBack(-0.50, -0.60));
  EXPECT_FALSE(leadsBack(0.50, 0.50));
}

/// 24 Dec 2026, real clouds (0101-014645, 31.08 s): the wall on the right ends 7 m ahead, the robot goes back past it, 0.08 m further in every metre.
/// One curve to the plan's next level (0.70 m) is nearer to the wall than the way it is on, for as long as it asked: 0.37 m at the wall's end. With the
/// sideways motion stopped first the plan has more room than that way
TEST(TestUtils, askJoins)
{
  const std::vector<std::pair<double, double>> wall{{-1.5, 0.05}, {-0.5, -0.01}, {0.5, 0.01}, {1.5, 0.03}, {2.0, -0.03}, {3.0, -0.02}, {4.0, -0.31}, {4.5, -0.43},
                                                    {5.0, -0.49}, {5.5, -0.82}, {6.0, -1.11}, {6.5, -1.15}, {7.0, -1.29}, {7.5, -1.40}, {8.0, -1.67}, {8.5, -2.05}};
  std::vector<Flank> flanks;
  for (const auto & [s, l] : wall) flanks.push_back({s, l, true, 0.4, 0.9});
  // every 0.9 m, as they were laid
  const std::vector<double> registered{1.55, 1.45, 1.35, 1.17, 0.96, 0.73, 0.49, 0.25, 0.05, -0.15, -0.29};
  const std::vector<double> one_curve{1.55, 1.43, 1.20, 0.94, 0.75, 0.70, 0.70, 0.58, 0.26, -0.10, -0.28};
  const std::vector<double> stops_first{1.55, 1.49, 1.47, 1.41, 1.01, 0.71, 0.70, 0.58, 0.26, -0.10, -0.28};
  BehaviorPathPlannerParameters vehicle = get_small_vehicle_data()->parameters;
  std::vector<double> arc;
  for (int i = 0; i < 30; ++i) arc.push_back(0.3 * i);
  const auto shortfall = [&](const std::vector<double> & way) {
    std::vector<double> levels;
    for (int i = 0; i < 30; ++i) levels.push_back(way.at(i / 3) + (i % 3) / 3.0 * (way.at(i / 3 + 1) - way.at(i / 3)));
    return getShortfall(levels, arc, 0, flanks, vehicle);
  };
  const auto is_nearer = [&](const std::vector<double> & way) {
    return isWorseWay(shortfall(way), shortfall(registered), 0.05, [&](const size_t i, const double) { return arc.at(i) > 5.0; });
  };
  ASSERT_TRUE(is_nearer(one_curve)) << "the test itself";
  std::vector<int> asked;
  std::optional<int> taken;
  askJoins([&](const int first) -> std::optional<int> {
    asked.push_back(first);
    const int join = std::max(first, 3);  // no line it is on ends before the change, and it does not stand
    if (is_nearer(join == 3 ? one_curve : stops_first)) return join;
    taken = join;
    return std::nullopt;
  });
  EXPECT_EQ(asked, (std::vector<int>{1, 4}));
  ASSERT_TRUE(taken);
  EXPECT_EQ(taken.value(), 4);
  // each is asked once, and when all are nearer the way the robot is on stays
  asked.clear();
  askJoins([&](const int first) -> std::optional<int> {
    asked.push_back(first);
    return first;
  });
  EXPECT_EQ(asked, (std::vector<int>{1, 2, 3, 4}));
}

TEST(TestUtils, meetsLevels)
{
  AvoidLine way;
  way.start_longitudinal = 0.0;
  way.end_longitudinal = 8.0;
  way.end_shift_length = 2.4;
  AvoidLine first;  // half way the one curve is 1.20 m aside
  first.end_longitudinal = 4.0;
  first.end_shift_length = 1.19;
  EXPECT_TRUE(meetsLevels(way, {first, way}, 0, 1));
  first.end_shift_length = 1.23;  // cut to the hard margin already: 3 cm less is nearer than allowed
  EXPECT_FALSE(meetsLevels(way, {first, way}, 0, 1));
  first.end_shift_length = -1.23;
  way.end_shift_length = -2.4;
  EXPECT_FALSE(meetsLevels(way, {first, way}, 0, 1));
}

TEST(TestUtils, getReturnEnd)
{
  // 28 Dec 2026, 16:45:21: from 4.3 m aside at 12.65 m ahead back over 27 m, with a low thing on the left at 18.4 m that lets the
  // vehicle be 2.24 m aside
  const std::vector<AlongPath> thing{{18.4, 2.24}, {19.2, 2.3}};
  const double end = getReturnEnd(12.65, 4.3, 39.35, 6.0, thing);
  EXPECT_LT(end, 26.0);
  EXPECT_GT(end, 20.0);
  // and it is as far back there as it has to be, along the curve the path shifter makes
  PathShifter shifter;
  auto path = create_lane_middle();
  shifter.setPath(path);
  ShiftLine line;
  line.start = path.points.at(20).point.pose;
  line.end = path.points.at(20 + static_cast<size_t>(std::floor(end - 12.65))).point.pose;
  line.start_shift_length = 0.0;
  line.end_shift_length = -4.3;
  shifter.addShiftLine(line);
  ShiftedPath shifted;
  ASSERT_TRUE(shifter.generate(&shifted, true, SHIFT_TYPE::SPLINE));
  EXPECT_LT(4.3 + shifted.shift_length.at(20 + 6), 2.24 + 0.25);
  // nothing there, or cleared anyway: as long as ever; no way back short enough: the shortest
  EXPECT_NEAR(getReturnEnd(12.65, 4.3, 39.35, 6.0, {}), 39.35, epsilon);
  EXPECT_NEAR(getReturnEnd(12.65, 4.3, 39.35, 6.0, {{18.4, 5.0}}), 39.35, epsilon);
  EXPECT_NEAR(getReturnEnd(12.65, 4.3, 39.35, 6.0, {{14.0, 0.5}}), 18.65, epsilon);
  EXPECT_NEAR(getReturnEnd(12.65, 4.3, 15.0, 6.0, {{14.0, 0.5}}), 15.0, epsilon);
  // drive 1230-225828 past the wall's end: from 3.0 m aside at 4.2 m ahead, a wall on the left that lets it be 2.6 m aside at 6.75 m
  // and 2.5 m further on. It was led back over 24 m and stood 0.2 m from that wall
  {
    const std::vector<AlongPath> wall{{4.75, 3.26}, {5.75, 2.89}, {6.75, 2.6}, {7.75, 2.5}, {12.0, 2.5}, {18.0, 2.5}};
    const double back = getReturnEnd(4.2, 3.0, 28.8, 7.8, wall);
    EXPECT_NEAR(back, 13.3, 0.2);
  }
  // the same to the other side
  EXPECT_NEAR(getReturnEnd(12.65, -4.3, 39.35, 6.0, {{18.4, -2.24}}), end, 0.5);
}

TEST(TestUtils, getReturnStart)
{
  // drive 1230-230521, 24.0 s: 3.25 m aside beside the wall's end, that needs (with 0.5 m to it) more than that until 3.35 m, 3.01 m
  // until 4.35 m and 1.63 m until 5.35 m; a way back from there is 15 m long
  const std::vector<AlongPath> wall_end{{1.35, 2.44}, {2.35, 3.07}, {3.35, 3.34}, {4.35, 3.01}, {5.35, 1.63}};
  const auto end_of = [](const double from) { return from + 15.0; };
  const double start = getReturnStart(0.0, 6.75, 3.25, wall_end, end_of);
  EXPECT_NEAR(start, 3.35, 0.31);
  for (const auto & q : wall_end) {
    if (q.s <= start) continue;
    EXPECT_GT(3.25 * (1.0 - getPartAcross((q.s - start) / 15.0)), std::min(q.l, 3.25) - 0.03);
  }
  EXPECT_NEAR(getReturnStart(0.0, 6.75, 3.25, {}, end_of), 0.0, epsilon);              // nothing to pass
  // 3.0 m until 9 m ahead: the curve has that after 0.23 of its length
  EXPECT_NEAR(getReturnStart(0.0, 6.75, 3.25, {{9.0, 3.0}}, end_of), 9.0 - 0.24 * 15.0, 0.31);
  EXPECT_NEAR(getReturnStart(0.0, 6.75, 3.25, {{20.0, 3.0}}, end_of), 6.75, epsilon);  // clear of it from nowhere before
  for (double across = 0.05; across < 1.0; across += 0.1) {
    EXPECT_NEAR(getPartAcross(getPartAlong(across)), across, 1.0e-6);
  }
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
    data_.current_lanelets = route_handler->getPreferredLanelets();
    ASSERT_GT(data_.reference_path.points.size(), 60U);
    // a lane as at the wall: the road's edge on its right, on its left a lane
    for (const auto & lane : route_handler->getLaneletMapPtr()->laneletLayer) {
      const bool is_left =
        route_handler->getLeftLanelet(lane, true, true).has_value() || !route_handler->getLeftOppositeLanelets(lane).empty();
      const bool is_right =
        route_handler->getRightLanelet(lane, true, true).has_value() || !route_handler->getRightOppositeLanelets(lane).empty();
      if (is_left && !is_right) edge_lane_ = lane;
    }
    ASSERT_NE(edge_lane_.id(), lanelet::InvalId);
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
    // left of the lane's middle, oncoming traffic beyond: "never avoid it", with no reason given
    o.info = ObjectInfo::NONE;
    o.overhang_lanelet = edge_lane_;
    o.stop_time = 3.5;
    // its place is its middle
    for (auto & q : o.object.shape.footprint.points) {
      q.x -= 17.8;
      q.y -= 2.0;
    }
    o.object.kinematics.initial_pose_with_covariance.pose.position = at(17.8, 2.0);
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
  lanelet::ConstLanelet edge_lane_;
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
  EXPECT_GE(with_it.avoid_margin.value(), 0.5 + 0.41 - epsilon);  // at least the least room to its envelope
}

TEST_F(PassTogetherTest, theWayRoundWhoStandsIsLaidWithAReserve)
{
  // a way laid at the least room exactly has less of it once its levels are rounded (0.1 m) and their edge has moved (0.06 m): 28 Dec 2026,
  // 14:52, it was laid at 0.91 m to the envelope and every second list said it was too near
  data_.target_objects = {wall_end()};
  data_.other_objects = {person()};
  pass();
  ASSERT_EQ(data_.target_objects.size(), 2U);
  EXPECT_NEAR(getReserve(parameters_), 0.5 * parameters_->quantize_size + 0.06, epsilon);
  const ObjectDataArray gone_round{data_.target_objects.at(1)};
  auto & who = data_.target_objects.at(1);
  who.avoid_margin = 0.5 + 0.41;
  const auto wall_margin = data_.target_objects.at(0).avoid_margin;
  keepReserve(data_.target_objects, gone_round, planner_data_, parameters_);
  ASSERT_TRUE(who.avoid_margin.has_value());
  EXPECT_NEAR(who.avoid_margin.value(), 0.5 + 0.41 + getReserve(parameters_), epsilon);
  EXPECT_EQ(data_.target_objects.at(0).avoid_margin, wall_margin);  // only who stands there
  who.avoid_margin = 1.5;  // more is not taken away
  keepReserve(data_.target_objects, gone_round, planner_data_, parameters_);
  EXPECT_NEAR(who.avoid_margin.value(), 1.5, epsilon);
  // the road has the least room, but not the reserve: no way is asked for
  who.avoid_margin = 0.5 + 0.41;
  who.to_road_shoulder_distance = parameters_->hard_drivable_bound_margin + 0.41 + 0.5 + 0.41 + 0.05;
  keepReserve(data_.target_objects, gone_round, planner_data_, parameters_);
  EXPECT_FALSE(who.avoid_margin.has_value());
  // and nobody is taken along there: the vehicle's middle 2.45 + 0.5 + 0.41 m out, 0.41 + 0.3 m to the edge, 0.05 m over
  set_road(-1.5, 2.45 + 0.5 + 0.41 + 0.41 + 0.3 + 0.05);
  data_.target_objects = {wall_end()};
  data_.other_objects = {person()};
  pass();
  EXPECT_EQ(data_.target_objects.size(), 1U);
}

TEST_F(PassTogetherTest, whoIsGoneRoundIsWatchedUntilTheyAreBehind)
{
  // as on the car: only the lane beside ours is looked at; whoever stands in our own lane was in no list of the safety check
  parameters_->check_other_object = true;
  parameters_->check_shift_side_lane = true;
  parameters_->check_current_lane = false;
  for (auto & [type, p] : parameters_->object_parameters) {
    p.is_safety_check_target = true;
    p.moving_time_threshold = 1.0;
    p.moving_speed_threshold = 0.28;
  }
  parameters_->ego_predicted_path_params.time_resolution = 0.5;
  parameters_->ego_predicted_path_params.time_horizon_for_front_object = 8.0;
  parameters_->ego_predicted_path_params.time_horizon_for_rear_object = 10.0;
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose = ego_;
  planner_data_->self_odometry = odometry;

  auto who = person();
  // the same outline, their middle in our own lane
  for (auto & q : who.object.shape.footprint.points) q.y += 0.5;
  who.object.kinematics.initial_pose_with_covariance.pose.position = at(17.8, 1.5);
  who.object.kinematics.predicted_paths.resize(1);
  who.object.kinematics.predicted_paths.front().path = {ego_, ego_};
  who.object.kinematics.predicted_paths.front().time_step = rclcpp::Duration::from_seconds(0.5);

  std::vector<UUID> ids;
  const auto watched = [&](const ObjectData & o) {
    data_.target_objects = {wall_end()};
    data_.other_objects = {o};
    const auto passed_along = pass();
    LaneRuler ruler_now(data_.reference_path, at(0.0, 0.85));
    const auto gone_round = getGoneRound(ids, passed_along, data_, ruler_now, planner_data_);
    DebugData debug;
    const auto ret =
      getSafetyCheckTargetObjects(data_, planner_data_, parameters_, true, false, debug, passed_along, gone_round);
    return std::count_if(ret.begin(), ret.end(), [&](const auto & t) { return t.uuid == o.object.object_id; });
  };
  // they stand and are gone round, whatever heading the list gives them: asked for their room, not by this check (it stretches them along
  // their heading; the block at the wall's end had every heading from 0 to 350 degrees while it stood)
  LaneRuler ruler(data_.reference_path, at(0.0, 0.85));
  std::vector<double> arc;
  for (const auto & q : data_.reference_path.points) {
    arc.push_back(autoware::motion_utils::calcSignedArcLength(data_.reference_path.points, ego_.position, q.point.pose.position));
  }
  const auto keeps_room = [&](const double level) {
    return keepsRoomToWhoStands(
      std::vector<double>(arc.size(), level), arc, 20, getGoneRound(ids, {}, data_, ruler, planner_data_), ruler, planner_data_->parameters,
      parameters_);
  };
  const double least = getLeastRoom(who, parameters_);
  for (int heading = 0; heading < 360; heading += 10) {
    auto turned = who;
    const double yaw = heading * M_PI / 180.0;
    auto & pose = turned.object.kinematics.initial_pose_with_covariance.pose;
    pose.orientation = autoware_utils::calc_offset_pose(ego_, 0.0, 0.0, 0.0, yaw).orientation;
    for (auto & q : turned.object.shape.footprint.points) {  // the same outline on the ground
      const double x = q.x, y = q.y;
      q.x = std::cos(yaw) * x + std::sin(yaw) * y;
      q.y = -std::sin(yaw) * x + std::cos(yaw) * y;
    }
    EXPECT_EQ(watched(turned), 0) << heading;
    EXPECT_EQ(data_.target_objects.size(), 2U);
    EXPECT_TRUE(keeps_room(2.45 + 0.41 + least)) << heading;
    EXPECT_FALSE(keeps_room(2.45 + 0.41 + least - 0.03)) << heading;  // to the centimetre: the reserve is in the plan
    EXPECT_FALSE(keeps_room(2.0)) << heading;  // through them
  }
  // off the list for a cycle: not forgotten
  data_.target_objects = {wall_end()};
  data_.other_objects.clear();
  EXPECT_TRUE(getGoneRound(ids, {}, data_, ruler, planner_data_).empty());
  EXPECT_EQ(ids.size(), 1U);
  // they set off straight across, 1.2 m/s: the list calls them no longer standing at once, moving after a second
  auto walks = who;
  walks.object.kinematics.initial_twist_with_covariance.twist.linear.x = 1.2;
  walks.object.kinematics.initial_pose_with_covariance.pose.orientation =
    autoware_utils::calc_offset_pose(ego_, 0.0, 0.0, 0.0, -M_PI_2).orientation;
  walks.object.shape = create_thing({{-0.3, -0.3}, {0.3, -0.3}, {0.3, 0.3}, {-0.3, 0.3}}, ObjectClassification::PEDESTRIAN).object.shape;
  walks.stop_time = 0.0;
  for (const double move_time : {0.1, 1.1}) {
    walks.move_time = move_time;
    EXPECT_EQ(watched(walks), 1) << move_time;
    EXPECT_EQ(data_.target_objects.size(), 1U);
  }
  // the list calls them moving now and fills neither longitudinal nor length for them: beside us they are kept, behind our rear not
  walks.info = ObjectInfo::MOVING_OBJECT;
  walks.longitudinal = 0.0;
  walks.length = 0.0;
  auto & place = walks.object.kinematics.initial_pose_with_covariance.pose.position;
  place = at(0.0, 2.6);
  EXPECT_EQ(watched(walks), 1);
  EXPECT_EQ(ids.size(), 1U);
  place = at(-4.0, 1.5);
  EXPECT_EQ(watched(walks), 0);
  EXPECT_TRUE(ids.empty());

  // whom no way goes round is asked for as before: in our own lane not at all
  auto crossing = who;
  crossing.is_within_intersection = true;
  EXPECT_EQ(watched(crossing), 0);
}

TEST_F(PassTogetherTest, whoIsNotGoneRoundStaysWhereTheListHasThem)
{
  // somebody in an intersection stays in the list the safety check reads, in the same cycle
  auto crossing = person();
  crossing.is_within_intersection = true;
  data_.target_objects = {wall_end()};
  data_.other_objects = {crossing};
  EXPECT_TRUE(pass().empty());
  ASSERT_EQ(data_.other_objects.size(), 1U);
  EXPECT_EQ(data_.other_objects.front().object.object_id, crossing.object.object_id);
  EXPECT_EQ(data_.other_objects.front().direction, Direction::LEFT);

  // the road ends 0.8 m beyond the person: the room to them and the vehicle do not fit there. Nobody changes sides, the vehicle waits
  set_road(-1.5, 2.45 + 0.8);
  data_.target_objects = {wall_end()};
  data_.other_objects = {person()};
  EXPECT_TRUE(pass().empty());
  EXPECT_EQ(data_.target_objects.size(), 1U);
  ASSERT_EQ(data_.other_objects.size(), 1U);
  EXPECT_EQ(data_.other_objects.front().direction, Direction::LEFT);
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
  EXPECT_TRUE(is_passed(person(), ObjectInfo::TOO_NEAR_TO_CENTERLINE, ObjectClassification::UNKNOWN));
  for (const auto type : {ObjectClassification::PEDESTRIAN, ObjectClassification::BICYCLE}) {
    // who stands is asked for with the side on which the wall is passed
    EXPECT_TRUE(is_passed(person(), ObjectInfo::NONE, type));
    EXPECT_TRUE(is_passed(person(), ObjectInfo::ENOUGH_LATERAL_DISTANCE, type));
    // who has just stopped, or walks, is not
    auto passer_by = person();
    passer_by.stop_time = 2.9;
    EXPECT_FALSE(is_passed(passer_by, ObjectInfo::NONE, type));
    EXPECT_FALSE(is_passed(passer_by, ObjectInfo::ENOUGH_LATERAL_DISTANCE, type));
    passer_by.stop_time = 10.0;
    passer_by.move_time = 1.1;
    EXPECT_FALSE(is_passed(passer_by, ObjectInfo::MOVING_OBJECT, type));
    // in an intersection, whatever the reason the list was given first; at a crosswalk; a lane on the other side too
    auto crossing = person();
    crossing.is_within_intersection = true;
    EXPECT_FALSE(is_passed(crossing, ObjectInfo::NONE, type));
    EXPECT_FALSE(is_passed(crossing, ObjectInfo::ENOUGH_LATERAL_DISTANCE, type));
    EXPECT_FALSE(is_passed(person(), ObjectInfo::CROSSWALK_USER, type));
    auto between = person();
    for (const auto & lane : planner_data_->route_handler->getLaneletMapPtr()->laneletLayer) {
      if (planner_data_->route_handler->getRightLanelet(lane, true, true).has_value()) between.overhang_lanelet = lane;
    }
    ASSERT_NE(between.overhang_lanelet.id(), edge_lane_.id());
    EXPECT_FALSE(is_passed(between, ObjectInfo::NONE, type));
  }
  // in the middle of the lane
  parameters_->threshold_distance_object_is_on_center = 2.5;
  EXPECT_FALSE(is_passed(person(), ObjectInfo::NONE, ObjectClassification::PEDESTRIAN));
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

TEST_F(PassTogetherTest, aRememberedWayBackEndsBeforeWhatStandsThereNow)
{
  // drive 1230-225828 past the wall's end, 18.3 s: 3.0 m aside, the way back registered from 4.2 to 28.8 m ahead before the wall on the
  // left was in sight (its numbers in the lane's frame)
  auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
  odometry.pose.pose = ego_;
  odometry.pose.pose.position = at(0.0, 3.0);
  odometry.twist.twist.linear.x = 1.7;
  const auto & points = data_.reference_path.points;
  data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, at(0.0, 3.0));
  for (size_t i = 0; i < points.size(); ++i) {
    data_.arclength_from_ego.push_back(
      autoware::motion_utils::calcSignedArcLength(points, at(0.0, 3.0), i));
  }

  const auto line = [&](const double from, const double to, const double start, const double end) {
    AvoidLine l;
    l.start_longitudinal = from;
    l.end_longitudinal = to;
    l.start_shift_length = start;
    l.end_shift_length = end;
    l.id = generate_uuid();
    fillAdditionalInfoFromLongitudinal(data_, l);
    return l;
  };
  const AvoidLineArray registered{line(0.0, 4.2, 3.0, 3.0), line(4.2, 28.8, 3.0, 0.0)};

  auto helper = std::make_shared<AvoidanceHelper>(parameters_);
  helper->setData(planner_data_);
  helper->setPreviousReferencePath(data_.reference_path);
  ShiftedPath way;
  way.path = data_.reference_path;
  for (const auto arc : data_.arclength_from_ego) {
    way.shift_length.push_back(arc < 4.2 ? 3.0 : std::max(0.0, 3.0 * (28.8 - arc) / 24.6));
  }
  helper->setPreviousSplineShiftPath(way);
  helper->setPreviousLinearShiftPath(way);

  const auto remembered_end = [&](const bool is_wall) {
    data_.other_objects.clear();
    if (is_wall) {
      data_.other_objects.push_back(thing(
        {{4.0, 4.92}, {5.0, 4.39}, {6.0, 3.97}, {7.0, 3.6}, {8.0, 3.31}, {9.0, 3.24}, {20.0, 3.15}, {20.0, 5.0}, {4.0, 5.0}},
        ObjectClassification::UNKNOWN, Direction::LEFT));
    }
    ShiftLineGenerator generator(parameters_);
    generator.setData(planner_data_);
    generator.setHelper(helper);
    generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 3.0)));
    PathShifter shifter;
    shifter.setPath(data_.reference_path);
    generator.setPathShifter(shifter);
    generator.neroAnchorSetMemory(registered, data_, -1.0e9, registered.size());
    DebugData debug;
    generator.update(data_, debug);
    double end = 0.0;
    for (const auto & l : generator.getRawRegisteredShiftLine()) {
      if (std::abs(l.end_shift_length) < 0.1) end = std::max(end, l.end_longitudinal);
    }
    return end;
  };
  EXPECT_NEAR(remembered_end(false), 28.8, 1.0);  // nothing there: as it was laid
  // as sharp as is comfortable at 1.7 m/s with these parameters: 11.4 m long
  EXPECT_GT(remembered_end(true), 13.0);
  EXPECT_LT(remembered_end(true), 16.5);
}

TEST_F(PassTogetherTest, whoTheWayLeavesOnItsInsideDoesNotCallItBack)
{
  // the list of 22 Dec 2026, 17:35:48: on the way round a car, 1.0 m aside, back in the lane at 45 m. 25 m ahead a person, new on the list,
  // 0.1 m left of the lane's middle: right of the way. The way back was laid anew before them, from 11.7 to 23.1 m
  auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
  odometry.pose.pose = ego_;
  odometry.pose.pose.position = at(0.0, 1.0);
  odometry.twist.twist.linear.x = 1.7;
  const auto & points = data_.reference_path.points;
  data_.reference_path_rough = data_.reference_path;
  data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, at(0.0, 1.0));
  for (size_t i = 0; i < points.size(); ++i) {
    data_.arclength_from_ego.push_back(autoware::motion_utils::calcSignedArcLength(points, at(0.0, 1.0), i));
  }
  AvoidLineArray registered(2);
  const auto lay = [&](AvoidLine & l, const double from, const double to, const double start, const double end) {
    l.start_longitudinal = from;
    l.end_longitudinal = to;
    l.start_shift_length = start;
    l.end_shift_length = end;
    l.id = generate_uuid();
    fillAdditionalInfoFromLongitudinal(data_, l);
  };
  lay(registered.at(0), 0.0, 30.0, 1.0, 1.0);
  lay(registered.at(1), 30.0, 45.0, 1.0, 0.0);
  auto helper = std::make_shared<AvoidanceHelper>(parameters_);
  helper->setData(planner_data_);
  helper->setPreviousReferencePath(data_.reference_path);
  ShiftedPath way;
  way.path = data_.reference_path;
  for (const auto arc : data_.arclength_from_ego) way.shift_length.push_back(arc < 30.0 ? 1.0 : std::max(0.0, (45.0 - arc) / 15.0));
  helper->setPreviousSplineShiftPath(way);
  helper->setPreviousLinearShiftPath(way);
  const auto remembered_end = [&](const double l) {  // [m] where the middle of the person is, + left
    auto who = thing({{-0.3, -0.3}, {0.3, -0.3}, {0.3, 0.3}, {-0.3, 0.3}}, ObjectClassification::PEDESTRIAN, Direction::LEFT);
    who.object.kinematics.initial_pose_with_covariance.pose.position = at(25.0, l);
    data_.other_objects = {who};
    ShiftLineGenerator generator(parameters_);
    generator.setData(planner_data_);
    generator.setHelper(helper);
    generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 1.0)));
    PathShifter shifter;
    shifter.setPath(data_.reference_path);
    generator.setPathShifter(shifter);
    generator.neroAnchorSetMemory(registered, data_, -1.0e9, registered.size());
    DebugData debug;
    generator.update(data_, debug);
    double end = 0.0;
    for (const auto & l_ : generator.getRawRegisteredShiftLine()) {
      if (std::abs(l_.end_shift_length) < 0.1) end = std::max(end, l_.end_longitudinal);
    }
    return end;
  };
  EXPECT_NEAR(remembered_end(0.1), 45.0, 1.0);  // on the inside: the way back stays where it was laid, behind them
  EXPECT_LT(remembered_end(1.2), 25.0);         // in the way, left of the lane's middle: back before them, as before
  EXPECT_LT(remembered_end(1.9), 25.0);         // on its outside, nearer than the hard margin
}

TEST_F(PassTogetherTest, aLongThingIsOnTheSideOnWhichTheWayLeavesAllOfIt)
{
  auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
  odometry.pose.pose = ego_;
  data_.reference_path_rough = data_.reference_path;
  const auto & points = data_.reference_path.points;
  data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, at(0.0, 0.0));
  for (size_t i = 0; i < points.size(); ++i) {
    data_.arclength_from_ego.push_back(autoware::motion_utils::calcSignedArcLength(points, at(0.0, 0.0), i));
  }
  // of a wall 10 m long, 10 m ahead, from 0.4 m right to `left` m left of the lane's middle: its middle is left of it
  const auto is_on_right = [&](const double left, const std::function<double(double)> & way) {
    auto wall = thing({{-5.0, -0.4}, {5.0, -0.4}, {5.0, left}, {-5.0, left}}, ObjectClassification::UNKNOWN, Direction::LEFT);
    wall.object.kinematics.initial_pose_with_covariance.pose.position = at(15.0, 0.0);
    data_.other_objects = {wall};
    auto helper = std::make_shared<AvoidanceHelper>(parameters_);
    helper->setData(planner_data_);
    helper->setPreviousReferencePath(data_.reference_path);
    ShiftedPath shifted;
    shifted.path = data_.reference_path;
    for (const auto arc : data_.arclength_from_ego) shifted.shift_length.push_back(way(arc));
    helper->setPreviousSplineShiftPath(shifted);
    helper->setPreviousLinearShiftPath(shifted);
    ShiftLineGenerator generator(parameters_);
    generator.setData(planner_data_);
    generator.setHelper(helper);
    generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 0.0)));
    PathShifter shifter;
    shifter.setPath(data_.reference_path);
    generator.setPathShifter(shifter);
    DebugData debug;
    generator.update(data_, debug);
    const auto & flanks = generator.getFlanks();
    EXPECT_FALSE(flanks.empty());
    const auto on_right = std::count_if(flanks.begin(), flanks.end(), [](const auto & q) { return q.on_right; });
    EXPECT_TRUE(on_right == 0 || on_right == static_cast<int64_t>(flanks.size()));
    return on_right > 0;
  };
  const double clear = 0.5 * planner_data_->parameters.vehicle_width;
  const auto level = [&](const double) { return 0.5 + clear + 0.1; };
  EXPECT_TRUE(is_on_right(0.5, level));  // past all of it
  // rising along it, clear of it at its middle and through its near end: as the lane has it
  const auto rising = [&](const double s) { return 0.2 + std::clamp((s - 10.0) / 10.0, 0.0, 1.0) * 2.0 * (0.4 + clear); };
  EXPECT_FALSE(is_on_right(0.5, rising));
  // the same way, begun early enough
  EXPECT_TRUE(is_on_right(0.5, [&](const double s) { return rising(s + 8.0); }));
  EXPECT_FALSE(is_on_right(0.5, [](const double) { return 0.0; }));  // no way
}

/// a thing on the left is passed on its right, the way is laid and registered; then the list loses the thing
class RememberedOnTheLeftTest : public PassTogetherTest
{
protected:
  void SetUp() override
  {
    PassTogetherTest::SetUp();
    data_.reference_path_rough = data_.reference_path;
    // as on the car
    parameters_->max_right_shift_length = 5.0;
    parameters_->max_left_shift_length = 5.0;
    parameters_->lateral_execution_threshold = 0.05;
    parameters_->quantize_size = 0.1;
    helper_ = std::make_shared<AvoidanceHelper>(parameters_);
    helper_->setData(planner_data_);
    helper_->setPreviousReferencePath(data_.reference_path);
    generator_ = std::make_unique<ShiftLineGenerator>(parameters_);
    generator_->setData(planner_data_);
    generator_->setHelper(helper_);
    PathShifter shifter;
    shifter.setPath(data_.reference_path);
    generator_->setPathShifter(shifter);
  }

  /// [m] furthest right at `s`: of the lines, or as the path is drawn on them
  static double level_of(const AvoidLineArray & lines, const double s, const bool is_drawn = false)
  {
    double l = 0.0;
    for (const auto & line : lines) {
      if (s < line.start_longitudinal || s > line.end_longitudinal) continue;
      const double along = (s - line.start_longitudinal) / std::max(line.end_longitudinal - line.start_longitudinal, 1.0e-3);
      const double part = is_drawn ? getPartAcross(along) : along;
      l = std::min(l, line.start_shift_length + part * (line.end_shift_length - line.start_shift_length));
    }
    return l;
  }

  void drive_to(const double s)  // on the way that is laid
  {
    s_ = s;
    const auto here = at(s, level_of(way_round_, s));
    auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
    odometry.pose.pose = ego_;
    odometry.pose.pose.position = here;
    odometry.twist.twist.linear.x = 0.8;
    const auto & points = data_.reference_path.points;
    data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, here);
    data_.reference_pose = points.at(data_.ego_closest_path_index).point.pose;
    data_.arclength_from_ego.clear();
    for (size_t i = 0; i < points.size(); ++i) {
      data_.arclength_from_ego.push_back(autoware::motion_utils::calcSignedArcLength(points, here, i));
    }
    ShiftedPath way;
    way.path = data_.reference_path;
    for (const auto arc : data_.arclength_from_ego) way.shift_length.push_back(level_of(way_round_, s + arc));
    helper_->setPreviousSplineShiftPath(way);
    helper_->setPreviousLinearShiftPath(way);
  }

  AvoidLineArray next_list()
  {
    generator_->setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(s_, level_of(way_round_, s_))));
    DebugData debug;
    generator_->update(data_, debug);
    return generator_->generate(data_, debug);
  }

  void lay_way_round(ObjectData o)
  {
    drive_to(0.0);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, 0.0), o);
    o.avoid_margin = 1.5;  // 0.3 m right of the lane's middle
    o.avoid_required = true;
    data_.target_objects = {o};
    data_.other_objects.clear();
    way_round_ = next_list();
    ASSERT_FALSE(way_round_.empty()) << "the test itself: no way round is laid";
    generator_->setRawRegisteredShiftLine(way_round_, data_);
    data_.target_objects.clear();
  }

  double s_{0.0};
  AvoidLineArray way_round_;
  std::shared_ptr<AvoidanceHelper> helper_;
  std::unique_ptr<ShiftLineGenerator> generator_;
};

TEST_F(RememberedOnTheLeftTest, itStaysOnTheLeft)
{
  // 31 Dec 2026, simulator 1231-071235, 55.18 s: the concrete block 16.8 to 18.5 m ahead, 1.2 to 2.2 m left of the lane's middle. The list
  // lost it; as soon as the line that leads out was gone from the memory, what the way was made for counted as standing on the right: the way
  // was 3.5 m short at 58.46 s, up to 7.2 m where the robot stood, and every way further aside was the worse one. There that line was gone 17
  // to 19 m before the block; here it is passed: the order of the lines that are left is the same
  ASSERT_NO_FATAL_FAILURE(lay_way_round(
    thing({{16.8, 1.8}, {17.3, 1.2}, {18.5, 1.9}, {18.4, 2.2}, {17.2, 2.2}}, ObjectClassification::UNKNOWN, Direction::LEFT)));
  for (const double s : {5.0, 15.0, 18.0}) {  // on the way there, and beside it, the line that leads out behind the robot
    drive_to(s);
    next_list();
    const auto & flanks = generator_->getFlanks();
    ASSERT_FALSE(flanks.empty()) << s;
    EXPECT_TRUE(std::none_of(flanks.begin(), flanks.end(), [](const auto & q) { return q.on_right; })) << "the robot at " << s << " m";
    const auto short_of = getShortfall(
      helper_->getPreviousSplineShiftPath().shift_length, data_.arclength_from_ego, data_.ego_closest_path_index, flanks,
      planner_data_->parameters);
    EXPECT_LT(*std::max_element(short_of.hard.begin(), short_of.hard.end()), 0.1) << "the robot at " << s << " m";
  }
}

TEST_F(RememberedOnTheLeftTest, itIsPassedBeforeTheWayBack)
{
  // a wall on the left, 16.8 to 26.8 m ahead. Beside it the list has lost it, and something on the right, 34 m ahead, calls the way back
  ASSERT_NO_FATAL_FAILURE(
    lay_way_round(thing({{16.8, 1.2}, {26.8, 1.2}, {26.8, 2.2}, {16.8, 2.2}}, ObjectClassification::UNKNOWN, Direction::LEFT)));
  drive_to(18.0);
  next_list();
  ASSERT_NEAR(level_of(generator_->getRawRegisteredShiftLine(), 26.0 - s_), -0.3, 0.05) << "the test itself: not the way as it was laid";
  const double before = level_of(generator_->getRawRegisteredShiftLine(), 34.0 - s_);
  data_.other_objects = {
    thing({{34.0, -0.81}, {35.0, -0.81}, {35.0, -1.8}, {34.0, -1.8}}, ObjectClassification::UNKNOWN, Direction::RIGHT)};
  next_list();
  const auto lines = generator_->getRawRegisteredShiftLine();
  EXPECT_GT(level_of(lines, 34.0 - s_), before + 0.05) << "the test itself: nothing calls the way back";
  // the way out was laid further aside than the wall needs; until the robot's rear is past it, it has its whole margin
  const auto & margins = parameters_->object_parameters.at(ObjectClassification::UNKNOWN);
  const double whole = 0.5 * planner_data_->parameters.vehicle_width + margins.lateral_hard_margin + margins.lateral_soft_margin;
  for (double s = s_; s < 26.8 + planner_data_->parameters.base_link2rear; s += 0.5) {
    EXPECT_LT(level_of(lines, s - s_, true), 1.2 - whole + 0.02 + 1.0e-3) << "the way back begins beside the wall, at " << s << " m";  // 0.02 m: getReturnStart
  }
}

/// 1.0 m aside round something, back in the lane 30 to 45 m ahead; what stands 25 m ahead on the outer side calls the way back
class CalledBackTest : public PassTogetherTest
{
protected:
  void SetUp() override
  {
    PassTogetherTest::SetUp();
    parameters_->object_last_seen_threshold = 2.0;
    data_.reference_path_rough = data_.reference_path;
    drive_to(0.0);
    somebody_ = thing({{-0.3, -0.3}, {0.3, -0.3}, {0.3, 0.3}, {-0.3, 0.3}}, ObjectClassification::PEDESTRIAN, Direction::LEFT);
    somebody_.object.kinematics.initial_pose_with_covariance.pose.position = at(25.0, 1.9);
    inner_ = thing({{-0.3, -0.3}, {0.3, -0.3}, {0.3, 0.3}, {-0.3, 0.3}}, ObjectClassification::PEDESTRIAN, Direction::RIGHT);
    inner_.object.kinematics.initial_pose_with_covariance.pose.position = at(28.0, -0.9);

    helper_ = std::make_shared<AvoidanceHelper>(parameters_);
    helper_->setData(planner_data_);
    helper_->setPreviousReferencePath(data_.reference_path);
    set_level(1.0);
    generator_ = std::make_unique<ShiftLineGenerator>(parameters_);
    generator_->setData(planner_data_);
    generator_->setHelper(helper_);
    PathShifter shifter;
    shifter.setPath(data_.reference_path);
    generator_->setPathShifter(shifter);
    generator_->neroAnchorSetMemory({lay(0.0, 30.0, 1.0, 1.0), lay(30.0, 45.0, 1.0, 0.0)}, data_, -1.0e9, 2);
  }

  AvoidLine lay(const double from, const double to, const double start, const double end) const
  {
    AvoidLine l;
    l.start_longitudinal = from;
    l.end_longitudinal = to;
    l.start_shift_length = start;
    l.end_shift_length = end;
    l.id = generate_uuid();
    fillAdditionalInfoFromLongitudinal(data_, l);
    return l;
  }

  void drive_to(const double s)
  {
    s_ = s;
    auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
    odometry.pose.pose = ego_;
    odometry.pose.pose.position = at(s, 1.0);
    odometry.twist.twist.linear.x = 1.7;
    const auto & points = data_.reference_path.points;
    data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, at(s, 1.0));
    data_.arclength_from_ego.clear();
    for (size_t i = 0; i < points.size(); ++i) {
      data_.arclength_from_ego.push_back(autoware::motion_utils::calcSignedArcLength(points, at(s, 1.0), i));
    }
  }

  void set_level(const double level)  // [m] the robot's own, on the way it drives
  {
    ShiftedPath way;
    way.path = data_.reference_path;
    for (const auto arc : data_.arclength_from_ego) {
      way.shift_length.push_back(arc < 30.0 ? level : std::max(0.0, level * (45.0 - arc) / 15.0));
    }
    helper_->setPreviousSplineShiftPath(way);
    helper_->setPreviousLinearShiftPath(way);
  }

  /// where the way is back in the lane [m from where the robot was at first], `dt` s after the list before; 0 if there is no way
  double next_list(const ObjectDataArray & things, const double dt = 0.1)
  {
    auto & stamp = std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry)->header.stamp;
    stamp = rclcpp::Time(stamp) + rclcpp::Duration::from_seconds(dt);
    data_.other_objects = things;
    generator_->setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(s_, 1.0)));
    DebugData debug;
    generator_->update(data_, debug);
    double end = 0.0;
    for (const auto & l : generator_->getRawRegisteredShiftLine()) {
      if (std::abs(l.end_shift_length) < 0.1) end = std::max(end, l.end_longitudinal + s_);
    }
    return end;
  }

  void register_way()  // the plan of this cycle is registered: made from the lines the memory has now
  {
    auto plan = generator_->getRawRegisteredShiftLine();
    for (auto & l : plan) l.parent_ids = {l.id};
    generator_->neroAnchorSetMemory(plan, data_, -1.0e9, 0);
  }

  static constexpr double BEFORE_THEM = 26.0;  // [m] they stand at 25 m, the path has a point a metre
  double s_{0.0};
  ObjectData somebody_;
  ObjectData inner_;
  std::shared_ptr<AvoidanceHelper> helper_;
  std::unique_ptr<ShiftLineGenerator> generator_;
};

TEST_F(CalledBackTest, asLaidWhenTheyAreGone)
{
  // 22 Dec 2026, 17:35:48: a person was on the list for 0.4 s; the way back was laid anew before them and stayed when they were gone
  for (size_t i = 0; i < 4; ++i) EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  EXPECT_LT(next_list({}, 1.5), BEFORE_THEM);
  EXPECT_NEAR(next_list({}, 1.0), 45.0, 1.0);
}

TEST_F(CalledBackTest, alsoIfTheWayBackWasRegistered)
{
  EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  register_way();
  EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  EXPECT_NEAR(next_list({}, 2.5), 45.0, 1.0);
}

TEST_F(CalledBackTest, notForAMomentWithoutThem)
{
  // they stand there and the list loses them: for one list, for a second
  for (size_t i = 0; i < 30; ++i) EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  EXPECT_LT(next_list({}), BEFORE_THEM);
  EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  register_way();
  for (size_t i = 0; i < 10; ++i) EXPECT_LT(next_list({}), BEFORE_THEM);
  EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
}

TEST_F(CalledBackTest, theListSpeaksIfTheyAreOnItSomewhereElse)
{
  EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  auto aside = somebody_;
  aside.object.kinematics.initial_pose_with_covariance.pose.position = at(25.0, 5.0);
  EXPECT_NEAR(next_list({aside}), 45.0, 1.0);
}

TEST_F(CalledBackTest, onceBegunTheWayBackIsDriven)
{
  EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  set_level(0.85);
  EXPECT_LT(next_list({}), BEFORE_THEM);
  for (size_t i = 0; i < 5; ++i) EXPECT_LT(next_list({}, 1.0), BEFORE_THEM);
}

TEST_F(CalledBackTest, atTheSamePlaceOnTheMap)
{
  EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  drive_to(5.0);
  set_level(1.0);
  EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  EXPECT_NEAR(next_list({}, 2.5), 45.0, 1.0);
}

TEST_F(CalledBackTest, notAtTheMomentTheySetOff)
{
  // they stood there and begin to walk: they are on the list, and stand on it no more
  for (size_t i = 0; i < 30; ++i) EXPECT_LT(next_list({somebody_}), BEFORE_THEM);
  auto walker = somebody_;
  walker.move_time = 10.0;
  EXPECT_LT(next_list({walker}), BEFORE_THEM);
  EXPECT_LT(next_list({walker}, 1.5), BEFORE_THEM);
  EXPECT_NEAR(next_list({}, 1.0), 45.0, 1.0);
}

TEST_F(PassTogetherTest, laidAnewTenTimesItIsStillOneWay)
{
  // a narrow place: the thing on the right needs the way until 12 m, the one on the left lets the robot be 1.5 m aside at 8 m, the way
  // is 2.5 m aside. And beside a wall. The robot stands, the way is laid anew every cycle
  auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
  odometry.pose.pose = ego_;
  const auto & points = data_.reference_path.points;
  for (const bool is_narrow : {true, false}) {
    const double ego_l = is_narrow ? 2.5 : 1.0;
    odometry.pose.pose.position = at(0.0, ego_l);
    data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, at(0.0, ego_l));
    data_.arclength_from_ego.clear();
    for (size_t i = 0; i < points.size(); ++i) {
      data_.arclength_from_ego.push_back(autoware::motion_utils::calcSignedArcLength(points, at(0.0, ego_l), i));
    }
    const auto on_right = is_narrow ? thing({{2.0, -0.4}, {11.0, -0.4}, {11.0, 0.2}, {2.0, 0.2}}, ObjectClassification::UNKNOWN, Direction::RIGHT)
                                    : thing(
                                        {{-10.0, -0.3}, {4.5, -0.2}, {5.5, 0.2}, {6.5, 0.2}, {7.5, -0.3}, {7.5, -0.9}, {-10.0, -0.9}},
                                        ObjectClassification::UNKNOWN, Direction::RIGHT);
    auto target = on_right;  // its need is there every cycle, so its memory is
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, ego_l), target);
    target.avoid_margin = 0.5 + 0.41;
    target.avoid_required = true;
    data_.target_objects = {target};
    data_.other_objects.clear();
    data_.reference_path_rough = data_.reference_path;
    if (is_narrow) {
      data_.other_objects.push_back(thing(
        {{8.0, 2.21}, {9.0, 2.21}, {9.0, 3.0}, {8.0, 3.0}}, ObjectClassification::UNKNOWN, Direction::LEFT));
    }
    AvoidLine hold;
    hold.start_longitudinal = is_narrow ? -1.0 : 0.0;
    hold.end_longitudinal = is_narrow ? 13.0 : 17.0;
    hold.start_shift_length = ego_l;
    hold.end_shift_length = is_narrow ? ego_l : 0.0;
    hold.id = generate_uuid();
    hold.object = on_right;
    fillAdditionalInfoFromLongitudinal(data_, hold);
    auto helper = std::make_shared<AvoidanceHelper>(parameters_);
    helper->setData(planner_data_);
    helper->setPreviousReferencePath(data_.reference_path);
    ShiftedPath way;
    way.path = data_.reference_path;
    way.shift_length.assign(points.size(), ego_l);
    helper->setPreviousSplineShiftPath(way);
    helper->setPreviousLinearShiftPath(way);
    AvoidLineArray memory{hold};
    std::vector<size_t> sizes;
    for (int cycle = 0; cycle < 10; ++cycle) {
      ShiftLineGenerator generator(parameters_);
      generator.setData(planner_data_);
      generator.setHelper(helper);
      generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, ego_l)));
      PathShifter shifter;
      shifter.setPath(data_.reference_path);
      generator.setPathShifter(shifter);
      generator.neroAnchorSetMemory(memory, data_, -1.0e9, 1);
      DebugData debug;
      generator.update(data_, debug);
      memory = generator.getRawRegisteredShiftLine();
      sizes.push_back(memory.size());
    }
    std::ostringstream ss;
    for (const auto size : sizes) ss << " " << size;
    for (const auto size : sizes) EXPECT_LE(size, sizes.front()) << (is_narrow ? "narrow:" : "beside a wall:") << ss.str();
    std::cout << (is_narrow ? "narrow:" : "beside a wall:") << ss.str() << std::endl;
    EXPECT_LE(sizes.front(), 3U);
    if (is_narrow) {
      for (const auto & l : memory) {  // what is too far aside is gone
        if (l.start_longitudinal <= 8.0 && l.end_longitudinal > 8.0) {
          EXPECT_LE(l.start_shift_length + getPartAcross((8.0 - l.start_longitudinal) / (l.end_longitudinal - l.start_longitudinal)) * (l.end_shift_length - l.start_shift_length), 1.5 + 0.1);
        }
      }
    }
  }
}

TEST_F(PassTogetherTest, theStopsKeepTheNearEnd)
{
  // the way round what comes across the lane further ahead may be at its full level later; where the thing begins stays, a stop before
  // it (no way out) is where it was
  auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
  odometry.pose.pose = ego_;
  const auto & points = data_.reference_path.points;
  data_.reference_path_rough = data_.reference_path;
  data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, at(0.0, 0.0));
  for (size_t i = 0; i < points.size(); ++i) {
    data_.arclength_from_ego.push_back(autoware::motion_utils::calcSignedArcLength(points, at(0.0, 0.0), i));
  }
  auto wall = thing({{4.0, -1.2}, {10.0, 0.6}, {10.0, -1.2}}, ObjectClassification::UNKNOWN, Direction::RIGHT);
  fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, 0.0), wall);
  wall.avoid_margin = 0.5 + 0.41;
  wall.avoid_required = true;
  data_.target_objects = {wall};
  auto helper = std::make_shared<AvoidanceHelper>(parameters_);
  helper->setData(planner_data_);
  helper->setPreviousReferencePath(data_.reference_path);
  ShiftedPath way;
  way.path = data_.reference_path;
  way.shift_length.assign(points.size(), 0.0);
  helper->setPreviousSplineShiftPath(way);
  helper->setPreviousLinearShiftPath(way);
  ShiftLineGenerator generator(parameters_);
  generator.setData(planner_data_);
  generator.setHelper(helper);
  generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 0.0)));
  PathShifter shifter;
  shifter.setPath(data_.reference_path);
  generator.setPathShifter(shifter);
  DebugData debug;
  generator.update(data_, debug);
  ASSERT_EQ(data_.target_objects.size(), 1U);
  // the way round it is at its full level only further on
  EXPECT_GT(
    getFullLevelPlace(
      wall, LaneRuler(data_.reference_path, at(0.0, 0.0)).measure(wall.object), data_.reference_path, at(0.0, 0.0), {1.0, 12.0, 1.45},
      planner_data_, parameters_),
    wall.longitudinal + 1.0);
  EXPECT_NEAR(data_.target_objects.front().longitudinal, wall.longitudinal, epsilon);
  EXPECT_NEAR(data_.target_objects.front().length, wall.length, epsilon);
}

TEST_F(PassTogetherTest, aRememberedWayBackWaitsUntilWhatWeAreBesideIsPassed)
{
  // the way out, sim 1230-232549, 29 s: 1.0 m aside beside the wall on the right, whose hump (0.2 m past the lane's middle) is 6 m ahead,
  // and the way back begins here. It came to the hump 0.28 m from it and stood there
  auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
  odometry.pose.pose = ego_;
  odometry.pose.pose.position = at(0.0, 1.0);
  odometry.twist.twist.linear.x = 1.0;
  const auto & points = data_.reference_path.points;
  data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, at(0.0, 1.0));
  for (size_t i = 0; i < points.size(); ++i) {
    data_.arclength_from_ego.push_back(autoware::motion_utils::calcSignedArcLength(points, at(0.0, 1.0), i));
  }
  AvoidLine back;
  back.start_longitudinal = 0.0;
  back.end_longitudinal = 17.0;
  back.start_shift_length = 1.0;
  back.end_shift_length = 0.0;
  back.id = generate_uuid();
  fillAdditionalInfoFromLongitudinal(data_, back);

  auto helper = std::make_shared<AvoidanceHelper>(parameters_);
  helper->setData(planner_data_);
  helper->setPreviousReferencePath(data_.reference_path);
  ShiftedPath way;
  way.path = data_.reference_path;
  for (const auto arc : data_.arclength_from_ego) way.shift_length.push_back(std::clamp(1.0 - arc / 17.0, 0.0, 1.0));
  helper->setPreviousSplineShiftPath(way);
  helper->setPreviousLinearShiftPath(way);

  const auto level_at = [&](const bool is_wall, const double s, const bool is_lost = false) {
    data_.other_objects.clear();
    if (is_wall) {
      data_.other_objects.push_back(thing(
        {{-10.0, -0.3}, {4.5, -0.2}, {5.5, 0.2}, {6.5, 0.2}, {7.5, -0.3}, {7.5, -0.9}, {-10.0, -0.9}}, ObjectClassification::UNKNOWN,
        Direction::RIGHT));
    }
    ShiftLineGenerator generator(parameters_);
    generator.setData(planner_data_);
    generator.setHelper(helper);
    generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 1.0)));
    PathShifter shifter;
    shifter.setPath(data_.reference_path);
    generator.setPathShifter(shifter);
    generator.neroAnchorSetMemory({back}, data_, -1.0e9, 1);
    DebugData debug;
    generator.update(data_, debug);
    if (is_lost) {  // on this list, not on the next one
      data_.other_objects.clear();
      generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 1.0)));
      generator.update(data_, debug);
    }
    double level = 0.0;
    for (const auto & l : generator.getRawRegisteredShiftLine()) {
      if (s < l.start_longitudinal || s >= l.end_longitudinal) continue;
      const double x = (s - l.start_longitudinal) / (l.end_longitudinal - l.start_longitudinal);
      level = std::max(level, l.start_shift_length + getPartAcross(x) * (l.end_shift_length - l.start_shift_length));
    }
    return level;
  };
  // 0.2 m of the wall, 0.41 m of the vehicle and at least 0.3 m between them until its rear has passed the hump
  for (const double s : {1.0, 3.0, 5.0, 6.8}) EXPECT_GT(level_at(true, s), 0.91 - 0.02);
  EXPECT_LT(level_at(true, 22.0), 0.5);  // and back after it
  // lost by the list while the robot is beside it: what has to be passed is remembered
  for (const double s : {1.0, 3.0, 5.0, 6.8}) EXPECT_GT(level_at(true, s, true), 0.91 - 0.02);
  // nothing beside it: as it was laid, from 1 to 17 m (the path has a point a metre), half way back in the middle
  EXPECT_NEAR(level_at(false, 9.0), 0.5, 0.05);
  EXPECT_LT(level_at(false, 6.8), 0.8);
}

/// 23 Dec 2026, 19:25: 1.8 m aside, a long wall beside the robot on the right; the way was filed under a thing further on. That needed
/// little, so its lines were cut, and the way led back through the wall. The wall is the one of the test before this
class CutBesideAWallTest : public PassTogetherTest
{
protected:
  enum class Wall { NONE, NO_TARGET, NO_ROOM, LOST_AT_THE_CUT, LOST_AFTER_THE_CUT };

  /// the least the way is aside beside the wall [m], after the cut: {the memory, the level the fresh plan asks for}
  std::pair<double, double> least_beside(const Wall wall, const double robot = 1.0)
  {
    constexpr int CUT = 11;  // the cycle in which the small need has lasted for 1.0 s
    auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
    odometry.pose.pose = ego_;
    odometry.pose.pose.position = at(0.0, robot);
    odometry.twist.twist.linear.x = 1.0;
    parameters_->max_right_shift_length = 5.0;
    parameters_->max_left_shift_length = 5.0;
    parameters_->lateral_execution_threshold = 0.05;
    parameters_->quantize_size = 0.1;
    data_.reference_path_rough = data_.reference_path;
    const auto & points = data_.reference_path.points;
    data_.ego_closest_path_index = autoware::motion_utils::findNearestIndex(points, at(0.0, robot));
    data_.reference_pose = points.at(data_.ego_closest_path_index).point.pose;
    for (size_t i = 0; i < points.size(); ++i) {
      data_.arclength_from_ego.push_back(autoware::motion_utils::calcSignedArcLength(points, at(0.0, robot), i));
    }
    auto further_on = thing({{24.0, -1.6}, {26.0, -1.6}, {26.0, -0.6}, {24.0, -0.6}}, ObjectClassification::CAR, Direction::RIGHT);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, robot), further_on);
    further_on.avoid_margin = 0.5 + 0.41;  // 0.3 m left of the lane's middle
    further_on.avoid_required = true;
    auto beside = thing(
      {{-10.0, -0.3}, {4.5, -0.2}, {5.5, 0.2}, {6.5, 0.2}, {7.5, -0.3}, {7.5, -0.9}, {-10.0, -0.9}}, ObjectClassification::UNKNOWN,
      Direction::RIGHT);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, robot), beside);
    const auto drawn = [](const AvoidLineArray & lines, const double s) {
      double level = 0.0;
      for (const auto & l : lines) {
        if (s < l.start_longitudinal || s >= l.end_longitudinal) continue;
        const double part = getPartAcross((s - l.start_longitudinal) / (l.end_longitudinal - l.start_longitudinal));
        level = std::max(level, l.start_shift_length + part * (l.end_shift_length - l.start_shift_length));
      }
      return level;
    };
    auto helper = std::make_shared<AvoidanceHelper>(parameters_);
    helper->setData(planner_data_);
    helper->setPreviousReferencePath(data_.reference_path);
    ShiftedPath way;
    way.path = data_.reference_path;
    way.shift_length.assign(points.size(), robot);
    helper->setPreviousSplineShiftPath(way);
    helper->setPreviousLinearShiftPath(way);
    ShiftLineGenerator generator(parameters_);
    generator.setData(planner_data_);
    generator.setHelper(helper);
    PathShifter shifter;
    shifter.setPath(data_.reference_path);
    generator.setPathShifter(shifter);
    if (robot > 0.0) {  // the way was laid when the thing further on needed all of it, and is filed under it
      further_on.avoid_margin = 0.6 + robot;
      data_.target_objects = {further_on};
      generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, robot)));
      DebugData debug;
      generator.update(data_, debug);
      AvoidLine out;  // on its level from the robot on until it is passed, then back: both made for its lines of this cycle
      for (const auto & l : debug.step1_current_shift_line) out.parent_ids.push_back(l.id);
      out.start_longitudinal = -2.0;
      out.end_longitudinal = 27.0;
      out.start_shift_length = robot;
      out.end_shift_length = robot;
      out.id = generate_uuid();
      auto back = out;
      back.id = generate_uuid();
      back.start_longitudinal = 27.0;
      back.end_longitudinal = 44.0;
      back.end_shift_length = 0.0;
      AvoidLineArray plan{out, back};
      fillAdditionalInfoFromLongitudinal(data_, plan);
      generator.neroAnchorSetMemory(plan, data_, -1.0e9, plan.size());
      std::cout << "laid: plan " << plan.size() << " memory";
      for (const auto & l : generator.getRawRegisteredShiftLine()) {
        std::cout << " [" << l.start_longitudinal << ">" << l.end_longitudinal << " " << l.start_shift_length << ">" << l.end_shift_length
                  << (l.object->object.object_id == further_on.object.object_id ? " further on]" : " other]");
      }
      std::cout << std::endl;
      if (drawn(generator.getRawRegisteredShiftLine(), 3.0) < robot - 0.05) return {-1.0, -1.0};  // the test itself: no way is laid
      further_on.avoid_margin = 0.5 + 0.41;
    }

    std::pair<double, double> least{9.0, 9.0};
    for (int cycle = 0; cycle < CUT + 4; ++cycle) {
      odometry.header.stamp = rclcpp::Time(odometry.header.stamp) + rclcpp::Duration::from_seconds(0.1);
      const bool is_lost = (wall == Wall::LOST_AT_THE_CUT && cycle == CUT - 1) || (wall == Wall::LOST_AFTER_THE_CUT && cycle == CUT);
      data_.target_objects = {further_on};
      data_.other_objects.clear();
      if (wall == Wall::NO_ROOM) {
        auto target = beside;
        target.info = ObjectInfo::INSUFFICIENT_DRIVABLE_SPACE;
        data_.target_objects.push_back(target);
      } else if (wall != Wall::NONE && !is_lost) {
        data_.other_objects.push_back(beside);
      }
      generator.setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, robot)));
      DebugData debug;
      generator.update(data_, debug);
      generator.generate(data_, debug);
      const auto asked = [&](const double s) {
        const auto after = std::lower_bound(data_.arclength_from_ego.begin(), data_.arclength_from_ego.end(), s);
        return debug.total_shift.at(after - data_.arclength_from_ego.begin());
      };
      const auto memory = generator.getRawRegisteredShiftLine();
      std::cout << "cycle " << cycle << (is_lost ? " (lost)" : "") << " memory";
      for (const double s : {1.0, 3.0, 5.0, 6.8}) {
        std::cout << " " << drawn(memory, s) << "/" << asked(s);
        least.first = std::min(least.first, drawn(memory, s));
        least.second = std::min(least.second, asked(s));
      }
      std::cout << " lines " << memory.size() << std::endl;
    }
    return least;
  }

  /// the memory is cut only with the switch the vehicle has, and that is read once in a process: each question in its own
  template <class Ask>
  void on_the_vehicle(const Ask & ask)
  {
    ::testing::FLAGS_gtest_death_test_style = "threadsafe";
    setenv("NERO_SOA_REPLAN_ANCHOR", "0.2,1.0", 1);
    EXPECT_EXIT(std::exit(ask() ? 0 : 1), ::testing::ExitedWithCode(0), "");
    unsetenv("NERO_SOA_REPLAN_ANCHOR");
  }

  static constexpr double NEED = 0.91 - 0.02;  // 0.2 m of the wall, 0.41 m of the vehicle and at least 0.3 m between them
  bool stays(const Wall wall)
  {
    const auto [memory, plan] = least_beside(wall);
    return memory > NEED && plan > NEED;
  }
};

TEST_F(CutBesideAWallTest, theTestItselfItIsCut)
{
  on_the_vehicle([&] {
    const double memory = least_beside(Wall::NONE).first;
    return memory >= 0.0 && memory < 0.4;
  });
}

TEST_F(CutBesideAWallTest, theWayStaysAsideOfWhatIsNoTarget)
{
  on_the_vehicle([&] { return stays(Wall::NO_TARGET); });
}

TEST_F(CutBesideAWallTest, theWayStaysAsideOfATargetWithoutRoom)
{
  on_the_vehicle([&] { return stays(Wall::NO_ROOM); });
}

TEST_F(CutBesideAWallTest, alsoIfTheListLosesItAtTheCut)
{
  on_the_vehicle([&] { return stays(Wall::LOST_AT_THE_CUT); });
}

TEST_F(CutBesideAWallTest, alsoIfTheListLosesItAfterTheCut)
{
  on_the_vehicle([&] { return stays(Wall::LOST_AFTER_THE_CUT); });
}

/// 23 Dec 2026, 19:25: a wall on the right goes on for 20 m; 8 m ahead a person stands on the left and calls the way back. Between them the
/// way may be `allowed` aside
class CalledBackBesideAWallTest : public CalledBackTest
{
protected:
  double asked(const double s, const double allowed)
  {
    const auto wall = thing({{-10.0, 0.1}, {20.0, 0.1}, {20.0, -0.9}, {-10.0, -0.9}}, ObjectClassification::UNKNOWN, Direction::RIGHT);
    auto person = somebody_;
    person.object.kinematics.initial_pose_with_covariance.pose.position = at(8.0, allowed + 0.41 + 0.5 + 0.3);
    next_list({wall, person});
    const auto & lines = generator_->getRawRegisteredShiftLine();
    double level = 0.0;
    double before = -100.0;  // between two lines the level of the one before holds
    for (const auto & l : lines) {
      if (s >= l.start_longitudinal && s < l.end_longitudinal) {
        const double part = getPartAcross((s - l.start_longitudinal) / (l.end_longitudinal - l.start_longitudinal));
        return l.start_shift_length + part * (l.end_shift_length - l.start_shift_length);
      }
      if (l.end_longitudinal <= s && l.end_longitudinal > before) {
        before = l.end_longitudinal;
        level = l.end_shift_length;
      }
    }
    return level;
  }
};

TEST_F(CalledBackBesideAWallTest, notThroughTheWall)
{
  // 0.1 m of the wall, 0.41 m of the vehicle and at least 0.3 m: 0.81 m aside until its rear is past the wall's end
  for (const double s : {1.0, 4.0, 8.0, 12.0, 16.0, 20.0}) EXPECT_GT(asked(s, 0.9), 0.81 - 0.02) << s;
  EXPECT_LT(asked(7.0, 0.9), 0.9 + 0.03);  // and not nearer to the person than the hard margin
  EXPECT_LT(asked(40.0, 0.9), 0.1);        // into the lane after it
}

TEST_F(CalledBackBesideAWallTest, whereThereIsNoRoomForBothNotNearerToTheWall)
{
  // the way is nearer than the hard margin to the person: obstacle_stop stops before them. It does not lead into the wall before that
  for (const double s : {1.0, 3.0, 5.0}) EXPECT_GT(asked(s, 0.5), 0.81 - 0.02) << s;
}

TEST_F(CutBesideAWallTest, notAsideInTheLane)
{
  // the robot is in its lane beside the wall: nothing leads it out
  on_the_vehicle([&] {
    const auto [memory, plan] = least_beside(Wall::NO_TARGET, 0.0);
    return memory < 0.05 && plan < 0.05;
  });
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

namespace
{
Polygon2d create_outline(const std::vector<std::pair<double, double>> & corners)
{
  Polygon2d ret;
  for (const auto & [x, y] : corners) ret.outer().emplace_back(x, y);
  ret.outer().push_back(ret.outer().front());
  return ret;
}
}  // namespace

// 31 Dec 2026, drive 1231-044218 (x - 73490 m, y - 41300 m): the robot stands 3.4 m before a concrete block at the end of a wall. The block
// was on the list by itself, then only as the end of the outline of the wall, whose middle is 4 to 12 m away: the place was let go, and
// the way back to the lane was laid past the block
TEST(TestUtils, aPlaceIsSeenByTheOutlineNotByItsMiddle)
{
  const auto block = create_outline({{5.40, 8.72}, {4.67, 8.86}, {4.80, 9.53}, {5.52, 9.39}});
  const std::vector<std::vector<std::pair<double, double>>> lists{
    // 19.4 s, bc2a
    {{2.98, 9.53}, {3.18, 9.35}, {3.73, 9.19}, {4.14, 9.25}, {4.49, 8.91}, {5.09, 8.73}, {5.43, 8.89}, {5.87, 9.24}, {7.26, 9.83}, {8.05, 10.33}, {8.71, 10.54}, {8.91, 10.62}, {9.69, 11.04}, {10.63, 11.41}, {11.10, 11.67}, {11.59, 11.83}, {14.53, 13.25}, {15.29, 13.53}, {15.72, 13.73}, {16.01, 13.91}, {16.71, 14.12}, {16.87, 14.20}, {17.37, 14.50}, {18.08, 14.76}, {18.57, 15.03}, {19.19, 15.15}, {20.20, 15.79}, {20.72, 15.95}, {21.51, 16.31}, {22.41, 16.82}, {21.17, 16.23}, {19.62, 15.62}, {17.76, 14.73}, {17.12, 14.58}, {16.01, 14.09}, {15.47, 13.74}, {15.19, 13.66}, {14.82, 13.46}, {13.91, 13.20}, {12.56, 12.58}, {11.89, 12.19}, {11.45, 12.05}, {9.06, 11.01}, {8.47, 10.93}, {8.20, 10.67}, {7.77, 10.46}, {7.23, 10.95}, {7.18, 10.91}, {7.16, 10.86}, {7.06, 10.23}, {6.66, 9.92}, {5.89, 9.72}, {5.01, 9.39}, {4.23, 9.34}, {3.70, 9.59}, {3.10, 10.07}, {2.93, 10.50}, {3.10, 11.14}, {2.77, 11.43}, {2.44, 11.14}, {2.49, 10.88}, {2.77, 10.30}, {3.08, 10.04}},
    // 19.7 s, bc2a
    {{2.92, 10.41}, {3.27, 11.83}, {3.96, 12.28}, {4.21, 12.46}, {5.15, 12.67}, {5.51, 12.90}, {6.01, 13.25}, {6.32, 13.36}, {8.06, 14.09}, {8.59, 14.42}, {9.82, 14.94}, {10.20, 15.21}, {10.63, 15.35}, {12.44, 16.13}, {13.59, 16.71}, {14.55, 17.17}, {14.43, 17.39}, {13.90, 17.95}, {13.96, 18.64}, {14.32, 18.84}, {14.63, 19.13}, {15.70, 19.58}, {16.57, 20.07}, {15.78, 19.75}, {14.13, 18.95}, {13.49, 18.73}, {12.97, 18.41}, {11.42, 17.84}, {11.02, 17.54}, {10.41, 17.25}, {9.79, 17.07}, {9.15, 16.70}, {8.25, 16.36}, {8.03, 16.21}, {8.54, 15.63}, {8.83, 15.53}, {9.05, 15.58}, {9.67, 15.31}, {9.48, 14.91}, {8.43, 14.45}, {8.10, 14.26}, {6.84, 13.83}, {6.31, 13.48}, {5.60, 13.27}, {4.50, 12.65}, {3.78, 12.46}, {3.37, 12.32}, {3.05, 12.04}, {2.77, 11.64}, {2.53, 10.83}, {2.77, 10.41}, {2.97, 10.18}, {3.00, 9.57}, {3.17, 9.37}, {5.05, 8.70}, {5.23, 8.77}, {5.55, 9.03}, {6.43, 9.48}, {6.78, 9.68}, {7.22, 9.80}, {7.81, 10.14}, {8.08, 10.20}, {8.63, 10.56}, {8.97, 10.65}, {10.11, 11.24}, {10.59, 11.37}, {11.02, 11.64}, {11.83, 11.93}, {13.71, 12.87}, {14.52, 13.24}, {15.31, 13.53}, {16.91, 14.22}, {17.43, 14.53}, {18.11, 14.69}, {18.39, 14.91}, {19.09, 15.16}, {19.63, 15.48}, {20.60, 15.87}, {21.39, 16.27}, {22.25, 16.66}, {22.62, 17.02}, {21.98, 16.56}, {21.80, 16.50}, {19.88, 15.73}, {19.41, 15.43}, {17.66, 14.81}, {17.36, 14.61}, {16.73, 14.43}, {16.12, 14.00}, {15.41, 13.82}, {14.42, 13.33}, {14.02, 13.27}, {13.42, 13.00}, {12.42, 12.48}, {12.15, 12.30}, {11.10, 11.96}, {10.48, 11.58}, {9.53, 11.31}, {8.99, 11.03}, {8.46, 10.94}, {8.14, 10.68}, {7.78, 10.54}, {7.24, 10.93}, {7.16, 10.89}, {7.03, 10.11}, {6.76, 9.92}, {5.84, 9.70}, {5.10, 9.39}, {4.60, 9.29}, {3.15, 9.87}},
    // 20.1 s, bc2a
    {{20.76, 19.41}, {20.35, 20.04}, {19.96, 19.67}, {19.40, 19.63}, {19.03, 19.29}, {18.67, 19.08}, {18.34, 19.03}, {18.03, 18.82}, {17.50, 18.70}, {17.03, 20.25}, {17.48, 20.39}, {17.81, 20.54}, {18.00, 20.70}, {18.74, 20.24}, {18.86, 20.28}, {18.98, 20.69}, {18.82, 20.94}, {18.68, 21.00}, {16.92, 20.33}, {16.68, 20.04}, {16.04, 19.85}, {15.77, 19.75}, {15.50, 19.56}, {14.95, 19.37}, {12.92, 18.46}, {11.30, 17.69}, {8.03, 16.22}, {8.04, 16.20}, {8.57, 15.64}, {8.80, 15.52}, {9.00, 15.56}, {9.25, 14.82}, {7.87, 14.19}, {7.50, 14.09}, {6.92, 13.84}, {6.38, 13.48}, {5.70, 13.32}, {5.14, 12.96}, {3.25, 12.14}, {2.79, 11.75}, {2.47, 11.23}, {2.44, 11.13}, {2.44, 10.87}, {2.61, 10.29}, {3.00, 9.57}, {3.18, 9.36}, {4.48, 8.91}, {4.41, 9.19}, {4.16, 9.45}, {4.04, 9.49}, {3.49, 9.53}, {3.14, 9.86}, {2.93, 10.50}, {3.30, 11.14}, {3.10, 11.14}, {2.77, 11.68}, {3.09, 11.96}, {3.41, 11.96}, {3.76, 12.27}, {4.22, 12.51}, {5.09, 12.67}, {6.53, 13.49}, {7.46, 13.84}, {8.26, 14.19}, {9.45, 14.82}, {10.15, 15.07}, {10.92, 15.49}, {11.62, 15.72}, {12.51, 16.12}, {13.09, 16.53}, {13.44, 16.60}, {14.05, 16.90}, {14.47, 17.14}, {15.14, 17.37}, {16.92, 18.27}, {17.65, 18.50}, {18.29, 18.85}, {18.94, 19.06}, {19.45, 19.31}, {19.77, 19.03}, {20.24, 19.07}, {20.79, 19.34}, {21.38, 19.50}, {22.06, 19.48}, {22.46, 19.04}, {22.68, 18.43}, {22.80, 18.36}, {23.04, 18.55}, {23.08, 18.68}, {22.82, 19.25}, {22.64, 19.51}, {22.06, 20.02}, {21.60, 19.98}},
    // 20.5 s, a72a
    {{16.27, 18.02}, {15.60, 17.83}, {15.31, 17.72}, {14.98, 17.43}, {14.22, 17.32}, {13.98, 17.02}, {13.24, 16.84}, {12.77, 16.43}, {12.42, 16.25}, {11.89, 16.21}, {10.26, 15.39}, {9.74, 15.31}, {9.33, 15.57}, {9.02, 16.06}, {9.50, 16.70}, {9.94, 16.94}, {10.36, 17.20}, {10.98, 17.36}, {11.23, 17.56}, {11.90, 17.81}, {12.90, 18.36}, {13.73, 17.98}, {13.94, 18.66}, {14.59, 19.11}, {15.10, 19.30}, {15.41, 19.56}, {14.96, 19.42}, {14.46, 19.12}, {9.85, 17.06}, {9.13, 16.68}, {8.26, 16.36}, {8.07, 16.20}, {8.52, 15.62}, {8.80, 15.52}, {8.90, 15.53}, {9.09, 15.59}, {9.37, 14.85}, {8.53, 14.51}, {8.21, 14.31}, {7.84, 14.23}, {6.89, 13.83}, {6.52, 13.56}, {5.53, 13.28}, {5.09, 13.05}, {4.67, 12.72}, {3.48, 12.30}, {2.77, 11.70}, {2.55, 11.31}, {2.48, 10.88}, {2.54, 10.44}, {2.97, 10.17}, {3.00, 9.58}, {3.17, 9.34}, {3.73, 9.19}, {4.11, 9.25}, {4.48, 8.91}, {5.03, 8.70}, {5.41, 8.90}, {5.77, 9.16}, {6.42, 9.48}, {6.74, 9.68}, {7.25, 9.83}, {8.06, 10.34}, {8.61, 10.45}, {9.08, 10.77}, {9.43, 10.90}, {10.11, 11.22}, {11.59, 11.83}, {12.64, 12.43}, {12.89, 12.49}, {13.48, 12.82}, {14.52, 13.24}, {15.28, 13.49}, {15.76, 13.78}, {16.85, 14.18}, {17.55, 14.60}, {18.07, 14.75}, {18.40, 14.96}, {19.43, 15.33}, {20.59, 15.87}, {21.15, 16.21}, {21.83, 16.49}, {22.01, 16.65}, {21.27, 16.36}, {20.92, 16.12}, {20.31, 16.00}, {18.88, 15.30}, {18.34, 14.96}, {17.97, 14.87}, {17.76, 14.70}, {17.10, 14.57}, {16.00, 14.09}, {14.74, 13.46}, {14.44, 13.40}, {13.93, 13.13}, {13.42, 13.00}, {12.53, 12.58}, {11.95, 12.21}, {11.58, 12.15}, {11.08, 11.90}, {10.80, 11.73}, {10.20, 11.55}, {9.14, 11.03}, {8.47, 10.91}, {7.85, 10.42}, {7.62, 10.38}, {7.24, 10.94}, {7.18, 10.90}, {7.16, 10.86}, {7.04, 10.12}, {6.49, 9.84}, {5.84, 9.72}, {5.63, 9.65}, {5.16, 9.37}, {4.63, 9.27}, {4.04, 9.51}, {3.70, 9.59}, {3.17, 9.88}, {2.89, 10.65}, {3.21, 11.15}, {3.28, 11.93}, {4.02, 12.42}, {5.13, 12.71}, {6.53, 13.47}, {7.99, 14.05}, {8.86, 14.54}, {9.50, 14.79}, {10.17, 15.08}, {11.21, 15.62}, {11.61, 15.72}, {12.17, 15.97}, {12.49, 16.23}, {13.02, 16.38}, {14.03, 16.88}, {14.25, 17.04}, {14.96, 17.30}, {15.42, 17.61}, {16.14, 17.89}, {17.77, 18.60}, {18.40, 18.92}, {18.94, 19.09}, {19.72, 19.12}, {19.90, 19.02}, {20.03, 19.05}, {20.35, 19.22}, {21.40, 19.51}, {22.18, 19.42}, {22.52, 18.93}, {22.64, 18.44}, {22.86, 18.43}, {23.04, 18.57}, {22.77, 19.34}, {22.55, 19.57}, {21.76, 20.07}, {21.52, 19.93}, {20.78, 19.36}, {20.34, 19.94}, {20.16, 20.07}, {19.96, 19.71}, {19.31, 19.68}, {18.83, 19.28}, {18.02, 18.84}, {17.45, 18.66}, {16.82, 18.36}},
  };
  auto hull = block;
  for (const auto & corners : lists) {
    const auto joined = joinPlace(hull, block, create_outline(corners), 1.0);
    ASSERT_TRUE(joined);
    hull = joined.value();
  }
  // only what is near the first outline belongs to it, however long the wall is
  for (const auto & p : hull.outer()) EXPECT_LE(boost::geometry::distance(p, block), 1.0 + 1.0e-3);
  EXPECT_FALSE(isWithinPlace(block, create_outline(lists.front()), 1.0));
}

TEST(TestUtils, anOutlineIsSeenAtEveryPlaceItComesTo)
{
  // the wall was held first, then the block at its end; now the list has one outline for both
  const auto wall = create_outline({{0.0, 0.0}, {0.0, 0.3}, {8.0, 0.3}, {8.0, 0.0}});
  const auto block = create_outline({{10.0, 0.0}, {10.0, 0.7}, {10.7, 0.7}, {10.7, 0.0}});
  const auto away = create_outline({{30.0, 0.0}, {30.0, 0.7}, {30.7, 0.7}, {30.7, 0.0}});
  PlaceOutline at_wall{wall, wall};
  PlaceOutline at_block{block, block};
  PlaceOutline elsewhere{away, away};
  const auto both = create_outline({{0.0, 0.0}, {0.0, 0.3}, {10.0, 0.7}, {10.7, 0.7}, {10.7, 0.0}});
  EXPECT_EQ(seeAtPlaces({&at_wall, &at_block, &elsewhere}, both, 1.0), (std::vector<size_t>{0, 1}));
  EXPECT_EQ(seeAtPlaces({&at_block, &elsewhere, &at_wall}, both, 1.0), (std::vector<size_t>{0, 2}));
}

TEST(TestUtils, aPlaceDoesNotWanderAlongAKerb)
{
  const auto first = create_outline({{0.0, 0.0}, {0.0, 0.4}, {1.0, 0.4}, {1.0, 0.0}});
  auto hull = first;
  bool is_seen = true;
  for (double x = 0.0; x < 10.0; x += 0.5) {  // one piece of the kerb after the other
    const auto joined = joinPlace(hull, first, create_outline({{x, 0.0}, {x, 0.4}, {x + 1.0, 0.4}, {x + 1.0, 0.0}}), 1.0);
    is_seen = joined.has_value();
    EXPECT_EQ(is_seen, x <= 2.0);
    if (joined) hull = joined.value();
  }
  EXPECT_FALSE(is_seen);
  for (const auto & p : hull.outer()) EXPECT_LE(p.x(), 2.0 + 1.0e-3);
  EXPECT_TRUE(isWithinPlace(first, create_outline({{0.5, 0.0}, {0.5, 0.4}, {1.5, 0.4}, {1.5, 0.0}}), 1.0));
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

// 31 Dec 2026, a stand in front of a wall (1231-030324): a block 24 m ahead was on one list in six, safe on most of them. Its cycles did
// not follow each other, so the way that was safe all the time lost its approval each time the block came up.
TEST(OwnSafeCyclesTest, aCycleWithNobodyThereIsASafeOne)
{
  using Cycle = OwnSafeCycles::Cycle;
  constexpr size_t needed = 3;
  OwnSafeCycles way;
  EXPECT_FALSE(way.judge(Cycle::UNSAFE, needed));
  for (size_t i = 0; i < 8; ++i) EXPECT_TRUE(way.judge(Cycle::NOBODY, needed));
  EXPECT_TRUE(way.judge(Cycle::SAFE, needed));
}

TEST(OwnSafeCyclesTest, aShortHoleInTheListIsNotEnough)
{
  using Cycle = OwnSafeCycles::Cycle;
  constexpr size_t needed = 3;
  OwnSafeCycles way;
  EXPECT_FALSE(way.judge(Cycle::UNSAFE, needed));
  for (size_t i = 0; i < 2; ++i) EXPECT_TRUE(way.judge(Cycle::NOBODY, needed));
  EXPECT_FALSE(way.judge(Cycle::SAFE, needed));
}

TEST(OwnSafeCyclesTest, whoIsThereAndSafeIsAskedForLongEnough)
{
  using Cycle = OwnSafeCycles::Cycle;
  constexpr size_t needed = 3;
  OwnSafeCycles way;
  for (size_t i = 0; i < needed; ++i) EXPECT_FALSE(way.judge(Cycle::SAFE, needed));
  EXPECT_TRUE(way.judge(Cycle::SAFE, needed));
}

TEST(OwnSafeCyclesTest, theRoadHasBeenClearForLonger)
{
  // 31 Dec 2026, driven again in the simulator (1231-210810): a stop 0.3 m ahead at 4.2 m/s, because the count began with the way
  using Cycle = OwnSafeCycles::Cycle;
  constexpr size_t needed = 3;
  OwnSafeCycles way;
  EXPECT_TRUE(way.judge(Cycle::SAFE, needed, true));
  EXPECT_TRUE(way.judge(Cycle::SAFE, needed));
  // but not after somebody was in danger, until it is asked for anew
  EXPECT_FALSE(way.judge(Cycle::UNSAFE, needed, true));
  EXPECT_FALSE(way.judge(Cycle::SAFE, needed, true));
  way.forget();
  EXPECT_TRUE(way.judge(Cycle::SAFE, needed, true));
  // and who moved there a moment ago makes it wait
  way.forget();
  EXPECT_FALSE(way.judge(Cycle::SAFE, needed, false));
  EXPECT_FALSE(way.judge(Cycle::SAFE, needed, true));
}

TEST(OwnSafeCyclesTest, whoIsInDangerIsAlwaysHeard)
{
  using Cycle = OwnSafeCycles::Cycle;
  constexpr size_t needed = 3;
  OwnSafeCycles way;
  for (size_t i = 0; i < 100; ++i) way.judge(Cycle::NOBODY, needed);
  EXPECT_FALSE(way.judge(Cycle::UNSAFE, needed));
  EXPECT_FALSE(way.judge(Cycle::SAFE, needed));  // and the cycles begin again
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
/// 28 Dec 2026, 16:45, driven again in the simulator: 0.9 m/s, just before the way round a wall; a piece of the wall on the other side was
/// listed for 1.5 s, 15.7 m ahead. The robot gave up its way for it, "until it is gone", and stood before the wall for 6 s
class WaitedForTest : public ::testing::Test
{
protected:
  static CollisionCheckDebug who(const double speed, const bool is_front, const bool is_safe = false)
  {
    CollisionCheckDebug ret;
    ret.current_twist.linear.x = speed;
    ret.is_front = is_front;
    ret.is_safe = is_safe;
    return ret;
  }
  static CollisionCheckDebugMap list(const std::vector<CollisionCheckDebug> & all)
  {
    CollisionCheckDebugMap ret;
    for (const auto & w : all) ret.emplace(boost::uuids::random_generator()(), w);
    return ret;
  }
};

TEST_F(WaitedForTest, notForWhoStands)
{
  EXPECT_FALSE(getWaitedFor(list({who(0.0, true)}), true, true).has_value());
  EXPECT_FALSE(getWaitedFor(list({who(0.0, false)}), true, true).has_value());
  EXPECT_FALSE(getWaitedFor(list({who(0.4, true)}), true, true).has_value());
}

TEST_F(WaitedForTest, forWhoComes)
{
  EXPECT_TRUE(getWaitedFor(list({who(3.0, true)}), true, false).has_value());
  EXPECT_TRUE(getWaitedFor(list({who(3.0, false)}), false, true).has_value());
  EXPECT_FALSE(getWaitedFor(list({who(3.0, true)}), false, true).has_value());
  EXPECT_FALSE(getWaitedFor(list({who(3.0, true, true)}), true, true).has_value());
  // in whatever order they are listed
  for (int i = 0; i < 20; ++i) {
    const auto waited = getWaitedFor(list({who(0.0, true), who(3.0, true), who(0.0, true)}), true, true);
    ASSERT_TRUE(waited.has_value());
    EXPECT_GT(waited->current_twist.linear.x, 1.0);
  }
}

TEST_F(WaitedForTest, whoMovesIsAskedFirst)
{
  // the safety check ends at the first one who makes the way unsafe
  const auto mover = [](const double speed) {
    ExtendedPredictedObject ret;
    ret.initial_twist.linear.y = speed;
    return ret;
  };
  std::vector<ExtendedPredictedObject> all{mover(0.0), mover(0.1), mover(2.0), mover(0.0), mover(4.0)};
  askWhoMovesFirst(all);
  ASSERT_EQ(all.size(), 5u);
  EXPECT_DOUBLE_EQ(all.at(0).initial_twist.linear.y, 2.0);
  EXPECT_DOUBLE_EQ(all.at(1).initial_twist.linear.y, 4.0);
  EXPECT_DOUBLE_EQ(all.at(2).initial_twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(all.at(3).initial_twist.linear.y, 0.1);
}
/// 28 Dec 2026, 14:52, driven again in the simulator: the wall on the inner side was passed, the way back was filed under a car 114 m ahead,
/// and the robot drove 0.48 m beside the wall on the outer side, with 1.2 m free on the other
class RoomToGainTest : public CalledBackTest
{
protected:
  void SetUp() override
  {
    CalledBackTest::SetUp();
    parameters_->quantize_size = 0.1;  // [m] as on the vehicle
  }

  /// along the outer side, 10 to 40 m ahead; with the whole margin to it the way may be `allowed` aside
  ObjectData outer_wall(const double allowed) const
  {
    auto wall = thing({{10.0, 0.0}, {40.0, 0.0}, {40.0, 0.5}, {10.0, 0.5}}, ObjectClassification::UNKNOWN, Direction::LEFT);
    const double whole = 0.5 * planner_data_->parameters.vehicle_width + getLeastRoom(wall, parameters_) +
                         parameters_->object_parameters.at(ObjectClassification::UNKNOWN).lateral_soft_margin;
    wall.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, allowed + whole);
    return wall;
  }

  double aside(const double s) const
  {
    double level = 0.0;
    double before = -100.0;  // between two lines the level of the one before holds
    for (const auto & l : generator_->getRawRegisteredShiftLine()) {
      if (s >= l.start_longitudinal && s < l.end_longitudinal) {
        const double part = getPartAcross((s - l.start_longitudinal) / (l.end_longitudinal - l.start_longitudinal));
        return l.start_shift_length + part * (l.end_shift_length - l.start_shift_length);
      }
      if (l.end_longitudinal <= s && l.end_longitudinal > before) {
        before = l.end_longitudinal;
        level = l.end_shift_length;
      }
    }
    return level;
  }
};

TEST_F(RoomToGainTest, theWholeMarginWhereNobodyNeedsTheWay)
{
  next_list({outer_wall(0.8)});
  for (const double s : {15.0, 20.0, 28.0}) EXPECT_LT(aside(s), 0.8 + 0.03) << s;
}

TEST_F(RoomToGainTest, notWhereItIsNeeded)
{
  // a post on the inner side needs all of it, 28 m ahead
  auto post = thing({{-0.2, -0.2}, {0.2, -0.2}, {0.2, 0.2}, {-0.2, 0.2}}, ObjectClassification::UNKNOWN, Direction::RIGHT);
  const double whole = 0.5 * planner_data_->parameters.vehicle_width + getLeastRoom(post, parameters_) +
                       parameters_->object_parameters.at(ObjectClassification::UNKNOWN).lateral_soft_margin;
  post.object.kinematics.initial_pose_with_covariance.pose.position = at(28.0, 1.0 - 0.2 - whole);
  next_list({outer_wall(0.8), post});
  EXPECT_GT(aside(28.0), 1.0 - 0.03);
}

TEST_F(RoomToGainTest, notForLessThanTheLevelsAreRoundedTo)
{
  EXPECT_NEAR(next_list({outer_wall(0.95)}), 45.0, 1.0);
  EXPECT_NEAR(aside(28.0), 1.0, 1.0e-3);
}

TEST_F(RoomToGainTest, asLaidWhenItIsGone)
{
  next_list({outer_wall(0.8)});
  EXPECT_NEAR(next_list({}, 2.5), 45.0, 1.0);
  EXPECT_NEAR(aside(28.0), 1.0, 1.0e-3);
}
/// 24 Dec 2026, driven again in the simulator (1231-192421): a wall on the right ends where the next one on the left begins
class FromWallToWallTest : public RoomToGainTest
{
protected:
  static constexpr double END = 14.0;    // [m] so far the first one goes
  static constexpr double BEGIN = 21.0;  // [m] from here on the next one stands
  void SetUp() override
  {
    RoomToGainTest::SetUp();
    first_ = thing({{-10.0, 0.0}, {END, 0.0}, {END, -0.6}, {-10.0, -0.6}}, ObjectClassification::UNKNOWN, Direction::RIGHT);
    next_ = thing({{BEGIN, 0.0}, {45.0, 0.0}, {45.0, 0.6}, {BEGIN, 0.6}}, ObjectClassification::UNKNOWN, Direction::LEFT);
    whole_ = 0.5 * planner_data_->parameters.vehicle_width + getLeastRoom(first_, parameters_) +
             parameters_->object_parameters.at(ObjectClassification::UNKNOWN).lateral_soft_margin;
    first_.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, 1.0 - whole_);  // passed 1.0 m aside
    next_.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, whole_ - 0.6);   // passed 0.6 m to the other side
  }

  /// the way as it is laid: the sum of both sides' lines
  double way(const double s) const
  {
    double left = 0.0;
    double right = 0.0;
    for (const auto & l : generator_->getRawRegisteredShiftLine()) {
      if (s < l.start_longitudinal || s >= l.end_longitudinal) continue;
      const double part = getPartAcross((s - l.start_longitudinal) / (l.end_longitudinal - l.start_longitudinal));
      const double level = l.start_shift_length + part * (l.end_shift_length - l.start_shift_length);
      left = std::max(left, level);
      right = std::min(right, level);
    }
    return left + right;
  }

  ObjectData first_;
  ObjectData next_;
  double whole_{0.0};
};

TEST_F(FromWallToWallTest, theWayOutForTheNextIsAskedForToo)
{
  // the way back from the first one and the way out for the next one, as they are laid 17 m before it
  auto back = lay(14.0, 28.0, 1.0, 0.0);
  auto out = lay(4.0, 19.0, 0.0, -0.6);
  generator_->neroAnchorSetMemory({lay(0.0, 14.0, 1.0, 1.0), back, out, lay(19.0, 45.0, -0.6, -0.6)}, data_, -1.0e9, 4);
  for (int i = 0; i < 3; ++i) next_list({first_, next_});
  const double soft = parameters_->object_parameters.at(ObjectClassification::UNKNOWN).lateral_soft_margin;
  for (const double s : {6.0, 9.0, 11.0, 13.0}) EXPECT_GT(way(s), 1.0 - 0.05) << s;  // clear of the first one until its end
  for (const double s : {20.0, 24.0, 30.0}) EXPECT_LT(way(s), -0.6 + soft + 0.05) << s;  // and of the next one
}

TEST_F(FromWallToWallTest, theWayBackIsOverWhereTheNextOneBegins)
{
  // 23 Dec 2026, driven again in the simulator (1231-201622): there is no comfortable way that keeps the whole margin to both. The way back
  // from the first one was as long as the hard margin to the next one let it be: 0.3 m beside its beginning
  const double corner = 6.0;  // [m] the first one ends here, the next one begins where it did
  auto first = thing({{-10.0, 0.0}, {corner, 0.0}, {corner, -0.6}, {-10.0, -0.6}}, ObjectClassification::UNKNOWN, Direction::RIGHT);
  auto next = thing({{14.0, 0.0}, {45.0, 0.0}, {45.0, 0.6}, {14.0, 0.6}}, ObjectClassification::UNKNOWN, Direction::LEFT);
  first.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, 1.0 - whole_);
  next.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, whole_ - 0.6);
  generator_->neroAnchorSetMemory(
    {lay(0.0, 6.0, 1.0, 1.0), lay(6.0, 24.0, 1.0, 0.0), lay(2.0, 12.0, 0.0, -0.6), lay(12.0, 45.0, -0.6, -0.6)}, data_, -1.0e9, 4);
  for (int i = 0; i < 3; ++i) next_list({first, next});
  const double sharpest = helper_->getSharpAvoidanceDistance(1.0) * 1.05 + 0.3;
  for (const double s : {corner + sharpest + 1.0, 18.0, 22.0}) EXPECT_LT(way(s), -0.6 + 0.1) << s;
}

TEST_F(FromWallToWallTest, bothWallsAsRecorded)
{
  // the two walls at the bend from above, every metre, in the lane's frame, and the way as it was remembered 10 m before it. With 0.9 m to
  // both a way leads through: the left one asks for nothing before the right one is passed
  const std::vector<std::pair<double, double>> right{{-6.0, 0.14}, {-3.0, 0.13}, {0.0, 0.05}, {3.0, 0.03}, {5.0, -0.02}, {7.0, 0.02}, {8.0, -0.08},
                                                     {9.0, -0.23}, {10.0, -0.37}, {11.0, -0.70}, {12.0, -1.07}, {13.0, -1.37}, {14.0, -1.78}};
  const std::vector<std::pair<double, double>> left{{15.0, 1.55}, {16.0, 0.75}, {17.0, 0.67}, {18.0, 0.82}, {19.0, 1.11}, {20.0, 1.65}, {21.0, 2.26}};
  const double shift = whole_ - 1.31;  // [m] recorded with 0.41 m of half a width and 0.9 m of room
  const auto wall = [&](auto edge, const double side, const Direction direction) {
    for (auto & q : edge) q.second -= side * shift;
    const auto first = edge.front();
    const auto last = edge.back();
    edge.push_back({last.first, last.second - side * 3.0});
    edge.push_back({first.first, last.second - side * 3.0});
    auto w = thing(edge, ObjectClassification::UNKNOWN, direction);
    w.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, 0.0);
    return w;
  };
  set_level(1.28);
  generator_->neroAnchorSetMemory(
    {lay(0.6, 6.6, 1.33, 1.33), lay(6.6, 14.7, 1.33, 0.0), lay(0.6, 15.3, 0.0, -0.64), lay(15.3, 18.0, -0.64, -0.64), lay(18.6, 33.0, -0.64, 0.0)},
    data_, -1.0e9, 5);
  for (int i = 0; i < 3; ++i) next_list({wall(right, 1.0, Direction::RIGHT), wall(left, -1.0, Direction::LEFT)});
  // 0.65 m of room on the planned way: 0.5 m is asked of the drive, and it leaves its way by up to 0.15 m in a bend
  constexpr double SHORT = 0.25;
  const auto & p = planner_data_->parameters;
  for (const auto & [s, l] : right) {
    const double rear = s + p.base_link2rear;
    if (rear > 1.0) {
      EXPECT_GT(way(rear), l + 1.31 - SHORT) << "right wall, " << rear;
    }
  }
  for (const auto & [s, l] : left) EXPECT_LT(way(s - p.base_link2front), l - 1.31 + SHORT) << "left wall, " << s - p.base_link2front;
}

/// 28 Dec 2026, 14:52, driven again in the simulator (1231-193824): the robot is on the way out for a wall 17 m ahead, 3.4 m over 23 m. It
/// led past a block on that side, 5 to 7.5 m ahead: 0.41 m beside it, with 3 m free on the other side. (A line begins and ends at the path's
/// next point, one a metre)
class PastABlockOnTheWayOutTest : public FromWallToWallTest
{
protected:
  static constexpr double LETS = 1.5;    // [m] with the whole margin to the block the way may be so far aside
  static constexpr double NEEDS = 3.4;   // [m] and has to be so far aside for the wall
  void SetUp() override
  {
    FromWallToWallTest::SetUp();
    set_level(0.9);
    generator_->neroAnchorSetMemory({lay(-6.5, 16.5, 0.06, NEEDS), lay(16.5, 19.5, NEEDS, NEEDS), lay(19.5, 45.0, NEEDS, 0.0)}, data_, -1.0e9, 3);
  }

  void see(const double block_until, const double lets = LETS)
  {
    auto block = thing({{5.2, 0.0}, {block_until, 0.0}, {block_until, 2.0}, {5.2, 2.0}}, ObjectClassification::UNKNOWN, Direction::LEFT);
    block.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, lets + whole_);
    auto wall = thing({{18.5, 0.0}, {19.0, 0.0}, {19.0, -3.0}, {18.5, -3.0}}, ObjectClassification::UNKNOWN, Direction::RIGHT);
    wall.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, NEEDS - whole_);
    for (int i = 0; i < 3; ++i) next_list({block, wall});
  }
};

TEST_F(PastABlockOnTheWayOutTest, itStaysUntilTheBlockIsPassed)
{
  see(7.5);
  for (const double s : {1.0, 4.0, 6.0, 7.5}) EXPECT_LT(way(s), LETS + 0.1) << s;
  for (const double s : {17.5, 18.5}) EXPECT_GT(way(s), NEEDS - 0.1) << s;
  EXPECT_GT(way(1.0), 0.8);  // it does not go back for it
}

TEST_F(PastABlockOnTheWayOutTest, notAtTheCostOfWhatItIsMadeFor)
{
  // the wall comes across the lane from 8 m on: it needs the way aside before its end, and has what it had (0.2 m: a line begins at the
  // path's next point, here up to a metre later)
  auto wall = thing({{8.0, -2.4}, {13.0, -0.9}, {18.5, 0.0}, {19.0, 0.0}, {19.0, -3.0}, {8.0, -3.0}}, ObjectClassification::UNKNOWN, Direction::RIGHT);
  wall.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, NEEDS - whole_);
  auto block = thing({{5.2, 0.0}, {7.5, 0.0}, {7.5, 2.0}, {5.2, 2.0}}, ObjectClassification::UNKNOWN, Direction::LEFT);
  block.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, LETS + whole_);
  const auto & p = planner_data_->parameters;
  const std::vector<std::pair<double, double>> corners{{8.0, NEEDS - 2.4}, {13.0, NEEDS - 0.9}};
  std::vector<double> before;
  for (const auto & q : corners) before.push_back(way(q.first - p.base_link2front));
  for (int i = 0; i < 3; ++i) next_list({block, wall});
  for (size_t i = 0; i < corners.size(); ++i) {
    EXPECT_GT(way(corners.at(i).first - p.base_link2front), std::min(before.at(i), corners.at(i).second) - 0.2) << corners.at(i).first;
  }
}

TEST_F(PastABlockOnTheWayOutTest, notForWhatGoesOnBesideIt)
{
  // it is not passed before the wall, and 0.08 m of the soft margin to it are missing at the full level (less than calls a way back): to
  // begin later helps nothing
  const double before = way(10.0);
  see(30.0, NEEDS - 0.08);
  EXPECT_NEAR(way(10.0), before, 0.1);
}

/// 28 Dec 2026, 16:45, driven again in the simulator (1231-170515): the way was to be back in the lane after 19 m, a car 130 m ahead needed
/// 0.1 m. What stood on the outer side called the way back, and it stayed 0.1 m aside for 110 m, until the car was passed
class CalledBackBeforeAFarThingTest : public RoomToGainTest
{
protected:
  static constexpr double FAR = 70.0;  // [m] ahead
  void SetUp() override
  {
    RoomToGainTest::SetUp();
    parameters_->max_right_shift_length = 5.0;
    parameters_->max_left_shift_length = 5.0;
    parameters_->lateral_execution_threshold = 0.05;
    auto far = thing({{69.0, -1.6}, {71.0, -1.6}, {71.0, -0.4}, {69.0, -0.4}}, ObjectClassification::CAR, Direction::RIGHT);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, 1.0), far);
    far.avoid_margin = 0.5 + 0.41;  // 0.5 m left of the lane's middle
    far.avoid_required = true;
    data_.target_objects = {far};
    generator_->setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 1.0)));
    DebugData debug;
    generator_->update(data_, debug);
    AvoidLine round = lay(45.0, FAR, 0.0, 0.5);  // the way: round what is near, into the lane at 45 m, round the car
    for (const auto & l : debug.step1_current_shift_line) round.parent_ids.push_back(l.id);
    generator_->neroAnchorSetMemory({lay(0.0, 30.0, 1.0, 1.0), lay(30.0, 45.0, 1.0, 0.0), round}, data_, -1.0e9, 2);
    ASSERT_LT(aside(46.0), 0.05);
    ASSERT_GT(aside(FAR), 0.5 - 0.05);
  }
};

TEST_F(CalledBackBeforeAFarThingTest, theLaneIsBetweenThem)
{
  next_list({somebody_});
  EXPECT_LT(aside(25.0), 0.9);
  for (const double s : {40.0, 44.0, 46.0}) EXPECT_LT(aside(s), 0.05) << s;
  EXPECT_GT(aside(FAR), 0.5 - 0.05);  // and the way round it stays
}

/// 28 Dec 2026, driven again in the simulator (1231-180041): a wall 15 m long, gone round, was missing on one list: its number had gone to a
/// piece of it further on, and one list later it was back under another number. The way led through the wall in between
class LostWallTest : public CalledBackTest
{
protected:
  void SetUp() override
  {
    CalledBackTest::SetUp();
    parameters_->object_last_seen_threshold = 2.0;
    wall_ = target({{8.0, -0.3}, {20.0, -0.3}, {20.0, -0.9}, {8.0, -0.9}});
    ruler_of_this_list();
    updateStoredObjects(stored_, {wall_}, now(), parameters_);
  }

  ObjectData target(const std::vector<std::pair<double, double>> & corners) const
  {
    auto ret = thing(corners, ObjectClassification::UNKNOWN, Direction::RIGHT);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, 1.0), ret);
    ret.avoid_margin = 0.6 + 0.41;
    ret.avoid_required = true;
    ret.last_seen = now();
    return ret;
  }

  rclcpp::Time now() const { return rclcpp::Time(planner_data_->self_odometry->header.stamp); }
  void ruler_of_this_list() { ruler_ = std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 1.0)); }

  /// the targets after the memory has spoken, `dt` s after the list before
  ObjectDataArray targets_with(const ObjectDataArray & targets, const ObjectDataArray & others, const double dt = 0.1)
  {
    auto & stamp = std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry)->header.stamp;
    stamp = rclcpp::Time(stamp) + rclcpp::Duration::from_seconds(dt);
    data_.target_objects = targets;
    data_.other_objects = others;
    ruler_of_this_list();
    const auto decided =
      decideTargets(data_, stored_, ruler_, at(0.0, 1.0), [](const auto &) { return 0.0; }, planner_data_, parameters_);
    updateStoredObjects(stored_, getListed(data_.target_objects, decided.remembered), now(), parameters_);
    return data_.target_objects;
  }

  /// does a target reach as far to the left as the wall there?
  bool is_round(const ObjectDataArray & targets, const double s)
  {
    return std::any_of(targets.begin(), targets.end(), [&](const auto & o) {
      const auto outline = ruler_->measure(o.object);
      return std::any_of(outline.begin(), outline.end(), [&](const auto & q) { return std::abs(q.s - s) < 0.3 && q.l > -0.3 - 0.05; });
    });
  }

  ObjectData wall_;
  ObjectDataArray stored_;
  std::shared_ptr<LaneRuler> ruler_;
};

TEST_F(LostWallTest, itsNumberLivesOnInAPieceOfIt)
{
  auto piece = target({{19.0, -0.5}, {20.0, -0.5}, {20.0, -0.9}, {19.0, -0.9}});
  piece.object.object_id = wall_.object.object_id;
  for (const auto & [targets, others] :
       std::vector<std::pair<ObjectDataArray, ObjectDataArray>>{{{piece}, {}}, {{}, {piece}}}) {
    const auto all = targets_with(targets, others);
    for (const double s : {8.2, 12.0, 16.0}) EXPECT_TRUE(is_round(all, s)) << s;
    for (size_t i = 0; i < all.size(); ++i) {  // every thing has a number of its own
      for (size_t j = i + 1; j < all.size(); ++j) EXPECT_NE(all.at(i).object.object_id, all.at(j).object.object_id);
    }
  }
}

TEST_F(LostWallTest, onceOnlyIfItIsBackUnderAnotherNumber)
{
  auto piece = target({{19.0, -0.5}, {20.0, -0.5}, {20.0, -0.9}, {19.0, -0.9}});
  piece.object.object_id = wall_.object.object_id;
  targets_with({piece}, {});
  const auto again = target({{8.0, -0.35}, {20.0, -0.35}, {20.0, -0.9}, {8.0, -0.9}});
  EXPECT_EQ(targets_with({again, piece}, {}).size(), 2u);
  EXPECT_EQ(targets_with({piece}, {again}).size(), 1u);  // on the list as no target: the list speaks
}

TEST_F(LostWallTest, oneStoneIsPassedOnOneSide)
{
  // 30 Nov 2026, driven again in the simulator (1231-183425), a stone in the lane's middle: 0.27 to 1.2 m left of it on one list, on the
  // next one 0.8 m further on and from 1.3 m right of it to 0.95 m left. The numbers in the lane's frame
  stored_.clear();
  auto before = target({{18.0, 0.27}, {19.4, 0.27}, {19.4, 1.2}, {18.0, 1.2}});
  before.direction = Direction::LEFT;
  before.overhang_points = calcEnvelopeOverhangDistance(before, data_.reference_path);
  updateStoredObjects(stored_, {before}, now(), parameters_);
  auto stone = target({{18.8, -1.3}, {19.9, -1.3}, {19.9, 0.95}, {18.8, 0.95}});
  stone.object.object_id = before.object.object_id;
  const auto all = targets_with({stone}, {});
  ASSERT_EQ(all.size(), 2u);  // the end of it that is missing on this list is remembered
  for (const auto & o : all) {
    EXPECT_EQ(o.direction, Direction::RIGHT);  // at the edge of the road there is no room on its right
    EXPECT_GT(calcShiftLength(isOnRight(o), o.overhang_points.front().first, 1.0), 0.0);
  }
  targets_with({stone}, {}, 1.0);  // and it is not on the list for being remembered
  targets_with({stone}, {}, 1.2);
  EXPECT_EQ(targets_with({stone}, {}).size(), 1u);
}

TEST_F(LostWallTest, forgottenAfterTwoSeconds)
{
  EXPECT_TRUE(is_round(targets_with({}, {}, 1.0), 12.0));
  EXPECT_TRUE(is_round(targets_with({}, {}, 0.9), 12.0));
  targets_with({}, {}, 0.3);
  EXPECT_FALSE(is_round(targets_with({}, {}), 12.0));
}

TEST_F(LostWallTest, aCarThatDrivesOffLeavesNothing)
{
  auto car = wall_;
  car.object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  car.object.classification.front().label = ObjectClassification::CAR;
  stored_.clear();
  updateStoredObjects(stored_, {car}, now(), parameters_);
  car.object.kinematics.initial_pose_with_covariance.pose.position = at(40.0, 3.0);
  EXPECT_TRUE(targets_with({}, {car}).empty());
}

TEST_F(LostWallTest, whoIsOppositeIsAskedByThePlaceToo)
{
  // a wall on the outer side calls the way back; its number goes to a piece further on, the wall is missing for one list
  auto outer = thing({{20.0, 1.6}, {30.0, 1.6}, {30.0, 2.2}, {20.0, 2.2}}, ObjectClassification::UNKNOWN, Direction::LEFT);
  EXPECT_LT(next_list({outer}), 45.0 - 5.0);
  auto piece = thing({{40.0, 5.0}, {41.0, 5.0}, {41.0, 5.5}, {40.0, 5.5}}, ObjectClassification::UNKNOWN, Direction::LEFT);
  piece.object.object_id = outer.object.object_id;
  EXPECT_LT(next_list({piece}), 45.0 - 5.0);
}

/// 30 Nov 2026, driven again in the simulator (1231-184557): the way was registered on the right of a stone; then that side was closed
class OtherSideTest : public CalledBackTest
{
protected:
  void SetUp() override
  {
    CalledBackTest::SetUp();
    parameters_->max_right_shift_length = 5.0;
    parameters_->max_left_shift_length = 5.0;
    parameters_->lateral_execution_threshold = 0.05;
    parameters_->quantize_size = 0.1;
    data_.reference_pose = data_.reference_path.points.at(data_.ego_closest_path_index).point.pose;
    set_level(0.0);
    stone_ = target({{22.0, 0.27}, {23.4, 0.27}, {23.4, 1.2}, {22.0, 1.2}}, Direction::LEFT);
    lay_round(stone_, -1.04);
  }

  ObjectData target(const std::vector<std::pair<double, double>> & corners, const Direction side) const
  {
    auto ret = thing(corners, ObjectClassification::UNKNOWN, side);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, 0.0), ret);
    ret.avoid_margin = 0.9 + 0.41;
    ret.avoid_required = true;
    ret.to_road_shoulder_distance = 5.0;
    return ret;
  }

  /// the way is registered as the module does it: made for the lines of a cycle in which `what` was passed so
  void lay_round(const ObjectData & what, const double level)
  {
    data_.target_objects = {what};
    data_.other_objects.clear();
    generator_->setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 0.0)));
    DebugData debug;
    generator_->update(data_, debug);
    AvoidLineArray plan{lay(4.0, 21.0, 0.0, level), lay(21.0, 25.0, level, level), lay(25.0, 42.0, level, 0.0)};
    for (auto & l : plan) {
      for (const auto & made : debug.step1_current_shift_line) l.parent_ids.push_back(made.id);
    }
    generator_->neroAnchorSetMemory(plan, data_, -1.0e9, plan.size());
    for (const auto & l : generator_->getRawRegisteredShiftLine()) ASSERT_EQ(l.object->object.object_id, what.object.object_id);
  }

  /// {the least, the most} the remembered way is aside [m], one list later
  std::pair<double, double> remembered(const ObjectDataArray & targets)
  {
    data_.target_objects = targets;
    next_list({});
    std::pair<double, double> ret{0.0, 0.0};
    for (const auto & l : generator_->getRawRegisteredShiftLine()) {
      ret.first = std::min({ret.first, l.start_shift_length, l.end_shift_length});
      ret.second = std::max({ret.second, l.start_shift_length, l.end_shift_length});
    }
    return ret;
  }

  /// how far aside this cycle's way is at `s` [m]
  double asked(const double s)
  {
    DebugData debug;
    generator_->generate(data_, debug);
    const auto after = std::lower_bound(data_.arclength_from_ego.begin(), data_.arclength_from_ego.end(), s);
    return debug.total_shift.at(after - data_.arclength_from_ego.begin());
  }

  ObjectData stone_;
};

TEST_F(OtherSideTest, theTestItselfTheWayIsRemembered)
{
  EXPECT_NEAR(remembered({stone_}).first, -1.04, 0.05);
  EXPECT_NEAR(asked(23.0), -1.04, 0.1);
}

TEST_F(OtherSideTest, passedOnTheLeftNowTheWayOnItsRightIsForgotten)
{
  auto before = stone_;  // remembered as it was on the list before, and on the side decided for both (decideTargets)
  before.object.object_id = generate_uuid();
  before.direction = Direction::RIGHT;
  before.overhang_points = calcEnvelopeOverhangDistance(before, data_.reference_path);
  auto now = target({{22.8, -1.3}, {23.9, -1.3}, {23.9, 0.95}, {22.8, 0.95}}, Direction::RIGHT);
  now.object.object_id = stone_.object.object_id;
  EXPECT_GT(remembered({before, now}).first, -0.1);
  EXPECT_GT(asked(23.0), 1.2 + 0.41 + 0.3);  // clear of all of it
}

TEST_F(OtherSideTest, closedForAMomentItIsNot)
{
  auto closed = target({{22.0, -1.3}, {23.4, -1.3}, {23.4, 1.2}, {22.0, 1.2}}, Direction::RIGHT);
  closed.object.object_id = stone_.object.object_id;
  closed.avoid_margin = std::nullopt;  // no room on either side: the side is its middle's
  EXPECT_NEAR(remembered({closed}).first, -1.04, 0.05);
}

TEST_F(OtherSideTest, whatStandsOppositeIsAnotherThing)
{
  const auto opposite = target({{22.0, -2.4}, {23.4, -2.4}, {23.4, -1.1}, {22.0, -1.1}}, Direction::RIGHT);
  EXPECT_NEAR(remembered({stone_, opposite}).first, -1.04, 0.05);
}

TEST_F(OtherSideTest, whatIsOnlyFiledUnderItStays)
{
  // 23 Dec 2026, driven again in the simulator (1231-190933): the way back from a wall on the right, filed under the next one on the left
  set_level(1.0);
  data_.target_objects = {stone_};
  generator_->setRuler(std::make_shared<LaneRuler>(data_.reference_path, at(0.0, 1.0)));
  DebugData debug;
  generator_->update(data_, debug);
  AvoidLineArray plan{lay(0.0, 8.0, 1.0, 1.0), lay(8.0, 19.0, 1.0, 0.0)};
  for (auto & l : plan) {
    for (const auto & made : debug.step1_current_shift_line) l.parent_ids.push_back(made.id);
  }
  generator_->neroAnchorSetMemory(plan, data_, -1.0e9, plan.size());
  EXPECT_NEAR(remembered({stone_}).second, 1.0, 0.05);
}

TEST_F(OtherSideTest, whatIsPassedKeepsItsWayBack)
{
  // the robot is past it, on the way back. What is next is passed on the left
  drive_to(26.0);
  set_level(-0.98);
  auto next = target({{50.0, -1.3}, {51.0, -1.3}, {51.0, 0.95}, {50.0, 0.95}}, Direction::RIGHT);
  fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(26.0, -1.0), next);
  EXPECT_LT(remembered({next}).first, -0.9);
}

/// 28 Dec 2026, driven again in the simulator (1231-182413, 1231-173524): 10 s at 1.0 m/s, 0.55 m beside a wall, the other side free. The room
/// to a thing in the lane is cut to what the lane leaves; past a car that is no loss from 0.5 m on, past a thing without a name it is
class LaneCapTest : public PassTogetherTest
{
protected:
  /// the margin to a thing of this class that reaches 0.3 m over the lane's middle from the right; `is_free`: nobody drives on the other
  /// side, `clear_s`: and so long nobody has. Every call is one list; the thing has another number on each
  double margin(const uint8_t type, const bool is_free, const std::string & clear_s = "0.0")
  {
    setenv("NERO_SOA_INLANE_SOFT", "-0.1,0.15", 1);
    setenv("NERO_SOA_INLANE_HOLD", "1.0", 1);
    setenv("NERO_SOA_INLANE_OUT", ("0.5,60,30,1,6,1.5,8," + clear_s).c_str(), 1);  // as on the vehicle, where the side has to be free for 1.0 s
    set_road(-1.5, 8.0);
    for (auto & [label, p] : parameters_->object_parameters) p.lateral_soft_margin = 0.5;
    data_.reference_path_rough = data_.reference_path;
    auto o = thing({{20.0, -1.0}, {24.0, -1.0}, {24.0, 0.3}, {20.0, 0.3}}, type, Direction::RIGHT);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, 0.0), o);
    o.to_road_shoulder_distance = 7.0;
    o.distance_factor = 1.0;  // near enough for the whole hard margin
    auto car = thing({{-2.0, -0.9}, {2.0, -0.9}, {2.0, 0.9}, {-2.0, 0.9}}, ObjectClassification::CAR, Direction::LEFT).object;
    car.kinematics.initial_pose_with_covariance.pose.position = at(40.0, 2.5);
    car.kinematics.initial_pose_with_covariance.pose.orientation = create_quaternion_from_rpy(0.0, 0.0, tf2::getYaw(ego_.orientation) + M_PI);
    car.kinematics.initial_twist_with_covariance.twist.linear.x = 5.0;
    auto list = std::make_shared<PredictedObjects>();
    if (!is_free) list->objects.push_back(car);
    planner_data_->dynamic_object = list;
    auto & odometry = *std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry);
    odometry.pose.pose = ego_;
    odometry.twist.twist.linear.x = 2.0;
    ObjectDataArray none;
    filterTargetObjects(none, data_, 100.0, planner_data_, parameters_);  // it looks who drives where
    return filtering_utils::getAvoidMargin(o, planner_data_, parameters_).value_or(-1.0);
  }

  /// the switches are read once in a process: each question in its own
  template <class Ask>
  void on_the_vehicle(const Ask & ask)
  {
    ::testing::FLAGS_gtest_death_test_style = "threadsafe";
    EXPECT_EXIT(std::exit(ask() ? 0 : 1), ::testing::ExitedWithCode(0), "");
  }

  static constexpr double WHOLE = 0.3 + 0.5 + 0.41;
};

TEST_F(LaneCapTest, theWholeMarginToAWallWhereTheOtherSideIsFree)
{
  on_the_vehicle([&] { return std::abs(margin(ObjectClassification::UNKNOWN, true) - WHOLE) < 0.02; });
}

TEST_F(LaneCapTest, theOtherSideStaysFreeWhenTheWallGetsANewNumber)
{
  // 23 Dec 2026, driven again in the simulator (1231-202746): the wall got 11 numbers in 14 s, and with each the count began again
  on_the_vehicle([&] {
    const double before = margin(ObjectClassification::UNKNOWN, true, "0.3");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    margin(ObjectClassification::UNKNOWN, true, "0.3");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const double after = margin(ObjectClassification::UNKNOWN, true, "0.3");
    std::cerr << "margin " << before << ", 0.4 s later " << after << std::endl;
    return before < WHOLE - 0.1 && std::abs(after - WHOLE) < 0.02;
  });
}

TEST_F(LaneCapTest, whoWasThereAMomentAgoCounts)
{
  on_the_vehicle([&] {
    margin(ObjectClassification::UNKNOWN, true, "0.3");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    margin(ObjectClassification::UNKNOWN, false, "0.3");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const double m = margin(ObjectClassification::UNKNOWN, true, "0.3");
    std::cerr << "margin " << m << std::endl;
    return m > 0.5 + 0.41 && m < WHOLE - 0.1;
  });
}

TEST_F(LaneCapTest, whereAWayGoesAsideTo)
{
  on_the_vehicle([&] {
    const std::vector<double> arc{0.0, 10.0, 20.0, 30.0, 40.0};
    const std::vector<double> to_the_left{0.0, 0.8, 1.5, 0.8, 0.0};
    const std::vector<double> to_the_right{0.0, -0.8, -1.5, -0.8, 0.0};
    const auto clear = [&](const auto & way) { return wasSideClear(way, arc, 0, 0.82, 0.3); };
    const bool before = clear(to_the_left);  // no list yet
    margin(ObjectClassification::UNKNOWN, true, "0.3");
    const bool one_list = clear(to_the_left);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    margin(ObjectClassification::UNKNOWN, true, "0.3");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    margin(ObjectClassification::UNKNOWN, true, "0.3");
    const bool free = clear(to_the_left);
    margin(ObjectClassification::UNKNOWN, false, "0.3");  // somebody comes on the left
    margin(ObjectClassification::UNKNOWN, true, "0.3");
    const bool left = clear(to_the_left);
    const bool right = clear(to_the_right);
    std::cerr << before << one_list << free << left << right << std::endl;
    return !before && !one_list && free && !left && right;
  });
}

TEST_F(LaneCapTest, insideTheLaneWhileSomebodyComes)
{
  on_the_vehicle([&] {
    const double m = margin(ObjectClassification::UNKNOWN, false);
    std::cerr << "margin " << m << std::endl;
    return m > 0.5 + 0.41 && m < WHOLE - 0.1;
  });
}

TEST_F(LaneCapTest, aCarIsPassedInsideTheLaneAsBefore)
{
  on_the_vehicle([&] {
    const double m = margin(ObjectClassification::CAR, true);
    std::cerr << "margin " << m << std::endl;
    return m > 0.5 + 0.41 && m < WHOLE - 0.1;
  });
}

/// 28 Dec 2026, 16:45, driven again in the simulator (1231-164914): a piece of a wall closed the pass for a moment; a parked car 3 m from
/// there, 2.8 m beside the way, kept it closed until the scene ended
class WhoDrivesOffTest : public ::testing::Test
{
protected:
  static PredictedObject one(const uint8_t type, const double x, const double speed)
  {
    PredictedObject ret;
    ret.classification.resize(1);
    ret.classification.front().label = type;
    ret.classification.front().probability = 1.0;
    ret.kinematics.initial_pose_with_covariance.pose.position = create_point(x, 0.0, 0.0);
    ret.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
    return ret;
  }
  static bool is_there(const std::vector<PredictedObject> & all)
  {
    PredictedObjects objects;
    objects.objects = all;
    return getWhoDrivesOff(objects, create_point(0.0, 0.0, 0.0), 6.0) != nullptr;
  }
};

TEST_F(WhoDrivesOffTest, notWhoIsParkedThere)
{
  EXPECT_FALSE(is_there({one(ObjectClassification::CAR, 3.0, 0.0)}));
  EXPECT_FALSE(is_there({one(ObjectClassification::CAR, 3.0, 0.3), one(ObjectClassification::UNKNOWN, 1.0, 2.0)}));
}

TEST_F(WhoDrivesOffTest, whoPullsOut)
{
  EXPECT_TRUE(is_there({one(ObjectClassification::CAR, 3.0, 0.0), one(ObjectClassification::CAR, 4.0, 1.5)}));
  EXPECT_FALSE(is_there({one(ObjectClassification::CAR, 7.0, 1.5)}));
  EXPECT_FALSE(is_there({}));
}

TEST_F(WhoDrivesOffTest, aWallDoesNotDriveOff)
{
  EXPECT_FALSE(isDriven(one(ObjectClassification::UNKNOWN, 0.0, 0.0)));
  EXPECT_FALSE(isDriven(one(ObjectClassification::PEDESTRIAN, 0.0, 0.0)));
  EXPECT_TRUE(isDriven(one(ObjectClassification::CAR, 0.0, 0.0)));
}

/// 30 Nov 2026, driven again in the simulator (1231-225526, 24.16 s): the car's network called a piece of the wall 17 m ahead a car for a
/// moment. The pass was paused, the robot led from 1.63 m aside back to 0.76 m beside the wall: 0.34 m from it instead of 1.23 m
class WayBackBesideAWallTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    for (int i = 0; i < 100; ++i) arc.push_back(0.3 * i);
    for (int s = -1; s <= 13; ++s) wall.push_back({static_cast<double>(s), -0.01, true, 0.4, 0.9});  // as on the planner's list
  }
  bool is_free(const std::vector<Flank> & flanks, const bool somebody_comes, const double now = 1.63) const
  {
    return isWayBackFree(now, 0.76, 8.1, 15.4, somebody_comes, arc, 0, flanks, vehicle, 0.05);
  }
  BehaviorPathPlannerParameters vehicle{get_small_vehicle_data()->parameters};
  std::vector<double> arc;
  std::vector<Flank> wall;
};

TEST_F(WayBackBesideAWallTest, noneWhereSomebodyOnlyWaits)
{
  EXPECT_FALSE(is_free(wall, false));
  EXPECT_FALSE(is_free({{12.0, -0.01, true, 0.4, 0.9}}, false));  // where it is back in the lane, before it stops, too
}

TEST_F(WayBackBesideAWallTest, thereIsOneIfNothingStandsThere)
{
  for (const bool somebody_comes : {true, false}) {
    EXPECT_TRUE(is_free({}, somebody_comes));
    EXPECT_TRUE(is_free({{17.4, 1.0, true, 0.4, 0.9}}, somebody_comes));   // for whom it stops
    EXPECT_TRUE(is_free({{5.0, -0.8, true, 0.4, 0.9}}, somebody_comes));   // a wall with room beside it
    EXPECT_TRUE(is_free(wall, somebody_comes, 0.76));                      // it is as far in already
  }
}

TEST_F(WayBackBesideAWallTest, theLeastRoomIsKeptAlsoWhenSomebodyComes)
{
  EXPECT_FALSE(is_free(wall, true));  // the front corner would come to 0.34 m
  for (auto & q : wall) q.l -= 0.1;
  EXPECT_TRUE(is_free(wall, true));  // 0.44 m: better than in their way
  EXPECT_FALSE(is_free(wall, false));
  EXPECT_FALSE(is_free({{5.0, 0.4, true, 0.4, 0.9}}, true));
  EXPECT_FALSE(is_free({{12.0, 0.2, true, 0.4, 0.9}}, true));  // all of the way counts, not only going across
}

/// 23 Dec 2026, real clouds (0101-014935, 28.37 s): a piece of the wall 10.7 m ahead was a car for 2.3 s, with a car parked opposite. The robot was
/// 3.11 m aside, on its way back to 1.3 m: that way was thrown away, it stood 3.1 m aside before the parked car until the scene ended
TEST(TestUtils, aPausedPassStaysOnTheWayBackItIsOn)
{
  EXPECT_FALSE(getPausedAt(3.11, 3.10, 0.05));
  EXPECT_FALSE(getPausedAt(2.4, 2.4, 0.05));
  // on the way out it goes no further
  ASSERT_TRUE(getPausedAt(1.63, 3.10, 0.05));
  EXPECT_NEAR(getPausedAt(1.63, 3.10, 0.05).value(), 1.63, epsilon);
  ASSERT_TRUE(getPausedAt(-0.1, 1.0, 0.05));
  EXPECT_NEAR(getPausedAt(-0.1, 1.0, 0.05).value(), 0.0, epsilon);
}

/// the same drive (0101-014935), 33.4 s: the robot stands 3.1 m aside, on the left a car is parked that lets it be 2.1 m aside from 5.0 m
/// on, on the right the wall needs 1.5 m and something behind it 1.8 m until 9.5 m. The way back was one line of 14.7 m, 0.7 m too far aside at
/// the car; no way was ever registered. (The first piece of what is needed, 1.3 m within 0.9 m, is too short for a line and is left out)
class BackFromAStandTest : public CalledBackTest
{
protected:
  static constexpr double NOW = 3.1;
  static constexpr double LETS = 2.1;
  static constexpr double WALL = 1.5;
  std::vector<std::pair<double, double>> wall_{{5.9, -0.2}, {15.2, -0.2}, {15.2, -2.0}, {5.9, -2.0}};
  void SetUp() override
  {
    CalledBackTest::SetUp();
    parameters_->quantize_size = 0.1;  // [m] as on the vehicle
    parameters_->lateral_execution_threshold = 0.05;
    parameters_->max_left_shift_length = parameters_->max_right_shift_length = 5.0;
    parameters_->min_prepare_distance = 1.0;
    parameters_->max_prepare_time = 1.0;
    parameters_->nominal_avoidance_speed = 5.56;
    parameters_->velocity_map = {1.0, 2.78, 4.17};
    parameters_->lateral_min_jerk_map = {0.4, 0.8, 1.2};
    parameters_->lateral_max_jerk_map = {0.6, 1.5, 2.0};
    // the path as the planner has it, a point every 0.3 m: the first 0.9 m are too short for a line
    auto & path = data_.reference_path.points;
    const auto coarse = path;
    path.clear();
    for (double s = 0.0; s < static_cast<double>(coarse.size() - 1); s += 0.3) {
      const auto i = static_cast<size_t>(s);
      const auto & a = coarse.at(i).point.pose.position;
      const auto & b = coarse.at(i + 1).point.pose.position;
      const double part = s - static_cast<double>(i);
      path.push_back(coarse.at(i));
      path.back().point.pose.position = create_point(a.x + part * (b.x - a.x), a.y + part * (b.y - a.y), a.z);
    }
    data_.reference_path_rough = data_.reference_path;
    drive_to(0.0);
    data_.reference_pose = path.at(data_.ego_closest_path_index).point.pose;
    helper_->setPreviousReferencePath(data_.reference_path);
    std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry)->twist.twist.linear.x = 0.0;
    stand_aside(NOW);
  }

  void stand_aside(const double level)  // [m] where the robot is
  {
    set_level(level);
    PathShifter shifter;
    shifter.setPath(data_.reference_path);
    ShiftLine passed;  // as neroAnchorSetBase makes the base offset
    const auto & points = data_.reference_path.points;
    passed.start = points.at(0).point.pose;
    passed.end = points.at(1).point.pose;
    passed.start_shift_length = passed.end_shift_length = level;
    shifter.setShiftLines({passed});
    shifter.removeBehindShiftLineAndSetBaseOffset(points.size() - 1);
    generator_->setPathShifter(shifter);
  }

  template <class Ask>
  void on_the_vehicle(const Ask & ask)  // the switch is read once in a process
  {
    ::testing::FLAGS_gtest_death_test_style = "threadsafe";
    setenv("NERO_SOA_REPLAN_ANCHOR", "0.2,1.0", 1);
    EXPECT_EXIT(std::exit(ask() ? 0 : 1), ::testing::ExitedWithCode(0), "");
    unsetenv("NERO_SOA_REPLAN_ANCHOR");
  }

  AvoidLineArray plan(const bool is_parked_opposite)
  {
    return plan(is_parked_opposite, {lay(0.0, 9.5, 1.8, 1.8), lay(9.5, 29.9, 1.8, 0.0)});
  }

  AvoidLineArray plan(const bool is_parked_opposite, const AvoidLineArray & remembered)
  {
    const auto & p = planner_data_->parameters;
    const double front = p.base_link2front;
    auto car = thing({{5.0 + front, 0.0}, {9.2 + front, 0.0}, {9.2 + front, 1.8}, {5.0 + front, 1.8}}, ObjectClassification::CAR, Direction::LEFT);
    const double whole = 0.5 * p.vehicle_width + getLeastRoom(car, parameters_) +
                         parameters_->object_parameters.at(ObjectClassification::CAR).lateral_soft_margin;
    car.object.kinematics.initial_pose_with_covariance.pose.position = at(0.0, LETS + whole);
    auto wall = thing(wall_, ObjectClassification::UNKNOWN, Direction::RIGHT);
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(data_.reference_path, at(0.0, 0.0), wall);
    wall.avoid_required = true;
    wall.to_road_shoulder_distance = 5.0;
    generator_->neroAnchorSetMemory(remembered, data_, -1.0e9, 2);
    wall.avoid_margin = WALL + 0.2;
    data_.target_objects = {wall};
    next_list(is_parked_opposite ? ObjectDataArray{car} : ObjectDataArray{});
    DebugData debug;
    return generator_->generate(data_, debug);
  }

  static double aside(const AvoidLineArray & lines, const double s)
  {
    double level = NOW;
    for (const auto & l : lines) {
      if (s <= l.start_longitudinal) return level;
      if (s < l.end_longitudinal) {
        return level + getPartAcross((s - l.start_longitudinal) / (l.end_longitudinal - l.start_longitudinal)) * (l.end_shift_length - level);
      }
      level = l.end_shift_length;
    }
    return level;
  }

  static void tell(const AvoidLineArray & lines)
  {
    for (const auto & l : lines) {
      std::cerr << "[" << l.start_longitudinal << ">" << l.end_longitudinal << " " << l.start_shift_length << ">" << l.end_shift_length << "] ";
    }
    std::cerr << std::endl;
  }
};

TEST_F(BackFromAStandTest, beforeTheCarParkedOpposite)
{
  on_the_vehicle([&] {
    const auto lines = plan(true);
    tell(lines);
    bool is_free = !lines.empty();
    for (double s = 5.0; s < 9.0; s += 0.5) is_free = is_free && aside(lines, s) < LETS + 0.05;
    for (double s = 1.0; s < 9.0; s += 0.5) is_free = is_free && aside(lines, s) > 1.8 - 0.1;
    for (double s = 9.0; s < 15.0; s += 0.5) is_free = is_free && aside(lines, s) > WALL - 0.1;
    return is_free;
  });
}

/// 0101-165835, 0101-154028 and 0101-153806: the robot is on its way back, its straight line is up to 0.6 m nearer to the lane than its
/// curved one. The plan begins at the straight one, what is needed at the curved one: where the line back ends, more was needed than it
/// began with. No line leads back then; the planner looked for one without end, no path came any more, the vehicle made an emergency stop
TEST_F(BackFromAStandTest, theAnswerComesAlsoWhereMoreIsNeededThanTheLineBeginsWith)
{
  struct Case
  {
    double robot, straight;  // [m] aside
    double from, to, top;    // what it is beside
    double level, until, end;  // the way it remembers
  };
  for (const auto & c : {
         Case{3.732, 3.149, -3.566, 4.957, 2.462, 3.600, 6.776, 21.770},
         Case{3.618, 2.932, -7.201, 6.138, 2.548, 3.460, 2.840, 30.616},
         Case{3.621, 3.121, -1.886, 8.131, 2.517, 3.503, 4.668, 32.853},
         Case{3.616, 2.999, -11.756, 8.504, 2.375, 3.217, 6.375, 23.529},
         Case{3.635, 2.947, -0.977, 7.936, 2.244, 3.389, 6.927, 24.899},
         Case{3.988, 3.341, -8.541, 8.146, 2.846, 3.691, 0.950, 26.016}}) {
    SCOPED_TRACE(c.robot);
    wall_ = {{c.from, c.top}, {c.to, c.top}, {c.to, -2.0}, {c.from, -2.0}};
    on_the_vehicle([&] {
      std::const_pointer_cast<nav_msgs::msg::Odometry>(planner_data_->self_odometry)->twist.twist.linear.x = 1.72;
      stand_aside(c.robot);
      ShiftedPath way;
      way.path = data_.reference_path;
      way.shift_length.assign(way.path.points.size(), c.straight);
      helper_->setPreviousLinearShiftPath(way);
      alarm(5);  // [s] an answer takes 2 ms
      tell(plan(true, {lay(0.0, c.until, c.robot, c.level), lay(c.until, c.end, c.level, 0.0)}));
      return true;
    });
  }
}

TEST_F(BackFromAStandTest, nothingNewWithNobodyThere)
{
  on_the_vehicle([&] {
    const auto lines = plan(false);
    tell(lines);
    return lines.empty();
  });
}

/// the same drive (1231-225526), from 24.16 s on: the "car" 17.4 m ahead was none any more in the next cycle, and the pause stopped for the
/// nearest thing instead: 12.3 m, 12.0 m, and 0.5 s later the wall beside the robot, 0 m ahead at 3.3 m/s
TEST(TestUtils, aPausedPassStopsForWhatItWasBegunFor)
{
  std::vector<PathPointWithLaneId> path(200);
  for (size_t i = 0; i < path.size(); ++i) path.at(i).point.pose.position = create_point(0.3 * i, 0.0, 0.0);
  const auto at = [](const double x) { return create_point(x, 1.63, 0.0); };
  // it begins: nothing is fixed yet, the vehicle in the lane or the nearest target is it
  EXPECT_NEAR(getPausedFor(path, at(5.0), 17.4, std::nullopt, 12.3), 17.4, epsilon);
  EXPECT_NEAR(getPausedFor(path, at(5.0), std::nullopt, std::nullopt, 12.3), 12.3, epsilon);
  // the vehicle is none any more: the place stays, whatever is nearer
  EXPECT_NEAR(getPausedFor(path, at(5.3), std::nullopt, at(22.4), 12.3), 17.1, 1.0e-3);
  EXPECT_NEAR(getPausedFor(path, at(6.6), std::nullopt, at(22.4), 0.4), 15.8, 1.0e-3);
  // it is still there and has rolled on
  EXPECT_NEAR(getPausedFor(path, at(6.6), 18.0, at(22.4), 0.4), 18.0, epsilon);
}
}  // namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance
