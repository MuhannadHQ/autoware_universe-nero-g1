// Copyright 2026 The Autoware Contributors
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

// Out of a parking spot, swinging back onto the lane's middle: who is waited for. In a program of its own:
// the holds are switched on by the environment (see CMakeLists.txt), read once per process.

#include "autoware/freespace_planner/freespace_planner_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_perception_msgs/msg/predicted_objects.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using autoware::freespace_planner::FreespacePlannerNode;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_planning_msgs::msg::TrajectoryPoint;
using geometry_msgs::msg::Pose;

// a lane along +x, its middle at y = 0; the way back onto the middle begins 1.15 m left of it at x = 0 and is
// 8 m long; the vehicle 2 m into it, where going on takes it further into the way of whoever is behind
class TestFreespacePlanner : public ::testing::Test
{
protected:
  static constexpr double tail = 0.35;        // [m] behind the vehicle's pose
  static constexpr double car_length = 4.6;   // [m]

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    auto options = rclcpp::NodeOptions{};
    options.arguments(
      {"--ros-args", "--params-file",
       ament_index_cpp::get_package_share_directory("autoware_test_utils") +
         "/config/test_vehicle_info.param.yaml",
       "--params-file",
       ament_index_cpp::get_package_share_directory("autoware_freespace_planner") +
         "/config/freespace_planner.param.yaml"});
    // a small delivery robot, 1.60 m long and 0.82 m wide
    for (const auto & [name, value] : std::vector<std::pair<std::string, double>>{
           {"wheel_radius", 0.21},
           {"wheel_width", 0.12},
           {"wheel_base", 0.85},
           {"wheel_tread", 0.645},
           {"front_overhang", 0.4},
           {"rear_overhang", 0.35},
           {"left_overhang", 0.088},
           {"right_overhang", 0.088},
           {"vehicle_height", 0.52},
           {"max_steer_angle", 0.35}}) {
      options.append_parameter_override(name, value);
    }
    node_ = std::make_shared<FreespacePlannerNode>(options);
    node_->nero_exit_active_ = true;
    set_way(1.0);
  }

  void TearDown() override
  {
    node_ = nullptr;
    rclcpp::shutdown();
  }

  static Pose pose(const double x, const double y, const double yaw)
  {
    Pose p;
    p.position = autoware_utils::create_point(x, y, 0.0);
    p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
    return p;
  }

  void set_way(const double velocity)
  {
    auto & way = node_->partial_trajectory_;
    way.header.frame_id = "map";
    way.points.clear();
    for (double x = 0.0; x <= 12.5; x += 0.1) {
      const double s = std::min(x / 8.0, 1.0);
      TrajectoryPoint point;
      point.pose = pose(x, 1.15 * (1.0 - s * s * (3.0 - 2.0 * s)), std::atan(-1.15 * 6.0 * s * (1.0 - s) / 8.0));
      point.longitudinal_velocity_mps = velocity;
      way.points.push_back(point);
    }
    node_->trajectory_ = way;
    node_->target_index_ = way.points.size() - 1;
    drive_to(20);
  }

  void drive_to(const size_t index) { node_->current_pose_.pose = node_->partial_trajectory_.points.at(index).pose; }
  void node_objects_arrive() { node_->neroOnObjects(node_->nero_objects_); }
  void set_in_spot(const bool in_spot)
  {
    node_->nero_spots_.clear();
    if (in_spot) node_->nero_spots_ = {{{-1.0, 0.5}, {1.0, 0.5}, {1.0, 2.0}, {-1.0, 2.0}}};
  }
  void stood_there_for(const double seconds)
  {
    node_->nero_car_moved_at_[{}] = node_->get_clock()->now().seconds() - seconds;
  }
  void turn_to(const double heading_deg)
  {
    node_->current_pose_.pose.orientation =
      autoware_utils::create_quaternion_from_yaw(heading_deg * M_PI / 180.0);
  }
  void set_leaving(const bool leaving) { node_->nero_exit_active_ = leaving; }

  // a road user that keeps its way and speed for 8 s
  bool holds_for(
    const Pose & where, const double speed, const uint8_t label = ObjectClassification::CAR,
    const double length = car_length, const double width = 1.85,
    const uint8_t shape = autoware_perception_msgs::msg::Shape::BOUNDING_BOX)
  {
    PredictedObject car;
    car.kinematics.initial_pose_with_covariance.pose = where;
    car.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
    car.classification.resize(1);
    car.classification.front().label = label;
    car.classification.front().probability = 0.8;
    car.shape.type = shape;
    car.shape.dimensions.x = length;
    car.shape.dimensions.y = width;
    car.shape.dimensions.z = 1.5;
    car.kinematics.predicted_paths.resize(1);
    auto & path = car.kinematics.predicted_paths.front();
    path.confidence = 1.0;
    path.time_step = rclcpp::Duration::from_seconds(0.5);
    for (double t = 0.0; t <= 8.0; t += 0.5) {
      path.path.push_back(autoware_utils::calc_offset_pose(where, speed * t, 0.0, 0.0));
    }
    auto objects = std::make_shared<PredictedObjects>();
    objects->header.frame_id = "map";
    if (!predicted) car.kinematics.predicted_paths.clear();
    objects->objects.push_back(car);
    node_->nero_objects_ = objects;
    if (!holding_on) node_->nero_holding_ = false;
    return node_->neroPredictedHold();
  }
  void set_predicted(const bool on) { predicted = on; }
  // the next cycle of a hold
  bool still_holds_for(const Pose & where, const double speed)
  {
    holding_on = true;
    const bool holds = holds_for(where, speed);
    holding_on = false;
    return holds;
  }
  bool holding_on = false;
  bool predicted = true;
  // on the lane's middle, its front `gap` behind the vehicle's tail
  bool holds_for_car_behind(const double gap, const double speed)
  {
    const double x = node_->current_pose_.pose.position.x - tail - gap - 0.5 * car_length;
    return holds_for(pose(x, 0.0, 0.0), speed);
  }

  std::shared_ptr<FreespacePlannerNode> node_;
};

TEST_F(TestFreespacePlanner, ACarBesideOrFromTheSideIsWaitedFor)
{
  EXPECT_TRUE(holds_for(pose(2.0, -0.9, 0.0), 1.0));          // beside, on the side the way back goes to
  EXPECT_TRUE(holds_for(pose(0.0, -1.0, 0.0), 1.0));         // its front already beside the vehicle's tail
  EXPECT_TRUE(holds_for(pose(7.0, -5.0, M_PI_2), 1.5));       // crossing
  EXPECT_TRUE(holds_for(pose(14.0, 0.0, M_PI), 3.0));         // oncoming
}

TEST_F(TestFreespacePlanner, ACarThatHasPassedIsNotWaitedFor)
{
  drive_to(0);
  EXPECT_FALSE(holds_for(pose(14.0, 0.0, 0.0), 3.0));
  EXPECT_FALSE(holds_for(pose(7.0, 0.0, 0.0), 3.0));
  EXPECT_TRUE(holds_for(pose(4.5, 0.0, 0.0), 3.0));   // not past yet
  EXPECT_TRUE(holds_for(pose(8.0, 0.0, 0.0), 0.6));   // slower than the vehicle
}

TEST_F(TestFreespacePlanner, InTheSpotItWaitsForRoomBehindTheCarAhead)
{
  drive_to(0);
  set_in_spot(true);
  const auto car_with_rear_at = [](const double x) { return pose(x + 0.5 * car_length, 0.0, 0.0); };
  stood_there_for(1.0);
  EXPECT_TRUE(holds_for(car_with_rear_at(4.4), 0.0));   // stands
  EXPECT_FALSE(holds_for(car_with_rear_at(5.6), 0.0));  // stands far enough
  EXPECT_TRUE(holds_for(car_with_rear_at(4.4), 1.0));   // would stand after 0.2 m
  EXPECT_FALSE(holds_for(car_with_rear_at(4.4), 3.0));  // after 1.5 m
  set_in_spot(false);
  EXPECT_FALSE(holds_for(car_with_rear_at(4.4), 0.0));  // out already: the costmap check
}

TEST_F(TestFreespacePlanner, OnceThereIsRoomItGoesAtOnce)
{
  drive_to(0);
  set_in_spot(true);
  EXPECT_TRUE(holds_for(pose(6.5, 0.0, 0.0), 1.0));
  EXPECT_FALSE(still_holds_for(pose(8.5, 0.0, 0.0), 3.0));
}

TEST_F(TestFreespacePlanner, AParkedCarIsNotWaitedFor)
{
  drive_to(0);
  set_in_spot(true);
  EXPECT_FALSE(holds_for(pose(6.7, 0.0, 0.0), 0.0));       // along the lane, it has not driven
  stood_there_for(1.0);                                    // a neighbour that has just parked, across the lane
  EXPECT_FALSE(holds_for(pose(3.9, 1.0, M_PI_2), 0.0));
  EXPECT_FALSE(holds_for(pose(3.9, 1.0, -M_PI_2), 0.0));
}

TEST_F(TestFreespacePlanner, ACarThatHasJustStoppedIsRemembered)
{
  drive_to(0);
  set_in_spot(true);
  holds_for(pose(4.0, 0.0, 0.0), 3.0);
  node_objects_arrive();
  EXPECT_TRUE(holds_for(pose(6.7, 0.0, 0.0), 0.0));
}

TEST_F(TestFreespacePlanner, ACarThatStaysThereDoesNotLockTheVehicleIn)
{
  drive_to(0);
  set_in_spot(true);
  stood_there_for(9.0);
  EXPECT_TRUE(holds_for(pose(6.7, 0.0, 0.0), 0.0));
  stood_there_for(10.5);
  EXPECT_FALSE(holds_for(pose(6.7, 0.0, 0.0), 0.0));
}

TEST_F(TestFreespacePlanner, ACarThatHasPassedIsWaitedForWhenNothingIsPredictedForIt)
{
  drive_to(0);
  set_predicted(false);
  EXPECT_TRUE(holds_for(pose(7.0, 0.0, 0.0), 3.0));
}

TEST_F(TestFreespacePlanner, ACarThatComesTowardsTheVehicleIsWaitedFor)
{
  drive_to(0);
  EXPECT_TRUE(holds_for(pose(38.0, 0.0, M_PI), 3.4));
  EXPECT_TRUE(holds_for(pose(38.0, -0.5, M_PI), 5.0));
  // and stopped for when the vehicle is in the lane already
  drive_to(90);
  EXPECT_TRUE(holds_for(pose(24.0, 0.0, M_PI), 3.0));
  EXPECT_TRUE(holds_for(pose(16.0, 0.0, M_PI), 3.0));
  turn_to(70.0);  // still turning out of the spot: its way counts, not where it points
  EXPECT_TRUE(holds_for(pose(16.0, 0.0, M_PI), 3.0));
}

TEST_F(TestFreespacePlanner, SomeoneOnFootAheadIsWaitedFor)
{
  drive_to(0);
  EXPECT_TRUE(holds_for(pose(7.0, 0.0, 0.0), 1.4, ObjectClassification::PEDESTRIAN, 0.5, 0.5));
  EXPECT_TRUE(holds_for(pose(7.0, 0.0, 0.0), 3.0, ObjectClassification::BICYCLE, 1.8, 0.6));
}

TEST_F(TestFreespacePlanner, PeopleAndTwoWheelersAreWaitedFor)
{
  for (const double x : {-1.0, 0.0, 1.5, 3.0}) {  // behind and beside, on the side of the way back
    EXPECT_TRUE(holds_for(pose(x, -0.3, 0.0), 1.2, ObjectClassification::PEDESTRIAN, 0.5, 0.5)) << x;
    EXPECT_TRUE(holds_for(pose(x, -0.3, 0.0), 3.0, ObjectClassification::BICYCLE, 1.8, 0.6)) << x;
    EXPECT_TRUE(holds_for(pose(x, -0.3, 0.0), 1.5, ObjectClassification::MOTORCYCLE, 2.0, 0.8)) << x;
  }
}
