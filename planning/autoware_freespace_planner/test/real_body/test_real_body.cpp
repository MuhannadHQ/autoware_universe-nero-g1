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

// The plan keeps its margin to everything on the map; the vehicle does not stand exactly on the plan.

#include "autoware/freespace_planner/freespace_planner_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <memory>

using autoware::freespace_planner::FreespacePlannerNode;
using autoware_planning_msgs::msg::TrajectoryPoint;
using nav_msgs::msg::OccupancyGrid;

// a way straight along +x from (10, 10) at 0.5 m/s; the body is 1.6 m x 0.82 m, 1.25 m of it ahead of the vehicle's pose: planned it
// takes y = 9.59 to 10.41 and x = 9.65 to 11.25 at the start. It stops within 0.5 s and 0.6 m/s2: 0.46 m
class TestFreespacePlanner : public ::testing::Test
{
protected:
  static constexpr double left_side = 10.41;
  static constexpr double nose = 11.25;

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
    options.parameter_overrides({{"wheel_base", 0.85}, {"front_overhang", 0.4}, {"rear_overhang", 0.35},
      {"wheel_tread", 0.645}, {"left_overhang", 0.0875}, {"right_overhang", 0.0875}, {"max_steer_angle", 0.35},
      {"vehicle_shape_margin_m", 0.4}});
    node_ = std::make_shared<FreespacePlannerNode>(options);
    grid_ = autoware::test_utils::makeCostMapMsg(300, 300, 0.1);
    grid_.header.frame_id = "map";
    TrajectoryPoint point;
    for (int i = 0; i <= 30; ++i) {
      point.pose.position = autoware_utils::create_point(10.0 + 0.1 * i, 10.0, 0.0);
      point.pose.orientation = autoware_utils::create_quaternion_from_yaw(0.0);
      point.longitudinal_velocity_mps = i < 30 ? 0.5 : 0.0;
      node_->partial_trajectory_.points.push_back(point);
    }
    drive_at(0.0);
    stand_at(0.0, 0.0);
  }

  void TearDown() override
  {
    node_ = nullptr;
    rclcpp::shutdown();
  }

  void drive_at(const double speed)
  {
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->twist.twist.linear.x = speed;
    node_->odom_ = odom;
  }
  // so far to the left of the plan's start, turned so far to the left
  void stand_at(const double left, const double yaw)
  {
    node_->current_pose_.pose.position = autoware_utils::create_point(10.0, 10.0 + left, 0.0);
    node_->current_pose_.pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  }
  // everything between these is taken
  void occupy(const double x0, const double x1, const double y0, const double y1)
  {
    for (size_t row = 0; row < grid_.info.height; ++row) {
      for (size_t column = 0; column < grid_.info.width; ++column) {
        const double x = (static_cast<double>(column) + 0.5) * 0.1;
        const double y = (static_cast<double>(row) + 0.5) * 0.1;
        if (x > x0 && x < x1 && y > y0 && y < y1) grid_.data.at(row * grid_.info.width + column) = 100;
      }
    }
  }
  void points_apart(const double apart, const double speed)
  {
    auto & points = node_->partial_trajectory_.points;
    points.resize(7);
    for (size_t i = 0; i < points.size(); ++i) {
      points.at(i).pose.position.x = 10.0 + apart * static_cast<double>(i);
      points.at(i).longitudinal_velocity_mps = i + 1 < points.size() ? speed : 0.0;
    }
  }
  void plan_backwards()
  {
    auto & points = node_->partial_trajectory_.points;
    for (size_t i = 0; i < points.size(); ++i) {
      points.at(i).pose.position.x = 10.0 - 0.1 * static_cast<double>(i);
      points.at(i).longitudinal_velocity_mps *= -1.0;
    }
  }
  bool meets_obstacle()
  {
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid_);
    return node_->realBodyMeetsObstacle();
  }

  OccupancyGrid grid_;
  std::shared_ptr<FreespacePlannerNode> node_;
};

// a post 0.3 m beside the planned body, a little ahead of it: enough for the plan, not for a vehicle 0.25 m beside its plan
TEST_F(TestFreespacePlanner, BesideItsPlanItStopsBeforeThePost)
{
  occupy(nose + 0.2, nose + 0.4, left_side + 0.3, left_side + 0.5);
  EXPECT_FALSE(meets_obstacle());
  stand_at(0.25, 0.0);
  EXPECT_TRUE(meets_obstacle());
  stand_at(-0.25, 0.0);
  EXPECT_FALSE(meets_obstacle());
}

// standing still, on the way out or not: what it would reach only after it can stop does not count yet
TEST_F(TestFreespacePlanner, OnlyTheWayItNeedsToStopCounts)
{
  occupy(nose + 0.9, nose + 1.2, 9.0, 11.0);
  EXPECT_FALSE(meets_obstacle());
  drive_at(0.8);
  EXPECT_TRUE(meets_obstacle());
}

// a parked neighbour closer than the margin along the whole side: it does not lock the vehicle in
TEST_F(TestFreespacePlanner, AParkedNeighbourDoesNotLockItIn)
{
  occupy(8.0, 14.0, left_side + 0.05, left_side + 1.5);
  EXPECT_FALSE(meets_obstacle());
  stand_at(0.0, 0.2);  // but it does not turn into it
  EXPECT_TRUE(meets_obstacle());
}

// and what is on its way still counts, also with that neighbour beside it
TEST_F(TestFreespacePlanner, WithANeighbourBesideItItStillStopsForWhatIsAhead)
{
  occupy(8.0, 14.0, left_side + 0.05, left_side + 1.5);
  occupy(nose + 0.3, nose + 1.0, 9.8, 10.2);
  EXPECT_TRUE(meets_obstacle());
}

// it leaves its plan little by little, towards something that was beside it all the time: it does not get used to it
TEST_F(TestFreespacePlanner, CreepingUpToWhatIsBesideItCounts)
{
  occupy(8.0, 14.0, left_side + 0.3, left_side + 1.5);
  double left = 0.0;
  while (left < 0.4) {
    stand_at(left, 0.0);
    if (meets_obstacle()) break;
    left += 0.02;
  }
  EXPECT_GT(left, 0.1);
  EXPECT_LT(left, 0.25);
}

// a neighbour nearer than the margin from the start: no nearer than it was then
TEST_F(TestFreespacePlanner, NoNearerToTheNeighbourThanAtTheStart)
{
  occupy(8.0, 14.0, left_side + 0.05, left_side + 1.5);
  double left = 0.0;
  while (left < 0.4) {
    stand_at(left, 0.0);
    if (meets_obstacle()) break;
    left += 0.01;
  }
  EXPECT_LT(left, 0.06);
}

// the points of a searched plan are 0.5 m apart, further than the way it needs to stop when it goes slowly
TEST_F(TestFreespacePlanner, WhatStandsBetweenTwoPointsOfThePlanCounts)
{
  points_apart(0.5, 0.3);
  occupy(nose + 0.1, nose + 0.4, 9.8, 10.2);
  EXPECT_TRUE(meets_obstacle());
}

// a person so close that the place they take reaches over the vehicle's own corner: away from them is free, towards them is not
TEST_F(TestFreespacePlanner, FromAPersonOnlyAway)
{
  occupy(nose - 0.2, nose + 0.8, 9.6, 10.4);
  EXPECT_TRUE(meets_obstacle());
  plan_backwards();
  EXPECT_FALSE(meets_obstacle());
}
