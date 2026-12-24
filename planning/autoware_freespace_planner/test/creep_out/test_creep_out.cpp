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

// The first metres out of a parking spot: creeping only while something is beside where the vehicle stood.
// In a program of its own: the creep is switched on by the environment (see CMakeLists.txt), read once per process.

#include "autoware/freespace_planner/freespace_planner_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using autoware::freespace_planner::FreespacePlannerNode;
using autoware_planning_msgs::msg::TrajectoryPoint;
using nav_msgs::msg::OccupancyGrid;

// the vehicle stood at (10, 10) and drives 10 m straight on along +x
class TestFreespacePlanner : public ::testing::Test
{
protected:
  static constexpr double start = 10.0;  // [m] x and y
  static constexpr double step = 0.1;    // [m]
  static constexpr double fast = 1.0;    // [m/s] the move's speed
  static constexpr double creep = 1.0 / 3.6;
  static constexpr double creep_length = 2.5;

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
    for (int i = 0; i <= 100; ++i) {
      TrajectoryPoint point;
      point.pose.position = autoware_utils::create_point(start + step * i, start, 0.0);
      point.pose.orientation = autoware_utils::create_quaternion_from_yaw(0.0);
      point.longitudinal_velocity_mps = i < 100 ? fast : 0.0;
      node_->trajectory_.points.push_back(point);
    }
    node_->nero_creep_from_ = node_->trajectory_.points.front().pose;
    drive_to(0.0);
    set_beside(false);
  }

  void TearDown() override
  {
    node_ = nullptr;
    rclcpp::shutdown();
  }

  void drive_to(const double distance)
  {
    node_->current_pose_.pose = node_->trajectory_.points.front().pose;
    node_->current_pose_.pose.position.x += distance;
  }

  // one occupied cell 1.2 m to the left of where the vehicle stood
  void set_beside(const bool there)
  {
    auto grid = autoware::test_utils::makeCostMapMsg(300, 300, 0.1);
    grid.header.frame_id = "map";
    if (there) grid.data.at(112 * grid.info.width + 104) = 100;
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid);
  }

  // something stands across the way 3 m ahead for longer than NERO_FREESPACE_KEEP_PLAN, and there is no other way
  void search_in_vain()
  {
    auto grid = *node_->occupancy_grid_;
    for (size_t y = 60; y < 140; ++y) grid.data.at(y * grid.info.width + 130) = 100;
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid);
    node_->partial_trajectory_ = node_->trajectory_;
    node_->target_index_ = node_->trajectory_.points.size() - 1;
    node_->odom_buffer_.assign(1, std::make_shared<nav_msgs::msg::Odometry>());
    node_->node_param_.replan_when_obstacle_found = true;
    node_->node_param_.th_obstacle_time_sec = -1.0;
    const double now = node_->get_clock()->now().seconds();
    node_->nero_blocked_since_ = now - 5.0;
    node_->nero_failed_search_t_ = now;  // the last search found nothing: this one does not either
    ASSERT_TRUE(node_->neroKeepPlan());
    ASSERT_EQ(node_->nero_keep_tries_, 1);
    ASSERT_EQ(node_->trajectory_.points.size(), 101U);
  }

  // one cycle; how far from the start on the vehicle is to creep [m], -1 = not at all
  double creeps_for(const double now)
  {
    node_->partial_trajectory_ = node_->trajectory_;
    node_->neroCreepOut(now);
    const auto & points = node_->partial_trajectory_.points;
    double length = -1.0;
    for (size_t i = 0; i < points.size(); ++i) {
      const double v = points.at(i).longitudinal_velocity_mps;
      if (std::abs(v - creep) < 1e-4) {
        length = step * static_cast<double>(i);
      } else {
        EXPECT_DOUBLE_EQ(v, i + 1 < points.size() ? fast : 0.0) << i;
      }
    }
    return length;
  }

  std::shared_ptr<FreespacePlannerNode> node_;
};

TEST_F(TestFreespacePlanner, WithNothingBesideItDoesNotCreep)
{
  for (double t = 100.0; t < 103.0; t += 0.1) EXPECT_EQ(creeps_for(t), -1.0);
}

TEST_F(TestFreespacePlanner, AParkedNeighbourMakesItCreepTheWholeLength)
{
  set_beside(true);
  for (double d = 0.0; d <= creep_length; d += 0.1) {
    drive_to(d);
    EXPECT_NEAR(creeps_for(100.0 + d / creep), creep_length, step + 1e-6) << d;
  }
  drive_to(creep_length + 0.2);
  EXPECT_EQ(creeps_for(110.0), -1.0);
}

TEST_F(TestFreespacePlanner, AfterASearchInVainItStillCreepsPastANeighbour)
{
  set_beside(true);
  EXPECT_GT(creeps_for(100.0), 0.0);
  search_in_vain();
  set_beside(true);
  EXPECT_GT(creeps_for(110.0), 0.0);
}

// standing (d = 0) or already creeping
TEST_F(TestFreespacePlanner, WhoHasGoneIsNotCreptPast)
{
  for (const double d : {0.0, 1.0}) {
    drive_to(d);
    set_beside(true);
    EXPECT_GT(creeps_for(100.0), 0.0);
    set_beside(false);
    EXPECT_GT(creeps_for(100.9), 0.0);
    for (double t = 101.1; t < 104.0; t += 0.1) EXPECT_EQ(creeps_for(t), -1.0) << t;
  }
}

TEST_F(TestFreespacePlanner, WhoComesBackIsCreptPastAgainAtOnce)
{
  EXPECT_EQ(creeps_for(100.0), -1.0);
  drive_to(1.0);
  set_beside(true);
  EXPECT_GT(creeps_for(101.0), 0.0);
}

TEST_F(TestFreespacePlanner, AFlickeringDotDoesNotMakeItSpeedUpAndSlowDown)
{
  for (int i = 0; i < 80; ++i) {
    set_beside(i % 7 == 0);
    EXPECT_GT(creeps_for(100.0 + 0.1 * i), 0.0) << i;
  }
}
