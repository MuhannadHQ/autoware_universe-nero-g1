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

// The makeshift way out of a parking spot and the one move that replaces it. In a program of its own:
// the one move is switched on by the environment (see CMakeLists.txt), read once per process.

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

// the vehicle stands in the spot at (10, 10) and points at the lane, which crosses in front of it to
// the left; the way out ends 8 m along the lane
class TestFreespacePlanner : public ::testing::Test
{
protected:
  static constexpr double start_x = 10.0;
  static constexpr double start_y = 10.0;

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
    node_ = std::make_shared<FreespacePlannerNode>(options);
    set_blocker(true);

    node_->nero_exit_active_ = true;
    node_->nero_spots_ = {{{8.0, 9.0}, {11.0, 9.0}, {11.0, 11.0}, {8.0, 11.0}}};
    roll(0.0);
    node_->current_pose_.header.frame_id = "map";
    node_->current_pose_.pose.position = autoware_utils::create_point(start_x, start_y, 0.0);
    node_->goal_pose_.header.frame_id = "map";
    node_->goal_pose_.pose.position = autoware_utils::create_point(start_x + 5.0, start_y + 8.0, 0.0);
    node_->goal_pose_.pose.orientation = autoware_utils::create_quaternion_from_yaw(M_PI_2);
    set_makeshift();
  }

  void TearDown() override
  {
    node_ = nullptr;
    rclcpp::shutdown();
  }

  // something on the arc into the lane
  void set_blocker(const bool there)
  {
    auto grid = autoware::test_utils::makeCostMapMsg(300, 300, 0.1);
    grid.header.frame_id = "map";
    if (there) grid.data.at(130 * grid.info.width + 145) = 100;
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid);
  }

  void new_route() { node_->nero_one_move_wait_since_ = -1.0; }

  // half a metre backwards first
  void set_makeshift()
  {
    node_->trajectory_.points.clear();
    for (int i = 0; i < 6; ++i) {
      TrajectoryPoint point;
      point.pose.position = autoware_utils::create_point(start_x - 0.1 * i, start_y, 0.0);
      point.longitudinal_velocity_mps = -0.5;
      node_->trajectory_.points.push_back(point);
    }
    node_->partial_trajectory_ = node_->trajectory_;
    node_->nero_one_move_plan_ = false;
    node_->reset_in_progress_ = false;
  }

  void back_up(const double distance) { node_->current_pose_.pose.position.x -= distance; }
  void leave_the_spot() { node_->current_pose_.pose.position.x = 11.5; }
  void roll(const double velocity)
  {
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->twist.twist.linear.x = velocity;
    node_->odom_buffer_.assign(1, odom);
  }
  void set_autonomous(const bool on)
  {
    using autoware_adapi_v1_msgs::msg::OperationModeState;
    auto state = std::make_shared<OperationModeState>();
    state->mode = on ? OperationModeState::AUTONOMOUS : OperationModeState::STOP;
    state->is_autoware_control_enabled = true;
    node_->nero_op_ = state;
  }
  void set_leaving(const bool leaving) { node_->nero_exit_active_ = leaving; }
  void set_did_not_start() { node_->nero_lead_unstartable_ = true; }
  void set_one_move(const bool one_move) { node_->nero_one_move_plan_ = one_move; }
  bool waits(const double now) { return node_->neroAwaitOneMove(now); }
  bool plans_again() const { return node_->reset_in_progress_ && node_->trajectory_.points.empty(); }

  std::shared_ptr<FreespacePlannerNode> node_;
};

// The route comes at 0 s, autonomous is switched on later, what is in the way goes later still: the
// makeshift never starts, the one move is taken in the very cycle it fits.
TEST_F(TestFreespacePlanner, TheOneMoveIsTakenAsSoonAsItFits)
{
  for (const double autonomous_at : {2.0, 10.0}) {
    for (const double gone_after : {2.0, 5.0, 9.0}) {
      set_makeshift();
      set_blocker(true);
      new_route();
      set_autonomous(false);
      for (double t = 0.05; t < autonomous_at + gone_after; t += 0.1) {
        if (t > autonomous_at) set_autonomous(true);
        ASSERT_TRUE(waits(t)) << "autonomous at " << autonomous_at << ", gone after " << gone_after << ": " << t;
        ASSERT_FALSE(plans_again());
      }
      set_blocker(false);
      EXPECT_TRUE(waits(autonomous_at + gone_after + 0.1));
      EXPECT_TRUE(plans_again());
    }
  }
}

TEST_F(TestFreespacePlanner, WhatStaysDoesNotLockTheVehicleIn)
{
  new_route();
  set_autonomous(true);
  for (double t = 0.05; t < 9.95; t += 0.1) EXPECT_TRUE(waits(t)) << t;
  for (double t = 10.15; t < 20.0; t += 0.1) EXPECT_FALSE(waits(t)) << t;
  EXPECT_FALSE(plans_again());
}

// backed up a little with the makeshift, standing in the spot again: no second wait, but the question is
// still asked
TEST_F(TestFreespacePlanner, AtTheNextStandstillInTheSpotTheOneMoveIsStillTaken)
{
  new_route();
  set_autonomous(true);
  for (double t = 0.05; t < 11.0; t += 0.1) waits(t);
  roll(-0.3);
  back_up(0.5);
  EXPECT_FALSE(waits(12.0));
  roll(0.0);
  EXPECT_FALSE(waits(13.0));
  set_blocker(false);
  EXPECT_TRUE(waits(13.1));
  EXPECT_TRUE(plans_again());
}

TEST_F(TestFreespacePlanner, WhileItRollsAndOnceOutOfTheSpotThePlanStays)
{
  set_blocker(false);
  set_autonomous(true);
  roll(-0.3);
  EXPECT_FALSE(waits(1.0));
  roll(0.0);
  leave_the_spot();
  EXPECT_FALSE(waits(2.0));
  EXPECT_FALSE(plans_again());
}

// the vehicle stood with the one move and did not start: the straight move that is to help it is driven
TEST_F(TestFreespacePlanner, AMoveThatDidNotStartIsNotTakenAgain)
{
  set_autonomous(true);
  set_did_not_start();
  set_blocker(false);
  EXPECT_FALSE(waits(1.0));
  EXPECT_FALSE(plans_again());
}

TEST_F(TestFreespacePlanner, OnlyOnTheWayOutAndOnlyForAMakeshift)
{
  set_blocker(false);
  set_leaving(false);
  EXPECT_FALSE(waits(1.0));
  set_leaving(true);
  set_one_move(true);
  EXPECT_FALSE(waits(2.0));
  EXPECT_FALSE(plans_again());
}
