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

// A plan with a change of direction: what the vehicle does once it stands near the turning point.

#include "autoware/freespace_planner/freespace_planner_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>

using autoware::freespace_planner::FreespacePlannerNode;
using autoware_planning_msgs::msg::TrajectoryPoint;
using nav_msgs::msg::OccupancyGrid;

// backwards 1.5 m to the turning point at (10, 10), then forwards along a gentle arc to the goal
class TestFreespacePlanner : public ::testing::Test
{
protected:
  static constexpr double turn_x = 10.0;
  static constexpr double turn_y = 10.0;
  static constexpr size_t turn = 15;  // index of the turning point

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
      {"vehicle_shape_margin_m", 0.4}, {"theta_size", 120}, {"th_arrived_distance_m", 0.5}, {"time_limit", 5000.0},
      {"astar.use_back", true}, {"astar.search_method", "forward"}, {"astar.expansion_distance", 0.5}});
    node_ = std::make_shared<FreespacePlannerNode>(options);
    set_wall(false);
    make_plan();
    node_->current_pose_.header.frame_id = "map";

    auto odom = std::make_shared<nav_msgs::msg::Odometry>();  // it stands
    node_->odom_ = odom;
    node_->odom_buffer_.assign(1, odom);
  }

  // the plan of every test, as a search made it
  void make_plan()
  {
    node_->trajectory_.points.clear();
    TrajectoryPoint point;
    for (size_t i = 0; i <= turn; ++i) {
      point.pose = pose(turn_x + 0.1 * static_cast<double>(turn - i), turn_y, 0.0);
      point.longitudinal_velocity_mps = -0.5;
      node_->trajectory_.points.push_back(point);
    }
    constexpr double radius = 10.0;
    for (int i = 1; i <= 60; ++i) {
      const double a = 0.1 * i / radius;
      point.pose = pose(turn_x + radius * std::sin(a), turn_y + radius * (1.0 - std::cos(a)), a);
      point.longitudinal_velocity_mps = 0.5;
      node_->trajectory_.points.push_back(point);
    }
    node_->reversing_indices_ = {turn};
    node_->prev_target_index_ = 0;
    node_->target_index_ = turn;
    node_->goal_pose_.header.frame_id = "map";
    node_->goal_pose_.pose = point.pose;
  }

  void TearDown() override
  {
    node_ = nullptr;
    rclcpp::shutdown();
  }

  static geometry_msgs::msg::Pose pose(const double x, const double y, const double yaw)
  {
    geometry_msgs::msg::Pose p;
    p.position = autoware_utils::create_point(x, y, 0.0);
    p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
    return p;
  }

  // between the vehicle and the goal, over the whole width
  void set_wall(const bool there)
  {
    auto grid = autoware::test_utils::makeCostMapMsg(300, 300, 0.1);
    grid.header.frame_id = "map";
    for (size_t row = 0; there && row < grid.info.height; ++row) grid.data.at(row * grid.info.width + 130) = 100;
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid);
  }
  void stand_at(const double x, const double y, const double yaw) { node_->current_pose_.pose = pose(x, y, yaw); }
  void set_one_move() { node_->nero_one_move_plan_ = true; }
  void set_same_direction()
  {
    for (auto & point : node_->trajectory_.points) point.longitudinal_velocity_mps = -0.5;
  }
  void at_standstill() { node_->updateTargetIndex(); }
  // the search that looks for another way while something stands on the path (NERO_FREESPACE_KEEP_PLAN), from where it stands
  bool other_search_finds_a_way()
  {
    node_->neroPlanWithHold();
    return node_->trajectory_.points.size() > 1;
  }
  // the next search is asked to begin with a straight move
  bool straight_move_asked() const { return node_->nero_lead_in_now_; }
  // it waits for a blocked straight approach: no search is run in this cycle
  void waiting_for_the_straight_approach()
  {
    const double now = node_->get_clock()->now().seconds();
    node_->nero_straight_wait_since_ = now;
    node_->nero_straight_wait_try_ = now;
  }

  geometry_msgs::msg::Pose vehicle() const { return node_->current_pose_.pose; }

  // the piece the vehicle is given next
  geometry_msgs::msg::Pose next_start() const { return node_->trajectory_.points.at(node_->prev_target_index_).pose; }
  // where the next piece and those after it lead, for the message of a test that fails
  std::string way_on() const
  {
    std::stringstream text;
    const auto & points = node_->trajectory_.points;
    for (size_t i = node_->prev_target_index_; i < points.size(); i += 5) {
      const auto & p = points.at(i);
      text << "(" << p.pose.position.x << " " << p.pose.position.y << " " << tf2::getYaw(p.pose.orientation) << " at "
           << p.longitudinal_velocity_mps << ") ";
    }
    text << "target " << node_->target_index_ << " of " << points.size();
    return text.str();
  }
  bool next_is_forward_to_the_goal() const
  {
    const auto & points = node_->trajectory_.points;
    for (size_t i = node_->prev_target_index_ + 1; i < points.size(); ++i) {
      if (points.at(i).longitudinal_velocity_mps < 0.0) return false;
    }
    return autoware_utils::calc_distance2d(points.back().pose, node_->goal_pose_.pose) < 0.6;
  }
  // the old plan, and the piece after the turning point is not given out
  bool still_at_the_turning_point() const
  {
    return node_->prev_target_index_ == 0 && node_->target_index_ == turn && node_->trajectory_.points.size() == turn + 61;
  }
  bool plan_is_the_old_one() const { return node_->prev_target_index_ == turn && node_->trajectory_.points.size() == turn + 61; }

  std::shared_ptr<FreespacePlannerNode> node_;
};

// It stops short of the turning point (0.28 m in the simulator, up to 0.3 m on the vehicle), a little beside it and not quite at its
// heading: the way on begins there, not at the point it did not reach.
TEST_F(TestFreespacePlanner, TheNextPieceBeginsWhereTheVehicleStands)
{
  stand_at(turn_x + 0.28, turn_y - 0.03, -0.14);
  at_standstill();
  EXPECT_LT(autoware_utils::calc_distance2d(next_start(), vehicle()), 0.05);
  EXPECT_NEAR(tf2::getYaw(next_start().orientation), -0.14, 0.03);
  EXPECT_TRUE(next_is_forward_to_the_goal()) << way_on();
}

// nothing found from there: it stays, does not drive the way that was planned from somewhere else, and goes on once there is one
TEST_F(TestFreespacePlanner, WithoutAWayFromThereItStaysStanding)
{
  stand_at(turn_x + 0.28, turn_y, 0.0);
  set_wall(true);
  at_standstill();
  EXPECT_TRUE(still_at_the_turning_point());

  set_wall(false);
  at_standstill();  // it does not search in every cycle
  EXPECT_TRUE(still_at_the_turning_point());

  rclcpp::sleep_for(std::chrono::milliseconds(1100));
  at_standstill();
  EXPECT_FALSE(still_at_the_turning_point());
  EXPECT_LT(autoware_utils::calc_distance2d(next_start(), vehicle()), 0.05);
  EXPECT_TRUE(next_is_forward_to_the_goal()) << way_on();
}

// a move that is no makeshift is driven as planned
TEST_F(TestFreespacePlanner, AMoveOfItsOwnIsNotPlannedAgain)
{
  stand_at(turn_x + 0.28, turn_y, 0.0);
  set_one_move();
  at_standstill();
  EXPECT_TRUE(plan_is_the_old_one());
}

// a piece that ends where the plan goes on in the same direction (the stop before the straight into the goal) is no turning point
TEST_F(TestFreespacePlanner, WithoutAChangeOfDirectionThePlanGoesOn)
{
  stand_at(turn_x + 0.28, turn_y, 0.0);
  set_same_direction();
  at_standstill();
  EXPECT_TRUE(plan_is_the_old_one());
}

// not at the turning point yet: nothing happens
TEST_F(TestFreespacePlanner, FarFromTheTurningPointNothingChanges)
{
  stand_at(turn_x + 0.8, turn_y, 0.0);
  at_standstill();
  EXPECT_TRUE(still_at_the_turning_point());
}

// The tries at a turning point belong to the plan they were made for. When another search finds a way meanwhile (the one that looks for
// another way while something stands on the path), the next turning point is that plan's first: it is planned on at once, from where the
// vehicle stands, with no straight move forced first and no wait left over from the old plan.
TEST_F(TestFreespacePlanner, AWayFoundByAnotherSearchLeavesNoTriesBehind)
{
  stand_at(turn_x + 0.28, turn_y, 0.0);
  set_wall(true);
  at_standstill();
  EXPECT_TRUE(still_at_the_turning_point());

  set_wall(false);
  ASSERT_TRUE(other_search_finds_a_way());

  make_plan();  // the new plan comes to a turning point of its own
  at_standstill();
  EXPECT_FALSE(still_at_the_turning_point());
  EXPECT_LT(autoware_utils::calc_distance2d(next_start(), vehicle()), 0.05);
  EXPECT_FALSE(straight_move_asked());
}

// A search at the turning point that ends before it begins (it waits for a straight approach, or after a search that found nothing)
// leaves no straight move first to the search after it.
TEST_F(TestFreespacePlanner, ASearchThatDidNotRunAsksNothingOfTheNext)
{
  stand_at(turn_x + 0.28, turn_y, 0.0);
  set_wall(true);
  at_standstill();  // first try: nothing
  rclcpp::sleep_for(std::chrono::milliseconds(1100));
  waiting_for_the_straight_approach();
  at_standstill();  // second try, which would have asked for a straight move first
  EXPECT_TRUE(still_at_the_turning_point());
  EXPECT_FALSE(straight_move_asked());
}
