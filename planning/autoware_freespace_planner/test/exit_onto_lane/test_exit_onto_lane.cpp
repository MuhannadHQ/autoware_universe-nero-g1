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

// The way out of a registered parking spot onto the route's first lane: where the move ends and what
// shape it has. In a program of its own: the switches are read once per process.

#include "autoware/freespace_planner/freespace_planner_node.hpp"
#include "autoware/freespace_planner/utils.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/utility/Utilities.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

using autoware::freespace_planner::FreespacePlannerNode;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::Trajectory;
using geometry_msgs::msg::Pose;
using nav_msgs::msg::OccupancyGrid;

namespace
{
// the car's switches for the way out (nero_switches.sh)
const bool switches_set = setenv("NERO_FREESPACE_EXIT", "8,3.9,0.2,20", 1) == 0 &&
                          setenv("NERO_FREESPACE_ONE_MOVE", "2.4,4.0,1.5,3.6,0,1,0.25", 1) == 0 &&
                          setenv("NERO_SCSEL_EXIT_ROLL", "4.5,15,1.5,0.3", 1) == 0 &&
                          setenv("NERO_FREESPACE_PREDICTED_HOLD_S", "8,3", 1) == 0;

// the place: a lane along +x with its middle at y = 20 m, 3.29 m to each edge (Izdihar home: lanelet
// 2185223), in two lanelets; the spot on its right, the robot in it pointing across the lane
constexpr double lane_y = 20.0;         // [m]
constexpr double lane_half = 3.29;      // [m]
constexpr double first_lane_end = 24.2; // [m] 12.2 m after the spot, as at home
constexpr double lane_end = 39.0;       // [m]
constexpr double spot_x = 12.0;         // [m]
constexpr double home_depth = 2.75;     // [m] the robot's middle to the lane's middle at home
constexpr double swing = 3.9 - home_depth;  // [m] how far past the middle the wide arc ends
constexpr double window = 4.5;          // [m] the selector takes over within this of the move's end

Pose pose_at(const double x, const double y, const double yaw)
{
  Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  return p;
}

double lat(const Pose & p)
{
  return p.position.y - lane_y;
}

double heading_deg(const Pose & p)
{
  return tf2::getYaw(p.orientation) * 180.0 / M_PI;
}
}  // namespace

class TestFreespacePlanner : public ::testing::Test
{
public:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    auto node_options = rclcpp::NodeOptions{};
    const auto autoware_test_utils_dir =
      ament_index_cpp::get_package_share_directory("autoware_test_utils");
    const auto freespace_planner_dir =
      ament_index_cpp::get_package_share_directory("autoware_freespace_planner");
    node_options.arguments(
      {"--ros-args", "--params-file",
       autoware_test_utils_dir + "/config/test_vehicle_info.param.yaml", "--params-file",
       freespace_planner_dir + "/config/freespace_planner.param.yaml"});
    node_ = std::make_shared<FreespacePlannerNode>(node_options);
    costmap_ = autoware::test_utils::makeCostMapMsg(80, 80, 0.5);  // 40 m x 40 m, free, frame map
  }

  void TearDown() override
  {
    node_ = nullptr;
    rclcpp::shutdown();
  }

  // something standing on the lane's middle at x
  void block_middle_at(const double x)
  {
    const auto ix = static_cast<size_t>(std::round(x / costmap_.info.resolution));
    const auto iy = static_cast<size_t>(std::round(lane_y / costmap_.info.resolution));
    costmap_.data.at(iy * costmap_.info.width + ix) = 100;
  }

  // a route out of the spot whose middle is `depth` from the lane's middle, to a goal on the lane at goal_x; the
  // plan from the spot
  Trajectory plan_from_spot(
    const double depth = home_depth, const double goal_x = 36.0, const double corners = 0.0)
  {
    const auto point = [](const double x, const double y) {
      return lanelet::Point3d(lanelet::utils::getId(), x, y, 0.0);
    };
    // the lanelets share the points where they meet, as lanelets that follow one another do in a map
    const auto lane = [](
                        const lanelet::Id id, const lanelet::Point3d & l0, const lanelet::Point3d & l1,
                        const lanelet::Point3d & r0, const lanelet::Point3d & r1) {
      lanelet::LineString3d left(lanelet::utils::getId(), {l0, l1});
      lanelet::LineString3d right(lanelet::utils::getId(), {r0, r1});
      lanelet::Lanelet ll(id, left, right);
      ll.attributes()["type"] = "lanelet";
      ll.attributes()["subtype"] = "road";
      return ll;
    };
    std::vector<lanelet::Point3d> left, right;
    for (const double x : {0.0, first_lane_end, lane_end}) {
      left.push_back(point(x, lane_y + lane_half));
      right.push_back(point(x, lane_y - lane_half));
    }
    auto first = lane(100, left.at(0), left.at(1), right.at(0), right.at(1));
    auto second = lane(101, left.at(1), left.at(2), right.at(1), right.at(2));
    if (corners > 0.0) {
      // a centre line as the map makes it from the edges' points in turn: `corners` left and right of the middle
      // every 1.2 m (Izdihar home, lanelet 2185221: 5 degrees from one piece to the next)
      const auto cornered = [&](const double x0, const double x1) {
        lanelet::LineString3d line(lanelet::utils::getId(), {point(x0, lane_y)});
        int side = 1;
        for (double x = x0 + 1.2; x < x1 - 0.6; x += 1.2, side = -side) {
          line.push_back(point(x, lane_y + side * corners));
        }
        line.push_back(point(x1, lane_y));
        return line;
      };
      first.setCenterline(cornered(0.0, first_lane_end));
      second.setCenterline(cornered(first_lane_end, lane_end));
    }
    auto map = std::make_shared<lanelet::LaneletMap>();
    map->add(first);
    map->add(second);
    const double y = lane_y - depth;
    lanelet::Polygon3d lot(
      lanelet::utils::getId(), {point(spot_x - 4.0, y - 3.0), point(spot_x + 4.0, y - 3.0),
                                point(spot_x + 4.0, y + 1.5), point(spot_x - 4.0, y + 1.5)});
    lot.attributes()["type"] = "parking_lot";
    map->add(lot);
    lanelet::LineString3d spot(lanelet::utils::getId(), {point(spot_x, y - 1.25), point(spot_x, y + 1.25)});
    spot.attributes()["type"] = "parking_space";
    spot.attributes()["width"] = "2.0";
    spot.attributes()["nero_spot"] = "test";
    map->add(spot);

    LaneletRoute route;
    route.header.frame_id = "map";
    route.start_pose = pose_at(spot_x, y, M_PI_2);
    route.goal_pose = pose_at(goal_x, lane_y, 0.0);
    for (const auto id : {100, 101}) {
      autoware_planning_msgs::msg::LaneletSegment segment;
      segment.preferred_primitive.id = id;
      route.segments.push_back(segment);
      if (goal_x <= first_lane_end) break;
    }

    node_->nero_map_ = map;
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(costmap_);
    node_->onRoute(std::make_shared<LaneletRoute>(route));
    return plan_from(route.start_pose);
  }

  // the plan from where the robot is now, on the same route
  Trajectory plan_from(const Pose & pose)
  {
    node_->current_pose_.header.frame_id = "map";
    node_->current_pose_.pose = pose;
    node_->planTrajectory();
    return node_->trajectory_;
  }

  // a cycle of the timer with the robot at the plan's point `index`: the plan after it
  Trajectory cycle_at(const size_t index)
  {
    node_->current_pose_.pose = node_->trajectory_.points.at(index).pose;
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(costmap_);
    node_->neroExitAddReturn();
    node_->partial_trajectory_ = autoware::freespace_planner::utils::get_partial_trajectory(
      node_->trajectory_, node_->prev_target_index_, node_->target_index_, node_->get_clock());
    return node_->trajectory_;
  }
  void unblock() { std::fill(costmap_.data.begin(), costmap_.data.end(), 0); }
  // something stands on the way, as far as the robot looks (the plan's only piece, `ahead` from the robot along it)
  bool blocked_at(const size_t robot, const double ahead)
  {
    cycle_at(robot);
    size_t i = robot;
    for (double d = 0.0; d < ahead; ++i) {
      d += autoware_utils::calc_distance2d(node_->trajectory_.points.at(i), node_->trajectory_.points.at(i + 1));
    }
    const auto & p = node_->trajectory_.points.at(i).pose.position;
    auto grid = costmap_;
    grid.data.at(
      static_cast<size_t>(p.y / grid.info.resolution) * grid.info.width +
      static_cast<size_t>(p.x / grid.info.resolution)) = 100;
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid);
    node_->node_param_.th_obstacle_time_sec = -1.0;  // at once
    return node_->checkCurrentTrajectoryCollision();
  }
  void set_leaving(const bool leaving) { node_->nero_exit_active_ = leaving; }

  // the plan's pieces: each is driven to a stop before the next
  size_t pieces() const { return node_->reversing_indices_.size() + 1; }

  std::shared_ptr<FreespacePlannerNode> node_;
  OccupancyGrid costmap_;
};

// Run 1224-181055: the move ended 1.15 m beside the lane's middle, lane driving's plan was on the middle, the robot
// stood 3.1 s and then turned 24 degrees to get there.
TEST_F(TestFreespacePlanner, TheWayOutEndsOnTheLanesMiddle)
{
  ASSERT_TRUE(switches_set);
  const auto plan = plan_from_spot();
  ASSERT_GT(plan.points.size(), 2U);
  EXPECT_NEAR(lat(plan.points.back().pose), 0.0, 0.02);
  EXPECT_NEAR(heading_deg(plan.points.back().pose), 0.0, 0.5);
}

// The selector takes over within 4.5 m of the move's end: by then the robot is on the middle, along the lane.
TEST_F(TestFreespacePlanner, OnTheMiddleWhenTheSelectorsWindowOpens)
{
  const auto plan = plan_from_spot();
  ASSERT_GT(plan.points.size(), 2U);
  const auto & end = plan.points.back().pose;
  double a_metre_before = 0.0;  // [m] beside the middle, 1 m before the window opens
  for (const auto & p : plan.points) {
    const double to_end = autoware_utils::calc_distance2d(p.pose, end);
    if (to_end > window + 1e-3) {
      if (std::abs(to_end - (window + 1.0)) < 0.06) a_metre_before = std::abs(lat(p.pose));
      continue;
    }
    EXPECT_NEAR(lat(p.pose), 0.0, 0.02) << "at x " << p.pose.position.x;
    EXPECT_NEAR(heading_deg(p.pose), 0.0, 0.5) << "at x " << p.pose.position.x;
  }
  // and no earlier than that: every metre on the middle before the window is driven at parking speed
  EXPECT_GT(a_metre_before, 0.005);
}

// No pause at the arc's end: the whole way out is one piece.
TEST_F(TestFreespacePlanner, TheWayOutIsOnePiece)
{
  const auto plan = plan_from_spot();
  ASSERT_GT(plan.points.size(), 2U);
  EXPECT_EQ(pieces(), 1U);
  for (const auto & p : plan.points) {
    EXPECT_GT(p.longitudinal_velocity_mps, 0.0);
  }
}

// Slowly out of the spot, faster once it is in the lane and drives along it.
TEST_F(TestFreespacePlanner, InTheLaneItIsFaster)
{
  const auto plan = plan_from_spot();
  ASSERT_GT(plan.points.size(), 2U);
  size_t in_lane = 0;
  while (heading_deg(plan.points.at(in_lane).pose) >= 0.5) ++in_lane;
  for (size_t i = 0; i < plan.points.size(); ++i) {
    if (i + 2 >= in_lane && i <= in_lane + 2) continue;
    EXPECT_NEAR(plan.points.at(i).longitudinal_velocity_mps, i < in_lane ? 1.0 : 2.0, 1e-3) << i;
  }
}

// Out of the spot nothing changes: the same wide arc, no further out than before.
TEST_F(TestFreespacePlanner, TheArcOutOfTheSpotIsTheSame)
{
  const auto plan = plan_from_spot();
  ASSERT_GT(plan.points.size(), 2U);
  const double radius = 3.9;  // [m] the arc that ends 3.9 m from the spot, across the lane
  size_t on_arc = 0;
  double furthest = 0.0;
  for (const auto & p : plan.points) {
    furthest = std::max(furthest, lat(p.pose));
    if (heading_deg(p.pose) < 0.5) continue;  // past the arc
    ++on_arc;
    EXPECT_NEAR(
      std::hypot(p.pose.position.x - (spot_x + radius), p.pose.position.y - (lane_y - home_depth)), radius,
      0.01);
  }
  EXPECT_GT(on_arc, 50U);
  EXPECT_NEAR(furthest, swing, 0.01);
}

// Back to the middle gently: never further out again, at most 15 degrees to the lane, well under the arc's curvature.
TEST_F(TestFreespacePlanner, TheReturnToTheMiddleIsGentle)
{
  const auto plan = plan_from_spot();
  ASSERT_GT(plan.points.size(), 2U);
  ASSERT_NEAR(lat(plan.points.back().pose), 0.0, 0.02);
  size_t first = 0;  // the first point past the arc
  while (first < plan.points.size() && heading_deg(plan.points.at(first).pose) >= 0.5) ++first;
  ASSERT_LT(first + 3, plan.points.size());
  for (size_t i = first + 1; i < plan.points.size(); ++i) {
    const auto & a = plan.points.at(i - 1).pose;
    const auto & b = plan.points.at(i).pose;
    EXPECT_LE(lat(b), lat(a) + 1e-6) << "at x " << b.position.x;
    EXPECT_GE(heading_deg(b), -15.1) << "at x " << b.position.x;
    EXPECT_LE(heading_deg(b), 0.1) << "at x " << b.position.x;
    const double turn = std::abs(tf2::getYaw(b.orientation) - tf2::getYaw(a.orientation));
    EXPECT_LE(turn / autoware_utils::calc_distance2d(a, b), 0.12) << "at x " << b.position.x;  // [1/m], the arc: 0.26
  }
}

// The map's centre line has corners every 1.2 m. The way back does not drive them.
TEST_F(TestFreespacePlanner, TheCentreLinesCornersAreNotDriven)
{
  const double corners = 0.026;  // [m] 5 degrees from one 1.2 m piece to the next
  const auto plan = plan_from_spot(home_depth, 36.0, corners);
  ASSERT_GT(plan.points.size(), 2U);
  ASSERT_NEAR(lat(plan.points.back().pose), 0.0, corners);
  size_t first = 0;  // the first point past the arc
  while (first < plan.points.size() && heading_deg(plan.points.at(first).pose) >= 0.5) ++first;
  ASSERT_LT(first + 3, plan.points.size());
  for (size_t i = first + 1; i < plan.points.size(); ++i) {
    const auto & a = plan.points.at(i - 1).pose;
    const auto & b = plan.points.at(i).pose;
    // the heading written into the plan, and the way the points really go
    const double turn = std::abs(tf2::getYaw(b.orientation) - tf2::getYaw(a.orientation));
    EXPECT_LE(turn / autoware_utils::calc_distance2d(a, b), 0.12) << "at x " << b.position.x;
    const double going = std::atan2(b.position.y - a.position.y, b.position.x - a.position.x) * 180.0 / M_PI;
    EXPECT_NEAR(going, heading_deg(b), 1.0) << "at x " << b.position.x;
  }
}

// Planned again on the way back to the middle (something stood on it): on to the same end, never back to the pose
// beside the middle.
TEST_F(TestFreespacePlanner, PlannedAgainItStillEndsOnTheMiddle)
{
  const auto first = plan_from_spot();
  ASSERT_GT(first.points.size(), 2U);
  ASSERT_NEAR(lat(first.points.back().pose), 0.0, 0.02);
  const auto again = plan_from(pose_at(20.0, lane_y + 0.6, -10.0 * M_PI / 180.0));
  ASSERT_GT(again.points.size(), 2U);
  EXPECT_LT(autoware_utils::calc_distance2d(again.points.back().pose, first.points.back().pose), 0.05);
  for (const auto & p : again.points) {
    EXPECT_GT(p.longitudinal_velocity_mps, 0.0);
    EXPECT_GE(p.pose.position.x, 20.0 - 1e-6);
  }
}

// Planned again on the middle, a few centimetres off it: the end stays where it is (no new way back from there).
TEST_F(TestFreespacePlanner, PlannedAgainOnTheMiddleTheEndStays)
{
  const auto first = plan_from_spot();
  ASSERT_GT(first.points.size(), 2U);
  ASSERT_NEAR(lat(first.points.back().pose), 0.0, 0.02);
  const auto again = plan_from(pose_at(first.points.back().pose.position.x - 3.0, lane_y + 0.08, 0.0));
  ASSERT_GT(again.points.size(), 2U);
  // (a straight under 3 m is planned 0.25 m past its goal: NERO_FREESPACE_ONE_MOVE's 7th value)
  EXPECT_LT(autoware_utils::calc_distance2d(again.points.back().pose, first.points.back().pose), 0.25 + 0.05);
}

// No room: the route ends before the robot would be back on the middle. The move as it was.
TEST_F(TestFreespacePlanner, ARouteThatEndsTooSoonKeepsTheMoveAsItWas)
{
  const auto plan = plan_from_spot(home_depth, 23.0);
  ASSERT_GT(plan.points.size(), 2U);
  EXPECT_NEAR(plan.points.back().pose.position.x, spot_x + 8.0, 0.02);
  EXPECT_NEAR(lat(plan.points.back().pose), swing, 0.02);
  EXPECT_EQ(pieces(), 2U);
}

// No room: something stands on the middle where the robot would come back to it. The move as it was.
TEST_F(TestFreespacePlanner, SomethingOnTheMiddleKeepsTheMoveAsItWas)
{
  block_middle_at(27.5);
  const auto plan = plan_from_spot();
  ASSERT_GT(plan.points.size(), 2U);
  EXPECT_NEAR(plan.points.back().pose.position.x, spot_x + 8.0, 0.02);
  EXPECT_NEAR(lat(plan.points.back().pose), swing, 0.02);
  EXPECT_EQ(pieces(), 2U);
}

// A car was driving there when the move was planned and is gone a little later: the way back is added while the robot rolls out, and
// up to where it begins not a point of the plan moves.
TEST_F(TestFreespacePlanner, TheWayBackIsAddedOnceItIsFree)
{
  const auto full = plan_from_spot();
  for (const size_t index : {0U, 20U, 40U}) {
    block_middle_at(27.5);
    const auto before = plan_from_spot();
    ASSERT_EQ(pieces(), 2U);
    EXPECT_EQ(cycle_at(index).points.size(), before.points.size());  // still there
    unblock();
    const auto after = cycle_at(index);
    EXPECT_EQ(pieces(), 1U);
    EXPECT_NEAR(lat(after.points.back().pose), 0.0, 0.02);
    ASSERT_EQ(after.points.size(), full.points.size());
    for (size_t i = 0; i < after.points.size(); ++i) {
      EXPECT_LT(autoware_utils::calc_distance2d(after.points.at(i), full.points.at(i)), 1e-3) << i;
      if (heading_deg(after.points.at(i).pose) < 0.5) continue;  // past the arc
      EXPECT_LT(autoware_utils::calc_distance2d(after.points.at(i), before.points.at(i)), 1e-3) << i;
    }
  }
}

// Past the arc it is too late for it, and what stays there keeps the move as it was.
TEST_F(TestFreespacePlanner, TheWayBackIsNotAddedPastTheArc)
{
  block_middle_at(27.5);
  const auto before = plan_from_spot();
  size_t past = 0;
  while (heading_deg(before.points.at(past).pose) >= 0.5) ++past;
  unblock();
  EXPECT_EQ(cycle_at(past + 2).points.size(), before.points.size());
  EXPECT_EQ(cycle_at(0).points.size(), before.points.size());  // nor later
}

// Looked at is where the robot can be in the 4 s it needs to stop (and its length), and only on the way out of a spot.
TEST_F(TestFreespacePlanner, WhatStandsOnTheWayCountsOnceItIsNear)
{
  ASSERT_GT(plan_from_spot().points.size(), 2U);
  for (const size_t robot : {0U, 30U}) {
    EXPECT_TRUE(blocked_at(robot, 3.0)) << robot;
    EXPECT_TRUE(blocked_at(robot, 5.0)) << robot;
    EXPECT_FALSE(blocked_at(robot, 13.0)) << robot;
  }
  set_leaving(false);
  EXPECT_TRUE(blocked_at(0, 14.0));
}

// A lane far enough from the spot for the wide arc to end on its middle (the way out to the left at home): as it was.
TEST_F(TestFreespacePlanner, AMoveThatEndsOnTheMiddleAnywayIsAsItWas)
{
  const auto plan = plan_from_spot(5.0);
  ASSERT_GT(plan.points.size(), 2U);
  EXPECT_NEAR(plan.points.back().pose.position.x, spot_x + 8.0, 0.02);
  EXPECT_NEAR(lat(plan.points.back().pose), 0.0, 0.02);
  EXPECT_EQ(pieces(), 2U);
  for (const auto & p : plan.points) {
    EXPECT_LE(lat(p.pose), 0.01);
  }
}
