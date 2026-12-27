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

#include <autoware_perception_msgs/msg/predicted_objects.hpp>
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
constexpr double beside_x = spot_x + 8.0;  // [m] the pose beside the middle, where the way out used to end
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
  void block_middle_at(const double x) { block_at(x, lane_y); }
  void block_at(const double x, const double y)
  {
    const auto ix = static_cast<size_t>(std::round(x / costmap_.info.resolution));
    const auto iy = static_cast<size_t>(std::round(y / costmap_.info.resolution));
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
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(costmap_);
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

  // where the plan's swing out of the spot ends
  size_t swing_end() const { return node_->nero_exit_swing_end_; }
  // [m] how far ahead of the plan's point `index` the robot reaches, as the hold sees it (with half its margin)
  double front_at(const size_t index) const
  {
    const double margin = node_->node_param_.vehicle_shape_margin_m / 2.0;
    const double front = node_->vehicle_shape_.length - node_->vehicle_shape_.base2back + margin;
    const double side = node_->vehicle_shape_.width / 2.0 + margin;
    const auto & pose = node_->trajectory_.points.at(index).pose;
    return std::max(
      autoware_utils::calc_offset_pose(pose, front, side, 0.0).position.x,
      autoware_utils::calc_offset_pose(pose, front, -side, 0.0).position.x);
  }
  // a car on the lane's middle driving along it at `speed`, its tail (as the hold counts it, 0.3 m behind its body) at x: does the
  // robot, standing at the plan's point `robot`, wait for it?
  bool holds_for_car_with_tail_at(const double x, const double speed, const size_t robot = 0)
  {
    cycle_at(robot);
    constexpr double length = 4.6;  // [m]
    const auto where = pose_at(x + length / 2.0 + 0.3, lane_y, 0.0);
    autoware_perception_msgs::msg::PredictedObject car;
    car.kinematics.initial_pose_with_covariance.pose = where;
    car.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
    car.classification.resize(1);
    car.classification.front().label = autoware_perception_msgs::msg::ObjectClassification::CAR;
    car.classification.front().probability = 0.8;
    car.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    car.shape.dimensions.x = length;
    car.shape.dimensions.y = 1.85;
    car.shape.dimensions.z = 1.5;
    car.kinematics.predicted_paths.resize(1);
    auto & path = car.kinematics.predicted_paths.front();
    path.confidence = 1.0;
    path.time_step = rclcpp::Duration::from_seconds(0.5);
    for (double t = 0.0; t <= 8.0; t += 0.5) {
      path.path.push_back(autoware_utils::calc_offset_pose(where, speed * t, 0.0, 0.0));
    }
    auto objects = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
    objects->header.frame_id = "map";
    objects->objects.push_back(car);
    node_->nero_objects_ = objects;
    node_->nero_holding_ = false;
    return node_->neroPredictedHold();
  }

  // the plan's pieces: each is driven to a stop before the next
  size_t pieces() const { return node_->reversing_indices_.size() + 1; }
  // the piece the robot is on: the first one until go_on_to_next_piece()
  size_t piece_begin() const { return node_->prev_target_index_; }
  size_t piece_end() const { return node_->target_index_; }
  bool searched() const { return !node_->nero_one_move_plan_; }
  void go_on_to_next_piece()
  {
    node_->prev_target_index_ = node_->target_index_;
    node_->target_index_ = autoware::freespace_planner::utils::get_next_target_index(
      node_->trajectory_.points.size(), node_->reversing_indices_, node_->target_index_);
  }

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
    const size_t swing = swing_end();
    const auto after = cycle_at(index);
    EXPECT_EQ(pieces(), 1U);
    EXPECT_EQ(swing_end(), swing);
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

// The swing out of the spot is the move up to where it is split from its straight along the lane. Where the way back onto the middle does
// not fit, it is the first piece, driven to a stop; where it does and the way out is one piece, the swing ends at the same place.
TEST_F(TestFreespacePlanner, TheSwingOutEndsWhereTheFirstPieceDid)
{
  block_middle_at(27.5);
  const auto in_two = plan_from_spot();
  ASSERT_EQ(pieces(), 2U);
  const size_t end = swing_end();
  EXPECT_EQ(end, piece_end() + 1);  // its last point is part of it
  ASSERT_LT(end, in_two.points.size());
  EXPECT_NEAR(heading_deg(in_two.points.at(end - 1).pose), 0.0, 0.01);  // along the lane

  unblock();
  const auto in_one = plan_from_spot();
  ASSERT_EQ(pieces(), 1U);
  EXPECT_EQ(swing_end(), end);
  EXPECT_LT(autoware_utils::calc_distance2d(in_one.points.at(end - 1), in_two.points.at(end - 1)), 0.01);  // [m] the way back bends off
}

// Standing in the spot, a car that has driven past is waited for until it has left the swing out of it, to its last point: just as long
// as when the swing was a piece of its own (with the second car behind it seen late, the reviewer's program had 20 contacts in 2400 runs
// when the robot started 0.7 s earlier, 2 with the start as it was). Off the swing it is let go: along the lane the time rule holds.
TEST_F(TestFreespacePlanner, ACarThatHasDrivenPastIsWaitedForUntilItHasLeftTheSwing)
{
  block_middle_at(27.5);
  ASSERT_GT(plan_from_spot().points.size(), 2U);
  ASSERT_EQ(pieces(), 2U);
  const double front = front_at(piece_end());
  for (const bool one_piece : {false, true}) {
    if (one_piece) {
      unblock();
      ASSERT_GT(plan_from_spot().points.size(), 2U);
      ASSERT_EQ(pieces(), 1U);
    }
    EXPECT_TRUE(holds_for_car_with_tail_at(front - 0.02, 7.8)) << one_piece;
    EXPECT_FALSE(holds_for_car_with_tail_at(front + 0.02, 7.8)) << one_piece;
  }
}

// Past the swing, on the straight that is a piece of its own: nothing of that piece is the swing (its points are counted from its own
// beginning), and a car that has driven past does not keep the robot standing in the lane.
TEST_F(TestFreespacePlanner, OnTheStraightAfterTheSwingACarThatHasDrivenPastIsLetGo)
{
  block_middle_at(27.5);
  const auto plan = plan_from_spot();
  ASSERT_EQ(pieces(), 2U);
  const size_t robot = piece_end() + 3;
  go_on_to_next_piece();
  EXPECT_FALSE(holds_for_car_with_tail_at(front_at(plan.points.size() - 1) - 0.3, 7.8, robot));
}

// Something stands on the one move's arc after the way back was planned: a searched way out, from the spot or planned again on the arc
// (the robot's middle has long left the spot there). It goes on along the lane to the new end; the swing is its part up to the pose
// beside the middle, where every way out used to end.
TEST_F(TestFreespacePlanner, ASearchedWayOutIsASwingUpToThePoseBesideTheMiddle)
{
  struct Case { size_t from; double x, y; };  // the robot's place on the one move, and where something stands
  for (const auto & [from, x, y] : {Case{0, 15.0, 21.5}, Case{25, 15.5, 23.0}}) {
    unblock();
    const auto one_move = plan_from_spot();
    ASSERT_EQ(pieces(), 1U);
    block_at(x, y);
    const auto plan = plan_from(one_move.points.at(from).pose);
    ASSERT_GT(plan.points.size(), 5U) << from;
    ASSERT_TRUE(searched()) << from;
    ASSERT_GT(plan.points.back().pose.position.x, beside_x + 5.0) << from;
    size_t last = 0;  // the last point up to the pose beside the middle
    for (size_t i = 0; i < plan.points.size(); ++i) {
      if (plan.points.at(i).pose.position.x <= beside_x) last = i;
    }
    while (piece_end() <= last) go_on_to_next_piece();
    ASSERT_LT(piece_begin(), last) << from;
    EXPECT_TRUE(holds_for_car_with_tail_at(front_at(last) - 0.1, 7.8, piece_begin())) << from;
    EXPECT_FALSE(holds_for_car_with_tail_at(front_at(last) + 0.1, 7.8, piece_begin())) << from;
  }
}

// Planned again from the lane: a car that drives on ahead is waited for up to the pose beside the middle, as before. Past it nothing is a
// swing, however the new move turns: the car does not keep the robot standing in the lane.
TEST_F(TestFreespacePlanner, PlannedAgainFromTheLaneTheSwingEndsBesideTheMiddle)
{
  ASSERT_GT(plan_from_spot().points.size(), 2U);
  for (const double heading : {0.0, -10.0}) {
    const double yaw = heading * M_PI / 180.0;
    auto plan = plan_from(pose_at(beside_x - 3.0, lane_y + 0.9, yaw));
    ASSERT_GT(plan.points.size(), 2U) << heading;
    const double front = front_at(0) + 3.0;  // of the robot when it stands beside the middle
    EXPECT_TRUE(holds_for_car_with_tail_at(front - 0.5, 7.8)) << heading;
    EXPECT_FALSE(holds_for_car_with_tail_at(front + 0.5, 7.8)) << heading;

    plan = plan_from(pose_at(beside_x + 0.5, lane_y + 0.6, yaw));
    ASSERT_GT(plan.points.size(), 2U) << heading;
    EXPECT_FALSE(holds_for_car_with_tail_at(front_at(0) + 3.0, 7.8)) << heading;
  }
}
