// Copyright 2026 Nero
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

// A place beside the lane and parallel to it: past it on the robot's own line, then one reverse
// into it. In a program of its own: the switches are read once per process (see CMakeLists.txt).

#include "autoware/freespace_planner/freespace_planner_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/utility/Utilities.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <functional>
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
constexpr double lane_y = 20.0;     // [m] the lane's middle, the lane runs along +x
constexpr double lane_half = 2.5;   // [m]
constexpr double stop_x = 14.0;     // [m] where the robot stands
constexpr double resolution = 0.1;  // [m]

Pose pose_at(const double x, const double y, const double yaw)
{
  Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  return p;
}
double degrees(const Pose & p)
{
  return tf2::getYaw(p.orientation) * 180.0 / M_PI;
}
}  // namespace

class TestFreespacePlanner : public ::testing::Test
{
protected:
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
    // the robot's own body and the margin it drives with
    options.parameter_overrides(
      {{"wheel_radius", 0.21},
       {"wheel_width", 0.12},
       {"wheel_base", 0.85},
       {"wheel_tread", 0.645},
       {"front_overhang", 0.4},
       {"rear_overhang", 0.35},
       {"left_overhang", 0.088},
       {"right_overhang", 0.088},
       {"vehicle_height", 0.52},
       {"max_steer_angle", 0.35},
       {"vehicle_shape_margin_m", 0.4}});
    node_ = std::make_shared<FreespacePlannerNode>(options);
    helper_ = std::make_shared<rclcpp::Node>("lidar");
    seen_pub_ = helper_->create_publisher<OccupancyGrid>("/freespace_planner/input/seen_ground", 1);
    grid_ = autoware::test_utils::makeCostMapMsg(400, 400, resolution);  // free, in the frame map
    seen_ = grid_;
    set_map();
  }

  void TearDown() override
  {
    node_ = nullptr;
    helper_ = nullptr;
    rclcpp::shutdown();
  }

  // two lanelets one after the other; `turns`: the second one belongs to a junction; `spot`: a
  // registered spot across the lane at stop_x + 3
  void set_map(const bool turns = false, const bool spot = false)
  {
    const auto point = [](const double x, const double y) {
      return lanelet::Point3d(lanelet::utils::getId(), x, y, 0.0);
    };
    std::vector<lanelet::Point3d> left, right;
    for (const double x : {0.0, 20.0, 40.0}) {
      left.push_back(point(x, lane_y + lane_half));
      right.push_back(point(x, lane_y - lane_half));
    }
    auto map = std::make_shared<lanelet::LaneletMap>();
    for (const size_t i : {0, 1}) {
      lanelet::Lanelet lane(
        100 + i, lanelet::LineString3d(lanelet::utils::getId(), {left[i], left[i + 1]}),
        lanelet::LineString3d(lanelet::utils::getId(), {right[i], right[i + 1]}));
      lane.attributes()["type"] = "lanelet";
      lane.attributes()["subtype"] = "road";
      if (i == 1 && turns) lane.attributes()["turn_direction"] = "straight";
      map->add(lane);
    }
    node_->nero_spots_.clear();
    if (spot) {
      node_->nero_spots_.push_back(
        {{stop_x + 2.0, 14.0}, {stop_x + 4.0, 14.0}, {stop_x + 4.0, 17.0}, {stop_x + 2.0, 17.0}});
    }
    node_->nero_map_ = map;
  }

  void occupy(const double x, const double y) { at(grid_, x, y) = 100; }
  void hide(const double x0, const double x1, const double y0, const double y1)
  {
    for (double x = x0; x < x1; x += resolution / 2.0) {
      for (double y = y0; y < y1; y += resolution / 2.0) at(seen_, x, y) = 100;
    }
  }
  static int8_t & at(OccupancyGrid & g, const double x, const double y)
  {
    return g.data.at(
      static_cast<size_t>(std::floor(y / resolution)) * g.info.width +
      static_cast<size_t>(std::floor(x / resolution)));
  }

  // the robot stands at `robot`, the route ends at stop_x on the lane; the way into `place`
  bool way_into(
    const Pose & place, const Pose & robot = pose_at(stop_x, lane_y, 0.0),
    const bool with_seen = true)
  {
    LaneletRoute route;
    route.header.frame_id = "map";
    route.start_pose = pose_at(2.0, lane_y, 0.0);
    route.goal_pose = pose_at(stop_x, lane_y, 0.0);
    autoware_planning_msgs::msg::LaneletSegment segment;
    segment.preferred_primitive.id = 100;
    route.segments.push_back(segment);
    node_->onRoute(std::make_shared<LaneletRoute>(route));
    node_->current_pose_.header.frame_id = "map";
    node_->current_pose_.pose = robot;
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->pose.pose = robot;
    node_->odom_ = odom;
    if (with_seen) {
      seen_.header.frame_id = "map";
      for (int i = 0; i < 5; ++i) {  // until it has arrived
        seen_.header.stamp = helper_->now();
        seen_pub_->publish(seen_);
        rclcpp::sleep_for(std::chrono::milliseconds(20));
      }
    }
    node_->updateData();
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid_);
    node_->algo_->setMap(grid_);
    way_ = autoware::freespace_planning_algorithms::PlannerWaypoints();
    why_.clear();
    blocked_ = false;
    return node_->neroPass(robot, place, way_, why_, blocked_);
  }

  size_t changes() const
  {
    size_t n = 0;
    for (size_t i = 1; i < way_.waypoints.size(); ++i)
      n += way_.waypoints[i].is_back != way_.waypoints[i - 1].is_back;
    return n;
  }
  double ahead() const
  {
    double x = -1e9;
    for (const auto & w : way_.waypoints) x = std::max(x, w.pose.pose.position.x);
    return x;
  }
  const Pose & end() const { return way_.waypoints.back().pose.pose; }
  void expect_in(const Pose & place) const
  {
    EXPECT_NEAR(end().position.x, place.position.x, 0.02);
    EXPECT_NEAR(end().position.y, place.position.y, 0.02);
    EXPECT_NEAR(degrees(end()), degrees(place), 0.5);
    EXPECT_TRUE(way_.waypoints.back().is_back);
  }
  // points as close together as those of the moves at home, no corner a wheel cannot follow (R 2.4
  // m)
  void expect_drivable() const
  {
    for (size_t i = 1; i < way_.waypoints.size(); ++i) {
      const auto & a = way_.waypoints[i - 1].pose.pose;
      const auto & b = way_.waypoints[i].pose.pose;
      const double step = autoware_utils::calc_distance2d(a, b);
      EXPECT_LT(step, 0.2) << i;
      EXPECT_LT(
        std::abs(
          autoware_utils::normalize_radian(
            tf2::getYaw(b.orientation) - tf2::getYaw(a.orientation))),
        step / 2.3 + 0.01)
        << i;
    }
  }

  std::shared_ptr<FreespacePlannerNode> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr seen_pub_;
  OccupancyGrid grid_, seen_;
  autoware::freespace_planning_algorithms::PlannerWaypoints way_;
  std::string why_;
  bool blocked_ = false;
};

TEST_F(TestFreespacePlanner, PastItThenOneReverse)
{
  for (const double side : {-2.0, -3.2, -1.2, 2.0}) {
    const auto place = pose_at(stop_x, lane_y + side, 0.0);
    ASSERT_TRUE(way_into(place)) << side << " " << why_;
    EXPECT_EQ(changes(), 1u);
    EXPECT_FALSE(way_.waypoints.front().is_back);
    EXPECT_GT(ahead(), stop_x + 1.8);  // the controllers start a move of that length
    EXPECT_LT(ahead(), stop_x + 9.0);
    expect_in(place);
    expect_drivable();
  }
}

TEST_F(TestFreespacePlanner, AlreadyPastItOnlyTheReverse)
{
  const auto place = pose_at(stop_x - 6.0, lane_y - 2.0, 0.0);
  ASSERT_TRUE(way_into(place)) << why_;
  EXPECT_EQ(changes(), 0u);
  expect_in(place);
  expect_drivable();
}

// stopped in the middle of the reverse, already turned: on into the same place
TEST_F(TestFreespacePlanner, FromTheMiddleOfTheReverse)
{
  const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
  ASSERT_TRUE(way_into(place)) << why_;
  size_t i = 0;
  while (i < way_.waypoints.size() && degrees(way_.waypoints[i].pose.pose) < 12.0) ++i;
  ASSERT_LT(i, way_.waypoints.size());
  const auto robot = way_.waypoints[i].pose.pose;
  ASSERT_TRUE(way_into(place, robot)) << why_;
  EXPECT_EQ(changes(), 0u);
  expect_in(place);
}

TEST_F(TestFreespacePlanner, NoReverseOverGroundNoLidarSaw)
{
  const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
  EXPECT_FALSE(way_into(place, pose_at(stop_x, lane_y, 0.0), false));  // no such map at all

  hide(
    stop_x + 0.6, stop_x + 0.7, lane_y - 2.1,
    lane_y - 2.0);  // one cell under its body in the place
  EXPECT_FALSE(way_into(place));
  EXPECT_TRUE(blocked_);

  seen_ = grid_;
  hide(stop_x + 8.0, stop_x + 9.0, lane_y - 0.5, lane_y + 0.5);  // ahead of where it turns back
  EXPECT_TRUE(way_into(place)) << why_;
}

// it stood there: no lidar sees the ground under the robot's own body
TEST_F(TestFreespacePlanner, TheGroundItStandsOnIsKnown)
{
  hide(stop_x - 0.35, stop_x + 1.25, lane_y - 0.41, lane_y + 0.41);
  const auto place = pose_at(stop_x - 2.0, lane_y - 1.2, 0.0);
  EXPECT_TRUE(way_into(place)) << why_;
}

TEST_F(TestFreespacePlanner, SomethingInThePlaceOrOnTheWay)
{
  const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
  occupy(stop_x + 0.5, lane_y - 2.0);
  EXPECT_FALSE(way_into(place));
  EXPECT_TRUE(blocked_);

  std::fill(grid_.data.begin(), grid_.data.end(), 0);
  for (double y = lane_y - 1.0; y < lane_y + 2.4; y += resolution)
    occupy(stop_x + 3.0, y);  // across the lane
  EXPECT_FALSE(way_into(place));
  EXPECT_TRUE(blocked_);
}

// its nose would stand in the junction (20 m) with the usual stop past the place
TEST_F(TestFreespacePlanner, NeverIntoAJunction)
{
  set_map(true);
  const auto place = pose_at(stop_x - 2.0, lane_y - 2.0, 0.0);
  ASSERT_TRUE(way_into(place)) << why_;
  EXPECT_LE(ahead() + 1.25, 20.0);
  EXPECT_FALSE(way_into(pose_at(stop_x + 1.5, lane_y - 2.0, 0.0)));
  EXPECT_FALSE(blocked_);  // nothing to wait for

  set_map(false);
  EXPECT_TRUE(way_into(pose_at(stop_x + 1.5, lane_y - 2.0, 0.0))) << why_;
}

// A place in the robot's own line is none beside it, one that points against the lane neither
TEST_F(TestFreespacePlanner, OnlyBesideItsOwnLineAndAlongTheLane)
{
  EXPECT_FALSE(way_into(pose_at(stop_x + 3.0, lane_y - 0.4, 0.0)));
  EXPECT_FALSE(way_into(pose_at(stop_x, lane_y - 2.0, M_PI)));
}

// Parking at home: the spot lies across the lane. The same plan as before this file was written.
TEST_F(TestFreespacePlanner, ASpotAcrossTheLaneAsBefore)
{
  set_map(false, true);
  const auto place = pose_at(stop_x + 3.0, 15.5, M_PI_2);
  ASSERT_TRUE(way_into(place, pose_at(stop_x, lane_y, 0.0), false)) << why_;
  EXPECT_EQ(changes(), 1u);
  EXPECT_EQ(way_.waypoints.size(), 122u);
  EXPECT_NEAR(ahead(), 19.7, 1e-3);  // the stop past it
  EXPECT_NEAR(end().position.x, 17.0, 1e-3);
  EXPECT_NEAR(end().position.y, 15.25, 1e-3);  // a quarter of a metre past the goal, as always
  EXPECT_NEAR(degrees(end()), 90.0, 0.01);
  EXPECT_NE(why_.find("arc R 2.70 m over 90 deg, 2.05 m straight into the goal"), std::string::npos)
    << why_;
}
