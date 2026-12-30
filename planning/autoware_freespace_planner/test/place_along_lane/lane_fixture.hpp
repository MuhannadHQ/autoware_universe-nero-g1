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

// A straight lane of two lanelets with the robot in it, free ground all round, all of it seen.

#ifndef PLACE_ALONG_LANE__LANE_FIXTURE_HPP_
#define PLACE_ALONG_LANE__LANE_FIXTURE_HPP_

#include "autoware/freespace_planner/ends_with_pull_in.hpp"
#include "autoware/freespace_planner/freespace_planner_node.hpp"
#include "autoware/freespace_planner/utils.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_planning_msgs/msg/planning_factor_array.hpp>
#include <std_msgs/msg/string.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/utility/Utilities.h>
#include <tf2/utils.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using autoware::freespace_planner::FreespacePlannerNode;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::Trajectory;
using geometry_msgs::msg::Pose;
using nav_msgs::msg::OccupancyGrid;

namespace lane_fixture
{
constexpr double lane_y = 20.0;     // [m] the lane's middle, the lane runs along +x
constexpr double lane_half = 2.5;   // [m]
constexpr double stop_x = 14.0;     // [m] where the robot stands
constexpr double resolution = 0.1;  // [m]

inline Pose pose_at(const double x, const double y, const double yaw)
{
  Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  return p;
}
inline double degrees(const Pose & p)
{
  return tf2::getYaw(p.orientation) * 180.0 / M_PI;
}
}  // namespace lane_fixture
using lane_fixture::degrees;
using lane_fixture::lane_half;
using lane_fixture::lane_y;
using lane_fixture::pose_at;
using lane_fixture::resolution;
using lane_fixture::stop_x;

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
    odom_pub_ =
      helper_->create_publisher<nav_msgs::msg::Odometry>("/freespace_planner/input/odometry", 10);
    scenario_pub_ = helper_->create_publisher<autoware_internal_planning_msgs::msg::Scenario>(
      "/freespace_planner/input/scenario", 1);
    grid_pub_ = helper_->create_publisher<OccupancyGrid>("/freespace_planner/input/occupancy_grid", 1);
    plan_sub_ = helper_->create_subscription<Trajectory>(
      "/freespace_planner/output/trajectory", rclcpp::QoS{1}.transient_local(), [this](const Trajectory & t) {
        plan_ = t;
        ++plans_;
      });
    completed_sub_ = helper_->create_subscription<std_msgs::msg::String>(
      "/freespace_planner/output/completed", rclcpp::QoS{1}.transient_local(),
      [this](const std_msgs::msg::String & s) { completed_ = s.data; });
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
  // registered spot across the lane at stop_x + 3; `bend`: [deg] the lane turns that far to the left
  // 1 m after the stop
  void set_map(
    const bool turns = false, const bool spot = false, const bool lot = false,
    const double bend = 0.0)
  {
    const auto point = [](const double x, const double y) {
      return lanelet::Point3d(lanelet::utils::getId(), x, y, 0.0);
    };
    std::vector<lanelet::Point3d> left, right;
    const double turn_x = stop_x + 1.0;
    for (const double x : {0.0, turn_x, 20.0, 40.0}) {
      const double y = lane_y + std::max(0.0, x - turn_x) * std::tan(bend * M_PI / 180.0);
      left.push_back(point(x, y + lane_half));
      right.push_back(point(x, y - lane_half));
    }
    auto map = std::make_shared<lanelet::LaneletMap>();
    const auto bound = [](const std::vector<lanelet::Point3d> & side, const size_t i) {
      using Points = std::vector<lanelet::Point3d>;
      return lanelet::LineString3d(
        lanelet::utils::getId(),
        i == 0 ? Points(side.begin(), side.begin() + 3) : Points(side.begin() + 2, side.end()));
    };
    for (const size_t i : {0, 1}) {
      lanelet::Lanelet lane(100 + i, bound(left, i), bound(right, i));
      lane.attributes()["type"] = "lanelet";
      lane.attributes()["subtype"] = "road";
      if (i == 1 && turns) lane.attributes()["turn_direction"] = "straight";
      map->add(lane);
    }
    if (lot) {
      lanelet::Polygon3d area(
        lanelet::utils::getId(),
        {point(stop_x - 10.0, lane_y - 6.0), point(stop_x + 10.0, lane_y - 6.0),
         point(stop_x + 10.0, lane_y + 2.5), point(stop_x - 10.0, lane_y + 2.5)});
      area.attributes()["type"] = "parking_lot";
      map->add(area);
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

  // one cycle of the node while lane driving still drives: the robot is there, the map says `seen_`
  void cycle_on_the_way_in(const Pose & robot, const double speed)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "map";
    odom.pose.pose = robot;
    odom.twist.twist.linear.x = speed;
    seen_.header.frame_id = "map";
    odom.header.stamp = seen_.header.stamp = helper_->now();
    odom_pub_->publish(odom);
    seen_pub_->publish(seen_);
    rclcpp::sleep_for(std::chrono::milliseconds(20));  // until it has arrived
    node_->onTimer();
  }

  // the robot stands at `robot`, the route ends at stop_x on the lane
  void arrive(const Pose & robot = pose_at(stop_x, lane_y, 0.0), const bool with_seen = true)
  {
    new_route();
    stands(robot, with_seen);
  }
  void new_route(const Pose & goal = pose_at(stop_x, lane_y, 0.0))
  {
    LaneletRoute route;
    route.uuid.uuid[0] = ++routes_;
    route.header.frame_id = "map";
    route.start_pose = pose_at(2.0, lane_y, 0.0);
    route.goal_pose = goal;
    autoware_planning_msgs::msg::LaneletSegment segment;
    segment.preferred_primitive.id = 100;
    route.segments.push_back(segment);
    node_->onRoute(std::make_shared<LaneletRoute>(route));
  }
  // the same stop, but the route begins in a registered spot at home, across a street of its own 14 m beside the
  // customer's: the planner drives out of the spot first, to a pose on that street
  // next_door: [m] the customer lives on the street at home instead, that far along it
  void new_route_from_home(const std::optional<double> next_door = std::nullopt)
  {
    const auto id = [] { return lanelet::utils::getId(); };
    const auto point = [&](const double x, const double y) { return lanelet::Point3d(id(), x, y, 0.0); };
    lanelet::Lanelet street(
      200, lanelet::LineString3d(id(), {point(0.0, street_y + lane_half), point(14.0, street_y + lane_half)}),
      lanelet::LineString3d(id(), {point(0.0, street_y - lane_half), point(14.0, street_y - lane_half)}));
    street.attributes()["type"] = "lanelet";
    street.attributes()["subtype"] = "road";
    node_->nero_map_->add(street);
    lanelet::Polygon3d lot(
      id(), {point(spot_x - 3.0, spot_y - 2.0), point(spot_x + 3.0, spot_y - 2.0), point(spot_x + 3.0, spot_y + 1.5),
             point(spot_x - 3.0, spot_y + 1.5)});
    lot.attributes()["type"] = "parking_lot";
    node_->nero_map_->add(lot);
    lanelet::LineString3d spot(id(), {point(spot_x, spot_y - 1.25), point(spot_x, spot_y + 1.25)});
    spot.attributes()["type"] = "parking_space";
    spot.attributes()["width"] = "2.0";
    spot.attributes()["nero_spot"] = "home";
    node_->nero_map_->add(spot);

    LaneletRoute route;
    route.uuid.uuid[0] = ++routes_;
    route.header.frame_id = "map";
    route.start_pose = pose_at(spot_x, spot_y, M_PI_2);
    route.goal_pose = next_door ? pose_at(spot_x + *next_door, street_y, 0.0) : pose_at(stop_x, lane_y, 0.0);
    for (const auto lane : {200, 100}) {
      if (next_door && lane == 100) break;
      autoware_planning_msgs::msg::LaneletSegment segment;
      segment.preferred_primitive.id = lane;
      route.segments.push_back(segment);
    }
    node_->onRoute(std::make_shared<LaneletRoute>(route));
  }
  static constexpr double street_y = lane_y - 14.0, spot_x = 4.0, spot_y = street_y - 2.75;
  bool on_the_way_out() const { return node_->nero_exit_active_; }
  // the scenario selector's order: Parking, and which move of this route it is
  autoware_internal_planning_msgs::msg::Scenario parking(const bool pulling_in) const
  {
    namespace parking_task = autoware::freespace_planner::parking_task;
    using autoware_internal_planning_msgs::msg::Scenario;
    Scenario s;
    s.current_scenario = Scenario::PARKING;
    s.activating_scenarios = {
      Scenario::PARKING, pulling_in ? parking_task::pull_in(*node_->route_) : parking_task::spot(*node_->route_)};
    return s;
  }
  void selector_says(const bool pulling_in)
  {
    node_->scenario_ = std::make_shared<autoware_internal_planning_msgs::msg::Scenario>(parking(pulling_in));
    const auto order = autoware::freespace_planner::parking_task::ordered(*node_->scenario_);
    if (order != node_->task_) node_->beginTask(order);
  }
  // one cycle of the node in Parking with whatever the selector says; what it publishes then
  void cycle_with(const autoware_internal_planning_msgs::msg::Scenario & scenario, const Pose & robot)
  {
    grid_.header.frame_id = seen_.header.frame_id = "map";
    seen_.header.stamp = helper_->now();
    grid_pub_->publish(grid_);
    seen_pub_->publish(seen_);
    scenario_pub_->publish(scenario);
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "map";
    odom.pose.pose = robot;
    odom.header.stamp = helper_->now();
    odom_pub_->publish(odom);
    rclcpp::sleep_for(std::chrono::milliseconds(30));  // until it has arrived
    plans_ = 0;
    node_->onTimer();
    rclcpp::sleep_for(std::chrono::milliseconds(30));
    rclcpp::spin_some(helper_);
  }
  bool said_a_plan() const { return plans_ > 0; }
  const Trajectory & said() const { return plan_; }  // what it published last
  // the end of the move ahead, where the reverse begins
  const Pose & turning_point() const { return node_->trajectory_.points.at(node_->reversing_indices_.front()).pose; }
  double fastest_planned_in_reverse() const  // [m/s] in the plan it keeps, not in what it publishes
  {
    double v = 0.0;
    for (const auto & p : node_->trajectory_.points) v = std::max(v, -static_cast<double>(p.longitudinal_velocity_mps));
    return v;
  }
  void clear() { std::fill(grid_.data.begin(), grid_.data.end(), 0); }
  // as the car's own settings have it (th_obstacle_time_sec; the package's file says 1 s)
  void stops_at_once() { node_->node_param_.th_obstacle_time_sec = 0.0; }
  // [m] from the body of the robot there to the edge of the nearest thing on the map, looked up in every cell
  double room_at(const Pose & robot) const
  {
    const auto & v = node_->vehicle_shape_;
    const double yaw = tf2::getYaw(robot.orientation);
    double nearest = std::numeric_limits<double>::max();
    for (size_t k = 0; k < grid_.data.size(); ++k) {
      if (grid_.data[k] < 100) continue;
      const double dx = (static_cast<double>(k % grid_.info.width) + 0.5) * resolution - robot.position.x;
      const double dy = (static_cast<double>(k / grid_.info.width) + 0.5) * resolution - robot.position.y;
      const double u = std::cos(yaw) * dx + std::sin(yaw) * dy;
      const double w = std::abs(-std::sin(yaw) * dx + std::cos(yaw) * dy) - v.width / 2.0;
      nearest = std::min(
        nearest, std::hypot(std::max({0.0, -v.base2back - u, u - (v.length - v.base2back)}), std::max(0.0, w)));
    }
    return std::max(0.0, nearest - resolution / 2.0);
  }
  bool said_to_move() const
  {
    return std::any_of(plan_.points.begin(), plan_.points.end(), [](const auto & p) {
      return std::abs(p.longitudinal_velocity_mps) > 0.01;
    });
  }
  double age_of_the_plan() const { return (helper_->now() - rclcpp::Time(plan_.header.stamp)).seconds(); }  // [s]
  Pose first_point() const { return plan_.points.front().pose; }
  const std::string & completed() const { return completed_; }  // the task it says it has completed
  void take_the_lanes() { lanes_ = node_->nero_map_; node_->nero_map_ = nullptr; node_->nero_goal_lane_.reset(); }
  // a map that has no lane where the route ends
  void lanes_elsewhere()
  {
    const auto id = [] { return lanelet::utils::getId(); };
    const auto line = [&](const double y) {
      return lanelet::LineString3d(id(), {lanelet::Point3d(id(), 500.0, y, 0.0), lanelet::Point3d(id(), 540.0, y, 0.0)});
    };
    lanelet::Lanelet lane(300, line(502.5), line(497.5));
    lane.attributes()["type"] = "lanelet";
    lane.attributes()["subtype"] = "road";
    auto map = std::make_shared<lanelet::LaneletMap>();
    map->add(lane);
    node_->nero_map_ = map;
    node_->nero_goal_lane_.reset();
  }
  void forget_the_ground() { node_->ground_seen_.clear(); }
  void in_the_middle_of_a_look() { node_->nero_pull_in_.next = 37; node_->nero_pull_in_.since = 1.0; }
  void give_the_lanes() { node_->nero_map_ = lanes_; node_->nero_goal_lane_.reset(); }
  // one cycle of the node in Parking; `completed`: the parking move before it was done
  void cycle_in_parking(const bool pulling_in, const bool completed = false)
  {
    node_->is_completed_ = completed;
    grid_.header.frame_id = "map";
    grid_pub_->publish(grid_);
    scenario_pub_->publish(parking(pulling_in));
    rclcpp::sleep_for(std::chrono::milliseconds(50));  // until it has arrived
    node_->onTimer();
  }
  void stands(const Pose & robot, const bool with_seen = true, const bool pulling_in = true)
  {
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
    selector_says(pulling_in);
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid_);
    node_->algo_->setMap(grid_);
  }

  // the way into `place` from there
  bool way_into(
    const Pose & place, const Pose & robot = pose_at(stop_x, lane_y, 0.0),
    const bool with_seen = true)
  {
    arrive(robot, with_seen);
    return way_from_there(place, robot);
  }
  bool way_from_there(const Pose & place, const Pose & robot)
  {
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

  // pulling in at the end of the route
  // one cycle of a look for a way at the time t: how long it took [s]
  double cycle(const double t)
  {
    const auto begun = std::chrono::steady_clock::now();
    node_->neroPullIn(node_->current_pose_.pose, t);
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count();
  }
  bool looking() const { return node_->nero_pull_in_.next > 0; }  // it goes on in the next cycle
  size_t asked() const { return node_->nero_pull_in_.next; }      // so many places so far
  Pose place() const { return node_->trajectory_.points.back().pose; }
  // one look for a way at the time t; blocked_since: the robot has a plan and something is on it
  bool look(const double t, const double blocked_since = -1.0)
  {
    node_->nero_blocked_since_ = blocked_since;
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid_);
    node_->algo_->setMap(grid_);
    do cycle(t);
    while (looking());
    return node_->trajectory_.points.size() > 1 && !node_->is_completed_;
  }
  // is there room for this way on the map as it is now: to choose it, and by the margin it is watched with
  bool room_to_choose(const std::vector<Pose> & way, const bool from_here)
  {
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid_);
    node_->algo_->setMap(grid_);
    return node_->neroRoomToChoose(way, from_here);
  }
  bool free_for_the_watch(const std::vector<Pose> & way)
  {
    geometry_msgs::msg::PoseArray all;
    all.poses = way;
    node_->algo_->setMap(grid_);
    return !node_->algo_->hasObstacleOnTrajectory(all);
  }
  const Pose & where_it_stands() const { return node_->current_pose_.pose; }
  // one thing, a single cell, so far before the bumper of the robot there
  void put_before_the_bumper(const Pose & robot, const double gap)
  {
    const double front = node_->vehicle_shape_.length - node_->vehicle_shape_.base2back;
    const auto thing = autoware_utils::calc_offset_pose(robot, front + gap, 0.0, 0.0);
    occupy(thing.position.x, thing.position.y);
  }
  // what the watch over the plan says with the map as it is now, from the plan's beginning to its end
  bool something_on_the_way()
  {
    node_->occupancy_grid_ = std::make_shared<OccupancyGrid>(grid_);
    node_->partial_trajectory_ = node_->trajectory_;
    node_->node_param_.th_obstacle_time_sec = -1.0;  // it is asked once
    return node_->checkCurrentTrajectoryCollision();
  }
  // it stands at the begin of its plan, the first move of it (to the change of direction) is about to start: does it wait for somebody?
  bool waits_for_somebody()
  {
    auto standing = std::make_shared<nav_msgs::msg::Odometry>();
    standing->pose.pose = node_->trajectory_.points.front().pose;
    node_->odom_buffer_ = {standing};
    node_->current_pose_.pose = standing->pose.pose;
    node_->target_index_ = node_->reversing_indices_.empty() ? node_->trajectory_.points.size() - 1 : node_->reversing_indices_.front();
    node_->partial_trajectory_ = autoware::freespace_planner::utils::get_partial_trajectory(
      node_->trajectory_, 0, node_->target_index_, node_->get_clock());
    auto objects = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>(*node_->nero_objects_);
    objects->header.frame_id = node_->partial_trajectory_.header.frame_id;
    node_->nero_objects_ = objects;
    node_->nero_holding_ = false;
    return node_->neroPredictedHold();
  }
  void put(const autoware_perception_msgs::msg::PredictedObject & o, const bool drove)
  {
    auto all = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
    all->objects.push_back(o);
    node_->nero_objects_ = all;
    node_->nero_car_moved_at_.clear();
    if (drove) node_->nero_car_moved_at_[o.object_id.uuid] = 0.0;
  }
  // how far beside and ahead of the stop the plan's place lies
  double right() const { return lane_y - node_->trajectory_.points.back().pose.position.y; }
  double along() const { return node_->trajectory_.points.back().pose.position.x - stop_x; }
  double furthest_ahead() const
  {
    double x = -1e9;
    for (const auto & p : node_->trajectory_.points) x = std::max(x, p.pose.position.x);
    return x;
  }
  // where it stands on its way while it backs in, every 5 cm (the plan has a point every 10)
  std::vector<Pose> reverse() const
  {
    std::vector<Pose> poses;
    const auto & points = node_->trajectory_.points;
    for (size_t i = 0; i < points.size(); ++i) {
      if (points[i].longitudinal_velocity_mps >= 0.0) continue;
      if (!poses.empty()) poses.push_back(autoware_utils::calc_interpolated_pose(poses.back(), points[i].pose, 0.5, false));
      poses.push_back(points[i].pose);
    }
    return poses;
  }
  // [m] from its body to the edge of the nearest thing on the map, anywhere on its plan
  double room_on_its_way() const
  {
    double nearest = std::numeric_limits<double>::max();
    for (const auto & p : node_->trajectory_.points) nearest = std::min(nearest, room_at(p.pose));
    return nearest;
  }
  bool stays() const { return node_->is_completed_; }
  bool changed() const { return node_->nero_pull_in_.changed; }
  autoware::freespace_planner::pull_in::Refused refused() const { return node_->nero_pull_in_.refused; }
  size_t gear_changes() const { return node_->reversing_indices_.size(); }
  void stand_at_turned(const double at_least_deg)
  {
    for (const auto & p : node_->trajectory_.points) {
      if (p.longitudinal_velocity_mps < 0.0 && degrees(p.pose) >= at_least_deg) {
        node_->current_pose_.pose = p.pose;
        return;
      }
    }
    FAIL() << "never turned that far";
  }
  void fill_beside(const double x0, const double x1)
  {
    for (double x = x0; x < x1; x += resolution) occupy(x, lane_y - 1.5);
  }
  std::string reason(const double t)
  {
    std::string detail;
    const auto sub =
      helper_->create_subscription<autoware_internal_planning_msgs::msg::PlanningFactorArray>(
        "/planning/planning_factors/pull_in", 1,
        [&](const autoware_internal_planning_msgs::msg::PlanningFactorArray & m) {
          if (!m.factors.empty()) detail = m.factors.front().detail;
        });
    for (int i = 0; i < 20 && detail.empty(); ++i) {
      node_->neroPublishPullIn(t);
      rclcpp::sleep_for(std::chrono::milliseconds(20));
      rclcpp::spin_some(helper_);
    }
    return detail;
  }
  bool pulls_in() { return node_->neroPullsIn(); }
  // over the topic, as the node gets it
  void the_map_again()
  {
    autoware_map_msgs::msg::LaneletMapBin bin;
    lanelet::utils::conversion::toBinMsg(node_->nero_map_, &bin);
    const auto pub = helper_->create_publisher<autoware_map_msgs::msg::LaneletMapBin>(
      "/map/vector_map", rclcpp::QoS{1}.transient_local());
    pub->publish(bin);
    const auto had = node_->nero_map_;
    for (int i = 0; i < 100 && node_->nero_map_ == had; ++i) {
      rclcpp::spin_some(node_);
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_NE(node_->nero_map_, had);
  }
  void plan_as_the_car_does() { node_->planTrajectory(); }
  void stand_at(const Pose & pose) { node_->current_pose_.pose = pose; }
  void register_spot_at_the_stop()
  {
    const auto id = [] { return lanelet::utils::getId(); };
    lanelet::LineString3d spot(
      id(), {lanelet::Point3d(id(), stop_x - 1.0, lane_y, 0.0),
             lanelet::Point3d(id(), stop_x + 1.0, lane_y, 0.0)});
    spot.attributes()["type"] = "parking_space";
    spot.attributes()["width"] = "1.2";
    spot.attributes()["nero_spot"] = "test";
    node_->nero_map_->add(spot);
  }

  std::shared_ptr<FreespacePlannerNode> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr seen_pub_, grid_pub_;
  rclcpp::Subscription<Trajectory>::SharedPtr plan_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr completed_sub_;
  Trajectory plan_;        // what the node published last
  size_t plans_ = 0;       // ... so many times in this cycle
  std::string completed_;
  lanelet::LaneletMapPtr lanes_;
  rclcpp::Publisher<autoware_internal_planning_msgs::msg::Scenario>::SharedPtr scenario_pub_;
  OccupancyGrid grid_, seen_;
  autoware::freespace_planning_algorithms::PlannerWaypoints way_;
  std::string why_;
  bool blocked_ = false;
  uint8_t routes_ = 0;
};

#endif  // PLACE_ALONG_LANE__LANE_FIXTURE_HPP_
