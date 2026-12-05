// Copyright 2020 Tier IV, Inc., Leo Drive Teknoloji A.Ş.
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

#include "scene.hpp"

#include "autoware/motion_utils/trajectory/trajectory.hpp"
#include "autoware_utils/geometry/geometry.hpp"
#include "util.hpp"

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::behavior_velocity_planner
{
using autoware::motion_utils::calcSignedArcLength;
using autoware_utils::create_point;

using geometry_msgs::msg::Point32;

SpeedBumpModule::SpeedBumpModule(
  const int64_t module_id, const int64_t lane_id,
  std::shared_ptr<const lanelet::autoware::SpeedBump> speed_bump_reg_elem,
  const PlannerParam & planner_param, const rclcpp::Logger & logger,
  const rclcpp::Clock::SharedPtr clock,
  const std::shared_ptr<autoware_utils::TimeKeeper> time_keeper,
  const std::shared_ptr<planning_factor_interface::PlanningFactorInterface>
    planning_factor_interface)
: SceneModuleInterface(module_id, logger, clock, time_keeper, planning_factor_interface),
  module_id_(module_id),
  lane_id_(lane_id),
  speed_bump_reg_elem_ptr_(std::move(speed_bump_reg_elem)),
  speed_bump_reg_elem_(*speed_bump_reg_elem_ptr_),
  planner_param_(planner_param),
  debug_data_()
{
  // Read speed bump height [m] from map
  const auto speed_bump_height =
    static_cast<float>(speed_bump_reg_elem_.speedBump().attributeOr("height", 0.5));

  // If slow_down_speed is specified on speed_bump annotation use it instead of calculating it
  if (speed_bump_reg_elem_.speedBump().hasAttribute("slow_down_speed")) {
    speed_bump_slow_down_speed_ = static_cast<float>(
      speed_bump_reg_elem_.speedBump().attribute("slow_down_speed").asDouble().get() / 3.6);
  } else {
    // point.x : height [m] -- point.y : speed [m/s]
    Point32 p1;
    Point32 p2;

    p1.x = planner_param_.speed_calculation_min_height;
    p2.x = planner_param_.speed_calculation_max_height;

    p1.y = planner_param_.speed_calculation_max_speed;
    p2.y = planner_param_.speed_calculation_min_speed;

    // Calculate the speed [m/s] for speed bump
    speed_bump_slow_down_speed_ = calcSlowDownSpeed(p1, p2, speed_bump_height);
  }

  if (planner_param_.print_debug_info) {
    std::cout << "------------------------------" << std::endl;
    std::cout << "Speed Bump ID: " << module_id_ << std::endl;
    std::cout << "Speed Bump Height [cm]: " << speed_bump_height * 100 << std::endl;
    std::cout << "Slow Down Speed [kph]: " << speed_bump_slow_down_speed_ * 3.6 << std::endl;
    std::cout << "------------------------------" << std::endl;
  }
}

namespace
{
// NERO_SPEED_BUMP_FACTOR=1 | <a m/s2>[,<t s>] (lcnosafe 2026-12-03, QUEUE BUMPFACTOR-1203; upstream main publishes none either):
// the speed_bump module publishes a SLOW_DOWN planning factor while the bump limits the robot: the bump's section (slow start ->
// slow end) is on the path, the plan speed this module lowered there was above the bump's slow_down_speed, and ego is in the
// section or close enough that it must be slowing for it now: within (v_e^2 - v_b^2) / (2 a) + v_e t of the slow start (default
// a 0.5 m/s2, t 1.0 s). Before it, 0 of 20,389 speed_bump factor messages of 29 Nov drive B carried one and every bump slow-down
// showed reason None on the dashboard (#4 17:34:01 "why", #10 17:40:37-45). The factor only reports: the path and its speeds are
// untouched. Unset = the car (no factor, as upstream).
struct NeroSpeedBumpFactorParam
{
  bool on{false};
  double a{0.5};
  double t{1.0};
};
const NeroSpeedBumpFactorParam & nero_speed_bump_factor_param()
{
  static const NeroSpeedBumpFactorParam p = [] {
    NeroSpeedBumpFactorParam q;
    const char * e = std::getenv("NERO_SPEED_BUMP_FACTOR");
    if (e == nullptr || *e == '\0') return q;
    double a = -1.0;
    double t = -1.0;
    const int n = std::sscanf(e, "%lf,%lf", &a, &t);
    if (n < 1 || a <= 0.0) return q;  // 0 / negative / unreadable = off
    q.on = true;
    if (std::string(e) != "1") q.a = a;
    if (n >= 2 && t >= 0.0) q.t = t;
    return q;
  }();
  return p;
}
bool nero_speed_bump_factor_on()
{
  return nero_speed_bump_factor_param().on;
}
}  // namespace

bool SpeedBumpModule::modifyPathVelocity(PathWithLaneId * path)
{
  if (path->points.empty()) {
    return false;
  }

  debug_data_ = DebugData();
  debug_data_.base_link2front = planner_data_->vehicle_info_.max_longitudinal_offset_m;

  const auto & ego_pos = planner_data_->current_odometry->pose.position;
  const auto & speed_bump = speed_bump_reg_elem_.speedBump();
  const auto & speed_bump_polygon = lanelet::utils::to2D(speed_bump).basicPolygon();

  const auto & ego_path = *path;
  const auto & path_polygon_intersection_status =
    getPathPolygonIntersectionStatus(ego_path, speed_bump_polygon, ego_pos, 2);

  debug_data_.path_polygon_intersection_status = path_polygon_intersection_status;

  for (const auto & p : speed_bump_reg_elem_.speedBump().basicPolygon()) {
    debug_data_.speed_bump_polygon.push_back(create_point(p.x(), p.y(), ego_pos.z));
  }

  // NERO_SPEED_BUMP_FACTOR (see nero_speed_bump_factor_param): the path's plan speeds before the bump's slow-down
  std::vector<PathPointWithLaneId> nero_before;
  if (nero_speed_bump_factor_on()) {
    nero_before = path->points;
  }
  const bool applied =
    applySlowDownSpeed(*path, speed_bump_slow_down_speed_, path_polygon_intersection_status);
  if (applied && !nero_before.empty()) {
    nero_add_planning_factor(*path, nero_before);
  }
  return applied;
}


void SpeedBumpModule::nero_add_planning_factor(
  const PathWithLaneId & path, const std::vector<PathPointWithLaneId> & before)
{
  const auto & fp = nero_speed_bump_factor_param();
  if (!fp.on || path.points.empty() || before.empty()) {
    return;
  }
  const double v_b = speed_bump_slow_down_speed_;
  const auto & ego_pose = planner_data_->current_odometry->pose;
  const double v_e = std::max(0.0, planner_data_->current_velocity->twist.linear.x);
  geometry_msgs::msg::Pose start_pose =
    debug_data_.slow_start_poses.empty() ? path.points.front().point.pose : debug_data_.slow_start_poses.back();
  geometry_msgs::msg::Pose end_pose = path.points.back().point.pose;
  if (!debug_data_.slow_end_points.empty()) {
    end_pose.position = debug_data_.slow_end_points.back();
  }
  const double to_start =
    autoware::motion_utils::calcSignedArcLength(path.points, ego_pose.position, start_pose.position);
  const double to_end = autoware::motion_utils::calcSignedArcLength(path.points, ego_pose.position, end_pose.position);
  if (to_end < 0.0) {
    return;  // ego is past the section
  }
  const double d_act = std::max(0.0, (v_e * v_e - v_b * v_b) / (2.0 * fp.a)) + v_e * fp.t;
  if (to_start > d_act) {
    return;  // not slowing for it yet
  }
  // the plan speed in the section before this module: the bump limits the robot only if it lowered it
  const double s_start = autoware::motion_utils::calcSignedArcLength(before, 0, start_pose.position);
  const double s_end = autoware::motion_utils::calcSignedArcLength(before, 0, end_pose.position);
  double v_before = 0.0;
  double s = 0.0;
  for (size_t i = 0; i < before.size(); ++i) {
    if (i > 0) {
      const auto & p0 = before.at(i - 1).point.pose.position;
      const auto & p1 = before.at(i).point.pose.position;
      s += std::hypot(p1.x - p0.x, p1.y - p0.y);
    }
    if (s >= s_start - 0.05 && s <= s_end + 0.05) {
      v_before = std::max(v_before, static_cast<double>(before.at(i).point.longitudinal_velocity_mps));
    }
  }
  if (v_before <= v_b + 0.05) {
    return;  // the plan was already at or under the bump's speed there: the bump does not limit the robot
  }
  char detail[96];
  std::snprintf(
    detail, sizeof(detail), "speed_bump %ld on lanelet %ld: %.1f km/h", static_cast<long>(module_id_),
    static_cast<long>(lane_id_), v_b * 3.6);
  planning_factor_interface_->add(
    path.points, ego_pose, start_pose, end_pose, autoware_internal_planning_msgs::msg::PlanningFactor::SLOW_DOWN,
    autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, v_b, v_b, 0.0, 0.0, detail);
}

bool SpeedBumpModule::applySlowDownSpeed(
  PathWithLaneId & output, const float speed_bump_speed,
  const PathPolygonIntersectionStatus & path_polygon_intersection_status)
{
  if (isNoRelation(path_polygon_intersection_status)) {
    return false;
  }

  // decide slow_start_point index
  size_t slow_start_point_idx{};
  // if first intersection point exists
  if (path_polygon_intersection_status.first_intersection_point) {
    // calculate & insert slow_start_point position wrt the first intersection point between
    // path and the speed bump polygon
    const auto & src_point = *path_polygon_intersection_status.first_intersection_point;
    const auto & slow_start_margin_to_base_link =
      -1 *
      (planner_data_->vehicle_info_.max_longitudinal_offset_m + planner_param_.slow_start_margin);
    auto slow_start_point_idx_candidate =
      insertPointWithOffset(src_point, slow_start_margin_to_base_link, output.points, 5e-2);
    if (slow_start_point_idx_candidate) {
      slow_start_point_idx = *slow_start_point_idx_candidate;
      debug_data_.slow_start_poses.push_back(output.points.at(slow_start_point_idx).point.pose);
    } else if (calcSignedArcLength(output.points, src_point, 0) > slow_start_margin_to_base_link) {
      // There is first intersection point but slow_start_point can not be inserted because it is
      // behind the first path point (assign virtual slow_start_point_idx)
      slow_start_point_idx = 0;
    } else {
      return false;
    }
  } else if (
    path_polygon_intersection_status.second_intersection_point ||
    path_polygon_intersection_status.is_path_inside_of_polygon) {
    // assign virtual slow_start_point_idx
    slow_start_point_idx = 0;
  }

  // decide slow_end_point index
  size_t slow_end_point_idx{};
  // if second intersection point exists
  if (path_polygon_intersection_status.second_intersection_point) {
    // calculate & insert slow_end_point position wrt the second intersection point between path
    // and the speed bump polygon
    const auto & src_point = *path_polygon_intersection_status.second_intersection_point;
    const auto & slow_end_margin_to_base_link =
      planner_data_->vehicle_info_.rear_overhang_m + planner_param_.slow_end_margin;
    auto slow_end_point_idx_candidate =
      insertPointWithOffset(src_point, slow_end_margin_to_base_link, output.points, 5e-2);
    if (slow_end_point_idx_candidate) {
      slow_end_point_idx = *slow_end_point_idx_candidate;
      debug_data_.slow_end_points.push_back(
        output.points.at(slow_end_point_idx).point.pose.position);
    } else if (
      calcSignedArcLength(output.points, src_point, output.points.size() - 1) <
      slow_end_margin_to_base_link) {
      // There is second intersection point but slow_end_point can not be inserted because it is in
      // front of the last path point (assign virtual slow_end_point_idx)
      slow_end_point_idx = output.points.size() - 1;
    } else {
      return false;
    }
  } else if (
    path_polygon_intersection_status.first_intersection_point ||
    path_polygon_intersection_status.is_path_inside_of_polygon) {
    // assign virtual slow_end_point_idx
    slow_end_point_idx = output.points.size() - 1;
  }

  // insert constant speed to path points that intersects with speed bump area
  return insertConstSpeedToPathSection(
    output.points, slow_start_point_idx, slow_end_point_idx, speed_bump_speed);
}

}  // namespace autoware::behavior_velocity_planner
