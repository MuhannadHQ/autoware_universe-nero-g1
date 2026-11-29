// Copyright 2021 Tier IV, Inc.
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

#include "autoware/behavior_path_start_planner_module/util.hpp"

#include "autoware/behavior_path_planner_common/utils/path_shifter/path_shifter.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/motion_utils/trajectory/path_with_lane_id.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <boost/geometry/algorithms/dispatch/distance.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <tf2/utils.h>
#include <tf2_ros/transform_listener.h>

#include <lanelet2_core/geometry/Lanelet.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner::start_planner_utils
{
PathWithLaneId getBackwardPath(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & shoulder_lanes,
  const Pose & current_pose, const Pose & backed_pose, const double velocity)
{
  const auto current_pose_arc_coords =
    lanelet::utils::getArcCoordinates(shoulder_lanes, current_pose);
  const auto backed_pose_arc_coords =
    lanelet::utils::getArcCoordinates(shoulder_lanes, backed_pose);

  const double s_start = backed_pose_arc_coords.length;
  const double s_end = current_pose_arc_coords.length;

  PathWithLaneId backward_path;
  {
    // forward center line path
    backward_path = route_handler.getCenterLinePath(shoulder_lanes, s_start, s_end, true);

    // If the returned path is empty, return an empty path
    if (backward_path.points.empty()) {
      return backward_path;
    }

    // backward center line path
    std::reverse(backward_path.points.begin(), backward_path.points.end());
    for (auto & p : backward_path.points) {
      p.point.longitudinal_velocity_mps = velocity;
    }
    backward_path.points.back().point.longitudinal_velocity_mps = 0.0;

    // lateral shift to current_pose
    const double lateral_distance_to_shoulder_center = current_pose_arc_coords.distance;
    for (size_t i = 0; i < backward_path.points.size(); ++i) {
      auto & p = backward_path.points.at(i).point.pose;
      p = autoware_utils::calc_offset_pose(p, 0, lateral_distance_to_shoulder_center, 0);
    }
  }

  return backward_path;
}

lanelet::ConstLanelets getPullOutLanes(
  const std::shared_ptr<const PlannerData> & planner_data, const double backward_length)
{
  const double & vehicle_width = planner_data->parameters.vehicle_width;
  const auto & route_handler = planner_data->route_handler;
  const auto start_pose = planner_data->route_handler->getOriginalStartPose();

  const auto current_shoulder_lane = route_handler->getPullOutStartLane(start_pose, vehicle_width);
  if (current_shoulder_lane) {
    // pull out from shoulder lane
    return route_handler->getShoulderLaneletSequence(*current_shoulder_lane, start_pose);
  }

  // pull out from road lane
  return utils::getExtendedCurrentLanes(
    planner_data, backward_length,
    /*forward_length*/ std::numeric_limits<double>::max(),
    /*forward_only_in_route*/ true);
}

std::optional<PathWithLaneId> extractCollisionCheckSection(
  const PullOutPath & path, const double collision_check_distance_from_end)
{
  PathWithLaneId full_path;
  for (const auto & partial_path : path.partial_paths) {
    full_path.points.insert(
      full_path.points.end(), partial_path.points.begin(), partial_path.points.end());
  }

  if (full_path.points.empty()) return std::nullopt;
  // Find the start index for collision check section based on the shift start pose
  const auto shift_start_idx =
    autoware::motion_utils::findNearestIndex(full_path.points, path.start_pose.position);

  // Find the end index for collision check section based on the end pose and collision check
  // distance
  const auto collision_check_end_idx = [&]() -> size_t {
    const auto end_pose_offset = autoware::motion_utils::calcLongitudinalOffsetPose(
      full_path.points, path.end_pose.position, collision_check_distance_from_end);

    return end_pose_offset
             ? autoware::motion_utils::findNearestIndex(full_path.points, end_pose_offset->position)
             : full_path.points.size() - 1;  // Use the last point if offset pose is not calculable
  }();

  // Extract the collision check section from the full path
  PathWithLaneId collision_check_section;
  if (shift_start_idx < collision_check_end_idx) {
    collision_check_section.points.assign(
      full_path.points.begin() + shift_start_idx,
      full_path.points.begin() + collision_check_end_idx + 1);
  }

  return collision_check_section;
}

const NeroOffRouteStartCfg & neroOffRouteStartCfg()
{
  static const NeroOffRouteStartCfg cfg = [] {
    NeroOffRouteStartCfg c;
    const char * e = std::getenv("NERO_BPP_OFFROUTE_START");
    if (!e || !*e || std::string(e) == "0") return c;
    c.on = true;
    std::vector<double> v;
    std::stringstream ss(e);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      try {
        v.push_back(std::stod(tok));
      } catch (...) {
        v.push_back(std::nan(""));
      }
    }
    if (v.size() >= 1 && std::isfinite(v[0]) && v[0] > 1.0 + 1e-9) c.max_m = v[0];
    if (v.size() >= 2 && std::isfinite(v[1])) c.join = v[1] > 0.5;
    if (v.size() >= 3 && std::isfinite(v[2]) && v[2] > 0.1) c.crawl = v[2];
    std::fprintf(
      stderr,
      "[NERO_BPP_OFFROUTE_START] on (start_planner): a route start off every route lanelet: %s (<= %.1f m from the lanelet, "
      "forward only, <= %.1f m/s until the body is inside the lane), else its stop path at the robot\n",
      c.join ? "planned join from the robot" : "join OFF", c.max_m, c.crawl);
    return c;
  }();
  return cfg;
}

bool neroIsOffLaneStart(const std::shared_ptr<const PlannerData> & planner_data)
{
  if (!neroOffRouteStartCfg().on || !planner_data || !planner_data->self_odometry) return false;
  const auto & route_handler = planner_data->route_handler;
  const auto & pose = planner_data->self_odometry->pose.pose;
  lanelet::ConstLanelet closest;
  if (!route_handler->getClosestLaneletWithinRoute(pose, &closest)) return false;
  if (lanelet::geometry::inside(closest, lanelet::BasicPoint2d(pose.position.x, pose.position.y))) {
    return false;
  }
  return utils::isEgoOutOfRoute(pose, closest, planner_data->prev_modified_goal, route_handler);
}


const NeroHoldBesideCfg & neroHoldBesideCfg()
{
  static const NeroHoldBesideCfg cfg = [] {
    NeroHoldBesideCfg c;
    const char * e = std::getenv("NERO_SP_HOLD_BESIDE");
    if (!e || !*e || std::string(e) == "0") return c;
    c.on = true;
    std::vector<double> v;
    std::stringstream ss(e);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      try {
        v.push_back(std::stod(tok));
      } catch (...) {
        v.push_back(std::nan(""));
      }
    }
    if (v.size() >= 2) {  // a single value ("1") = the defaults
      if (std::isfinite(v[0]) && v[0] > 0.2) c.clear_m = v[0];
      if (std::isfinite(v[1]) && v[1] > 1.0) c.max_hold_m = v[1];
      if (v.size() >= 3 && std::isfinite(v[2]) && v[2] >= 0.0) c.out_m = v[2];
    }
    std::fprintf(
      stderr,
      "[NERO_SP_HOLD_BESIDE] on: a soft-zone heading join that comes closer than %.2f m to a standing object (and 0.2 m closer "
      "than holding the offset) is replaced by hold-then-join (hold <= %.0f m, moved out <= %.2f m inside the lane); soft-zone "
      "starts use the heading join only (no GEOMETRIC, no backward start)\n",
      c.clear_m, c.max_hold_m, c.out_m);
    return c;
  }();
  return cfg;
}

double neroSoftZoneUpper()
{
  static const double upper = [] {
    const char * e = std::getenv("NERO_SP_SOFT_ZONE");
    if (!e || !*e || std::string(e) == "0") return 0.0;
    double up = 2.0;
    const std::string spec(e);
    const auto comma = spec.find(',');
    try {
      if (comma == std::string::npos) {
        const double v = std::stod(spec);
        if (v > 1.0 + 1e-9) up = v;
      } else {
        const double lo = std::stod(spec.substr(0, comma));
        const double u = std::stod(spec.substr(comma + 1));
        if (lo > 0.05 && u > lo) up = u;
      }
    } catch (...) {
    }
    return up;
  }();
  return upper;
}

}  // namespace autoware::behavior_path_planner::start_planner_utils
