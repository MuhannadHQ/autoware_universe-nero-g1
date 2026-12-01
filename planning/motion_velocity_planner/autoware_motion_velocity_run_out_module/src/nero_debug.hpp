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

// NERO port only (not in upstream): text log of what the module saw and decided, switched on with
// the environment variable NERO_MV_RUN_OUT_DEBUG (read once in RunOutModule::init()).
// Nothing in this file changes the planning result: it only reads the data of the cycle.

#ifndef NERO_DEBUG_HPP_
#define NERO_DEBUG_HPP_

#include "objects_filtering.hpp"
#include "parameters.hpp"
#include "types.hpp"

#include <autoware/interpolation/linear_interpolation.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware/motion_velocity_planner_common/planner_data.hpp>
#include <autoware/universe_utils/math/normalization.hpp>
#include <rclcpp/logging.hpp>

#include <autoware_planning_msgs/msg/trajectory_point.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace autoware::motion_velocity_planner::run_out::nero_debug
{
/// @brief debug level from the environment: unset, empty or "0" = silent, 1 = one line per object
/// with a target label, 2 = also one line per object ignored for its label
inline int read_level_from_env()
{
  const char * env = std::getenv("NERO_MV_RUN_OUT_DEBUG");
  if (!env || env[0] == '\0') {
    return 0;
  }
  return std::max(0, std::atoi(env));
}

inline const char * to_str(const CollisionType type)
{
  switch (type) {
    case pass_first_no_collision:
      return "pass_first_no_collision";
    case ignored_collision:
      return "ignored_collision";
    case collision:
      return "collision";
    case no_collision:
    default:
      return "no_collision";
  }
}

inline const char * to_str(const DecisionType type)
{
  switch (type) {
    case stop:
      return "stop";
    case slowdown:
      return "slowdown";
    case nothing:
    default:
      return "nothing";
  }
}

inline std::string fmt(const char * format, const double value)
{
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), format, value);
  return buffer;
}

struct Counts
{
  size_t stop = 0;
  size_t slowdown = 0;
  size_t nothing = 0;
};

/// @brief "decision=<type> v_ins=<m/s> d_ins=<m> [d_ins_to=<m>] why="..."" for the given object
inline std::string decision_str(
  const std::string & uuid, const ObjectDecisionsTracker & tracker,
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & trajectory,
  const geometry_msgs::msg::Point & ego_position, Counts & counts)
{
  const auto it = tracker.history_per_object.find(uuid);
  if (it == tracker.history_per_object.end() || it->second.decisions.empty()) {
    ++counts.nothing;
    return "decision=nothing v_ins=- d_ins=-";
  }
  const auto & d = it->second.decisions.back();
  std::string s = std::string("decision=") + to_str(d.type);
  if (d.type == stop) {
    ++counts.stop;
    if (d.stop_point && trajectory.size() > 1) {
      s += " v_ins=0.00 d_ins=" +
           fmt("%.2f", motion_utils::calcSignedArcLength(trajectory, ego_position, *d.stop_point));
    } else {
      s += " v_ins=- d_ins=-";  // stop decided but no stop point could be placed this cycle
    }
  } else if (d.type == slowdown) {
    ++counts.slowdown;
    if (d.slowdown_interval && trajectory.size() > 1) {
      s += " v_ins=" + fmt("%.2f", d.slowdown_interval->velocity) + " d_ins=" +
           fmt(
             "%.2f",
             motion_utils::calcSignedArcLength(trajectory, ego_position, d.slowdown_interval->from)) +
           " d_ins_to=" +
           fmt(
             "%.2f",
             motion_utils::calcSignedArcLength(trajectory, ego_position, d.slowdown_interval->to));
    } else {
      s += " v_ins=- d_ins=-";
    }
  } else {
    ++counts.nothing;
    s += " v_ins=- d_ins=-";
  }
  if (!d.explanation.empty()) {
    s += " why=\"" + d.explanation + "\"";
  }
  return s;
}

/// @brief "obj=<8 hex> cls=<label> v=<m/s> vx=<m/s> yaw_rel_deg=<deg>" for the given object
inline std::string object_str(
  const Object & object,
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & trajectory)
{
  const auto & kinematics = object.object->predicted_object.kinematics;
  const auto & twist = kinematics.initial_twist_with_covariance.twist.linear;
  const auto & pose = kinematics.initial_pose_with_covariance.pose;
  std::string s = "obj=" + object.uuid.substr(0, 8) + " cls=" +
                  Parameters::label_to_string(object.label) + " v=" +
                  fmt("%.2f", std::hypot(twist.x, twist.y)) + " vx=" + fmt("%.2f", twist.x);
  if (!trajectory.empty()) {
    const auto nearest_idx = motion_utils::findNearestIndex(trajectory, pose.position);
    const auto yaw_rel = universe_utils::normalizeRadian(
      tf2::getYaw(pose.orientation) - tf2::getYaw(trajectory[nearest_idx].pose.orientation));
    s += " yaw_rel_deg=" + fmt("%.1f", yaw_rel * 180.0 / M_PI);
  } else {
    s += " yaw_rel_deg=-";
  }
  return s;
}

/// @brief log one line per object and one line for the cycle
inline void log_cycle(
  const rclcpp::Logger & logger, const int level, const size_t n_objects,
  const std::vector<Object> & filtered_objects, const std::vector<SkippedObject> & skipped_objects,
  const ObjectDecisionsTracker & tracker, const RunOutResult & result,
  const TrajectoryCornerFootprint & ego_footprint,
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & trajectory,
  const PlannerData & planner_data, const std::optional<double> & unfeasible_stop_deceleration,
  const Parameters & params)
{
  const auto & ego_position = planner_data.current_odometry.pose.pose.position;
  const auto & arrives_first = params.ignore_collision_conditions.if_ego_arrives_first;
  Counts counts;
  std::unordered_set<std::string> logged_uuids;

  // objects used for collision detection
  for (const auto & object : filtered_objects) {
    logged_uuids.insert(object.uuid);
    std::string s = object_str(object, trajectory);
    s += " ignored=no";
    if (object.ignore_but_preserve_predicted_paths) {
      s += "(in_ignore_polygon_paths_preserved)";
    }
    s += " n_paths=" + std::to_string(object.predicted_path_footprints.size());
    s += " n_coll=" + std::to_string(object.collisions.size());
    s += " time_margin=" + fmt("%.2f", params.collision_time_margin);
    s += " coll=[";
    for (auto i = 0UL; i < object.collisions.size(); ++i) {
      const auto & c = object.collisions[i];
      if (i > 0UL) {
        s += " | ";
      }
      s += to_str(c.type);
      s += " ego=" + fmt("%.2f", c.ego_time_interval.from) + ".." +
           fmt("%.2f", c.ego_time_interval.to);
      s += " obj=" + fmt("%.2f", c.object_time_interval.from) + ".." +
           fmt("%.2f", c.object_time_interval.to);
      if (c.type == collision) {
        s += " t_coll=" + fmt("%.2f", c.ego_collision_time);
      }
      if (c.nero_path_idx >= 0) {
        s += " p=" + std::to_string(c.nero_path_idx);
      }
      if (!c.nero_note.empty()) {
        s += " nero=\"" + c.nero_note + "\"";
      }
      s += " s=" + fmt("%.2f", c.ego_time_interval.first_intersection.arc_length);
      s += " yaw_diff_deg=" +
           fmt("%.1f", c.ego_time_interval.first_intersection.yaw_diff * 180.0 / M_PI);
      // same margin as calculate_collision() uses for the "ego arrives first" condition
      if (
        arrives_first.enable && !arrives_first.margin.ego_enter_times.empty() &&
        arrives_first.margin.ego_enter_times.size() == arrives_first.margin.time_margins.size()) {
        const auto clamped_ego_enter_time = std::clamp(
          c.ego_time_interval.from, arrives_first.margin.ego_enter_times.front(),
          arrives_first.margin.ego_enter_times.back());
        s += " pass_margin=" + fmt(
                                 "%.2f", interpolation::lerp(
                                           arrives_first.margin.ego_enter_times,
                                           arrives_first.margin.time_margins,
                                           clamped_ego_enter_time));
      }
    }
    s += "] " + decision_str(object.uuid, tracker, trajectory, ego_position, counts);
    RCLCPP_INFO(logger, "[NERO_MVRO] %s", s.c_str());
  }

  // objects left out by the filtering
  size_t n_label = 0;
  size_t n_behind = 0;
  size_t n_stopped = 0;
  size_t n_map_polygon = 0;
  size_t n_on_ego_traj = 0;
  size_t n_no_path = 0;
  for (const auto & skipped : skipped_objects) {
    const auto & object = skipped.object;
    const char * reason = "unknown";
    switch (skipped.reason) {
      case SkipReason::label:
        ++n_label;
        reason = "label";
        break;
      case SkipReason::behind_ego:
        ++n_behind;
        reason = "behind_ego";
        break;
      case SkipReason::stopped:
        ++n_stopped;
        reason = "stopped";
        break;
      case SkipReason::ignore_polygon: {
        // the ignore polygons are the map polygons and (ignore.if_on_ego_trajectory) the ego
        // trajectory footprint: tell which one it was
        const auto on_ego_trajectory =
          params.object_parameters_per_label[object.label].ignore_if_on_ego_trajectory &&
          (!ego_footprint.front_polygons_rtree.is_geometry_disjoint_from_rtree_polygons(
             object.current_footprint, ego_footprint.front_polygons) ||
           !ego_footprint.rear_polygons_rtree.is_geometry_disjoint_from_rtree_polygons(
             object.current_footprint, ego_footprint.rear_polygons));
        if (on_ego_trajectory) {
          ++n_on_ego_traj;
          reason = "on_ego_trajectory";
        } else {
          ++n_map_polygon;
          reason = "map_polygon";
        }
        break;
      }
      case SkipReason::no_predicted_path:
        ++n_no_path;
        reason = "no_predicted_path";
        break;
      case SkipReason::none:
      default:
        break;
    }
    const auto has_history = tracker.history_per_object.count(object.uuid) > 0UL;
    if (skipped.reason == SkipReason::label && level < 2 && !has_history) {
      continue;  // counted in the cycle line only
    }
    logged_uuids.insert(object.uuid);
    Counts unused;  // an ignored object only counts in "decisions" if its history is still alive
    const auto s =
      object_str(object, trajectory) + " ignored=" + reason + " " +
      decision_str(object.uuid, tracker, trajectory, ego_position, has_history ? counts : unused);
    RCLCPP_INFO(logger, "[NERO_MVRO] %s", s.c_str());
  }

  // objects that are no longer received but whose decision history is still alive
  for (const auto & [uuid, history] : tracker.history_per_object) {
    if (logged_uuids.count(uuid) > 0UL) {
      continue;
    }
    const auto s = "obj=" + uuid.substr(0, 8) + " cls=- v=- vx=- yaw_rel_deg=- ignored=gone " +
                   decision_str(uuid, tracker, trajectory, ego_position, counts);
    RCLCPP_INFO(logger, "[NERO_MVRO] %s", s.c_str());
  }

  const std::string unfeasible_decel =
    unfeasible_stop_deceleration ? fmt("%.2f", *unfeasible_stop_deceleration) : "-";
  const auto traj_duration =
    trajectory.empty() ? 0.0 : rclcpp::Duration(trajectory.back().time_from_start).seconds();
  RCLCPP_INFO(
    logger,
    "[NERO_MVRO] cycle: n_objects=%zu decisions=stop:%zu,slowdown:%zu,nothing:%zu n_checked=%zu "
    "ignored=label:%zu,behind_ego:%zu,stopped:%zu,map_polygon:%zu,on_ego_trajectory:%zu,"
    "no_predicted_path:%zu stops=%zu slowdowns=%zu ego_v=%.2f traj_pts=%zu traj_T=%.2f "
    "stop_time_limit=%.2f unfeasible_decel=%s",
    n_objects, counts.stop, counts.slowdown, counts.nothing, filtered_objects.size(), n_label,
    n_behind, n_stopped, n_map_polygon, n_on_ego_traj, n_no_path,
    result.velocity_planning_result.stop_points.size(),
    result.velocity_planning_result.slowdown_intervals.size(),
    planner_data.current_odometry.twist.twist.linear.x, trajectory.size(), traj_duration,
    params.ignore_collision_conditions.if_ego_arrives_first_and_cannot_stop
      .calculated_stop_time_limit,
    unfeasible_decel.c_str());
}
}  // namespace autoware::motion_velocity_planner::run_out::nero_debug

#endif  // NERO_DEBUG_HPP_
