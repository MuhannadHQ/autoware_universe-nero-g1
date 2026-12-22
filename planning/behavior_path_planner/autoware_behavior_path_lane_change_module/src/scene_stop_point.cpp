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
// Where a change that waits, or has another one to follow, stops at the latest.

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace autoware::behavior_path_planner
{
namespace calculation = utils::lane_change::calculation;
using utils::path_safety_checker::calcRssDistance;

void NormalLaneChange::insert_stop_point(
  const lanelet::ConstLanelets & lanelets, PathWithLaneId & path, const bool is_waiting_approval)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (lanelets.empty()) {
    return;
  }

  const auto & route_handler = getRouteHandler();

  if (route_handler->getNumLaneToPreferredLane(lanelets.back()) == 0) {
    return;
  }

  const auto & current_lanes = get_current_lanes();
  const auto is_current_lane = lanelets.front().id() == current_lanes.front().id() &&
                               lanelets.back().id() == current_lanes.back().id();

  // if input is not current lane, we can just insert the points at terminal.
  if (!is_current_lane) {
    if (common_data_ptr_->transient_data.next_dist_buffer.min < calculation::eps) {
      return;
    }
    const auto path_length = motion_utils::calcArcLength(path.points);
    const auto lane_end = path_length - common_data_ptr_->bpp_param_ptr->base_link2front;
    // This change ends first: a robot that stops half way across can neither finish it nor begin
    // the next one.
    constexpr double after_end = 1.0;  // [m]
    const double stop = std::max(last_place_for_next_on(path), end_of_change_on(path) + after_end);
    set_stop_pose(
      comfortable_stop(std::min(stop, lane_end), path, lane_end), path, "next lc terminal");
    return;
  }

  insert_stop_point_on_current_lanes(path, is_waiting_approval);
}

void NormalLaneChange::insert_stop_point_on_current_lanes(
  PathWithLaneId & path, const bool is_waiting_approval)
{
  const auto & path_front_pose = path.points.front().point.pose;
  const auto & ego_pose = common_data_ptr_->get_ego_pose();
  const auto dist_from_path_front =
    motion_utils::calcSignedArcLength(path.points, path_front_pose.position, ego_pose.position);

  const auto & transient_data = common_data_ptr_->transient_data;
  const auto & lanes_ptr = common_data_ptr_->lanes_ptr;
  const auto & lc_param_ptr = common_data_ptr_->lc_param_ptr;
  const auto & bpp_param_ptr = common_data_ptr_->bpp_param_ptr;

  const auto target_lane_start = std::invoke([&]() -> std::optional<double> {
    if (lanes_ptr->target_neighbor.empty()) return {};
    const auto & front_lane = lanes_ptr->target_neighbor.front();
    if (front_lane.centerline2d().size() < 2) return {};
    const auto target_front =
      utils::to_geom_msg_pose(front_lane.centerline2d().front(), front_lane);
    return motion_utils::calcSignedArcLength(
      common_data_ptr_->current_lanes_path.points, path_front_pose.position, target_front.position);
  });

  const auto usual_stop = std::invoke([&]() -> double {
    const auto dist_to_waiting_place = dist_from_path_front + distance_to_waiting_place();
    const auto & curr_lanes_poly = common_data_ptr_->lanes_polygon_ptr->current;
    if (isAbortState()) {
      // not before it is back: it would stand across the line
      constexpr double after_way_back = 0.5;  // [m]
      const double way_back = memory_->side_plan.ramp.end_station() - memory_->station;
      return std::max(dist_to_waiting_place, dist_from_path_front + way_back + after_way_back);
    }
    if (!utils::isEgoWithinOriginalLane(curr_lanes_poly, getEgoPose(), *bpp_param_ptr)) {
      return dist_to_waiting_place;
    }

    if (
      terminal_lane_change_path_ && is_waiting_approval &&
      lc_param_ptr->terminal_path.stop_at_boundary) {
      return calculation::calc_dist_to_last_fit_width(common_data_ptr_, path);
    }

    const auto dist_to_last_fit_width = calculation::calc_dist_to_last_fit_width(
      lanes_ptr->current, path.points.front().point.pose, *bpp_param_ptr);

    return std::min(dist_to_waiting_place, dist_to_last_fit_width);
  });

  const auto terminal_stop_reason = status_.is_valid_path ? "no safe path" : "no valid path";
  const double lane_end =
    dist_from_path_front + transient_data.dist_to_terminal_end - bpp_param_ptr->base_link2front;
  const auto dist_to_terminal_stop = std::invoke([&]() -> double {
    // with a way straight on it waits rolling: only the end of its lane is a stop
    constexpr double before_end = 1.0;  // [m]
    constexpr double farthest = 1.0e6;  // [m] there is no end
    if (has_way_on() && std::abs(transient_data.dist_to_terminal_end) < farthest) {
      return lane_end - before_end;
    }
    // Not before the target lane begins: no change starts from there.
    constexpr double beside_target = 1.0;  // [m]
    const double last_start = dist_from_path_front + transient_data.dist_to_terminal_start;
    const double first_place = target_lane_start ? *target_lane_start + beside_target : usual_stop;
    const double stop = first_place <= last_start ? std::max(usual_stop, first_place) : usual_stop;
    return keep_stop(stop, path, lane_end);
  });
  if (
    filtered_objects_.current_lane.empty() || !target_lane_start ||
    !lane_change_parameters_->enable_stopped_vehicle_buffer) {
    set_stop_pose(dist_to_terminal_stop, path, terminal_stop_reason);
    return;
  }

  const auto dist_to_target_lane_start = *target_lane_start;
  const auto arc_length_to_current_obj = utils::lane_change::get_min_dist_to_current_lanes_obj(
    common_data_ptr_, filtered_objects_, dist_to_target_lane_start, path);

  // margin with leading vehicle
  // consider rss distance when the LC need to avoid obstacles
  const auto rss_dist = calcRssDistance(
    0.0, lc_param_ptr->trajectory.min_lane_changing_velocity,
    lc_param_ptr->safety.rss_params_for_parked);

  const auto stop_margin = transient_data.lane_changing_length.min +
                           lc_param_ptr->backward_length_buffer_for_blocking_object + rss_dist +
                           bpp_param_ptr->base_link2front;
  const auto stop_arc_length_behind_obj = arc_length_to_current_obj - stop_margin;
  // the room to pull out behind a car, not a stop for the car: that is the obstacle stop's
  constexpr double behind_object = 2.0;  // [m]
  const double farthest_stop =
    std::min(lane_end, arc_length_to_current_obj - bpp_param_ptr->base_link2front - behind_object);

  if (stop_arc_length_behind_obj < dist_to_target_lane_start) {
    set_stop_pose(
      comfortable_stop(dist_to_target_lane_start, path, farthest_stop), path,
      "maintain distance to front object");
    return;
  }

  if (stop_arc_length_behind_obj > dist_to_terminal_stop) {
    set_stop_pose(dist_to_terminal_stop, path, terminal_stop_reason);
    return;
  }

  //  If the target lane in the lane change section is blocked by a stationary obstacle, there
  //  is no reason for stopping with a lane change margin. Instead, stop right behind the
  //  obstacle.
  //  ----------------------------------------------------------
  //                            [obj]>
  //  ----------------------------------------------------------
  //    [ego]>          | <--- stop margin --->  [obj]>
  //  ----------------------------------------------------------
  const auto has_blocking_target_lane_obj = utils::lane_change::has_blocking_target_object(
    filtered_objects_.target_lane_leading, stop_arc_length_behind_obj, path);

  if (has_blocking_target_lane_obj || stop_arc_length_behind_obj <= 0.0) {
    set_stop_pose(dist_to_terminal_stop, path, terminal_stop_reason);
    return;
  }

  set_stop_pose(
    comfortable_stop(stop_arc_length_behind_obj, path, farthest_stop), path,
    "maintain distance to front object");
}

double NormalLaneChange::end_of_change_on(const PathWithLaneId & path) const
{
  if (is_beside(lane_change::SidePlan::Beside::lanes)) {
    // The robot follows the drawn move with a lag: its heading settles after the move has ended, and
    // only while it rolls. A change that still runs never ends behind it.
    return motion_utils::calcSignedArcLength(path.points, size_t{0}, getEgoPosition()) +
           std::max(0.0, finishing_ramp().end_station() - memory_->station);
  }
  return motion_utils::calcSignedArcLength(
    path.points, size_t{0}, status_.lane_change_path.info.shift_line.end.position);
}

double NormalLaneChange::last_place_for_next_on(const PathWithLaneId & path) const
{
  return motion_utils::calcArcLength(path.points) -
         common_data_ptr_->transient_data.next_dist_buffer.min;
}

double NormalLaneChange::comfortable_stop(
  const double stop, const PathWithLaneId & path, const double farthest) const
{
  constexpr double most_behind = 10.0;  // [m] a stop farther behind is of no change here
  const double ego = motion_utils::calcSignedArcLength(path.points, size_t{0}, getEgoPosition());
  const double speed = std::max(0.0, getEgoVelocity());
  if (!std::isfinite(stop) || stop < ego - most_behind) return stop;
  const double nearest = ego + lane_change::decision::gentle_stop_way(speed);
  return std::max(stop, std::min(nearest, farthest));
}

double NormalLaneChange::keep_stop(
  const double stop, const PathWithLaneId & path, const double lane_end)
{
  if (!std::isfinite(stop)) return stop;
  const double ego = motion_utils::calcSignedArcLength(path.points, size_t{0}, getEgoPosition());
  const double speed = std::max(0.0, getEgoVelocity());
  const auto & data = common_data_ptr_->transient_data;
  // the last change before the lane ends: rather brake firmly than stand where it cannot start
  const bool is_last_change = !isAbortState() && data.next_dist_buffer.min < calculation::eps;
  const double latest_start =
    data.dist_to_terminal_start - borrowed_length_ + latest_start_after_last_place();
  const double latest = is_last_change ? latest_start : lane_end - ego;
  if (const auto place = stop_place_.update({memory_->station, speed, stop - ego, latest})) {
    return ego + *place;
  }
  return comfortable_stop(stop, path, lane_end);
}

void NormalLaneChange::set_stop_pose(
  const double arc_length_to_stop_pose, PathWithLaneId & path, const std::string & reason)
{
  const auto stop_point = utils::insertStopPoint(arc_length_to_stop_pose, path);
  // A place beyond the end of the path is not on it, and comes back as an empty point: the origin
  // of the map, tens of kilometres away, ahead of the robot or behind it.
  if (stop_point == PathPointWithLaneId{}) return;
  lane_change_stop_pose_ = PoseWithDetailOpt(PoseWithDetail(stop_point.point.pose, reason));
}
}  // namespace autoware::behavior_path_planner
