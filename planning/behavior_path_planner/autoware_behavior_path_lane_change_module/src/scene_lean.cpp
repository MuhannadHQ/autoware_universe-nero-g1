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
// The lean while a lane change waits. How far to lean is decided in update_transient_data(); this
// file decides how the plan gets there: one ramp that goes on from cycle to cycle.

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/path.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <lanelet2_core/geometry/LineString.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
namespace decision = lane_change::decision;
using Beside = lane_change::SidePlan::Beside;

constexpr double at_centre = 0.01;      // [m] a lean smaller than this is none
constexpr double farthest_beside = 30.0;  // [m] what is no car is not beside the robot soon
}  // namespace

/// [m] from a point to the line on the side of the change; negative on its other side
double NormalLaneChange::beyond_line(const lanelet::BasicPoint2d & point) const
{
  double nearest = std::numeric_limits<double>::max();
  for (const auto & lane : get_target_lanes()) {
    const double distance = direction_ == Direction::LEFT
                              ? lanelet::geometry::signedDistance(lane.rightBound2d(), point)
                              : -lanelet::geometry::signedDistance(lane.leftBound2d(), point);
    if (std::abs(distance) < std::abs(nearest)) nearest = distance;
  }
  return nearest;
}

double NormalLaneChange::distance_to_own_line(const geometry_msgs::msg::Point & point) const
{
  double nearest = std::numeric_limits<double>::max();
  for (const auto & lane : get_current_lanes()) {
    const auto line = direction_ == Direction::LEFT ? lane.leftBound2d() : lane.rightBound2d();
    nearest = std::min(
      nearest, static_cast<double>(
                 lanelet::geometry::distance2d(line, lanelet::BasicPoint2d(point.x, point.y))));
  }
  return nearest;
}

std::vector<decision::SideObject> NormalLaneChange::objects_on_change_side() const
{
  std::vector<decision::SideObject> seen;
  const auto & current = get_current_lanes();
  const auto & target = get_target_lanes();
  if (current.empty() || target.empty()) return seen;
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const double ego = lanelet::utils::getArcCoordinates(target, getEgoPose()).length;
  const double ego_speed = std::max(0.0, common_data_ptr_->get_ego_speed());
  decision::RobotInLane robot;
  robot.lateral = ego_lateral();
  robot.half_width = 0.5 * vehicle.vehicle_width_m;
  robot.front = vehicle.max_longitudinal_offset_m;
  robot.rear = vehicle.rear_overhang_m;
  robot.speed = ego_speed;
  robot.to_line = distance_to_own_line(getEgoPosition());
  const auto add = [&](const ExtendedPredictedObject & object) {
    const auto is_in = [&](const auto & lane) {
      return lanelet::utils::isInLanelet(object.initial_pose, lane);
    };
    if (std::any_of(current.begin(), current.end(), is_in)) return;  // judged below
    decision::SideObject side;
    side.id = autoware_utils::to_hex_string(object.uuid);
    const double at = lanelet::utils::getArcCoordinates(target, object.initial_pose).length;
    const double half_length = 0.5 * object.shape.dimensions.x;
    side.behind = ego - vehicle.rear_overhang_m - (at + half_length);
    side.ahead = at - half_length - (ego + vehicle.max_longitudinal_offset_m);
    side.faster = std::max(0.0, object.initial_twist.linear.x) - ego_speed;
    side.beyond_line = std::numeric_limits<double>::max();
    for (const auto & corner : object.initial_polygon.outer()) {
      side.beyond_line =
        std::min(side.beyond_line, beyond_line(lanelet::BasicPoint2d(corner.x(), corner.y())));
    }
    if (!decision::is_on_change_side(side, robot)) return;
    const auto lane = std::find_if(target.begin(), target.end(), is_in);
    const bool is_beside =
      std::max(side.behind, side.ahead) <= lane_change_parameters_->lean.beside;
    // Outside the target lane (it turns, or is a lane farther out) its corners say nothing about
    // where it will pass. In the lane at an angle it turns in: it will not be over the line.
    if (lane == target.end() && !is_beside) return;
    constexpr double along_lane = 0.17;  // [rad]
    if (lane != target.end() && !is_beside && side.beyond_line < 0.0) {
      const double heading = lanelet::utils::getLaneletAngle(*lane, object.initial_pose.position);
      const double turned =
        autoware_utils::normalize_radian(tf2::getYaw(object.initial_pose.orientation) - heading);
      if (std::abs(turned) > along_lane) side.beyond_line = 0.0;
    }
    if (const auto * known = memory_->gap_decision.filter().find(side.id)) {
      side.side_speed = known->lateral_speed;
      side.slowing = std::max(0.0, -known->acceleration);
    }
    seen.push_back(side);
  };
  std::for_each(
    filtered_objects_.target_lane_trailing.begin(), filtered_objects_.target_lane_trailing.end(),
    add);
  const auto & leading = filtered_objects_.target_lane_leading;
  std::for_each(leading.moving.begin(), leading.moving.end(), add);
  std::for_each(leading.stopped.begin(), leading.stopped.end(), add);

  const auto add_from_own_lane = [&](const std::string & id, const decision::FilteredCar & car) {
    const auto is_same = [&id](const auto & side) { return side.id == id; };
    if (std::any_of(seen.begin(), seen.end(), is_same)) return;
    if (const auto side = decision::beside_in_own_lane(id, car, robot)) seen.push_back(*side);
  };
  const auto & filter = memory_->gap_decision.filter();
  for (const auto & [id, car] : filter.cars()) add_from_own_lane(id, car);
  // a bicycle or a person between the robot and the line
  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto id = autoware_utils::to_hex_string(object.object_id);
    if (filter.find(id) != nullptr) continue;
    const auto place = place_across(object);
    if (!place || std::abs(place->x) > farthest_beside) continue;
    decision::FilteredCar other;
    other.x = place->x;
    other.lateral = place->lateral;
    other.length = 2.0 * place->half_length;
    other.width = 2.0 * place->half_width;
    other.speed = place->speed;
    add_from_own_lane(id, other);
  }
  return seen;
}

bool NormalLaneChange::has_lean() const
{
  constexpr double at_centre = 0.01;  // [m] a lean smaller than this is none
  constexpr double in_view = 5.0;     // [m] a lean that has just begun is only in the plan ahead
  if (!is_recent(memory_->side_plan.last_time)) return false;
  // what is left of a change that ran is not beside the own path yet
  return !is_beside(Beside::own_path) ||
         std::max(std::abs(lean_offset(0.0)), std::abs(lean_offset(in_view))) >= at_centre;
}

bool NormalLaneChange::may_lean() const
{
  if (phase_.is_ending() || !is_due_from_here()) return false;
  // the module before drives to the other side: a lean against it would hold the robot between them
  const auto signal = prev_module_output_.turn_signal_info.turn_signal.command;
  return signal != (direction_ == Direction::LEFT ? TurnIndicatorsCommand::ENABLE_RIGHT
                                                  : TurnIndicatorsCommand::ENABLE_LEFT);
}

void NormalLaneChange::lean_while_waiting()
{
  namespace mu = autoware::motion_utils;
  path_before_lean_.clear();
  auto & path = prev_module_output_.path;
  if (path.points.size() < 2) return;
  if (direction_ != Direction::LEFT && direction_ != Direction::RIGHT) return;

  const rclcpp::Time now(planner_data_->self_odometry->header.stamp);
  if (!phase_.is_running() && memory_->running_time && *memory_->running_time == now) {
    return;  // one plan: that of the change to this side that still runs
  }
  if (!is_beside(Beside::own_path)) memory_->lean_level.reset();
  const bool is_wanted = type_ == LaneChangeModuleType::NORMAL && may_lean();
  if (!is_wanted && !has_lean()) return;

  const auto & p = lane_change_parameters_->lean;
  const double half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  LeanRequest request;
  if (is_wanted) {
    // the line at the place where the change starts at the latest
    const auto stop = mu::calcLongitudinalOffsetPoint(
      path.points, getEgoPosition(), std::max(0.0, distance_to_waiting_place()));
    const double to_line =
      distance_to_own_line(stop ? *stop : path.points.back().point.pose.position) - half_width;
    const double wanted = std::clamp(to_line - p.inside_line, 0.0, p.max_offset);
    const auto limit = decision::limit_lean(objects_on_change_side(), to_line, p);
    const auto level = memory_->lean_level.update(now.seconds(), wanted, limit, p);
    request = {level.offset, level.is_for_car, level.time_left};
    if (decision_trace_.on()) {
      auto & lean = decision_trace_.cycle().lean;
      lean.target = level.offset;
      lean.cap = std::min(limit.offset, 9.9);
      if (level.is_for_car) {
        lean.cap_object = limit.car.substr(0, 8);
        decision_trace_.event(
          "lean", "limited by the car beside", lean.cap_object, level.offset, wanted);
      }
    }
  } else {
    decision_trace_.event("lean", "given back: no change is due from here", "", lean_offset(0.0));
  }

  utils::lane_change::refine_near(path, getEgoPosition());
  path_before_lean_.reserve(path.points.size());
  for (const auto & point : path.points) path_before_lean_.push_back(point.point.pose);
  update_lean(path, request);
  // The module before may have moved the path towards the line already: the body stays inside it. A
  // way back begins farther out.
  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  const bool comes_back = memory_->side_plan.way_back.has_value();
  const double here = lean_offset(0.0);
  const auto limit = [&](const double offset, const auto & at) {
    if (comes_back) return offset;
    const double room = distance_to_own_line(at) - half_width - p.inside_line;
    return std::min(offset, std::max({0.0, room, here}));
  };
  utils::lane_change::move_sideways(
    path, getEgoPosition(), [&](const double ahead, const auto & pose) {
      return utils::lane_change::SidewaysMove{
        side * limit(lean_offset(ahead), pose.position), tf2::getYaw(pose.orientation)};
    });
}

double NormalLaneChange::distance_to_waiting_place() const
{
  // A last change that may end at an angle starts later. That is known on the way to its last place,
  // not only once the usual one is reached: or the robot would brake for that one first.
  const double later = angled_.is_on ? 0.0 : angled_.later;  // the last place has it already
  return common_data_ptr_->transient_data.dist_to_terminal_start + later -
         lane_change_parameters_->stop_before_last_place;
}

bool NormalLaneChange::comes_back_to_lean() const
{
  const auto & plan = memory_->side_plan;
  return !isAbortState() && plan.way_back && is_beside(Beside::own_path) &&
         plan.ramp.at(memory_->station).offset > plan.ramp.target();
}

double NormalLaneChange::distance_to_waiting_stop() const
{
  // A robot that stands cannot go sideways: what is left of its way back would stay as long as it
  // stands. So the stop waits for it. Before the line it may use the road up to the last place, and
  // not that place itself: on it the change would count as missed.
  const double place = distance_to_waiting_place();
  const auto & plan = memory_->side_plan;
  constexpr double after_way_back = 0.5;     // [m]
  constexpr double before_last_place = 0.5;  // [m]
  const double back = plan.ramp.end_station() - memory_->station + after_way_back;
  if (isAbortState()) return std::max(place, back);
  if (!comes_back_to_lean()) return place;
  const double last_place = place + lane_change_parameters_->stop_before_last_place;
  return std::max(place, std::min(back, last_place - before_last_place));
}

bool NormalLaneChange::goes_on_waiting() const
{
  constexpr double max_gap = 1.0;  // [s]
  const rclcpp::Time now(planner_data_->self_odometry->header.stamp);
  return memory_->last_path && memory_->last_path_time &&
         std::abs((now - *memory_->last_path_time).seconds()) < max_gap && may_lean();
}

void NormalLaneChange::update_lean(const PathWithLaneId & path, const LeanRequest & request)
{
  auto & plan = memory_->side_plan;
  auto & ramp = plan.ramp;
  const double at = memory_->station;
  if (go_on_beside(Beside::own_path, path)) {
    decision_trace_.event(
      "lean", "the ramp starts on the last plan", "", ramp.at(at).offset, request.target);
  } else if (at >= ramp.end_station()) {
    plan.way_back.reset();  // it has reached the lean
  }

  const double speed = std::abs(common_data_ptr_->get_ego_speed());
  if (plan.way_back) {
    ramp.aim(at, request.target, speed, *plan.way_back);
    if (comes_back_to_lean()) {
      constexpr double steepest = 0.4;  // [m/m]
      ramp.be_there_within(
        at, distance_to_waiting_place(), steepest, speed,
        lane_change_parameters_->cancel.firm_return);
    }
    return;
  }
  const bool is_back = request.target < ramp.at(at).offset;
  if (!is_back || !request.is_for_car) {
    ramp.aim(at, request.target, speed, lane_change_parameters_->lean_out);
    return;
  }
  auto back = lane_change_parameters_->lean_back;
  back.min_duration = request.time_left;
  ramp.aim(at, request.target, speed, back);
  // the car comes sooner than it looked: be back sooner, never later
  auto sooner = ramp;
  sooner.redraw(at, request.target, speed, back);
  constexpr double worth = 0.3;  // [s]
  if (sooner.end_station() < ramp.end_station() - worth * std::max(speed, 1.0)) ramp = sooner;
}

double NormalLaneChange::lean_offset(const double distance) const
{
  if (!is_beside(Beside::own_path)) return 0.0;
  return memory_->side_plan.ramp.at(memory_->station + distance).offset;
}
}  // namespace autoware::behavior_path_planner
