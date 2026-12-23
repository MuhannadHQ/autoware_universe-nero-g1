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

// The one sideways plan (DESIGN: SidePlan). A state says beside which path it lies, where it goes
// and how firmly; the ramp goes on from cycle to cycle and starts on the last plan when the path
// beside it is another one. Beside the own path it is the lean and the way back (scene_lean.cpp).

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/path.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace autoware::behavior_path_planner
{
namespace
{
namespace decision = lane_change::decision;
namespace mu = autoware::motion_utils;
using Beside = lane_change::SidePlan::Beside;

constexpr double max_pause = 0.5;  // [s] not drawn for longer: another plan was driven

/// [m] along the path to the next point where the plan stands
double distance_to_stop(const PathWithLaneId & path, const geometry_msgs::msg::Point & ego)
{
  constexpr double standing = 1e-3;  // [m/s]
  double ahead = mu::calcSignedArcLength(path.points, ego, size_t{0});
  auto last = path.points.front().point.pose.position;
  for (const auto & point : path.points) {
    ahead += autoware_utils::calc_distance2d(last, point.point.pose.position);
    last = point.point.pose.position;
    if (ahead >= 0.0 && std::abs(point.point.longitudinal_velocity_mps) < standing) return ahead;
  }
  return std::numeric_limits<double>::max();
}

/// Leaves out the points more than `length` [m] from the start of the path.
void end_path_at(const double length, PathWithLaneId & path)
{
  constexpr std::size_t least = 3;
  double at = 0.0;
  for (std::size_t i = 1; i < path.points.size(); ++i) {
    at += autoware_utils::calc_distance2d(path.points.at(i - 1), path.points.at(i));
    if (at <= length || i < least) continue;
    path.points.resize(i);
    return;
  }
}
}  // namespace

void NormalLaneChange::update_station()
{
  auto & memory = *memory_;
  const rclcpp::Time now(planner_data_->self_odometry->header.stamp);
  if (memory.station_time && *memory.station_time == now) return;
  if (memory.station_position) {
    memory.station += autoware_utils::calc_distance2d(*memory.station_position, getEgoPosition());
  }
  memory.station_position = getEgoPosition();
  memory.station_time = now;
}

bool NormalLaneChange::is_recent(const std::optional<rclcpp::Time> & time) const
{
  const rclcpp::Time now(planner_data_->self_odometry->header.stamp);
  return time && std::abs((now - *time).seconds()) <= max_pause;
}

bool NormalLaneChange::is_beside(const Beside beside) const
{
  return memory_->side_plan.beside == beside && is_recent(memory_->side_plan.last_time);
}

double NormalLaneChange::across(const geometry_msgs::msg::Point & point) const
{
  return across(decision::locate_in_nearest(target_ways_, {point.x, point.y}));
}

double NormalLaneChange::across(const std::optional<decision::LanePlace> & place) const
{
  if (!place) return gap_lane_width_;
  return gap_lane_width_ + (direction_ == Direction::RIGHT ? -1.0 : 1.0) * place->lateral;
}

decision::SideState NormalLaneChange::last_plan_beside(
  const Beside beside, const PathWithLaneId & path) const
{
  constexpr double slope_distance = 2.0;  // [m]
  constexpr double steepest = 0.5;
  constexpr double another_road = 5.0;  // [m] a last plan farther away
  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  const auto place = [&](const geometry_msgs::msg::Point & point) {
    return beside == Beside::lanes ? across(point)
                                   : side * mu::calcLateralOffset(path.points, point);
  };
  // Not from the ego: its own offset is the tracking error of the controller, a cycle old.
  const auto driven =
    is_recent(memory_->last_path_time) ? memory_->last_path : planner_data_->prev_output_path;
  if (driven && driven->points.size() > 1) {
    const auto here = mu::calcLongitudinalOffsetPoint(driven->points, getEgoPosition(), 0.0);
    const auto ahead =
      mu::calcLongitudinalOffsetPoint(driven->points, getEgoPosition(), slope_distance);
    if (here && ahead) {
      const double offset = place(*here);
      const double slope = (place(*ahead) - offset) / slope_distance;
      if (std::isfinite(offset) && std::isfinite(slope) && std::abs(offset) < another_road) {
        return {offset, std::clamp(slope, -steepest, steepest), 0.0};
      }
    }
  }
  return {place(getEgoPosition()), 0.0, 0.0};
}

bool NormalLaneChange::go_on_beside(const Beside beside, const PathWithLaneId & path)
{
  constexpr double max_apart = 0.1;  // [m] last plan and ramp: more means another plan was used
  auto & plan = memory_->side_plan;
  const rclcpp::Time now(planner_data_->self_odometry->header.stamp);
  const bool is_same = is_beside(beside);
  if (is_same && *plan.last_time == now) return false;
  const bool was_used = plan.used_time && plan.last_time && *plan.used_time == *plan.last_time;
  const auto last_plan = last_plan_beside(beside, path);
  const bool is_apart =
    std::abs(last_plan.offset - plan.ramp.at(memory_->station).offset) > max_apart;
  if (!is_recent(plan.last_time)) plan.way_back.reset();
  plan.beside = beside;
  plan.last_time = now;
  if (is_same && was_used && !is_apart) return false;
  plan.ramp.start(memory_->station, last_plan);
  return true;
}

void NormalLaneChange::draw_change(PathWithLaneId & path)
{
  if (path.points.size() < 2) return;
  const double speed = std::abs(common_data_ptr_->get_ego_speed());
  const auto & p = *lane_change_parameters_;
  if (phase_.state() == decision::State::look) {
    slow_down_to(p.hidden_lane_speed, path);
    decision_trace_.event("path", "walking pace: the lane is still hidden");
  }
  // So late in the change that the move cannot end before the centre it would only swing beyond it,
  // toward the car.
  const bool stays = phase_.is_staying() && ego_place_;
  if (is_beside(Beside::lanes) || (stays && side_move_end(path) < gap_lane_width_)) {
    draw_across(path, stays);
    return;
  }
  if (go_on_beside(Beside::change_path, path)) {
    decision_trace_.event(
      "path", "starts on the last plan", "", memory_->side_plan.ramp.at(memory_->station).offset);
  }
  auto & ramp = memory_->side_plan.ramp;
  ramp.aim(memory_->station, 0.0, speed, p.lean_out);
  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  utils::lane_change::refine_near(path, getEgoPosition());
  utils::lane_change::move_sideways(
    path, getEgoPosition(), [&](const double ahead, const auto & pose) {
      return utils::lane_change::SidewaysMove{
        side * ramp.at(memory_->station + ahead).offset, tf2::getYaw(pose.orientation)};
    });
}

double NormalLaneChange::side_move_end(const PathWithLaneId & path) const
{
  const auto & limits = lane_change_parameters_->lean_back;
  const double speed = std::abs(common_data_ptr_->get_ego_speed());
  if (is_beside(Beside::lanes)) {
    return memory_->side_plan.ramp.soonest_end(memory_->station, speed, limits);
  }
  return decision::end_of_move(last_plan_beside(Beside::lanes, path), speed, limits);
}

double NormalLaneChange::keeps_place(const PathWithLaneId & path) const
{
  const double half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  const double line = 0.5 * gap_lane_width_;
  if (is_body_in_target_lane()) return line + half_width;
  return way_back_closed_by_ ? side_move_end(path) : line - half_width;
}

std::optional<double> NormalLaneChange::evades_to() const
{
  if (way_back_closed_by_) return {};
  const double half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  return 0.5 * gap_lane_width_ - half_width;
}

decision::SideRamp NormalLaneChange::staying_ramp(
  const std::optional<double> place, const bool firmly, const PathWithLaneId & path) const
{
  const double at = memory_->station;
  const double speed = std::abs(common_data_ptr_->get_ego_speed());
  const auto & p = *lane_change_parameters_;
  auto ramp = memory_->side_plan.ramp;
  if (!is_beside(Beside::lanes)) ramp.start(at, last_plan_beside(Beside::lanes, path));
  const double here = ramp.at(at).offset;
  double target = place.value_or(side_move_end(path));
  // a car that has more room than before does not draw the robot after it, one that lets it in does
  if (ramp.is_aimed() && !across_.is_let_in()) target = std::min(target, ramp.target());
  target = std::min(target, std::max(gap_lane_width_, here));
  const auto & limits = firmly                               ? p.cancel.firm_return
                        : across_.is_let_in() && target > here ? p.passing_car_finish
                                                               : p.lean_back;
  ramp.aim(at, target, speed, limits);
  return ramp;
}

decision::SideRamp NormalLaneChange::finishing_ramp() const
{
  auto ramp = memory_->side_plan.ramp;
  constexpr double at_centre = 0.01;  // [m]
  if (std::abs(ramp.target() - gap_lane_width_) > at_centre) {
    ramp.redraw(
      memory_->station, gap_lane_width_, std::abs(common_data_ptr_->get_ego_speed()),
      lane_change_parameters_->passing_car_finish);
  }
  return ramp;
}

void NormalLaneChange::draw_across(PathWithLaneId & path, const bool stays)
{
  const auto & position = getEgoPosition();
  const auto & p = *lane_change_parameters_;
  const double at = memory_->station;
  const double speed = std::abs(common_data_ptr_->get_ego_speed());
  auto & ramp = memory_->side_plan.ramp;
  const bool has_started = go_on_beside(Beside::lanes, path);
  if (has_started) stop_place_.reset();
  if (stays) {
    ramp = staying_ramp(across_.place, across_.is_evading, path);
  } else {
    ramp.aim(at, gap_lane_width_, speed, p.passing_car_finish);
    // brisk, not sharp, where the next change needs the road; as steep as from a stand before a stop,
    // or the robot would stand there half finished
    const double ego = mu::calcSignedArcLength(path.points, size_t{0}, position);
    if (is_followed_by_change()) {
      ramp.be_there_within(at, last_place_for_next_on(path) - ego, 0.2, speed, p.lean_back);
    }
    ramp.be_there_within(at, distance_to_stop(path, position) - 1.0, 0.4, speed, p.lean_back);
  }
  decision_trace_.event(
    "path", stays ? "stays across the lanes" : "finishes from across the lanes",
    across_.car.substr(0, 8), across(position), ramp.target());

  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  const auto now = ramp.at(at);
  utils::lane_change::refine_near(path, position);
  utils::lane_change::move_sideways(path, position, [&](const double ahead, const auto & pose) {
    constexpr double farthest_behind = 3.0;  // [m] a straight line behind the ego
    const double lateral = ahead >= 0.0
                             ? ramp.at(at + ahead).offset
                             : now.offset + now.slope * std::max(ahead, -farthest_behind);
    const auto place = decision::locate_steadily(target_ways_, {pose.position.x, pose.position.y});
    return utils::lane_change::SidewaysMove{
      side * (lateral - across(place)), place ? place->heading : tf2::getYaw(pose.orientation)};
  });
  if (stays) {
    stop_while_staying(path);
  } else if (is_followed_by_change()) {
    const double to_finish = ramp.end_station() - at;
    if (const auto slow =
          decision::speed_to_finish_before(latest_start_of_next_on(path), to_finish, speed)) {
      slow_down_to(*slow, path);
    }
  }
}

double NormalLaneChange::latest_start_of_next_on(const PathWithLaneId & path) const
{
  return mu::calcArcLength(path.points) -
         mu::calcSignedArcLength(path.points, size_t{0}, getEgoPosition()) -
         utils::lane_change::calculation::calc_need_of_later_changes(
           common_data_ptr_, get_current_lanes());
}

void NormalLaneChange::stop_while_staying(PathWithLaneId & path)
{
  if (is_body_in_target_lane()) {
    // It drives on beside the centre of its new lane and owes no stop. A place from the way out would
    // lie right in front of it, or behind, when it leaves the lane again for a car.
    stop_place_.reset();
    return;
  }
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const double speed = std::abs(common_data_ptr_->get_ego_speed());
  const double front = vehicle.max_longitudinal_offset_m;
  const double to_lane_end = common_data_ptr_->transient_data.dist_to_terminal_end - front;
  if (across_.is_let_in()) {  // both would wait for each other
    stop_place_.reset();
  } else if (to_lane_end > 0.0 && to_lane_end < no_last_place) {
    constexpr double before_end = 1.0;  // [m]
    constexpr double spare = 3.0;       // [m] the rest of the move grows longer with the speed
    double wanted = to_lane_end - before_end;
    // Inside its own lane it stops where a waiting robot does: from there the change still fits.
    const double to_last_place = distance_to_waiting_place();
    if (!is_body_over_line() && to_last_place > 0.0) wanted = std::min(wanted, to_last_place);
    if (is_followed_by_change()) {
      const double to_next = latest_start_of_next_on(path);
      const double to_finish = finishing_ramp().end_station() - memory_->station;
      if (to_next > decision::gentle_stop_way(speed)) {
        wanted = std::min(wanted, to_next - to_finish - spare);
      }
    }
    const double ego = mu::calcSignedArcLength(path.points, size_t{0}, getEgoPosition());
    // too late for a stop there without a hard brake: it drives on at its place beside the car
    if (const auto stop = stop_place_.update({memory_->station, speed, wanted, to_lane_end})) {
      set_stop_pose(ego + *stop, path, "stays across the lanes before its own one ends");
      // Its own lane ends there and with it the plan, like that of a waiting change. Further on only
      // the target lane is drivable, and the path optimizer would pull the whole plan toward it.
      end_path_at(ego + to_lane_end + front, path);
    }
  }
  // slower than a car that keeps pace beside it, or both reach the end of the lane together
  const auto * car = memory_->gap_decision.filter().find(across_.car);
  if (car == nullptr || std::abs(car->x) > front + car->length / 2.0) return;
  constexpr double slower = 1.5;  // [m/s]
  constexpr double least = 1.0;   // [m/s]
  if (car->speed - speed < slower) slow_down_to(std::max(least, car->speed - slower), path);
}

void NormalLaneChange::note_path(const PathWithLaneId & path) const
{
  memory_->last_path = std::make_shared<const PathWithLaneId>(path);
  memory_->last_path_time = rclcpp::Time(planner_data_->self_odometry->header.stamp);
  memory_->side_plan.used_time = memory_->side_plan.last_time;
}
}  // namespace autoware::behavior_path_planner
