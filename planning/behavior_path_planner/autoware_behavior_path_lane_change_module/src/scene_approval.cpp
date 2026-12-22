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
// May the waiting change start? The gap decision answers for the cars that drive; here stands what
// else has to be true, and the search for a path.

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <boost/geometry/algorithms/disjoint.hpp>
#include <boost/geometry/algorithms/distance.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
namespace decision = lane_change::decision;
using utils::path_safety_checker::ExtendedPredictedObject;

constexpr double max_pause = 0.5;  // [s] not asked for longer: another wait

template <class StandingCar>
void note_nearest(
  const std::vector<const ExtendedPredictedObject *> & cars, const autoware_utils::Polygon2d & body,
  StandingCar & nearest)
{
  for (const auto * car : cars) {
    const double room = boost::geometry::distance(body, car->initial_polygon);
    if (room < nearest.room) {
      nearest = {autoware_utils::to_hex_string(car->uuid).substr(0, 8), room};
    }
  }
}
}  // namespace

void NormalLaneChange::updateLaneChangeStatus()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const double now = rclcpp::Time(common_data_ptr_->self_odometry_ptr->header.stamp).seconds();
  if (path_search_.asked && std::abs(now - *path_search_.asked) > max_pause) path_search_ = {};
  const bool is_first = !path_search_.asked;
  path_search_.asked = now;

  const auto gap = decide_gap(decision::Phase::waiting);
  // While a car holds the change its path is only looked at now and then: the search is what costs.
  constexpr int most_skipped = 2;
  const bool is_held = !gap.go && gap.reason != decision::Reason::counting;
  if (is_held && !is_first && path_search_.skipped < most_skipped) {
    ++path_search_.skipped;
  } else {
    path_search_.skipped = 0;
    const auto [is_valid, is_safe] = getSafePath(status_.lane_change_path);
    status_.is_valid_path = is_valid;
    if (!is_safe) path_search_.safe_since.reset();
    if (is_safe && !path_search_.safe_since) path_search_.safe_since = now;
    if (!is_valid) {
      const auto why = why_no_path();
      decision_trace_.event("hold", why.rule, why.object, why.value, why.limit);
    }
  }

  constexpr double tolerance = 0.05;  // [s] of a cycle
  const double safe_for = path_search_.safe_since ? now - *path_search_.safe_since : -1.0;
  const double safe_time = lane_change_parameters_->gap_decision.safe_time;
  status_.is_safe = gap.go && safe_for >= safe_time - tolerance && !is_held_by_place();
  if (status_.is_safe && gap.is_gradual) {
    decision_trace_.event(
      "go", "gradually: the lane stays hidden", rear_view_->hidden_by.substr(0, 8),
      rear_view_->length, needed_view_);
  }
  if (decision_trace_.on()) {
    auto & cycle = decision_trace_.cycle();
    cycle.raw_safe = path_search_.safe_since ? 1 : 0;
    cycle.path_safe_for = safe_for;
    cycle.safe = status_.is_safe ? 1 : 0;
  }
  status_.lane_change_path.path.header = getRouteHeader();
}

lane_change::trace::Reason NormalLaneChange::why_no_path() const
{
  namespace calculation = utils::lane_change::calculation;
  using lane_change::trace::Reason;
  if (!common_data_ptr_->is_lanes_available()) return Reason{"no path: the lanes are not known"};
  const auto & data = common_data_ptr_->transient_data;
  const auto & lanes = *common_data_ptr_->lanes_ptr;
  const double to_target =
    calculation::calc_ego_dist_to_lanes_start(common_data_ptr_, lanes.current, lanes.target);
  const double prepare = lane_change_parameters_->trajectory.max_prepare_duration *
                         std::max(
                           common_data_ptr_->get_ego_speed(),
                           lane_change_parameters_->trajectory.min_lane_changing_velocity);
  if (to_target > prepare) {
    return Reason{"no path: the target lane begins farther ahead", "", to_target, prepare};
  }
  const double stretch = calculation::calc_window_of_changes(common_data_ptr_, lanes.current);
  if (stretch < data.lane_changing_length.min) {
    return Reason{
      "no path: the target lane is beside for too short a stretch", "", stretch,
      data.lane_changing_length.min};
  }
  const auto & events = decision_trace_.cycle().events;
  const auto last = std::find_if(events.rbegin(), events.rend(), [](const auto & event) {
    return event.what == "candidate";
  });
  if (last != events.rend()) return Reason{"no path: " + last->why, last->object};
  return Reason{
    "no path: no shape fits before the lane ends", "", data.dist_to_terminal_end,
    data.lane_changing_length.min};
}

bool NormalLaneChange::is_held_by_place()
{
  const rclcpp::Time now(planner_data_->self_odometry->header.stamp);
  if (memory_->running_time && *memory_->running_time == now) {
    decision_trace_.event("hold", "the change before it still runs");
    return true;
  }
  // the lamp and the lean stay on through a junction, the crossing waits for its end
  if (is_near_regulatory_element()) {
    decision_trace_.event("hold", "a junction, crosswalk or traffic light is close");
    return true;
  }
  if (const auto car = parked_car_on_way_back()) {
    decision_trace_.event(
      "hold", "a way back would end on a parked car [m]", car->id, car->room,
      lane_change_parameters_->parked_car_margin);
    path_search_.safe_since.reset();
    return true;
  }
  return false;
}

std::vector<const ExtendedPredictedObject *> NormalLaneChange::standing_cars_in_own_lanes(
  const double max_speed) const
{
  constexpr double farthest = 80.0;  // [m]
  const auto & own_lanes = common_data_ptr_->lanes_polygon_ptr->current;
  std::vector<const ExtendedPredictedObject *> standing;
  for (const auto * objects : {&filtered_objects_.current_lane, &filtered_objects_.others}) {
    for (const auto & object : *objects) {
      const double half_length = 0.5 * object.shape.dimensions.x;
      if (object.dist_from_ego + half_length < -2.0) continue;
      if (object.dist_from_ego - half_length > farthest) continue;
      const auto & speed = object.initial_twist.linear;
      if (std::hypot(speed.x, speed.y) > max_speed) continue;
      if (boost::geometry::disjoint(object.initial_polygon, own_lanes)) continue;
      standing.push_back(&object);
    }
  }
  return standing;
}

std::optional<NormalLaneChange::StandingCar> NormalLaneChange::standing_car_beside_path(
  const LaneChangePath & change) const
{
  // Nobody else looks at a standing car in the robot's own lane against this path: static avoidance
  // may be passing it at this moment, and an approved change drives its own path.
  const auto & points = change.path.points;
  constexpr double creeping = 1.0;  // [m/s] the avoidance module may be stopping for it
  const auto cars = standing_cars_in_own_lanes(creeping);
  if (points.size() < 2 || cars.empty()) return {};
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const auto & end = change.info.lane_changing_end.position;
  StandingCar nearest{"", std::numeric_limits<double>::max()};
  const auto first = autoware::motion_utils::findNearestIndex(points, getEgoPosition());
  for (auto i = first; i < points.size(); ++i) {
    const auto & pose = points.at(i).point.pose;
    note_nearest(cars, utils::lane_change::get_ego_footprint(pose, vehicle), nearest);
    if (autoware_utils::calc_distance2d(pose.position, end) < 1.0) break;
  }
  if (nearest.room >= lane_change_parameters_->standing_car_margin) return {};
  return nearest;
}

std::optional<NormalLaneChange::StandingCar> NormalLaneChange::parked_car_on_way_back() const
{
  // A change that is taken back returns to the path of the module before. Slower than this it stops
  // in front of the car instead.
  constexpr double min_speed = 2.0;         // [m/s]
  constexpr double max_parked_speed = 1.0;  // [m/s]
  constexpr double farthest = 80.0;         // [m]
  constexpr double step = 0.5;              // [m]
  const double speed = getEgoVelocity();
  const auto & points = prev_module_output_.path.points;
  if (type_ != LaneChangeModuleType::NORMAL || speed < min_speed || points.size() < 2) return {};
  const auto & p = *lane_change_parameters_;
  auto cars = standing_cars_in_own_lanes(max_parked_speed);
  cars.erase(
    std::remove_if(
      cars.begin(), cars.end(),
      [&](const auto * car) {
        return !utils::lane_change::isParkedObject(
          prev_module_output_.path, *common_data_ptr_->route_handler_ptr, *car,
          p.delay.min_road_shoulder_width, p.delay.th_parked_vehicle_shift_ratio, max_parked_speed);
      }),
    cars.end());
  if (cars.empty()) return {};

  namespace mu = autoware::motion_utils;
  const auto & change = status_.lane_change_path;
  const double to_end = mu::calcSignedArcLength(
    change.path.points, getEgoPosition(), change.info.lane_changing_end.position);
  const double way_back = std::max(p.trajectory.min_lane_changing_velocity, speed) *
                          (p.cancel.delta_time + p.cancel.duration);
  const double length = std::min(std::max(0.0, to_end) + way_back, farthest);

  const bool has_lean = path_before_lean_.size() == points.size();
  const auto pose_at = [&](const std::size_t i) {
    return has_lean ? path_before_lean_.at(i) : points.at(i).point.pose;
  };
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  StandingCar nearest{"", std::numeric_limits<double>::max()};
  double driven = 0.0;
  double next = 0.0;
  for (auto i = mu::findNearestIndex(points, getEgoPosition()); i + 1 < points.size(); ++i) {
    const auto from = pose_at(i);
    const auto to = pose_at(i + 1);
    const double segment = autoware_utils::calc_distance2d(from, to);
    for (; next <= driven + segment && next <= length; next += step) {
      const double ratio = segment > 0.0 ? (next - driven) / segment : 0.0;
      const auto pose = autoware_utils::calc_interpolated_pose(from, to, ratio, false);
      note_nearest(cars, utils::lane_change::get_ego_footprint(pose, vehicle), nearest);
    }
    driven += segment;
    if (driven > length) break;
  }
  if (nearest.room >= p.parked_car_margin) return {};
  return nearest;
}
}  // namespace autoware::behavior_path_planner
