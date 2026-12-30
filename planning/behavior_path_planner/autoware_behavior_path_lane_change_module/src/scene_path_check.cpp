// Copyright 2023 TIER IV, Inc.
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
// Is the path of a lane change clear of people, bicycles, unknown and standing objects? The cars
// that drive are judged by the gap decision (scene_gap_decision.cpp) and are left out here.

#include "autoware/behavior_path_lane_change_module/decision/way_past.hpp"
#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"

#include <autoware/motion_utils/trajectory/interpolation.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>
#include <range/v3/algorithm.hpp>

#include <boost/geometry/algorithms/disjoint.hpp>
#include <boost/geometry/algorithms/distance.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
namespace mu = autoware::motion_utils;

/// The value that all candidates share, worked out for the first one that asks for it.
template <class T, class Work>
const T & once(std::optional<T> & shared, const Work & work)
{
  if (!shared) shared = work();
  return *shared;
}

struct Prediction
{
  std::vector<PoseWithVelocityStamped> path;
  double prepare_time;  ///< [s] until the change leaves the prepare segment
};

/// The robot drives on along `change` from where it is. The stock prediction of a frenet path is
/// the one of its approval: it starts behind a robot that is already on its way.
Prediction drive_on(
  const LaneChangePath & change, const Pose & ego, const double ego_speed, const double min_time,
  const double resolution)
{
  constexpr double launch_acceleration = 0.33;  // [m/s2] what the robot does from a stand
  constexpr double time_after_end = 2.0;        // [s]
  constexpr double max_time = 20.0;             // [s]
  constexpr double dt = 0.05;                   // [s]
  const auto & points = change.path.points;
  const auto station_of = [&](const Pose & pose) {
    return nero_mu::calcSignedArcLength(points, size_t{0}, pose.position);
  };
  std::vector<double> stations(points.size(), 0.0);
  for (size_t i = 1; i < points.size(); ++i) {
    stations.at(i) = stations.at(i - 1) + autoware_utils::calc_distance2d(points[i - 1], points[i]);
  }
  const auto planned_speed = [&](const double s) {
    const auto next = std::upper_bound(stations.begin(), stations.end(), s) - stations.begin();
    const auto i = std::min(static_cast<size_t>(next), points.size() - 1);
    return std::max(0.0, static_cast<double>(points.at(i).point.longitudinal_velocity_mps));
  };

  const double start = station_of(change.info.lane_changing_start);
  const double end = station_of(change.info.lane_changing_end);
  double s = std::max(0.0, station_of(ego));
  double v = std::max(0.0, ego_speed);
  double t = 0.0;
  double next_sample = resolution;
  std::optional<double> started;
  std::optional<double> ended;
  std::vector<PoseWithVelocityStamped> path{{0.0, ego, v}};
  if (s >= start) started = 0.0;
  while (s < stations.back() && t < max_time) {
    const double planned = planned_speed(s);
    v = std::min(planned, v + launch_acceleration * dt);
    if (v <= 1e-3) break;  // the plan stops here
    s += v * dt;
    t += dt;
    if (!started && s >= start) started = t;
    if (!ended && s >= end) ended = t;
    if (t + 1e-6 >= next_sample) {
      path.emplace_back(t, mu::calcInterpolatedPose(points, s), v);
      next_sample += resolution;
    }
    if (ended && t >= *ended + time_after_end && t >= min_time) break;
  }
  return {path, started.value_or(t)};
}

lane_change::decision::Body to_body(
  const Pose & pose, const double front, const double rear, const double half_width)
{
  return {pose.position.x, pose.position.y, tf2::getYaw(pose.orientation), front, rear, half_width};
}

/// Where the robot's body goes from where it is until the change ends.
std::vector<lane_change::decision::Body> way_of_change(
  const LaneChangePath & change, const Pose & ego,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle)
{
  constexpr double step = 0.5;  // [m]
  const auto body_at = [&](const Pose & pose) {
    return to_body(
      pose, vehicle.max_longitudinal_offset_m, vehicle.rear_overhang_m,
      vehicle.vehicle_width_m / 2.0);
  };
  const auto & points = change.path.points;
  std::vector<lane_change::decision::Body> way{body_at(ego)};
  if (points.size() < 2) return way;
  const auto last = mu::findNearestIndex(points, change.info.lane_changing_end.position);
  auto from = ego;
  for (auto i = nero_mu::findNearestSegmentIndex(points, ego.position) + 1; i <= last; ++i) {
    const auto & to = points.at(i).point.pose;
    const double parts = std::ceil(autoware_utils::calc_distance2d(from, to) / step);
    for (double part = 1.0; part < parts; part += 1.0) {
      way.push_back(body_at(autoware_utils::calc_interpolated_pose(from, to, part / parts, false)));
    }
    way.push_back(body_at(to));
    from = to;
  }
  return way;
}
}  // namespace

lane_change::TargetObjects NormalLaneChange::get_target_objects(
  const FilteredLanesObjects & filtered_objects,
  [[maybe_unused]] const lanelet::ConstLanelets & current_lanes) const
{
  const auto & lanes_polygon = *common_data_ptr_->lanes_polygon_ptr;
  const auto stopped_speed = lane_change_parameters_->safety.th_stopped_object_velocity;
  ExtendedPredictedObjects leading;
  ExtendedPredictedObjects trailing;
  const auto add = [&](ExtendedPredictedObjects & to, const auto & objects, const auto & counts) {
    for (const auto & object : objects) {
      if (is_judged_by_gap_decision(autoware_utils::to_hex_string(object.uuid))) continue;
      if (!counts(object)) continue;
      to.push_back(object);
      utils::lane_change::add_predicted_outlines(to.back());
    }
  };
  const auto always = [](const auto &) { return true; };

  add(leading, filtered_objects.target_lane_leading.moving, always);
  add(leading, filtered_objects.target_lane_leading.stopped, always);
  add(leading, filtered_objects.target_lane_leading.stopped_at_bound, always);
  const auto & check = lane_change_parameters_->safety.collision_check;
  if (check.check_current_lane || common_data_ptr_->transient_data.is_ego_stuck) {
    // what stands there is judged by the room beside the path (standing_car_beside_path)
    add(leading, filtered_objects.current_lane, [&](const auto & object) {
      const auto & speed = object.initial_twist.linear;
      return std::hypot(speed.x, speed.y) > stopped_speed;
    });
  }
  if (check.check_other_lanes) add(leading, filtered_objects.others, always);

  // Something behind counts when its body is in the target lane or in a lane that leads there, or
  // when it is likely to move there: the prediction gives everything that goes straight an unlikely
  // path into the lanes beside it.
  constexpr float likely = 0.3F;
  const auto comes_in = [&](const auto & object) {
    const auto is_clear_of = [&](const auto & lane) {
      return boost::geometry::disjoint(object.initial_polygon, lane);
    };
    if (!is_clear_of(lanes_polygon.target)) return true;
    if (!ranges::all_of(lanes_polygon.preceding_target, is_clear_of)) return true;
    return ranges::any_of(object.predicted_paths, [&](const auto & predicted) {
      if (predicted.confidence < likely) return false;
      autoware_utils::LineString2d line;
      for (const auto & point : predicted.path) {
        line.push_back(autoware_utils::from_msg(point.pose.position).to_2d());
      }
      return !boost::geometry::disjoint(line, lanes_polygon.target);
    });
  };
  add(trailing, filtered_objects.target_lane_trailing, comes_in);
  return {leading, trailing};
}

double NormalLaneChange::room_to_leave(const ExtendedPredictedObject & object) const
{
  constexpr double jitter = 0.05;  // [m] of the box of something that stands
  const auto & p = *lane_change_parameters_;
  if (!is_standing_vehicle(object)) return p.passed_object_margin;
  const auto body = utils::lane_change::get_ego_footprint(
    getEgoPose(), common_data_ptr_->bpp_param_ptr->vehicle_info);
  const double now = boost::geometry::distance(body, object.initial_polygon);
  const double least = p.safety.rss_params_for_abort.lateral_distance_max_threshold;
  return std::max(least, std::min(p.passed_object_margin, now - jitter));
}

std::vector<lane_change::StandingObject> NormalLaneChange::standing_objects_to_pass() const
{
  // An object that stands beside or just behind the robot's front is neither leading nor trailing:
  // a change back into the lane of a parked car would sweep past its corner.
  constexpr double farthest_behind = 30.0;  // [m]
  constexpr double farthest_ahead = 5.0;    // [m]
  const auto & lanes_polygon = *common_data_ptr_->lanes_polygon_ptr;
  const auto stopped_speed = lane_change_parameters_->safety.th_stopped_object_velocity;
  std::vector<lane_change::StandingObject> passed;
  for (const auto * objects :
       {&filtered_objects_.others, &filtered_objects_.target_lane_leading.stopped,
        &filtered_objects_.target_lane_leading.stopped_at_bound}) {
    for (const auto & object : *objects) {
      const double near_end = object.dist_from_ego - 0.5 * object.shape.dimensions.x;
      if (object.dist_from_ego < -farthest_behind || near_end > farthest_ahead) continue;
      const auto & speed = object.initial_twist.linear;
      if (std::hypot(speed.x, speed.y) > stopped_speed) continue;
      if (boost::geometry::disjoint(object.initial_polygon, lanes_polygon.target)) continue;
      passed.push_back({&object, room_to_leave(object)});
    }
  }
  return passed;
}

bool NormalLaneChange::passes_standing_object_closely(const LaneChangePath & change) const
{
  return passes_closely(change, standing_objects_to_pass());
}

bool NormalLaneChange::passes_closely(
  const LaneChangePath & change, const std::vector<lane_change::StandingObject> & passed) const
{
  const auto & points = change.path.points;
  if (passed.empty() || points.size() < 2) return false;

  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  for (auto i = mu::findNearestIndex(points, getEgoPosition()); i < points.size(); ++i) {
    const auto & pose = points.at(i).point.pose;
    const auto body = utils::lane_change::get_ego_footprint(pose, vehicle);
    for (const auto & [object, margin] : passed) {
      const double room = boost::geometry::distance(body, object->initial_polygon);
      if (room >= margin) continue;
      decision_trace_.event(
        "candidate", "too close to a standing object it passes [m]",
        autoware_utils::to_hex_string(object->uuid).substr(0, 8), room, margin);
      return true;
    }
    const auto & end = change.info.lane_changing_end.position;
    if (autoware_utils::calc_distance2d(pose.position, end) < 1.0) break;
  }
  return false;
}

bool NormalLaneChange::check_candidate_path_safety(
  const LaneChangePath & candidate_path, lane_change::CandidateCheck & shared) const
{
  const auto & transient_data = common_data_ptr_->transient_data;
  const auto & target_objects = shared.objects;
  const auto is_stuck = transient_data.is_ego_stuck;
  if (once(shared.is_overtaken_at_turn, [&] {
        return utils::lane_change::has_overtaking_turn_lane_object(
          common_data_ptr_, filtered_objects_.target_lane_trailing);
      })) {
    throw std::logic_error("Ego is nearby intersection, and there might be overtaking vehicle.");
  }

  // Pass a car parked in the target lane first, if there is still room for the change after it.
  const auto & parked_before_last_start = once(shared.parked_before_last_start, [&] {
    auto parked = filtered_objects_.target_lane_leading.stopped;
    parked.erase(
      std::remove_if(
        parked.begin(), parked.end(),
        [&](const auto & object) {
          const double far_end = object.dist_from_ego + 0.5 * object.shape.dimensions.x;
          return far_end > transient_data.dist_to_terminal_start;
        }),
      parked.end());
    return parked;
  });
  if (
    !is_stuck && utils::lane_change::is_delay_lane_change(
                   common_data_ptr_, candidate_path, parked_before_last_start,
                   lane_change_debug_.collision_check_objects)) {
    throw std::logic_error(
      "Ego is not stuck and parked vehicle exists in the target lane. Skip lane change.");
  }

  const auto lc_start_velocity = candidate_path.info.velocity.prepare;
  const auto min_lc_velocity = lane_change_parameters_->trajectory.min_lane_changing_velocity;
  constexpr double margin = 0.1;
  // path is unsafe if it exceeds target lane boundary with a high velocity
  if (
    lane_change_parameters_->safety.enable_target_lane_bound_check &&
    lc_start_velocity > min_lc_velocity + margin &&
    utils::lane_change::path_footprint_exceeds_target_lane_bound(
      common_data_ptr_, candidate_path.shifted_path.path, planner_data_->parameters.vehicle_info,
      once(shared.target_lane_edge, [&] {
        return utils::lane_change::LaneEdge(
          lanelet::utils::combineLaneletsShape(common_data_ptr_->lanes_ptr->target),
          common_data_ptr_->direction == Direction::LEFT);
      }))) {
    throw std::logic_error("Path footprint exceeds target lane boundary. Skip lane change.");
  }

  const auto & passed = once(shared.standing_objects, [&] { return standing_objects_to_pass(); });
  if (passes_closely(candidate_path, passed)) return false;
  const auto & standing_cars = once(shared.standing_cars_in_own_lanes, [&] {
    constexpr double creeping = 1.0;  // [m/s] the avoidance module may be stopping for it
    return standing_cars_in_own_lanes(creeping);
  });
  if (const auto car = standing_car_beside_path(candidate_path, standing_cars)) {
    decision_trace_.event(
      "candidate", "passes a standing car too closely [m]", car->id, car->room,
      lane_change_parameters_->standing_car_margin);
    return false;
  }

  if ((target_objects.empty()) || candidate_path.path.points.empty()) {
    RCLCPP_DEBUG(logger_, "There is nothing to check.");
    return true;
  }

  constexpr size_t decel_sampling_num = 1;
  const auto ego_predicted_paths = utils::lane_change::convert_to_predicted_paths(
    common_data_ptr_, candidate_path, decel_sampling_num);

  constexpr bool is_approved = false;
  constexpr bool first_is_enough = true;
  const auto is_safe_with = [&](const RSSparams & rss_params) {
    return isLaneChangePathSafe(
             candidate_path, ego_predicted_paths, target_objects, rss_params,
             candidate_path.info.duration.prepare, lane_change_debug_.collision_check_objects,
             is_approved, first_is_enough, covers_prepare_phase(shared))
      .is_safe;
  };
  const auto & safety = lane_change_parameters_->safety;
  if (is_safe_with(safety.rss_params)) return true;
  if (is_stuck && is_safe_with(safety.rss_params_for_stuck)) return true;
  note_refused_path("the path check", lane_change_debug_.collision_check_objects);
  return false;
}

bool NormalLaneChange::covers_prepare_phase(lane_change::CandidateCheck & shared) const
{
  return once(shared.covers_prepare_phase, [&] { return check_prepare_phase(); });
}

bool NormalLaneChange::may_go_on_along(
  const LaneChangePath & change, lane_change::CandidateCheck & shared) const
{
  constexpr bool first_is_enough = true;
  CollisionCheckDebugMap checked;
  const auto status =
    check_drive_on(change, shared.objects, checked, first_is_enough, covers_prepare_phase(shared));
  if (status.is_safe) return true;
  note_refused_path("it could start on it, but not go on", checked);
  return false;
}

PathSafetyStatus NormalLaneChange::check_drive_on(
  const LaneChangePath & path, const lane_change::TargetObjects & target_objects,
  CollisionCheckDebugMap & debug_data, const bool first_is_enough,
  const bool is_check_prepare_phase) const
{
  const auto decel_sampling_num =
    static_cast<size_t>(lane_change_parameters_->cancel.deceleration_sampling_num);
  auto ego_predicted_paths = utils::lane_change::convert_to_predicted_paths(
    common_data_ptr_, path, decel_sampling_num, true);
  double prepare_time = path.info.duration.prepare;
  if (
    path.type == lane_change::PathType::FrenetPlanner && path.path.points.size() > 1 &&
    !ego_predicted_paths.empty() && !ego_predicted_paths.front().empty()) {
    const auto drive = drive_on(
      path, getEgoPose(), getEgoVelocity(), ego_predicted_paths.front().back().time,
      lane_change_parameters_->safety.collision_check.prediction_time_resolution);
    ego_predicted_paths = {drive.path};
    prepare_time = drive.prepare_time;
  }
  return isLaneChangePathSafe(
    path, ego_predicted_paths, target_objects, lane_change_parameters_->safety.rss_params_for_abort,
    prepare_time, debug_data, true, first_is_enough, is_check_prepare_phase);
}

/// Whoever it is, a bicycle too: to wait for it across the lanes gives it nothing, the robot is in its
/// lane already.
bool NormalLaneChange::is_follower_in_won_lane(const unique_identifier_msgs::msg::UUID & id) const
{
  if (!is_body_in_target_lane()) return false;
  const auto & objects = planner_data_->dynamic_object->objects;
  const auto object = std::find_if(
    objects.begin(), objects.end(), [&](const auto & o) { return o.object_id.uuid == id.uuid; });
  const auto place = object != objects.end() ? place_across(*object) : std::nullopt;
  if (!place) return false;
  const double gap =
    -common_data_ptr_->bpp_param_ptr->vehicle_info.rear_overhang_m - (place->x + place->half_length);
  return gap > 0.0 && lane_change::decision::can_follow_gently(
                        gap, place->speed, common_data_ptr_->get_ego_speed(),
                        lane_change_parameters_->across);
}

PathSafetyStatus NormalLaneChange::isApprovedPathSafe() const
{
  const auto & path = status_.lane_change_path;
  const auto & current_lanes = get_current_lanes();
  const auto & target_lanes = get_target_lanes();

  if (current_lanes.empty() || target_lanes.empty()) {
    return {true, true};
  }

  const auto target_objects = get_target_objects(filtered_objects_, current_lanes);

  CollisionCheckDebugMap debug_data;

  const auto has_overtaking_object = utils::lane_change::has_overtaking_turn_lane_object(
    common_data_ptr_, filtered_objects_.target_lane_trailing);

  if (has_overtaking_object) {
    PathSafetyStatus status{false, true};
    status.reason.emplace("an overtaking car near a turn lane");
    decision_trace_.event("check", status.reason->rule);
    return status;
  }

  auto safety_status =
    check_drive_on(path, target_objects, debug_data, false, check_prepare_phase());
  const double front = common_data_ptr_->bpp_param_ptr->vehicle_info.max_longitudinal_offset_m;
  safety_status.goes_on_over_line = !safety_status.is_safe;
  for (const auto & [uuid, checked] : debug_data) {
    if (safety_status.is_safe || checked.is_safe) continue;
    unique_identifier_msgs::msg::UUID id;
    std::copy(uuid.begin(), uuid.end(), id.uuid.begin());
    const auto object = autoware_utils::to_hex_string(id);
    const auto found = what_check_found(checked);
    safety_status.reason.emplace(
      "the path check: " + found.rule + " [m]", object.substr(0, 8), found.value, found.limit);
    // a car the gap decision does not judge: it stands, or nearly, and may never leave
    const auto * car = memory_->gap_decision.filter().find(object);
    const bool is_car_ahead = car != nullptr && car->x - car->length / 2.0 > front;
    safety_status.goes_on_over_line =
      safety_status.goes_on_over_line && (is_car_ahead || is_follower_in_won_lane(id));
  }
  note_checked_objects(debug_data);
  {
    // only for debug purpose
    lane_change_debug_.collision_check_objects.clear();
    lane_change_debug_.collision_check_object_debug_lifetime +=
      (stop_watch_.toc(getModuleTypeStr()) / 1000);
    if (lane_change_debug_.collision_check_object_debug_lifetime > 2.0) {
      stop_watch_.toc(getModuleTypeStr(), true);
      lane_change_debug_.collision_check_object_debug_lifetime = 0.0;
      lane_change_debug_.collision_check_objects_after_approval.clear();
    }

    if (!safety_status.is_safe) {
      lane_change_debug_.collision_check_objects_after_approval = debug_data;
    }
  }

  return safety_status;
}

PathSafetyStatus NormalLaneChange::isLaneChangePathSafe(
  const LaneChangePath & lane_change_path,
  const std::vector<std::vector<PoseWithVelocityStamped>> & ego_predicted_paths,
  const lane_change::TargetObjects & collision_check_objects, const RSSparams & rss_params,
  const double prepare_time, CollisionCheckDebugMap & debug_data, const bool is_approved,
  const bool first_is_enough) const
{
  return isLaneChangePathSafe(
    lane_change_path, ego_predicted_paths, collision_check_objects, rss_params, prepare_time,
    debug_data, is_approved, first_is_enough, check_prepare_phase());
}

PathSafetyStatus NormalLaneChange::isLaneChangePathSafe(
  const LaneChangePath & lane_change_path,
  const std::vector<std::vector<PoseWithVelocityStamped>> & ego_predicted_paths,
  const lane_change::TargetObjects & collision_check_objects, const RSSparams & rss_params,
  const double prepare_time, CollisionCheckDebugMap & debug_data, const bool is_approved,
  const bool first_is_enough, const bool is_check_prepare_phase) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  constexpr auto is_safe = true;
  constexpr auto is_moving_object_behind_ego = true;
  if (ego_predicted_paths.empty()) return {is_safe, !is_moving_object_behind_ego};

  const auto & safety = lane_change_parameters_->safety;
  std::vector<lane_change::decision::Body> way;
  const auto collides = [&](const auto & object, const auto & ego_predicted_path) {
    if (is_vehicle_with_a_box(object)) {
      if (way.empty()) {
        way = way_of_change(
          lane_change_path, getEgoPose(), common_data_ptr_->bpp_param_ptr->vehicle_info);
      }
      const auto passed_closely =
        passes_standing_vehicle_closely(object, way, is_approved, debug_data);
      if (passed_closely) return *passed_closely;
      const auto is_close_behind = ends_closely_behind(object, way, is_approved, debug_data);
      if (is_close_behind) return *is_close_behind;
    }
    // people, bicycles, unknown objects, and vehicles that may be anywhere when the robot is there
    const auto is_parked = object.initial_twist.linear.x <= safety.th_stopped_object_velocity;
    const auto & selected_rss_param =
      is_parked && !is_approved ? safety.rss_params_for_parked : rss_params;
    return is_colliding(
      lane_change_path, object, ego_predicted_path, selected_rss_param, is_check_prepare_phase,
      prepare_time, debug_data);
  };

  // Braking does not help against what comes from behind: only the first prediction counts there.
  bool is_behind_colliding = false;
  bool is_behind_moving = false;
  for (const auto & object : collision_check_objects.trailing) {
    if (!collides(object, ego_predicted_paths.front())) continue;
    is_behind_colliding = true;
    is_behind_moving =
      is_behind_moving || utils::lane_change::is_moving_object(common_data_ptr_, object);
  }
  if (is_behind_colliding && first_is_enough) return {!is_safe, is_behind_moving};

  // A running change asks about everybody: over the line it goes on for some of them.
  const auto is_ahead_colliding = ranges::all_of(ego_predicted_paths, [&](const auto & ego_path) {
    bool is_any = false;
    for (const auto & object : collision_check_objects.leading) {
      if (is_any && first_is_enough) break;
      is_any = collides(object, ego_path) || is_any;
    }
    return is_any;
  });
  return {!is_behind_colliding && !is_ahead_colliding, is_behind_moving};
}

bool NormalLaneChange::is_vehicle_with_a_box(const ExtendedPredictedObject & object) const
{
  using autoware_perception_msgs::msg::ObjectClassification;
  using autoware_perception_msgs::msg::Shape;
  const auto label = object.classification.label;
  const bool is_car_or_larger =
    label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
    label == ObjectClassification::BUS || label == ObjectClassification::TRAILER;
  return is_car_or_larger && object.shape.type == Shape::BOUNDING_BOX;
}

bool NormalLaneChange::is_standing_vehicle(const ExtendedPredictedObject & object) const
{
  const auto & speed = object.initial_twist.linear;
  return is_vehicle_with_a_box(object) &&
         std::hypot(speed.x, speed.y) <= lane_change_parameters_->safety.th_stopped_object_velocity;
}

bool NormalLaneChange::is_slow_vehicle_ahead(
  const ExtendedPredictedObject & object, const lane_change::decision::Body & end) const
{
  if (is_standing_vehicle(object)) return true;
  if (!is_vehicle_with_a_box(object)) return false;
  const auto & twist = object.initial_twist.linear;
  const double speed = std::hypot(twist.x, twist.y);
  const double course =
    tf2::getYaw(object.initial_pose.orientation) + std::atan2(twist.y, twist.x) - end.yaw;
  const auto & p = *lane_change_parameters_;
  return speed < p.gap_decision.min_car_speed && std::cos(course) > 0.0 &&
         std::abs(speed * std::sin(course)) <= p.safety.th_stopped_object_velocity;
}

std::optional<bool> NormalLaneChange::ends_closely_behind(
  const ExtendedPredictedObject & object, const std::vector<lane_change::decision::Body> & way,
  const bool is_approved, CollisionCheckDebugMap & debug_data) const
{
  // For a car ahead that drives the gap decision asks how hard the robot would have to brake. The
  // same question here, with the same limits. That it creeps on is no credit: it counts as
  // standing.
  if (!is_slow_vehicle_ahead(object, way.back())) return {};
  const auto & size = object.shape.dimensions;
  const auto body = to_body(object.initial_pose, size.x / 2.0, size.x / 2.0, size.y / 2.0);
  if (lane_change::decision::way_past(way, body).is_passed) return {};

  const auto & p = *lane_change_parameters_;
  const auto & limits = is_approved ? p.gap_decision.continue_ahead : p.gap_decision.start_ahead;
  const double least_room = is_approved
                              ? p.safety.rss_params_for_abort.lateral_distance_max_threshold
                              : room_to_leave(object);
  const double speed = getEgoVelocity();
  const double to_stop = limits.min_gap + speed * speed / (2.0 * limits.brake);
  const auto up_to = lane_change::decision::way_up_to(way, body);
  auto checked = utils::path_safety_checker::createObjectDebug(object);
  auto & debug = checked.second;
  const auto refuse = [&debug](const char * reason, const double value, const double limit) {
    debug.unsafe_reason = reason;
    debug.inter_vehicle_distance = value;
    debug.rss_longitudinal = limit;
  };
  if (up_to.clear && *up_to.clear < limits.min_gap) {
    refuse(close_behind_slow, *up_to.clear, limits.min_gap);
  } else if (up_to.until && *up_to.until < to_stop) {
    refuse(close_behind_slow, *up_to.until, to_stop);
  } else if (up_to.room < least_room) {
    refuse(close_beside_standing, up_to.room, least_room);
  }
  const bool is_close = !debug.unsafe_reason.empty();
  utils::path_safety_checker::updateCollisionCheckDebugMap(debug_data, checked, !is_close);
  return is_close;
}

std::optional<bool> NormalLaneChange::passes_standing_vehicle_closely(
  const ExtendedPredictedObject & object, const std::vector<lane_change::decision::Body> & way,
  const bool is_approved, CollisionCheckDebugMap & debug_data) const
{
  // It does not move while the robot passes: nothing has to be guessed about its speed, what counts
  // is where the body goes. The time gap of the other check is for somebody who drives up from
  // behind.
  if (!is_standing_vehicle(object)) return {};
  const auto & size = object.shape.dimensions;
  const auto past = lane_change::decision::way_past(
    way, to_body(object.initial_pose, size.x / 2.0, size.x / 2.0, size.y / 2.0));
  if (!past.is_passed) return {};

  const auto & p = *lane_change_parameters_;
  const double least_room = is_approved
                              ? p.safety.rss_params_for_abort.lateral_distance_max_threshold
                              : room_to_leave(object);
  const double least_ahead =
    (is_approved ? p.gap_decision.continue_behind : p.gap_decision.start_behind).min_gap;
  auto checked = utils::path_safety_checker::createObjectDebug(object);
  auto & debug = checked.second;
  if (past.ahead && *past.ahead < least_ahead) {
    debug.unsafe_reason = close_in_front_of_standing;
    debug.inter_vehicle_distance = *past.ahead;
    debug.rss_longitudinal = least_ahead;
  } else if (past.room < least_room) {
    debug.unsafe_reason = close_beside_standing;
    debug.inter_vehicle_distance = past.room;
    debug.rss_longitudinal = least_room;
  }
  const bool is_close = !debug.unsafe_reason.empty();
  utils::path_safety_checker::updateCollisionCheckDebugMap(debug_data, checked, !is_close);
  return is_close;
}

std::vector<std::string> NormalLaneChange::standing_vehicles_passed_with_room() const
{
  constexpr bool is_running = true;
  const auto & change = status_.lane_change_path;
  std::vector<std::string> passed;
  std::vector<lane_change::decision::Body> way;
  CollisionCheckDebugMap checked;
  const auto & ahead = filtered_objects_.target_lane_leading;
  for (const auto * objects :
       {&ahead.stopped, &ahead.stopped_at_bound, &filtered_objects_.target_lane_trailing}) {
    for (const auto & object : *objects) {
      if (!is_standing_vehicle(object)) continue;
      if (way.empty()) {
        way =
          way_of_change(change, getEgoPose(), common_data_ptr_->bpp_param_ptr->vehicle_info);
      }
      const auto is_close = passes_standing_vehicle_closely(object, way, is_running, checked);
      if (is_close && !*is_close) passed.push_back(autoware_utils::to_hex_string(object.uuid));
    }
  }
  return passed;
}

bool NormalLaneChange::is_colliding(
  const LaneChangePath & lane_change_path, const ExtendedPredictedObject & obj,
  const std::vector<PoseWithVelocityStamped> & ego_predicted_path,
  const RSSparams & selected_rss_param, const bool check_prepare_phase, const double prepare_time,
  CollisionCheckDebugMap & debug_data) const
{
  constexpr auto is_colliding{true};

  if (lane_change_path.path.points.empty()) {
    return !is_colliding;
  }

  if (ego_predicted_path.empty()) {
    return !is_colliding;
  }

  const auto & lanes_polygon_ptr = common_data_ptr_->lanes_polygon_ptr;
  const auto & current_polygon = lanes_polygon_ptr->current;
  const auto & expanded_target_polygon = lanes_polygon_ptr->target;

  if (current_polygon.empty() || expanded_target_polygon.empty()) {
    return !is_colliding;
  }

  constexpr auto is_safe{true};
  auto current_debug_data = utils::path_safety_checker::createObjectDebug(obj);
  constexpr auto hysteresis_factor{1.0};
  const auto obj_predicted_paths = utils::path_safety_checker::getPredictedPathFromObj(
    obj, lane_change_parameters_->safety.collision_check.use_all_predicted_paths);
  const auto safety_check_max_vel = get_max_velocity_for_safety_check();
  const auto & bpp_param = *common_data_ptr_->bpp_param_ptr;

  const double velocity_threshold = lane_change_parameters_->safety.th_stopped_object_velocity;
  const double start_time = check_prepare_phase ? 0.0 : prepare_time;

  for (const auto & obj_path : obj_predicted_paths) {
    utils::path_safety_checker::PredictedPathWithPolygon predicted_obj_path;
    predicted_obj_path.confidence = obj_path.confidence;
    std::copy_if(
      obj_path.path.begin(), obj_path.path.end(), std::back_inserter(predicted_obj_path.path),
      [&](const auto & entry) {
        return !(
          entry.time < start_time ||
          (entry.time < prepare_time && entry.velocity < velocity_threshold));
      });

    const auto collided_polygons = utils::path_safety_checker::get_collided_polygons(
      lane_change_path.path, ego_predicted_path, obj, predicted_obj_path, bpp_param.vehicle_info,
      selected_rss_param, hysteresis_factor, safety_check_max_vel,
      common_data_ptr_->lc_param_ptr->safety.collision_check.th_yaw_diff,
      current_debug_data.second);

    if (collided_polygons.empty()) {
      utils::path_safety_checker::updateCollisionCheckDebugMap(
        debug_data, current_debug_data, is_safe);
      continue;
    }

    const auto collision_in_current_lanes =
      utils::lane_change::is_collided_polygons_in_lanelet(collided_polygons, current_polygon);
    const auto collision_in_target_lanes = utils::lane_change::is_collided_polygons_in_lanelet(
      collided_polygons, expanded_target_polygon);

    if (!collision_in_current_lanes && !collision_in_target_lanes) {
      utils::path_safety_checker::updateCollisionCheckDebugMap(
        debug_data, current_debug_data, is_safe);
      continue;
    }

    utils::path_safety_checker::updateCollisionCheckDebugMap(
      debug_data, current_debug_data, !is_safe);
    return is_colliding;
  }
  utils::path_safety_checker::updateCollisionCheckDebugMap(debug_data, current_debug_data, is_safe);
  return !is_colliding;
}

double NormalLaneChange::get_max_velocity_for_safety_check() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto external_velocity_limit_ptr = planner_data_->external_limit_max_velocity;
  if (external_velocity_limit_ptr) {
    return std::min(
      static_cast<double>(external_velocity_limit_ptr->max_velocity), getCommonParam().max_vel);
  }

  return getCommonParam().max_vel;
}

bool NormalLaneChange::check_prepare_phase() const
{
  const auto & route_handler = getRouteHandler();

  const auto check_in_general_lanes =
    lane_change_parameters_->safety.collision_check.enable_for_prepare_phase_in_general_lanes;

  lanelet::ConstLanelet current_lane;
  if (!route_handler->getClosestLaneletWithinRoute(getEgoPose(), &current_lane)) {
    RCLCPP_DEBUG(
      logger_, "Unable to get current lane. Default to %s.",
      (check_in_general_lanes ? "true" : "false"));
    return check_in_general_lanes;
  }

  const auto check_in_intersection =
    lane_change_parameters_->safety.collision_check.enable_for_prepare_phase_in_intersection &&
    common_data_ptr_->transient_data.in_intersection;

  const auto check_in_turns =
    lane_change_parameters_->safety.collision_check.enable_for_prepare_phase_in_turns &&
    common_data_ptr_->transient_data.in_turn_direction_lane;

  return check_in_intersection || check_in_turns || check_in_general_lanes;
}
}  // namespace autoware::behavior_path_planner
