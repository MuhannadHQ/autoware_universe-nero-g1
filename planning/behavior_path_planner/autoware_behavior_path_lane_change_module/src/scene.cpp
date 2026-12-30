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

#include "autoware/behavior_path_lane_change_module/scene.hpp"

#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/path.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/traffic_light_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <autoware_utils/system/time_keeper.hpp>
#include <range/v3/action/insert.hpp>
#include <range/v3/algorithm.hpp>
#include <range/v3/view.hpp>

#include <boost/geometry/algorithms/covered_by.hpp>
#include <boost/geometry/algorithms/disjoint.hpp>

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/Polygon.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
using nero_mu::calcSignedArcLength;
using utils::lane_change::create_lanes_polygon;
namespace calculation = utils::lane_change::calculation;

namespace
{
std::unordered_set<lanelet::Id> lanes_of(const DrivableLanes & lanes)
{
  std::unordered_set<lanelet::Id> ids{lanes.left_lane.id(), lanes.right_lane.id()};
  for (const auto & lane : lanes.middle_lanes) ids.insert(lane.id());
  return ids;
}

/// Drops what comes after the first `own` elements and has no lane that they do not have.
void drop_repeated_lanes(std::vector<DrivableLanes> & lanes, const size_t own)
{
  if (lanes.size() <= own) return;
  const auto rest = lanes.begin() + static_cast<std::ptrdiff_t>(own);
  std::unordered_set<lanelet::Id> known;
  std::for_each(lanes.begin(), rest, [&](const auto & element) {
    const auto ids = lanes_of(element);
    known.insert(ids.begin(), ids.end());
  });
  lanes.erase(
    std::remove_if(
      rest, lanes.end(),
      [&](const auto & element) {
        const auto ids = lanes_of(element);
        return std::all_of(
          ids.begin(), ids.end(), [&](const auto id) { return known.count(id) > 0; });
      }),
    lanes.end());
}
}  // namespace

NormalLaneChange::NormalLaneChange(
  const std::shared_ptr<LaneChangeParameters> & parameters, LaneChangeModuleType type,
  Direction direction)
: LaneChangeBase(parameters, type, direction)
{
  stop_watch_.tic(getModuleTypeStr());
  stop_watch_.tic("stop_time");
}

void NormalLaneChange::update_lanes(const bool is_approved)
{
  if (is_approved) {
    return;
  }

  const auto current_lanes =
    utils::getCurrentLanesFromPath(prev_module_output_.path, planner_data_);

  if (current_lanes.empty()) {
    return;
  }

  const auto target_lanes = get_lane_change_lanes(current_lanes);
  if (target_lanes.empty()) {
    return;
  }

  lanelet::ConstLanelet current_lane;
  if (!common_data_ptr_->route_handler_ptr->getClosestLaneletWithinRoute(
        common_data_ptr_->get_ego_pose(), &current_lane)) {
    return;
  }

  common_data_ptr_->lanes_ptr->ego_lane = current_lane;
  const auto is_same_lanes_with_prev_iteration =
    utils::lane_change::is_same_lane_with_prev_iteration(
      common_data_ptr_, current_lanes, target_lanes);

  if (is_same_lanes_with_prev_iteration) {
    return;
  }

  common_data_ptr_->lanes_ptr->current = current_lanes;
  common_data_ptr_->lanes_ptr->target = target_lanes;

  const auto & route_handler_ptr = common_data_ptr_->route_handler_ptr;
  common_data_ptr_->current_lanes_path =
    route_handler_ptr->getCenterLinePath(current_lanes, 0.0, std::numeric_limits<double>::max());

  common_data_ptr_->target_lanes_path =
    route_handler_ptr->getCenterLinePath(target_lanes, 0.0, std::numeric_limits<double>::max());

  common_data_ptr_->lanes_ptr->target_neighbor = utils::lane_change::get_target_neighbor_lanes(
    *route_handler_ptr, current_lanes, common_data_ptr_->lc_type);

  common_data_ptr_->current_lanes_path =
    route_handler_ptr->getCenterLinePath(current_lanes, 0.0, std::numeric_limits<double>::max());
  common_data_ptr_->lanes_ptr->current_lane_in_goal_section =
    route_handler_ptr->isInGoalRouteSection(current_lanes.back());
  common_data_ptr_->lanes_ptr->target_lane_in_goal_section =
    route_handler_ptr->isInGoalRouteSection(target_lanes.back());

  common_data_ptr_->lanes_ptr->preceding_target =
    utils::lane_change::get_preceding_lanes(common_data_ptr_);

  lane_change_debug_.current_lanes = common_data_ptr_->lanes_ptr->current;
  lane_change_debug_.target_lanes = common_data_ptr_->lanes_ptr->target;

  lane_change_debug_.target_backward_lanes.clear();
  ranges::for_each(
    common_data_ptr_->lanes_ptr->preceding_target,
    [&](const lanelet::ConstLanelets & preceding_lanes) {
      ranges::insert(
        lane_change_debug_.target_backward_lanes, lane_change_debug_.target_backward_lanes.end(),
        preceding_lanes);
    });

  *common_data_ptr_->lanes_polygon_ptr = create_lanes_polygon(common_data_ptr_);
}

void NormalLaneChange::update_transient_data(const bool is_approved)
{
  if (
    !common_data_ptr_ || !common_data_ptr_->is_data_available() ||
    !common_data_ptr_->is_lanes_available()) {
    return;
  }

  choose_changing_speed(is_approved);
  update_station();

  auto & transient_data = common_data_ptr_->transient_data;

  const auto & p = *common_data_ptr_->bpp_param_ptr;
  const auto nearest_seg_idx = nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
    prev_module_output_.path.points, common_data_ptr_->get_ego_pose(), p.ego_nearest_dist_threshold,
    p.ego_nearest_yaw_threshold);
  transient_data.current_path_velocity =
    path_without_stops().points.at(nearest_seg_idx).point.longitudinal_velocity_mps;
  transient_data.current_path_seg_idx = nearest_seg_idx;

  const auto active_signal_duration =
    signal_activation_time_ ? (clock_.now() - signal_activation_time_.value()).seconds() : 0.0;
  transient_data.lane_change_prepare_duration =
    is_approved ? status_.lane_change_path.info.duration.prepare
                : calculation::calc_actual_prepare_duration(
                    common_data_ptr_, common_data_ptr_->get_ego_speed(), active_signal_duration);

  std::tie(transient_data.lane_changing_length, transient_data.current_dist_buffer) =
    calculation::calc_lc_length_and_dist_buffer(common_data_ptr_, get_current_lanes());

  transient_data.next_dist_buffer.min =
    transient_data.current_dist_buffer.min - transient_data.lane_changing_length.min -
    common_data_ptr_->lc_param_ptr->lane_change_finish_judge_buffer;

  transient_data.dist_to_terminal_end = calculation::calc_dist_from_pose_to_terminal_end(
    common_data_ptr_, common_data_ptr_->lanes_ptr->current, common_data_ptr_->get_ego_pose());
  transient_data.dist_to_terminal_start =
    transient_data.dist_to_terminal_end - transient_data.current_dist_buffer.min;
  start_later(is_approved);

  transient_data.dist_to_target_end = calculation::calc_dist_from_pose_to_terminal_end(
    common_data_ptr_, common_data_ptr_->lanes_ptr->target, common_data_ptr_->get_ego_pose());

  transient_data.max_prepare_length = calculation::calc_maximum_prepare_length(common_data_ptr_);

  transient_data.target_lane_length =
    lanelet::utils::getLaneletLength2d(common_data_ptr_->lanes_ptr->target);

  transient_data.current_lanes_ego_arc = lanelet::utils::getArcCoordinates(
    common_data_ptr_->lanes_ptr->current, common_data_ptr_->get_ego_pose());

  transient_data.target_lanes_ego_arc = lanelet::utils::getArcCoordinates(
    common_data_ptr_->lanes_ptr->target, common_data_ptr_->get_ego_pose());

  transient_data.is_ego_near_current_terminal_start =
    transient_data.dist_to_terminal_start < transient_data.max_prepare_length ||
    is_angled_into_turn();

  transient_data.current_footprint = utils::lane_change::get_ego_footprint(
    common_data_ptr_->get_ego_pose(), common_data_ptr_->bpp_param_ptr->vehicle_info);
  transient_data.ego_to_terminal_end_proximity =
    utils::lane_change::calc_polygon_dist_range_from_terminal_end(
      common_data_ptr_->current_lanes_path, transient_data.current_footprint);

  const auto & ego_lane = common_data_ptr_->lanes_ptr->ego_lane;
  const auto & route_handler_ptr = common_data_ptr_->route_handler_ptr;
  transient_data.in_intersection = utils::lane_change::is_within_intersection(
    route_handler_ptr, ego_lane, transient_data.current_footprint);
  transient_data.in_turn_direction_lane =
    utils::lane_change::is_within_turn_direction_lanes(ego_lane, transient_data.current_footprint);

  update_dist_from_intersection();

  updateStopTime();
  transient_data.is_ego_stuck = is_ego_stuck();

  if (is_approved) {
    path_before_lean_.clear();
  } else {
    lean_while_waiting();
  }

  RCLCPP_DEBUG(
    logger_, "lane_changing_length - min: %.4f, max: %.4f", transient_data.lane_changing_length.min,
    transient_data.lane_changing_length.max);
  RCLCPP_DEBUG(
    logger_, "current_dist_buffer - min: %.4f, max: %.4f", transient_data.current_dist_buffer.min,
    transient_data.current_dist_buffer.max);
  RCLCPP_DEBUG(
    logger_, "next_dist_buffer - min: %.4f, max: %.4f", transient_data.next_dist_buffer.min,
    transient_data.next_dist_buffer.max);
  RCLCPP_DEBUG(logger_, "dist_to_terminal_start: %.4f", transient_data.dist_to_terminal_start);
  RCLCPP_DEBUG(logger_, "dist_to_terminal_end: %.4f", transient_data.dist_to_terminal_end);
  RCLCPP_DEBUG(logger_, "max_prepare_length: %.4f", transient_data.max_prepare_length);
  RCLCPP_DEBUG(
    logger_, "is_ego_near_current_terminal_start: %s",
    (transient_data.is_ego_near_current_terminal_start ? "true" : "false"));
}

void NormalLaneChange::choose_changing_speed(const bool is_approved)
{
  // Two changes that have to follow each other in a short stretch need less road when they are
  // driven slower: their time is given by the sideways comfort, their length by the speed.
  const bool was_slow = slow_parameters_ && lane_change_parameters_ == slow_parameters_;
  const auto use = [&](const std::shared_ptr<LaneChangeParameters> & parameters) {
    lane_change_parameters_ = parameters;
    common_data_ptr_->lc_param_ptr = parameters;
  };
  if (was_slow) use(usual_parameters_);
  const auto & lanes = get_current_lanes();
  const double usual_speed = lane_change_parameters_->trajectory.min_lane_changing_velocity;
  const double slow_speed = lane_change_parameters_->slow_changing_velocity;
  if (
    type_ != LaneChangeModuleType::NORMAL || slow_speed >= usual_speed ||
    lanes.back().centerline2d().empty()) {
    return;
  }
  // The second change runs in another instance, from another lane that ends at the same place.
  constexpr double same_place = 5.0;  // [m]
  constexpr double max_unused = 5.0;  // [s]
  const lanelet::BasicPoint2d end = lanes.back().centerline2d().back().basicPoint2d();
  const double now = data_time();
  auto & stretch = memory_->slow_stretch;
  if (stretch && now - stretch->used > max_unused) stretch.reset();
  const bool is_same =
    stretch && std::hypot(end.x() - stretch->end_x, end.y() - stretch->end_y) < same_place;
  const bool goes_on = is_same || (stretch && is_approved && was_slow);
  // The same helps a robot that a return has brought past the last place, where no road goes on.
  constexpr double no_change = 1.0e5;  // [m]
  const double needed =
    calculation::calc_lc_length_and_dist_buffer(common_data_ptr_, lanes).second.min;
  const bool is_late = !is_approved && !has_way_on() && needed < no_change &&
                       calculation::calc_dist_from_pose_to_terminal_end(
                         common_data_ptr_, lanes, common_data_ptr_->get_ego_pose()) < needed;
  const bool fits_as_usual =
    !is_late && calculation::do_changes_fit(common_data_ptr_, lanes, usual_speed);
  if (
    !goes_on &&
    (fits_as_usual || !calculation::do_changes_fit(common_data_ptr_, lanes, slow_speed))) {
    stretch.reset();
    return;
  }
  stretch = lane_change::ChangeMemory::Stretch{end.x(), end.y(), now};
  usual_parameters_ = lane_change_parameters_;
  slow_parameters_ = std::make_shared<LaneChangeParameters>(*usual_parameters_);
  slow_parameters_->trajectory.min_lane_changing_velocity = slow_speed;
  use(slow_parameters_);
  decision_trace_.event(
    "path", "slower: it does not fit at the usual speed", "",
    calculation::calc_window_of_changes(common_data_ptr_, lanes), needed);
}

void NormalLaneChange::start_later(const bool is_approved)
{
  // The last place to start holds a reserve. Where the robot is there, or a little past it, and
  // the change still fits, it may use that reserve instead of being stuck.
  auto & data = common_data_ptr_->transient_data;
  if (const double later = later_start_if_angled(is_approved); later > 0.0) {
    data.current_dist_buffer.min -= later;
    data.dist_to_terminal_start += later;
    borrowed_length_ = 0.0;
    return;
  }
  use_reserve_in_short_stretch();
  borrowed_length_ = is_approved ? 0.0 : length_to_borrow();
  data.current_dist_buffer.min -= borrowed_length_;
  data.dist_to_terminal_start += borrowed_length_;
  if (data.next_dist_buffer.min > calculation::eps) data.next_dist_buffer.min -= borrowed_length_;
}

void NormalLaneChange::use_reserve_in_short_stretch()
{
  // After a junction the target lane may begin only a few metres before the own lane ends (12:19 on
  // 22 December: 8.5 m, a U-turn behind it). With its reserve the last place to start would lie
  // before the lane has begun: the change could not start anywhere.
  auto & data = common_data_ptr_->transient_data;
  if (type_ != LaneChangeModuleType::NORMAL || !is_due_from_here()) return;
  if (data.next_dist_buffer.min > calculation::eps) return;
  const double stretch =
    calculation::calc_window_of_changes(common_data_ptr_, get_current_lanes());
  if (stretch >= data.current_dist_buffer.min || stretch < data.lane_changing_length.min) return;
  const double reserve = lane_change_parameters_->lane_change_finish_judge_buffer;
  data.current_dist_buffer.min -= reserve;
  data.dist_to_terminal_start += reserve;
}

double NormalLaneChange::length_to_borrow() const
{
  constexpr double farthest = 3.0;       // [m] past the last place
  constexpr double ahead = 0.5;          // [m] so far ahead of the robot the change starts then
  constexpr double least_ahead = 0.2;    // [m] of a robot that stands
  constexpr double left_for_next = 5.0;  // [m]
  constexpr double standing = 0.3;       // [m/s]
  constexpr double creeping = 1.5;       // [m/s]
  const auto & data = common_data_ptr_->transient_data;
  const double past = -data.dist_to_terminal_start;
  const double speed = std::abs(common_data_ptr_->get_ego_speed());
  if (past < 0.0 || past >= farthest) return 0.0;
  const double wanted = past + ahead;
  if (data.next_dist_buffer.min > calculation::eps) {
    const bool is_enough = data.next_dist_buffer.min - wanted >= left_for_next;
    return speed < standing && is_enough ? wanted : 0.0;
  }
  const double reserve = lane_change_parameters_->lane_change_finish_judge_buffer;
  if (speed < creeping && wanted <= reserve) return wanted;
  if (speed < standing && past + least_ahead <= reserve) return reserve;
  return 0.0;
}

double NormalLaneChange::latest_start_after_last_place() const
{
  constexpr double kept = 0.8;  // [m] the start lies ahead of the robot, and a stop is not exact
  if (common_data_ptr_->transient_data.next_dist_buffer.min > calculation::eps) return 0.0;
  return std::max(0.0, lane_change_parameters_->lane_change_finish_judge_buffer - kept);
}

void NormalLaneChange::update_filtered_objects()
{
  filtered_objects_ = filter_objects();
}

double NormalLaneChange::data_time() const
{
  return rclcpp::Time(planner_data_->self_odometry->header.stamp).seconds();
}

/// What a failed check found: in words, the gap it expects [m] and the one it wants.
lane_change::trace::Reason NormalLaneChange::what_check_found(
  const CollisionCheckDebug & check) const
{
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const double half = 0.5 * check.obj_shape.dimensions.x;
  const double along = autoware_utils::calc_longitudinal_deviation(
    check.expected_ego_pose, check.expected_obj_pose.position);
  const double gap = along >= 0.0 ? along - half - vehicle.max_longitudinal_offset_m
                                  : -along - half - vehicle.rear_overhang_m;
  using lane_change::trace::Reason;
  if (check.unsafe_reason == close_in_front_of_standing) {
    return Reason{
      "too close in front of it, it stands", "", check.inter_vehicle_distance,
      check.rss_longitudinal};
  }
  if (check.unsafe_reason == close_beside_standing) {
    return Reason{
      "too close beside it, it stands", "", check.inter_vehicle_distance, check.rss_longitudinal};
  }
  if (check.unsafe_reason == close_behind_slow) {
    return Reason{
      "too close behind it, it is slow", "", check.inter_vehicle_distance, check.rss_longitudinal};
  }
  if (check.unsafe_reason == "overlap_polygon") {
    return Reason{"the bodies would touch", "", std::max(0.0, gap)};
  }
  // around somebody who stands the check puts half of the distance at each end
  constexpr double standing = 0.3;  // [m/s]
  const double share = check.current_twist.linear.x < standing ? 0.5 : 1.0;
  return Reason{
    check.is_front ? "too close behind it" : "too close in front of it", "", std::max(0.0, gap),
    share * std::max(check.rss_longitudinal, check.inter_vehicle_distance)};
}

void NormalLaneChange::note_checked_objects(const CollisionCheckDebugMap & checked) const
{
  if (!decision_trace_.on()) return;
  for (const auto & [uuid, check] : checked) {
    lane_change::trace::ObjectId id{};
    std::copy(uuid.begin(), uuid.end(), id.begin());
    auto & object = decision_trace_.object(id);
    object.checked = true;
    object.safe = check.is_safe;
    if (check.is_safe) continue;  // a passed check leaves no numbers
    const auto found = what_check_found(check);
    object.pred_gap = found.value;
    object.need = found.limit;
    object.rule = "unsafe: " + found.rule;
  }
}

void NormalLaneChange::note_refused_path(
  const std::string & what, const CollisionCheckDebugMap & checked) const
{
  if (!decision_trace_.on()) return;
  std::optional<lane_change::trace::Reason> worst;
  for (const auto & [uuid, check] : checked) {
    if (check.is_safe) continue;
    auto found = what_check_found(check);
    if (worst && worst->limit - worst->value >= found.limit - found.value) continue;
    unique_identifier_msgs::msg::UUID id;
    std::copy(uuid.begin(), uuid.end(), id.uuid.begin());
    found.object = autoware_utils::to_hex_string(id).substr(0, 8);
    worst = found;
  }
  if (!worst) return decision_trace_.event("candidate", what + ": the check names nobody");
  decision_trace_.event(
    "candidate", what + ": " + worst->rule + " [m]", worst->object, worst->value, worst->limit);
}

void NormalLaneChange::complete_decision_trace(const bool waiting) const
{
  using lane_change::trace::Relation;
  if (!decision_trace_.on() || !common_data_ptr_ || !common_data_ptr_->is_data_available()) return;
  auto & cycle = decision_trace_.cycle();
  const auto & data = *common_data_ptr_;
  const auto & transient = data.transient_data;
  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  const double v_ego = data.get_ego_speed();
  cycle.ego_speed = v_ego;
  if (planner_data_->self_acceleration)
    cycle.ego_accel = planner_data_->self_acceleration->accel.accel.linear.x;
  cycle.to_last_start = transient.dist_to_terminal_start;
  cycle.to_lane_end = transient.dist_to_terminal_end;
  cycle.lean.now = side * transient.current_lanes_ego_arc.distance;
  cycle.path_valid = status_.is_valid_path;
  if (status_.is_valid_path) {
    cycle.prepare_s = status_.lane_change_path.info.duration.prepare;
    cycle.changing_s = status_.lane_change_path.info.duration.lane_changing;
  }
  if (waiting) note_checked_objects(lane_change_debug_.collision_check_objects);
  note_approach(waiting);

  const auto & vehicle = data.bpp_param_ptr->vehicle_info;
  const auto & ego = data.get_ego_pose();
  const double yaw = tf2::getYaw(ego.orientation);
  // the objects near the change, with where they are now; an object far away counts only if a check
  // named it
  const auto note = [&](const ExtendedPredictedObjects & objects) {
    for (const auto & o : objects) {
      const bool named = std::any_of(
        cycle.objects.begin(), cycle.objects.end(),
        [&](const auto & e) { return e.id == o.uuid.uuid; });
      if (!named && std::abs(o.dist_from_ego) > 60.0) continue;
      auto & entry = decision_trace_.object(o.uuid.uuid);
      const double half = 0.5 * o.shape.dimensions.x;
      const double ahead = o.dist_from_ego - half - vehicle.max_longitudinal_offset_m;
      const double behind = -o.dist_from_ego - half - vehicle.rear_overhang_m;
      entry.gap = ahead > 0.0 ? ahead : (behind > 0.0 ? -behind : 0.0);
      entry.speed = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
      entry.rel_speed = entry.speed - v_ego;
      const double dx = o.initial_pose.position.x - ego.position.x;
      const double dy = o.initial_pose.position.y - ego.position.y;
      entry.lateral = side * (-dx * std::sin(yaw) + dy * std::cos(yaw));
    }
  };
  note(filtered_objects_.target_lane_trailing);
  note(filtered_objects_.target_lane_leading.moving);
  note(filtered_objects_.target_lane_leading.stopped);
  note(filtered_objects_.target_lane_leading.stopped_at_bound);
  note(filtered_objects_.current_lane);
  decision_trace_.trim();

  // the lane each kept object is in, by its centre: at most Recorder::max_objects point-in-polygon
  // tests
  const auto classify = [&](const ExtendedPredictedObjects & objects) {
    for (const auto & o : objects) {
      const auto it = std::find_if(cycle.objects.begin(), cycle.objects.end(), [&](const auto & e) {
        return e.id == o.uuid.uuid;
      });
      if (it == cycle.objects.end()) continue;
      const auto * car = memory_->gap_decision.filter().find(autoware_utils::to_hex_string(o.uuid));
      it->accel = car != nullptr ? car->acceleration : lane_change::trace::unknown;
      const lanelet::BasicPoint2d centre(o.initial_pose.position.x, o.initial_pose.position.y);
      const auto inside = [&](const auto & polygon) {
        return !polygon.empty() && boost::geometry::covered_by(centre, polygon);
      };
      const auto & polygons = *data.lanes_polygon_ptr;
      if (inside(polygons.current)) {
        it->relation = it->gap > 0.0 ? Relation::own_ahead : Relation::own_behind;
      } else if (
        inside(polygons.target) ||
        std::any_of(polygons.preceding_target.begin(), polygons.preceding_target.end(), inside)) {
        it->relation = it->gap > 0.0   ? Relation::target_ahead
                       : it->gap < 0.0 ? Relation::target_behind
                                       : Relation::target_beside;
      } else {
        it->relation = Relation::other_lane;
      }
    }
  };
  if (data.lanes_polygon_ptr) {
    classify(filtered_objects_.target_lane_trailing);
    classify(filtered_objects_.target_lane_leading.moving);
    classify(filtered_objects_.target_lane_leading.stopped);
    classify(filtered_objects_.target_lane_leading.stopped_at_bound);
    classify(filtered_objects_.current_lane);
  }
}

std::pair<bool, bool> NormalLaneChange::getSafePath(LaneChangePath & safe_path) const
{
  const auto & current_lanes = get_current_lanes();
  const auto & target_lanes = get_target_lanes();

  if (current_lanes.empty() || target_lanes.empty()) {
    return {false, false};
  }

  LaneChangePaths valid_paths{};
  bool found_safe_path = get_lane_change_paths(valid_paths);
  // if no safe path is found and ego is stuck, try to find a path with a small margin

  if (valid_paths.empty() && terminal_lane_change_path_) {
    valid_paths.push_back(terminal_lane_change_path_.value());
  }

  lane_change_debug_.valid_paths = valid_paths;

  if (valid_paths.empty()) {
    return {false, false};
  }

  if (found_safe_path) {
    safe_path = valid_paths.back();
  } else {
    // force candidate
    safe_path = valid_paths.front();
  }

  return {true, found_safe_path};
}

bool NormalLaneChange::isLaneChangeRequired()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  if (
    !common_data_ptr_ || !common_data_ptr_->is_data_available() ||
    !common_data_ptr_->is_lanes_available()) {
    return false;
  }

  return why_not_due(false).empty();
}

/// A change that is due signals and leans through a junction too, only its crossing waits for the
/// end of it. Not where the ego's own lane turns: there the lamp belongs to the turn.
bool NormalLaneChange::stands_through_junction() const
{
  if (type_ != LaneChangeModuleType::NORMAL) return false;
  const auto turn = turn_ahead(direction_);
  return turn && turn->distance > common_data_ptr_->transient_data.max_prepare_length;
}

/// A change that may wait for the other side of a junction where the ego's lane turns starts to
/// signal only with room to be done before it. A metre closer it would be taken back at once.
bool NormalLaneChange::fits_before_junction(const Direction direction, const double length) const
{
  const double needed = common_data_ptr_->transient_data.max_prepare_length + length;
  // not every turn is a regulatory element: the lane of a U-turn may have a line that can be
  // crossed
  if (const auto turn = turn_ahead(direction)) {
    return lane_change::decision::may_start_before(*turn, needed);
  }
  return utils::lane_change::get_distance_to_next_regulatory_element(common_data_ptr_) >= needed;
}

std::optional<lane_change::decision::TurnAhead> NormalLaneChange::turn_ahead(
  const Direction direction) const
{
  if (!common_data_ptr_->is_lanes_available()) return {};
  const auto & lanes = common_data_ptr_->lanes_ptr->current;
  const auto & ego_lane = common_data_ptr_->lanes_ptr->ego_lane;
  const auto from = std::find_if(
    lanes.begin(), lanes.end(), [&](const auto & lane) { return lane.id() == ego_lane.id(); });
  if (from == lanes.end()) return {};
  const auto & route = *common_data_ptr_->route_handler_ptr;
  std::vector<lane_change::decision::LanePiece> pieces;
  std::transform(from, lanes.end(), std::back_inserter(pieces), [&](const auto & lane) {
    return lane_change::decision::LanePiece{
      lanelet::utils::getLaneletLength2d(lane),
      lane.attributeOr("turn_direction", "straight") != std::string("straight"),
      route.getNumLaneToPreferredLane(lane, direction) != 0};
  });
  const auto & ego = common_data_ptr_->get_ego_pose();
  return lane_change::decision::find_turn(
    pieces, lanelet::utils::getArcCoordinates({*from}, ego).length);
}

bool NormalLaneChange::is_near_regulatory_element() const
{
  if (!common_data_ptr_ || !common_data_ptr_->is_data_available()) return false;

  if (common_data_ptr_->transient_data.is_ego_near_current_terminal_start) return false;

  const bool only_tl = getStopTime() >= lane_change_parameters_->th_stop_time;

  if (only_tl) {
    RCLCPP_DEBUG(logger_, "Stop time is over threshold. Ignore crosswalk and intersection checks.");
  }

  return common_data_ptr_->transient_data.max_prepare_length >
         utils::lane_change::get_distance_to_next_regulatory_element(
           common_data_ptr_, only_tl, only_tl);
}

bool NormalLaneChange::isStoppedAtRedTrafficLight() const
{
  return utils::traffic_light::isStoppedAtRedTrafficLightWithinDistance(
    get_current_lanes(), status_.lane_change_path.path, planner_data_,
    status_.lane_change_path.info.length.sum());
}

TurnSignalInfo NormalLaneChange::get_current_turn_signal_info() const
{
  const auto original_turn_signal_info = prev_module_output_.turn_signal_info;

  // Avoidance by lane change signals too while it waits, or the target lane cannot see that it
  // wants in.
  if (
    getModuleType() == LaneChangeModuleType::AVOIDANCE_BY_LANE_CHANGE &&
    !get_current_lanes().empty() &&
    (direction_ == Direction::LEFT || direction_ == Direction::RIGHT) && status_.is_valid_path) {
    set_signal_activation_time();
    return get_turn_signal(getEgoPose(), getLaneChangePath().info.lane_changing_end);
  }

  if (getModuleType() != LaneChangeModuleType::NORMAL || get_current_lanes().empty()) {
    return original_turn_signal_info;
  }
  if (phase_.is_ending()) return original_turn_signal_info;

  if (direction_ != Direction::LEFT && direction_ != Direction::RIGHT) {
    return original_turn_signal_info;
  }

  const auto & path = prev_module_output_.path;
  const auto & original_command = original_turn_signal_info.turn_signal.command;
  // The instance for the other side has no change to make: the lamp of the running change stays on.
  constexpr double no_change = 1e6;  // [m]
  if (common_data_ptr_->transient_data.current_dist_buffer.min >= no_change) {
    return original_turn_signal_info;
  }
  if (
    !path.points.empty() && original_command != TurnIndicatorsCommand::DISABLE &&
    original_command != TurnIndicatorsCommand::NO_COMMAND) {
    return get_terminal_turn_signal_info();
  }

  if (!status_.is_valid_path && !path.points.empty()) {
    return get_turn_signal(getEgoPose(), path.points.back().point.pose);
  }

  set_signal_activation_time();

  return get_turn_signal(getEgoPose(), getLaneChangePath().info.lane_changing_end);
}

TurnSignalInfo NormalLaneChange::get_terminal_turn_signal_info() const
{
  const auto & lane_change_param = getLaneChangeParam();
  const auto & common_param = getCommonParam();
  const auto & current_pose = getEgoPose();
  const auto & path = prev_module_output_.path;

  const auto original_turn_signal_info = prev_module_output_.turn_signal_info;

  const auto buffer = common_data_ptr_->transient_data.current_dist_buffer.min +
                      lane_change_param.min_length_for_turn_signal_activation +
                      common_param.base_link2front;
  const double path_length = autoware::motion_utils::calcArcLength(path.points);
  const auto start_pose =
    nero_mu::calcLongitudinalOffsetPose(path.points, 0, std::max(path_length - buffer, 0.0));

  if (!start_pose) return original_turn_signal_info;

  const auto terminal_turn_signal_info =
    get_turn_signal(*start_pose, getLaneChangePath().info.lane_changing_end);

  const auto nearest_dist_threshold = common_param.ego_nearest_dist_threshold;
  const auto nearest_yaw_threshold = common_param.ego_nearest_yaw_threshold;
  // the lean adds points to the path after the segment of the transient data was found
  const auto current_nearest_seg_idx = nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
    path.points, current_pose, nearest_dist_threshold, nearest_yaw_threshold);

  const auto turn_signal_info = getTurnSignalDecider().overwrite_turn_signal(
    path, current_pose, current_nearest_seg_idx, original_turn_signal_info,
    terminal_turn_signal_info, nearest_dist_threshold, nearest_yaw_threshold);

  set_signal_activation_time(
    turn_signal_info.turn_signal.command != terminal_turn_signal_info.turn_signal.command);

  return turn_signal_info;
}

LaneChangePath NormalLaneChange::getLaneChangePath() const
{
  return status_.lane_change_path;
}

BehaviorModuleOutput NormalLaneChange::getTerminalLaneChangePath() const
{
  if (
    !lane_change_parameters_->terminal_path.enable ||
    !common_data_ptr_->transient_data.is_ego_near_current_terminal_start) {
    return prev_module_output_;
  }
  // It goes on straight when it finds no gap, so the waiting path must not turn into the target
  // lane.
  if (has_way_on()) return prev_module_output_;

  const auto is_near_goal = lane_change_parameters_->terminal_path.disable_near_goal &&
                            common_data_ptr_->lanes_ptr->target_lane_in_goal_section &&
                            common_data_ptr_->transient_data.dist_to_target_end <
                              common_data_ptr_->transient_data.lane_changing_length.max;
  if (is_near_goal) {
    return prev_module_output_;
  }

  const auto & current_lanes = get_current_lanes();
  if (current_lanes.empty()) {
    RCLCPP_DEBUG(logger_, "Current lanes not found. Returning previous module's path as output.");
    return prev_module_output_;
  }

  const auto terminal_lc_path = compute_terminal_lane_change_path();

  if (!terminal_lc_path) {
    RCLCPP_DEBUG(logger_, "Terminal path not found. Returning previous module's path as output.");
    return prev_module_output_;
  }

  auto output = prev_module_output_;

  output.path = *terminal_lc_path;
  output.turn_signal_info = get_current_turn_signal_info();

  extendOutputDrivableArea(output);

  return output;
}

BehaviorModuleOutput NormalLaneChange::generateOutput()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (!status_.is_valid_path && !isAbortState()) {
    RCLCPP_DEBUG(logger_, "No valid path found. Returning previous module's path as output.");
    insert_stop_point(get_current_lanes(), prev_module_output_.path);
    return prev_module_output_;
  }

  if (isAbortState()) lean_while_waiting();  // back beside the path of the module before
  auto output = prev_module_output_;
  if (isAbortState()) {
    insert_stop_point(get_current_lanes(), output.path);
  } else {
    output.path = status_.lane_change_path.path;

    const auto found_extended_path = extendPath();
    if (found_extended_path) {
      output.path = utils::combinePath(output.path, *found_extended_path);
    }
    output.reference_path = getReferencePath();
    insert_stop_point(get_target_lanes(), output.path);
    draw_change(output.path);
  }
  drawn_time_ = rclcpp::Time(planner_data_->self_odometry->header.stamp);
  memory_->running_time = drawn_time_;

  extendOutputDrivableArea(output);

  const auto turn_signal_info =
    get_turn_signal(getEgoPose(), status_.lane_change_path.info.lane_changing_end);
  const auto current_seg_idx = planner_data_->findEgoSegmentIndex(output.path.points);
  output.turn_signal_info = planner_data_->turn_signal_decider.overwrite_turn_signal(
    output.path, getEgoPose(), current_seg_idx, prev_module_output_.turn_signal_info,
    turn_signal_info, planner_data_->parameters.ego_nearest_dist_threshold,
    planner_data_->parameters.ego_nearest_yaw_threshold);

  set_signal_activation_time(
    output.turn_signal_info.turn_signal.command != turn_signal_info.turn_signal.command);

  return output;
}

void NormalLaneChange::extendOutputDrivableArea(BehaviorModuleOutput & output) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & dp = planner_data_->drivable_area_expansion_parameters;

  auto drivable_lanes = utils::lane_change::generateDrivableLanes(
    *getRouteHandler(), get_current_lanes(), get_target_lanes());
  if (direction_ != Direction::NONE) {
    keep_width_of(prev_module_output_.drivable_area_info.drivable_lanes, drivable_lanes);
  }
  const auto shorten_lanes = utils::cutOverlappedLanes(output.path, drivable_lanes);
  const auto expanded_lanes = utils::expandLanelets(
    shorten_lanes, dp.drivable_area_left_bound_offset, dp.drivable_area_right_bound_offset,
    dp.drivable_area_types_to_skip);

  // for new architecture
  DrivableAreaInfo current_drivable_area_info;
  current_drivable_area_info.drivable_lanes = expanded_lanes;
  output.drivable_area_info = utils::combineDrivableAreaInfo(
    current_drivable_area_info, prev_module_output_.drivable_area_info);

  // The lanes of this module are expanded copies, so those of the module before are not recognized
  // and come once more behind them: past the first pair the area would be the ego's lane alone.
  drop_repeated_lanes(output.drivable_area_info.drivable_lanes, expanded_lanes.size());
}

void NormalLaneChange::keep_width_of(
  const std::vector<DrivableLanes> & before, std::vector<DrivableLanes> & lanes) const
{
  // A change that begins while the module before drives beside the lane (it passes something) keeps
  // the width that module had, or the robot would stand outside of the drivable area.
  constexpr int most_lanes = 6;
  const auto route_handler = getRouteHandler();
  const bool is_left = direction_ == Direction::LEFT;
  for (auto & own : lanes) {
    if (own.left_lane.id() != own.right_lane.id() || !own.middle_lanes.empty()) continue;
    const auto wider = std::find_if(before.begin(), before.end(), [&](const auto & candidate) {
      return lanes_of(candidate).count(own.left_lane.id()) > 0;
    });
    if (wider == before.end()) continue;
    const auto outermost = is_left ? wider->left_lane.id() : wider->right_lane.id();
    lanelet::ConstLanelets beside;
    auto lane = own.left_lane;
    while (lane.id() != outermost && beside.size() < most_lanes) {
      const auto next = is_left ? route_handler->getLeftLanelet(lane, true, false)
                                : route_handler->getRightLanelet(lane, true, false);
      if (!next) break;
      lane = *next;
      beside.push_back(lane);
    }
    if (beside.empty() || lane.id() != outermost) continue;
    beside.pop_back();
    own.middle_lanes = beside;
    (is_left ? own.left_lane : own.right_lane) = lane;
  }
}

PathWithLaneId NormalLaneChange::getReferencePath() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  lanelet::ConstLanelet closest_lanelet;
  if (!lanelet::utils::query::getClosestLanelet(
        get_target_lanes(), getEgoPose(), &closest_lanelet)) {
    return prev_module_output_.reference_path;
  }
  auto reference_path = utils::getCenterLinePathFromLanelet(closest_lanelet, planner_data_);
  if (reference_path.points.empty()) {
    return prev_module_output_.reference_path;
  }
  return reference_path;
}

std::optional<PathWithLaneId> NormalLaneChange::extendPath()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto path = status_.lane_change_path.path;

  auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  const auto & transient_data = common_data_ptr_->transient_data;

  const auto forward_path_length = getCommonParam().forward_path_length;

  if (
    (transient_data.target_lane_length - transient_data.target_lanes_ego_arc.length) >
    forward_path_length) {
    return std::nullopt;
  }
  const auto dist_to_end_of_path =
    lanelet::utils::getArcCoordinates(target_lanes, path.points.back().point.pose).length;

  if (common_data_ptr_->lanes_ptr->target_lane_in_goal_section) {
    const auto goal_pose = getRouteHandler()->getGoalPose();

    const auto dist_to_goal = lanelet::utils::getArcCoordinates(target_lanes, goal_pose).length;

    return getRouteHandler()->getCenterLinePath(target_lanes, dist_to_end_of_path, dist_to_goal);
  }

  lanelet::ConstLanelet next_lane;
  if (!getRouteHandler()->getNextLaneletWithinRoute(target_lanes.back(), &next_lane)) {
    return getRouteHandler()->getCenterLinePath(
      target_lanes, dist_to_end_of_path, transient_data.target_lane_length);
  }

  target_lanes.push_back(next_lane);

  const auto target_pose = std::invoke([&]() {
    const auto is_goal_in_next_lane = getRouteHandler()->isInGoalRouteSection(next_lane);
    if (is_goal_in_next_lane) {
      return getRouteHandler()->getGoalPose();
    }

    return utils::to_geom_msg_pose(next_lane.centerline2d().back(), next_lane);
  });

  const auto dist_to_target_pose =
    lanelet::utils::getArcCoordinates(target_lanes, target_pose).length;

  return getRouteHandler()->getCenterLinePath(
    target_lanes, dist_to_end_of_path, dist_to_target_pose);
}

void NormalLaneChange::resetParameters()
{
  current_lane_change_state_ = LaneChangeStates::Normal;
  status_ = LaneChangeStatus();
  lane_change_debug_.reset();

  RCLCPP_DEBUG(logger_, "reset all flags and debug information.");
}

TurnSignalInfo NormalLaneChange::updateOutputTurnSignal() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & current_lanes = get_current_lanes();
  const auto & shift_line = status_.lane_change_path.info.shift_line;
  const auto & shift_path = status_.lane_change_path.shifted_path;
  const auto current_shift_length = common_data_ptr_->transient_data.current_lanes_ego_arc.distance;
  constexpr bool is_driving_forward = true;
  // The getBehaviorTurnSignalInfo method expects the shifted line to be generated off of the ego's
  // current lane, lane change is different, so we set this flag to false.
  constexpr bool egos_lane_is_shifted = false;
  constexpr bool is_pull_out = false;
  constexpr bool is_lane_change = true;

  const auto [new_signal, is_ignore] = planner_data_->getBehaviorTurnSignalInfo(
    shift_path, shift_line, current_lanes, current_shift_length, is_driving_forward,
    egos_lane_is_shifted, is_pull_out, is_lane_change);
  return new_signal;
}

lanelet::ConstLanelets NormalLaneChange::get_lane_change_lanes(
  const lanelet::ConstLanelets & current_lanes) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (current_lanes.empty()) {
    return {};
  }
  // Get lane change lanes
  const auto & route_handler = getRouteHandler();

  const auto lane_change_lane =
    utils::lane_change::get_lane_change_target_lane(common_data_ptr_, current_lanes);

  if (!lane_change_lane) {
    return {};
  }

  const auto forward_length = std::invoke([&]() {
    const auto front_pose =
      utils::to_geom_msg_pose(lane_change_lane->centerline().front(), *lane_change_lane);
    const auto signed_distance = utils::getSignedDistance(front_pose, getEgoPose(), current_lanes);
    const auto forward_path_length = planner_data_->parameters.forward_path_length;
    return forward_path_length + std::max(signed_distance, 0.0);
  });

  return route_handler->getLaneletSequence(
    lane_change_lane.value(), getEgoPose(), 0.0, forward_length);
}

bool NormalLaneChange::hasFinishedLaneChange() const
{
  const auto & current_pose = getEgoPose();
  const auto & lane_change_end = status_.lane_change_path.info.shift_line.end;
  const auto & target_lanes = get_target_lanes();
  const double dist_to_lane_change_end =
    utils::getSignedDistance(current_pose, lane_change_end, target_lanes);

  const auto finish_judge_buffer = std::invoke([&]() {
    const double ego_velocity = getEgoVelocity();
    // If ego velocity is low, relax finish judge buffer
    if (std::abs(ego_velocity) < 1.0) {
      return 0.0;
    }
    return lane_change_parameters_->lane_change_finish_judge_buffer;
  });

  const auto has_passed_end_pose = dist_to_lane_change_end + finish_judge_buffer < 0.0;

  lane_change_debug_.distance_to_lane_change_finished =
    dist_to_lane_change_end + finish_judge_buffer;

  // after it stayed across the lanes the ego is behind its path sideways: only its place in the
  // lane counts
  if (has_passed_end_pose && !is_beside(lane_change::SidePlan::Beside::lanes)) {
    const auto & lanes_polygon = common_data_ptr_->lanes_polygon_ptr->target;
    return !boost::geometry::disjoint(
      lanes_polygon,
      lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(current_pose.position)));
  }
  const auto [th_lat, th_yaw] = finish_tolerance();

  const auto yaw_deviation_to_centerline =
    utils::lane_change::calc_angle_to_lanelet_segment(target_lanes, current_pose);

  if (yaw_deviation_to_centerline > th_yaw) {
    return false;
  }

  const auto & arc_length = common_data_ptr_->transient_data.target_lanes_ego_arc;
  const auto reach_target_lane = std::abs(arc_length.distance) < th_lat;

  lane_change_debug_.distance_to_lane_change_finished = arc_length.distance;

  return reach_target_lane;
}

bool NormalLaneChange::is_near_terminal() const
{
  if (!common_data_ptr_ || !common_data_ptr_->is_data_available()) {
    return true;
  }

  // TODO(Azu) fully change to transient data
  const auto & lc_param_ptr = common_data_ptr_->lc_param_ptr;
  const auto backward_buffer = calculation::calc_stopping_distance(lc_param_ptr);

  const auto current_min_dist_buffer = common_data_ptr_->transient_data.current_dist_buffer.min;
  const auto min_lc_dist_with_buffer = backward_buffer + current_min_dist_buffer;

  return common_data_ptr_->transient_data.dist_to_terminal_end < min_lc_dist_with_buffer;
}

bool NormalLaneChange::isEgoOnPreparePhase() const
{
  const auto & start_position = status_.lane_change_path.info.shift_line.start.position;
  const auto & path_points = status_.lane_change_path.path.points;
  return calcSignedArcLength(path_points, start_position, getEgoPosition()) < 0.0;
}

FilteredLanesObjects NormalLaneChange::filter_objects() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  auto objects = *planner_data_->dynamic_object;
  utils::path_safety_checker::filterObjectsByClass(
    objects, lane_change_parameters_->safety.target_object_types);

  if (objects.objects.empty()) {
    return {};
  }

  filterOncomingObjects(objects);

  if (objects.objects.empty()) {
    return {};
  }

  if (!common_data_ptr_->is_lanes_available()) {
    return {};
  }

  const auto & current_pose = common_data_ptr_->get_ego_pose();
  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;

  const auto & current_lanes_ref_path = common_data_ptr_->current_lanes_path;

  const auto & lanes_polygon = *common_data_ptr_->lanes_polygon_ptr;
  const auto dist_ego_to_current_lanes_center =
    lanelet::utils::getLateralDistanceToClosestLanelet(current_lanes, current_pose);

  FilteredLanesObjects filtered_objects;
  const auto reserve_size = objects.objects.size();
  filtered_objects.current_lane.reserve(reserve_size);
  auto & target_lane_leading = filtered_objects.target_lane_leading;
  target_lane_leading.stopped.reserve(reserve_size);
  target_lane_leading.moving.reserve(reserve_size);
  target_lane_leading.stopped_at_bound.reserve(reserve_size);
  filtered_objects.target_lane_trailing.reserve(reserve_size);
  filtered_objects.others.reserve(reserve_size);

  for (const auto & object : objects.objects) {
    auto ext_object =
      utils::lane_change::without_predicted_outlines(object, *lane_change_parameters_);
    const auto & ext_obj_pose = ext_object.initial_pose;
    ext_object.dist_from_ego = nero_mu::calcSignedArcLength(
      current_lanes_ref_path.points, current_pose.position, ext_obj_pose.position);

    const auto is_before_terminal =
      utils::lane_change::is_before_terminal(common_data_ptr_, current_lanes_ref_path, ext_object);

    const auto ego_object_proximity = utils::lane_change::calc_ego_object_proximity(
      common_data_ptr_, current_lanes_ref_path, ext_object);
    const bool ahead_of_ego = ego_object_proximity.is_ahead_of_ego;

    if (stands_beside_change(object)) {
      filtered_objects.others.push_back(ext_object);
      continue;
    }

    if (utils::lane_change::filter_target_lane_objects(
          common_data_ptr_, ext_object, dist_ego_to_current_lanes_center, ahead_of_ego,
          is_before_terminal, target_lane_leading, filtered_objects.target_lane_trailing,
          ego_object_proximity.is_overlapping())) {
      continue;
    }

    if (
      ahead_of_ego && is_before_terminal &&
      !boost::geometry::disjoint(ext_object.initial_polygon, lanes_polygon.current)) {
      // check only the objects that are in front of the ego vehicle
      filtered_objects.current_lane.push_back(ext_object);
      continue;
    }

    filtered_objects.others.push_back(ext_object);
  }

  const auto dist_comparator = [](const auto & obj1, const auto & obj2) {
    return obj1.dist_from_ego < obj2.dist_from_ego;
  };

  // There are no use cases for other lane objects yet, so to save some computation time, we dont
  // have to sort them.
  ranges::sort(filtered_objects.current_lane, dist_comparator);
  ranges::sort(target_lane_leading.stopped_at_bound, dist_comparator);
  ranges::sort(target_lane_leading.stopped, dist_comparator);
  ranges::sort(target_lane_leading.moving, dist_comparator);
  // farthest behind first; not `!dist_comparator`, which is no strict order
  ranges::sort(filtered_objects.target_lane_trailing, [](const auto & obj1, const auto & obj2) {
    return obj2.dist_from_ego < obj1.dist_from_ego;
  });

  lane_change_debug_.filtered_objects = filtered_objects;

  return filtered_objects;
}

void NormalLaneChange::filterOncomingObjects(PredictedObjects & objects) const
{
  // Only cars that drive: the heading of a person or of an unknown object says little, and a car
  // the tracker turned round for a moment creeps.
  const double driving = lane_change_parameters_->gap_decision.min_car_speed;
  const double turned = lane_change_parameters_->safety.collision_check.th_incoming_object_yaw;
  utils::path_safety_checker::filterObjects(objects, [&](const PredictedObject & object) {
    const auto & twist = object.kinematics.initial_twist_with_covariance.twist;
    return !utils::lane_change::is_vehicle(object) || std::abs(twist.linear.x) < driving ||
           !utils::path_safety_checker::isTargetObjectOncoming(
             getEgoPose(), object.kinematics.initial_pose_with_covariance.pose, turned);
  });
}

std::optional<PathWithLaneId> NormalLaneChange::compute_terminal_lane_change_path() const
{
  const auto & transient_data = common_data_ptr_->transient_data;
  const auto dist_to_terminal_start = transient_data.dist_to_terminal_start;
  const auto min_lc_velocity = lane_change_parameters_->trajectory.min_lane_changing_velocity;
  const auto current_velocity = getEgoVelocity();

  PathWithLaneId prepare_segment;
  try {
    if (!utils::lane_change::get_prepare_segment(
          common_data_ptr_, prev_module_output_.path, dist_to_terminal_start, prepare_segment,
          [](const auto &, double, double) {})) {
      RCLCPP_DEBUG(logger_, "failed to get valid prepare segment for terminal LC path");
      return std::nullopt;
    }
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(logger_, "failed to get terminal LC path: %s", e.what());
    return std::nullopt;
  }

  // t = 2 * d / (v1 + v2)
  const auto duration_to_lc_start =
    2.0 * dist_to_terminal_start / (current_velocity + min_lc_velocity);
  const auto lon_accel = std::invoke([&]() -> double {
    if (duration_to_lc_start < calculation::eps) {
      return 0.0;
    }
    return std::clamp(
      (min_lc_velocity - current_velocity) / duration_to_lc_start,
      lane_change_parameters_->trajectory.min_longitudinal_acc,
      lane_change_parameters_->trajectory.max_longitudinal_acc);
  });
  const auto vel_on_prep = current_velocity + lon_accel * duration_to_lc_start;
  const LaneChangePhaseMetrics prep_metric(
    duration_to_lc_start, dist_to_terminal_start, vel_on_prep, lon_accel, lon_accel, 0.0);

  if (terminal_lane_change_path_) {
    terminal_lane_change_path_->info.set_prepare(prep_metric);
    if (prepare_segment.points.empty()) {
      terminal_lane_change_path_->path = terminal_lane_change_path_->shifted_path.path;
      return terminal_lane_change_path_->path;
    }
    prepare_segment.points.pop_back();
    terminal_lane_change_path_->path =
      utils::combinePath(prepare_segment, terminal_lane_change_path_->shifted_path.path);
    return terminal_lane_change_path_->path;
  }

  const auto & lane_changing_start_pose = prepare_segment.points.back().point.pose;
  const auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  const auto shift_length =
    lanelet::utils::getLateralDistanceToClosestLanelet(target_lanes, lane_changing_start_pose);

  const auto dist_lc_start_to_end_of_lanes = calculation::calc_dist_from_pose_to_terminal_end(
    common_data_ptr_, common_data_ptr_->lanes_ptr->target_neighbor,
    prepare_segment.points.back().point.pose);

  const auto max_lane_changing_length = std::invoke([&]() {
    double max_length = transient_data.dist_to_terminal_end - prep_metric.length;
    return std::min(
      max_length, dist_lc_start_to_end_of_lanes - transient_data.next_dist_buffer.min);
  });

  const auto max_path_velocity = prepare_segment.points.back().point.longitudinal_velocity_mps;
  constexpr double lane_changing_lon_accel{0.0};
  const auto lane_changing_metrics = calculation::calc_shift_phase_metrics(
    common_data_ptr_, shift_length, prep_metric.velocity, max_path_velocity,
    lane_changing_lon_accel, max_lane_changing_length);

  const auto sorted_lane_ids = utils::lane_change::get_sorted_lane_ids(common_data_ptr_);

  LaneChangePath candidate_path;
  for (const auto & lc_metric : lane_changing_metrics) {
    try {
      candidate_path = utils::lane_change::get_candidate_path(
        common_data_ptr_, prep_metric, lc_metric, prepare_segment, sorted_lane_ids, shift_length);
    } catch (const std::exception & e) {
      continue;
    }
    terminal_lane_change_path_ = candidate_path;
    return candidate_path.path;
  }

  return std::nullopt;
}

bool NormalLaneChange::isValidPath(const PathWithLaneId & path) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & route_handler = planner_data_->route_handler;
  const auto & dp = planner_data_->drivable_area_expansion_parameters;

  // check lane departure
  const auto drivable_lanes = utils::lane_change::generateDrivableLanes(
    *route_handler, utils::extendLanes(route_handler, get_current_lanes()),
    utils::extendLanes(route_handler, get_target_lanes()));
  const auto expanded_lanes = utils::expandLanelets(
    drivable_lanes, dp.drivable_area_left_bound_offset, dp.drivable_area_right_bound_offset,
    dp.drivable_area_types_to_skip);

  const auto lanelets = utils::transformToLanelets(expanded_lanes);

  // check path points are in any lanelets
  for (const auto & point : path.points) {
    bool is_in_lanelet = false;
    for (const auto & lanelet : lanelets) {
      if (lanelet::utils::isInLanelet(point.point.pose, lanelet)) {
        is_in_lanelet = true;
        break;
      }
    }
    if (!is_in_lanelet) {
      return false;
    }
  }

  // check relative angle
  return utils::checkPathRelativeAngle(path, M_PI);
}

bool NormalLaneChange::is_ego_stuck() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & lc_param_ptr = common_data_ptr_->lc_param_ptr;

  if (std::abs(common_data_ptr_->get_ego_speed()) > lc_param_ptr->th_stop_velocity) {
    RCLCPP_DEBUG(logger_, "Ego is still moving, not in stuck");
    return false;
  }

  // Ego is just stopped, not sure it is in stuck yet.
  if (getStopTime() < lc_param_ptr->th_stop_time) {
    RCLCPP_DEBUG(logger_, "Ego is just stopped, counting for stuck judge... (%f)", getStopTime());
    return false;
  }

  // Check if any stationary object exist in obstacle_check_distance
  const auto & current_lanes_path = common_data_ptr_->current_lanes_path;
  const auto & ego_pose = common_data_ptr_->get_ego_pose();
  const auto rss_dist = calcRssDistance(
    0.0, lc_param_ptr->trajectory.min_lane_changing_velocity, lc_param_ptr->safety.rss_params);

  // It is difficult to define the detection range. If it is too short, the stuck will not be
  // determined, even though you are stuck by an obstacle. If it is too long,
  // the ego will be judged to be stuck by a distant vehicle, even though the ego is only
  // stopped at a traffic light. Essentially, the calculation should be based on the information of
  // the stop reason, but this is outside the scope of one module. I keep it as a TODO.
  constexpr auto detection_distance_margin = 10.0;
  const auto obstacle_check_distance = common_data_ptr_->transient_data.lane_changing_length.max +
                                       rss_dist + common_data_ptr_->bpp_param_ptr->base_link2front +
                                       detection_distance_margin;
  const auto has_object_blocking = std::any_of(
    filtered_objects_.current_lane.begin(), filtered_objects_.current_lane.end(),
    [&](const auto & object) {
      // Note: it needs chattering prevention.
      if (utils::lane_change::is_moving_object(common_data_ptr_, object)) {
        return false;
      }

      const auto ego_to_obj_dist =
        calcSignedArcLength(
          current_lanes_path.points, ego_pose.position, object.initial_pose.position) -
        obstacle_check_distance;
      return ego_to_obj_dist < 0.0;
    });

  lane_change_debug_.is_stuck = has_object_blocking;
  return has_object_blocking;
}

std::pair<double, double> NormalLaneChange::finish_tolerance() const
{
  // The next change to the same side leans on from the last plan. In a short stretch it may begin
  // while the robot still moves over; with road left the robot settles first, or both moves add up.
  const auto & p = *lane_change_parameters_;
  const auto & data = common_data_ptr_->transient_data;
  const double road_left = data.dist_to_target_end - data.next_dist_buffer.min;
  if (is_followed_by_change() && road_left < p.gentle_shape.min_room_before_next) {
    return {p.th_finish_before_next_lateral_diff, p.th_finish_before_next_yaw_diff};
  }
  return {p.th_finish_judge_lateral_diff, p.th_finish_judge_yaw_diff};
}

bool NormalLaneChange::is_followed_by_change() const
{
  constexpr double no_change = 1e6;  // [m]
  const auto & data = common_data_ptr_->transient_data;
  return data.current_dist_buffer.min < no_change && data.next_dist_buffer.min > calculation::eps;
}

void NormalLaneChange::updateStopTime()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto current_vel = getEgoVelocity();

  if (std::abs(current_vel) > lane_change_parameters_->th_stop_velocity) {
    stop_time_ = 0.0;
  } else {
    const double duration = stop_watch_.toc("stop_time");
    // clip stop time
    if (stop_time_ + duration * 0.001 > lane_change_parameters_->th_stop_time) {
      constexpr double eps = 0.1;
      stop_time_ = lane_change_parameters_->th_stop_time + eps;
    } else {
      stop_time_ += duration * 0.001;
    }
  }

  stop_watch_.tic("stop_time");
}

void NormalLaneChange::update_dist_from_intersection()
{
  auto & transient_data = common_data_ptr_->transient_data;
  const auto & route_handler_ptr = common_data_ptr_->route_handler_ptr;

  if (
    transient_data.in_intersection && transient_data.in_turn_direction_lane &&
    path_after_intersection_.empty()) {
    auto path_after_intersection = route_handler_ptr->getCenterLinePath(
      common_data_ptr_->lanes_ptr->target_neighbor, 0.0, std::numeric_limits<double>::max());
    path_after_intersection_ = std::move(path_after_intersection.points);
    transient_data.dist_from_prev_intersection = 0.0;
    return;
  }

  if (
    transient_data.in_intersection || transient_data.in_turn_direction_lane ||
    path_after_intersection_.empty()) {
    return;
  }

  const auto & path_points = path_after_intersection_;
  const auto & front_point = path_points.front().point.pose.position;
  const auto & ego_position = common_data_ptr_->get_ego_pose().position;
  transient_data.dist_from_prev_intersection =
    calcSignedArcLength(path_points, front_point, ego_position);

  if (
    transient_data.dist_from_prev_intersection >= 0.0 &&
    transient_data.dist_from_prev_intersection <=
      common_data_ptr_->lc_param_ptr->backward_length_from_intersection) {
    return;
  }

  path_after_intersection_.clear();
  transient_data.dist_from_prev_intersection = std::numeric_limits<double>::max();
}
}  // namespace autoware::behavior_path_planner
