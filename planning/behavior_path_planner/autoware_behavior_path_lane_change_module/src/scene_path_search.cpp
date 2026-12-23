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
// The search for a path into the target lane: the first one that is valid and clear is taken, so
// the order in which they are tried decides how the change is driven.

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/path.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"

#include <range/v3/algorithm.hpp>

#include <algorithm>
#include <limits>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace calculation = utils::lane_change::calculation;

namespace
{
/// [m] from the ego to where its lanes stop running side by side with the target lane. Beyond it
/// they may still touch, but the map allows no change there.
double distance_to_end_of_neighborhood(const lane_change::CommonData & data)
{
  constexpr double no_end = std::numeric_limits<double>::max();
  const auto & lanes = data.lanes_ptr->current;
  const auto graph = data.route_handler_ptr->getRoutingGraphPtr();
  if (!graph || lanes.empty()) return no_end;
  std::unordered_set<lanelet::Id> targets;
  for (const auto & lane : data.lanes_ptr->target) targets.insert(lane.id());

  const auto ego = data.transient_data.current_lanes_ego_arc.length;
  double end = 0.0;
  bool is_beside = false;
  for (const auto & lane : lanes) {
    const double start = end;
    end += lanelet::utils::getLaneletLength2d(lane);
    if (end <= ego) continue;
    const auto beside = data.direction == Direction::RIGHT ? graph->right(lane) : graph->left(lane);
    if (beside && targets.count(beside->id()) > 0) {
      is_beside = true;
    } else if (is_beside) {
      return start - ego;
    }
  }
  return no_end;
}
}  // namespace

std::vector<LaneChangePhaseMetrics> NormalLaneChange::get_prepare_metrics() const
{
  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  const auto current_velocity = getEgoVelocity();
  // set speed limit to be current path velocity;
  const auto max_path_velocity = common_data_ptr_->transient_data.current_path_velocity;

  const auto dist_to_target_start =
    calculation::calc_ego_dist_to_lanes_start(common_data_ptr_, current_lanes, target_lanes);
  return calculation::calc_prepare_phase_metrics(
    common_data_ptr_, current_velocity, max_path_velocity, dist_to_target_start,
    common_data_ptr_->transient_data.dist_to_terminal_start);
}

lane_change::GentleShapes NormalLaneChange::gentle_shapes(
  const double shift_length, const double velocity) const
{
  using lane_change::GentleShapes;
  // A gentle change stays on the line for longer: not close in front of somebody
  const auto & gentle = lane_change_parameters_->gentle_shape;
  const double rear = common_data_ptr_->bpp_param_ptr->vehicle_info.rear_overhang_m;
  const auto is_close_behind = [&](const auto & entry) {
    const auto & car = entry.second;
    const double gap = -rear - (car.x + 0.5 * car.length);
    return car.in_target_lane && car.x < 0.0 &&
           gap < std::max(gentle.min_gap_behind, gentle.min_time_behind * car.speed);
  };
  const auto & cars = memory_->gap_decision.filter().cars();
  // where the lane is hidden nobody knows who is close, and moving over is what uncovers it
  if (is_view_short() || ranges::any_of(cars, is_close_behind)) return GentleShapes::none;
  // and not where the road ends soon
  const double room = common_data_ptr_->transient_data.dist_to_terminal_start;
  if (!is_followed_by_change()) {
    return room >= gentle.min_room ? GentleShapes::all : GentleShapes::none;
  }
  if (room >= gentle.min_room_before_next) return GentleShapes::all;
  // a metre that this change takes is missing for the next one: only a small part of the road
  const double longer =
    calculation::calc_length_for_slow_shape(*lane_change_parameters_, shift_length, velocity);
  return longer <= gentle.max_share_before_next * room ? GentleShapes::slow : GentleShapes::none;
}

std::vector<LaneChangePhaseMetrics> NormalLaneChange::get_lane_changing_metrics(
  const PathWithLaneId & prep_segment, const LaneChangePhaseMetrics & prep_metric,
  const double shift_length, const double dist_to_reg_element,
  lane_change::MetricsDebug & debug_metrics) const
{
  const auto & transient_data = common_data_ptr_->transient_data;
  const auto dist_lc_start_to_end_of_lanes = calculation::calc_dist_from_pose_to_terminal_end(
    common_data_ptr_, common_data_ptr_->lanes_ptr->target_neighbor,
    prep_segment.points.back().point.pose);
  const auto dist_to_end_of_neighborhood = distance_to_end_of_neighborhood(*common_data_ptr_);

  const auto max_lane_changing_length = std::invoke([&]() {
    double max_length =
      transient_data.is_ego_near_current_terminal_start
        ? transient_data.dist_to_terminal_end - prep_metric.length
        : std::min(transient_data.dist_to_terminal_end, dist_to_reg_element) - prep_metric.length;
    max_length =
      std::min(max_length, dist_lc_start_to_end_of_lanes - transient_data.next_dist_buffer.min);
    return std::min(max_length, dist_to_end_of_neighborhood - prep_metric.length);
  });

  debug_metrics.max_lane_changing_length = max_lane_changing_length;
  const auto max_path_velocity = prep_segment.points.back().point.longitudinal_velocity_mps;
  auto metrics = calculation::calc_shift_phase_metrics(
    common_data_ptr_, shift_length, prep_metric.velocity, max_path_velocity,
    prep_metric.sampled_lon_accel, max_lane_changing_length,
    gentle_shapes(shift_length, prep_metric.velocity));

  // A steep change that only just fits before a junction, with a long way to go after it: change
  // there.
  const auto & gentle = lane_change_parameters_->gentle_shape;
  const auto early_end = std::min(dist_to_reg_element, dist_to_end_of_neighborhood);
  const auto is_cut_short = early_end < transient_data.dist_to_terminal_end &&
                            early_end - prep_metric.length <= max_lane_changing_length + 1e-3;
  if (
    is_cut_short && !transient_data.is_ego_near_current_terminal_start &&
    transient_data.dist_to_terminal_start - early_end >= gentle.min_room_after_junction) {
    const auto min_length =
      calculation::calc_length_for_heading(shift_length, gentle.max_heading_before_junction);
    metrics.erase(
      std::remove_if(
        metrics.begin(), metrics.end(),
        [&](const auto & metric) { return metric.length < min_length; }),
      metrics.end());
    if (metrics.empty()) decision_trace_.event("candidate", "too steep before the junction");
  }
  return metrics;
}

PathWithLaneId NormalLaneChange::path_without_stops() const
{
  return utils::lane_change::without_stops(
    prev_module_output_.path, prev_module_output_.reference_path);
}

bool NormalLaneChange::get_lane_change_paths(LaneChangePaths & candidate_paths) const
{
  lane_change_debug_.collision_check_objects.clear();
  lane_change_debug_.lane_change_metrics.clear();

  if (!common_data_ptr_->is_lanes_available()) {
    RCLCPP_WARN(logger_, "lanes are not available. Not expected.");
    return false;
  }

  if (common_data_ptr_->lanes_polygon_ptr->target_neighbor.empty()) {
    RCLCPP_WARN(logger_, "target_lane_neighbors_polygon_2d is empty. Not expected.");
    return false;
  }

  const auto target_objects = get_target_objects(filtered_objects_, get_current_lanes());
  const auto approach = path_without_stops();

  const auto prepare_phase_metrics = get_prepare_metrics();
  if (prepare_phase_metrics.empty()) {
    decision_trace_.event(
      "candidate", "no start fits between the begin of the target lane and the last place [m]", "",
      calculation::calc_ego_dist_to_lanes_start(
        common_data_ptr_, get_current_lanes(), get_target_lanes()),
      common_data_ptr_->transient_data.dist_to_terminal_start);
  }

  const auto sorted_lane_ids = utils::lane_change::get_sorted_lane_ids(common_data_ptr_);
  if (
    common_data_ptr_->lc_param_ptr->frenet.enable &&
    common_data_ptr_->transient_data.is_ego_near_current_terminal_start) {
    return get_path_using_frenet(
      approach, prepare_phase_metrics, target_objects, sorted_lane_ids, candidate_paths);
  }

  return get_path_using_path_shifter(
    approach, prepare_phase_metrics, target_objects, sorted_lane_ids, candidate_paths);
}

bool NormalLaneChange::get_path_using_frenet(
  const PathWithLaneId & approach, const std::vector<LaneChangePhaseMetrics> & prepare_metrics,
  const lane_change::TargetObjects & target_objects,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids,
  LaneChangePaths & candidate_paths) const
{
  stop_watch_.tic(__func__);
  constexpr auto found_safe_path = true;
  lane_change_debug_.frenet_states.clear();

  if (is_angled_into_turn() && !is_corner_clear()) {
    decision_trace_.event("candidate", "somebody is in the corner of the turn");
    return !found_safe_path;
  }

  const auto refused = [&](const std::string_view why, const double value, const double limit) {
    decision_trace_.event("candidate", why, "", value, limit);
  };

  // The candidates of one prepare phase after the other, the shortest first: to generate them is
  // what costs, and usually the first one is taken.
  for (const auto & prepare_metric : prepare_metrics) {
    const auto frenet_candidates =
      utils::lane_change::generate_frenet_candidates(
        common_data_ptr_, approach, {prepare_metric}, refused);
    RCLCPP_DEBUG(
      logger_, "Generated %lu candidate paths in %2.2f[us]", frenet_candidates.size(),
      stop_watch_.toc(__func__));

    for (const auto & frenet_candidate : frenet_candidates) {
      if (stop_watch_.toc(__func__) >= lane_change_parameters_->time_limit) {
        decision_trace_.event("candidate", "no time left for the search");
        return !found_safe_path;
      }

      lane_change_debug_.frenet_states.emplace_back(
        frenet_candidate.prepare_metric, frenet_candidate.lane_changing.sampling_parameter,
        frenet_candidate.max_lane_changing_length);

      std::optional<LaneChangePath> candidate_path_opt;
      try {
        candidate_path_opt = utils::lane_change::get_candidate_path(
          frenet_candidate, common_data_ptr_, sorted_lane_ids);
      } catch (const std::exception & e) {
        RCLCPP_DEBUG(logger_, "%s", e.what());
        decision_trace_.event("candidate", e.what());
      }

      if (!candidate_path_opt) {
        continue;
      }

      try {
        if (check_candidate_path_safety(*candidate_path_opt, target_objects)) {
          auto whole = *candidate_path_opt;
          utils::lane_change::append_target_ref_to_candidate(
            whole, common_data_ptr_->lc_param_ptr->frenet.th_curvature_smoothing);
          if (may_go_on_along(whole, target_objects)) {
            RCLCPP_DEBUG(
              logger_, "Found safe path. Total time: %2.2f[us]", stop_watch_.toc(__func__));
            candidate_paths.push_back(whole);
            return found_safe_path;
          }
        }
      } catch (const std::exception & e) {
        RCLCPP_DEBUG(logger_, "%s", e.what());
        decision_trace_.event("candidate", e.what());
      }

      // appending all paths affect performance
      if (candidate_paths.empty()) {
        candidate_paths.push_back(*candidate_path_opt);
      }
    }
  }

  RCLCPP_DEBUG(logger_, "No safe path. Total time: %2.2f[us]", stop_watch_.toc(__func__));
  return !found_safe_path;
}

bool NormalLaneChange::get_path_using_path_shifter(
  const PathWithLaneId & approach, const std::vector<LaneChangePhaseMetrics> & prepare_metrics,
  const lane_change::TargetObjects & target_objects,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids,
  LaneChangePaths & candidate_paths) const
{
  stop_watch_.tic(__func__);
  const auto & target_lanes = get_target_lanes();
  candidate_paths.reserve(
    prepare_metrics.size() * lane_change_parameters_->trajectory.lat_acc_sampling_num);

  const bool only_tl = getStopTime() >= lane_change_parameters_->th_stop_time;
  const auto dist_to_next_regulatory_element =
    utils::lane_change::get_distance_to_next_regulatory_element(common_data_ptr_, only_tl, only_tl);

  auto check_length_diff =
    [&](const double prep_length, const double lc_length, const bool check_lc) {
      if (candidate_paths.empty()) return true;

      const auto prep_diff = std::abs(candidate_paths.back().info.length.prepare - prep_length);
      if (prep_diff > lane_change_parameters_->trajectory.th_prepare_length_diff) return true;

      if (!check_lc) return false;

      const auto lc_diff = std::abs(candidate_paths.back().info.length.lane_changing - lc_length);
      return lc_diff > lane_change_parameters_->trajectory.th_lane_changing_length_diff;
    };

  const auto refused = [&](const std::string_view why, const double value, const double limit) {
    decision_trace_.event("candidate", why, "", value, limit);
  };

  for (const auto & prep_metric : prepare_metrics) {
    const auto debug_print = [&](const std::string & s) {
      RCLCPP_DEBUG(
        logger_, "%s | prep_time: %.5f | lon_acc: %.5f | prep_len: %.5f", s.c_str(),
        prep_metric.duration, prep_metric.actual_lon_accel, prep_metric.length);
    };

    if (!check_length_diff(prep_metric.length, 0.0, false)) {
      RCLCPP_DEBUG(logger_, "Skip: Change in prepare length is less than threshold.");
      continue;
    }

    PathWithLaneId prepare_segment;
    try {
      if (!utils::lane_change::get_prepare_segment(
            common_data_ptr_, approach, prep_metric.length, prepare_segment, refused)) {
        debug_print("Reject: failed to get valid prepare segment!");
        continue;
      }
    } catch (const std::exception & e) {
      debug_print(e.what());
      break;
    }

    debug_print("Prepare path satisfy constraints");

    const auto & lane_changing_start_pose = prepare_segment.points.back().point.pose;

    const auto shift_length =
      lanelet::utils::getLateralDistanceToClosestLanelet(target_lanes, lane_changing_start_pose);

    lane_change_debug_.lane_change_metrics.emplace_back();
    auto & debug_metrics = lane_change_debug_.lane_change_metrics.back();
    debug_metrics.prep_metric = prep_metric;
    debug_metrics.max_prepare_length = common_data_ptr_->transient_data.dist_to_terminal_start;
    const auto lane_changing_metrics = get_lane_changing_metrics(
      prepare_segment, prep_metric, shift_length, dist_to_next_regulatory_element, debug_metrics);

    // set_prepare_velocity must only be called after computing lane change metrics, as lane change
    // metrics rely on the prepare segment's original velocity as max_path_velocity.
    utils::lane_change::set_prepare_velocity(
      prepare_segment, common_data_ptr_->get_ego_speed(), prep_metric.velocity);

    for (const auto & lc_metric : lane_changing_metrics) {
      if (stop_watch_.toc(__func__) >= lane_change_parameters_->time_limit) {
        RCLCPP_DEBUG(logger_, "Time limit reached and no safe path was found.");
        decision_trace_.event("candidate", "no time left for the search");
        return false;
      }

      debug_metrics.lc_metrics.emplace_back(lc_metric, -1);

      const auto debug_print_lat = [&](const std::string & s) {
        RCLCPP_DEBUG(
          logger_, "%s | lc_time: %.5f | lon_acc: %.5f | lat_acc: %.5f | lc_len: %.5f", s.c_str(),
          lc_metric.duration, lc_metric.actual_lon_accel, lc_metric.lat_accel, lc_metric.length);
      };

      if (!check_length_diff(prep_metric.length, lc_metric.length, true)) {
        RCLCPP_DEBUG(logger_, "Skip: Change in lane changing length is less than threshold.");
        continue;
      }

      LaneChangePath candidate_path;
      try {
        candidate_path = utils::lane_change::get_candidate_path(
          common_data_ptr_, prep_metric, lc_metric, prepare_segment, sorted_lane_ids, shift_length);
      } catch (const std::exception & e) {
        debug_print_lat(std::string("Reject: ") + e.what());
        decision_trace_.event("candidate", e.what());
        continue;
      }

      candidate_paths.push_back(candidate_path);
      debug_metrics.lc_metrics.back().second = static_cast<int>(candidate_paths.size()) - 1;

      try {
        if (
          check_candidate_path_safety(candidate_path, target_objects) &&
          may_go_on_along(candidate_path, target_objects)) {
          debug_print_lat("ACCEPT!!!: it is valid and safe!");
          return true;
        }
      } catch (const std::exception & e) {
        debug_print_lat(std::string("Reject: ") + e.what());
        decision_trace_.event("candidate", e.what());
        return false;
      }

      debug_print_lat("Reject: sampled path is not safe.");
    }
  }

  RCLCPP_DEBUG(logger_, "No safety path found.");
  return false;
}
}  // namespace autoware::behavior_path_planner
