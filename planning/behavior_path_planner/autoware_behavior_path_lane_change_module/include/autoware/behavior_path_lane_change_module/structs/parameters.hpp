// Copyright 2024 TIER IV, Inc.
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

#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__STRUCTS__PARAMETERS_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__STRUCTS__PARAMETERS_HPP_

#include "autoware/behavior_path_lane_change_module/decision/angled_change.hpp"
#include "autoware/behavior_path_lane_change_module/decision/gap_decision.hpp"
#include "autoware/behavior_path_lane_change_module/decision/lean.hpp"
#include "autoware/behavior_path_lane_change_module/decision/across.hpp"
#include "autoware/behavior_path_lane_change_module/decision/rear_view.hpp"
#include "autoware/behavior_path_lane_change_module/decision/side_ramp.hpp"
#include "autoware/behavior_path_lane_change_module/decision/start_zone.hpp"
#include "autoware/behavior_path_lane_change_module/decision/wait_plan.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/path_safety_checker_parameters.hpp"

#include <autoware/interpolation/linear_interpolation.hpp>
#include <autoware_utils/math/unit_conversion.hpp>
#include <rclcpp/publisher.hpp>

#include <autoware_internal_debug_msgs/msg/string_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>

#include <utility>
#include <vector>

namespace autoware::behavior_path_planner::lane_change
{
using utils::path_safety_checker::ObjectTypesToCheck;
using utils::path_safety_checker::RSSparams;

struct LateralAccelerationMap
{
  std::vector<double> base_vel;
  std::vector<double> base_min_acc;
  std::vector<double> base_max_acc;

  void add(const double velocity, const double min_acc, const double max_acc)
  {
    if (base_vel.size() != base_min_acc.size() || base_vel.size() != base_max_acc.size()) {
      return;
    }

    size_t idx = 0;
    for (size_t i = 0; i < base_vel.size(); ++i) {
      if (velocity < base_vel.at(i)) {
        break;
      }
      idx = i + 1;
    }

    base_vel.insert(base_vel.begin() + idx, velocity);
    base_min_acc.insert(base_min_acc.begin() + idx, min_acc);
    base_max_acc.insert(base_max_acc.begin() + idx, max_acc);
  }

  std::pair<double, double> find(const double velocity) const
  {
    if (!base_vel.empty() && velocity < base_vel.front()) {
      return std::make_pair(base_min_acc.front(), base_max_acc.front());
    }
    if (!base_vel.empty() && velocity > base_vel.back()) {
      return std::make_pair(base_min_acc.back(), base_max_acc.back());
    }

    const double min_acc = autoware::interpolation::lerp(base_vel, base_min_acc, velocity);
    const double max_acc = autoware::interpolation::lerp(base_vel, base_max_acc, velocity);

    return std::make_pair(min_acc, max_acc);
  }
};

struct CancelParameters
{
  bool enable_on_prepare_phase{true};
  bool enable_on_lane_changing_phase{false};
  double delta_time{1.0};
  double duration{5.0};

  int deceleration_sampling_num{5};

  // the way back to the lean; the firm one when the body is over the line, or would come over it
  decision::SideRampLimits gentle_return{0.8, 2.0, 0.2, 4.0, 2.5, 0.0, 0.04, 0.0};
  decision::SideRampLimits firm_return{1.5, 4.0, 0.2, 4.0, 1.5, 0.0, 0.04, 0.0};
};

struct CollisionCheckParameters
{
  bool enable_for_prepare_phase_in_general_lanes{false};
  bool enable_for_prepare_phase_in_intersection{true};
  bool enable_for_prepare_phase_in_turns{true};
  bool check_current_lane{true};
  bool check_other_lanes{true};
  bool use_all_predicted_paths{false};
  double th_incoming_object_yaw{2.3562};
  double th_yaw_diff{3.1416};
  double prediction_time_resolution{0.5};
};

struct SafetyParameters
{
  bool enable_loose_check_for_cancel{true};
  bool enable_target_lane_bound_check{true};
  double th_stopped_object_velocity{0.1};
  double lane_expansion_left_offset{0.0};
  double lane_expansion_right_offset{0.0};
  RSSparams rss_params{};
  RSSparams rss_params_for_parked{};
  RSSparams rss_params_for_abort{};
  RSSparams rss_params_for_stuck{};
  ObjectTypesToCheck target_object_types{};
  CollisionCheckParameters collision_check{};
};

struct FrenetPlannerParameters
{
  bool enable{true};
  double th_yaw_diff_deg{10.0};
  double th_curvature_smoothing{0.1};
};

struct TrajectoryParameters
{
  double max_prepare_duration{4.0};
  double min_prepare_duration{1.0};
  double lateral_jerk{0.5};
  double min_longitudinal_acc{-1.0};
  double max_longitudinal_acc{1.0};
  double th_prepare_length_diff{0.5};
  double th_lane_changing_length_diff{0.5};
  double min_lane_changing_velocity{5.6};
  double lane_changing_decel_factor{0.5};
  double th_prepare_curvature{0.03};
  int lon_acc_sampling_num{10};
  int lat_acc_sampling_num{10};
  LateralAccelerationMap lat_acc_map{};
};

/// How a change moves over when there is room for it: slowly, and at a small angle to the lane.
struct GentleShapeParameters
{
  double lateral_jerk{0.5};                                     // [m/s3]
  double min_lateral_acc{0.3};                                  // [m/s2]
  double max_lateral_acc{0.6};                                  // [m/s2]
  std::vector<double> max_headings{5.0, 7.0, 9.0, 12.0, 14.0};  // [deg] tried in this order
  double min_room{10.0};  // [m] to the last place to start: less, and the short shape is taken
  double min_room_before_next{
    40.0};  // [m] the same when another change follows. With less room ...
  double max_share_before_next{0.2};  // ... the slow shape may take this part of it more
  double min_gap_behind{20.0};        // [m] to a car behind, and
  double min_time_behind{4.0};  // [s] at its speed: the gentle shape stays on the line for longer
  double max_heading_before_junction{14.0};  // [deg] rather wait than change steeper than this ...
  double min_room_after_junction{60.0};      // [m] ... when so much is left after the junction
};

/// The gentle shapes that come before the usual ones.
enum class GentleShapes {
  none,
  slow,  ///< only the one that moves over as slowly as a gentle change may, at any angle
  all,
};

struct DelayParameters
{
  bool enable{true};
  bool check_only_parked_vehicle{false};
  double min_road_shoulder_width{0.5};
  double th_parked_vehicle_shift_ratio{0.6};
};

struct TerminalPathParameters
{
  bool enable{false};
  bool disable_near_goal{false};
  bool stop_at_boundary{false};
};

struct Parameters
{
  TrajectoryParameters trajectory{};
  SafetyParameters safety{};
  CancelParameters cancel{};
  DelayParameters delay{};
  TerminalPathParameters terminal_path{};
  FrenetPlannerParameters frenet{};
  GentleShapeParameters gentle_shape{};

  // lane change parameters
  double time_limit{50.0};
  double backward_lane_length{200.0};
  double backward_length_buffer_for_end_of_lane{0.0};
  double backward_length_buffer_for_blocking_object{0.0};
  double backward_length_from_intersection{5.0};
  bool enable_stopped_vehicle_buffer{false};

  // parked vehicle
  double object_check_min_road_shoulder_width{0.5};
  double th_object_shiftable_ratio{0.6};

  // turn signal
  double min_length_for_turn_signal_activation{10.0};

  // regulatory elements
  bool regulate_on_crosswalk{false};
  bool regulate_on_intersection{false};
  bool regulate_on_traffic_light{false};

  // ego vehicle stuck detection
  double th_stop_velocity{0.1};
  double th_stop_time{3.0};

  // finish judge parameter
  double lane_change_finish_judge_buffer{3.0};
  double th_finish_judge_lateral_diff{0.2};
  double th_finish_judge_yaw_diff{autoware_utils::deg2rad(3.0)};
  double th_finish_before_next_lateral_diff{0.3};
  double th_finish_before_next_yaw_diff{autoware_utils::deg2rad(3.0)};

  // debug marker
  bool publish_debug_marker{false};

  decision::GapDecisionParameters gap_decision{};
  decision::RearViewParameters rear_view{};
  decision::AcrossParameters across{};
  decision::SideRampLimits passing_car_finish{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0};
  decision::WaitPlanParameters waiting{};
  double stop_before_last_place{
    2.5};  // [m] the waiting stop is so far before the last place to start
  decision::StartZoneParameters start_zone{};
  decision::AngledChangeParameters angled_change{};
  double missed_goal_near{100.0};  // [m] a goal so close after the lane's end: no new route
  double missed_max_wait{8.0};  // [s] for a car on the way back, before the new route is asked for
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr new_route_publisher{};
  double hidden_lane_speed{1.5};  // [m/s] of a change that starts while the lane is hidden
  double standing_car_margin{
    0.3};  // [m] from the path of a change to a car standing in the own lane
  double parked_car_margin{0.15};  // [m] from the way back to a parked car
  double passed_object_margin{
    1.0};  // [m] from the change to what stands in or beside the target lane
  double slow_changing_velocity{1.4};  // [m/s] where two changes do not fit at the usual speed

  // the lean while a change waits: how the plan moves there, and back for a car alongside
  decision::LeanParameters lean{};
  decision::SideRampLimits lean_out{};
  decision::SideRampLimits lean_back{0.8, 3.0, 0.2, 4.0, 0.0, 0.0, 0.04, 0.0};

  // decision trace (utils/decision_trace.hpp): one JSON line per cycle while a lane change waits or
  // runs
  bool enable_decision_trace{false};
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::StringStamped>::SharedPtr
    decision_trace_publisher{};
};

}  // namespace autoware::behavior_path_planner::lane_change

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__STRUCTS__PARAMETERS_HPP_
