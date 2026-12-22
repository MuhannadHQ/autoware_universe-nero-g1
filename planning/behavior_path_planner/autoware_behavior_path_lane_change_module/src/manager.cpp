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

#include "autoware/behavior_path_lane_change_module/manager.hpp"

#include "autoware/behavior_path_lane_change_module/interface.hpp"
#include "autoware/behavior_path_lane_change_module/utils/tunable.hpp"
#include "autoware/interpolation/interpolation_utils.hpp"
#include "autoware_utils/ros/parameter.hpp"
#include "autoware_utils/ros/update_param.hpp"

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_array.hpp>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
using lane_change::load;
using lane_change::Tunable;

/// how a ramp goes sideways (decision/side_ramp.hpp)
void load_ramp(
  rclcpp::Node & node, const std::string & name, lane_change::decision::SideRampLimits & limits)
{
  load(
    node, {
            {name + ".lateral_acceleration", limits.lateral_acceleration, "m/s2", 0.05, 3.0,
             "the most the ramp accelerates sideways"},
            {name + ".lateral_jerk", limits.lateral_jerk, "m/s3", 0.05, 10.0,
             "the most the sideways acceleration of the ramp changes"},
            {name + ".mean_slope", limits.mean_slope, "m/m", 0.001, 1.0,
             "the most the whole ramp goes sideways per metre driven"},
            {name + ".min_length", limits.min_length, "m", 0.0, 50.0, "the shortest ramp"},
            {name + ".view_distance", limits.view_distance, "m", 0.0, 50.0,
             "the ramp starts so far ahead that the plan at this distance changes by view_step in "
             "a cycle"},
            {name + ".view_time", limits.view_time, "s", 0.0, 10.0,
             "the same distance as driving time, taken when that is farther than view_distance"},
            {name + ".view_step", limits.view_step, "m", 0.001, 1.0,
             "the most the plan at view_distance ahead may change in one cycle"},
          });
}

/// how firmly a running change goes back
void load_return(
  rclcpp::Node & node, const std::string & name, lane_change::decision::SideRampLimits & limits)
{
  load(
    node, {
            {name + ".lateral_acceleration", limits.lateral_acceleration, "m/s2", 0.05, 5.0,
             "the most the way back accelerates sideways"},
            {name + ".lateral_jerk", limits.lateral_jerk, "m/s3", 0.05, 20.0,
             "the most the sideways acceleration of the way back changes"},
            {name + ".min_duration", limits.min_duration, "s", 0.0, 20.0,
             "the way back takes at least this long"},
          });
}

void load_gap_parameters(rclcpp::Node & node, lane_change::decision::GapDecisionParameters & gap)
{
  load(
    node,
    {
      {"gap_decision.filter.window", gap.filter.window, "s", 0.2, 5.0,
       "speed, acceleration and side movement of a car come from this much history"},
      {"gap_decision.filter.lost_track_time", gap.filter.lost_track_time, "s", 0.0, 5.0,
       "a car whose track drops out is kept this long"},
      {"gap_decision.filter.settling_time", gap.filter.settling_time, "s", 0.0, 5.0,
       "the speed of a new car is not read as speeding up for this long"},
      {"gap_decision.start.follower_brake", gap.start_behind.brake, "m/s2", 0.1, 5.0,
       "to start, the car behind may have to brake this hard"},
      {"gap_decision.start.follower_reaction_time", gap.start_behind.reaction_time, "s", 0.0, 5.0,
       "to start, the car behind is taken to brake only after this time"},
      {"gap_decision.start.time_gap", gap.start_behind.time_gap, "s", 0.0, 5.0,
       "to start, the car behind has to end this far behind the robot"},
      {"gap_decision.start.ego_brake", gap.start_ahead.brake, "m/s2", 0.1, 5.0,
       "to start, the robot may have to brake this hard for the car ahead"},
      {"gap_decision.continue.follower_brake", gap.continue_behind.brake, "m/s2", 0.1, 8.0,
       "until the body is over the line, the car behind may have to brake this hard"},
      {"gap_decision.continue.follower_reaction_time", gap.continue_behind.reaction_time, "s", 0.0,
       5.0,
       "until the body is over the line, the car behind is taken to brake only after this time"},
      {"gap_decision.continue.time_gap", gap.continue_behind.time_gap, "s", 0.0, 5.0,
       "until the body is over the line, the car behind has to end this far behind the robot"},
      {"gap_decision.continue.ego_brake", gap.continue_ahead.brake, "m/s2", 0.1, 8.0,
       "until the body is over the line, the robot may have to brake this hard for the car ahead"},
      {"gap_decision.hard_brake", gap.hard_brake, "m/s2", 0.5, 10.0,
       "a car would have to brake more than this only to avoid a touch: take the change back at "
       "once"},
      {"gap_decision.safe_time", gap.safe_time, "s", 0.0, 5.0,
       "nothing in the way for this long: go"},
      {"gap_decision.unsafe_time", gap.unsafe_time, "s", 0.0, 5.0,
       "something in the way for this long: take the change back"},
      {"gap_decision.retry_time", gap.retry_time, "s", 0.0, 10.0,
       "for retry_within after a take-back, nothing may be in the way for this long before it goes "
       "again"},
      {"gap_decision.retry_within", gap.retry_within, "s", 0.0, 60.0,
       "retry_time counts for this long after a change was taken back"},
      {"gap_decision.pass_room", gap.pass_room, "m", 0.0, 2.0,
       "beside the robot: with less a car behind cannot pass, it is judged as one that follows"},
      {"gap_decision.moving_in.speed", gap.moving_in_speed, "m/s", 0.0, 3.0,
       "a car of another lane that moves sideways this fast may move into the target lane"},
      {"gap_decision.moving_in.look_ahead", gap.moving_in_look_ahead, "s", 0.0, 10.0,
       "a car that moves sideways counts when it is in the target lane within this time"},
      {"gap_decision.speeding_up.acceleration", gap.speeding_up_acceleration, "m/s2", 0.0, 5.0,
       "a car behind speeds up when it has more than this over the filter window"},
      {"gap_decision.speeding_up.speed_gain", gap.speeding_up_gain, "m/s", 0.0, 5.0,
       "a car behind speeds up when it gained more than this within the filter window"},
      {"gap_decision.speeding_up.arrival_time", gap.speeding_up_arrival_time, "s", 0.0, 30.0,
       "do not start when a car that speeds up is here within this time"},
    });
}

void load_waiting_parameters(rclcpp::Node & node, LaneChangeParameters & p)
{
  load(
    node,
    {
      {"start_zone.reserve", p.start_zone.reserve, "m", 0.0, 1000.0,
       "a change starts to wait so far before the lane leaves the route"},
      {"start_zone.per_change", p.start_zone.per_change, "m", 0.0, 1000.0,
       "the zone where a change starts to wait is this much longer for every change that is due"},
      {"start_zone.hysteresis", p.start_zone.hysteresis, "m", 0.0, 500.0,
       "a change that waits already is withdrawn only so much farther out"},

      {"waiting.horizon", p.waiting.horizon, "s", 1.0, 60.0, "gaps are looked for this far ahead"},
      {"waiting.min_speed", p.waiting.min_speed, "m/s", 0.0, 5.0,
       "it keeps rolling at least this fast up to the last place"},
      {"waiting.run_out_time", p.waiting.run_out_time, "s", 0.0, 60.0,
       "slower than its lane only when less than this is left to the last place"},
      {"waiting.another_gap", p.waiting.another_gap, "s", 0.0, 10.0,
       "another waiting speed has to lose this much less time"},
      {"waiting.acceleration", p.waiting.acceleration, "m/s2", 0.05, 3.0, "toward a waiting speed"},
      {"waiting.brake", p.waiting.brake, "m/s2", 0.05, 5.0,
       "down to a waiting speed, and to the stop at the last place"},
      {"waiting.pass_speed", p.waiting.pass_speed, "m/s", 0.0, 20.0,
       "the road goes on and no gap comes: the last place is passed at least this fast"},
      {"waiting.pass_brake", p.waiting.pass_brake, "m/s2", 0.05, 5.0, "down to pass_speed"},
      {"waiting.last_place.passer_time", p.waiting.passer_time, "s", 0.0, 60.0,
       "the road goes on: a gap that comes within this time is waited for at the last place"},
      {"waiting.last_place.max_stand", p.waiting.max_stand, "s", 0.0, 300.0,
       "the robot stands at the last place for at most this long"},
      {"waiting.last_place.stop_before", p.stop_before_last_place, "m", 0.0, 20.0,
       "the robot stands so far before the last place"},

      {"missed_change.goal_near", p.missed_goal_near, "m", 0.0, 1000.0,
       "no new route when the goal is so close after the end of the lane"},
      {"missed_change.max_wait", p.missed_max_wait, "s", 0.0, 60.0,
       "the longest wait for a car on the way back to the lane's centre before it asks for a new "
       "route"},

      {"lean.inside_line", p.lean.inside_line, "m", 0.0, 1.0,
       "the body stays so far inside the line of the target lane"},
      {"lean.max_offset", p.lean.max_offset, "m", 0.0, 3.0,
       "the farthest lean from the lane's centre: where the lane widens, its line runs away"},
      {"lean.side_room", p.lean.side_room, "m", 0.0, 3.0,
       "the lean is given back as far as it takes to leave a passing car this much room"},
      {"lean.look_ahead", p.lean.look_ahead, "s", 0.0, 30.0,
       "a car that is beside the robot within this time limits the lean"},
      {"lean.back_early", p.lean.back_early, "s", 0.0, 10.0,
       "the lean is back this long before the car is there"},
      {"lean.stay_back", p.lean.stay_back, "s", 0.0, 10.0,
       "the lean stays back this long after the car has gone"},
      {"lean.out_again_speed", p.lean.out_again_speed, "m/s", 0.01, 3.0,
       "so fast a lean that was given back may grow again"},
    });
  load_ramp(node, "lean.out", p.lean_out);
  load_ramp(node, "lean.back_for_car", p.lean_back);
}

/// What the classes in decision/ decide with.
void load_decision_parameters(rclcpp::Node & node, LaneChangeParameters & p)
{
  load_gap_parameters(node, p.gap_decision);
  p.across.gentle_brake = p.gap_decision.start_behind.brake;  // one measure, also over the line
  auto & angled = p.angled_change;
  load(
    node, {
            {"rear_view.hidden_speed", p.rear_view.hidden_speed, "m/s", 0.0, 40.0,
             "the speed of a car that is taken to come where the target lane is not seen"},
            {"rear_view.reaction_time", p.rear_view.reaction_time, "s", 0.0, 5.0,
             "the driver of a car that is not seen yet brakes after this time"},
            {"rear_view.brake", p.rear_view.brake, "m/s2", 0.1, 10.0,
             "the driver of a car that is not seen yet brakes this hard"},
            {"rear_view.time_gap", p.rear_view.time_gap, "s", 0.0, 5.0,
             "a car that is not seen yet has to end this far behind the robot"},
            {"hidden_lane.speed", p.hidden_lane_speed, "m/s", 0.1, 10.0,
             "so fast the robot moves out into a target lane that it does not see far enough back"},

            {"passing_car.side_room", p.across.side_room, "m", 0.0, 3.0,
             "the robot aims for this much room to a car that passes beside a running change"},
            {"passing_car.enough_room", p.across.enough_room, "m", 0.0, 3.0,
             "with this much room to a passing car the robot stays rather than goes back"},
            {"passing_car.least_room", p.across.least_room, "m", 0.0, 3.0,
             "with less room than this a car cannot pass"},
            {"passing_car.horizon", p.across.horizon, "s", 0.5, 30.0,
             "a car that passes is past the robot within this time"},

            {"standing_car_margin", p.standing_car_margin, "m", 0.0, 3.0,
             "least room from the change to a car standing in the robot's own lane"},
            {"parked_car_margin", p.parked_car_margin, "m", 0.0, 3.0,
             "least room from the way back to a parked car"},
            {"passed_object_margin", p.passed_object_margin, "m", 0.0, 3.0,
             "least room from the change to what stands in or beside the target lane"},

            {"angled_before_turn.inside_before", angled.inside_before, "m", 0.0, 20.0,
             "so far before the end of the lane the body is inside the target lane"},
            {"angled_before_turn.person_distance", angled.person_distance, "m", 0.0, 30.0,
             "a person or a bicycle so close to the turn or its crosswalk: not angled"},
            {"angled_before_turn.conflict_distance", angled.conflict_distance, "m", 0.0, 200.0,
             "a car so close on a lane that crosses or joins the turn: not angled"},
            {"angled_before_turn.queue_distance", angled.queue_distance, "m", 0.0, 200.0,
             "cars standing so close after the turn: not angled"},
          });
  load(
    node, "angled_before_turn.enable", angled.enable,
    "the last change before a turn may end angled toward it");
  load_ramp(node, "passing_car.finish", p.passing_car_finish);
  load_waiting_parameters(node, p);
  load_return(node, "cancel.gentle_return", p.cancel.gentle_return);
  load_return(node, "cancel.firm_return", p.cancel.firm_return);
}

/// The shape of a change where there is room, and where there is little.
void load_shape_parameters(rclcpp::Node & node, LaneChangeParameters & p)
{
  auto & gentle = p.gentle_shape;
  load(
    node,
    {
      {"gentle_shape.lateral_jerk", gentle.lateral_jerk, "m/s3", 0.05, 5.0,
       "how fast the sideways acceleration of a gentle change changes"},
      {"gentle_shape.min_lateral_acc", gentle.min_lateral_acc, "m/s2", 0.01, 3.0,
       "the least a gentle change accelerates sideways"},
      {"gentle_shape.max_lateral_acc", gentle.max_lateral_acc, "m/s2", 0.01, 3.0,
       "the most a gentle change accelerates sideways"},
      {"gentle_shape.min_room", gentle.min_room, "m", 0.0, 500.0,
       "with less than this to the last place where it can start, a change is not gentle"},
      {"gentle_shape.min_room_before_next", gentle.min_room_before_next, "m", 0.0, 500.0,
       "the same as min_room when another change follows"},
      {"gentle_shape.max_share_before_next", gentle.max_share_before_next, "share", 0.0, 1.0,
       "below min_room_before_next, the slowest gentle change may need this part of the room more"},
      {"gentle_shape.min_gap_behind", gentle.min_gap_behind, "m", 0.0, 200.0,
       "with a car behind closer than this a change is not gentle: it is on the line for longer"},
      {"gentle_shape.min_time_behind", gentle.min_time_behind, "s", 0.0, 30.0,
       "with a car behind that is here sooner than this a change is not gentle"},
      {"gentle_shape.max_heading_before_junction", gentle.max_heading_before_junction, "deg", 0.5,
       90.0, "in front of a junction it rather waits than changes steeper than this"},
      {"gentle_shape.min_room_after_junction", gentle.min_room_after_junction, "m", 0.0, 1000.0,
       "max_heading_before_junction counts when so much of the lane is left after the junction"},
      {"trajectory.slow_changing_velocity", p.slow_changing_velocity, "m/s", 0.1, 20.0,
       "the least speed of the changes of a stretch where two do not fit at the usual one"},
    });
  load(
    node, "gentle_shape.max_headings", gentle.max_headings, "deg", 0.5, 45.0,
    "angles of a gentle change to the lane, tried in this order");
}
}  // namespace

void LaneChangeModuleManager::init(rclcpp::Node * node)
{
  // init manager interface
  initInterface(node, {""});
  initParams(node);
  // the memory of the changes that the route asks for; the other types keep none here
  if (type_ == LaneChangeModuleType::NORMAL) {
    health_publisher_ = std::make_unique<lane_change::HealthPublisher>(
      *node, direction_ == Direction::LEFT ? "left" : "right", memory_);
  }
}

LCParamPtr LaneChangeModuleManager::set_params(rclcpp::Node * node, const std::string & node_name)
{
  using autoware_utils::get_or_declare_parameter;

  LaneChangeParameters p{};

  const auto parameter = [](std::string && name) { return "lane_change." + name; };

  // trajectory generation
  {
    p.trajectory.max_prepare_duration =
      get_or_declare_parameter<double>(*node, parameter("trajectory.max_prepare_duration"));
    p.trajectory.min_prepare_duration =
      get_or_declare_parameter<double>(*node, parameter("trajectory.min_prepare_duration"));
    p.trajectory.lateral_jerk =
      get_or_declare_parameter<double>(*node, parameter("trajectory.lateral_jerk"));
    p.trajectory.min_longitudinal_acc =
      get_or_declare_parameter<double>(*node, parameter("trajectory.min_longitudinal_acc"));
    p.trajectory.max_longitudinal_acc =
      get_or_declare_parameter<double>(*node, parameter("trajectory.max_longitudinal_acc"));
    p.trajectory.th_prepare_length_diff =
      get_or_declare_parameter<double>(*node, parameter("trajectory.th_prepare_length_diff"));
    p.trajectory.th_lane_changing_length_diff =
      get_or_declare_parameter<double>(*node, parameter("trajectory.th_lane_changing_length_diff"));
    p.trajectory.min_lane_changing_velocity =
      get_or_declare_parameter<double>(*node, parameter("trajectory.min_lane_changing_velocity"));
    p.trajectory.lane_changing_decel_factor =
      get_or_declare_parameter<double>(*node, parameter("trajectory.lane_changing_decel_factor"));
    p.trajectory.th_prepare_curvature =
      get_or_declare_parameter<double>(*node, parameter("trajectory.th_prepare_curvature"));
    p.trajectory.lon_acc_sampling_num =
      get_or_declare_parameter<int>(*node, parameter("trajectory.lon_acc_sampling_num"));
    p.trajectory.lat_acc_sampling_num =
      get_or_declare_parameter<int>(*node, parameter("trajectory.lat_acc_sampling_num"));

    const auto max_acc = get_or_declare_parameter<double>(*node, "normal.max_acc");
    p.trajectory.min_lane_changing_velocity = std::min(
      p.trajectory.min_lane_changing_velocity, max_acc * p.trajectory.max_prepare_duration);

    // validation of trajectory parameters
    if (p.trajectory.lon_acc_sampling_num < 1 || p.trajectory.lat_acc_sampling_num < 1) {
      RCLCPP_FATAL_STREAM(
        node->get_logger().get_child(node_name),
        "lane_change_sampling_num must be positive integer. Given longitudinal parameter: "
          << p.trajectory.lon_acc_sampling_num
          << "Given lateral parameter: " << p.trajectory.lat_acc_sampling_num << std::endl
          << "Terminating the program...");
      exit(EXIT_FAILURE);
    }

    // lateral acceleration map
    const auto lateral_acc_velocity = get_or_declare_parameter<std::vector<double>>(
      *node, parameter("lateral_acceleration.velocity"));
    const auto min_lateral_acc = get_or_declare_parameter<std::vector<double>>(
      *node, parameter("lateral_acceleration.min_values"));
    const auto max_lateral_acc = get_or_declare_parameter<std::vector<double>>(
      *node, parameter("lateral_acceleration.max_values"));
    if (
      lateral_acc_velocity.size() != min_lateral_acc.size() ||
      lateral_acc_velocity.size() != max_lateral_acc.size()) {
      RCLCPP_ERROR(
        node->get_logger().get_child(node_name),
        "Lane change lateral acceleration map has invalid size.");
      exit(EXIT_FAILURE);
    }
    for (size_t i = 0; i < lateral_acc_velocity.size(); ++i) {
      p.trajectory.lat_acc_map.add(
        lateral_acc_velocity.at(i), min_lateral_acc.at(i), max_lateral_acc.at(i));
    }
  }

  // turn signal
  p.min_length_for_turn_signal_activation =
    get_or_declare_parameter<double>(*node, parameter("min_length_for_turn_signal_activation"));

  // lane change regulations
  p.regulate_on_crosswalk =
    get_or_declare_parameter<bool>(*node, parameter("regulation.crosswalk"));
  p.regulate_on_intersection =
    get_or_declare_parameter<bool>(*node, parameter("regulation.intersection"));
  p.regulate_on_traffic_light =
    get_or_declare_parameter<bool>(*node, parameter("regulation.traffic_light"));

  // ego vehicle stuck detection
  p.th_stop_velocity =
    get_or_declare_parameter<double>(*node, parameter("stuck_detection.velocity"));
  p.th_stop_time = get_or_declare_parameter<double>(*node, parameter("stuck_detection.stop_time"));

  // safety
  {
    p.safety.enable_loose_check_for_cancel =
      get_or_declare_parameter<bool>(*node, parameter("safety_check.allow_loose_check_for_cancel"));
    p.safety.enable_target_lane_bound_check = get_or_declare_parameter<bool>(
      *node, parameter("safety_check.enable_target_lane_bound_check"));
    p.safety.th_stopped_object_velocity = get_or_declare_parameter<double>(
      *node, parameter("safety_check.stopped_object_velocity_threshold"));
    p.safety.lane_expansion_left_offset =
      get_or_declare_parameter<double>(*node, parameter("safety_check.lane_expansion.left_offset"));
    p.safety.lane_expansion_right_offset = get_or_declare_parameter<double>(
      *node, parameter("safety_check.lane_expansion.right_offset"));

    // collision check
    p.safety.collision_check.enable_for_prepare_phase_in_general_lanes =
      get_or_declare_parameter<bool>(
        *node, parameter("collision_check.enable_for_prepare_phase.general_lanes"));
    p.safety.collision_check.enable_for_prepare_phase_in_intersection =
      get_or_declare_parameter<bool>(
        *node, parameter("collision_check.enable_for_prepare_phase.intersection"));
    p.safety.collision_check.enable_for_prepare_phase_in_turns = get_or_declare_parameter<bool>(
      *node, parameter("collision_check.enable_for_prepare_phase.turns"));
    p.safety.collision_check.check_current_lane =
      get_or_declare_parameter<bool>(*node, parameter("collision_check.check_current_lanes"));
    p.safety.collision_check.check_other_lanes =
      get_or_declare_parameter<bool>(*node, parameter("collision_check.check_other_lanes"));
    p.safety.collision_check.use_all_predicted_paths =
      get_or_declare_parameter<bool>(*node, parameter("collision_check.use_all_predicted_paths"));
    p.safety.collision_check.prediction_time_resolution = get_or_declare_parameter<double>(
      *node, parameter("collision_check.prediction_time_resolution"));
    p.safety.collision_check.th_yaw_diff =
      get_or_declare_parameter<double>(*node, parameter("collision_check.yaw_diff_threshold"));
    p.safety.collision_check.th_incoming_object_yaw =
      get_or_declare_parameter<double>(*node, parameter("collision_check.th_incoming_object_yaw"));

    // rss check
    auto set_rss_params = [&](auto & params, const std::string & prefix) {
      params.longitudinal_distance_min_threshold = get_or_declare_parameter<double>(
        *node, parameter(prefix + ".longitudinal_distance_min_threshold"));
      params.longitudinal_velocity_delta_time = get_or_declare_parameter<double>(
        *node, parameter(prefix + ".longitudinal_velocity_delta_time"));
      params.front_vehicle_deceleration =
        get_or_declare_parameter<double>(*node, parameter(prefix + ".expected_front_deceleration"));
      params.rear_vehicle_deceleration =
        get_or_declare_parameter<double>(*node, parameter(prefix + ".expected_rear_deceleration"));
      params.rear_vehicle_reaction_time =
        get_or_declare_parameter<double>(*node, parameter(prefix + ".rear_vehicle_reaction_time"));
      params.rear_vehicle_safety_time_margin = get_or_declare_parameter<double>(
        *node, parameter(prefix + ".rear_vehicle_safety_time_margin"));
      params.lateral_distance_max_threshold = get_or_declare_parameter<double>(
        *node, parameter(prefix + ".lateral_distance_max_threshold"));
      params.extended_polygon_policy = get_or_declare_parameter<std::string>(
        *node, parameter(prefix + ".extended_polygon_policy"));
    };
    set_rss_params(p.safety.rss_params, "safety_check.execution");
    set_rss_params(p.safety.rss_params_for_parked, "safety_check.parked");
    set_rss_params(p.safety.rss_params_for_abort, "safety_check.cancel");
    set_rss_params(p.safety.rss_params_for_stuck, "safety_check.stuck");

    // target object types
    const std::string ns = "lane_change.target_object.";
    p.safety.target_object_types.check_car = get_or_declare_parameter<bool>(*node, ns + "car");
    p.safety.target_object_types.check_truck = get_or_declare_parameter<bool>(*node, ns + "truck");
    p.safety.target_object_types.check_bus = get_or_declare_parameter<bool>(*node, ns + "bus");
    p.safety.target_object_types.check_trailer =
      get_or_declare_parameter<bool>(*node, ns + "trailer");
    p.safety.target_object_types.check_unknown =
      get_or_declare_parameter<bool>(*node, ns + "unknown");
    p.safety.target_object_types.check_bicycle =
      get_or_declare_parameter<bool>(*node, ns + "bicycle");
    p.safety.target_object_types.check_motorcycle =
      get_or_declare_parameter<bool>(*node, ns + "motorcycle");
    p.safety.target_object_types.check_pedestrian =
      get_or_declare_parameter<bool>(*node, ns + "pedestrian");
  }

  // lane change parameters
  p.time_limit = get_or_declare_parameter<double>(*node, parameter("time_limit"));
  p.backward_lane_length =
    get_or_declare_parameter<double>(*node, parameter("backward_lane_length"));
  p.backward_length_buffer_for_end_of_lane =
    get_or_declare_parameter<double>(*node, parameter("backward_length_buffer_for_end_of_lane"));
  p.backward_length_buffer_for_blocking_object = get_or_declare_parameter<double>(
    *node, parameter("backward_length_buffer_for_blocking_object"));
  p.backward_length_from_intersection =
    get_or_declare_parameter<double>(*node, parameter("backward_length_from_intersection"));
  p.enable_stopped_vehicle_buffer =
    get_or_declare_parameter<bool>(*node, parameter("enable_stopped_vehicle_buffer"));

  if (p.backward_length_buffer_for_end_of_lane < 1.0) {
    RCLCPP_WARN_STREAM(
      node->get_logger().get_child(node_name),
      "Lane change buffer must be more than 1 meter. Modifying the buffer.");
  }

  // lane change delay
  p.delay.enable = get_or_declare_parameter<bool>(*node, parameter("delay_lane_change.enable"));
  p.delay.check_only_parked_vehicle =
    get_or_declare_parameter<bool>(*node, parameter("delay_lane_change.check_only_parked_vehicle"));
  p.delay.min_road_shoulder_width =
    get_or_declare_parameter<double>(*node, parameter("delay_lane_change.min_road_shoulder_width"));
  p.delay.th_parked_vehicle_shift_ratio = get_or_declare_parameter<double>(
    *node, parameter("delay_lane_change.th_parked_vehicle_shift_ratio"));

  // trajectory generation near terminal using frenet planner
  p.frenet.enable = get_or_declare_parameter<bool>(*node, parameter("frenet.enable"));
  p.frenet.th_yaw_diff_deg =
    get_or_declare_parameter<double>(*node, parameter("frenet.th_yaw_diff"));
  p.frenet.th_curvature_smoothing =
    get_or_declare_parameter<double>(*node, parameter("frenet.th_curvature_smoothing"));

  // lane change cancel
  p.cancel.enable_on_prepare_phase =
    get_or_declare_parameter<bool>(*node, parameter("cancel.enable_on_prepare_phase"));
  p.cancel.enable_on_lane_changing_phase =
    get_or_declare_parameter<bool>(*node, parameter("cancel.enable_on_lane_changing_phase"));
  p.cancel.delta_time = get_or_declare_parameter<double>(*node, parameter("cancel.delta_time"));
  p.cancel.duration = get_or_declare_parameter<double>(*node, parameter("cancel.duration"));
  p.cancel.deceleration_sampling_num =
    get_or_declare_parameter<int>(*node, parameter("cancel.deceleration_sampling_num"));

  // finish judge parameters
  p.lane_change_finish_judge_buffer =
    get_or_declare_parameter<double>(*node, parameter("lane_change_finish_judge_buffer"));
  p.th_finish_judge_lateral_diff =
    get_or_declare_parameter<double>(*node, parameter("finish_judge_lateral_threshold"));
  const auto finish_judge_lateral_angle_deviation =
    get_or_declare_parameter<double>(*node, parameter("finish_judge_lateral_angle_deviation"));
  p.th_finish_judge_yaw_diff = autoware_utils::deg2rad(finish_judge_lateral_angle_deviation);
  // the same two with another change to the same side due: it goes on from here
  double before_next_deviation = 3.0;  // [deg]
  load(
    *node,
    {
      {"finish_before_next_change.lateral_threshold", p.th_finish_before_next_lateral_diff, "m",
       0.01, 2.0, "so close to the centre of its lane another change to the same side may begin"},
      {"finish_before_next_change.lateral_angle_deviation", before_next_deviation, "deg", 0.1, 45.0,
       "at so small an angle to its lane another change to the same side may begin"},
    });
  p.th_finish_before_next_yaw_diff = autoware_utils::deg2rad(before_next_deviation);

  // debug marker
  p.publish_debug_marker = get_or_declare_parameter<bool>(*node, parameter("publish_debug_marker"));

  // one JSON line per cycle while a change waits or runs (utils/decision_trace.hpp)
  p.enable_decision_trace = true;
  load(
    *node, "decision_trace.enable", p.enable_decision_trace,
    "publishes the decision of every cycle on ~/debug/lane_change/decision_trace");
  p.decision_trace_publisher =
    node->create_publisher<autoware_internal_debug_msgs::msg::StringStamped>(
      "~/debug/lane_change/decision_trace", rclcpp::QoS(10));

  // the mission planner makes the route from the first pose through the others to the same goal
  p.new_route_publisher = node->create_publisher<geometry_msgs::msg::PoseArray>(
    "/planning/nero/lane_change_giveup", rclcpp::QoS(1).reliable());

  load_shape_parameters(*node, p);
  load_decision_parameters(*node, p);

  // terminal lane change path
  p.terminal_path.enable = get_or_declare_parameter<bool>(*node, parameter("terminal_path.enable"));
  p.terminal_path.disable_near_goal =
    get_or_declare_parameter<bool>(*node, parameter("terminal_path.disable_near_goal"));
  p.terminal_path.stop_at_boundary =
    get_or_declare_parameter<bool>(*node, parameter("terminal_path.stop_at_boundary"));

  // validation of safety check parameters
  // if loose check is not enabled, lane change module will keep on chattering and canceling, and
  // false positive situation might  occur
  if (!p.safety.enable_loose_check_for_cancel) {
    if (
      p.safety.rss_params.front_vehicle_deceleration >
        p.safety.rss_params_for_abort.front_vehicle_deceleration ||
      p.safety.rss_params.rear_vehicle_deceleration >
        p.safety.rss_params_for_abort.rear_vehicle_deceleration ||
      p.safety.rss_params.rear_vehicle_reaction_time >
        p.safety.rss_params_for_abort.rear_vehicle_reaction_time ||
      p.safety.rss_params.rear_vehicle_safety_time_margin >
        p.safety.rss_params_for_abort.rear_vehicle_safety_time_margin ||
      p.safety.rss_params.lateral_distance_max_threshold >
        p.safety.rss_params_for_abort.lateral_distance_max_threshold ||
      p.safety.rss_params.longitudinal_distance_min_threshold >
        p.safety.rss_params_for_abort.longitudinal_distance_min_threshold ||
      p.safety.rss_params.longitudinal_velocity_delta_time >
        p.safety.rss_params_for_abort.longitudinal_velocity_delta_time) {
      RCLCPP_FATAL_STREAM(
        node->get_logger().get_child(node_name),
        "abort parameter might be loose... Terminating the program...");
      exit(EXIT_FAILURE);
    }
  }
  if (p.cancel.delta_time < 1.0) {
    RCLCPP_WARN_STREAM(
      node->get_logger().get_child(node_name),
      "cancel.delta_time: " << p.cancel.delta_time
                            << ", is too short. This could cause a danger behavior.");
  }

  return std::make_shared<lane_change::Parameters>(p);
}

void LaneChangeModuleManager::initParams(rclcpp::Node * node)
{
  parameters_ = set_params(node, name());
}

std::unique_ptr<SceneModuleInterface> LaneChangeModuleManager::createNewSceneModuleInstance()
{
  auto lane_change =
    std::make_unique<NormalLaneChange>(parameters_, LaneChangeModuleType::NORMAL, direction_);
  lane_change->share_memory(memory_);
  return std::make_unique<LaneChangeInterface>(
    name_, *node_, parameters_, rtc_interface_ptr_map_,
    objects_of_interest_marker_interface_ptr_map_, planning_factor_interface_,
    std::move(lane_change));
}

void LaneChangeModuleManager::updateModuleParams(const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;

  auto p = parameters_;

  {
    const std::string ns = "lane_change.";
    auto time_limit = p->time_limit;
    update_param<double>(parameters, ns + "time_limit", time_limit);
    if (time_limit >= 10.0) {
      p->time_limit = time_limit;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "WARNING! Parameter 'time_limit' is not updated because the value (%.3f ms) is not valid, "
        "keep current value (%.3f ms)",
        time_limit, p->time_limit);
    }
    update_param<double>(parameters, ns + "backward_lane_length", p->backward_lane_length);
    update_param<double>(
      parameters, ns + "backward_length_buffer_for_end_of_lane",
      p->backward_length_buffer_for_end_of_lane);
    update_param<double>(
      parameters, ns + "backward_length_buffer_for_blocking_object",
      p->backward_length_buffer_for_blocking_object);
    update_param<double>(
      parameters, ns + "lane_change_finish_judge_buffer", p->lane_change_finish_judge_buffer);
    update_param<bool>(
      parameters, ns + "enable_stopped_vehicle_buffer", p->enable_stopped_vehicle_buffer);
    update_param<double>(
      parameters, ns + "finish_judge_lateral_threshold", p->th_finish_judge_lateral_diff);
    update_param<bool>(parameters, ns + "publish_debug_marker", p->publish_debug_marker);
    update_param<bool>(parameters, ns + "decision_trace.enable", p->enable_decision_trace);
    update_param<double>(
      parameters, ns + "min_length_for_turn_signal_activation",
      p->min_length_for_turn_signal_activation);
  }

  {
    const std::string ns = "lane_change.trajectory.";
    update_param<double>(
      parameters, ns + "max_prepare_duration", p->trajectory.max_prepare_duration);
    update_param<double>(
      parameters, ns + "min_prepare_duration", p->trajectory.min_prepare_duration);
    update_param<double>(parameters, ns + "lateral_jerk", p->trajectory.lateral_jerk);
    update_param<double>(
      parameters, ns + "min_lane_changing_velocity", p->trajectory.min_lane_changing_velocity);
    update_param<double>(
      parameters, ns + "min_longitudinal_acc", p->trajectory.min_longitudinal_acc);
    update_param<double>(
      parameters, ns + "max_longitudinal_acc", p->trajectory.max_longitudinal_acc);
    update_param<double>(
      parameters, ns + "lane_changing_decel_factor", p->trajectory.lane_changing_decel_factor);
    update_param<double>(
      parameters, ns + "th_prepare_curvature", p->trajectory.th_prepare_curvature);
    int longitudinal_acc_sampling_num = p->trajectory.lon_acc_sampling_num;
    update_param<int>(parameters, ns + "lon_acc_sampling_num", longitudinal_acc_sampling_num);
    if (longitudinal_acc_sampling_num > 0) {
      p->trajectory.lon_acc_sampling_num = longitudinal_acc_sampling_num;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "WARNING! Parameter 'lon_acc_sampling_num' is not updated because the value (%d) is not "
        "positive",
        longitudinal_acc_sampling_num);
    }

    int lateral_acc_sampling_num = p->trajectory.lat_acc_sampling_num;
    update_param<int>(parameters, ns + "lat_acc_sampling_num", lateral_acc_sampling_num);
    if (lateral_acc_sampling_num > 0) {
      p->trajectory.lat_acc_sampling_num = lateral_acc_sampling_num;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "WARNING! Parameter 'lat_acc_sampling_num' is not updated because the value (%d) is not "
        "positive",
        lateral_acc_sampling_num);
    }

    update_param<double>(
      parameters, ns + "th_prepare_length_diff", p->trajectory.th_prepare_length_diff);
    update_param<double>(
      parameters, ns + "th_lane_changing_length_diff", p->trajectory.th_lane_changing_length_diff);
  }

  {
    const std::string ns = "lane_change.frenet.";
    update_param<bool>(parameters, ns + "enable", p->frenet.enable);
    update_param<double>(parameters, ns + "th_yaw_diff", p->frenet.th_yaw_diff_deg);
    update_param<double>(
      parameters, ns + "th_curvature_smoothing", p->frenet.th_curvature_smoothing);
  }

  {
    const std::string ns = "lane_change.safety_check.lane_expansion.";
    update_param<double>(parameters, ns + "left_offset", p->safety.lane_expansion_left_offset);
    update_param<double>(parameters, ns + "right_offset", p->safety.lane_expansion_right_offset);
  }

  {
    const std::string ns = "lane_change.lateral_acceleration.";
    std::vector<double> velocity = p->trajectory.lat_acc_map.base_vel;
    std::vector<double> min_values = p->trajectory.lat_acc_map.base_min_acc;
    std::vector<double> max_values = p->trajectory.lat_acc_map.base_max_acc;

    update_param<std::vector<double>>(parameters, ns + "velocity", velocity);
    update_param<std::vector<double>>(parameters, ns + "min_values", min_values);
    update_param<std::vector<double>>(parameters, ns + "max_values", max_values);
    if (
      velocity.size() >= 2 && velocity.size() == min_values.size() &&
      velocity.size() == max_values.size()) {
      LateralAccelerationMap lat_acc_map;
      for (size_t i = 0; i < velocity.size(); ++i) {
        lat_acc_map.add(velocity.at(i), min_values.at(i), max_values.at(i));
      }
      p->trajectory.lat_acc_map = lat_acc_map;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Mismatched size for lateral acceleration. Expected size: %lu, but velocity: %lu, "
        "min_values: %lu, max_values: %lu",
        std::max(2ul, velocity.size()), velocity.size(), min_values.size(), max_values.size());
    }
  }

  {
    const std::string ns = "lane_change.collision_check.";
    update_param<bool>(
      parameters, ns + "enable_for_prepare_phase.general_lanes",
      p->safety.collision_check.enable_for_prepare_phase_in_general_lanes);
    update_param<bool>(
      parameters, ns + "enable_for_prepare_phase.intersection",
      p->safety.collision_check.enable_for_prepare_phase_in_intersection);
    update_param<bool>(
      parameters, ns + "enable_for_prepare_phase.turns",
      p->safety.collision_check.enable_for_prepare_phase_in_turns);
    update_param<bool>(
      parameters, ns + "check_current_lanes", p->safety.collision_check.check_current_lane);
    update_param<bool>(
      parameters, ns + "check_other_lanes", p->safety.collision_check.check_other_lanes);
    update_param<bool>(
      parameters, ns + "use_all_predicted_paths",
      p->safety.collision_check.use_all_predicted_paths);
    update_param<double>(
      parameters, ns + "prediction_time_resolution",
      p->safety.collision_check.prediction_time_resolution);
    update_param<double>(
      parameters, ns + "yaw_diff_threshold", p->safety.collision_check.th_yaw_diff);

    auto th_incoming_object_yaw = p->safety.collision_check.th_incoming_object_yaw;
    update_param<double>(parameters, ns + "th_incoming_object_yaw", th_incoming_object_yaw);
    if (th_incoming_object_yaw >= M_PI_2) {
      p->safety.collision_check.th_incoming_object_yaw = th_incoming_object_yaw;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "The value of th_incoming_object_yaw (%.3f rad) is less than the minimum possible value "
        "(%.3f "
        "rad).",
        th_incoming_object_yaw, M_PI_2);
    }
  }

  {
    const std::string ns = "lane_change.target_object.";
    update_param<bool>(parameters, ns + "car", p->safety.target_object_types.check_car);
    update_param<bool>(parameters, ns + "truck", p->safety.target_object_types.check_truck);
    update_param<bool>(parameters, ns + "bus", p->safety.target_object_types.check_bus);
    update_param<bool>(parameters, ns + "trailer", p->safety.target_object_types.check_trailer);
    update_param<bool>(parameters, ns + "unknown", p->safety.target_object_types.check_unknown);
    update_param<bool>(parameters, ns + "bicycle", p->safety.target_object_types.check_bicycle);
    update_param<bool>(
      parameters, ns + "motorcycle", p->safety.target_object_types.check_motorcycle);
    update_param<bool>(
      parameters, ns + "pedestrian", p->safety.target_object_types.check_pedestrian);
  }

  {
    const std::string ns = "lane_change.regulation.";
    update_param<bool>(parameters, ns + "crosswalk", p->regulate_on_crosswalk);
    update_param<bool>(parameters, ns + "intersection", p->regulate_on_intersection);
    update_param<bool>(parameters, ns + "traffic_light", p->regulate_on_traffic_light);
  }

  {
    const std::string ns = "lane_change.stuck_detection.";
    update_param<double>(parameters, ns + "velocity", p->th_stop_velocity);
    update_param<double>(parameters, ns + "stop_time", p->th_stop_time);
  }

  auto update_rss_params = [&parameters, this](const std::string & prefix, auto & params) {
    using autoware_utils::update_param;
    update_param<double>(
      parameters, prefix + "longitudinal_distance_min_threshold",
      params.longitudinal_distance_min_threshold);
    update_param<double>(
      parameters, prefix + "longitudinal_velocity_delta_time",
      params.longitudinal_velocity_delta_time);
    update_param<double>(
      parameters, prefix + "expected_front_deceleration", params.front_vehicle_deceleration);
    update_param<double>(
      parameters, prefix + "expected_rear_deceleration", params.rear_vehicle_deceleration);
    update_param<double>(
      parameters, prefix + "rear_vehicle_reaction_time", params.rear_vehicle_reaction_time);
    update_param<double>(
      parameters, prefix + "rear_vehicle_safety_time_margin",
      params.rear_vehicle_safety_time_margin);
    update_param<double>(
      parameters, prefix + "lateral_distance_max_threshold", params.lateral_distance_max_threshold);

    auto extended_polygon_policy = params.extended_polygon_policy;
    update_param<std::string>(
      parameters, prefix + "extended_polygon_policy", extended_polygon_policy);
    if (extended_polygon_policy == "rectangle" || extended_polygon_policy == "along_path") {
      params.extended_polygon_policy = extended_polygon_policy;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Policy %s not supported or there's typo. Make sure you choose either 'rectangle' or "
        "'along_path'",
        extended_polygon_policy.c_str());
    }
  };

  update_rss_params("lane_change.safety_check.execution.", p->safety.rss_params);
  update_rss_params("lane_change.safety_check.parked.", p->safety.rss_params_for_parked);
  update_rss_params("lane_change.safety_check.cancel.", p->safety.rss_params_for_abort);
  update_rss_params("lane_change.safety_check.stuck.", p->safety.rss_params_for_stuck);

  {
    const std::string ns = "lane_change.delay_lane_change.";
    update_param<bool>(parameters, ns + "enable", p->delay.enable);
    update_param<bool>(
      parameters, ns + "check_only_parked_vehicle", p->delay.check_only_parked_vehicle);
    update_param<double>(
      parameters, ns + "min_road_shoulder_width", p->delay.min_road_shoulder_width);
    update_param<double>(
      parameters, ns + "th_parked_vehicle_shift_ratio", p->delay.th_parked_vehicle_shift_ratio);
  }

  {
    const std::string ns = "lane_change.terminal_path.";
    update_param<bool>(parameters, ns + "enable", p->terminal_path.enable);
    update_param<bool>(parameters, ns + "disable_near_goal", p->terminal_path.disable_near_goal);
    update_param<bool>(parameters, ns + "stop_at_boundary", p->terminal_path.stop_at_boundary);
  }

  {
    const std::string ns = "lane_change.cancel.";
    bool enable_on_prepare_phase = p->cancel.enable_on_prepare_phase;
    update_param<bool>(parameters, ns + "enable_on_prepare_phase", enable_on_prepare_phase);
    if (!enable_on_prepare_phase) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "WARNING! Lane Change cancel function is disabled.");
      p->cancel.enable_on_prepare_phase = enable_on_prepare_phase;
    }

    bool enable_on_lane_changing_phase = p->cancel.enable_on_lane_changing_phase;
    update_param<bool>(
      parameters, ns + "enable_on_lane_changing_phase", enable_on_lane_changing_phase);
    if (!enable_on_lane_changing_phase) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "WARNING! Lane Change abort function is disabled.");
      p->cancel.enable_on_lane_changing_phase = enable_on_lane_changing_phase;
    }

    int deceleration_sampling_num = p->cancel.deceleration_sampling_num;
    update_param<int>(parameters, ns + "deceleration_sampling_num", deceleration_sampling_num);
    if (deceleration_sampling_num > 0) {
      p->cancel.deceleration_sampling_num = deceleration_sampling_num;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Parameter 'deceleration_sampling_num' is not updated because the value (%d) is not "
        "positive",
        deceleration_sampling_num);
    }

    update_param<double>(parameters, ns + "delta_time", p->cancel.delta_time);
    update_param<double>(parameters, ns + "duration", p->cancel.duration);
  }

  std::for_each(observers_.begin(), observers_.end(), [&p](const auto & observer) {
    if (!observer.expired()) observer.lock()->updateModuleParams(p);
  });
}

}  // namespace autoware::behavior_path_planner

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::behavior_path_planner::LaneChangeRightModuleManager,
  autoware::behavior_path_planner::SceneModuleManagerInterface)
PLUGINLIB_EXPORT_CLASS(
  autoware::behavior_path_planner::LaneChangeLeftModuleManager,
  autoware::behavior_path_planner::SceneModuleManagerInterface)
