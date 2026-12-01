// Copyright 2025 TIER IV, Inc. All rights reserved.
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

#include "run_out_module.hpp"

#include "collision.hpp"
#include "debug.hpp"
#include "decision.hpp"
#include "footprints.hpp"
#include "map_data.hpp"
#include "nero_debug.hpp"
#include "objects_filtering.hpp"
#include "parameters.hpp"
#include "slowdown.hpp"
#include "types.hpp"

#include <autoware/interpolation/linear_interpolation.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware/objects_of_interest_marker_interface/marker_data.hpp>
#include <autoware/universe_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/published_time_publisher.hpp>
#include <rclcpp/duration.hpp>

#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::motion_velocity_planner
{

using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

void RunOutModule::init_parameters(rclcpp::Node & node)
{
  params_.initialize(node, ns_);
}

void RunOutModule::update_parameters(const std::vector<rclcpp::Parameter> & parameters)
{
  params_.update(parameters, ns_);
}

void RunOutModule::init(rclcpp::Node & node, const std::string & module_name)
{
  diagnostic_updater_.emplace(&node);
  module_name_ = module_name;
  logger_ = node.get_logger().get_child(module_name_);
  clock_ = node.get_clock();

  debug_publisher_ =
    node.create_publisher<visualization_msgs::msg::MarkerArray>("~/" + ns_ + "/debug_markers", 1);
  virtual_wall_publisher_ =
    node.create_publisher<visualization_msgs::msg::MarkerArray>("~/" + ns_ + "/virtual_walls", 1);
  // NERO port (autoware_core 1.1.0): no per-module debug trajectory (upstream's node fills
  // debug_trajectory_publisher_, the car's interface and node do not have it).
  timekeeper_publisher_ = node.create_publisher<autoware::universe_utils::ProcessingTimeDetail>(
    "~/" + ns_ + "/processing_time_detail_ms", 1);
  time_keeper_ = std::make_shared<autoware::universe_utils::TimeKeeper>(timekeeper_publisher_);

  init_parameters(node);
  diagnostic_updater_->setHardwareID(ns_);
  diagnostic_updater_->add(
    "unavoidable_" + ns_ + "_collision", this, &RunOutModule::update_unfeasible_stop_status);

  objects_of_interest_marker_interface_ = std::make_unique<
    autoware::objects_of_interest_marker_interface::ObjectsOfInterestMarkerInterface>(&node, ns_);
  planning_factor_interface_ =
    std::make_unique<autoware::planning_factor_interface::PlanningFactorInterface>(&node, ns_);

  // NERO port: optional text log, read once at start (unset = silent)
  nero_debug_level_ = run_out::nero_debug::read_level_from_env();
  nero_motion_params_ = run_out::nero_motion::read_from_env();
  nero_brake_params_ = run_out::nero_motion::read_brake_from_env();
  if (nero_brake_params_.enabled) {
    RCLCPP_INFO(
      logger_, "[NERO_MVRO] brake-stop rule on (NERO_MVRO_BRAKE_STOP): decel >= %.2f m/s2, margin %.2f m",
      nero_brake_params_.min_decel, nero_brake_params_.margin_m);
  }
  if (const char * e = std::getenv("NERO_MVRO_PASS_AHEAD"); e != nullptr && e[0] != '\0') {
    RCLCPP_INFO(
      logger_,
      "[NERO_MVRO] pass-ahead rule on (NERO_MVRO_PASS_AHEAD): no slowdown when ego leaves the object's path "
      ">= %.2f s before it enters",
      std::atof(e));
  }
  if (std::getenv("NERO_MVRO_PRIORITY_UNSIGNED") != nullptr) {
    nero_priority_.params = run_out::nero_priority::read_from_env();
    if (nero_priority_.params.on) {
      RCLCPP_INFO(
        logger_,
        "[NERO_MVRO] priority_unsigned rule on (NERO_MVRO_PRIORITY_UNSIGNED): an oncoming left turn into ego's right-turn "
        "exit at an unsigned junction is no collision until the car shows its turn (TURN %.1f s %.0f deg x%d hold %.1f s, "
        "EARLY %s, SWING %.0f deg, launch, committed)",
        nero_priority_.params.win_s, nero_priority_.params.dev_deg, nero_priority_.params.n_cycles,
        nero_priority_.params.hold_s, nero_priority_.params.early ? "on" : "off", nero_priority_.params.swing_deg);
    } else if (!nero_priority_.params.why_off.empty()) {
      RCLCPP_WARN(
        logger_, "[NERO_MVRO] priority_unsigned rule OFF although NERO_MVRO_PRIORITY_UNSIGNED is set: %s",
        nero_priority_.params.why_off.c_str());
    }
  }
  if (nero_motion_params_.enabled) {
    RCLCPP_INFO(
      logger_, "[NERO_MVRO] motion check on (NERO_MVRO_MOTION_CHECK): window %.2f s, ratio %.2f",
      nero_motion_params_.window_s, nero_motion_params_.ratio);
  }
  if (nero_debug_level_ > 0) {
    RCLCPP_INFO(
      logger_, "[NERO_MVRO] debug log on (NERO_MV_RUN_OUT_DEBUG=%d), parameters under '%s.'",
      nero_debug_level_, ns_.c_str());
  }
}

double calculate_keep_stop_distance_range(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & trajectory,
  const run_out::Parameters & params)
{
  std::vector<double> times = {0.0};
  std::vector<double> arc_lengths = {0.0};
  for (auto i = 1UL; i < trajectory.size(); ++i) {
    const auto t = rclcpp::Duration(trajectory[i].time_from_start).seconds();
    if (times.back() >= t) {
      // we skip trajectory points where the predicted time decreases to avoid interpolation errors
      continue;
    }
    const auto arc_length_delta = universe_utils::calcDistance2d(trajectory[i - 1], trajectory[i]);
    times.push_back(t);
    arc_lengths.push_back(arc_lengths.back() + arc_length_delta);
  }
  if (params.keep_stop_condition_time > times.back()) {
    return arc_lengths.back();
  }
  return autoware::interpolation::lerp(times, arc_lengths, params.keep_stop_condition_time) +
         params.keep_stop_condition_distance;
}

void RunOutModule::update_unfeasible_stop_status(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (unfeasible_stop_deceleration_.has_value()) {
    const std::string error_msg = "[MvRunOut]: Unfeasible stop";
    const auto diag_level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    stat.summary(diag_level, error_msg);
  } else {
    const std::string error_msg = "[MvRunOut]: Nominal";
    const auto diag_level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    stat.summary(diag_level, error_msg);
  }
  stat.addf("Unfeasible deceleration", "%2.2f", unfeasible_stop_deceleration_.value_or(0.0));
  unfeasible_stop_deceleration_.reset();
}

void RunOutModule::add_planning_factors(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & trajectory,
  const run_out::RunOutResult & result,
  const std::unordered_map<std::string, autoware_internal_planning_msgs::msg::SafetyFactor> &
    safety_factor_per_object)
{
  if (trajectory.empty()) {
    return;
  }
  for (auto i = 0UL; i < result.velocity_planning_result.slowdown_intervals.size(); ++i) {
    const auto & slowdown = result.velocity_planning_result.slowdown_intervals[i];
    const auto length = motion_utils::calcSignedArcLength(trajectory, 0, slowdown.from);
    const auto wall_pose = motion_utils::calcInterpolatedPose(trajectory, length);
    autoware_internal_planning_msgs::msg::SafetyFactorArray safety_array;
    safety_array.is_safe = false;
    if (safety_factor_per_object.count(result.slowdown_objects[i]) > 0UL) {
      safety_array.factors = {safety_factor_per_object.at(result.slowdown_objects[i])};
    }
    planning_factor_interface_->add(
      trajectory, trajectory.front().pose, wall_pose, PlanningFactor::SLOW_DOWN, safety_array, true,
      slowdown.velocity);
  }
  for (auto i = 0UL; i < result.velocity_planning_result.stop_points.size(); ++i) {
    const auto length = motion_utils::calcSignedArcLength(
      trajectory, 0, result.velocity_planning_result.stop_points.at(i));
    const auto wall_pose = motion_utils::calcInterpolatedPose(trajectory, length);
    autoware_internal_planning_msgs::msg::SafetyFactorArray safety_array;
    safety_array.is_safe = false;
    if (safety_factor_per_object.count(result.stop_objects[i]) > 0UL) {
      safety_array.factors = {safety_factor_per_object.at(result.stop_objects[i])};
    }
    planning_factor_interface_->add(
      trajectory, trajectory.front().pose, wall_pose, PlanningFactor::STOP, safety_array, true,
      0.0);
  }
}

VelocityPlanningResult RunOutModule::plan(
  [[maybe_unused]] const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> &,
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & smoothed_trajectory_points,
  const std::shared_ptr<const PlannerData> planner_data)
{
  const auto now = clock_->now();
  time_keeper_->start_track("plan()");
  time_keeper_->start_track("calc_ego_footprint()");
  const auto ego_footprint = calculate_trajectory_corner_footprint(
    smoothed_trajectory_points, planner_data->vehicle_info_, params_);
  time_keeper_->end_track("calc_ego_footprint()");
  time_keeper_->start_track("filter_objects()");
  const auto filtering_data = run_out::calculate_filtering_data(
    planner_data->route_handler->getLaneletMapPtr(), ego_footprint, planner_data->objects, params_);
  std::vector<run_out::SkippedObject> nero_skipped_objects;  // NERO debug only
  auto filtered_objects = run_out::prepare_dynamic_objects(
    planner_data->objects, ego_footprint, decisions_tracker_, filtering_data, params_,
    nero_debug_level_ > 0 ? &nero_skipped_objects : nullptr);
  if (nero_motion_params_.enabled || nero_brake_params_.enabled) {
    nero_motion_history_.update(planner_data->objects, now.seconds(), nero_motion_params_.window_s);
  }
  if (nero_motion_params_.enabled) {
    // NERO rule (nero_motion.hpp): drop a vehicle whose own position does not confirm its reported
    // motion, unless it is already a target (last decision a stop or a collision)
    std::vector<run_out::Object> kept;
    kept.reserve(filtered_objects.size());
    for (auto & o : filtered_objects) {
      const auto prev = decisions_tracker_.get(o.uuid);
      const bool prev_target =
        prev && !prev->decisions.empty() &&
        (prev->decisions.back().type == run_out::stop ||
         (prev->decisions.back().collision.has_value() &&
          prev->decisions.back().collision->type == run_out::collision));
      const auto v = nero_motion_history_.check(o.uuid, *o.object, nero_motion_params_);
      if (prev_target || v.moves) {
        kept.push_back(std::move(o));
        continue;
      }
      if (nero_debug_level_ > 0) {
        RCLCPP_INFO(
          logger_,
          "[NERO_MVRO] obj=%s ignored=no_motion span=%.2f along=%.2f expect=%.2f (ratio %.2f)",
          o.uuid.substr(0, 8).c_str(), v.span_s, v.along_m, v.expect_m, nero_motion_params_.ratio);
      }
    }
    filtered_objects = std::move(kept);
  }
  time_keeper_->end_track("filter_objects()");
  time_keeper_->start_track("calc_collisions()");
  params_.ignore_collision_conditions.if_ego_arrives_first_and_cannot_stop
    .calculated_stop_time_limit =
    planner_data->current_odometry.twist.twist.linear.x /
    params_.ignore_collision_conditions.if_ego_arrives_first_and_cannot_stop.deceleration_limit;
  run_out::calculate_collisions(
    filtered_objects, ego_footprint, filtering_data,
    planner_data->vehicle_info_.max_longitudinal_offset_m, params_);
  if (nero_brake_params_.enabled) {
    // NERO rule NERO_MVRO_BRAKE_STOP (nero_motion.hpp): a vehicle braking to a stop before the overlap
    for (auto & o : filtered_objects) {
      const auto decel = nero_motion_history_.deceleration(o.uuid, 0.8 * nero_motion_params_.window_s);
      if (!decel || *decel < nero_brake_params_.min_decel) {
        continue;
      }
      const auto & tw = o.object->predicted_object.kinematics.initial_twist_with_covariance.twist.linear;
      const double v = std::hypot(tw.x, tw.y);
      const double stop_dist = v * v / (2.0 * *decel);
      for (auto & c : o.collisions) {
        if (c.type != run_out::collision) {
          continue;
        }
        const double dist_to_overlap = v * std::max(0.0, c.object_time_interval.from);
        if (stop_dist + nero_brake_params_.margin_m < dist_to_overlap) {
          c.type = run_out::no_collision;
          c.explanation += " NERO: braking at " + std::to_string(*decel) + " m/s2, stops in " +
                           std::to_string(stop_dist) + " m before the overlap at " +
                           std::to_string(dist_to_overlap) + " m";
        }
      }
    }
  }
  if (nero_priority_.params.on) {
    // NERO rule NERO_MVRO_PRIORITY_UNSIGNED (nero_priority.hpp): at an unsigned junction, a vehicle's collision on its
    // predicted LEFT turn into ego's right-turn exit is no collision while the car has not started that turn
    nero_priority_.update(*planner_data);
    const auto junctions = nero_priority_.junctions_ahead(*planner_data, smoothed_trajectory_points, logger_);
    if (junctions.empty() && nero_debug_level_ > 0) {
      for (auto & o : filtered_objects) {
        for (auto & c : o.collisions) {
          if (c.type == run_out::collision) c.nero_note = "priority_unsigned: no junction ahead";
        }
      }
    }
    if (!junctions.empty()) {
      using autoware_perception_msgs::msg::ObjectClassification;
      for (auto & o : filtered_objects) {
        if (
          o.label != ObjectClassification::CAR && o.label != ObjectClassification::TRUCK &&
          o.label != ObjectClassification::BUS && o.label != ObjectClassification::TRAILER &&
          o.label != ObjectClassification::MOTORCYCLE) {
          continue;  // vehicles only (UNKNOWN, bicycles, pedestrians untouched)
        }
        // judge the car every cycle for every left turn one of its predicted paths runs through (collision or not): its
        // evidence and the hold after it must not depend on whether this cycle's own collision test found an overlap
        std::vector<const run_out::nero_priority::LeftTurn *> path_turn(o.predicted_path_footprints.size(), nullptr);
        std::vector<std::pair<const run_out::nero_priority::LeftTurn *, run_out::nero_priority::Verdict>> verdicts;
        for (size_t i = 0; i < o.predicted_path_footprints.size(); ++i) {
          path_turn[i] = nero_priority_.left_turn_of_path(junctions, o.predicted_path_footprints[i]);
          if (path_turn[i] == nullptr) continue;
          const bool judged = std::any_of(
            verdicts.begin(), verdicts.end(), [&](const auto & v) { return v.first == path_turn[i]; });
          if (judged) continue;
          auto v = nero_priority_.judge(o.object->predicted_object, *path_turn[i]);
          nero_priority_.apply_hold(o.uuid, *path_turn[i], v);
          nero_priority_.log_change(logger_, o.uuid, *path_turn[i], v);
          verdicts.emplace_back(path_turn[i], v);
        }
        for (auto & c : o.collisions) {
          if (c.type != run_out::collision || c.nero_path_idx < 0) {
            continue;
          }
          const auto idx = static_cast<size_t>(c.nero_path_idx);
          if (idx >= path_turn.size()) {
            continue;
          }
          const auto * turn = path_turn[idx];
          if (turn == nullptr) {
            if (nero_debug_level_ > 0) {
              c.nero_note = "priority_unsigned: path " + std::to_string(idx) + " not through a yielding left turn (" +
                            nero_priority_.path_miss_str(junctions, o.predicted_path_footprints[idx]) + ")";
            }
            continue;
          }
          const auto & verdict =
            std::find_if(verdicts.begin(), verdicts.end(), [&](const auto & v) { return v.first == turn; })->second;
          c.nero_note = "priority_unsigned turn " + std::to_string(turn->ll.id()) + ": " + verdict.why;
          if (verdict.yielding) {
            // no slowdown / stop, but the collision keeps counting for the stop's on-time buffer (decision.cpp); a stop
            // already decided for this car keeps its own keep-stop rules (no collision, as NERO_MVRO_BRAKE_STOP does)
            const auto prev = decisions_tracker_.get(o.uuid);
            const bool stopping = prev && !prev->decisions.empty() && prev->decisions.back().type == run_out::stop;
            if (stopping) {
              c.type = run_out::no_collision;
            } else {
              c.nero_yield = true;
            }
          }
        }
      }
    }
  }
  time_keeper_->end_track("calc_collisions()");
  time_keeper_->start_track("calc_decisions()");
  const auto keep_stop_distance_range =
    calculate_keep_stop_distance_range(smoothed_trajectory_points, params_);
  const auto safety_factor_per_object = run_out::calculate_decisions(
    decisions_tracker_, filtered_objects, now, keep_stop_distance_range, params_);
  for (const auto & obj : filtered_objects) {
    if (!decisions_tracker_.get(obj.uuid)) {
      continue;
    }
    auto color = objects_of_interest_marker_interface::ColorName::GREEN;
    if (decisions_tracker_.get(obj.uuid)->decisions.back().type == run_out::stop) {
      color = objects_of_interest_marker_interface::ColorName::RED;
    }
    if (decisions_tracker_.get(obj.uuid)->decisions.back().type == run_out::slowdown) {
      color = objects_of_interest_marker_interface::ColorName::AMBER;
    }
    objects_of_interest_marker_interface_->insertObjectData(
      obj.object->predicted_object.kinematics.initial_pose_with_covariance.pose,
      obj.object->predicted_object.shape, color);
  }
  time_keeper_->end_track("calc_decisions()");
  time_keeper_->start_track("calc_slowdowns()");
  const auto result = run_out::calculate_slowdowns(
    decisions_tracker_, smoothed_trajectory_points,
    planner_data->current_odometry.twist.twist.linear.x, unfeasible_stop_deceleration_, params_);
  // NERO debug only: copy before the diagnostic update resets it
  const auto nero_unfeasible_stop_deceleration = unfeasible_stop_deceleration_;
  diagnostic_updater_->force_update();
  time_keeper_->end_track("calc_slowdowns()");

  time_keeper_->start_track("publish_debug()");
  virtual_wall_marker_creator.add_virtual_walls(
    run_out::create_virtual_walls(
      result.velocity_planning_result, smoothed_trajectory_points,
      planner_data->vehicle_info_.max_longitudinal_offset_m));
  virtual_wall_publisher_->publish(virtual_wall_marker_creator.create_markers(now));
  add_planning_factors(smoothed_trajectory_points, result, safety_factor_per_object);
  if (debug_publisher_->get_subscription_count() > 0) {
    const auto & filtering_data_to_publish =
      filtering_data[run_out::Parameters::string_to_label(params_.debug.object_label)];
    debug_publisher_->publish(
      run_out::make_debug_markers(
        ego_footprint, filtered_objects, decisions_tracker_, smoothed_trajectory_points,
        filtering_data_to_publish, params_));
  }
  objects_of_interest_marker_interface_->publishMarkerArray();
  if (nero_debug_level_ > 0) {
    run_out::nero_debug::log_cycle(
      logger_, nero_debug_level_, planner_data->objects.size(), filtered_objects,
      nero_skipped_objects, decisions_tracker_, result, ego_footprint, smoothed_trajectory_points,
      *planner_data, nero_unfeasible_stop_deceleration, params_);
  }
  time_keeper_->end_track("publish_debug()");

  time_keeper_->end_track("plan()");

  return result.velocity_planning_result;
}

}  // namespace autoware::motion_velocity_planner

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::motion_velocity_planner::RunOutModule,
  autoware::motion_velocity_planner::PluginModuleInterface)
