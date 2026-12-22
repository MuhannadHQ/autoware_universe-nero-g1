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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__STRUCTS__CHANGE_MEMORY_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__STRUCTS__CHANGE_MEMORY_HPP_

#include "autoware/behavior_path_lane_change_module/decision/gap_decision.hpp"
#include "autoware/behavior_path_lane_change_module/decision/lean.hpp"
#include "autoware/behavior_path_lane_change_module/decision/side_ramp.hpp"
#include "autoware/behavior_path_lane_change_module/decision/wait_plan.hpp"
#include "autoware/behavior_path_lane_change_module/utils/change_log.hpp"
#include "autoware/behavior_path_lane_change_module/utils/decision_trace.hpp"

#include <rclcpp/time.hpp>

#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <memory>
#include <optional>

namespace autoware::behavior_path_planner::lane_change
{
/// The one sideways plan: a ramp beside a path, kept from cycle to cycle (scene_side_plan.cpp).
struct SidePlan
{
  enum class Beside {
    own_path,     ///< the path of the module before: the lean, and the way back to it
    change_path,  ///< the path of the change: what is left of the plan before it
    lanes,        ///< counted across the lanes: it stays there, or finishes from there
  };
  decision::SideRamp ramp;
  Beside beside{Beside::own_path};
  std::optional<rclcpp::Time> last_time;  ///< the cycle that moved it on last
  std::optional<rclcpp::Time> used_time;  ///< the last cycle whose plan had it
  /// how firmly it goes back after a change was given up, until it has reached the lean
  std::optional<decision::SideRampLimits> way_back;
};

/// What has to outlive a module instance: a cancel or another module's approval makes a new one.
/// The module manager owns it, one per direction.
struct ChangeMemory
{
  double station{0.0};  ///< [m] driven: the axis of the ramp and of the stop place
  std::optional<geometry_msgs::msg::Point> station_position;
  std::optional<rclcpp::Time> station_time;
  SidePlan side_plan;
  trace::Approach approach;  ///< what held the change on the way to its last place
  ChangeLog change_log;      ///< tells and counts every step of the changes to this side
  std::optional<double> drove_itself;  ///< [s] the last cycle in which nobody had taken over
  std::optional<rclcpp::Time> running_time;  ///< a change to this side runs in this cycle
  decision::LeanLevel lean_level;
  decision::GapDecision gap_decision;
  decision::WaitPlanner wait_planner;
  std::optional<double> ego_lateral;  ///< [m] in the target lane's frame, of the last cycle
  /// The path this module put out last. The next one starts on it, not on the planner's final path:
  /// a shift that a later module adds would come back as the lane change's own and grow.
  std::shared_ptr<const autoware_internal_planning_msgs::msg::PathWithLaneId> last_path;
  std::optional<rclcpp::Time> last_path_time;
  /// A stretch too short for its changes at the usual speed. They end at the same place.
  struct Stretch
  {
    double end_x{0.0};
    double end_y{0.0};
    double used{0.0};  ///< [s]
  };
  std::optional<Stretch> slow_stretch;
};
}  // namespace autoware::behavior_path_planner::lane_change

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__STRUCTS__CHANGE_MEMORY_HPP_
