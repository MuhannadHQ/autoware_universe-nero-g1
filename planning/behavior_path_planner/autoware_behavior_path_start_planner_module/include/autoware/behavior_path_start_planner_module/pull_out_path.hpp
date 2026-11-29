// Copyright 2021 Tier IV, Inc.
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

#ifndef AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__PULL_OUT_PATH_HPP_
#define AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__PULL_OUT_PATH_HPP_

#include "autoware/behavior_path_planner_common/utils/path_shifter/path_shifter.hpp"

#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>

#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
using autoware_internal_planning_msgs::msg::PathWithLaneId;
// joinrest: NERO_SP_HOLD_BESIDE - what a "hold, then join" path was built from (shift_pull_out.cpp), kept with the path so
// that the hold can be extended while the robot drives it
struct NeroHoldPlan
{
  std::shared_ptr<const PathWithLaneId> ref{};       // the lane centre line (resampled) the path follows
  std::shared_ptr<const std::vector<double>> arc{};  // arc length of its points
  double s_ego{0.0};   // the stand's arc length on it = the origin of the distances below
  double d0{0.0};      // the robot's offset at the stand [m, + left]
  double tan0{0.0};    // tan(the robot's heading to the lane)
  double Ls{0.0};      // the settle onto the hold line: length and quintic (a, b)
  double a{0.0};
  double b{0.0};
  double dh{0.0};      // the hold line's offset [m, + left]
  double H{0.0};       // the join begins here
  double Dv{0.0};      // the join's length
  double q{0.0};       // the join's start curvature term
  double road_velocity{0.0};
  bool terminal_is_goal{false};
  double join_worst{0.0};  // the nearest the plain join would have come to a standing object [m]
};
struct PullOutPath
{
  std::vector<PathWithLaneId> partial_paths{};
  // accelerate with constant acceleration to the target velocity
  std::vector<std::pair<double, double>> pairs_terminal_velocity_and_accel{};
  Pose start_pose{};
  Pose end_pose{};
  // joinrest: NERO_SP_HOLD_BESIDE - where the join to the centre begins after the hold (unset = at start_pose, as stock)
  std::optional<Pose> nero_join_start_pose{};
  std::shared_ptr<const NeroHoldPlan> nero_hold_plan{};
};
}  // namespace autoware::behavior_path_planner
#endif  // AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__PULL_OUT_PATH_HPP_
