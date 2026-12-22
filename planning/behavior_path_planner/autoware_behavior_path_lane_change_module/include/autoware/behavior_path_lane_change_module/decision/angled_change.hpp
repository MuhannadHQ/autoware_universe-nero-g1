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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__ANGLED_CHANGE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__ANGLED_CHANGE_HPP_

namespace autoware::behavior_path_planner::lane_change::decision
{
/// The last change before a turn to the same side may end at an angle toward the turn: the body has
/// to be inside the target lane at its end, but not yet straight. It straightens in the turn. That
/// needs less road, so the change can start later.
struct AngledChangeParameters
{
  bool enable{true};
  double inside_before{1.0};    // [m] before the end of the lane the body is inside the target lane
  double person_distance{3.0};  // [m] to the turn or its crosswalk: a person or a bicycle
  double conflict_distance{40.0};  // [m] a car on a lane that crosses or joins the turn
  double queue_distance{15.0};     // [m] after the turn: cars standing there
};

/// The usual shift of a change: jerk up, constant, jerk down, and the same to stop it.
struct ShiftShape
{
  double shift{0.0};                 // [m]
  double lateral_jerk{0.0};          // [m/s3]
  double lateral_acceleration{0.0};  // [m/s2]
};

/// [s] until the body is inside the target lane: its rear edge past the line.
[[nodiscard]] double time_until_inside(const ShiftShape & shape, double body_width);
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__ANGLED_CHANGE_HPP_
