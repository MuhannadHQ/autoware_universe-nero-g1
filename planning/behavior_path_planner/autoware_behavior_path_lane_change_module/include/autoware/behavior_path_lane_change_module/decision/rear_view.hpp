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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__REAR_VIEW_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__REAR_VIEW_HPP_

#include "autoware/behavior_path_lane_change_module/decision/lane_frame.hpp"

#include <string>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
/// How far back the target lane has to be seen: a car nobody sees yet comes at `hidden_speed` and
/// brakes for the ego once its driver has reacted to the slow side move toward the line.
struct RearViewParameters
{
  double hidden_speed{45.0 / 3.6};  // [m/s]
  double reaction_time{1.0};        // [s]
  double brake{3.0};                // [m/s2]
  double time_gap{1.0};             // [s] of the ego's speed that is left between the two
  double range{60.0};               // [m] the lane is looked at this far back
};

/// [m] behind the ego that must be seen before a change starts
[[nodiscard]] double needed_view(double ego_speed, const RearViewParameters & p);

/// A sensor and how far it sees that lane.
struct Eye
{
  Point position{};
  double range{60.0};  // [m]
};

/// Something that can hide the lane or, as a car in it, ends the question: a seen car is judged
/// itself, and whoever is hidden behind it has to pass it first. A person or a bicycle does not end
/// it: a car passes them within the lane.
struct SeenObject
{
  std::string id{};
  std::vector<Point> outline{};  // convex
  bool is_car_in_target_lane{false};
  double front{0.0};  // [m] station of its front end
};

struct RearView
{
  double length{0.0};       // [m] of the target lane that are seen without a gap behind the ego
  std::string hidden_by{};  // empty: nothing hides the lane
};

/// Looks back along every way into the target lane; the shortest view counts.
[[nodiscard]] RearView look_back(
  const std::vector<LaneFrame> & ways, double ego_rear_station, double ego_side,
  const std::vector<Eye> & eyes, const std::vector<SeenObject> & objects,
  const RearViewParameters & p);
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__REAR_VIEW_HPP_
