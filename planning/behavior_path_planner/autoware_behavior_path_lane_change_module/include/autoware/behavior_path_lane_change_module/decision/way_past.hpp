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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__WAY_PAST_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__WAY_PAST_HPP_

#include <optional>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
/// A body on the road: a rectangle around a reference point that looks along its yaw.
struct Body
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};         // [rad]
  double front{0.0};       // [m] from the reference point to its front
  double rear{0.0};        // [m] and to its rear
  double half_width{0.0};  // [m]
};

/// Where the robot's body passes something that stands. Its strip is what lies straight in front of
/// it, as wide as it is.
struct WayPast
{
  bool is_passed;               // it lies behind the robot at the end of the way
  double room;                  // [m] the least between the two bodies
  std::optional<double> ahead;  // [m] the least in front of it, while the robot is in its strip
};

[[nodiscard]] double room_between(const Body & a, const Body & b);

/// `room` and `ahead` are only worked out for something that is passed.
[[nodiscard]] WayPast way_past(const std::vector<Body> & way, const Body & standing);

/// How near the robot's way comes to something ahead that it does not pass. Straight ahead is what
/// lies in front of the robot, as wide as the robot is.
struct WayUpTo
{
  double room;                  // [m] the least between the two bodies
  std::optional<double> clear;  // [m] the least that is free straight ahead, while it lies there
  std::optional<double> until;  // [m] along the way and straight on from its end, until it is there
};

[[nodiscard]] WayUpTo way_up_to(const std::vector<Body> & way, const Body & other);
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__WAY_PAST_HPP_
