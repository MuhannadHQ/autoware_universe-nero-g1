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

#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__LEAN_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__LEAN_HPP_

#include "autoware/behavior_path_lane_change_module/decision/car_filter.hpp"

#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
/// How far a robot whose change waits leans towards the target lane: it shows the others that it
/// wants to come over, and it sees past the car behind it.
struct LeanParameters
{
  double inside_line{0.25};      // [m] between the body and the line when the lean is out
  double max_offset{1.2};        // [m] beside the path: where a lane widens, its line runs away
  double side_room{0.7};         // [m] to a car that passes
  double look_ahead{4.0};        // [s] a car that is beside the robot within this time counts
  double beside{1.5};            // [m] before and behind the robot is beside it too
  double back_early{1.0};        // [s] the lean is back this long before the car is there
  double max_back_time{6.0};     // [s]
  double coming_speed{0.2};      // [m/s] a car that comes nearer sideways faster than this
  double max_coming_time{1.5};   // [s] is judged where it will be after at most this time
  double stay_back{1.0};         // [s] after the car has gone
  double out_again_speed{0.25};  // [m/s] then the lean may grow again
};

/// An object on the side of the change.
struct SideObject
{
  std::string id;
  double behind{0.0};       ///< [m] from its front to the robot's rear
  double ahead{0.0};        ///< [m] from the robot's front to its rear
  double faster{0.0};       ///< [m/s] than the robot, along the lane
  double beyond_line{0.0};  ///< [m] of its nearest corner; negative: it is over the line
  double side_speed{0.0};   ///< [m/s] negative: it comes nearer
  double slowing{0.0};      ///< [m/s2] how firmly it brakes
};

/// Where the robot is in its own lane.
struct RobotInLane
{
  double lateral{0.0};     ///< [m] from the lane's centre, + towards the target lane
  double half_width{0.6};  ///< [m]
  double front{1.25};      ///< [m] base link to front bumper
  double rear{0.35};       ///< [m] base link to rear bumper
  double speed{0.0};       ///< [m/s]
  double to_line{1.5};     ///< [m] from its middle to the line on the side of the change
};

/// False for what is on the robot's other side: where the target lane bends away, a car on another
/// road can be level with the robot, tens of metres off.
[[nodiscard]] bool is_on_change_side(const SideObject & object, const RobotInLane & robot);

/// A wide lane has room for two. The car as an object on the side of the change when it drives in
/// the robot's own lane beside the robot's way; nothing when it is straight behind or ahead of it.
[[nodiscard]] std::optional<SideObject> beside_in_own_lane(
  const std::string & id, const FilteredCar & car, const RobotInLane & robot);

/// The largest offset that keeps the side room.
struct LeanLimit
{
  double offset{std::numeric_limits<double>::max()};  ///< [m]
  double time_left{0.0};                              ///< [s] until the lean has to be back there
  std::string car;
};

/// `to_line` = how far the robot may move over until its body is at the line.
[[nodiscard]] LeanLimit limit_lean(
  const std::vector<SideObject> & objects, double to_line, const LeanParameters & parameters);

/// The offset the robot leans to, from cycle to cycle. It gives the lean back only for a car, in
/// the time that car leaves, and takes it again slowly.
class LeanLevel
{
public:
  struct Level
  {
    double offset{0.0};
    double time_left{0.0};   ///< [s] for the way back
    bool is_for_car{false};  ///< a car keeps it below what is wanted
  };

  void reset() { *this = LeanLevel{}; }
  Level update(
    double time, double wanted, const LeanLimit & limit, const LeanParameters & parameters);

private:
  double limit_{std::numeric_limits<double>::max()};
  double due_{std::numeric_limits<double>::lowest()};      // [s] the lean has to be back then
  double lowered_{std::numeric_limits<double>::lowest()};  // [s] last time a car was in the way
  double updated_{std::numeric_limits<double>::max()};
};
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__LEAN_HPP_
