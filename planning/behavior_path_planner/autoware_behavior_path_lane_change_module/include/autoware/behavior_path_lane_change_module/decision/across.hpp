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

#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__ACROSS_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__ACROSS_HPP_

#include "autoware/behavior_path_lane_change_module/decision/car_filter.hpp"
#include "autoware/behavior_path_lane_change_module/decision/change_phase.hpp"

#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>

// The body is over the line: does the robot finish, stay at its place, or is it a no? Every car is
// moved on, and the room between the bodies while it is beside the robot answers. What a car does
// (it brakes, it comes closer, it keeps pace, it stops) is in that prediction, not in a rule.

namespace autoware::behavior_path_planner::lane_change::decision
{
struct AcrossParameters
{
  double side_room{1.25};         // [m] between the bodies while a car passes: the robot aims for it
  double enough_room{1.0};        // [m] ... and stays with this much rather than go back
  double least_room{0.5};  // [m] with less it cannot pass; the room to a car that lets the robot in
  double pressing{0.3};           // [m] a car the robot waits for and that is beside it, with less
  double standing{1.0};           // [m/s] a slower car has let the robot in
  double margin{1.0};             // [m] along the lane, before and after it is beside the robot
  double horizon{6.0};            // [s]
  double acceleration_time{1.5};  // [s] nobody keeps one acceleration for longer
  double side_move_time{2.0};     // [s] nor a sideways speed
  double gentle_brake{1.0};       // [m/s2] a car that needs less to follow is not waited for
  double follower_brake{3.0};     // [m/s2] a car that cannot pass may have to brake this hard ...
  double follower_reaction_time{0.7};  // [s] ... after this time ...
  double follower_gap{1.0};            // [m] ... to stay this far behind
  double hard_brake{2.5};  // [m/s2] a car would have to brake more only to avoid a touch: a danger
};

/// The robot. `lateral` is counted from the centre of its own lane, + to the target lane.
struct EgoAcross
{
  double speed{0.0};
  double lateral{0.0};
  double half_width{0.0};
  double front{0.0};                              ///< [m] base link to front bumper
  double rear{0.0};                               ///< [m] base link to rear bumper
  std::function<double(double)> lateral_ahead{};  ///< of the way to finish, so many metres ahead
  /// It stays and goes to `place` for that, firmly or not: the farthest across it is between so
  /// many metres ahead.
  std::function<double(double place, bool firmly, double from, double to)> lateral_staying{};
  /// [m] so far back it goes for a passing car's room: a lane that is won is not given back for it
  double keeps{std::numeric_limits<double>::lowest()};
  /// [m] so far back it goes to avoid a touch. Nothing when the way back is closed.
  std::optional<double> evades_to{};
  double acceleration{0.0};                       ///< [m/s2]
  bool is_in_target_lane{false};                  ///< the whole body
};

/// Why it does not simply finish. A stay and a no always have one.
enum class AcrossWhy {
  none,
  passes,
  lets_in,         ///< it stands, or brakes for the robot
  passes_closely,  ///< with less room than the robot wants
  presses_in,
  cannot_brake,
  comes_toward,
};
[[nodiscard]] const char * to_string(AcrossWhy why);

struct AcrossAnswer
{
  Answer answer{Answer::yes};
  AcrossWhy why{AcrossWhy::none};
  std::string car{};          ///< who it is about
  /// [m] where the robot stays while cars pass: what the tightest of them leaves, as far back as it
  /// may go. Nothing when nobody passes.
  std::optional<double> place{};
  bool is_evading{false};     ///< it goes there firmly, or a car would touch it
  double room{0.0};           ///< [m] beside that car, when the robot stays
  double brake{0.0};          ///< [m/s2] what that car needs to stay behind; 99 = it cannot
  bool is_danger{false};      ///< a no that counts at once
  [[nodiscard]] bool is_let_in() const { return why == AcrossWhy::lets_in; }
  /// a no because of the room between the two, not of a brake
  [[nodiscard]] bool is_about_room() const
  {
    return why == AcrossWhy::passes_closely || why == AcrossWhy::presses_in;
  }
};

/// The answer about one car. One the robot waits for already is judged by where it is, a new one by
/// where it will be: that is the one hysteresis.
[[nodiscard]] AcrossAnswer judge_across(
  const FilteredCar & car, const EgoAcross & ego, bool is_waited_for, const AcrossParameters & p);

/// Somebody `gap` [m] behind the robot can stay there with no harder a brake than at the start of a
/// change.
[[nodiscard]] bool can_follow_gently(
  double gap, double speed, double ego_speed, const AcrossParameters & p);

class Across
{
public:
  /// The answer for the cars of this cycle.
  AcrossAnswer ask(
    const std::map<std::string, FilteredCar> & cars, const EgoAcross & ego,
    const AcrossParameters & parameters);
  void reset() { waits_for_.clear(); }

private:
  std::set<std::string> waits_for_;  // each until it is past
};

/// [m/s] A sideways move at a higher speed takes a longer way: no faster than this it is finished
/// where the next change has to begin. Nothing when it is finished before that place anyway, or
/// the place is behind.
[[nodiscard]] std::optional<double> speed_to_finish_before(
  double to_next_change, double way_to_finish, double speed);
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__ACROSS_HPP_
