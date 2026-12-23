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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__GAP_DECISION_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__GAP_DECISION_HPP_

#include "autoware/behavior_path_lane_change_module/decision/car_filter.hpp"

#include <optional>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
/// The limits of one car's place relative to the ego: how long the one behind needs to react, how
/// hard it may have to brake, and how far apart both end up.
struct GapLimits
{
  double brake;          // [m/s2]
  double reaction_time;  // [s]
  double time_gap;       // [s]
  double min_gap;        // [m]
};

struct GapDecisionParameters
{
  CarFilterParameters filter{};

  GapLimits start_behind{1.0, 1.5, 1.0, 2.0};
  GapLimits start_ahead{1.0, 0.0, 1.0, 2.0};
  GapLimits continue_behind{2.5, 1.0, 0.5, 2.0};
  GapLimits continue_ahead{2.0, 0.0, 0.6, 1.5};
  double hard_brake{
    2.5};  // [m/s2] only to avoid a touch: above it a running change goes back at once

  double safe_time{0.5};     // [s] nothing blocks for this long: go
  double unsafe_time{0.6};   // [s] a running change is taken back when something blocks this long
  double retry_time{1.0};    // [s] nothing blocks for this long after a change was taken back ...
  double retry_within{5.0};  // [s] ... so short a time ago
  double max_pause{0.5};     // [s] not asked for longer: the times above start anew

  double moving_in_speed{0.5};       // [m/s] sideways, from the lane beyond or the ego's own lane
  double moving_in_look_ahead{2.0};  // [s]

  double speeding_up_acceleration{0.6};  // [m/s2]
  double speeding_up_gain{0.7};          // [m/s]
  double speeding_up_duration{3.0};      // [s] it is taken to go on speeding up this long
  double speeding_up_arrival_time{8.0};  // [s] here within this time: do not start

  double prediction_acceleration_time{1.5};  // [s] nobody keeps one acceleration for longer
  double pass_room{0.3};           // [m] beside the ego: with less a car behind does not pass
  double min_car_speed{1.0};       // [m/s] slower: a standing object, the path check's business

  double ego_front{1.25};            // [m] base link to front bumper
  double ego_rear{0.35};             // [m] base link to rear bumper
  double ego_acceleration{0.3};      // [m/s2] of the ego during the change
  double ego_max_speed{20.0 / 3.6};  // [m/s]
  double max_time_to_line{8.0};      // [s]
};

enum class Phase {
  waiting,  ///< may I start?
  merging,  ///< may I go on? The body is still inside the ego lane
};

/// What the decision needs to know in one planning cycle.
struct Situation
{
  double time{0.0};
  Phase phase{Phase::waiting};
  double ego_speed{0.0};
  double lane_width{3.0};
  double ego_lateral{0.0};              ///< [m] from the ego lane's centre, + to the target lane
  double ego_half_width{0.6};           ///< [m]
  double to_line{0.0};                  ///< [m] to drive until the body of the ego touches the line
  bool is_held{false};                  ///< it stays at its place until those it lets by are past
  std::optional<double> clear_view{};   ///< [m] of the target lane that is seen behind the ego
  std::optional<double> needed_view{};  ///< [m] that has to be seen before the change starts
  /// The lane stays hidden from here on: the ego leans out as far as its lane goes, or the road
  /// ends.
  bool may_feel_out{false};
};

enum class Reason {
  none,
  counting,       ///< nothing blocks, but not for long enough yet
  behind_brakes,  ///< the car behind would have to brake too hard
  behind_close,   ///< the car behind is too close
  behind_speeds,  ///< the car behind is speeding up and would be here soon
  ahead_brakes,   ///< the ego would have to brake too hard for the car ahead
  ahead_close,    ///< the car ahead is too close
  beside,         ///< a car is beside the ego
  lane_blocked,   ///< something that is no moving car stands where the way back goes
  short_view,     ///< the target lane is not seen far enough back
  no_road,        ///< the way back does not end before the ego lane does
};

[[nodiscard]] const char * to_string(Reason reason);

/// The answer for one car: how hard somebody has to brake when the ego goes now.
struct Demand
{
  bool blocks{false};
  double brake{0.0};  ///< [m/s2] `no_room` when braking does not help
  double limit{0.0};  ///< [m/s2] the brake it was compared with
  Reason reason{Reason::none};
  /// [m/s2] the brake that only just avoids a touch, without the room a driver likes to keep. Above
  /// `hard_brake` there is no patience.
  double brake_to_touch{0.0};
  bool comes_past{false};  ///< behind or beside the ego now, and out of its way at the line

  static constexpr double no_room = 99.0;
};

/// Cars that drive, and every car behind the ego: one that creeps or stands there is no obstacle,
/// it is a driver who lets the ego in. Standing cars beside and ahead belong to the path check. So
/// do cars that come the other way, but for one that does so in the target lane.
[[nodiscard]] bool is_judged(const FilteredCar & car, const GapDecisionParameters & p);

/// Something the decision does not judge: standing, or not a car. Its extent along and across the
/// lane.
struct Obstacle
{
  double x{0.0};            ///< [m] ahead of the ego
  double lateral{0.0};      ///< [m] from the ego lane's centre, + toward the target lane
  double half_length{0.0};  ///< [m] along the lane
  double half_width{0.0};   ///< [m] across it
  double speed{0.0};        ///< [m/s] along the lane
};

struct Verdict
{
  bool go{false};
  bool is_gradual{false};       ///< go, but at walking pace until the lane behind is seen
  Reason reason{Reason::none};  ///< why not, or what blocks a running change that is still held
  std::string car{};
  double brake{0.0};
  double limit{0.0};
  double safe_for{0.0};     ///< [s]
  double blocked_for{0.0};  ///< [s]
  /// Who comes past on the way to the line. The ego goes in behind them, and until then they need
  /// their room beside it.
  std::vector<std::string> lets_by{};
};

/// [m] to drive until the body touches the line, when only the start and the end of the sideways
/// move are known: both are distances ahead of the ego, the start is behind it once the move runs.
[[nodiscard]] double line_within_shift(double shift_start, double shift_end);

/// Seconds until the body of the ego touches the lane line.
[[nodiscard]] double time_to_line(const Situation & situation, const GapDecisionParameters & p);

/// It is behind the ego and as good as in its way: it can only follow, or go around on the far
/// side.
[[nodiscard]] bool has_no_room_to_pass(
  const FilteredCar & car, const Situation & situation, const GapDecisionParameters & p);

/// Seconds until a car that is behind or beside is far enough ahead for a running change. Nothing
/// when it does not come past.
[[nodiscard]] std::optional<double> time_until_past(
  const FilteredCar & car, const Situation & situation, const GapDecisionParameters & p);

/// One car, one question. No memory, no map.
[[nodiscard]] Demand judge_car(
  const FilteredCar & car, const Situation & situation, double seconds_to_line,
  const GapDecisionParameters & p);

/// "May I start?" and "may I go on?" from one place, with a memory so that the answer does not
/// flicker.
class GapDecision
{
public:
  explicit GapDecision(const GapDecisionParameters & parameters = {})
  : parameters_(parameters), filter_(parameters.filter)
  {
  }

  void reset();
  void set_parameters(const GapDecisionParameters & parameters)
  {
    parameters_ = parameters;
    filter_.set_parameters(parameters.filter);
  }

  /// The cars of this cycle. Also while no change is wanted, so that they are known when one is.
  void observe(
    double time, double lane_width, const std::vector<ObservedCar> & cars, double ego_speed);

  /// The answer for the cars observed last. Once per planning cycle while a change is wanted.
  Verdict decide(const Situation & situation);

  /// The change has to be taken back and the body is over the line: is the way back into the ego
  /// lane free? Asked with the limits of a running change, for the cars of that lane.
  [[nodiscard]] Verdict may_return(const Situation & situation) const;

  /// Is it where the body goes when a change is taken back from `ego_lateral` to the ego lane's
  /// centre?
  [[nodiscard]] bool blocks_return(
    const Obstacle & obstacle, double ego_lateral, double ego_half_width, double ego_speed) const;

  [[nodiscard]] const CarFilter & filter() const { return filter_; }
  [[nodiscard]] const GapDecisionParameters & parameters() const { return parameters_; }

private:
  GapDecisionParameters parameters_;
  CarFilter filter_;
  std::optional<double> safe_since_;
  std::optional<double> blocked_since_;
  std::optional<double> last_decided_;
  std::optional<double> taken_back_;  // [s] when a running change was last taken back
  std::vector<std::string> lets_by_;  // of the last answer to a running change
};
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__GAP_DECISION_HPP_
