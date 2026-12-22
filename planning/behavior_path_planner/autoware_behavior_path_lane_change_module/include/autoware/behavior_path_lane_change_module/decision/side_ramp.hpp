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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__SIDE_RAMP_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__SIDE_RAMP_HPP_

namespace autoware::behavior_path_planner::lane_change::decision
{
/// How a ramp may feel. The lean has soft limits, giving it back for a car alongside has firm ones.
struct SideRampLimits
{
  double lateral_acceleration{0.3};  // [m/s2] felt by the people in the ego
  double lateral_jerk{0.5};          // [m/s3]
  double mean_slope{0.07};           // [m/m] sideways per metre driven, on average
  double min_length{8.0};            // [m]
  double min_duration{0.0};          // [s]
  double view_distance{3.0};         // [m] a ramp that starts from rest starts so far ahead ...
  double view_step{0.025};           // [m] ... that the plan at this distance moves by this much
  double view_time{1.5};             // [s] the distance grows to this much of driving
};

struct SideRampParameters
{
  double speed_margin{1.2};       // the ego may get this much faster before the ramp is redrawn
  double min_design_speed{1.0};   // [m/s]
  double target_tolerance{0.05};  // [m] a smaller change of the target is not a new target
};

/// Where the plan is at one station: offset from the lane centre, its slope and its curvature.
struct SideState
{
  double offset{0.0};     // [m]
  double slope{0.0};      // [m/m]
  double curvature{0.0};  // [1/m]
};

/// The quintic from `from` to rest at `target` over `length` [m], `distance` metres on.
[[nodiscard]] SideState quintic_to_rest(
  const SideState & from, double target, double length, double distance);

struct Felt
{
  double acceleration{0.0};  // [m/s2]
  double jerk{0.0};          // [m/s3]
};

/// The most the people feel on that quintic from `begin` metres on, at `speed`.
[[nodiscard]] Felt felt_on(
  const SideState & from, double target, double length, double begin, double speed);

/// Ends a sideways move that is under way: the slope falls to zero without a step, the curvature is
/// zero at both ends. A return begins with this, or it is drawn out to the far side first: at
/// 0.6 m/s sideways a single quintic back went 0.9 m further out, this goes 0.3 m.
struct SidewaysStop
{
  double slope{0.0};     // [m/m] at the start
  double length{0.0};    // [m]
  double duration{0.0};  // [s]

  SidewaysStop() = default;
  SidewaysStop(
    double slope_at_start, double speed, double lateral_acceleration, double lateral_jerk);

  [[nodiscard]] SideState at(double distance) const;  // the offset is counted from the start
  [[nodiscard]] double end_offset() const { return slope * length / 2.0; }
};

/// Ends the bend of a sideways move: the curvature falls to zero, the slope that is left stays.
struct SidewaysEase
{
  SideState from{};
  double length{0.0};  // [m]

  SidewaysEase() = default;
  SidewaysEase(const SideState & start, double speed, double lateral_jerk);

  [[nodiscard]] SideState at(double distance) const;
};

/// [m] Where a sideways move that is `now` here can end at the soonest: its bend first, then its slope.
[[nodiscard]] double end_of_move(
  const SideState & now, double speed, const SideRampLimits & limits,
  const SideRampParameters & parameters = {});

/// The sideways offset of the plan over the distance travelled, for the lean and for its give-back.
///
/// The ramp stays the same curve from cycle to cycle, so two plans never differ by a step. A new
/// target starts a new curve on the old one, with the same offset, slope and curvature. Stations
/// are metres travelled on one axis that does not restart during the change.
///
/// A new curve in the middle of a move is one quintic when that goes straight to the target. If
/// not, the bend ends first, and a move that goes away from the target, or that cannot end in time,
/// is stopped before the ramp begins: one long quintic would swing out instead.
class SideRamp
{
public:
  SideRamp() = default;
  explicit SideRamp(const SideRampParameters & parameters) : parameters_(parameters) {}

  /// Begin where the previous plan is, not where the ego stands: its own offset is the tracking
  /// error of the controller, as it was one cycle before.
  void start(double station, const SideState & previous_plan);

  /// Lean to `target` from here on. Does nothing while the target stays the same and the ego is no
  /// faster than the ramp was drawn for. After start() it always draws.
  void aim(double station, double target, double speed, const SideRampLimits & limits = {});

  /// Draw the ramp anew from where it is at `station`.
  void redraw(double station, double target, double speed, const SideRampLimits & limits);

  /// Be at the target within `room` [m], if that is worth it: as steep as it takes, up to
  /// `steepest` [m/m] on average.
  void be_there_within(
    double station, double room, double steepest, double speed, SideRampLimits limits);

  [[nodiscard]] SideState at(double station) const;
  /// [m] where the move can end when it is told to at `station`
  [[nodiscard]] double soonest_end(
    double station, double speed, const SideRampLimits & limits) const;
  [[nodiscard]] double target() const { return target_; }
  [[nodiscard]] bool is_aimed() const { return !is_started_; }  ///< not only begun on a plan
  [[nodiscard]] double end_station() const { return begin_ + length_; }

private:
  void draw(double station, double target, double design_speed, const SideRampLimits & limits);
  void draw_from_rest(
    double station, double target, double design_speed, const SideRampLimits & limits,
    double old_plan_in_view);
  void draw_on_the_move(
    double station, double target, double design_speed, const SideRampLimits & limits);
  void draw_after_stop(double target, double design_speed, const SideRampLimits & limits);
  /// [m] at `begin_` the way before the ramp ends; until then what is left of a slope settles
  [[nodiscard]] double settled_at() const { return settle_begin_ + settle_.length; }

  SideRampParameters parameters_{};
  SidewaysStop settle_{};
  double settle_begin_{0.0};
  double settle_from_{0.0};  // [m] offset
  SidewaysEase ease_{};
  double ease_begin_{0.0};
  SideState from_{};
  double target_{0.0};
  double begin_{0.0};
  double length_{0.0};
  double design_speed_{0.0};
  SideRampLimits firmest_{0.0, 0.0};  // of the move that runs: it may end as firmly as it began
  bool is_started_{false};            // begun on a plan, not aimed yet
  bool is_stopping_{false};           // `settle_` ends a real move, not the noise of the last plan
};
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__SIDE_RAMP_HPP_
