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

#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__CHANGE_PHASE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__CHANGE_PHASE_HPP_

// The five states of a lane change and the way from one to the next. This is the only place that
// knows them: what a state draws, how fast it is and where it stops is asked elsewhere, by state.

namespace autoware::behavior_path_planner::lane_change::decision
{
enum class State {
  lean,       ///< waits with lamp and lean, and keeps rolling
  look,       ///< moves over at walking pace, because the target lane is still hidden
  merge,      ///< moves over, the body is inside its own lane
  commit,     ///< the body is over the line: finishes, or stays at its place across the lanes
  give_back,  ///< goes back to its lean, or to the lane's centre when the change is over
};
[[nodiscard]] const char * to_string(State state);

/// The answer about the change that runs: before the line of the gap decision and the path check,
/// over the line of decision/across.hpp.
enum class Answer {
  yes,   ///< go on
  stay,  ///< a car passes beside, stay at this place until it is past
  no,    ///< somebody has to brake too hard, or something is in the way
};

struct ChangePhaseParameters
{
  // [s] another answer counts when it lasts this long, a stay and a danger at once
  double answer_time{0.6};
  double look_ends{0.5};  // [m] of the body over the line: nothing hides the lane any more
};

struct PhaseInput
{
  double time{0.0};               ///< [s]
  bool is_due{true};              ///< the route still wants the change from here
  bool is_approved{false};        ///< the change runs
  bool is_lane_hidden{false};     ///< the target lane is not seen far enough back
  double over_line{-1.0};         ///< [m] of the body over the line, negative before it
  Answer answer{Answer::yes};     ///< for a change that runs
  bool keeps_room{false};         ///< somebody passes before the line, whatever the answer is
  bool is_danger{false};          ///< a no that counts at once
  bool is_lane_won{false};        ///< the whole body is in the target lane: that is not given back
  bool is_own_lane_free{true};    ///< nobody is where the way back goes
  bool is_bound_to_turn{false};   ///< it ends angled into a turn: there is no way back
  bool may_try_again{true};       ///< another start fits after the way back
  bool is_pressed{false};         ///< the no is about somebody behind or beside
  bool is_settled{false};         ///< in the target lane, nothing left to do
  bool has_lean{false};           ///< the plan still is beside the centre of the own lane
};

class ChangePhase
{
public:
  /// Once per planning cycle.
  void update(const PhaseInput & now);
  void reset() { *this = ChangePhase(parameters_); }
  ChangePhase() = default;
  explicit ChangePhase(const ChangePhaseParameters & parameters) : parameters_(parameters) {}

  [[nodiscard]] State state() const { return state_; }
  /// The sideways move waits at the place where it can end: for a car that passes, or because it may
  /// neither go on nor back.
  [[nodiscard]] bool is_staying() const { return is_staying_; }
  /// It ends without being made: Give back brings the lean to nothing first.
  [[nodiscard]] bool is_ending() const { return is_ending_; }
  /// Approved, and neither waiting again nor over: a change that ends gives its lean back first.
  [[nodiscard]] bool is_running() const { return is_running_; }
  /// Nothing is left to do: it is made, or it ended and its lean is gone.
  [[nodiscard]] bool is_over() const { return is_over_; }

private:
  void from_lean(const PhaseInput & now);
  void from_look(const PhaseInput & now);
  void from_merge(const PhaseInput & now);
  void from_commit(const PhaseInput & now);
  void from_give_back(const PhaseInput & now);
  /// Until another answer counts what was begun goes on. Over the line it never goes on out for a no.
  void follow_answer(const PhaseInput & now);
  /// Before the line it waits again. Over the line it goes back when the way is free and it helps,
  /// else it stays across.
  void after_no(const PhaseInput & now);
  /// The answer of this cycle has lasted long enough.
  [[nodiscard]] bool counts(const PhaseInput & now) const;

  ChangePhaseParameters parameters_{};
  State state_{State::lean};
  bool is_running_{false};
  bool is_staying_{false};
  bool is_ending_{false};
  bool is_over_{false};
  Answer answer_{Answer::yes};  // of the last cycle ...
  double answer_since_{0.0};    // [s] ... and since when
};
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__CHANGE_PHASE_HPP_
