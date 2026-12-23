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

#include "autoware/behavior_path_lane_change_module/decision/change_phase.hpp"

namespace autoware::behavior_path_planner::lane_change::decision
{
const char * to_string(const State state)
{
  switch (state) {
    case State::lean:
      return "lean";
    case State::look:
      return "look";
    case State::merge:
      return "merge";
    case State::commit:
      return "commit";
    case State::give_back:
      return "give back";
  }
  return "";
}

void ChangePhase::update(const PhaseInput & now)
{
  if (is_over_) return;
  if (now.answer != answer_) answer_since_ = now.time;
  answer_ = now.answer;
  switch (state_) {
    case State::lean:
      return from_lean(now);
    case State::look:
      return from_look(now);
    case State::merge:
      return from_merge(now);
    case State::commit:
      return from_commit(now);
    case State::give_back:
      return from_give_back(now);
  }
}

void ChangePhase::from_lean(const PhaseInput & now)
{
  if (now.is_approved) {
    state_ = now.is_lane_hidden ? State::look : State::merge;
    is_running_ = true;
    return;
  }
  if (now.is_due) return;
  state_ = State::give_back;
  is_ending_ = true;
  is_over_ = !now.has_lean;
}

void ChangePhase::from_look(const PhaseInput & now)
{
  if (!now.is_lane_hidden || now.over_line > parameters_.look_ends) {
    state_ = State::merge;
    return from_merge(now);
  }
  now.over_line < 0.0 ? follow_answer(now) : from_commit(now);
}

void ChangePhase::from_merge(const PhaseInput & now)
{
  if (now.over_line < 0.0) return follow_answer(now);
  state_ = State::commit;
  from_commit(now);
}

void ChangePhase::from_commit(const PhaseInput & now)
{
  if (now.is_settled) {
    is_over_ = true;  // nothing is left that a no could stop, or that a car beside has to be given
    is_staying_ = false;
    return;
  }
  follow_answer(now);
}

void ChangePhase::follow_answer(const PhaseInput & now)
{
  if (now.answer == Answer::yes) {
    // inside its own lane a doubt whether the way is free costs nobody anything
    const bool was_across = state_ == State::commit || now.over_line >= 0.0;
    is_staying_ = is_staying_ && was_across && !counts(now);
    return;
  }
  is_staying_ = is_staying_ || now.over_line >= 0.0 || now.keeps_room;
  if (now.answer == Answer::no && counts(now)) after_no(now);
}

void ChangePhase::from_give_back(const PhaseInput & now)
{
  if (!is_ending_ && now.over_line >= 0.0) return;
  if (is_ending_ || !now.is_due) {
    is_ending_ = true;
    is_over_ = !now.has_lean;
    return;
  }
  state_ = State::lean;
  is_running_ = false;
}

void ChangePhase::after_no(const PhaseInput & now)
{
  // inside its own lane it waits again at once, from where it is
  const bool is_inside = now.over_line < 0.0;
  const bool is_free = now.is_own_lane_free && !now.is_bound_to_turn && !now.is_lane_won;
  if (is_inside || (is_free && (now.may_try_again || now.is_pressed))) {
    state_ = State::give_back;
    is_staying_ = false;
    from_give_back(now);
    return;
  }
  is_staying_ = true;
}

bool ChangePhase::counts(const PhaseInput & now) const
{
  constexpr double tolerance = 1e-3;  // [s]
  return now.is_danger || now.time - answer_since_ >= parameters_.answer_time - tolerance;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
