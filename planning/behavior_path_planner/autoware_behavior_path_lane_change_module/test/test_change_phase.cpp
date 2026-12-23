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

#include <gtest/gtest.h>

#include <map>
#include <limits>
#include <ostream>
#include <random>

namespace decision = autoware::behavior_path_planner::lane_change::decision;
using decision::Answer;
using decision::ChangePhase;
using decision::PhaseInput;
using decision::State;

namespace autoware::behavior_path_planner::lane_change::decision
{
// the name of a state in a failure, not its number
static void PrintTo(const State state, std::ostream * os)
{
  *os << to_string(state);
}
}  // namespace autoware::behavior_path_planner::lane_change::decision

namespace
{
constexpr double cycle = 0.1;                // [s]
constexpr double answer_time = 0.6;              // [s]
constexpr double inside = -0.3;              // [m] over the line: the body is in its own lane
constexpr double across = 0.3;               // [m]
constexpr double start_time = 1766411400.0;  // [s] a clock as the robot has it

/// One change, cycle by cycle. `now` keeps what the last cycle was told.
struct Change
{
  ChangePhase phase{};
  PhaseInput now{};

  Change() { now.time = start_time; }

  State step()
  {
    phase.update(now);
    now.time += cycle;
    return phase.state();
  }
  State step(const Answer answer)
  {
    now.answer = answer;
    return step();
  }
  /// as many cycles as it takes for an answer to count, the last one not included
  void almost_a_no() { almost(Answer::no); }
  void almost_a_yes() { almost(Answer::yes); }
  void almost(const Answer answer)
  {
    now.answer = answer;
    for (double t = 0.0; t < answer_time - cycle / 2.0; t += cycle) step();
  }
};

/// A change that runs in `state`; a no finds the way back free and another try possible.
Change running(const State state)
{
  Change change;
  change.now.is_approved = true;
  change.now.has_lean = true;
  change.now.is_lane_hidden = state == State::look;
  change.now.over_line = inside;
  change.step();
  if (state == State::commit) change.now.over_line = across;
  change.step();
  EXPECT_EQ(change.phase.state(), state);
  return change;
}

/// A wait with its lean.
Change waiting()
{
  Change change;
  change.now.has_lean = true;
  change.now.over_line = inside;
  EXPECT_EQ(change.step(), State::lean);
  return change;
}
}  // namespace

TEST(ChangePhase, itWaitsInLeanUntilItIsApproved)
{
  auto change = waiting();
  for (int i = 0; i < 100; ++i) EXPECT_EQ(change.step(), State::lean);
  EXPECT_FALSE(change.phase.is_staying());
  EXPECT_FALSE(change.phase.is_ending());
  EXPECT_FALSE(change.phase.is_over());
  change.now.is_approved = true;
  EXPECT_EQ(change.step(), State::merge);
}

TEST(ChangePhase, aGoIntoAHiddenLaneLooksFirst)
{
  auto change = waiting();
  change.now.is_lane_hidden = true;
  EXPECT_EQ(change.step(), State::lean);
  change.now.is_approved = true;
  EXPECT_EQ(change.step(), State::look);
  EXPECT_EQ(change.step(), State::look);
}

TEST(ChangePhase, lookingEndsWhenTheLaneIsSeen)
{
  auto change = running(State::look);
  change.now.is_lane_hidden = false;
  EXPECT_EQ(change.step(), State::merge);

  change = running(State::look);
  change.now.over_line = 0.2;
  EXPECT_EQ(change.step(), State::look);
  change.now.is_lane_hidden = false;
  EXPECT_EQ(change.step(), State::commit);
}

TEST(ChangePhase, lookingEndsHalfAMetreOverTheLine)
{
  auto change = running(State::look);
  change.now.over_line = 0.45;
  EXPECT_EQ(change.step(), State::look);
  change.now.over_line = 0.55;
  EXPECT_EQ(change.step(), State::commit);
  EXPECT_FALSE(change.phase.is_staying());
}

TEST(ChangePhase, overTheLineTheChangeIsCommitted)
{
  auto change = running(State::merge);
  change.now.over_line = -0.01;
  EXPECT_EQ(change.step(), State::merge);
  change.now.over_line = 0.0;
  EXPECT_EQ(change.step(), State::commit);
  EXPECT_FALSE(change.phase.is_staying());
}

TEST(ChangePhase, beforeTheLineANoCountsAfterSixTenthsOfASecond)
{
  for (const auto state : {State::look, State::merge}) {
    auto change = running(state);
    for (int i = 0; i < 6; ++i) {
      EXPECT_EQ(change.step(Answer::no), state) << i;  // it goes on
      EXPECT_FALSE(change.phase.is_staying()) << i;
    }
    EXPECT_EQ(change.step(Answer::no), State::lean);  // the body is still in its own lane
    EXPECT_FALSE(change.phase.is_ending());
    EXPECT_FALSE(change.phase.is_over());
  }
}

TEST(ChangePhase, aDangerCountsAtOnce)
{
  for (const auto state : {State::look, State::merge}) {
    auto change = running(state);
    change.now.is_danger = true;
    EXPECT_EQ(change.step(Answer::no), State::lean);
  }
  auto change = running(State::commit);
  change.now.is_danger = true;
  EXPECT_EQ(change.step(Answer::no), State::give_back);
}

TEST(ChangePhase, aNoThatGoesAwayChangesNothing)
{
  for (const auto state : {State::look, State::merge, State::commit}) {
    auto change = running(state);
    for (int again = 0; again < 5; ++again) {
      change.almost_a_no();
      EXPECT_EQ(change.phase.state(), state);
      change.almost_a_yes();
      EXPECT_EQ(change.phase.is_staying(), state == State::commit);  // over the line it is careful
      EXPECT_EQ(change.step(Answer::yes), state);
      EXPECT_FALSE(change.phase.is_staying());
    }
  }
}

TEST(ChangePhase, aNoThatBeginsBeforeTheLineCountsFromItsBeginning)
{
  auto change = running(State::merge);
  change.almost_a_no();
  change.now.over_line = 0.05;
  EXPECT_EQ(change.step(), State::give_back);
}

// What follows a no is one rule for every state.

TEST(ChangePhase, afterANoItGoesBackWhenItMayTryAgain)
{
  for (const auto state : {State::look, State::merge, State::commit}) {
    auto change = running(state);
    change.now.may_try_again = true;
    change.now.is_pressed = false;
    change.almost_a_no();
    EXPECT_EQ(change.step(), state == State::commit ? State::give_back : State::lean);
    EXPECT_FALSE(change.phase.is_staying());
    EXPECT_FALSE(change.phase.is_ending());
  }
}

TEST(ChangePhase, afterANoItGoesBackWhenSomebodyPressesFromBehind)
{
  for (const auto state : {State::look, State::merge, State::commit}) {
    auto change = running(state);
    change.now.may_try_again = false;
    change.now.is_pressed = true;
    change.almost_a_no();
    EXPECT_EQ(change.step(), state == State::commit ? State::give_back : State::lean);
    EXPECT_FALSE(change.phase.is_staying());
  }
}

TEST(ChangePhase, beforeTheLineANoMeansToWaitAgainWhateverElseIsTrue)
{
  // 19:40 on 22 December in the simulator, build k34: the change was bound to end angled into the
  // turn. 0.24 m before the line it "stayed across the lanes", stopped where its lane ends and
  // stood there for good, beside a truck. A waiting change waits ten seconds there, then takes a
  // new route.
  for (const auto state : {State::look, State::merge}) {
    for (int reason = 0; reason < 4; ++reason) {
      auto change = running(state);
      change.now.is_bound_to_turn = reason == 0;
      change.now.may_try_again = reason != 1;
      change.now.is_own_lane_free = reason != 2;
      change.now.is_lane_won = reason == 3;
      change.now.is_danger = true;
      EXPECT_EQ(change.step(Answer::no), State::lean) << reason;
      EXPECT_FALSE(change.phase.is_staying()) << reason;
      EXPECT_FALSE(change.phase.is_running()) << reason;
    }
  }
}

TEST(ChangePhase, afterANoItStaysWhenGoingBackDoesNotHelp)
{
  auto change = running(State::commit);
  change.now.may_try_again = false;
  change.now.is_pressed = false;
  change.almost_a_no();
  for (int i = 0; i < 50; ++i) {
    EXPECT_EQ(change.step(), State::commit);
    EXPECT_TRUE(change.phase.is_staying());
  }
}

TEST(ChangePhase, afterANoItStaysWhenItsOwnLaneIsNotFree)
{
  auto change = running(State::commit);
  change.now.is_own_lane_free = false;
  change.now.is_pressed = true;
  change.now.is_danger = true;
  for (int i = 0; i < 50; ++i) {
    EXPECT_EQ(change.step(Answer::no), State::commit);
    EXPECT_TRUE(change.phase.is_staying());
  }
  change.now.is_own_lane_free = true;  // the way back is free now, and the no still counts
  EXPECT_EQ(change.step(), State::give_back);
}

TEST(ChangePhase, afterANoItStaysWhenItIsBoundToATurn)
{
  auto change = running(State::commit);
  change.now.is_bound_to_turn = true;
  change.now.is_pressed = true;
  change.now.is_danger = true;
  EXPECT_EQ(change.step(Answer::no), State::commit);
  EXPECT_TRUE(change.phase.is_staying());
}

TEST(ChangePhase, aLaneThatIsWonIsNotGivenBack)
{
  // Ahmed, 22 December 16:11:31: "we were already well in the lane"
  auto change = running(State::commit);
  change.now.over_line = 0.85;
  change.now.is_lane_won = true;
  change.now.is_pressed = true;
  change.now.is_danger = true;
  EXPECT_EQ(change.step(Answer::no), State::commit);
  EXPECT_TRUE(change.phase.is_staying());

  change = running(State::commit);
  change.now.over_line = 0.75;
  change.now.is_danger = true;
  EXPECT_EQ(change.step(Answer::no), State::give_back);
}

TEST(ChangePhase, overTheLineItStaysUntilANoCounts)
{
  auto change = running(State::commit);
  EXPECT_FALSE(change.phase.is_staying());
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(change.step(Answer::no), State::commit) << i;
    EXPECT_TRUE(change.phase.is_staying()) << i;
  }
  EXPECT_EQ(change.step(Answer::no), State::give_back);
  EXPECT_FALSE(change.phase.is_staying());
}

TEST(ChangePhase, itGoesOnWhenTheAnswerIsYesAgain)
{
  auto change = running(State::commit);
  change.now.is_own_lane_free = false;
  change.now.is_danger = true;
  change.step(Answer::no);
  ASSERT_TRUE(change.phase.is_staying());
  change.now.is_danger = false;
  change.almost_a_yes();
  EXPECT_TRUE(change.phase.is_staying());
  EXPECT_EQ(change.step(Answer::yes), State::commit);
  EXPECT_FALSE(change.phase.is_staying());
  // and the next no has to last again
  change.now.is_own_lane_free = true;
  change.almost_a_no();
  EXPECT_EQ(change.phase.state(), State::commit);
}

TEST(ChangePhase, itStaysForACarThatPassesAndThenFinishes)
{
  auto change = running(State::commit);
  change.now.over_line = 0.6;
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(change.step(Answer::stay), State::commit);
    EXPECT_TRUE(change.phase.is_staying());
  }
  change.almost_a_yes();
  EXPECT_TRUE(change.phase.is_staying());
  EXPECT_EQ(change.step(Answer::yes), State::commit);
  EXPECT_FALSE(change.phase.is_staying());
  EXPECT_FALSE(change.phase.is_over());
  change.now.over_line = 2.0;
  change.now.is_settled = true;
  change.step(Answer::yes);
  EXPECT_TRUE(change.phase.is_over());
}

// The recorded car of 13:40: it brakes behind the robot, and whether it still passes changes from
// cycle to cycle. In build k27 the plan went back and forth with it.
TEST(ChangePhase, itStaysWhileTheAnswerGoesBackAndForth)
{
  auto change = running(State::commit);
  change.step(Answer::stay);
  for (int i = 0; i < 20; ++i) {
    change.step(i % 3 == 2 ? Answer::stay : Answer::yes);
    EXPECT_TRUE(change.phase.is_staying()) << i;
  }
  change.step(Answer::stay);
  change.almost_a_yes();
  EXPECT_TRUE(change.phase.is_staying());
  change.step(Answer::yes);
  EXPECT_FALSE(change.phase.is_staying());
}

TEST(ChangePhase, aCarThatPassesInBetweenEndsTheNo)
{
  auto change = running(State::commit);
  change.almost_a_no();
  change.step(Answer::stay);
  change.almost_a_no();
  EXPECT_EQ(change.phase.state(), State::commit);
  EXPECT_TRUE(change.phase.is_staying());
}

TEST(ChangePhase, aChangeThatIsMadeIsOverWhateverACarDoes)
{
  // trip_drift in the simulator, build k31: 3.32 of 3.30 m across, a car came up behind and swung
  // out. The change stayed "across the lanes" for it and never ended.
  for (const auto answer : {Answer::yes, Answer::stay, Answer::no}) {
    auto change = running(State::commit);
    change.now.over_line = 2.0;
    change.now.is_lane_won = true;
    change.now.is_danger = answer == Answer::no;
    EXPECT_EQ(change.step(answer), State::commit);
    EXPECT_FALSE(change.phase.is_over());
    EXPECT_EQ(change.phase.is_staying(), answer != Answer::yes);
    change.now.is_settled = true;
    change.step(answer);
    EXPECT_TRUE(change.phase.is_over());
    EXPECT_FALSE(change.phase.is_staying());
    EXPECT_FALSE(change.phase.is_ending());  // it is made, not given up
  }
}

TEST(ChangePhase, giveBackEndsInLeanOnceTheBodyIsInsideItsOwnLane)
{
  auto change = running(State::commit);
  change.now.is_danger = true;
  ASSERT_EQ(change.step(Answer::no), State::give_back);
  // the way back is driven to its end, whatever the answer about the change is meanwhile
  change.now.is_danger = false;
  for (const double over_line : {0.25, 0.1, 0.0}) {
    change.now.over_line = over_line;
    EXPECT_EQ(change.step(Answer::yes), State::give_back) << over_line;
  }
  change.now.is_approved = false;
  change.now.over_line = -0.01;
  EXPECT_EQ(change.step(), State::lean);
  EXPECT_FALSE(change.phase.is_ending());
  EXPECT_FALSE(change.phase.is_over());
  // it waits with the same plan, and may be approved again; a new no has to last again
  EXPECT_EQ(change.step(), State::lean);
  change.now.is_approved = true;
  EXPECT_EQ(change.step(Answer::yes), State::merge);
  change.almost_a_no();
  EXPECT_EQ(change.phase.state(), State::merge);
  EXPECT_EQ(change.step(), State::lean);
}

TEST(ChangePhase, aWaitThatIsNotDueGivesItsLeanBackAndIsOver)
{
  auto change = waiting();
  change.now.is_due = false;
  EXPECT_EQ(change.step(), State::give_back);
  EXPECT_TRUE(change.phase.is_ending());
  EXPECT_FALSE(change.phase.is_over());
  for (int i = 0; i < 20; ++i) EXPECT_EQ(change.step(), State::give_back);
  EXPECT_FALSE(change.phase.is_over());
  change.now.has_lean = false;
  change.step();
  EXPECT_TRUE(change.phase.is_over());
}

TEST(ChangePhase, aChangeThatIsNotDueAnyMoreEndsWhenItIsBackInItsOwnLane)
{
  auto change = running(State::commit);
  change.now.is_danger = true;
  change.now.is_due = false;
  ASSERT_EQ(change.step(Answer::no), State::give_back);
  EXPECT_FALSE(change.phase.is_ending());  // first the body goes back
  change.now.over_line = inside;
  EXPECT_EQ(change.step(), State::give_back);
  EXPECT_TRUE(change.phase.is_ending());
  EXPECT_FALSE(change.phase.is_over());
  change.now.is_due = true;
  EXPECT_EQ(change.step(), State::give_back);
  EXPECT_TRUE(change.phase.is_ending());
  change.now.has_lean = false;
  change.step();
  EXPECT_TRUE(change.phase.is_over());
}

TEST(ChangePhase, itRunsFromTheApprovalUntilItIsBackInItsOwnLane)
{
  auto change = waiting();
  EXPECT_FALSE(change.phase.is_running());
  for (const auto state : {State::look, State::merge, State::commit}) {
    EXPECT_TRUE(running(state).phase.is_running());
  }
  // before the line it is back at once
  change = running(State::merge);
  change.now.is_danger = true;
  ASSERT_EQ(change.step(Answer::no), State::lean);
  EXPECT_FALSE(change.phase.is_running());
  change = running(State::commit);
  change.now.is_danger = true;
  ASSERT_EQ(change.step(Answer::no), State::give_back);
  EXPECT_TRUE(change.phase.is_running());
  change.now.over_line = inside;
  change.step();
  EXPECT_FALSE(change.phase.is_running());
}

TEST(ChangePhase, aWaitThatHasEndedStaysEnded)
{
  auto change = waiting();
  change.now.is_due = false;
  change.step();
  ASSERT_TRUE(change.phase.is_ending());
  change.now.is_due = true;  // due again: that is another change
  EXPECT_EQ(change.step(), State::give_back);
  EXPECT_TRUE(change.phase.is_ending());
  change.now.is_approved = true;
  EXPECT_EQ(change.step(Answer::yes), State::give_back);
  EXPECT_TRUE(change.phase.is_ending());
  change.now.has_lean = false;
  change.step();
  EXPECT_TRUE(change.phase.is_over());
}

TEST(ChangePhase, aWaitWithoutALeanIsOverAtOnce)
{
  Change change;
  change.now.is_due = false;
  change.step();
  EXPECT_TRUE(change.phase.is_over());
}

TEST(ChangePhase, aNewChangeBeginsInLeanWithTheSameParameters)
{
  decision::ChangePhaseParameters slower;
  slower.answer_time = 1.0;
  Change change;
  change.phase = ChangePhase(slower);
  change.now.is_due = false;
  change.step();
  ASSERT_TRUE(change.phase.is_over());
  change.phase.reset();
  EXPECT_EQ(change.phase.state(), State::lean);
  EXPECT_FALSE(change.phase.is_over());
  EXPECT_FALSE(change.phase.is_ending());
  change.now = running(State::merge).now;
  change.step(Answer::yes);
  change.almost_a_no();
  EXPECT_EQ(change.step(), State::merge);  // 0.6 s are not enough for this one
}

TEST(ChangePhase, itIsCalmWhateverItIsTold)
{
  std::mt19937 random(22);
  const auto chance = [&](const double p) { return std::bernoulli_distribution(p)(random); };
  std::uniform_real_distribution<double> place(-1.0, 1.5);
  ChangePhase phase;
  PhaseInput now;
  now.time = start_time;
  std::map<State, int> seen;
  int times_over = 0;
  int times_back = 0;
  int cycles_over = 0;
  for (int i = 0; i < 100000; ++i) {
    now.time += cycle;
    // most of it lasts for a while, as on the road
    if (chance(0.02)) now.is_due = chance(0.9);
    if (chance(0.1)) now.is_approved = chance(0.7);
    if (chance(0.1)) now.is_lane_hidden = chance(0.3);
    if (chance(0.2)) now.over_line = place(random);
    now.is_lane_won = now.over_line >= 0.82;
    if (chance(0.2))
      now.answer = static_cast<Answer>(std::uniform_int_distribution<>(0, 2)(random));
    if (chance(0.1)) now.is_danger = chance(0.2);
    if (chance(0.1)) now.is_own_lane_free = chance(0.6);
    if (chance(0.1)) now.is_bound_to_turn = chance(0.2);
    if (chance(0.1)) now.may_try_again = chance(0.5);
    if (chance(0.1)) now.is_pressed = chance(0.5);
    if (chance(0.1)) now.is_settled = chance(0.2);
    if (chance(0.1)) now.has_lean = chance(0.7);

    const auto before = phase;
    phase.update(now);
    ++seen[phase.state()];

    if (before.is_over()) {
      ASSERT_EQ(phase.state(), before.state()) << i;
      ASSERT_EQ(phase.is_staying(), before.is_staying()) << i;
      ASSERT_EQ(phase.is_ending(), before.is_ending()) << i;
      ASSERT_EQ(phase.is_running(), before.is_running()) << i;
      ASSERT_TRUE(phase.is_over()) << i;
      if (++cycles_over == 5) {
        ++times_over;
        cycles_over = 0;
        phase.reset();
      }
      continue;
    }
    const auto is_back = [](const State state) {
      return state == State::lean || state == State::give_back;
    };
    if (phase.is_ending()) {
      ASSERT_EQ(phase.state(), State::give_back) << i;
    }
    if (is_back(phase.state())) {
      ASSERT_FALSE(phase.is_staying()) << i;
    }
    if (!is_back(before.state()) && is_back(phase.state())) {
      ++times_back;
      ASSERT_EQ(now.answer, Answer::no) << i;
      if (now.over_line < 0.0) continue;
      ASSERT_TRUE(now.is_own_lane_free) << i;
      ASSERT_FALSE(now.is_bound_to_turn) << i;
      ASSERT_FALSE(now.is_lane_won) << i;
      ASSERT_TRUE(now.may_try_again || now.is_pressed) << i;
    }
  }
  // it was in every state, often
  for (const auto state :
       {State::lean, State::look, State::merge, State::commit, State::give_back}) {
    EXPECT_GT(seen[state], 1000) << to_string(state);
  }
  EXPECT_GT(times_over, 100);
  EXPECT_GT(times_back, 100);
}

TEST(ChangePhase, whoPassesIsWaitedForFromTheGoOnNotFromTheLineOn)
{
  // 19:38 on 22 December in the simulator, build k52: before the line nobody kept the room to a car
  // that came past, and the two touched.
  for (const auto state : {State::look, State::merge}) {
    auto change = running(state);
    change.now.keeps_room = true;
    for (int i = 0; i < 20; ++i) {
      EXPECT_EQ(change.step(Answer::stay), state);
      EXPECT_TRUE(change.phase.is_staying());
      EXPECT_TRUE(change.phase.is_running());
    }
    // it is past: the robot is in its own lane, a doubt costs nobody anything there
    change.now.keeps_room = false;
    change.step(Answer::yes);
    EXPECT_FALSE(change.phase.is_staying());
    // a no about somebody else, too young to count, does not take his room from him
    change.now.keeps_room = true;
    EXPECT_EQ(change.step(Answer::no), state);
    EXPECT_TRUE(change.phase.is_staying());
    // and one that counts still means to wait again
    change.now.is_danger = true;
    EXPECT_EQ(change.step(Answer::no), State::lean);
    EXPECT_FALSE(change.phase.is_staying());
  }
}

TEST(ChangePhase, aCycleWithoutItsPlaceDoesNotEndAStayAcrossTheLanes)
{
  auto change = running(State::commit);
  change.step(Answer::stay);
  ASSERT_TRUE(change.phase.is_staying());
  change.now.over_line = std::numeric_limits<double>::lowest();  // no lanes in this cycle
  change.step(Answer::yes);
  EXPECT_TRUE(change.phase.is_staying());
}
