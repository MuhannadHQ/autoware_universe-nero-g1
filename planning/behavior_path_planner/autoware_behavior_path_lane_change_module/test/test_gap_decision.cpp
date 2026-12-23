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
#include "autoware/behavior_path_lane_change_module/decision/gap_decision.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace decision = autoware::behavior_path_planner::lane_change::decision;
using decision::CarFilter;
using decision::GapDecision;
using decision::GapDecisionParameters;
using decision::ObservedCar;
using decision::Phase;
using decision::Reason;
using decision::Situation;
using decision::Verdict;

namespace
{
constexpr double dt = 0.1;
constexpr double lane_width = 3.25;

/// a car that keeps its acceleration and its lateral speed
struct Mover
{
  double x;      // [m] ahead of the ego at t = 0
  double speed;  // [m/s]
  double acceleration{0.0};
  double lateral{lane_width};
  double lateral_speed{0.0};

  [[nodiscard]] ObservedCar at(const double t, const double ego_speed, const char * id) const
  {
    ObservedCar car;
    car.id = id;
    car.x = x + (speed - ego_speed) * t + acceleration * t * t / 2.0;
    car.lateral = lateral + lateral_speed * t;
    car.speed = speed + acceleration * t;
    car.length = 4.5;
    car.width = 1.8;
    return car;
  }
};

Situation situation_at(const double t, const double ego_speed, const Phase phase = Phase::waiting)
{
  Situation s;
  s.time = t;
  s.phase = phase;
  s.ego_speed = ego_speed;
  s.lane_width = lane_width;
  s.to_line = decision::line_within_shift(2.0 * ego_speed, 6.0 * ego_speed);
  return s;
}

/// one planning cycle
Verdict ask(
  GapDecision & gap, const Situation & situation, const std::vector<ObservedCar> & cars = {})
{
  gap.observe(situation.time, situation.lane_width, cars, situation.ego_speed);
  return gap.decide(situation);
}

/// the last answer after `seconds` of one car beside a rolling ego
Verdict after(
  GapDecision & gap, const double seconds, const double ego_speed, const Mover & mover,
  const Phase phase = Phase::waiting, const double from = 0.0)
{
  Verdict verdict;
  for (double t = from; t < from + seconds - dt / 2.0; t += dt) {
    verdict = ask(gap, situation_at(t, ego_speed, phase), {mover.at(t, ego_speed, "a")});
  }
  return verdict;
}
/// a car behind at `speed` that would have to brake with `brake` if the ego goes on
ObservedCar car_that_needs(const double brake, const double speed, const Situation & s)
{
  const GapDecisionParameters p;
  auto car = Mover{0.0, speed}.at(0.0, 0.0, "other");
  for (car.x = -80.0; car.x < 0.0; car.x += 0.01) {
    decision::FilteredCar filtered;
    filtered.x = car.x;
    filtered.lateral = car.lateral;
    filtered.speed = car.speed;
    filtered.length = car.length;
    filtered.width = car.width;
    filtered.known_for = 1.0;
    filtered.in_target_lane = true;
    if (decision::judge_car(filtered, s, decision::time_to_line(s, p), p).brake >= brake) break;
  }
  return car;
}
}  // namespace

TEST(CarFilter, oneWildSpeedRowChangesNothing)
{
  CarFilter filter;
  for (int i = 0; i <= 10; ++i) {
    auto car = Mover{-20.0, 5.0}.at(i * dt, 5.0, "a");
    if (i == 10) car.speed = 15.0;
    filter.update(i * dt, lane_width, {car}, 5.0);
  }
  EXPECT_DOUBLE_EQ(filter.cars().at("a").speed, 5.0);
  EXPECT_LT(filter.cars().at("a").speed_gain, 0.1);
}

TEST(CarFilter, accelerationIsTheSlopeOfOneSecond)
{
  CarFilter filter;
  for (int i = 0; i <= 10; ++i) {
    filter.update(i * dt, lane_width, {Mover{-20.0, 8.0, -1.5}.at(i * dt, 5.0, "a")}, 5.0);
  }
  EXPECT_NEAR(filter.cars().at("a").acceleration, -1.5, 1e-6);
}

TEST(CarFilter, aNewTrackThatFindsItsSpeedDoesNotSpeedUp)
{
  // 20 Dec 13:40: first seen 20 m behind, its reported speed ran up by 1 m/s in half a second
  CarFilter filter;
  double time = 0.0;
  for (const double speed : {1.9, 2.1, 2.4, 2.6, 2.8, 2.9, 3.0, 3.0, 3.1, 3.1, 3.1}) {
    auto car = Mover{-20.0, 0.0}.at(0.0, 0.0, "a");
    car.speed = speed;
    filter.update(time, lane_width, {car}, 1.0);
    EXPECT_DOUBLE_EQ(filter.cars().at("a").acceleration, 0.0) << time;
    EXPECT_LT(filter.cars().at("a").speed_gain, 0.3) << time;
    time += dt;
  }
}

TEST(CarFilter, smallAccelerationIsNoise)
{
  CarFilter filter;
  for (int i = 0; i <= 10; ++i) {
    filter.update(i * dt, lane_width, {Mover{-20.0, 8.0, 0.3}.at(i * dt, 5.0, "a")}, 5.0);
  }
  EXPECT_DOUBLE_EQ(filter.cars().at("a").acceleration, 0.0);
}

TEST(CarFilter, oneJumpOfTheTrackIsNotAMoveSideways)
{
  CarFilter filter;
  for (int i = 0; i <= 10; ++i) {
    filter.update(
      i * dt, lane_width, {Mover{0.0, 5.0, 0.0, i < 8 ? 6.5 : 5.2}.at(i * dt, 5.0, "a")}, 5.0);
  }
  EXPECT_GT(filter.cars().at("a").lateral_speed, -0.5);
}

TEST(CarFilter, aRealMoveSidewaysIsSeen)
{
  CarFilter filter;
  for (int i = 0; i <= 10; ++i) {
    filter.update(i * dt, lane_width, {Mover{0.0, 5.0, 0.0, 6.5, -1.1}.at(i * dt, 5.0, "a")}, 5.0);
  }
  EXPECT_NEAR(filter.cars().at("a").lateral_speed, -1.1, 1e-6);
}

TEST(CarFilter, theLaneOfACarDoesNotFlicker)
{
  CarFilter filter;
  const auto put = [&](const double t, const double overlap) {
    auto car = Mover{0.0, 5.0}.at(0.0, 5.0, "a");
    car.lateral = 1.5 * lane_width + car.width / 2.0 - overlap;
    filter.update(t, lane_width, {car}, 5.0);
    return filter.cars().at("a").in_target_lane;
  };
  EXPECT_FALSE(put(0.0, 0.25));
  EXPECT_TRUE(put(0.1, 0.35));
  EXPECT_TRUE(put(0.2, 0.25));
  EXPECT_FALSE(put(0.3, 0.05));
}

TEST(CarFilter, theSameMomentTwiceIsOneRowAndAnOlderOneStartsAgain)
{
  CarFilter filter;
  for (int i = 0; i <= 10; ++i) {
    const auto car = Mover{-20.0, 8.0, -1.5}.at(i * dt, 5.0, "a");
    filter.update(i * dt, lane_width, {car}, 5.0);
    filter.update(i * dt, lane_width, {car}, 5.0);
  }
  EXPECT_NEAR(filter.cars().at("a").acceleration, -1.5, 1e-6);
  filter.update(0.3, lane_width, {Mover{-20.0, 8.0}.at(0.0, 5.0, "a")}, 5.0);
  EXPECT_DOUBLE_EQ(filter.cars().at("a").acceleration, 0.0);
  EXPECT_DOUBLE_EQ(filter.cars().at("a").speed, 8.0);
}

TEST(CarFilter, aLostTrackIsKeptForOneSecond)
{
  CarFilter filter;
  filter.update(0.0, lane_width, {Mover{0.0, 5.0}.at(0.0, 5.0, "a")}, 5.0);
  filter.update(0.9, lane_width, {}, 5.0);
  EXPECT_EQ(filter.cars().size(), 1U);
  filter.update(1.1, lane_width, {}, 5.0);
  EXPECT_TRUE(filter.cars().empty());
}

TEST(GapDecision, anEmptyLaneIsTakenAfterHalfASecond)
{
  GapDecision gap;
  EXPECT_FALSE(ask(gap, situation_at(0.0, 4.0)).go);
  EXPECT_EQ(ask(gap, situation_at(0.4, 4.0)).reason, Reason::counting);
  EXPECT_TRUE(ask(gap, situation_at(0.5, 4.0)).go);
}

TEST(GapDecision, aFasterCarAheadNeverBlocks)
{
  GapDecision gap;
  EXPECT_TRUE(after(gap, 1.0, 4.0, {8.0, 7.0}).go);
}

TEST(GapDecision, aSlowerCarCloseAheadBlocks)
{
  GapDecision gap;
  const auto verdict = after(gap, 1.0, 5.0, {24.0, 2.0});
  EXPECT_FALSE(verdict.go);
  EXPECT_EQ(verdict.reason, Reason::ahead_brakes);
}

TEST(GapDecision, aCarBesideBlocks)
{
  GapDecision gap;
  const auto verdict = after(gap, 1.0, 5.0, {0.5, 5.0});
  EXPECT_FALSE(verdict.go);
  EXPECT_EQ(verdict.reason, Reason::beside);
  EXPECT_EQ(verdict.car, "a");
}

TEST(GapDecision, aFastCarBehindBlocksWithItsNumbers)
{
  GapDecision gap;
  const auto verdict = after(gap, 1.0, 4.0, {-35.0, 11.0});
  EXPECT_FALSE(verdict.go);
  EXPECT_EQ(verdict.reason, Reason::behind_brakes);
  EXPECT_GT(verdict.brake, verdict.limit);
}

TEST(GapDecision, aSlowerCarBehindDoesNotBlock)
{
  GapDecision gap;
  EXPECT_TRUE(after(gap, 1.0, 5.0, {-12.0, 4.0}).go);
}

TEST(GapDecision, aCarThatCreepsBehindIsADriverNotAnObstacle)
{
  // marks_1340_nochase, 45.2 s: a car that let the robot in crept at 0.5 m/s, 2.8 m behind; the
  // path check took it for something standing in the way and cancelled the change
  const GapDecisionParameters p;
  decision::FilteredCar behind;
  behind.length = 4.5;
  behind.x = -p.ego_rear - 2.8 - 2.25;
  behind.speed = 0.5;
  EXPECT_TRUE(decision::is_judged(behind, p));
  behind.speed = 0.0;
  EXPECT_TRUE(decision::is_judged(behind, p));
  auto beside = behind;
  beside.x = 0.0;
  EXPECT_FALSE(decision::is_judged(beside, p));  // a standing thing: the path check
  beside.speed = 1.5;
  EXPECT_TRUE(decision::is_judged(beside, p));

  GapDecision gap;
  EXPECT_TRUE(after(gap, 1.0, 1.0, {-5.4, 0.5}, Phase::merging).go);
}

TEST(CarFilter, anUnseenCarMovesOnAndIsNotCountedAsSeen)
{
  CarFilter filter;
  for (int i = 0; i <= 5; ++i) {
    filter.update(i * dt, lane_width, {Mover{-20.0, 11.0}.at(i * dt, 5.0, "a")}, 5.0);
  }
  EXPECT_TRUE(filter.is_seen("a"));
  for (int i = 6; i <= 10; ++i) filter.update(i * dt, lane_width, {}, 5.0);
  EXPECT_FALSE(filter.is_seen("a"));
  EXPECT_NEAR(filter.cars().at("a").x, -20.0 + 6.0 * 1.0, 1e-6);
}

TEST(CarFilter, forgetsEverythingWhenTheClockGoesBack)
{
  CarFilter filter;
  filter.update(50.0, lane_width, {Mover{-20.0, 8.0}.at(0.0, 5.0, "a")}, 5.0);
  filter.update(3.0, lane_width, {Mover{-30.0, 8.0}.at(0.0, 5.0, "b")}, 5.0);
  EXPECT_EQ(filter.find("a"), nullptr);
  EXPECT_DOUBLE_EQ(filter.cars().at("b").known_for, 0.0);
}

TEST(GapDecision, theLineIsNearWhenTheSidewaysMoveIsUnderWay)
{
  const GapDecisionParameters p;
  auto s = situation_at(0.0, 5.5, Phase::merging);
  s.to_line = decision::line_within_shift(-9.6, 17.9);  // 35 % of the move is done
  EXPECT_LT(decision::time_to_line(s, p), 0.05);
  s.to_line = decision::line_within_shift(11.0, 38.5);
  EXPECT_NEAR(decision::time_to_line(s, p), 20.6 / 5.5, 0.4);  // it still speeds up a little
}

TEST(GapDecision, aStandingThingInTheEgoLaneBlocksTheWayBack)
{
  const GapDecision gap;
  constexpr double half_width = 0.41;
  const auto blocks = [&](const double x, const double lateral) {
    return gap.blocks_return({x, lateral, 2.3, 0.95}, 1.8, half_width, 5.5);
  };
  EXPECT_TRUE(blocks(0.0, 0.0));    // beside, in the ego lane
  EXPECT_TRUE(blocks(10.0, -0.5));  // the ego could not stop behind it
  EXPECT_FALSE(blocks(30.0, 0.0));  // it can
  EXPECT_FALSE(blocks(-5.0, 0.0));  // passed
  EXPECT_FALSE(blocks(0.0, -2.2));  // parked at the kerb
  EXPECT_FALSE(blocks(0.0, 4.0));   // on the far side of the target lane

  // a bicycle in the lane the ego would go back to
  const auto rides = [&](const double x, const double speed) {
    return gap.blocks_return({x, 0.0, 0.9, 0.35, speed}, 1.8, half_width, 3.0);
  };
  EXPECT_FALSE(rides(-6.0, 3.0));  // it stays behind
  EXPECT_TRUE(rides(-6.0, 6.0));   // it is beside before the ego is back
  EXPECT_FALSE(rides(-15.0, 6.0));
}

TEST(GapDecision, aCarThatPullsOutFromBehindTheEgoIntoTheSameLaneBlocks)
{
  // it is still in the ego's own lane when both begin
  GapDecision a;
  GapDecision b;
  EXPECT_TRUE(after(a, 1.0, 4.0, {-14.0, 9.0, 0.0, 0.3}).go);
  EXPECT_FALSE(after(b, 1.0, 4.0, {-14.0, 9.0, 0.0, 0.3, 0.8}).go);
  // 22 December, 16:17 in the simulator: the follower only swung by 0.8 m in its lane
  GapDecision c;
  EXPECT_TRUE(after(c, 1.0, 4.0, {-14.0, 9.0, 0.0, -0.8, 0.8}).go);
}

TEST(GapDecision, aMotorcycleOnTheLineBehindBlocks)
{
  const GapDecisionParameters p;
  auto s = situation_at(0.0, 3.0);
  s.ego_lateral = 0.6;
  s.ego_half_width = 0.41;
  decision::FilteredCar motorcycle;
  motorcycle.x = -12.0;
  motorcycle.speed = 11.0;
  motorcycle.length = 2.0;
  motorcycle.width = 0.7;
  motorcycle.known_for = 2.0;
  const auto blocks = [&](const double lateral) {
    motorcycle.lateral = lateral;
    return decision::judge_car(motorcycle, s, decision::time_to_line(s, p), p).blocks;
  };
  EXPECT_TRUE(blocks(0.5 * lane_width));
  EXPECT_FALSE(blocks(0.0));               // behind the ego in its own lane
  EXPECT_FALSE(blocks(-1.3));              // on the other side
  EXPECT_FALSE(blocks(2.0 * lane_width));  // in the lane beyond
}

TEST(GapDecision, aCarThatComesTheWrongWayInTheTargetLaneBlocks)
{
  GapDecision a;
  GapDecision b;
  GapDecision c;
  EXPECT_FALSE(after(a, 1.0, 4.0, {35.0, -6.0}).go);
  EXPECT_TRUE(after(b, 1.0, 4.0, {-20.0, -6.0}).go);  // it is past
  // on its own road beyond the target lane
  EXPECT_TRUE(after(c, 1.0, 4.0, {35.0, -6.0, 0.0, 2.0 * lane_width, -0.6}).go);
}

TEST(GapDecision, aCarBehindThatSlowsLetsTheEgoIn)
{
  const Mover steady{-22.0, 7.5};
  auto braking = steady;
  braking.acceleration = -2.0;
  GapDecision a;
  GapDecision b;
  EXPECT_FALSE(after(a, 1.2, 4.0, steady).go);
  EXPECT_TRUE(after(b, 1.2, 4.0, braking).go);
}

TEST(GapDecision, aCloseCarThatHasSlowedDownButIsStillFasterBlocksAStart)
{
  // 22 December, 17:17 in the simulator: 1.7 m behind on the side of the change, down from 7 to
  // 4.3 m/s, the robot at 3.8 m/s
  const GapDecisionParameters p;
  auto s = situation_at(0.0, 3.8);
  s.ego_half_width = 0.41;
  decision::FilteredCar car;
  car.length = 4.5;
  car.width = 1.9;
  car.lateral = 1.75;
  car.in_target_lane = true;
  car.known_for = 2.0;
  car.acceleration = -1.0;
  const auto blocks = [&](const double gap, const double speed) {
    car.x = -p.ego_rear - gap - car.length / 2.0;
    car.speed = speed;
    return decision::judge_car(car, s, decision::time_to_line(s, p), p).blocks;
  };
  EXPECT_TRUE(blocks(1.7, 4.3));
  EXPECT_FALSE(blocks(1.7, 3.5));  // the gap grows
  EXPECT_FALSE(blocks(2.5, 4.3));
  s.phase = Phase::merging;
  EXPECT_FALSE(blocks(1.7, 4.3));  // a running change is not turned back for it
}

TEST(GapDecision, aCarBehindThatReallySpeedsUpBlocks)
{
  GapDecision gap;
  const auto verdict = after(gap, 1.6, 4.0, {-20.0, 3.5, 1.5});
  EXPECT_FALSE(verdict.go);
  EXPECT_EQ(verdict.reason, Reason::behind_speeds);
}

TEST(GapDecision, aCarThatSpeedsUpBehindStopsAStartButNotARunningChange)
{
  // 34 m back and 2 m/s faster by now: a running change asks only how hard he has to brake
  const Mover car{-36.0, 3.5, 1.4};
  GapDecision waiting;
  const auto start = after(waiting, 1.5, 3.5, car);
  EXPECT_FALSE(start.go);
  EXPECT_EQ(start.reason, Reason::behind_speeds);
  GapDecision running;
  EXPECT_EQ(after(running, 1.5, 3.5, car, Phase::merging).reason, Reason::none);
}

TEST(GapDecision, aCarInTheLaneBeyondCountsOnlyWhenItMovesIn)
{
  const double beyond = 2.0 * lane_width;
  GapDecision a;
  GapDecision b;
  EXPECT_TRUE(after(a, 1.2, 5.0, {0.0, 5.0, 0.0, beyond}).go);
  EXPECT_FALSE(after(b, 1.2, 5.0, {0.0, 5.0, 0.0, beyond, -1.1}).go);
}

TEST(GapDecision, theOwnFollowerDoesNotBlock)
{
  GapDecision gap;
  EXPECT_TRUE(after(gap, 1.0, 5.0, {-8.0, 6.0, 0.0, 0.0}).go);
}

TEST(GapDecision, aShortViewBlocksTheStartButNotARunningChange)
{
  GapDecision gap;
  auto s = situation_at(0.0, 4.0);
  s.clear_view = 12.0;
  s.needed_view = 26.0;
  ask(gap, s);
  s.time = 1.0;
  EXPECT_EQ(ask(gap, s).reason, Reason::short_view);
  s.phase = Phase::merging;
  EXPECT_TRUE(ask(gap, s).go);
}

TEST(GapDecision, aHiddenLaneIsFeltOutSlowlyOnceTheLeanIsOut)
{
  GapDecision gap;
  auto s = situation_at(0.0, 1.5);
  s.clear_view = 12.0;
  s.needed_view = 32.0;
  s.may_feel_out = true;
  EXPECT_FALSE(ask(gap, s).go);  // not before the lane beside is free for a moment
  s.time = 0.5;
  const auto verdict = ask(gap, s);
  EXPECT_TRUE(verdict.go);
  EXPECT_TRUE(verdict.is_gradual);
  s.clear_view = 40.0;
  EXPECT_FALSE(ask(gap, s).is_gradual);  // the lane is seen: nothing to feel out
}

TEST(GapDecision, aCarThatComesOutOfTheHiddenPartTurnsTheChangeBack)
{
  GapDecision gap;
  auto s = situation_at(0.0, 1.5);
  s.clear_view = 12.0;
  s.needed_view = 32.0;
  s.may_feel_out = true;
  ask(gap, s);
  s.time = 0.5;
  ASSERT_TRUE(ask(gap, s).go);
  bool go = true;
  for (double t = 0.6; t < 1.6; t += dt) {
    auto moving = situation_at(t, 1.5, Phase::merging);
    go = ask(gap, moving, {Mover{-16.0, 8.0}.at(t - 0.6, 1.5, "hidden")}).go;
    if (!go) break;
  }
  EXPECT_FALSE(go);
}

TEST(GapDecision, aHiddenLaneWithACarInItIsNotFeltOut)
{
  GapDecision gap;
  for (double t = 0.0; t < 1.0; t += dt) {
    auto s = situation_at(t, 1.5);
    s.clear_view = 12.0;
    s.needed_view = 32.0;
    s.may_feel_out = true;
    EXPECT_FALSE(ask(gap, s, {Mover{-12.0, 6.0}.at(t, 1.5, "a")}).go);
  }
}

TEST(GapDecision, aRunningChangeForgivesHalfASecond)
{
  GapDecision gap;
  ASSERT_TRUE(after(gap, 1.0, 4.0, {-90.0, 4.0}).go);
  const auto blocked = [&](const double t) {
    const auto s = situation_at(t, 4.0, Phase::merging);
    return ask(gap, s, {car_that_needs(2.8, 8.0, s)});
  };
  blocked(1.0);  // far away and just seen: not counted yet
  const auto held = blocked(1.5);
  EXPECT_TRUE(held.go);
  EXPECT_EQ(held.reason, Reason::behind_brakes);
  EXPECT_NEAR(held.brake, 2.8, 0.1);
  EXPECT_TRUE(blocked(2.0).go);
  EXPECT_FALSE(blocked(2.1).go);
}

TEST(GapDecision, aSlowCarCloseBehindIsForgivenForAMoment)
{
  GapDecision gap;
  ASSERT_TRUE(after(gap, 1.0, 1.0, {-60.0, 1.0}).go);
  // at a walking pace it comes closer than a driver likes: no danger yet
  const auto close_behind = [&](const double t) {
    return ask(gap, situation_at(t, 1.0, Phase::merging), {Mover{-8.3, 2.6}.at(0.0, 0.0, "slow")});
  };
  const auto held = close_behind(1.0);
  EXPECT_TRUE(held.go);
  EXPECT_EQ(held.reason, Reason::behind_brakes);
  EXPECT_EQ(held.brake, decision::Demand::no_room);
  EXPECT_TRUE(close_behind(1.4).go);
  EXPECT_FALSE(close_behind(1.7).go);
}

TEST(GapDecision, aRunningChangeIsTakenBackAtOnceWhenItIsDangerous)
{
  GapDecision gap;
  ASSERT_TRUE(after(gap, 1.0, 4.0, {-60.0, 4.0}).go);
  EXPECT_FALSE(after(gap, 0.1, 4.0, {-12.0, 12.0}, Phase::merging, 1.0).go);
}

TEST(GapDecision, afterATakeBackTheNextGoNeedsOneSecond)
{
  GapDecision gap;
  ASSERT_TRUE(after(gap, 1.0, 4.0, {-60.0, 4.0}).go);
  ASSERT_FALSE(after(gap, 0.1, 4.0, {-12.0, 12.0}, Phase::merging, 1.0).go);
  // the module that was taken back is gone, the next one asks after a pause
  EXPECT_FALSE(ask(gap, situation_at(4.0, 4.0)).go);
  EXPECT_FALSE(ask(gap, situation_at(4.4, 4.0)).go);
  EXPECT_FALSE(ask(gap, situation_at(4.8, 4.0)).go);
  EXPECT_TRUE(ask(gap, situation_at(5.0, 4.0)).go);
}

TEST(GapDecision, aTakeBackIsRememberedWhenTheDangerGetsLess)
{
  GapDecision gap;
  ASSERT_TRUE(after(gap, 1.0, 4.0, {-60.0, 4.0}).go);
  ASSERT_FALSE(after(gap, 0.1, 4.0, {-12.0, 12.0}, Phase::merging, 1.0).go);
  // two cycles later another car asks for a brake a running change forgives for a while
  const auto s = situation_at(2.0, 4.0, Phase::merging);
  const auto later = situation_at(2.4, 4.0, Phase::merging);
  ask(gap, s, {car_that_needs(2.8, 8.0, s)});
  const auto held = ask(gap, later, {car_that_needs(2.8, 8.0, later)});
  ASSERT_TRUE(held.go);
  ASSERT_EQ(held.reason, Reason::behind_brakes);
  for (const double t : {2.8, 3.2, 3.6}) {
    ask(gap, situation_at(t, 4.0));  // the car is gone from 2.4 s on, forgotten at 3.4 s
  }
  EXPECT_FALSE(ask(gap, situation_at(4.0, 4.0)).go);
  EXPECT_FALSE(ask(gap, situation_at(4.4, 4.0)).go);
  EXPECT_TRUE(ask(gap, situation_at(4.6, 4.0)).go);
}

TEST(GapDecision, aTakeBackLongAgoCountsNoMore)
{
  GapDecision gap;
  ASSERT_TRUE(after(gap, 1.0, 4.0, {-60.0, 4.0}).go);
  ASSERT_FALSE(after(gap, 0.1, 4.0, {-12.0, 12.0}, Phase::merging, 1.0).go);
  EXPECT_FALSE(ask(gap, situation_at(9.0, 4.0)).go);
  EXPECT_FALSE(ask(gap, situation_at(9.4, 4.0)).go);
  EXPECT_TRUE(ask(gap, situation_at(9.5, 4.0)).go);
}

TEST(GapDecision, safeBeforeAPauseDoesNotCount)
{
  GapDecision gap;
  ASSERT_TRUE(after(gap, 1.0, 4.0, {-60.0, 4.0}).go);
  EXPECT_FALSE(ask(gap, situation_at(10.0, 4.0)).go);
  EXPECT_TRUE(ask(gap, situation_at(10.5, 4.0)).go);
}

TEST(GapDecision, aFarCarSeenForAMomentDoesNotTurnAChangeBack)
{
  GapDecision gap;
  ASSERT_TRUE(after(gap, 1.0, 4.0, {-90.0, 4.0}).go);
  const Mover ghost{-30.0, 14.0};
  const auto at = [&](const double t) {
    return ask(gap, situation_at(t, 4.0, Phase::merging), {ghost.at(t - 1.0, 4.0, "ghost")});
  };
  EXPECT_EQ(at(1.0).reason, Reason::none);
  EXPECT_EQ(at(1.2).reason, Reason::none);
  EXPECT_FALSE(at(1.3).go);
}

TEST(GapDecision, theWayBackIsFreeWhenOnlyTheTargetLaneHasACar)
{
  GapDecision gap;
  after(gap, 1.0, 5.0, {-2.0, 5.0}, Phase::merging);
  EXPECT_TRUE(gap.may_return(situation_at(1.0, 5.0, Phase::merging)).go);
}

TEST(GapDecision, theFollowerInTheEgoLaneClosesTheWayBackWhenItIsBeside)
{
  GapDecision beside;
  Mover follower{-2.0, 5.0};
  follower.lateral = 0.0;
  after(beside, 1.0, 5.0, follower, Phase::merging);
  const auto verdict = beside.may_return(situation_at(1.0, 5.0, Phase::merging));
  EXPECT_FALSE(verdict.go);
  EXPECT_EQ(verdict.reason, Reason::beside);

  GapDecision behind;
  follower.x = -15.0;
  after(behind, 1.0, 5.0, follower, Phase::merging);
  EXPECT_TRUE(behind.may_return(situation_at(1.0, 5.0, Phase::merging)).go);
}

TEST(GapDecision, theCarsAreKnownBeforeAChangeIsWanted)
{
  GapDecision gap;
  for (double t = 0.0; t < 1.6; t += dt) {
    gap.observe(t, lane_width, {Mover{-20.0, 3.5, 1.5}.at(t, 4.0, "a")}, 4.0);
  }
  EXPECT_EQ(gap.decide(situation_at(1.6, 4.0)).reason, Reason::behind_speeds);
}

TEST(GapDecision, whoIsPastBeforeTheLineIsLetByAndNamed)
{
  // 19:38 on 22 December in the simulator, build k52: the change was approved with a car 7.4 m
  // behind at 11.6 m/s, the robot at 5.1. It would have been past at the line, and nobody said that
  // it still had to come past the robot.
  constexpr double ego_speed = 5.1;
  auto s = situation_at(100.0, ego_speed, Phase::merging);
  const auto let_by = [&](const Mover & mover) {
    GapDecision gap;
    const auto verdict = ask(gap, s, {mover.at(0.0, ego_speed, "a")});
    return verdict.go && verdict.lets_by == std::vector<std::string>{"a"};
  };
  const double behind = -10.0;
  EXPECT_TRUE(let_by({behind, 11.6, 0.0, 2.7}));
  EXPECT_TRUE(let_by({-1.0, 11.6, 0.0, 2.7}));   // beside
  EXPECT_FALSE(let_by({8.0, 11.6, 0.0, 2.7}));   // past
  EXPECT_FALSE(let_by({-45.0, 7.0, 0.0, 3.0}));  // it follows
  EXPECT_FALSE(let_by({behind, 6.0, 0.0, 0.1}));  // behind the robot in its own lane
  EXPECT_FALSE(let_by({behind, 11.6, 0.0, -2.7}));  // on the other side
}

TEST(GapDecision, theLineIsReachedWhenThoseItLetsByArePast)
{
  constexpr double ego_speed = 5.1;
  const Mover passing{-10.0, 11.6, 0.0, 2.7};
  // the same car, 1.5 s on: beside the robot, and the line is near
  auto near_line = situation_at(101.5, ego_speed, Phase::merging);
  near_line.to_line = 1.0;
  GapDecision fresh;
  EXPECT_EQ(ask(fresh, near_line, {passing.at(1.5, ego_speed, "a")}).reason, Reason::beside);
  GapDecision gap;
  Verdict verdict;
  for (double t = 0.0; t < 1.45; t += dt) {
    verdict = ask(
      gap, situation_at(100.0 + t, ego_speed, Phase::merging), {passing.at(t, ego_speed, "a")});
    ASSERT_TRUE(verdict.go) << t;
    ASSERT_EQ(verdict.lets_by, std::vector<std::string>{"a"}) << t;
  }
  verdict = ask(gap, near_line, {passing.at(1.5, ego_speed, "a")});
  EXPECT_EQ(verdict.reason, Reason::none);
  EXPECT_EQ(verdict.lets_by, std::vector<std::string>{"a"});
}

TEST(GapDecision, whoIsHeldIsAtTheLineLaterForTheNextCarToo)
{
  // Behind the one that is let by comes another, as fast: he has to be judged by when the robot is
  // really there.
  constexpr double ego_speed = 5.1;
  const auto brake_of_next = [&](const bool is_held) {
    GapDecision gap;
    Verdict verdict;
    for (double t = 0.0; t < 1.05; t += dt) {
      auto s = situation_at(100.0 + t, ego_speed, Phase::merging);
      s.to_line = 11.0;
      s.is_held = is_held && t > 0.0;
      verdict = ask(
        gap, s,
        {Mover{-10.0, 11.6, 0.0, 2.7}.at(t, ego_speed, "a"),
         Mover{-38.0, 11.6, 0.0, 3.0}.at(t, ego_speed, "b")});
    }
    return verdict;
  };
  EXPECT_EQ(brake_of_next(false).reason, Reason::none);
  EXPECT_EQ(brake_of_next(true).reason, Reason::behind_brakes);
  EXPECT_EQ(brake_of_next(true).car, "b");
}

