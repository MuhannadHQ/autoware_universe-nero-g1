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
#include "autoware/behavior_path_lane_change_module/decision/wait_plan.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace decision = autoware::behavior_path_planner::lane_change::decision;
using decision::FilteredCar;
using decision::GapDecisionParameters;
using decision::Waiting;
using decision::WaitPlan;
using decision::WaitPlanner;
using decision::WaitSituation;
using Cars = std::map<std::string, FilteredCar>;

namespace
{
constexpr double lane_width = 3.1;

FilteredCar car_at(const double x, const double speed, const double lateral = lane_width)
{
  FilteredCar car;
  car.x = x;
  car.speed = speed;
  car.lateral = lateral;
  car.length = 4.5;
  car.width = 1.8;
  car.known_for = 3.0;
  car.in_target_lane = lateral == lane_width;
  return car;
}

WaitSituation rolling(const double speed, const double to_last_place)
{
  WaitSituation s;
  s.ego_speed = speed;
  s.lane_width = lane_width;
  s.to_last_place = to_last_place;
  s.to_line = std::max(6.5, 2.5 + 3.0 * speed);
  s.free_speed = 5.5;
  return s;
}

struct Drive
{
  double least_speed;
  std::optional<double> went_at;  // [s]
};

/// the ego follows the plan, the cars keep their speed
Drive drive(WaitPlanner & planner, WaitSituation s, Cars cars, const double seconds)
{
  constexpr double dt = 0.1;
  const GapDecisionParameters gap;
  Drive result{s.ego_speed, {}};
  for (double t = 0.0; t < seconds; t += dt) {
    s.time = t;
    const auto plan = planner.plan(s, cars, gap);
    if (plan.waiting == Waiting::for_go) {
      result.went_at = t;
      return result;
    }
    const double last = std::sqrt(2.0 * 0.8 * std::max(0.0, s.to_last_place));
    const double aim = plan.stops ? std::min(plan.speed, last) : plan.speed;
    s.ego_speed = std::clamp(aim, s.ego_speed - 0.8 * dt, s.ego_speed + 0.4 * dt);
    s.to_last_place -= s.ego_speed * dt;
    for (auto & [id, car] : cars) car.x += (car.speed - s.ego_speed) * dt;
    result.least_speed = std::min(result.least_speed, s.ego_speed);
  }
  return result;
}
}  // namespace

TEST(WaitPlan, anEmptyLaneIsNoReasonToSlowDown)
{
  WaitPlanner planner;
  const auto plan = planner.plan(rolling(4.0, 10.0), {}, {});
  EXPECT_EQ(plan.waiting, Waiting::for_go);
  EXPECT_DOUBLE_EQ(plan.speed, 5.5);
}

TEST(WaitPlan, aCarThatPassesIsNoReasonToStop)
{
  // 13:40 on 20 December: 10 m to the last place, a car 11 m behind at 6.7 m/s
  WaitPlanner planner;
  const auto s = rolling(2.6, 10.3);
  const auto plan = planner.plan(s, {{"passer", car_at(-13.5, 6.7)}}, {});
  EXPECT_EQ(plan.waiting, Waiting::for_gap);
  EXPECT_EQ(plan.gap_behind, "passer");
  EXPECT_GT(plan.speed, 1.0);
  const auto driven = drive(planner, s, {{"passer", car_at(-13.5, 6.7)}}, 12.0);
  ASSERT_TRUE(driven.went_at);
  EXPECT_LT(*driven.went_at, 5.0);
  EXPECT_GT(driven.least_speed, 1.0);
}

TEST(WaitPlan, theGapBetweenTwoCarsIsMetWhileRolling)
{
  Cars cars;
  for (int i = 0; i < 4; ++i) cars["near" + std::to_string(i)] = car_at(3.0 - 12.0 * i, 6.0);
  cars["after the gap"] = car_at(-75.0, 6.0);
  WaitPlanner planner;
  const auto driven = drive(planner, rolling(2.5, 24.0), cars, 25.0);
  ASSERT_TRUE(driven.went_at);
  EXPECT_LT(*driven.went_at, 12.0);
  EXPECT_GT(driven.least_speed, 0.9);
}

TEST(WaitPlan, withoutAGapItGetsSlowerStepByStepAndKeepsRolling)
{
  Cars cars;
  for (int i = 0; i < 25; ++i) cars["c" + std::to_string(100 + i)] = car_at(3.0 - 9.0 * i, 6.0);
  WaitPlanner planner;
  const auto first = planner.plan(rolling(2.5, 24.0), cars, {});
  EXPECT_EQ(first.waiting, Waiting::for_any);
  EXPECT_TRUE(first.stops);
  EXPECT_NEAR(first.speed, 3.0, 1e-6);
  const auto near = WaitPlanner{}.plan(rolling(1.0, 2.0), cars, {});
  EXPECT_DOUBLE_EQ(near.speed, 0.6);
  const auto driven = drive(planner, rolling(2.5, 24.0), cars, 15.0);
  EXPECT_FALSE(driven.went_at);
  EXPECT_GT(driven.least_speed, 0.5);
}

TEST(WaitPlan, theRoadGoesOnItIsNotBlockedForAStream)
{
  Cars cars;
  for (int i = 0; i < 25; ++i) cars["c" + std::to_string(100 + i)] = car_at(3.0 - 9.0 * i, 6.0);
  auto s = rolling(4.0, 5.0);
  s.goes_on = true;
  const auto plan = WaitPlanner{}.plan(s, cars, {});
  EXPECT_EQ(plan.waiting, Waiting::passing_on);
  EXPECT_FALSE(plan.stops);
  EXPECT_GE(plan.speed, 3.0);
}

TEST(WaitPlan, theRoadGoesOnTheLastCarIsWaitedForButNotLongerThanTenSeconds)
{
  // 20:34 on 20 December: a car at 15 km/h comes up beside, the turn right ahead
  auto s = rolling(2.0, 4.0);
  s.goes_on = true;
  const Cars cars{{"beside", car_at(-8.0, 4.2)}};
  WaitPlanner planner;
  const auto plan = planner.plan(s, cars, {});
  EXPECT_EQ(plan.waiting, Waiting::for_gap);
  EXPECT_TRUE(plan.stops);
  // a car that never gets past
  const Cars slow{{"beside", car_at(-1.0, 1.2)}};
  s.ego_speed = 0.0;
  s.to_last_place = 1.0;
  WaitPlan last;
  int stopped = 0;
  for (s.time = 1.0; s.time < 20.0; s.time += 0.1) {
    last = planner.plan(s, slow, {});
    if (last.stops) ++stopped;
  }
  EXPECT_FALSE(last.stops);
  EXPECT_LE(stopped, 101);
}

TEST(WaitPlan, theRoadGoesOnItDoesNotPassTheLastPlaceWhileItsGapIsThere)
{
  // 13:59 on 20 December in the simulator, build k37: the gap was there and its second was being
  // counted, the robot rolled on over the last place, and the U-turn was lost.
  auto s = rolling(1.0, 1.0);
  s.goes_on = true;
  s.reserve = 2.5;
  WaitPlanner planner;
  const auto plan = planner.plan(s, {}, {});
  EXPECT_EQ(plan.waiting, Waiting::for_go);
  EXPECT_TRUE(plan.stops);
  EXPECT_LT(planner.speed_at(1.0, plan, s), 0.05);
  // too fast for a gentle stop there: it rolls on
  auto fast = rolling(5.5, 1.0);
  fast.goes_on = true;
  EXPECT_FALSE(WaitPlanner{}.plan(fast, {}, {}).stops);
  // a gap that is there and still not taken holds it for ten seconds
  s.ego_speed = 0.0;
  s.to_last_place = 0.0;
  int stopped = 0;
  WaitPlan last;
  for (s.time = 0.1; s.time < 20.0; s.time += 0.1) {
    last = planner.plan(s, {}, {});
    if (last.stops) ++stopped;
  }
  EXPECT_FALSE(last.stops);
  EXPECT_GT(stopped, 90);
  EXPECT_LE(stopped, 101);
}

TEST(WaitPlan, theRoadGoesOnAGoThatWasTakenBackDoesNotMeanThatTheLastPlaceIsPassed)
{
  // the same drive, a second before: a go was taken back 0.7 m past the waiting place, 1.8 m before
  // the last place, for a car that came up beside
  auto s = rolling(0.9, -0.7);
  s.goes_on = true;
  s.reserve = 2.5;
  const Cars cars{{"beside", car_at(-3.0, 3.5)}};
  WaitPlanner planner;
  const auto plan = planner.plan(s, cars, {});
  EXPECT_EQ(plan.waiting, Waiting::for_gap);
  EXPECT_TRUE(plan.stops);
  // before the last place by what a stop may be off its place: on it, it would count as passed
  EXPECT_NEAR(plan.to_stop, 1.3, 1e-9);
  s.to_last_place = -2.3;
  s.ego_speed = 0.3;
  s.time += 0.1;
  const auto close = planner.plan(s, cars, {});
  EXPECT_TRUE(close.stops);
  EXPECT_LE(close.to_stop, 0.0);
  // the last place itself is behind it
  s.ego_speed = 0.9;
  s.to_last_place = -2.6;
  EXPECT_EQ(WaitPlanner{}.plan(s, cars, {}).waiting, Waiting::passing_on);
}

TEST(WaitPlan, theRoadGoesOnItStandsForACarThatCrawlsPast)
{
  // 13:59 again, build k40: a car crawls past the standing robot, and for two seconds others look as
  // if they would follow it: "no gap in sight". The robot rolled off beside the first one, whose gap
  // then could not open, and lost the U-turn.
  constexpr double dt = 0.1;
  auto s = rolling(0.29, 0.2);
  s.goes_on = true;
  s.reserve = 2.5;
  Cars cars{{"crawler", car_at(-5.6, 1.5)}};
  Cars more;
  for (int i = 0; i < 25; ++i) more["m" + std::to_string(i)] = car_at(-12.0 - 9.0 * i, 6.0);
  WaitPlanner planner;
  double farthest = s.to_last_place;
  bool went = false;
  for (s.time = 0.0; s.time < 10.0 && !went; s.time += dt) {
    auto seen = cars;
    if (s.time > 0.5 && s.time < 2.5) seen.insert(more.begin(), more.end());
    const auto plan = planner.plan(s, seen, {});
    went = plan.waiting == Waiting::for_go;
    const double aim = planner.speed_at(0.2, plan, s);
    s.ego_speed = std::clamp(aim, std::max(0.0, s.ego_speed - 0.8 * dt), s.ego_speed + 0.4 * dt);
    s.to_last_place -= s.ego_speed * dt;
    cars["crawler"].x += (1.5 - s.ego_speed) * dt;
    farthest = std::min(farthest, s.to_last_place);
  }
  EXPECT_TRUE(went);
  EXPECT_GT(farthest, -0.1);
}

TEST(WaitPlan, theRoadGoesOnAStandEndsAfterTenSecondsAtTheLatest)
{
  // it has stopped for a gap that then does not come: it stands for its ten seconds and passes on
  Cars stream;
  for (int i = 0; i < 25; ++i) stream["c" + std::to_string(100 + i)] = car_at(3.0 - 9.0 * i, 6.0);
  auto s = rolling(0.3, 0.2);
  s.goes_on = true;
  s.reserve = 2.5;
  WaitPlanner planner;
  EXPECT_TRUE(planner.plan(s, {{"beside", car_at(-4.0, 2.0)}}, {}).stops);
  s.ego_speed = 0.0;
  double stood = 0.0;
  WaitPlan last;
  for (s.time = 0.1; s.time < 20.0; s.time += 0.1) {
    last = planner.plan(s, stream, {});
    if (last.stops) stood += 0.1;
  }
  EXPECT_FALSE(last.stops);
  EXPECT_EQ(last.waiting, Waiting::passing_on);
  EXPECT_GT(stood, 9.0);
  EXPECT_LE(stood, 10.2);
  // still rolling, the forecast decides as before
  s = rolling(2.0, 4.0);
  s.goes_on = true;
  WaitPlanner rolls;
  EXPECT_TRUE(rolls.plan(s, {{"beside", car_at(-8.0, 4.2)}}, {}).stops);
  s.time = 0.1;
  EXPECT_FALSE(rolls.plan(s, stream, {}).stops);
}

TEST(WaitPlan, aStandAtARedLightIsNotTheWaitAtTheLastPlace)
{
  auto s = rolling(0.0, 40.0);
  s.goes_on = true;
  Cars stream;
  for (int i = 0; i < 6; ++i) stream["c" + std::to_string(i)] = car_at(3.0 - 9.0 * i, 0.0);
  WaitPlanner planner;
  for (s.time = 0.0; s.time < 30.0; s.time += 0.1) planner.plan(s, stream, {});
  // then at the last place, with one car left that passes
  s.ego_speed = 1.5;
  s.to_last_place = 4.0;
  const auto plan = planner.plan(s, {{"beside", car_at(-8.0, 4.2)}}, {});
  EXPECT_EQ(plan.waiting, Waiting::for_gap);
  EXPECT_TRUE(plan.stops);
}

TEST(WaitPlan, besideACarItGoesInBehindItWhereTheLastPlaceIsNear)
{
  // the free speed would bring it past the slow car beside, but the ego is behind another one
  const Cars cars{{"beside", car_at(1.0, 3.0)}, {"lead", car_at(9.0, 3.0, 0.0)}};
  EXPECT_GE(WaitPlanner{}.plan(rolling(3.0, 60.0), cars, {}).speed, 3.0);
  EXPECT_EQ(WaitPlanner{}.plan(rolling(3.0, 18.0), cars, {}).waiting, Waiting::for_gap);
}

TEST(WaitPlan, theWaitingSpeedDoesNotJumpBetweenTwoGaps)
{
  Cars cars;
  for (int i = 0; i < 4; ++i) cars["c" + std::to_string(i)] = car_at(3.0 - 22.0 * i, 5.0);
  WaitPlanner planner;
  auto s = rolling(2.5, 40.0);
  double last = planner.plan(s, cars, {}).speed;
  int changes = 0;
  for (s.time = 0.1; s.time < 3.0; s.time += 0.1) {
    for (auto & [id, car] : cars) car.x += (car.speed - s.ego_speed) * 0.1;
    s.to_last_place -= s.ego_speed * 0.1;
    const auto plan = planner.plan(s, cars, {});
    if (plan.waiting == Waiting::for_go) break;
    if (std::abs(plan.speed - last) > 0.1) ++changes;
    last = plan.speed;
  }
  EXPECT_LE(changes, 2);
}

TEST(WaitPlan, itSlowsDownToTheLastPlaceWithoutHardBraking)
{
  // a stream without a gap: the speed it asks for never drops faster than at 1 m/s2
  Cars cars;
  for (int i = 0; i < 25; ++i) cars["c" + std::to_string(100 + i)] = car_at(3.0 - 9.0 * i, 6.0);
  const auto s = rolling(5.0, 20.0);
  WaitPlanner planner;
  const auto plan = planner.plan(s, cars, {});
  double last = s.ego_speed;
  for (double d = 0.5; d < 25.0; d += 0.5) {
    const double speed = planner.speed_at(d, plan, s);
    EXPECT_GE(speed * speed, last * last - 2.0 * 1.0 * 0.5 - 1e-6) << d;
    last = speed;
  }
  EXPECT_DOUBLE_EQ(last, 0.0);
}

TEST(WaitPlan, theRoadGoesOnItDoesNotBrakeHardToWait)
{
  // the gap comes in 3 s, but the last place is only 4 m ahead at 5 m/s: it passes
  auto s = rolling(5.0, 4.0);
  s.goes_on = true;
  const auto plan = WaitPlanner{}.plan(s, {{"beside", car_at(0.0, 6.5)}}, {});
  EXPECT_FALSE(plan.stops);
}

TEST(WaitPlan, itDoesNotGetSlowerForACarBehind)
{
  // 22 December, 17:17 in the simulator: a car 5 m behind, half in each lane, 300 m before the last
  // place. The robot slowed down from 5.5 to 3.9 m/s to let it pass; it could not, and touched its
  // side. Ahmed: "Speed up".
  const auto s = rolling(5.5, 300.0);
  const GapDecisionParameters gap;
  for (const double lateral : {1.3, 1.7, 2.3, lane_width}) {
    for (const double x : {-12.0, -7.6, -4.0}) {
      auto car = car_at(x, 7.2, lateral);
      car.in_target_lane = true;
      EXPECT_GE(WaitPlanner{}.plan(s, {{"behind", car}}, gap).speed, 5.5) << lateral << " " << x;
    }
  }
}

TEST(WaitPlan, withRoadLeftItKeepsTheSpeedOfItsLane)
{
  // a stream beside the robot, the last place 200 m away: no reason to hold up its own lane
  WaitPlanner planner;
  Cars cars;
  for (int i = 0; i < 12; ++i) cars["car" + std::to_string(i)] = car_at(4.0 - 9.0 * i, 6.5);
  auto s = rolling(5.5, 200.0);
  EXPECT_GE(drive(planner, s, cars, 10.0).least_speed, 5.5 - 1e-6);
}

TEST(WaitPlan, itSlowsDownAsGentlyAsItWasPlanned)
{
  const WaitPlanner planner;
  WaitPlan plan;
  plan.speed = 3.0;
  const auto s = rolling(5.0, 100.0);
  EXPECT_NEAR(planner.speed_at(5.0, plan, s), std::sqrt(25.0 - 2.0 * 0.6 * 5.0), 1e-6);
}
