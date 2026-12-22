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
#include "autoware/behavior_path_lane_change_module/decision/side_ramp.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <random>

using autoware::behavior_path_planner::lane_change::decision::SideRamp;
using autoware::behavior_path_planner::lane_change::decision::SideRampLimits;
using autoware::behavior_path_planner::lane_change::decision::SideState;
using autoware::behavior_path_planner::lane_change::decision::SidewaysStop;

namespace
{
constexpr double dt = 0.1;
constexpr double lean = 0.6;

struct Feel
{
  double step{0.0};          // between two plans, 3 m or 1.5 s ahead
  double acceleration{0.0};  // sideways
  double jerk{0.0};
};

/// drives `seconds` at one speed; `target_at(t)` is what the planner asks for each cycle
template <class Target>
Feel drive(SideRamp & ramp, const double speed, const double seconds, const Target & target_at)
{
  Feel feel;
  double before = ramp.at(0.0).curvature * speed * speed;
  const double view = std::max(3.0, 1.5 * speed);
  for (double t = 0.0; t < seconds; t += dt) {
    const double s = speed * t;
    const double old_plan = ramp.at(s + view).offset;
    ramp.aim(s, target_at(t), speed);
    feel.step = std::max(feel.step, std::abs(ramp.at(s + view).offset - old_plan));
    const double acceleration = ramp.at(s).curvature * speed * speed;
    feel.acceleration = std::max(feel.acceleration, std::abs(acceleration));
    feel.jerk = std::max(feel.jerk, std::abs(acceleration - before) / dt);
    before = acceleration;
  }
  return feel;
}
}  // namespace

TEST(SideRamp, reachesTheLeanAndStays)
{
  SideRamp ramp;
  ramp.start(0.0, {});
  ramp.aim(0.0, lean, 4.0);
  EXPECT_DOUBLE_EQ(ramp.at(0.0).offset, 0.0);
  EXPECT_NEAR(ramp.at(ramp.end_station()).offset, lean, 1e-9);
  EXPECT_NEAR(ramp.at(ramp.end_station() + 50.0).offset, lean, 1e-9);
}

TEST(SideRamp, keepsTheLimitsOfTheFirstLeanAtEverySpeed)
{
  for (const double speed : {1.0, 2.0, 4.0, 5.5}) {
    SideRamp ramp;
    ramp.start(0.0, {});
    const auto feel = drive(ramp, speed, 40.0, [](double) { return lean; });
    EXPECT_NEAR(ramp.at(speed * 40.0).offset, lean, 1e-6) << speed;
    EXPECT_LE(feel.acceleration, 0.3) << speed;
    EXPECT_LE(feel.jerk, 0.5) << speed;
    EXPECT_LE(feel.step, 0.041) << speed;
  }
}

TEST(SideRamp, startsWhereThePreviousPlanWas)
{
  SideRamp ramp;
  ramp.start(10.0, {0.15, 0.0, 0.0});
  ramp.aim(10.0, lean, 4.0);
  EXPECT_NEAR(ramp.at(10.0).offset, 0.15, 1e-9);
  EXPECT_LT(ramp.at(10.4).offset - 0.15, 0.01);
}

TEST(SideRamp, aTargetThatMovesEveryCycleDoesNotHoldTheRampBack)
{
  SideRamp ramp;
  ramp.start(0.0, {});
  drive(ramp, 4.0, 15.0, [](const double t) { return std::fmod(t, 0.2) < dt / 2.0 ? 0.6 : 0.7; });
  EXPECT_GT(ramp.at(60.0).offset, 0.55);
}

TEST(SideRamp, isRedrawnWhenTheEgoSpeedsUp)
{
  SideRamp ramp;
  ramp.start(0.0, {});
  double s = 0.0;
  double worst = 0.0;
  for (double t = 0.0; t < 15.0; t += dt) {
    const double speed = std::min(5.5, 0.7 * t);
    ramp.aim(s, lean, speed);
    worst = std::max(worst, std::abs(ramp.at(s).curvature) * speed * speed);
    s += speed * dt;
  }
  EXPECT_LE(worst, 0.31);
  EXPECT_NEAR(ramp.at(s).offset, lean, 1e-6);
}

TEST(SideRamp, givesTheLeanBackFasterForACar)
{
  SideRampLimits firm;
  firm.lateral_acceleration = 0.8;
  firm.lateral_jerk = 3.0;
  firm.mean_slope = 0.2;
  firm.min_length = 4.0;
  firm.view_distance = 0.0;
  firm.view_time = 0.0;
  SideRamp ramp;
  ramp.start(0.0, {lean, 0.0, 0.0});
  ramp.aim(0.0, 0.0, 4.0, firm);
  const double fast = ramp.end_station();
  EXPECT_LT(fast / 4.0, 2.8);
  EXPECT_NEAR(ramp.at(fast).offset, 0.0, 1e-9);
  firm.min_duration = 5.0;  // the car is still 5 s away
  ramp.start(0.0, {lean, 0.0, 0.0});
  ramp.aim(0.0, 0.0, 4.0, firm);
  EXPECT_GT(ramp.end_station() / 4.0, 5.0);
}

TEST(SideRamp, theSameTargetKeepsTheSameCurve)
{
  SideRamp ramp;
  ramp.start(0.0, {});
  ramp.aim(0.0, lean, 4.0);
  const double before = ramp.at(12.0).offset;
  ramp.aim(6.0, lean + 0.04, 4.5);
  EXPECT_DOUBLE_EQ(ramp.at(12.0).offset, before);
}

TEST(SideRamp, givesTheLeanBackHalfwayWithoutAStep)
{
  SideRamp ramp;
  ramp.start(0.0, {});
  const auto feel = drive(ramp, 4.0, 12.0, [](const double t) { return t < 2.0 ? lean : 0.0; });
  EXPECT_LE(feel.acceleration, 0.32);
  EXPECT_LE(feel.jerk, 0.55);
  EXPECT_NEAR(ramp.at(48.0).offset, 0.0, 1e-6);
}

TEST(SideRamp, aNewTargetGoesOnWithTheSameOffsetSlopeAndCurvature)
{
  SideRamp ramp;
  ramp.start(0.0, {});
  ramp.aim(0.0, lean, 4.0);
  const SideState before = ramp.at(7.0);
  ramp.aim(7.0, 0.2, 4.0);
  const SideState after = ramp.at(7.0);
  EXPECT_NEAR(after.offset, before.offset, 1e-9);
  EXPECT_NEAR(after.slope, before.slope, 1e-9);
  EXPECT_NEAR(after.curvature, before.curvature, 1e-9);
}

TEST(SideRamp, fadesOutWhatIsLeftOfThePlanBefore)
{
  // the new path starts parallel to the lane, the plan before still sloped 5 cm per metre
  SideRamp ramp;
  ramp.start(0.0, {0.02, 0.05, 0.0});
  ramp.aim(0.0, 0.0, 4.0);
  EXPECT_NEAR(ramp.at(0.0).offset, 0.02, 1e-9);
  EXPECT_NEAR(ramp.at(0.0).slope, 0.05, 1e-9);
  EXPECT_NEAR(ramp.at(3.0).offset, 0.02 + 3.0 * 0.05, 0.05);
  EXPECT_NEAR(ramp.at(ramp.end_station()).offset, 0.0, 1e-9);
  const double before = ramp.at(9.0).offset;
  ramp.aim(4.0, 0.0, 4.0);
  EXPECT_DOUBLE_EQ(ramp.at(9.0).offset, before);
}

TEST(SidewaysStop, endsTheMoveOutSmoothlyAndSoon)
{
  constexpr double speed = 3.6;
  constexpr double acceleration = 1.0;
  constexpr double jerk = 3.0;
  const SidewaysStop stop{0.59 / speed, speed, acceleration, jerk};
  EXPECT_LT(stop.end_offset(), 0.35);
  EXPECT_NEAR(stop.at(0.0).slope, 0.59 / speed, 1e-9);
  EXPECT_NEAR(stop.at(stop.length).slope, 0.0, 1e-9);
  EXPECT_NEAR(stop.at(stop.length).offset, stop.end_offset(), 1e-9);
  constexpr double step = 0.05;
  for (double s = 0.0; s + step <= stop.length; s += step) {
    const auto a = stop.at(s);
    const auto b = stop.at(s + step);
    EXPECT_NEAR(b.offset - a.offset, (a.slope + b.slope) / 2.0 * step, 1e-4);
    EXPECT_NEAR(b.slope - a.slope, (a.curvature + b.curvature) / 2.0 * step, 1e-4);
    EXPECT_LE(std::abs(b.curvature) * speed * speed, acceleration * 1.01);
    EXPECT_LE(std::abs(b.curvature - a.curvature) / step * std::pow(speed, 3), jerk * 1.01);
  }
}

TEST(SidewaysStop, isNothingWhenTheRobotDoesNotMoveSideways)
{
  const SidewaysStop stop{0.0, 4.0, 1.0, 3.0};
  EXPECT_DOUBLE_EQ(stop.length, 0.0);
  EXPECT_DOUBLE_EQ(stop.at(1.0).offset, 0.0);
}

TEST(SideRamp, staysBesideTheRobotBehindIt)
{
  // 22 December, 16:17 in the simulator: a change was cancelled on its way out. The new plan had
  // the points behind the robot 0.3 m beside it, and the kink ended in a hard brake.
  for (const double slope : {-0.08, 0.0, 0.01, 0.08}) {
    SideRamp ramp;
    ramp.start(10.0, {0.3, slope, 0.0});
    ramp.aim(10.0, 1.13, 5.5);
    EXPECT_NEAR(ramp.at(10.0).offset, 0.3, 1e-9) << slope;
    EXPECT_NEAR(ramp.at(5.0).offset, 0.3, 1e-9) << slope;
    // the same after a new target in the middle of the ramp
    const double here = ramp.at(16.0).offset;
    const double came_from = ramp.at(12.0).offset;
    ramp.aim(16.0, 0.5, 5.5);
    EXPECT_NEAR(ramp.at(16.0).offset, here, 1e-9) << slope;
    const double behind = ramp.at(12.0).offset;  // still the way it came, when that curve goes on
    EXPECT_NEAR(std::min(std::abs(behind - here), std::abs(behind - came_from)), 0.0, 1e-9);
  }
}

TEST(SideRamp, startsGentlyFromAPlanThatIsNotQuiteStraight)
{
  // 22 December, 18:00 in the simulator, at 2 m/s: a centimetre per metre in the last plan switched
  // the gentle start off, and the plan jumped by 0.10 m 3 m ahead of the robot
  constexpr double view = 3.0;  // [m]
  for (const double speed : {1.0, 2.0, 4.0, 5.5}) {
    for (const double slope : {-0.01, -0.005, 0.0, 0.005, 0.01}) {
      SideRamp ramp;
      ramp.start(0.0, {0.1, slope, 0.0});
      ramp.aim(0.0, 0.9, speed);
      const double last_plan = 0.1 + slope * view;
      EXPECT_LT(std::abs(ramp.at(view).offset - last_plan), 0.05) << speed << " " << slope;
      EXPECT_NEAR(ramp.at(0.0).offset, 0.1, 1e-9);
      EXPECT_NEAR(ramp.at(0.0).slope, slope, 1e-9);
      EXPECT_NEAR(ramp.at(100.0).offset, 0.9, 1e-9);
    }
  }
}

TEST(SideRamp, aTargetThatGrowsDoesNotPushTheStartAheadAgain)
{
  // 13:40 in the simulator: the car beside goes, and the lean may grow by 0.25 m/s. When a cycle
  // came just after the start of the ramp, the ramp was drawn anew from rest, two metres farther
  // on: the plan went back by 0.10 m at 3 m ahead, and the robot leaned 1 s later.
  constexpr double drive = 0.18;  // [m] in a cycle
  const SideRampLimits out{};
  double worst = 0.0;
  for (double first = 0.01; first <= drive; first += 0.01) {
    SideRamp ramp;
    double target = 0.4;
    ramp.start(0.0, {0.1, 0.0, 0.0});
    ramp.aim(0.0, target, 1.8, out);
    for (double station = first; target < 0.95; station += drive) {
      const double before = ramp.at(station + 3.0).offset;
      target += 0.025;
      ramp.aim(station, target, 1.8, out);
      worst = std::max(worst, before - ramp.at(station + 3.0).offset);
    }
  }
  EXPECT_LT(worst, 0.025);  // [m] what is left: the curve gets a little longer with its target
}

TEST(SideRamp, endsABendAwayFromTheTargetFirst)
{
  constexpr double speed = 3.5;
  const SideRampLimits limits{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0};
  SideRamp ramp;
  ramp.start(0.0, {1.3, 0.155, 0.0});
  ramp.aim(0.0, 1.65, speed, limits);
  constexpr double here = 2.0;
  const auto before = ramp.at(here);
  ASSERT_LT(before.curvature, -0.01);
  ramp.aim(here, 3.3, speed, limits);
  const auto after = ramp.at(here);
  EXPECT_NEAR(after.offset, before.offset, 1e-9);
  EXPECT_NEAR(after.slope, before.slope, 1e-9);
  EXPECT_NEAR(after.curvature, before.curvature, 1e-9);
  // one curve all the way: no step in offset, slope or curvature, also where the bend has ended
  constexpr double ds = 0.01;
  auto last = after;
  for (double s = here + ds; s < ramp.end_station(); s += ds) {
    const auto state = ramp.at(s);
    EXPECT_NEAR(state.offset, last.offset + last.slope * ds, 1e-4) << s;
    EXPECT_NEAR(state.slope, last.slope + last.curvature * ds, 1e-4) << s;
    EXPECT_NEAR(state.curvature, last.curvature, 2e-3) << s;
    last = state;
  }
}

TEST(SideRamp, saysWhereTheMoveCanEndAndEndsThere)
{
  // The robot asks for this place first and then tells the ramp to stay there: a ramp that ends
  // farther out ends closer to the car it waits for.
  constexpr double centre = 3.1;
  const SideRampLimits finish{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0};
  const SideRampLimits stay{0.8, 3.0, 0.2, 4.0, 0.0, 0.0, 0.04, 0.0};
  for (const double speed : {1.0, 2.5, 4.0, 5.5, 9.0}) {
    double farthest = 0.0;
    SideRamp out;
    out.start(0.0, {1.3, 0.0, 0.0});
    out.aim(0.0, centre, speed, finish);
    for (double s = 0.0; s < out.end_station(); s += 0.5) {
      const double end = out.soonest_end(s, speed, stay);
      auto ends = out;
      ends.aim(s, std::min(end, centre), speed, stay);
      double most = 0.0;
      for (double on = s; on < ends.end_station(); on += speed * dt) {
        most = std::max(most, ends.at(on).offset);
      }
      farthest = std::max(farthest, most - end);
    }
    EXPECT_LT(farthest, 0.06) << speed;
  }
  // nothing moves sideways, or it comes back already: nothing is left to end
  using autoware::behavior_path_planner::lane_change::decision::end_of_move;
  EXPECT_DOUBLE_EQ(end_of_move({1.3, 0.0, 0.0}, 5.0, stay), 1.3);
  EXPECT_LT(end_of_move({1.3, -0.1, 0.0}, 5.0, stay), 1.3);
  // so late and so steep that it cannot end before the centre: the change is finished
  EXPECT_GT(end_of_move({centre - 0.3, 0.2, 0.0}, 5.0, stay), centre);
  EXPECT_LT(end_of_move({centre / 2.0, 0.2, 0.0}, 5.0, stay), centre);
}

TEST(SideRamp, finishesAtOnceFromAMoveThatWasEnding)
{
  // 16:27 in the simulator: the car braked while the sideways move was ending for it. The rest of
  // the way kept that bend: 0.1 m back first, and 30 m long.
  constexpr double centre = 3.1;
  constexpr double speed = 3.5;
  const SideRampLimits finish{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0};
  const SideRampLimits stay{0.8, 3.0, 0.2, 4.0, 0.0, 0.0, 0.04, 0.0};
  for (double release = 0.0; release < 5.0; release += 0.25) {
    SideRamp ramp;
    ramp.start(0.0, {1.3, 0.155, 0.0});
    ramp.aim(0.0, std::max(1.6, ramp.soonest_end(0.0, speed, stay)), speed, stay);
    const double there = ramp.at(release).offset;
    ramp.aim(release, centre, speed, finish);
    EXPECT_LT(ramp.end_station() - release, 22.0) << release;
    double farthest_back = there;
    for (double s = 0.0; s < 22.0; s += 0.25) {
      farthest_back = std::min(farthest_back, ramp.at(release + s).offset);
    }
    EXPECT_GT(farthest_back, there - 0.03) << release;
    EXPECT_NEAR(ramp.at(release + 22.0).offset, centre, 1e-6) << release;
  }
}

TEST(SideRamp, aSteepMoveEndsWhereItCanAndDoesNotSwingBack)
{
  // 22 December, 13:40 in the simulator: 0.8 m across, 0.4 m per metre at 2 m/s, no way on and no
  // way back. The plan aimed at the place of the robot: out by 0.7 m and back again.
  const SideRampLimits stay{0.8, 3.0, 0.2, 4.0, 0.0, 0.0, 0.04, 0.0};
  SideRamp ramp;
  ramp.start(0.0, {0.8, 0.4, 0.0});
  const double end = ramp.soonest_end(0.0, 2.0, stay);
  ramp.aim(0.0, end, 2.0, stay);
  double farthest = 0.0;
  for (double s = 0.0; s < 12.0; s += 0.1) farthest = std::max(farthest, ramp.at(s).offset);
  EXPECT_NEAR(farthest, end, 0.02);
  EXPECT_NEAR(ramp.at(12.0).offset, end, 1e-6);
  EXPECT_LT(end, 1.8);
}

namespace
{
/// a change is finished from across the lanes while the robot speeds up or brakes for a stop
struct Finish
{
  double end{0.0};
  double slope{0.0};
};

Finish finish_from(const double offset, double speed, const double to_speed, const double to_stop)
{
  constexpr double centre = 3.1;
  const SideRampLimits finish{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0};
  const SideRampLimits stay{0.8, 3.0, 0.2, 4.0, 0.0, 0.0, 0.04, 0.0};
  Finish d;
  SideRamp ramp;
  ramp.start(0.0, {offset, 0.0, 0.0});
  double s = 0.0;
  for (double t = 0.0; t < 20.0 && s < to_stop; t += dt) {
    ramp.aim(s, centre, speed, finish);
    ramp.be_there_within(s, to_stop - s - 1.0, 0.4, speed, stay);
    d.slope = std::max(d.slope, std::abs(ramp.at(s).slope));
    speed += std::clamp(to_speed - speed, -1.0 * dt, 1.0 * dt);
    s += speed * dt;
  }
  d.end = ramp.at(std::min(s, to_stop)).offset;
  return d;
}
}  // namespace

TEST(SideRamp, theRestOfAChangeIsNotSteepAfterAStand)
{
  // marks_1340_nochase, 40.6 s: the robot stood at its lean while the car passed, then went on 40
  // degrees across the lane
  const auto d = finish_from(1.06, 0.0, 2.0, 1e3);
  EXPECT_NEAR(d.end, 3.1, 0.05);
  EXPECT_LT(d.slope, 0.4);
}

TEST(SideRamp, aChangeIsFinishedBeforeAStopThatIsClose)
{
  // the stop for the next change is 8 m ahead: standing there 1 m beside the lane's centre the
  // change would never end
  const auto d = finish_from(1.8, 1.5, 1.0, 8.0);
  EXPECT_NEAR(d.end, 3.1, 0.1);
  EXPECT_LT(d.slope, 0.8);
}

TEST(SideRamp, isOnlySteeperWhenThereIsLittleRoom)
{
  const SideRampLimits finish{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0};
  SideRamp ramp;
  ramp.start(0.0, {1.8, 0.0, 0.0});
  ramp.aim(0.0, 3.1, 2.4, finish);
  const double end = ramp.end_station();
  ramp.be_there_within(0.0, end + 1.0, 0.4, 2.4, finish);
  EXPECT_DOUBLE_EQ(ramp.end_station(), end);
  ramp.be_there_within(0.0, 1.0, 0.2, 2.4, finish);  // it hurries, but not sharply
  EXPECT_LE(ramp.end_station(), end);
  EXPECT_NEAR(ramp.at(ramp.end_station()).offset, 3.1, 1e-6);
  double slope = 0.0;
  for (double s = 0.0; s < 12.0; s += 0.1) slope = std::max(slope, ramp.at(s).slope);
  EXPECT_LT(slope, 0.4);
}

TEST(SideRamp, staysCalmWhateverIsAskedOfIt)
{
  // Any target, any of the three sets of limits, in any cycle, at up to 6 m/s: the plan never
  // breaks at the robot, and never swings farther out than a stop of the sideways move needs.
  const std::array<SideRampLimits, 3> sets{
    SideRampLimits{}, SideRampLimits{0.8, 3.0, 0.2, 4.0, 0.0, 0.0, 0.04, 0.0},
    SideRampLimits{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0}};
  std::mt19937 generator(7);
  const auto any = [&](const double low, const double high) {
    return std::uniform_real_distribution<double>(low, high)(generator);
  };
  double worst_step = 0.0;
  double worst_bend = 0.0;
  double farthest_out = 0.0;
  for (int run = 0; run < 1000; ++run) {
    double speed = any(0.0, 6.0);
    double station = 0.0;
    double target = any(-1.0, 3.3);
    auto limits = sets[1];
    SideRamp ramp;
    ramp.start(0.0, {any(-0.5, 2.0), any(-0.8, 0.8) / std::max(speed, 4.0), 0.0});
    ramp.aim(0.0, target, speed, limits);
    for (int cycle = 0; cycle < 150; ++cycle) {
      station += speed * dt;
      speed = std::clamp(speed + any(-0.1, 0.1), 0.0, 6.0);
      if (any(0.0, 1.0) < 0.08) target = any(-1.0, 3.3);
      if (any(0.0, 1.0) < 0.3) target += any(-0.03, 0.03);
      if (any(0.0, 1.0) < 0.08) limits = sets.at(static_cast<std::size_t>(any(0.0, 2.999)));
      const auto before = ramp.at(station);
      ramp.aim(station, target, speed, limits);
      const auto after = ramp.at(station);
      ASSERT_TRUE(std::isfinite(after.offset) && std::isfinite(ramp.end_station()));
      worst_step = std::max(worst_step, std::abs(after.offset - before.offset));
      worst_bend = std::max(worst_bend, std::abs(after.slope - before.slope));
      // a firm stop of what goes on sideways now, the bend not yet ended
      const double sideways = std::abs(before.slope) * std::max(speed, 1.0);
      const double duration = 1.0 + 0.75 * std::sqrt(6.0 * sideways) + 1.5 * sideways / 0.7;  // [s]
      const double way = sideways * duration;
      const double low = std::min(before.offset, ramp.target()) - (before.slope < 0.0 ? way : 0.0);
      const double high = std::max(before.offset, ramp.target()) + (before.slope > 0.0 ? way : 0.0);
      for (double ahead = 0.0; ahead < 60.0; ahead += 2.0) {
        const double offset = ramp.at(station + ahead).offset;
        farthest_out = std::max({farthest_out, low - offset, offset - high});
      }
    }
  }
  EXPECT_LT(worst_step, 1e-6);
  EXPECT_LT(worst_bend, 1e-6);
  EXPECT_LT(farthest_out, 0.4);
}
