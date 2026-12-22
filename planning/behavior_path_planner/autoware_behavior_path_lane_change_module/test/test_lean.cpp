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

#include "autoware/behavior_path_lane_change_module/decision/lean.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace decision = autoware::behavior_path_planner::lane_change::decision;
using decision::beside_in_own_lane;
using decision::FilteredCar;
using decision::LeanLevel;
using decision::LeanParameters;
using decision::limit_lean;
using decision::RobotInLane;
using decision::SideObject;

namespace
{
const LeanParameters p;
constexpr double to_line = 0.95;  // [m] a lane of 3.2 m, a body of 1.3 m
constexpr double wanted = 0.7;    // [m] 0.25 m inside the line

/// a car in the target lane, `beyond` = its near side from the line
SideObject car(
  const double behind, const double faster, const double beyond, const double side = 0.0,
  const double slowing = 0.0)
{
  return {"car", behind, -behind - 6.0, faster, beyond, side, slowing};
}
}  // namespace

TEST(Lean, anEmptySideLeavesTheWholeLean)
{
  LeanLevel level;
  const auto now = level.update(0.0, wanted, limit_lean({}, to_line, p), p);
  EXPECT_DOUBLE_EQ(now.offset, wanted);
  EXPECT_FALSE(now.is_for_car);
}

TEST(Lean, aCarWithRoomDoesNotShortenIt)
{
  // the lean amount is never given away to win side room: 0.25 m + 0.6 m is room enough
  EXPECT_GT(limit_lean({car(5.0, 3.0, 0.6)}, to_line, p).offset, wanted);
}

TEST(Lean, itIsGivenBackBeforeACloseCarIsBeside)
{
  // its side is 0.2 m beyond the line, it is beside the robot in 3 s
  const auto limit = limit_lean({car(9.0, 3.0, 0.2)}, to_line, p);
  EXPECT_NEAR(limit.offset, 0.45, 1e-9);
  EXPECT_NEAR(limit.time_left, 2.0, 1e-9);
  EXPECT_EQ(limit.car, "car");
  LeanLevel level;
  level.update(0.0, wanted, {}, p);
  const auto now = level.update(0.1, wanted, limit, p);
  EXPECT_NEAR(now.offset, 0.45, 1e-9);
  EXPECT_NEAR(now.time_left, 2.0, 1e-9);
  EXPECT_TRUE(now.is_for_car);
}

TEST(Lean, aCarBehindThatBrakesToLetTheRobotInDoesNotTakeTheLeanBack)
{
  // 13:40 in the simulator: 4.1 m behind, 0.9 m/s faster, braking with 0.65 m/s2. It never came
  // alongside, but the robot stayed at the centre of its lane for 5 s.
  EXPECT_LT(limit_lean({car(4.1, 1.1, -0.7)}, to_line, p).offset, 0.0);
  EXPECT_GT(limit_lean({car(4.1, 0.9, -0.7, 0.0, 0.65)}, to_line, p).offset, 10.0);
  // a fast one that brakes a little still comes past
  EXPECT_LT(limit_lean({car(12.0, 5.0, 0.2, 0.0, 0.5)}, to_line, p).offset, wanted);
  // beside the robot it counts, however it brakes
  EXPECT_LT(limit_lean({car(1.0, 0.5, 0.0, 0.0, 2.0)}, to_line, p).offset, wanted);
}

TEST(Lean, aCarThatIsLongInComingDoesNotCount)
{
  EXPECT_GT(limit_lean({car(20.0, 3.0, 0.1)}, to_line, p).offset, 10.0);
  EXPECT_GT(limit_lean({car(6.0, -1.0, 0.1)}, to_line, p).offset, 10.0);  // it falls back
}

TEST(Lean, aCarThatComesNearerIsJudgedWhereItWillBe)
{
  const auto limit = limit_lean({car(1.0, 2.0, 0.6, -0.4)}, to_line, p);
  EXPECT_NEAR(limit.offset, to_line + 0.6 - 0.4 * 1.5 - p.side_room, 1e-9);
  EXPECT_DOUBLE_EQ(limit.time_left, 0.0);
}

TEST(Lean, aCarThatSpeedsUpOnlyBringsTheWayBackForward)
{
  LeanLevel level;
  level.update(0.0, wanted, {}, p);
  EXPECT_NEAR(level.update(0.1, wanted, {0.3, 3.0, "car"}, p).time_left, 3.0, 1e-9);
  EXPECT_NEAR(level.update(0.2, wanted, {0.3, 1.5, "car"}, p).time_left, 1.5, 1e-9);
  EXPECT_NEAR(level.update(0.3, wanted, {0.3, 4.0, "car"}, p).time_left, 1.4, 1e-9);
}

TEST(Lean, afterTheCarItGoesOutAgainSlowly)
{
  LeanLevel level;
  level.update(0.0, wanted, {0.2, 0.0, "car"}, p);
  EXPECT_NEAR(
    level.update(0.5, wanted, {}, p).offset, 0.2, 1e-9);  // it may be only a gap in the track
  double time = 0.5;
  for (; time < 1.55; time += 0.1) level.update(time, wanted, {}, p);
  const auto soon = level.update(time, wanted, {}, p);
  EXPECT_GT(soon.offset, 0.2);
  EXPECT_LT(soon.offset, 0.4);
  for (; time < 5.0; time += 0.1) level.update(time, wanted, {}, p);
  EXPECT_DOUBLE_EQ(level.update(time, wanted, {}, p).offset, wanted);
}

TEST(Lean, theRobotIsNeverPushedPastItsOwnLaneCentre)
{
  LeanLevel level;
  EXPECT_DOUBLE_EQ(level.update(0.0, wanted, {-0.8, 0.0, "car"}, p).offset, 0.0);
}

TEST(Lean, aCarBesideTheRobotInItsOwnWideLaneCounts)
{
  // 22 December, 17:17 in the simulator: a lane of 4.2 m, a car squeezes past on the side of the
  // lean
  RobotInLane robot;
  robot.speed = 4.0;
  robot.to_line = 2.1;
  FilteredCar car;
  car.x = -3.0;
  car.lateral = 1.6;
  car.speed = 6.5;
  car.length = 4.5;
  car.width = 1.8;
  const auto beside = beside_in_own_lane("car", car, robot);
  ASSERT_TRUE(beside);
  EXPECT_NEAR(beside->beyond_line, -1.4, 1e-9);
  // the body has 1.5 m to the line, but the car is 0.1 m from its side: no lean towards it
  EXPECT_LT(limit_lean({*beside}, 1.5, p).offset, 0.0);
}

TEST(Lean, whatIsOnTheOtherSideOfTheRobotIsNotBesideTheLean)
{
  // 22 December, 16:18 in the simulator: a car 34 m away on another road counted as one 33 m over
  // the line, the lean jumped back by 0.5 m
  RobotInLane robot;
  robot.to_line = 1.2;
  robot.half_width = 0.41;
  EXPECT_FALSE(decision::is_on_change_side(car(0.0, 0.0, -34.0), robot));
  EXPECT_FALSE(decision::is_on_change_side(car(0.0, 0.0, -2.5), robot));
  EXPECT_TRUE(decision::is_on_change_side(car(0.0, 0.0, -0.6), robot));  // squeezes past
  EXPECT_TRUE(decision::is_on_change_side(car(0.0, 0.0, 0.4), robot));
}

TEST(Lean, theCarStraightBehindTheRobotDoesNotCount)
{
  FilteredCar car;
  car.x = -8.0;
  car.lateral = 0.5;
  car.speed = 6.5;
  car.length = 4.5;
  car.width = 1.8;
  EXPECT_FALSE(beside_in_own_lane("car", car, RobotInLane{}));
}
