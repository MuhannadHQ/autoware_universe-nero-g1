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

#include "autoware/behavior_path_lane_change_module/decision/start_zone.hpp"

#include <gtest/gtest.h>

using autoware::behavior_path_planner::lane_change::decision::find_turn;
using autoware::behavior_path_planner::lane_change::decision::may_start_before;
using autoware::behavior_path_planner::lane_change::decision::start_zone;
using autoware::behavior_path_planner::lane_change::decision::StartZoneParameters;

namespace
{
const StartZoneParameters p;
constexpr double preparation = 28.0;  // [m]
}  // namespace

TEST(StartZone, everyChangeThatIsDueAddsItsLength)
{
  EXPECT_DOUBLE_EQ(start_zone(1, {}, preparation, p), 280.0);
  EXPECT_DOUBLE_EQ(start_zone(2, {}, preparation, p), 430.0);
}

TEST(StartZone, theChangesAhmedWantedAtOnceAreInIt)
{
  // 20 Dec 18:18:30.6 and 18:18:34.5: two changes due, the lane ends 422 m ahead, "go now"
  EXPECT_GT(start_zone(2, {}, preparation, p), 422.0);
}

TEST(StartZone, aJunctionInItMakesItLonger)
{
  EXPECT_DOUBLE_EQ(start_zone(1, {{100.0, 25.0}}, preparation, p), 280.0 + 25.0 + 28.0);
  EXPECT_DOUBLE_EQ(start_zone(1, {{300.0, 25.0}}, preparation, p), 280.0);
  // the first one pushes the start into the second one
  EXPECT_DOUBLE_EQ(
    start_zone(1, {{300.0, 10.0}, {100.0, 25.0}}, preparation, p), 280.0 + 53.0 + 38.0);
}

TEST(TurnAhead, aChangeThatBelongsBehindTheTurnWaitsForIt)
{
  // 17 Dec, scene 33: the robot is in the leftmost lane for its U-turn 95 m ahead, the change to
  // the right is due on the road behind it. It signalled right before the U-turn.
  const auto turn =
    find_turn({{60.0, false, false}, {40.0, false, false}, {20.0, true, false}}, 5.0);
  EXPECT_TRUE(turn.exists);
  EXPECT_DOUBLE_EQ(turn.distance, 95.0);
  EXPECT_FALSE(may_start_before(turn, 40.0));
}

TEST(TurnAhead, aChangeThatIsDueBeforeTheTurnStartsWithRoomToBeDone)
{
  const auto turn =
    find_turn({{60.0, false, false}, {40.0, false, true}, {20.0, true, false}}, 5.0);
  EXPECT_TRUE(may_start_before(turn, 40.0));
  EXPECT_FALSE(may_start_before(turn, 96.0));
}

TEST(TurnAhead, straightOnNothingHoldsTheChangeBack)
{
  const auto turn = find_turn({{60.0, false, false}, {40.0, false, false}}, 5.0);
  EXPECT_FALSE(turn.exists);
  EXPECT_TRUE(may_start_before(turn, 400.0));
}
