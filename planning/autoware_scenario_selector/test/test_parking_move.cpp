// Copyright 2026 Nero (Ahmed Alqurashi)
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

// "It parks": one row for every move the vehicle makes. Nothing over topics here.

#include "autoware/scenario_selector/parking_move.hpp"

#include <autoware_internal_planning_msgs/msg/scenario.hpp>

#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

using autoware::scenario_selector::is_parking_move;
using autoware::scenario_selector::ParkingMoveInput;
using autoware::scenario_selector::ParkingMoveParam;
using autoware::scenario_selector::PullOutEntry;
using autoware_internal_planning_msgs::msg::Scenario;

namespace
{
struct Row
{
  std::string move;
  std::string scenario;
  double speed;
  std::vector<PullOutEntry> entries;  // {age [s], safe}
  bool parks;
};
constexpr double no_number = std::numeric_limits<double>::quiet_NaN();
}  // namespace

TEST(ParkingMove, EveryMove)
{
  const ParkingMoveParam param{0.01, 1.0};
  const std::string parking = Scenario::PARKING, lane = Scenario::LANEDRIVING;
  const std::vector<Row> rows{
    {"out of the spot at home, rolls", parking, 0.5, {}, true},
    {"into the spot, backwards", parking, -0.3, {}, true},
    {"pull-in at a customer, stands", parking, 0.0, {}, true},
    {"pull-in, its stretch ahead in the lane", parking, 1.0, {}, true},
    {"at the customer after arrived, still Parking", parking, 0.0, {}, true},
    {"Parking, whatever an old entry says", parking, 0.0, {{3.0, true}}, true},
    {"leaving a customer, no way found", lane, 0.0, {{0.1, false}}, true},
    {"the same, at the standing speed", lane, 0.01, {{0.1, false}}, true},
    {"the same, the way is found", lane, 0.0, {{0.1, true}}, false},
    {"the same, the first sample that moves", lane, 0.011, {{0.1, false}}, false},
    {"the same, rolls backwards", lane, -0.3, {{0.1, false}}, false},
    {"the same, the speed is no number", lane, no_number, {{0.1, false}}, false},
    {"New plan in the lane while it rolls", lane, 2.0, {{0.1, false}}, false},
    {"entry 1.0 s old", lane, 0.0, {{1.0, false}}, true},
    {"entry 1.1 s old", lane, 0.0, {{1.1, false}}, false},
    {"entry finished, still in the list", lane, 0.0, {{3.0, false}}, false},
    {"a finished entry before the one of now", lane, 0.0, {{3.0, true}, {0.1, false}}, true},
    {"entry a little ahead of the clock", lane, 0.0, {{-0.05, false}}, true},
    {"entry 5 s ahead: the clock ran back", lane, 0.0, {{-5.0, false}}, false},
    {"stands at a light", lane, 0.0, {}, false},
    {"drives", lane, 5.5, {}, false},
    {"no scenario yet", Scenario::EMPTY, 0.0, {}, false}};
  for (const auto & row : rows) {
    ParkingMoveInput input;
    input.scenario = row.scenario;
    input.speed_mps = row.speed;
    input.pull_out_entries = row.entries;
    EXPECT_EQ(is_parking_move(input, param), row.parks) << row.move;
  }
}

// Both limits are the ones that were given, not numbers of its own
TEST(ParkingMove, TheLimitsAreTheGivenOnes)
{
  ParkingMoveInput input;
  input.scenario = Scenario::LANEDRIVING;
  input.speed_mps = 0.04;
  input.pull_out_entries = {{2.0, false}};
  EXPECT_FALSE(is_parking_move(input, ParkingMoveParam{0.01, 3.0}));
  EXPECT_FALSE(is_parking_move(input, ParkingMoveParam{0.05, 1.0}));
  EXPECT_TRUE(is_parking_move(input, ParkingMoveParam{0.05, 3.0}));
}
