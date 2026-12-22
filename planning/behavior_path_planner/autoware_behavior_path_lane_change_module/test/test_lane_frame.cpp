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
#include "autoware/behavior_path_lane_change_module/decision/lane_frame.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using autoware::behavior_path_planner::lane_change::decision::LaneFrame;
using autoware::behavior_path_planner::lane_change::decision::locate_in_nearest;
using autoware::behavior_path_planner::lane_change::decision::ways_past;
using autoware::behavior_path_planner::lane_change::decision::Point;

TEST(LaneFrame, leftIsPositiveAndTheOriginIsChosen)
{
  const LaneFrame frame({{0.0, 0.0}, {10.0, 0.0}, {20.0, 0.0}}, 1);
  const auto place = frame.locate({4.0, 2.0});
  EXPECT_DOUBLE_EQ(place.station, -6.0);
  EXPECT_DOUBLE_EQ(place.lateral, 2.0);
  EXPECT_DOUBLE_EQ(frame.locate({4.0, -2.0}).lateral, -2.0);
}

TEST(LaneFrame, goesOnStraightBeforeAndAfterTheLine)
{
  const LaneFrame frame({{0.0, 0.0}, {10.0, 0.0}});
  EXPECT_DOUBLE_EQ(frame.locate({-40.0, 1.0}).station, -40.0);
  EXPECT_DOUBLE_EQ(frame.locate({-40.0, 1.0}).lateral, 1.0);
  EXPECT_DOUBLE_EQ(frame.locate({30.0, 0.0}).station, 30.0);
}

TEST(LaneFrame, followsABend)
{
  std::vector<Point> line;
  constexpr double radius = 30.0;
  for (int i = 0; i <= 90; ++i) {
    const double angle = i * M_PI / 180.0;
    line.push_back({radius * std::sin(angle), radius * (1.0 - std::cos(angle))});
  }
  const LaneFrame frame(line);
  const double angle = M_PI / 3.0;
  const Point outside{33.0 * std::sin(angle), radius - 33.0 * std::cos(angle)};
  const auto place = frame.locate(outside);
  EXPECT_NEAR(place.station, radius * angle, 0.05);
  EXPECT_NEAR(place.lateral, -3.0, 0.05);
  EXPECT_NEAR(place.heading, angle, 0.02);
}

TEST(LaneFrame, repeatedPointsAreOnePoint)
{
  const LaneFrame frame({{0.0, 0.0}, {10.0, 0.0}, {10.0, 0.0}, {20.0, 0.0}}, 2);
  EXPECT_DOUBLE_EQ(frame.locate({15.0, 0.0}).station, 5.0);
  EXPECT_TRUE(LaneFrame({{1.0, 1.0}, {1.0, 1.0}}).empty());
}

TEST(LaneFrame, aCarBelongsToTheWayItIsOn)
{
  // two ways that meet at the origin: one straight, one from the right
  const LaneFrame straight({{-50.0, 0.0}, {0.0, 0.0}, {50.0, 0.0}}, 1);
  const LaneFrame merging({{-30.0, -40.0}, {0.0, 0.0}, {50.0, 0.0}}, 1);
  const auto place = locate_in_nearest({straight, merging}, {-15.0, -20.0});
  ASSERT_TRUE(place.has_value());
  EXPECT_NEAR(place->station, -25.0, 1e-9);
  EXPECT_NEAR(place->lateral, 0.0, 1e-9);
  EXPECT_FALSE(locate_in_nearest({}, {0.0, 0.0}).has_value());
}

TEST(LaneFrame, aWayThatJoinsFartherAheadIsNotBesideTheRobot)
{
  // 20 Dec 16:18: a U-turn opening ahead leads from the opposite carriageway into the target lane;
  // "3 m behind the robot" along it was across the median, behind the kerb posts
  const LaneFrame straight({{-100.0, 0.0}, {0.0, 0.0}, {50.0, 0.0}}, 1);
  const LaneFrame u_turn({{30.0, 12.0}, {-10.0, 12.0}, {-10.0, 0.0}, {0.0, 0.0}, {50.0, 0.0}}, 3);
  const auto here = ways_past({u_turn, straight}, {-40.0, 3.2}, 0.0);
  ASSERT_EQ(here.size(), 1U);
  EXPECT_NEAR(here.front().locate({-60.0, 0.0}).station, -60.0, 1e-9);
  // past the opening both lead here: a car that comes out of it is behind the robot
  EXPECT_EQ(ways_past({u_turn, straight}, {20.0, 3.2}, 0.0).size(), 2U);
}

TEST(LaneFrame, aWayThatCrossesIsNotTheRobotsWay)
{
  const LaneFrame straight({{-100.0, 0.0}, {0.0, 0.0}, {50.0, 0.0}}, 1);
  const LaneFrame crossing({{-10.0, 12.0}, {-10.0, 0.0}, {0.0, 0.0}, {50.0, 0.0}}, 2);
  const auto here = ways_past({crossing, straight}, {-10.0, 3.2}, 0.0);
  ASSERT_EQ(here.size(), 1U);
  EXPECT_NEAR(here.front().locate({-10.0, 3.2}).lateral, 3.2, 1e-9);
}
