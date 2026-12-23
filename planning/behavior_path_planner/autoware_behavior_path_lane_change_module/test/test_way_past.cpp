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

#include "autoware/behavior_path_lane_change_module/decision/way_past.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using autoware::behavior_path_planner::lane_change::decision::Body;
using autoware::behavior_path_planner::lane_change::decision::room_between;
using autoware::behavior_path_planner::lane_change::decision::way_past;
using autoware::behavior_path_planner::lane_change::decision::way_up_to;

namespace
{
/// the truck that stands in the turn lane (22 Dec, 19:40)
constexpr Body truck{0.0, 0.0, 0.0, 2.88, 2.88, 1.07};

Body robot(const double x, const double y, const double yaw = 0.0)
{
  return {x, y, yaw, 1.25, 0.35, 0.41};
}
}  // namespace

TEST(WayPast, roomBetweenTwoBodies)
{
  EXPECT_NEAR(room_between(truck, robot(0.0, 3.0)), 3.0 - 0.41 - 1.07, 1e-9);
  EXPECT_NEAR(room_between(truck, robot(5.0, 0.0)), 5.0 - 0.35 - 2.88, 1e-9);
  EXPECT_NEAR(
    room_between(truck, robot(5.0, 3.0)), std::hypot(5.0 - 0.35 - 2.88, 3.0 - 0.41 - 1.07), 1e-9);
  EXPECT_NEAR(room_between(robot(5.0, 3.0), truck), room_between(truck, robot(5.0, 3.0)), 1e-9);
  // one lies across the other: no corner of either is inside the other
  const Body plank{0.0, 0.0, M_PI_2, 5.0, 5.0, 0.2};
  EXPECT_DOUBLE_EQ(room_between(truck, plank), 0.0);
  EXPECT_DOUBLE_EQ(room_between(truck, truck), 0.0);
}

TEST(WayPast, itPassesBesideAndNeverEntersTheStrip)
{
  std::vector<Body> way;
  for (double x = -10.0; x <= 10.0; x += 0.5) way.push_back(robot(x, 2.7));
  const auto past = way_past(way, truck);
  EXPECT_TRUE(past.is_passed);
  EXPECT_NEAR(past.room, 2.7 - 0.41 - 1.07, 1e-9);
  EXPECT_FALSE(past.ahead);
}

TEST(WayPast, itGoesInInFrontOfIt)
{
  const auto past =
    way_past({robot(0.0, 2.7), robot(4.0, 2.0, -0.3), robot(6.0, 0.5, -0.2)}, truck);
  EXPECT_TRUE(past.is_passed);
  ASSERT_TRUE(past.ahead);
  EXPECT_NEAR(*past.ahead, 6.0 - 0.35 * std::cos(0.2) - 0.41 * std::sin(0.2) - 2.88, 1e-9);
  EXPECT_LT(past.room, *past.ahead);
  // only the corner of its front is in the strip: what counts is that part of the body
  const auto corner = way_past({robot(4.0, 1.8, -0.3), robot(9.0, 0.5, -0.2)}, truck);
  ASSERT_TRUE(corner.ahead);
  EXPECT_GT(*corner.ahead, 4.0 - 2.88);
  EXPECT_LT(*corner.ahead, 4.0 + 1.25 - 2.88);
}

TEST(WayPast, itDoesNotMatterWhereTheRoadLeads)
{
  const auto turned = [](const Body & body, const double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    auto result = body;
    result.x = 74121.0 + body.x * c - body.y * s;
    result.y = 41021.0 + body.x * s + body.y * c;
    result.yaw = body.yaw + yaw;
    return result;
  };
  const std::vector<Body> way{robot(0.0, 2.7), robot(4.0, 1.8, -0.3), robot(7.0, 0.5, -0.2)};
  const auto straight = way_past(way, truck);
  for (const double yaw : {0.5, 2.0, 3.5, 5.5}) {
    std::vector<Body> other;
    for (const auto & body : way) other.push_back(turned(body, yaw));
    const auto past = way_past(other, turned(truck, yaw));
    EXPECT_TRUE(past.is_passed);
    EXPECT_NEAR(past.room, straight.room, 1e-6);
    EXPECT_NEAR(past.ahead.value_or(-1.0), straight.ahead.value_or(-2.0), 1e-6);
  }
}

TEST(WayPast, whoseEndIsBehindOrBesideItDoesNotPassIt)
{
  EXPECT_FALSE(way_past({robot(-12.0, 3.0), robot(-8.0, 1.0), robot(-6.0, 0.0)}, truck).is_passed);
  EXPECT_FALSE(way_past({robot(-12.0, 3.0), robot(0.0, 3.0), robot(3.0, 3.0)}, truck).is_passed);
  EXPECT_FALSE(way_past({}, truck).is_passed);
}

TEST(WayPast, itStandsOnTheRobotsWay)
{
  const auto past = way_past({robot(-8.0, 0.0), robot(-1.0, 0.0), robot(8.0, 0.0)}, truck);
  EXPECT_TRUE(past.is_passed);
  EXPECT_DOUBLE_EQ(past.room, 0.0);
}

TEST(WayUpTo, itEndsBehindIt)
{
  const auto up_to =
    way_up_to({robot(-20.0, 3.0), robot(-16.0, 2.0, -0.3), robot(-10.0, 0.0)}, truck);
  ASSERT_TRUE(up_to.clear);
  ASSERT_TRUE(up_to.until);
  EXPECT_NEAR(*up_to.clear, 10.0 - 1.25 - 2.88, 1e-9);
  EXPECT_NEAR(up_to.room, 10.0 - 1.25 - 2.88, 1e-9);
  EXPECT_NEAR(*up_to.until, std::hypot(4.0, 1.0) + std::hypot(6.0, 2.0) + 10.0 - 1.25 - 2.88, 1e-9);
}

TEST(WayUpTo, itStandsAcrossTheRoad)
{
  // its own strip lies beside the road: what counts is what the robot has in front of it
  auto across = truck;
  across.yaw = M_PI_2;
  const auto up_to = way_up_to({robot(-10.0, 0.0), robot(-4.0, 0.0)}, across);
  ASSERT_TRUE(up_to.clear);
  EXPECT_NEAR(*up_to.clear, 4.0 - 1.25 - 1.07, 1e-9);
}

TEST(WayUpTo, itStandsBesideTheWay)
{
  const auto up_to = way_up_to({robot(-10.0, 2.7), robot(0.0, 2.7)}, truck);
  EXPECT_NEAR(up_to.room, 2.7 - 0.41 - 1.07, 1e-9);
  EXPECT_FALSE(up_to.clear);
  EXPECT_FALSE(up_to.until);
}

TEST(WayUpTo, theWayGoesIntoItOrIsNone)
{
  const auto into = way_up_to({robot(-10.0, 0.0), robot(-3.0, 0.0)}, truck);
  EXPECT_DOUBLE_EQ(into.room, 0.0);
  EXPECT_DOUBLE_EQ(into.clear.value_or(-1.0), 0.0);
  EXPECT_FALSE(way_up_to({}, truck).clear);
  // what lies behind the robot is not ahead of it
  EXPECT_FALSE(way_up_to({robot(8.0, 0.0)}, truck).clear);
}
