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

// A place beside the lane and parallel to it: past it on the robot's own line, then one reverse
// into it. In a program of its own: the switches are read once per process (see CMakeLists.txt).

#include "lane_fixture.hpp"

#include <string>

TEST_F(TestFreespacePlanner, PastItThenOneReverse)
{
  for (const double side : {-2.0, -3.2, -1.2, 2.0}) {
    const auto place = pose_at(stop_x, lane_y + side, 0.0);
    ASSERT_TRUE(way_into(place)) << side << " " << why_;
    EXPECT_EQ(changes(), 1u);
    EXPECT_FALSE(way_.waypoints.front().is_back);
    EXPECT_GT(ahead(), stop_x + 1.8);  // the controllers start a move of that length
    EXPECT_LT(ahead(), stop_x + 9.0);
    expect_in(place);
    expect_drivable();
  }
}

// A lane that bends a little at the stop: the way ahead is then two turns the same way round, no S
TEST_F(TestFreespacePlanner, PastItOnALaneThatBends)
{
  for (const double bend : {-0.4, 0.4, -3.0, 3.0}) {  // [deg]
    set_map(false, false, false, bend);
    const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
    ASSERT_TRUE(way_into(place)) << bend << " " << why_;
    EXPECT_EQ(changes(), 1u);
    EXPECT_FALSE(way_.waypoints.front().is_back);
    expect_in(place);
    expect_drivable();
  }
}

TEST_F(TestFreespacePlanner, AlreadyPastItOnlyTheReverse)
{
  const auto place = pose_at(stop_x - 6.0, lane_y - 2.0, 0.0);
  ASSERT_TRUE(way_into(place)) << why_;
  EXPECT_EQ(changes(), 0u);
  expect_in(place);
  expect_drivable();
}

// stopped in the middle of the reverse, already turned: on into the same place
TEST_F(TestFreespacePlanner, FromTheMiddleOfTheReverse)
{
  const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
  ASSERT_TRUE(way_into(place)) << why_;
  size_t i = 0;
  while (i < way_.waypoints.size() && degrees(way_.waypoints[i].pose.pose) < 12.0) ++i;
  ASSERT_LT(i, way_.waypoints.size());
  const auto robot = way_.waypoints[i].pose.pose;
  ASSERT_TRUE(way_into(place, robot)) << why_;
  EXPECT_EQ(changes(), 0u);
  expect_in(place);
}

TEST_F(TestFreespacePlanner, NoReverseOverGroundNoLidarSaw)
{
  const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
  EXPECT_FALSE(way_into(place, pose_at(stop_x, lane_y, 0.0), false));  // no such map at all

  hide(
    stop_x + 0.6, stop_x + 0.7, lane_y - 2.1,
    lane_y - 2.0);  // one cell under its body in the place
  EXPECT_FALSE(way_into(place));
  EXPECT_TRUE(blocked_);

  seen_ = grid_;
  hide(stop_x + 8.0, stop_x + 9.0, lane_y - 0.5, lane_y + 0.5);  // ahead of where it turns back
  EXPECT_TRUE(way_into(place)) << why_;
}

TEST_F(TestFreespacePlanner, NoWayAheadOverGroundNoLidarSaw)
{
  const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
  hide(stop_x + 1.5, stop_x + 1.6, lane_y - 0.05, lane_y + 0.05);  // one cell before its bumper
  EXPECT_FALSE(way_into(place));
  EXPECT_TRUE(blocked_);
  EXPECT_NE(why_.find("ahead over ground no lidar has seen"), std::string::npos) << why_;
}

// the lidars never see the strip straight before the bumper; they saw it from a metre before
TEST_F(TestFreespacePlanner, WhatWasSeenOnTheWayInIsKnown)
{
  const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
  const auto all = seen_;
  const auto from = [&](const double x) {
    seen_ = all;
    hide(x - 0.35, x + 1.6, lane_y - 0.55, lane_y + 0.55);
  };
  new_route();
  for (double x = stop_x - 2.0; x < stop_x - 0.01; x += 0.1) {
    from(x);
    cycle_on_the_way_in(pose_at(x, lane_y, 0.0), 2.0);
  }
  const auto robot = pose_at(stop_x, lane_y, 0.0);
  from(stop_x);
  stands(robot);
  EXPECT_TRUE(way_from_there(place, robot)) << why_;

  // a new trip to the same customer comes while it stands there: the ground has not moved
  new_route();
  stands(robot);
  EXPECT_TRUE(way_from_there(place, robot)) << why_;

  // and one that does not pull in (home, into a spot across the lane) comes in between: it still has not moved
  new_route(pose_at(stop_x, lane_y - 4.0, M_PI_2));
  cycle_on_the_way_in(robot, 0.0);
  new_route();
  stands(robot);
  EXPECT_TRUE(way_from_there(place, robot)) << why_;
}

// it stood there: no lidar sees the ground under the robot's own body
TEST_F(TestFreespacePlanner, TheGroundItStandsOnIsKnown)
{
  hide(stop_x - 0.35, stop_x + 1.25, lane_y - 0.41, lane_y + 0.41);
  const auto place = pose_at(stop_x - 2.0, lane_y - 1.2, 0.0);
  EXPECT_TRUE(way_into(place)) << why_;
}

TEST_F(TestFreespacePlanner, SomethingInThePlaceOrOnTheWay)
{
  const auto place = pose_at(stop_x, lane_y - 2.0, 0.0);
  occupy(stop_x + 0.5, lane_y - 2.0);
  EXPECT_FALSE(way_into(place));
  EXPECT_TRUE(blocked_);

  std::fill(grid_.data.begin(), grid_.data.end(), 0);
  for (double y = lane_y - 1.0; y < lane_y + 2.4; y += resolution)
    occupy(stop_x + 3.0, y);  // across the lane
  EXPECT_FALSE(way_into(place));
  EXPECT_TRUE(blocked_);
}

// its nose would stand in the junction (20 m) with the usual stop past the place
TEST_F(TestFreespacePlanner, NeverIntoAJunction)
{
  set_map(true);
  const auto place = pose_at(stop_x - 2.0, lane_y - 2.0, 0.0);
  ASSERT_TRUE(way_into(place)) << why_;
  EXPECT_LE(ahead() + 1.25, 20.0);
  EXPECT_FALSE(way_into(pose_at(stop_x + 1.5, lane_y - 2.0, 0.0)));
  EXPECT_FALSE(blocked_);  // nothing to wait for

  set_map(false);
  EXPECT_TRUE(way_into(pose_at(stop_x + 1.5, lane_y - 2.0, 0.0))) << why_;
}

// A place in the robot's own line is none beside it, one that points against the lane neither
TEST_F(TestFreespacePlanner, OnlyBesideItsOwnLineAndAlongTheLane)
{
  EXPECT_FALSE(way_into(pose_at(stop_x + 3.0, lane_y - 0.4, 0.0)));
  EXPECT_FALSE(way_into(pose_at(stop_x, lane_y - 2.0, M_PI)));
}

// Parking at home: the spot lies across the lane. The same plan as before this file was written.
TEST_F(TestFreespacePlanner, ASpotAcrossTheLaneAsBefore)
{
  set_map(false, true);
  const auto place = pose_at(stop_x + 3.0, 15.5, M_PI_2);
  ASSERT_TRUE(way_into(place, pose_at(stop_x, lane_y, 0.0), false)) << why_;
  EXPECT_EQ(changes(), 1u);
  EXPECT_EQ(way_.waypoints.size(), 122u);
  EXPECT_NEAR(ahead(), 19.7, 1e-3);  // the stop past it
  EXPECT_NEAR(end().position.x, 17.0, 1e-3);
  EXPECT_NEAR(end().position.y, 15.25, 1e-3);  // a quarter of a metre past the goal, as always
  EXPECT_NEAR(degrees(end()), 90.0, 0.01);
  EXPECT_NE(why_.find("arc R 2.70 m over 90 deg, 2.05 m straight into the goal"), std::string::npos)
    << why_;
}
