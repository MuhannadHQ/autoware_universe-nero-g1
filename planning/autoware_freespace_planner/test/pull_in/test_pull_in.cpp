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

// Pulling in at a customer: a route that ends on a lane. In a program of its
// own: the switches are read once per process (see CMakeLists.txt).

#include "../place_along_lane/lane_fixture.hpp"
#include "autoware/freespace_planner/ends_with_pull_in.hpp"
#include "autoware/freespace_planner/pull_in.hpp"

#include <memory>
#include <string>
#include <vector>

using autoware::freespace_planner::pull_in::a_car_waits;
using autoware::freespace_planner::pull_in::least_right;
using autoware::freespace_planner::pull_in::most_right;
using autoware::freespace_planner::pull_in::reach;
using autoware::freespace_planner::pull_in::offsets;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;

namespace
{
PredictedObject object_at(
  const uint8_t label, const double x, const double y, const double yaw, const double speed = 0.0)
{
  PredictedObject o;
  o.classification.resize(1);
  o.classification[0].label = label;
  o.classification[0].probability = 0.9;
  o.kinematics.initial_pose_with_covariance.pose = pose_at(x, y, yaw);
  o.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
  const bool person = label == ObjectClassification::PEDESTRIAN;
  o.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  o.shape.dimensions.x = person ? 0.6 : 4.6;
  o.shape.dimensions.y = person ? 0.6 : 1.9;
  o.object_id.uuid[0] = 7;
  return o;
}
}  // namespace

class TestPullIn : public TestFreespacePlanner
{
protected:
  void SetUp() override
  {
    TestFreespacePlanner::SetUp();
    set_map(false, false, true);
  }
};

// Ahmed, 2026-12-29: "nearest to the goal in terms of vertically. laterally the right the better since its closer to the customer"
// at the same distance before and behind the goal it is one row: the furthest right of both comes first
TEST(PullInOffsets, NearestToTheGoalFirstAndThereTheFurthestRight)
{
  const auto all = offsets();
  EXPECT_NEAR(all.front().along, 0.0, 1e-9);
  double least = 9.0, most = 0.0;
  for (size_t i = 0; i < all.size(); ++i) {
    least = std::min(least, all[i].right);
    most = std::max(most, all[i].right);
    EXPECT_LE(std::abs(all[i].along), reach + 1e-6);
    if (i == 0) continue;
    EXPECT_GE(std::abs(all[i].along), std::abs(all[i - 1].along) - 1e-6) << i;
    if (std::abs(all[i].along) < std::abs(all[i - 1].along) + 1e-6) {
      EXPECT_LE(all[i].right, all[i - 1].right + 1e-6) << i;
    }
    if (all[i].along > 0.0) {
      EXPECT_NEAR(all[i].along, -all[i - 1].along, 1e-6) << i;  // both sides are asked
    }
  }
  EXPECT_NEAR(least, least_right, 1e-6);
  EXPECT_NEAR(most, most_right, 1e-6);
}

// north is up: a street to the north-west, the house on its right is to the north-east
TEST(PullInArea, LiesAtTheGoalAlongItsHeading)
{
  using autoware::freespace_planner::in_pull_in_area;
  const auto goal = pose_at(100.0, 50.0, 0.75 * M_PI);
  const auto in = [&](const double ahead, const double right) {
    return in_pull_in_area(goal, autoware_utils::calc_offset_pose(goal, ahead, -right, 0.0).position);
  };
  EXPECT_TRUE(in(0.0, 0.0));
  EXPECT_TRUE(in(13.9, 7.9));
  EXPECT_TRUE(in(-15.9, 7.9));
  EXPECT_TRUE(in(13.9, -2.4));
  EXPECT_FALSE(in(14.1, 0.0));
  EXPECT_FALSE(in(-16.1, 0.0));
  EXPECT_FALSE(in(0.0, 8.1));
  EXPECT_FALSE(in(0.0, -2.6));
}

TEST(PullInACarWaits, WhichOneCounts)
{
  autoware::freespace_planning_algorithms::VehicleShape robot(1.6, 0.82, 0.85, 0.35, 0.35);
  const auto place = pose_at(0.0, 0.0, 0.0);  // the robot's line 2 m to its left
  const auto waits = [&](const PredictedObject & o, const bool drove) {
    return a_car_waits(o, drove, place, 2.0, robot);
  };
  constexpr auto car = ObjectClassification::CAR;
  EXPECT_TRUE(
    waits(object_at(car, 0.5, 7.0, -M_PI_2), true));  // across the street, drove a moment ago
  EXPECT_FALSE(waits(object_at(car, 0.5, 7.0, -M_PI_2), false));      // parked there
  EXPECT_FALSE(waits(object_at(car, 0.5, 7.0, -M_PI_2, 2.0), true));  // drives
  EXPECT_FALSE(
    waits(object_at(car, -2.0, 2.0, 0.0), true));  // stopped behind the robot in its lane
}

// [m] to the right in an empty lot: 5 m from the lane's middle and further it lies beside another lane
constexpr double furthest = 4.8;

TEST_F(TestPullIn, AtTheStopWithOneReverse)
{
  arrive();
  ASSERT_TRUE(pulls_in());
  plan_as_the_car_does();
  EXPECT_FALSE(stays());
  EXPECT_NEAR(right(), furthest, 0.02);
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_EQ(gear_changes(), 1u);
}

// the goal is the house: where the robot stood when it first looked does not move the place
TEST_F(TestPullIn, AtTheGoalAlsoWhenItStoppedShortOfIt)
{
  arrive(pose_at(stop_x - 0.4, lane_y, 0.0));
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_NEAR(right(), furthest, 0.02);
}

TEST_F(TestPullIn, CloserToTheLaneOnlyWhereThereIsNoMoreRoom)
{
  for (double x = 0.0; x < 39.9; x += resolution)
    occupy(x, lane_y - 2.25);  // a wall from 2.2 m on: 1.4 m of room for the robot's middle, a cell to spare
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(right(), 1.4, 0.02);
}

TEST_F(TestPullIn, AsFarRightAsIsFreeAtTheStop)
{
  for (double x = 0.0; x < 39.9; x += resolution)
    occupy(x, lane_y - 4.25);  // 3.4 m of room for the robot's middle, a cell to spare
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_NEAR(right(), 3.4, 0.02);
}

// (T-2073: it stood 2.5 m past the stop, though 1.2 m to the right was free at the stop itself)
TEST_F(TestPullIn, AtTheStopCloserToTheLaneRatherThanFurtherAlong)
{
  for (double x = 0.0; x < stop_x + 1.5; x += resolution)
    for (double y = 2.25; y < 6.5; y += resolution) occupy(x, lane_y - y);  // beside the stop 1.4 m of room, from 1.5 m ahead on all of it
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_NEAR(right(), 1.4, 0.02);
}

// (T-1982: half a metre ahead of the stop, between two parked cars)
TEST_F(TestPullIn, AMetreToTheRightWhereThereIsNoMoreRoom)
{
  for (double x = 0.0; x < 39.9; x += resolution) occupy(x, lane_y - 1.85);
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_NEAR(right(), 1.0, 0.02);
}

// the same route sent again while it stands in the place nearest to the lane, a little short of it
TEST_F(TestPullIn, StandsInTheNearestPlaceAlready)
{
  arrive(pose_at(stop_x, lane_y - (least_right - 0.1), 0.0));
  look(100.0);
  EXPECT_TRUE(stays());
}

// ... and in the one furthest from the goal: it does not plan back into the lane
TEST_F(TestPullIn, StandsInTheFurthestPlaceAlready)
{
  for (const double ahead : {-reach, reach}) {
    arrive(pose_at(stop_x + ahead, lane_y - furthest, 0.0));
    ASSERT_TRUE(pulls_in()) << ahead;
    look(100.0);
    EXPECT_TRUE(stays()) << ahead;
  }
}

// The map knows an edge no better than a cell: a wall that begins in one cell now begins in the next one a moment later
// (T-2073: one cell beside the place, there and gone, stopped the robot 23 times half-way)
TEST_F(TestPullIn, FreeToTheEndWhenTheNextMapHasTheWallOneCellNearer)
{
  const auto wall = [this](const int cells) {
    std::fill(grid_.data.begin(), grid_.data.end(), 0);
    for (double x = resolution / 2.0; x < 40.0; x += resolution) {
      occupy(x, lane_y - (cells + 0.5) * resolution);
    }
  };
  int chosen = 0, watched = 0;
  for (int cells = 15; cells <= 40; ++cells) {
    wall(cells);
    arrive();
    if (!look(100.0)) continue;  // no room for a place
    ++chosen;
    EXPECT_FALSE(something_on_the_way()) << cells;
    wall(cells - 1);
    EXPECT_FALSE(something_on_the_way()) << "a wall " << cells << " cells beside the lane's middle, a place "
                                         << right() << " m beside it";
    wall(cells - 2);
    watched += something_on_the_way();
  }
  EXPECT_GE(chosen, 15);
  EXPECT_GE(watched, 2);  // more than a cell is not the map's edge moving: the watch must see it
}

// Where it stands it has not chosen: a way that leads away from a thing it stands beside keeps the margin of the watch, and has a cell
// more as soon as it has moved off
TEST_F(TestPullIn, ACellMoreFromWhereItHasMovedOff)
{
  arrive();
  std::vector<Pose> back;  // 5 m straight back
  for (int i = 0; i <= 50; ++i) back.push_back(pose_at(stop_x - 0.1 * i, lane_y, 0.0));
  const auto clear = [this] { std::fill(grid_.data.begin(), grid_.data.end(), 0); };
  EXPECT_TRUE(room_to_choose(back, true));
  EXPECT_TRUE(room_to_choose(back, false));

  // a thing before its bumper, from touching to far away, a cell at a time: nearer than the margin | just the margin | a cell more
  int just = 0;
  double just_free = 0.0;
  for (double gap = 0.05; gap < 0.6; gap += resolution) {
    clear();
    put_before_the_bumper(back.front(), gap);
    const bool watch = free_for_the_watch(back);
    const bool chosen = room_to_choose(back, false);
    EXPECT_EQ(room_to_choose(back, true), watch) << gap;  // it leads away from it
    EXPECT_FALSE(chosen && !watch) << gap;
    if (watch && !chosen) {
      ++just;
      just_free = gap;
    }
  }
  EXPECT_EQ(just, 1);  // one cell, no more

  // beside a thing where it stands, and 3 m on a second one beside the way
  int beside_too_near = 0, beside_free = 0;
  for (double side = 0.45; side < 1.2; side += resolution) {
    clear();
    occupy(stop_x - 3.0, lane_y + side);
    const bool room = room_to_choose(back, false);
    put_before_the_bumper(back.front(), just_free);
    EXPECT_EQ(room_to_choose(back, true), room) << side;  // the second thing gets its cell more
    ++(room ? beside_free : beside_too_near);
  }
  EXPECT_GE(beside_too_near, 2);
  EXPECT_GE(beside_free, 2);
}

TEST_F(TestPullIn, FromBesideAThingItStillFindsItsWay)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  stand_at_turned(12.0);
  int near = 0;
  for (double gap = 0.15; gap < 0.45; gap += 0.02) {
    std::fill(grid_.data.begin(), grid_.data.end(), 0);
    put_before_the_bumper(where_it_stands(), gap);
    if (!free_for_the_watch({where_it_stands()})) continue;  // no way begins there, as before
    near += !room_to_choose({where_it_stands()}, false);     // the cases this is about
    EXPECT_TRUE(look(111.0, 110.0)) << "a thing " << gap << " m before the bumper";
  }
  EXPECT_GE(near, 2);
}

// [m] the robot in its place to a person of 0.6 m at y m beside the lane, straight beside it
double beside(const double y, const double right) { return std::abs(y - right) - 0.3 - 0.41; }

// (T-2079: somebody 22.9 m to the right moved the place by a metre)
TEST_F(TestPullIn, SomebodyFarBesideItMovesNothing)
{
  put(object_at(ObjectClassification::PEDESTRIAN, stop_x + 0.4, lane_y - 12.0, 0.0), false);
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_NEAR(right(), furthest, 0.02);
}

// (T-2119: the customer stands 3 m to the right, before their door. Between them and the door it would be 4.2 m)
TEST_F(TestPullIn, OnTheLanesSideOfACustomerWhoWaits)
{
  put(object_at(ObjectClassification::PEDESTRIAN, stop_x + 0.5, lane_y - 3.0, 0.0), false);
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_LT(right(), 3.0);
  EXPECT_GE(beside(3.0, right()), 1.0 - 1e-3);  // the aim
  EXPECT_LT(beside(3.0, right()), 1.0 + 0.2);   // and no further from the house than that takes
}

// nearer than the aim where there is nothing else as near to the goal: as far right as the map leaves, and slowly.
// (2.6 m: at 1.0 m to the right, the least there is, 0.89 m from them; with 2.4 m the map leaves no place there at all)
TEST_F(TestPullIn, NearerThanTheAimWhereNothingElseIsFree)
{
  put(object_at(ObjectClassification::PEDESTRIAN, stop_x + 0.5, lane_y - 2.6, 0.0), false);
  for (double x = -0.7; x < 0.75; x += resolution) {  // as the car's map has a person: 0.4 m more on every side
    for (double y = -0.7; y < 0.75; y += resolution) occupy(stop_x + 0.5 + x, lane_y - 2.6 + y);
  }
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_LT(right(), 2.6);
  EXPECT_LT(beside(2.6, right()), 1.0);
  EXPECT_GE(beside(2.6, right()), 0.5);  // the hard distance, the map keeps it
}

// Somebody walks along the street beside the way the vehicle is about to drive: from 0.5 m between the bodies on it does not wait for them
// (Ahmed, 2026-12-28: 0.5 m is the least), nearer it does. 0.5 m = 0.2 m round the vehicle and 0.3 m round a road user
TEST_F(TestPullIn, WaitsForSomebodyWhoWalksNearerThanHalfAMetreBesideItsWay)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  for (const double side : {1.0, -1.0}) {
    for (const auto & [between, waits] : std::vector<std::pair<double, bool>>{{0.45, true}, {0.55, false}}) {
      const double y = lane_y + side * (0.41 + between + 0.3);  // half the vehicle, half of them
      put(object_at(ObjectClassification::PEDESTRIAN, stop_x + 3.0, y, 0.0, 0.8), false);
      EXPECT_EQ(waits_for_somebody(), waits) << between << " m from its way, on the " << (side > 0.0 ? "left" : "right");
    }
  }
}

TEST_F(TestPullIn, NothingFitsItStaysInTheLane)
{
  fill_beside(0.0, 39.9);
  arrive();
  for (double t = 100.0; t < 103.95; t += 0.1) {
    EXPECT_FALSE(look(t));
    EXPECT_FALSE(stays()) << t;  // somebody may just be walking past
  }
  EXPECT_EQ(reason(104.0), "in the lane, for 4 s: no free way into a place beside the lane");
  look(104.6);
  EXPECT_TRUE(stays());
}

// why none of them, for the log: each place once
TEST_F(TestPullIn, HowManyPlacesFailedForWhichReason)
{
  const int all = static_cast<int>(offsets().size());
  const auto sum = [](const auto & r) { return r.taken + r.waits + r.blocked + r.not_seen + r.no_way; };
  for (double x = 0.0; x < 39.9; x += resolution) {
    for (double y = 1.0; y < 6.5; y += 0.6) occupy(x, lane_y - y);
  }
  arrive();
  EXPECT_FALSE(look(100.0));
  EXPECT_EQ(refused().taken, all);
  EXPECT_EQ(sum(refused()), all);

  // the places are free, a row of things stands between them and the lane
  std::fill(grid_.data.begin(), grid_.data.end(), 0);
  for (double x = 0.0; x < 39.9; x += resolution) occupy(x, lane_y - 0.8);
  arrive();
  EXPECT_FALSE(look(100.0));
  EXPECT_GT(refused().blocked, 0);
  EXPECT_EQ(refused().not_seen, 0);
  EXPECT_EQ(sum(refused()), all);

  // nothing stands there, and no lidar has seen the ground beside the lane, not on the trips before either
  std::fill(grid_.data.begin(), grid_.data.end(), 0);
  forget_the_ground();
  hide(0.0, 39.9, lane_y - 6.0, lane_y - 0.8);
  arrive();
  EXPECT_FALSE(look(100.0));
  EXPECT_GT(refused().not_seen, 0);
  EXPECT_EQ(refused().blocked, 0);
  EXPECT_EQ(sum(refused()), all);
  EXPECT_NE(to_text(refused()).find("over ground no lidar has seen"), std::string::npos);
}

// (T-2052: many free places, no way into any of them. A look at them all took three cycles and more, no path went out meanwhile)
TEST_F(TestPullIn, ALookLeavesEveryCycleItsTime)
{
  for (double x = 0.0; x < 39.9; x += resolution) occupy(x, lane_y - 0.8);  // the places are free, a row stands before them
  arrive();
  ASSERT_TRUE(look(100.0) || !looking());
  const auto whole = refused();

  arrive();
  double longest = 0.0;
  int cycles = 0;
  do {
    longest = std::max(longest, cycle(100.0 + 0.1 * cycles));
    EXPECT_FALSE(stays()) << cycles;
  } while (looking() && ++cycles < 100);
  EXPECT_LT(longest, 0.1);  // [s] the planner's own cycle on the car
  EXPECT_FALSE(looking());
  EXPECT_EQ(to_text(refused()), to_text(whole));
}

// (T-2069, 2026-12-29: the car ahead drove off while the vehicle looked. The places at the stop had been asked before that, and it took one
// 4 m behind it)
TEST_F(TestPullIn, TheNearestOneWhenItIsTakenNotWhenItWasAsked)
{
  const auto row = [this](const int8_t what) {  // beside the stop and ahead of it: only places behind the stop are left
    for (double x = stop_x - 1.0; x < 39.9; x += resolution) at(grid_, x, lane_y - 0.8) = what;
  };
  row(100);
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_LT(along(), -1.0);

  arrive();
  cycle(100.0);
  ASSERT_TRUE(looking());
  row(0);
  ASSERT_TRUE(look(100.1));
  EXPECT_NEAR(along(), 0.0, 0.05);
  EXPECT_NEAR(right(), furthest, 0.05);
}

// while it asks the nearer ones once more, something comes into the one it had found
TEST_F(TestPullIn, AnotherOneWhenTheOneItFoundIsTakenMeanwhile)
{
  for (double x = 0.0; x < stop_x + 8.0; x += resolution) occupy(x, lane_y - 0.8);  // the ways into the places at the stop lead over it
  arrive();
  ASSERT_TRUE(look(100.0));
  const auto found = place();
  EXPECT_GT(along(), 0.4);

  arrive();
  size_t before = 0;
  int cycles = 0;
  do {
    before = asked();
    cycle(100.0 + 0.1 * cycles);
  } while (asked() > before && ++cycles < 100);
  ASSERT_TRUE(looking());  // it has begun again
  occupy(found.position.x, found.position.y);
  ASSERT_TRUE(look(100.0 + 0.1 * cycles));
  EXPECT_GT(autoware_utils::calc_distance2d(place(), found), 0.3);
}

// the log says it also when a place is taken: a drive that ended 4 m from the stop did not tell why not nearer
TEST_F(TestPullIn, SaysWhyNotNearerWhenItTakesOne)
{
  for (double x = stop_x - 1.0; x < 39.9; x += resolution) occupy(x, lane_y - 0.8);
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_LT(along(), -1.0);
  EXPECT_GT(refused().taken + refused().blocked, 0);
}

// it does not give up before it has asked all of them: the last one may be free
TEST_F(TestPullIn, ALookGoesToItsEndBeforeItGivesUp)
{
  for (double x = 0.0; x < 39.9; x += resolution) occupy(x, lane_y - 0.8);
  arrive();
  look(100.0);
  int cycles = 0;
  do {
    cycle(104.5 + 0.1 * cycles);  // it has waited its time
    EXPECT_NE(stays(), looking()) << cycles;
  } while (looking() && ++cycles < 100);
  EXPECT_TRUE(stays());
}

TEST_F(TestPullIn, WhatWasInTheWayHasGone)
{
  fill_beside(0.0, 39.9);
  arrive();
  EXPECT_FALSE(look(100.0));
  std::fill(grid_.data.begin(), grid_.data.end(), 0);
  EXPECT_TRUE(look(102.0));
  EXPECT_NEAR(right(), furthest, 0.02);
}

// standing past the place, the reverse not begun: something stands in the place
TEST_F(TestPullIn, AnotherPlaceOnceAndNeverBack)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  const double first = along(), first_right = right();
  const double past = furthest_ahead();
  occupy(stop_x + first + 0.5, lane_y - first_right);
  stand_at(pose_at(past, lane_y, 0.0));
  EXPECT_FALSE(look(111.0, 110.0));  // blocked for a second: the same place or none
  EXPECT_FALSE(look(113.0, 110.0));
  ASSERT_TRUE(look(114.1, 110.0));
  EXPECT_TRUE(changed());
  EXPECT_GT(std::hypot(along() - first, right() - first_right), 0.4);

  // that one is taken too, the first is free again: it does not go back, and stays in the lane in
  // the end
  std::fill(grid_.data.begin(), grid_.data.end(), 0);
  occupy(stop_x + along() + 0.5, lane_y - right());
  for (double t = 121.0; t < 139.5; t += 1.0) {
    EXPECT_FALSE(look(t, 120.0));
    EXPECT_FALSE(stays()) << t;
  }
  look(140.1, 120.0);
  EXPECT_TRUE(stays());
}

TEST_F(TestPullIn, ANewWayIntoTheSamePlace)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  stand_at_turned(12.0);
  ASSERT_TRUE(look(111.0, 110.0));
  EXPECT_FALSE(changed());
  EXPECT_NEAR(right(), furthest, 0.02);
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_EQ(gear_changes(), 0u);
}

// turned out of its lane already: it stands and says so, but has never arrived
TEST_F(TestPullIn, HalfWayItNeverSaysDone)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  stand_at_turned(20.0);
  fill_beside(0.0, 39.9);
  for (double t = 111.0; t < 200.0; t += 1.0) {
    EXPECT_FALSE(look(t, 110.0));
    EXPECT_FALSE(stays()) << t;
  }
  EXPECT_NE(reason(200.0).find("half-way into its place, for 90 s: blocked"), std::string::npos)
    << reason(200.0);
}

// T-2119_slow, 2026-12-30: somebody walked slowly through the first place and into the second one. It stood across the lane for good,
// the first place free again behind him
TEST_F(TestPullIn, HalfWayItAsksAllPlacesAgainAsLongAsItIsBlocked)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  const auto first = place();
  stand_at_turned(40.0);  // one reverse is the only way from here
  occupy(first.position.x + 0.5, first.position.y);
  ASSERT_TRUE(look(114.1, 110.0));
  const auto second = place();
  ASSERT_GT(autoware_utils::calc_distance2d(first, second), 0.4);

  std::fill(grid_.data.begin(), grid_.data.end(), 0);
  occupy(second.position.x - 0.45, second.position.y + 0.6);  // at its rear corner, beside the way into the first one
  EXPECT_FALSE(look(123.0, 120.0));  // not blocked for long yet
  ASSERT_TRUE(look(124.1, 120.0));
  EXPECT_LT(autoware_utils::calc_distance2d(place(), first), 0.05);
}

TEST_F(TestPullIn, InItsPlaceItIsDone)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  stand_at(pose_at(stop_x + 0.4, lane_y - (right() - 0.05), 0.05));  // stopped a little short
  look(130.0);
  EXPECT_TRUE(stays());
}

// The lidar step takes returns from right behind the antenna for the robot's own: a pole up to 6 cm thick, its top 0.87 to 1.14 m high,
// is seen until it is 0.48 m behind the tail and then no more. The way was planned round it. But whoever blocks the robot then would
// have it ask for a new way, on a map without the pole. It never comes to that: with so little of its way left it is in its place.
TEST_F(TestPullIn, WhereItNoLongerSeesAPoleBehindItItIsInItsPlace)
{
  constexpr double tail = 0.35;                           // [m] behind the rear axle
  constexpr double unseen_from = 0.12, unseen_to = 0.48;  // [m] behind the tail
  constexpr double beside = 0.05, cell = 0.1;             // [m]
  arrive();
  ASSERT_TRUE(look(100.0));
  const auto free_place = place();
  size_t asked = 0;
  double most_left = 0.0;  // [m] of its way, when it sees the pole no more
  for (double behind = 0.25; behind < 0.9; behind += 0.1) {
    for (const double left : {-0.05, 0.05}) {
      const auto pole_there = autoware_utils::calc_offset_pose(free_place, -tail - behind, left, 0.0);
      const auto & pole = pole_there.position;
      const auto with_the_pole = [&]() {
        clear();
        occupy(pole.x, pole.y);
      };
      with_the_pole();
      arrive();
      ASSERT_TRUE(look(100.0)) << behind;
      const auto first = place();
      ASSERT_GT(room_on_its_way(), 0.14) << behind;
      for (const auto & robot : reverse()) {
        const auto seen_from_it = autoware_utils::inverse_transform_pose(pole_there, robot).position;
        const double gap = -seen_from_it.x - tail;
        if (gap < unseen_from - cell || gap > unseen_to + cell || std::abs(seen_from_it.y) > beside + cell) continue;
        ++asked;
        const double to_go = autoware_utils::calc_distance2d(robot, first);
        most_left = std::max(most_left, to_go);
        with_the_pole();
        arrive();
        ASSERT_TRUE(look(100.0));
        clear();  // the pole is forgotten, and somebody steps behind the tail, beside it
        const auto somebody = autoware_utils::calc_offset_pose(robot, -tail - 0.1, 0.35, 0.0).position;
        occupy(somebody.x, somebody.y);
        stand_at(robot);
        const bool new_way = look(114.1, 110.0);
        if (stays()) continue;
        with_the_pole();
        ADD_FAILURE() << "pole " << behind << " m behind its place, " << left << " m to the left; it stands " << gap << " m before it, "
                      << to_go << " m before its place, turned " << degrees(robot) << " deg, and is not done: "
                      << (new_way ? "a new way, past the pole at " + std::to_string(room_on_its_way()) + " m" : std::string("no new way"));
      }
    }
  }
  RecordProperty("asked", static_cast<int>(asked));
  RecordProperty("most_left_mm", static_cast<int>(1000.0 * most_left));
  EXPECT_GT(most_left, 0.15) << asked << " asked";  // not only at the end of its way
}

// the same route sent again while it stands in its place
TEST_F(TestPullIn, BesideTheLaneAlreadyItStays)
{
  arrive(pose_at(stop_x + 3.0, lane_y - 1.9, 0.05));
  ASSERT_TRUE(pulls_in());
  look(100.0);
  EXPECT_TRUE(stays());
}

// Every trip begins in the spot at home. The way out of it has a goal of its own, on the street at home; the ground at the customer is
// seen on the way to the customer all the same (T-2070, 2026-12-29: "146 only over ground no lidar has seen", all of it had been seen)
TEST_F(TestPullIn, AfterTheWayOutOfTheSpotAtHome)
{
  set_map();
  new_route_from_home();
  ASSERT_TRUE(on_the_way_out());
  stands(pose_at(stop_x, lane_y, 0.0));
  ASSERT_TRUE(pulls_in());
  ASSERT_TRUE(look(100.0)) << refused().not_seen << " places only over ground no lidar has seen";
  EXPECT_NEAR(right(), furthest, 0.02);
  EXPECT_NEAR(along(), 0.0, 0.02);
}

// ... and it is over then. On the way out only what the vehicle meets within 4 s counts (it is 20 m long); a pull-in is watched to its end
TEST_F(TestPullIn, WatchedToItsEndAlsoOnATripFromHome)
{
  set_map();
  new_route_from_home();
  stands(pose_at(stop_x, lane_y, 0.0));
  cycle_in_parking(true);
  EXPECT_FALSE(on_the_way_out());
  ASSERT_TRUE(look(100.0));
  EXPECT_FALSE(something_on_the_way());
  occupy(place().position.x, place().position.y);
  EXPECT_TRUE(something_on_the_way());
}

// ... and what was completed was the way out
TEST_F(TestPullIn, TheWayOutCompletedIsNotThePullInCompleted)
{
  set_map();
  new_route_from_home();
  stands(pose_at(stop_x, lane_y, 0.0));
  selector_says(false);
  cycle_in_parking(true, true);
  EXPECT_FALSE(stays());
}

// It stands in its place at one customer, and the trip to the next one comes. What the selector said last was about the route before
TEST_F(TestPullIn, WhatWasSaidOnTheRouteBeforeDoesNotCount)
{
  arrive();
  EXPECT_TRUE(pulls_in());
  new_route();
  EXPECT_FALSE(pulls_in());
  selector_says(true);
  EXPECT_TRUE(pulls_in());
}

// the customer lives 4 m along the street at home: in the spot the vehicle stands where it would pull in, and drives out all the same
TEST_F(TestPullIn, NextDoorItLeavesTheSpotFirst)
{
  set_map();
  new_route_from_home(4.0);
  ASSERT_TRUE(on_the_way_out());
  stands(pose_at(spot_x, spot_y, M_PI_2), true, false);
  cycle_in_parking(false);
  EXPECT_TRUE(on_the_way_out());
  stands(pose_at(spot_x, spot_y, M_PI_2), true, false);
  selector_says(false);
  EXPECT_FALSE(pulls_in());
}

TEST_F(TestPullIn, OnlyAtTheEndOfARouteOnALane)
{
  arrive();
  selector_says(false);
  EXPECT_FALSE(pulls_in());  // Parking, but on the way out of a spot
  arrive();
  EXPECT_TRUE(pulls_in());

  set_map(false, false, false);  // at a customer the map has no parking lot
  arrive();
  EXPECT_TRUE(pulls_in());
}

// The selector orders the pull-in and the planner has not got the lanes yet (it was started anew). The vehicle stands at its stop, at the
// goal: for a parking move into a spot that would be "parked". It waits, and pulls in when they are there
TEST_F(TestPullIn, WithoutTheLanesItWaits)
{
  arrive();
  take_the_lanes();
  const auto robot = pose_at(stop_x, lane_y, 0.0);
  for (int i = 0; i < 3; ++i) {
    cycle_with(parking(true), robot);
    EXPECT_TRUE(said_a_plan());
    EXPECT_FALSE(said_to_move());
    EXPECT_EQ(completed(), "");
  }
  give_the_lanes();
  for (int i = 0; i < 20 && !said_to_move(); ++i) cycle_with(parking(true), robot);
  EXPECT_TRUE(said_to_move());
}

// ... and with a map that has no lane at the goal it stays where it is: nothing to pull in beside, and that is the end of this task
TEST_F(TestPullIn, WithoutALaneAtTheGoalItStaysWhereItIs)
{
  arrive();
  lanes_elsewhere();
  const auto robot = pose_at(stop_x, lane_y, 0.0);
  const auto order = parking(true);
  for (int i = 0; i < 10 && completed().empty(); ++i) {
    cycle_with(order, robot);
    EXPECT_FALSE(said_to_move());
  }
  EXPECT_EQ(completed(), order.activating_scenarios.at(1));
  cycle_with(order, robot);
  EXPECT_TRUE(said_a_plan());
  EXPECT_FALSE(said_to_move());
}

// What the selector orders is about the route before, or about one the planner has not got yet: it stops, and says so in every cycle
// (silence for 1 s is an emergency stop); it plans nothing and completes nothing
TEST_F(TestPullIn, AnOrderAboutAnotherRouteIsNone)
{
  arrive();
  const auto before = parking(true);
  new_route();
  const auto robot = pose_at(stop_x, lane_y, 0.0);
  for (int i = 0; i < 5; ++i) {
    cycle_with(before, robot);
    EXPECT_TRUE(said_a_plan());
    EXPECT_FALSE(said_to_move());
    EXPECT_EQ(completed(), "");
  }
  for (int i = 0; i < 20 && !said_to_move(); ++i) cycle_with(parking(true), robot);
  EXPECT_TRUE(said_to_move());

  // the other way round: the selector has a new route already. The way it drives is not that one's; the stop is where it stands, of now
  auto next = parking(true);
  next.activating_scenarios.back().back() = 'x';
  const auto on_its_way = pose_at(stop_x + 1.0, lane_y, 0.0);
  cycle_with(next, on_its_way);
  EXPECT_TRUE(said_a_plan());
  EXPECT_FALSE(said_to_move());
  EXPECT_LT(age_of_the_plan(), 0.5);
  EXPECT_LT(autoware_utils::calc_distance2d(first_point(), on_its_way), 0.1);
}

// Somebody drove it away by hand in the middle of the look for a place, minutes ago, and it comes back on the same route: all places are
// asked again, and it looks as long as ever before it gives up (nothing is free here)
TEST_F(TestPullIn, ComesBackAndLooksFromTheFirstPlaceOn)
{
  fill_beside(0.0, 39.9);
  arrive();
  in_the_middle_of_a_look();
  autoware_internal_planning_msgs::msg::Scenario driving;
  driving.current_scenario = autoware_internal_planning_msgs::msg::Scenario::LANEDRIVING;
  const auto robot = pose_at(stop_x, lane_y, 0.0);
  cycle_with(driving, robot);
  size_t before = 0;
  bool whole = false;  // one look at all places is through
  for (int i = 0; i < 60 && !whole; ++i) {
    cycle_with(parking(true), robot);
    EXPECT_EQ(completed(), "") << "it stays in the lane after " << i + 1 << " cycles";
    whole = i > 0 && asked() < before;
    before = asked();
  }
  EXPECT_TRUE(whole);
}

// The map comes again while it pulls in on a trip that began in the spot at home: the rules of the way out do not come back
TEST_F(TestPullIn, TheMapAgainIsNoWayOut)
{
  set_map();
  new_route_from_home();
  stands(pose_at(stop_x, lane_y, 0.0));
  cycle_in_parking(true);
  ASSERT_FALSE(on_the_way_out());
  the_map_again();
  EXPECT_FALSE(on_the_way_out());
  EXPECT_TRUE(pulls_in());
}

// It names the task it has completed, in every cycle, and only that one
TEST_F(TestPullIn, SaysWhichTaskIsCompleted)
{
  arrive();
  const auto order = parking(true);
  const auto in_its_place = pose_at(stop_x, lane_y - 2.0, 0.0);
  for (int i = 0; i < 10 && completed().empty(); ++i) cycle_with(order, in_its_place);
  EXPECT_EQ(completed(), autoware::freespace_planner::parking_task::ordered(order));
  cycle_with(order, in_its_place);
  EXPECT_EQ(completed(), autoware::freespace_planner::parking_task::ordered(order));
  new_route();
  cycle_with(order, in_its_place);
  EXPECT_EQ(completed(), "");
}

// a selector that names no task (Autoware's own, the one for tests): worked on in the first cycle, as ever
TEST_F(TestPullIn, AParkingWithoutANameIsWorkedOn)
{
  arrive();
  auto order = parking(false);
  order.activating_scenarios.resize(1);
  cycle_with(order, pose_at(stop_x - 6.0, lane_y, 0.0));
  EXPECT_TRUE(said_to_move());
  EXPECT_FALSE(pulls_in());
}
