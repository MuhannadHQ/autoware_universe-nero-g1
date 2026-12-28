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

// Pulling in at a customer: a route that ends on a lane inside a parking lot. In a program of its
// own: the switches are read once per process (see CMakeLists.txt).

#include "../place_along_lane/lane_fixture.hpp"
#include "autoware/freespace_planner/pull_in.hpp"

#include <memory>
#include <string>
#include <vector>

using autoware::freespace_planner::pull_in::offsets;
using autoware::freespace_planner::pull_in::somebody_waits;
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

TEST(PullInOffsets, TwoMetresAndNearestToTheStopFirst)
{
  const auto all = offsets();
  EXPECT_NEAR(all.front().along, 0.0, 1e-9);
  EXPECT_NEAR(all.front().right, 2.0, 1e-9);
  bool closer = false;
  for (const auto & o : all) {
    if (o.right < 2.0 - 1e-6) closer = true;
    if (closer) {
      EXPECT_LT(o.right, 2.0 - 1e-6);  // none at 2 m after one that is closer to the lane
    }
    EXPECT_GT(o.right, 1.2 - 1e-6);
    EXPECT_LE(std::abs(o.along), 5.0 + 1e-6);
  }
  EXPECT_TRUE(closer);
}

TEST(PullInSomebodyWaits, WhoCounts)
{
  autoware::freespace_planning_algorithms::VehicleShape robot(1.6, 0.82, 0.85, 0.35, 0.35);
  const auto place = pose_at(0.0, 0.0, 0.0);  // the robot's line 2 m to its left
  const auto waits = [&](const PredictedObject & o, const bool drove) {
    return somebody_waits(o, drove, place, 2.0, robot);
  };
  constexpr auto person = ObjectClassification::PEDESTRIAN;
  constexpr auto car = ObjectClassification::CAR;
  EXPECT_TRUE(waits(object_at(person, 0.5, -1.5, 0.0), false));  // beside it, away from the lane
  EXPECT_FALSE(waits(object_at(person, 0.5, -1.5, 0.0, 1.2), false));  // walks past
  EXPECT_FALSE(waits(object_at(person, 0.5, 1.5, 0.0), false));        // on the lane's side
  EXPECT_FALSE(
    waits(object_at(person, 2.6, -1.5, 0.0), false));  // more than half a metre ahead of it
  EXPECT_TRUE(
    waits(object_at(car, 0.5, 7.0, -M_PI_2), true));  // across the street, drove a moment ago
  EXPECT_FALSE(waits(object_at(car, 0.5, 7.0, -M_PI_2), false));      // parked there
  EXPECT_FALSE(waits(object_at(car, 0.5, 7.0, -M_PI_2, 2.0), true));  // drives
  EXPECT_FALSE(
    waits(object_at(car, -2.0, 2.0, 0.0), true));  // stopped behind the robot in its lane
}

TEST_F(TestPullIn, TwoMetresToTheRightAtTheStop)
{
  arrive();
  ASSERT_TRUE(pulls_in());
  plan_as_the_car_does();
  EXPECT_FALSE(stays());
  EXPECT_NEAR(right(), 2.0, 0.02);
  EXPECT_NEAR(along(), 0.0, 0.02);
  EXPECT_EQ(gear_changes(), 1u);
}

TEST_F(TestPullIn, CloserToTheLaneOnlyWhereThereIsNoMoreRoom)
{
  for (double x = 0.0; x < 39.9; x += resolution)
    occupy(x, lane_y - 2.1);  // a wall: 1.4 m of room for the robot's middle
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(right(), 1.4, 0.02);
}

TEST_F(TestPullIn, NotInFrontOfSomebodyWhoWaits)
{
  put(object_at(ObjectClassification::PEDESTRIAN, stop_x + 0.4, lane_y - 4.0, 0.0), false);
  arrive();
  ASSERT_TRUE(look(100.0));
  EXPECT_NEAR(right(), 2.0, 0.02);
  EXPECT_GE(std::abs(along()), 1.5);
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

TEST_F(TestPullIn, WhatWasInTheWayHasGone)
{
  fill_beside(0.0, 39.9);
  arrive();
  EXPECT_FALSE(look(100.0));
  std::fill(grid_.data.begin(), grid_.data.end(), 0);
  EXPECT_TRUE(look(102.0));
  EXPECT_NEAR(right(), 2.0, 0.02);
}

// standing past the place, the reverse not begun: something stands in the place
TEST_F(TestPullIn, AnotherPlaceOnceAndNeverBack)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  const double first = along();
  stand_at(pose_at(stop_x + 6.4, lane_y, 0.0));
  occupy(stop_x + 0.5, lane_y - 2.0);
  EXPECT_FALSE(look(111.0, 110.0));  // blocked for a second: the same place or none
  EXPECT_FALSE(look(113.0, 110.0));
  ASSERT_TRUE(look(114.1, 110.0));
  EXPECT_TRUE(changed());
  EXPECT_GT(std::abs(along() - first), 0.4);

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
  EXPECT_NEAR(right(), 2.0, 0.02);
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

TEST_F(TestPullIn, InItsPlaceItIsDone)
{
  arrive();
  ASSERT_TRUE(look(100.0));
  stand_at(pose_at(stop_x + 0.4, lane_y - 1.95, 0.05));  // stopped a little short
  look(130.0);
  EXPECT_TRUE(stays());
}

// the same route sent again while it stands in its place
TEST_F(TestPullIn, BesideTheLaneAlreadyItStays)
{
  arrive(pose_at(stop_x + 3.0, lane_y - 1.9, 0.05));
  ASSERT_TRUE(pulls_in());
  look(100.0);
  EXPECT_TRUE(stays());
}

TEST_F(TestPullIn, OnlyAtTheEndOfARouteOnALaneInsideAParkingLot)
{
  arrive(pose_at(stop_x - 7.0, lane_y, 0.0));
  EXPECT_FALSE(pulls_in());  // not there yet
  arrive();
  EXPECT_TRUE(pulls_in());

  set_map(false, false, false);  // no parking lot
  arrive();
  EXPECT_FALSE(pulls_in());

  set_map(false, false, true);
  register_spot_at_the_stop();
  arrive();
  EXPECT_FALSE(pulls_in());  // home: a registered spot
}
