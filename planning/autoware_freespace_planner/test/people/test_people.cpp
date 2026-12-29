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

#include "autoware/freespace_planner/people.hpp"

#include <autoware_utils/geometry/geometry.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

// Places and people as in the vehicle's frame at the stop: x ahead, y to the left [m]. The recorded
// ones have the number of their trip.
using autoware::freespace_planner::people::find;
using autoware::freespace_planner::people::gap;
using autoware::freespace_planner::people::is_person;
using autoware::freespace_planner::people::Person;
using autoware::freespace_planner::people::slow_down;
using autoware::freespace_planner::people::stands_before;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_perception_msgs::msg::Shape;
using autoware_planning_msgs::msg::TrajectoryPoint;
using geometry_msgs::msg::Pose;

namespace
{
const autoware::freespace_planning_algorithms::VehicleShape vehicle(1.6, 0.82, 0.85, 0.7, 0.35);

Pose at(const double x, const double y, const double yaw = 0.0)
{
  Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  return p;
}

PredictedObject object(
  const uint8_t label, const Pose & pose, const double length, const double width,
  const double speed = 0.0, const float probability = 1.0)
{
  PredictedObject o;
  ObjectClassification c;
  c.label = label;
  c.probability = probability;
  o.classification.push_back(c);
  o.kinematics.initial_pose_with_covariance.pose = pose;
  o.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
  o.shape.type = Shape::BOUNDING_BOX;
  o.shape.dimensions.x = length;
  o.shape.dimensions.y = width;
  o.shape.dimensions.z = 1.7;
  return o;
}

std::vector<Person> person(
  const double x, const double y, const double yaw = 0.0, const double speed = 0.0)
{
  PredictedObjects l;
  l.objects.push_back(object(ObjectClassification::PEDESTRIAN, at(x, y, yaw), 0.6, 0.6, speed));
  return find(l);
}

// in reverse from x = 5 to 0, 1.0 m/s
std::vector<TrajectoryPoint> back_in(const double right)
{
  std::vector<TrajectoryPoint> way;
  for (int i = 50; i >= 0; --i) {
    TrajectoryPoint p;
    p.pose = at(0.1 * i, -right);
    p.longitudinal_velocity_mps = i == 0 ? 0.0 : -1.0;
    way.push_back(p);
  }
  return way;
}
}  // namespace

TEST(People, whoIsOne)
{
  EXPECT_TRUE(is_person(object(ObjectClassification::PEDESTRIAN, at(0, 0), 0.6, 0.6)));
  EXPECT_TRUE(is_person(object(ObjectClassification::BICYCLE, at(0, 0), 2.0, 0.9)));
  EXPECT_TRUE(is_person(object(ObjectClassification::MOTORCYCLE, at(0, 0), 2.0, 0.9)));
  EXPECT_FALSE(is_person(object(ObjectClassification::CAR, at(0, 0), 4.4, 1.9)));
  EXPECT_FALSE(is_person(object(ObjectClassification::UNKNOWN, at(0, 0), 0.6, 0.6)));
  EXPECT_FALSE(is_person(PredictedObject{}));
}

TEST(People, aParkedCarCalledPedestrianIsNone)  // T-2069
{
  EXPECT_FALSE(
    is_person(object(ObjectClassification::PEDESTRIAN, at(-2.1, -5.5), 3.62, 1.70, 0.0, 0.50)));
}

TEST(People, theMostLikelyClassCounts)
{
  auto o = object(ObjectClassification::CAR, at(0, 0), 0.8, 0.8, 0.0, 0.4);
  ObjectClassification c;
  c.label = ObjectClassification::PEDESTRIAN;
  c.probability = 0.6;
  o.classification.push_back(c);
  EXPECT_TRUE(is_person(o));
}

TEST(People, anOutlineWithoutPointsIsWhereTheyAre)
{
  PredictedObjects l;
  l.objects.push_back(object(ObjectClassification::PEDESTRIAN, at(2.0, 0.0), 0.0, 0.0));
  l.objects.back().shape.type = Shape::POLYGON;
  EXPECT_NEAR(gap(at(0, 0), find(l), vehicle), 0.75, 1e-6);
}

TEST(People, theGapIsBodyToBody)
{
  EXPECT_TRUE(std::isinf(gap(at(0, 0), {}, vehicle)));
  EXPECT_NEAR(gap(at(0, 0), person(2.0, 0.0), vehicle), 0.45, 1e-6);           // before the front
  EXPECT_NEAR(gap(at(0, 0), person(-1.0, 0.0), vehicle), 0.35, 1e-6);          // behind the rear
  EXPECT_NEAR(gap(at(0, 0), person(1.85, 1.11), vehicle), 0.5, 1e-6);          // off a corner
  EXPECT_NEAR(gap(at(0, 0, M_PI_2), person(0.0, 2.0), vehicle), 0.45, 1e-6);   // turned
  EXPECT_NEAR(gap(at(0, 0), person(0.5, 0.0), vehicle), 0.0, 1e-6);
  auto two = person(0.5, -3.0);
  two.push_back(person(0.5, 2.0).front());
  EXPECT_NEAR(gap(at(0, 0), two, vehicle), 1.29, 1e-6);  // the nearest
}

TEST(People, somebodyFarToTheRightTakesNothing)  // T-2079: 22.9 m, and it closed 126 places
{
  const auto far = person(1.6, -22.9);
  for (const double right : {1.0, 3.0, 5.0}) {
    EXPECT_GT(gap(at(0.0, -right), far, vehicle), 17.0);
    EXPECT_FALSE(stands_before(far.front(), at(0.0, -right), right, vehicle));
  }
}

TEST(People, neverBetweenACustomerAndTheHouse)  // T-2119_house: the place was 4.2 m to the right
{
  const auto customer = person(0.5, -3.0).front();
  EXPECT_TRUE(stands_before(customer, at(0.0, -4.2), 4.2, vehicle));
  EXPECT_TRUE(stands_before(customer, at(0.0, -5.0), 5.0, vehicle));
  EXPECT_FALSE(stands_before(customer, at(0.0, -1.2), 1.2, vehicle));   // on the lane's side
  EXPECT_FALSE(stands_before(customer, at(3.0, -4.2), 4.2, vehicle));   // further along the lane
  EXPECT_FALSE(stands_before(customer, at(-3.0, -4.2), 4.2, vehicle));
  // in the lane itself: still between the lane and the house
  EXPECT_TRUE(stands_before(person(0.5, 0.0).front(), at(0.0, -4.2), 4.2, vehicle));
  // on the other side of the street
  EXPECT_FALSE(stands_before(person(0.5, 3.0).front(), at(0.0, -4.2), 4.2, vehicle));
  // walks past
  EXPECT_FALSE(stands_before(person(0.5, -3.0, 0.0, 1.2).front(), at(0.0, -4.2), 4.2, vehicle));
}

TEST(People, theSideCountsAlongTheLaneNotAlongTheMap)
{
  // the same as above, the street turned by 120 degrees and moved
  const double h = 2.0 * M_PI / 3.0;
  const auto turned = [&](const double x, const double y) {
    return at(
      70.0 + std::cos(h) * x - std::sin(h) * y, 40.0 + std::sin(h) * x + std::cos(h) * y, h);
  };
  PredictedObjects l;
  l.objects.push_back(object(ObjectClassification::PEDESTRIAN, turned(0.5, -3.0), 0.6, 0.6));
  EXPECT_TRUE(stands_before(find(l).front(), turned(0.0, -4.2), 4.2, vehicle));
  EXPECT_FALSE(stands_before(find(l).front(), turned(0.0, -1.2), 1.2, vehicle));
}

TEST(People, itGoesSlowlyWhereItLeavesLessThanTheAim)
{
  const auto customer = person(0.5, -3.0);
  auto far = back_in(1.2);  // 1.09 m beside them
  EXPECT_EQ(slow_down(far, customer, vehicle), 0u);
  EXPECT_FLOAT_EQ(far.at(45).longitudinal_velocity_mps, -1.0);

  auto near = back_in(1.6);  // 0.69 m beside them
  EXPECT_GT(slow_down(near, customer, vehicle), 0u);
  EXPECT_FLOAT_EQ(near.at(0).longitudinal_velocity_mps, -1.0);    // 3.85 m before them
  EXPECT_FLOAT_EQ(near.at(45).longitudinal_velocity_mps, -0.5);   // beside them
  EXPECT_FLOAT_EQ(near.at(50).longitudinal_velocity_mps, 0.0);    // the end stays the end

  for (auto & p : near) p.longitudinal_velocity_mps = 0.3;
  slow_down(near, customer, vehicle);
  EXPECT_FLOAT_EQ(near.at(45).longitudinal_velocity_mps, 0.3);  // never faster than it was
}

TEST(People, itDoesNotGoSlowlyForAParkedCarCalledPedestrian)  // T-2069
{
  PredictedObjects l;
  l.objects.push_back(
    object(ObjectClassification::PEDESTRIAN, at(0.5, -3.0), 3.62, 1.70, 0.0, 0.50));
  auto way = back_in(1.6);
  EXPECT_EQ(slow_down(way, find(l), vehicle), 0u);
}
