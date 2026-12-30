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

#include "autoware/freespace_planner/room.hpp"

#include <autoware_utils/geometry/geometry.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

using autoware::freespace_planner::room::Body;
using autoware::freespace_planner::room::closed_cells;
using autoware::freespace_planner::room::speed_to_stand_within;
using autoware::freespace_planner::room::SpeedByRoom;
using autoware::freespace_planner::room::stopping_distance;
using autoware_planning_msgs::msg::TrajectoryPoint;
using geometry_msgs::msg::Pose;
using nav_msgs::msg::OccupancyGrid;

namespace
{
const autoware::freespace_planning_algorithms::VehicleShape vehicle(1.6, 0.82, 0.85, 0.7, 0.35);
constexpr int closed = 100;
constexpr double as_planned =
  SpeedByRoom::fastest_planned;  // [m/s] in reverse: the room alone counts

Pose at(const double x, const double y, const double yaw = 0.0)
{
  Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  return p;
}

// 20 m x 20 m, all free, its corner there and turned
OccupancyGrid map_from(const Pose & corner = at(-10.0, -10.0))
{
  OccupancyGrid m;
  m.info.resolution = 0.1;
  m.info.width = m.info.height = 200;
  m.info.origin = corner;
  m.data.assign(200 * 200, 0);
  return m;
}
void put(OccupancyGrid & m, const double x, const double y, const int8_t cost = closed)
{
  const auto p =
    autoware_utils::inverse_transform_point(autoware_utils::create_point(x, y, 0.0), m.info.origin);
  m.data.at(
    static_cast<size_t>(p.y / m.info.resolution) * m.info.width +
    static_cast<size_t>(p.x / m.info.resolution)) = cost;
}

// 5 m straight back along the x axis, 1.0 m/s
std::vector<TrajectoryPoint> back(const double from = 5.0)
{
  std::vector<TrajectoryPoint> way;
  for (int i = 0; i <= 50; ++i) {
    TrajectoryPoint p;
    p.pose = at(from - 0.1 * i, 0.0);
    p.longitudinal_velocity_mps = i < 50 ? -1.0 : 0.0;
    way.push_back(p);
  }
  return way;
}
}  // namespace

namespace
{
// one look at the way as planned, and its speeds after that
void slow_down(
  SpeedByRoom & speed, std::vector<TrajectoryPoint> & way, const SpeedByRoom::Piece & piece,
  const OccupancyGrid & map, const double now)
{
  speed.look(way, way.front().pose, piece, map, closed, vehicle, now);
  speed.limit(way);
}
}  // namespace

TEST(Room, FromTheBodyToTheMiddleOfACell)
{
  const Body body(at(0.0, 0.0), vehicle);
  const auto look = [&](const double x, const double y) { return body.look({x, y}); };
  EXPECT_NEAR(look(0.0, 0.71).first, 0.3, 1e-6);
  EXPECT_EQ(look(0.0, 0.71).second, Body::LEFT);
  EXPECT_NEAR(look(0.0, -0.71).first, 0.3, 1e-6);
  EXPECT_EQ(look(0.0, -0.71).second, Body::RIGHT);
  EXPECT_NEAR(look(1.55, 0.0).first, 0.3, 1e-6);
  EXPECT_EQ(look(1.55, 0.0).second, Body::FRONT);
  EXPECT_NEAR(look(-0.65, 0.0).first, 0.3, 1e-6);
  EXPECT_EQ(look(-0.65, 0.0).second, Body::REAR);
  EXPECT_NEAR(look(1.55, 0.81).first, 0.5, 1e-6);  // off a corner
  EXPECT_NEAR(look(0.4, 0.1).first, 0.0, 1e-6);    // under it
  EXPECT_NEAR(Body(at(2.0, 3.0, M_PI_2), vehicle).look({2.0, 4.55}).first, 0.3, 1e-6);
}

TEST(Room, TheClosedCellsOfATurnedMap)
{
  for (const double yaw : {0.0, 0.7, -2.5}) {
    const auto corner = autoware_utils::calc_offset_pose(at(3.0, 4.0, yaw), -10.0, -10.0, 0.0);
    auto map = map_from(corner);
    put(map, 3.5, 4.2);
    put(map, 2.5, 3.5, -1);  // nothing is known there
    put(map, 3.5, 3.5, 99);  // free
    put(map, 7.0, 8.0);      // too far
    const auto cells = closed_cells(map, closed, {at(3.0, 4.0).position}, 1.5);
    ASSERT_EQ(cells.size(), 2u) << yaw;
    for (const auto & c : cells) {
      EXPECT_LT(
        std::min(std::hypot(c[0] - 3.5, c[1] - 4.2), std::hypot(c[0] - 2.5, c[1] - 3.5)), 0.071)
        << yaw;
    }
  }
  EXPECT_TRUE(closed_cells(map_from(), closed, {}, 1.0).empty());
}

TEST(Room, TheWayToStand)
{
  EXPECT_NEAR(stopping_distance(1.0), 1.333, 1e-3);
  EXPECT_NEAR(stopping_distance(0.5), 0.458, 1e-3);
  for (double v = 0.0; v < 1.5; v += 0.1) {
    EXPECT_NEAR(speed_to_stand_within(stopping_distance(v)), v, 1e-9);
  }
  EXPECT_NEAR(speed_to_stand_within(0.0), 0.0, 1e-9);
}

// in reverse at most so fast, with all the room there is; a way ahead keeps its speeds. An end has
// no speed: neither the last point nor the first one says which way it goes
TEST(SpeedByRoom, NoFasterInReverseThanAllowed)
{
  for (const double sign : {1.0, -1.0}) {
    for (const bool stands_first : {false, true}) {
      auto way = back();
      for (auto & p : way) p.longitudinal_velocity_mps *= -sign;
      if (stands_first) way.front().longitudinal_velocity_mps = 0.0;
      SpeedByRoom speed(0.35);
      slow_down(speed, way, {1, 0}, map_from(), 100.0);
      for (size_t i = stands_first; i < 50; ++i) {
        EXPECT_FLOAT_EQ(way[i].longitudinal_velocity_mps, sign > 0.0 ? 1.0 : -0.35) << i;
      }
      EXPECT_EQ(way.back().longitudinal_velocity_mps, 0.0f);
    }
  }
}

TEST(SpeedByRoom, TheLowerOfTheTwoCounts)
{
  for (const double room : {0.1, 0.25, 0.35, 0.55, 1.05}) {
    auto map = map_from();
    for (double x = -9.95; x < 9.95; x += 0.1) put(map, x, -0.41 - room - 0.05);
    auto way = back();
    SpeedByRoom speed(0.35);
    slow_down(speed, way, {1, 0}, map, 100.0);
    for (size_t i = 0; i < 50; ++i) {
      EXPECT_NEAR(way[i].longitudinal_velocity_mps, -std::clamp(room, 0.28, 0.35), 0.051) << room;
      EXPECT_GE(way[i].longitudinal_velocity_mps, -0.3501f) << room;
    }
  }
}

TEST(SpeedByRoom, ALimitThatIsNone)
{
  for (const double wrong : {-0.35, 0.0, 0.27, 1.01, 3.6, std::nan("")}) {
    EXPECT_THROW(SpeedByRoom{wrong}, std::invalid_argument) << wrong;
  }
  EXPECT_NO_THROW(SpeedByRoom{SpeedByRoom::slowest});
  EXPECT_NO_THROW(SpeedByRoom{SpeedByRoom::fastest_planned});
}

// something behind its place: slow one stopping distance before it is near, not when it is near
TEST(SpeedByRoom, SlowBeforeItIsNear)
{
  auto map = map_from();
  put(map, -0.85, 0.05);  // 0.45 m behind the body at the end of the way
  for (const double fastest : {0.35, 0.7, 1.0}) {
    auto way = back();
    SpeedByRoom speed(fastest);
    slow_down(speed, way, {1, 0}, map, 100.0);
    EXPECT_NEAR(way.front().longitudinal_velocity_mps, -fastest, 1e-6);
    for (size_t i = 0; i < 50; ++i) {
      const double v = -way[i].longitudinal_velocity_mps;
      const double left = 0.1 * (50 - i);  // [m] to the end
      const double room =
        0.45 + std::max(0.0, left - stopping_distance(v));      // where it would stand
      EXPECT_LE(v, std::min(fastest, room + 0.1) + 1e-6) << i;  // (a point every 0.1 m)
      EXPECT_GE(v, std::min(fastest, 0.45) - 1e-3) << i;
    }
  }
}

TEST(SpeedByRoom, AsManyMetresASecondAsMetresOfRoom)
{
  for (const double room : {0.1, 0.25, 0.35, 0.55, 0.85, 1.05}) {
    auto map = map_from();
    for (double x = -9.95; x < 9.95; x += 0.1)
      put(map, x, -0.41 - room - 0.05);  // a wall along the way
    auto way = back();
    SpeedByRoom speed(as_planned);
    slow_down(speed, way, {1, 0}, map, 100.0);
    for (size_t i = 0; i < 50; ++i) {
      EXPECT_NEAR(way[i].longitudinal_velocity_mps, -std::clamp(room, 0.28, 1.0), 0.051) << room;
    }
    EXPECT_EQ(way.back().longitudinal_velocity_mps, 0.0f);  // the end stays the end
  }
}

// What it leaves or stands beside counts as long as it is beside it, and after a new way too:
// somebody who stood close when it began
TEST(SpeedByRoom, NothingIsForgivenBecauseItWasThereBefore)
{
  auto map = map_from();
  put(map, 5.45, 0.55);   // 0.1 m beside it where it begins
  put(map, 5.45, -0.71);  // 0.25 m on the other side
  SpeedByRoom speed(as_planned);
  double now = 100.0;
  for (const int64_t plan : {1, 2}) {
    for (const double from : {5.0, 4.8}) {
      auto way = back(from);
      slow_down(speed, way, {plan, 0}, map, now += 0.1);
      EXPECT_NEAR(way.front().longitudinal_velocity_mps, -0.28, 0.01);
      EXPECT_NEAR(way[30].longitudinal_velocity_mps, -1.0, 0.01);
    }
  }
}

// a wall 0.49 m beside the way, the vehicle 0.1 m nearer to it or further away: the controller
// takes it back onto its way
TEST(SpeedByRoom, BesideItsWayTheLesserRoomCounts)
{
  auto map = map_from();
  for (double x = -9.95; x < 9.95; x += 0.1) put(map, x, -0.95);
  for (const double left : {-0.1, 0.1}) {
    auto way = back();
    SpeedByRoom speed(as_planned);
    speed.look(way, at(4.0, left), {1, 0}, map, closed, vehicle, 100.0);
    speed.limit(way);
    for (const size_t i : {10, 12, 20}) {  // from where it is to 1 m ahead
      EXPECT_NEAR(way[i].longitudinal_velocity_mps, left < 0.0 ? -0.39 : -0.49, 0.02) << i;
    }
    EXPECT_NEAR(way[40].longitudinal_velocity_mps, -0.49, 0.02);  // back on its way by then
  }
}

// it stands 0.3 m before the first point of the way back, somebody close before its nose
TEST(SpeedByRoom, WhereItStandsBeforeItsWayBegins)
{
  auto map = map_from();
  put(map, 5.55, 0.65);  // 0.42 m from the body where it stands
  auto way = back(3.6);  // 0.69 m from the body at the first point
  SpeedByRoom speed(as_planned);
  speed.look(way, at(3.9, 0.0), {1, 0}, map, closed, vehicle, 100.0);
  speed.limit(way);
  EXPECT_LT(std::abs(way.front().longitudinal_velocity_mps), 0.45);
}

TEST(SpeedByRoom, NoWayNoSpeeds)
{
  std::vector<TrajectoryPoint> none;
  SpeedByRoom speed(as_planned);
  speed.look(none, at(0.0, 0.0), {1, 0}, map_from(), closed, vehicle, 100.0);
  speed.limit(none);
  EXPECT_TRUE(none.empty());
}

// the clock of a recording that begins again
TEST(SpeedByRoom, ATimeThatJumpsBackKeepsNothing)
{
  auto map = map_from();
  put(map, 2.0, 0.75);
  SpeedByRoom speed(as_planned);
  auto way = back();
  slow_down(speed, way, {1, 0}, map, 100.0);
  way = back();
  slow_down(speed, way, {1, 0}, map_from(), 50.0);
  EXPECT_NEAR(way[25].longitudinal_velocity_mps, -1.0, 1e-6);
}

TEST(SpeedByRoom, NeverFasterThanItWas)
{
  auto way = back();
  for (auto & p : way) p.longitudinal_velocity_mps *= 0.2;
  auto map = map_from();
  put(map, 2.0, 0.6);
  SpeedByRoom speed(as_planned);
  slow_down(speed, way, {1, 0}, map, 100.0);
  for (size_t i = 0; i < 50; ++i) EXPECT_FLOAT_EQ(way[i].longitudinal_velocity_mps, -0.2);
}

TEST(SpeedByRoom, TheLowestOfTheLastSecondOnThisPiece)
{
  auto with = map_from();
  put(with, 2.0, 0.75);
  const auto without = map_from();
  SpeedByRoom speed(as_planned);
  const auto slowest =
    [&speed](const OccupancyGrid & map, const SpeedByRoom::Piece & piece, const double now) {
      auto way = back();
      slow_down(speed, way, piece, map, now);
      double v = 1.0;
      for (size_t i = 0; i < 50; ++i)
        v = std::min(v, std::abs(static_cast<double>(way[i].longitudinal_velocity_mps)));
      return v;
    };
  EXPECT_NEAR(slowest(with, {1, 0}, 100.0), 0.29, 0.02);
  EXPECT_NEAR(slowest(without, {1, 0}, 100.1), 0.29, 0.02);
  EXPECT_NEAR(slowest(without, {1, 0}, 100.9), 0.29, 0.02);
  EXPECT_NEAR(slowest(without, {1, 0}, 101.1), 1.0, 1e-6);
  EXPECT_NEAR(slowest(with, {1, 0}, 101.2), 0.29, 0.02);
  EXPECT_NEAR(slowest(without, {1, 57}, 101.3), 1.0, 1e-6);  // another piece
}

// the last straight can be made longer on the way (neroFinishShort)
TEST(SpeedByRoom, APieceThatHasGrown)
{
  auto map = map_from();
  put(map, 2.0, 0.75);
  SpeedByRoom speed(as_planned);
  auto way = back();
  way.resize(35);
  slow_down(speed, way, {1, 0}, map, 100.0);
  way = back();
  slow_down(speed, way, {1, 0}, map_from(), 100.1);
  EXPECT_NEAR(way[25].longitudinal_velocity_mps, -0.29, 0.03);
  EXPECT_NEAR(way[45].longitudinal_velocity_mps, -1.0, 1e-6);
}
