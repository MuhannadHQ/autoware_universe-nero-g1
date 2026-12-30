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

#include <dlfcn.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <vector>

using autoware::behavior_path_planner::lane_change::decision::LaneFrame;
using autoware::behavior_path_planner::lane_change::decision::locate_in_nearest;
using autoware::behavior_path_planner::lane_change::decision::locate_steadily;
using autoware::behavior_path_planner::lane_change::decision::ways_past;
using autoware::behavior_path_planner::lane_change::decision::Point;

/// Counts the roots. The module calls the function through its library's table, so this definition
/// comes first and hands on to the real one.
namespace asked
{
int roots = 0;  // NOLINT
}
extern "C" double hypot(double x, double y) noexcept
{
  ++asked::roots;
  static const auto real = reinterpret_cast<double (*)(double, double)>(  // NOLINT
    dlsym(RTLD_NEXT, "hypot"));
  return real(x, y);
}

TEST(LaneFrame, thePlaceIsTheOneOfThePlainSearchAndNeedsFewRoots)
{
  // 30 December, 21:17, waiting for a gap: 3.7 ms of every cycle went into this search, a root for
  // every piece of the line and an angle for every better one
  std::mt19937 random(7);
  std::uniform_real_distribution<double> turn(-0.12, 0.12);
  std::uniform_real_distribution<double> beside(-12.0, 12.0);
  for (int line = 0; line < 40; ++line) {
    std::vector<Point> points{{73400.0, 41300.0}};
    double heading = 0.3 * line;
    for (int i = 0; i < 400; ++i) {
      heading += line % 4 == 0 ? 0.0 : turn(random);
      points.push_back(
        {points.back().x + 0.5 * std::cos(heading), points.back().y + 0.5 * std::sin(heading)});
    }
    const LaneFrame frame(points, 100);
    // the plain search
    std::vector<double> stations{0.0};
    for (std::size_t i = 1; i < points.size(); ++i) {
      stations.push_back(
        stations.back() +
        std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y));
    }
    const double origin = stations[100];
    for (auto & s : stations) s -= origin;
    const std::size_t last = points.size() - 2;
    for (int k = 0; k < 60; ++k) {
      // some of them exactly on a point of the line: the two pieces there are equally near
      auto point = points[static_cast<std::size_t>(k * 6 + 3)];
      if (k % 3 != 0) {
        point.x += beside(random);
        point.y += beside(random);
      }
      double nearest = std::numeric_limits<double>::max();
      double station = 0.0, lateral = 0.0, angle = 0.0;
      for (std::size_t i = 0; i <= last; ++i) {
        const double length = stations[i + 1] - stations[i];
        const double ux = (points[i + 1].x - points[i].x) / length;
        const double uy = (points[i + 1].y - points[i].y) / length;
        const double dx = point.x - points[i].x;
        const double dy = point.y - points[i].y;
        double along = dx * ux + dy * uy;
        if (i > 0) along = std::max(along, 0.0);
        if (i < last) along = std::min(along, length);
        const double off_x = dx - along * ux;
        const double off_y = dy - along * uy;
        const double distance = std::hypot(off_x, off_y);
        if (distance >= nearest) continue;
        nearest = distance;
        station = stations[i] + along;
        lateral = std::copysign(distance, ux * off_y - uy * off_x);
        angle = std::atan2(uy, ux);
      }
      asked::roots = 0;
      const auto place = frame.locate(point);
      EXPECT_LE(asked::roots, 4) << "for one point and 400 pieces";
      EXPECT_EQ(place.station, station);
      EXPECT_EQ(place.lateral, lateral);
      EXPECT_EQ(place.heading, angle);
    }
  }
}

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

// The stay across the lanes on 22 December, 19:40 (run 1223-221926): a path moved sideways stepped
// back by 0.44 m where the change meets the lane at an angle.

namespace
{
/// a lane that bends by `kink` at 10 m, in one point
std::vector<LaneFrame> lane_with_kink(const double kink)
{
  return {LaneFrame({{0.0, 0.0}, {10.0, 0.0}, {10.0 + 20.0 * std::cos(kink), 20.0 * std::sin(kink)}})};
}

/// every point across the lane to `lateral`, as a stay across the lanes does it
std::vector<Point> moved_to(
  const double lateral, const std::vector<LaneFrame> & lane, std::vector<Point> points)
{
  for (auto & point : points) {
    const auto place = locate_steadily(lane, point);
    const double to_left = lateral - place->lateral;
    point.x -= std::sin(place->heading) * to_left;
    point.y += std::cos(place->heading) * to_left;
  }
  return points;
}

/// [m] the shortest step along the lane from one point to the next; negative: the path runs back
double shortest_step(const std::vector<Point> & points, const std::vector<LaneFrame> & lane)
{
  double shortest = 1e9;
  for (std::size_t i = 1; i < points.size(); ++i) {
    const auto heading = locate_steadily(lane, points.at(i - 1))->heading;
    const double dx = points.at(i).x - points.at(i - 1).x;
    const double dy = points.at(i).y - points.at(i - 1).y;
    shortest = std::min(shortest, dx * std::cos(heading) + dy * std::sin(heading));
  }
  return shortest;
}
}  // namespace

TEST(LaneFrame, itsDirectionTurnsSteadilyWhereTheLineHasAKink)
{
  const auto lane = lane_with_kink(0.25);
  double last = lane.front().heading_around(5.0);
  EXPECT_NEAR(last, 0.0, 1e-9);
  for (double station = 5.0; station < 15.0; station += 0.1) {
    const double heading = lane.front().heading_around(station);
    EXPECT_LT(std::abs(heading - last), 0.02) << station;
    last = heading;
  }
  EXPECT_NEAR(last, 0.25, 1e-9);
  // beyond its ends it goes on straight
  EXPECT_NEAR(lane.front().heading_around(-7.0), 0.0, 1e-9);
  EXPECT_NEAR(lane.front().heading_around(90.0), 0.25, 1e-9);
}

TEST(LaneFrame, whatIsMovedAcrossTheLaneKeepsItsOrder)
{
  // The change comes in at 0.25 rad and ends on the lane's centre at 8 m; from there it follows the
  // lane. Its points are 0.3 m apart.
  const auto straight = lane_with_kink(0.0);
  std::vector<Point> change;
  for (double x = 0.0; x < 8.0; x += 0.3) change.push_back({x, 0.25 * (8.0 - x)});
  for (double x = 8.1; x < 20.0; x += 0.3) change.push_back({x, 0.0});
  const auto moved = moved_to(1.7, straight, change);
  EXPECT_GT(shortest_step(moved, straight), 0.09);
  for (const auto & point : moved) {
    EXPECT_NEAR(locate_in_nearest(straight, point)->lateral, 1.7, 1e-9);
  }

  // on the inner side of a bend of the lane itself, as far out as a lane is wide
  for (const double kink : {0.25, 0.4}) {
    const auto lane = lane_with_kink(kink);
    std::vector<Point> centre;
    for (double x = 5.0; x < 10.0; x += 0.3) centre.push_back({x, 0.0});
    for (double s = 0.1; s < 5.0; s += 0.3) {
      centre.push_back({10.0 + s * std::cos(kink), s * std::sin(kink)});
    }
    EXPECT_GT(shortest_step(moved_to(3.5, lane, centre), lane), 0.0) << kink;
  }
}
