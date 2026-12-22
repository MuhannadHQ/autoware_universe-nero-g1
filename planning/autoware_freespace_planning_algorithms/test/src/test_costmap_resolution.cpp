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

// The parking path is checked on the costmap's own cells and searched on cells of the size the
// expansion distance needs. So a fine costmap (0.1 m, how far an obstacle beside the path really
// is) costs the search nothing, and what stands beside the path gets the same answer in every
// cycle.

#include "autoware/freespace_planning_algorithms/astar_search.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <utility>
#include <vector>

namespace fpa = autoware::freespace_planning_algorithms;
using geometry_msgs::msg::Pose;
using nav_msgs::msg::OccupancyGrid;
using Points = std::vector<std::pair<double, double>>;

namespace
{
constexpr double side = 40.0;            // length of the costmap [m]
constexpr double vehicle_length = 1.91;  // the car with its margin of 0.2 m on every side
constexpr double vehicle_width = 1.18;
constexpr double base2back = 0.6;

std::unique_ptr<fpa::AstarSearch> make_planner(const double time_limit_ms)
{
  const fpa::VehicleShape shape(vehicle_length, vehicle_width, 0.9, 0.5, base2back);
  const fpa::PlannerCommonParam common{time_limit_ms, 120, 0.5, 0.7, 2.0, 0.5,
                                       1.0,           6.0, 0.8, 3,   100};
  const fpa::AstarParam astar{"forward", false, true, true, 0.5, 3.0, 2.0, 0.5, 1.0, 5.0};
  return std::make_unique<fpa::AstarSearch>(
    common, shape, astar, std::make_shared<rclcpp::Clock>(RCL_ROS_TIME));
}

// what costmap_generator does with the obstacle points: a cell with a point in it is occupied; the
// planner node then hands the grid on with its origin moved by half a cell, because the library
// rounds to the nearest index
OccupancyGrid make_costmap(const double resolution, const Points & points)
{
  OccupancyGrid grid;
  grid.info.resolution = static_cast<float>(resolution);
  grid.info.width = grid.info.height = static_cast<uint32_t>(std::lround(side / resolution));
  grid.info.origin.position.x = grid.info.origin.position.y = 0.5 * resolution;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(grid.info.width * grid.info.height, 0);
  for (const auto & [x, y] : points) {
    const int i = static_cast<int>(std::floor(x / resolution));
    const int j = static_cast<int>(std::floor(y / resolution));
    if (
      i < 0 || j < 0 || i >= static_cast<int>(grid.info.width) ||
      j >= static_cast<int>(grid.info.height))
      continue;
    grid.data[j * grid.info.width + i] = 100;
  }
  return grid;
}

Pose make_pose(const double x, const double y, const double yaw)
{
  Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.z = std::sin(yaw / 2.0);
  pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}

void add_line(Points & points, double x0, double y0, double x1, double y1)
{
  const int n = static_cast<int>(std::hypot(x1 - x0, y1 - y0) / 0.02) + 1;
  for (int i = 0; i <= n; ++i) points.emplace_back(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n);
}

// two parked cars with a gap of 3.5 m between them, and a wall across the street
Points parking_row()
{
  Points points;
  for (const double x : {14.0, 19.5}) {
    add_line(points, x, 24.0, x + 2.0, 24.0);
    add_line(points, x, 28.5, x + 2.0, 28.5);
    add_line(points, x, 24.0, x, 28.5);
    add_line(points, x + 2.0, 24.0, x + 2.0, 28.5);
  }
  add_line(points, 5.0, 15.0, 35.0, 15.0);
  return points;
}

struct Plan
{
  bool found = false;
  double ms = std::numeric_limits<double>::infinity();
  double length = 0.0;
};

Plan plan_into_the_gap(const double resolution)
{
  auto planner = make_planner(20000.0);
  planner->setMap(make_costmap(resolution, parking_row()));
  Plan best;
  for (int i = 0; i < 3; ++i) {
    const auto begin = std::chrono::steady_clock::now();
    try {
      best.found = planner->makePlan(make_pose(24.0, 20.5, 0.0), make_pose(17.75, 27.0, -M_PI_2));
    } catch (const std::logic_error &) {
      best.found = false;
    }
    const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - begin;
    best.ms = std::min(best.ms, ms.count());
  }
  if (best.found) best.length = planner->getWaypoints().compute_length();
  return best;
}
}  // namespace

TEST(CostmapResolution, AFineCostmapCostsTheSearchNothing)
{
  const auto coarse = plan_into_the_gap(0.3);
  const auto fine = plan_into_the_gap(0.1);
  std::cout << "0.3 m: " << coarse.ms << " ms, " << coarse.length << " m; 0.1 m: " << fine.ms
            << " ms, " << fine.length << " m" << std::endl;
  ASSERT_TRUE(coarse.found);
  ASSERT_TRUE(fine.found);
  EXPECT_LT(fine.ms, 3.0 * coarse.ms);
  EXPECT_LT(fine.length, 1.3 * coarse.length);
}

TEST(CostmapResolution, TheDistanceToObstaclesIsExact)
{
  std::mt19937 random(3);
  std::uniform_real_distribution<double> anywhere(0.0, side);
  for (const double resolution : {0.3, 0.1}) {
    for (const int n_points : {0, 1, 5, 200}) {
      Points points;
      for (int i = 0; i < n_points; ++i) points.emplace_back(anywhere(random), anywhere(random));
      auto planner = make_planner(500.0);
      const auto grid = make_costmap(resolution, points);
      planner->setMap(grid);
      for (int k = 0; k < 300; ++k) {
        const int i = static_cast<int>(random() % grid.info.width);
        const int j = static_cast<int>(random() % grid.info.height);
        double expected = std::numeric_limits<double>::infinity();
        for (size_t id = 0; id < grid.data.size(); ++id) {
          if (grid.data[id] < 100) continue;
          const double di = static_cast<double>(id % grid.info.width) - i;
          const double dj = static_cast<double>(id / grid.info.width) - j;
          expected = std::min(expected, std::hypot(di, dj) * resolution);
        }
        const double x = grid.info.origin.position.x + i * resolution;
        const double y = grid.info.origin.position.y + j * resolution;
        const double distance = planner->getDistanceToObstacle(make_pose(x, y, 0.0));
        if (std::isinf(expected)) {
          ASSERT_TRUE(std::isinf(distance)) << "no obstacle in the costmap";
        } else {
          ASSERT_NEAR(distance, expected, 1e-4)
            << "cell " << i << " " << j << ", resolution " << resolution;
        }
      }
    }
  }
}

// A straight path beside a wall. The pose the points are placed with moves by 2 cm from cycle to
// cycle, and the street may lie anywhere and in any direction on the grid. With room to spare the
// path is never blocked, too close it always is.
TEST(CostmapResolution, AWallBesideThePathIsJudgedTheSameInEveryCycle)
{
  std::mt19937 random(7);
  std::uniform_real_distribution<double> shift(0.0, 0.3), turn(-M_PI, M_PI);
  std::normal_distribution<double> noise(0.0, 0.02);
  const auto blocked_share = [&](const double room) {
    int blocked = 0;
    const int n = 200;
    for (int i = 0; i < n; ++i) {
      const double yaw = turn(random), c = std::cos(yaw), s = std::sin(yaw);
      const double x0 = 20.0 + shift(random), y0 = 20.0 + shift(random),
                   d = 0.5 * vehicle_width + room + noise(random);
      Points wall;
      add_line(
        wall, x0 - 6.0 * c - d * s, y0 - 6.0 * s + d * c, x0 + 6.0 * c - d * s,
        y0 + 6.0 * s + d * c);
      auto planner = make_planner(500.0);
      planner->setMap(make_costmap(0.1, wall));
      geometry_msgs::msg::PoseArray path;
      for (double u = -2.0; u <= 2.0; u += 0.1)
        path.poses.push_back(make_pose(x0 + u * c, y0 + u * s, yaw));
      blocked += planner->hasObstacleOnTrajectory(path);
    }
    return static_cast<double>(blocked) / n;
  };
  EXPECT_EQ(blocked_share(0.25), 0.0);
  EXPECT_EQ(blocked_share(-0.05), 1.0);
}
