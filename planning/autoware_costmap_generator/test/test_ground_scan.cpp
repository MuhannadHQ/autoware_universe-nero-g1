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

#include "autoware/costmap_generator/utils/ground_scan.hpp"
#include "made_up_ground.hpp"

#include <gtest/gtest.h>

#include <queue>
#include <random>
#include <vector>

namespace autoware::costmap_generator
{
using test::crop_box;
using test::index;
using test::kerb;
using test::maximum_height;
using test::nothing;
using test::street;
using test::window;

class GroundScanTest : public ::testing::Test
{
protected:
  int holes()
  {
    int n = 0;
    for (int k = 0; k < window.size(); ++k) n += scan_.hole(k) ? 1 : 0;
    return n;
  }

  // over touching cells (all eight round a cell) that are seen and have no step
  bool way(const int from, const int to)
  {
    std::vector<uint8_t> free(window.size());
    for (int k = 0; k < window.size(); ++k) free[k] = scan_.seen(k) ? 1 : 0;
    for (const auto & s : scan_.steps()) free[s.cell] = 0;
    std::queue<int> todo;
    if (free[from] != 0) todo.push(from);
    while (!todo.empty()) {
      const int k = todo.front();
      todo.pop();
      if (k == to) return true;
      for (int di = -1; di <= 1; ++di) {
        for (int dj = -1; dj <= 1; ++dj) {
          const int i = k / window.nj + di;
          const int j = k % window.nj + dj;
          if (!window.holds(i, j) || free[window.index(i, j)] == 0) continue;
          free[window.index(i, j)] = 0;
          todo.push(window.index(i, j));
        }
      }
    }
    return false;
  }

  GroundScan scan_{crop_box, maximum_height};
};

TEST_F(GroundScanTest, aLevelStreetIsSeenAsFarAsItReaches)
{
  scan_.measure(street([](double, double y) { return y < -3.0 ? nothing : 0.0F; }), window);
  EXPECT_TRUE(scan_.steps().empty());
  EXPECT_EQ(holes(), 0);
  for (double y = -1.15; y > -3.1; y -= 0.1) EXPECT_TRUE(scan_.seen(index(window, 0.55, y))) << y;
  // half a patch and 0.2 m past the last return, no further
  EXPECT_FALSE(scan_.seen(index(window, 0.55, -3.45)));
}

TEST_F(GroundScanTest, aKerbOf12CmIsAStepAtItsEdgeFromBothSides)
{
  for (const double step : {0.12, 0.14, 0.25, -0.12, -0.25}) {
    // up or down as the vehicle sees it
    scan_.measure(street(kerb(-3.0, step)), window);
    std::vector<uint8_t> closed(window.ni);
    for (const auto & s : scan_.steps()) {
      const int j = s.cell % window.nj;
      EXPECT_GE(j, index(window, -5.95, -3.15)) << step;
      EXPECT_LE(j, index(window, -5.95, -2.85)) << step;
      closed[s.cell / window.nj] = 1;
    }
    for (int i = index(window, -1.75, -5.95) / window.nj;
         i < index(window, 2.65, -5.95) / window.nj; ++i) {
      EXPECT_EQ(closed[i], 1) << step << " at " << i;
    }
    EXPECT_FALSE(way(index(window, 0.55, -1.55), index(window, 0.55, -4.55))) << step;
  }
}

TEST_F(GroundScanTest, theStreetFallingOrRisingTowardAKerbIsNoStep)
{
  for (const double slope : {-0.05, 0.05}) {
    const auto on_slope = [&](const double step) {
      return street([=](const double x, const double y) {
        return kerb(-3.0, step)(x, y) + static_cast<float>(slope * -y);
      });
    };
    scan_.measure(on_slope(0.12), window);
    EXPECT_FALSE(way(index(window, 0.55, -1.55), index(window, 0.55, -4.55))) << slope;
    scan_.measure(on_slope(0.07), window);
    EXPECT_TRUE(scan_.steps().empty()) << slope;
    EXPECT_EQ(holes(), 0) << slope;
  }
}

TEST_F(GroundScanTest, lowKerbRampCrownAndGutterAreFree)
{
  const std::vector<std::function<float(double, double)>> free = {
    kerb(-3.0, 0.08), kerb(-3.0, 0.08, 0.15),
    // a ramp of 15 % where the street falls 5 % toward it
    [](double, double y) {
      return static_cast<float>(y > -3.0 ? 0.05 * y : -0.15 - 0.15 * (y + 3.0));
    },
    [](double, double y) { return static_cast<float>(-0.056 * std::abs(y + 3.0)); },
    [](double, double y) { return std::abs(y + 3.0) < 0.15 ? -0.05F : 0.0F; }};
  for (size_t n = 0; n < free.size(); ++n) {
    scan_.measure(street(free[n]), window);
    EXPECT_TRUE(scan_.steps().empty()) << n;
    EXPECT_EQ(holes(), 0) << n;
    EXPECT_TRUE(way(index(window, 0.55, -1.55), index(window, 0.55, -4.55))) << n;
  }
}

TEST_F(GroundScanTest, theEdgeNoBeamHasMetIsNotKnown)
{
  scan_.measure(street(kerb(-3.0, 0.12, 0.15)), window);
  EXPECT_TRUE(scan_.hole(index(window, 0.55, -3.05)) || scan_.hole(index(window, 0.55, -2.95)));
  EXPECT_FALSE(way(index(window, 0.55, -1.55), index(window, 0.55, -4.55)));
  // its sides: one patch in the street, one on the pavement
  for (int k = 0; k < window.size(); ++k) {
    if (!scan_.hole(k)) continue;
    const auto [a, b, height] = scan_.sides(k);
    EXPECT_GE(height, GroundScan::min_step);
    ASSERT_NE(scan_.patch(a), nullptr);
    ASSERT_NE(scan_.patch(b), nullptr);
    EXPECT_GT(std::abs(scan_.patch(a)->height - scan_.patch(b)->height), 0.1F);
  }
}

TEST_F(GroundScanTest, noWayLeadsOverAKerbWhateverTheRingsLookLike)
{
  std::mt19937 random(5);
  std::uniform_real_distribution<double> metres(0.0, 0.25);
  std::uniform_int_distribution<int> one_in(0, 4);
  for (int n = 0; n < 200; ++n) {
    // pieces of 0.3 m along the edge, each seen up to another distance from it, some not at all
    std::vector<std::pair<double, double>> hidden;
    for (int i = 0; i < 20; ++i) {
      hidden.emplace_back(
        one_in(random) == 0 ? 0.6 : metres(random), one_in(random) == 0 ? 0.6 : metres(random));
    }
    scan_.measure(
      street([&](const double x, const double y) {
        const auto & h = hidden[static_cast<int>((x + 2.0) / 0.3)];
        if (y > -3.0 ? y + 3.0 < h.first : -3.0 - y < h.second) return nothing;
        return y > -3.0 ? 0.0F : 0.12F;
      }),
      window);
    EXPECT_TRUE(scan_.seen(index(window, 0.55, -1.55)));
    EXPECT_FALSE(way(index(window, 0.55, -1.55), index(window, 0.55, -4.55))) << n;
  }
}

TEST_F(GroundScanTest, someStrayReturnsAreNoStepButAThingIs)
{
  auto scan = street([](double, double) { return 0.0F; });
  const auto empty = scan;
  for (const float z : {0.2F, 0.3F}) scan.returns.push_back({0.55F, -2.55F, z});
  scan_.measure(scan, window);
  EXPECT_TRUE(scan_.steps().empty());

  // a leg: 10 cm wide, 0.6 m high
  scan = empty;
  for (int n = 0; n < 60; ++n) {
    scan.returns.push_back({0.51F + 0.02F * (n % 5), -2.51F, 0.05F + 0.01F * n});
  }
  scan_.measure(scan, window);
  ASSERT_FALSE(scan_.steps().empty());
  for (const auto & s : scan_.steps()) EXPECT_EQ(s.cell, index(window, 0.55, -2.55));

  // what the vehicle passes under
  scan = empty;
  for (int n = 0; n < 60; ++n) scan.returns.push_back({0.55F, -2.55F, 1.4F + 0.01F * n});
  scan_.measure(scan, window);
  EXPECT_TRUE(scan_.steps().empty());
}

TEST_F(GroundScanTest, rowsTooFarApartForAPlaneShareTheOneBesideThem)
{
  // measured without a gap down to -3 m, from there on only a row of 0.15 m at -3.4 m
  const auto rows = [](const float row) {
    return street([=](double, const double y) {
      if (y > -3.0) return 0.0F;
      return std::abs(y + 3.4) < 0.08 ? row : nothing;
    });
  };
  const int at_row = index(window, 0.55, -3.45);
  scan_.measure(rows(0.02F), window);
  ASSERT_NE(scan_.patch(at_row), nullptr);
  EXPECT_FALSE(scan_.patch(at_row)->plane);
  EXPECT_TRUE(scan_.patch(at_row)->ground);
  EXPECT_TRUE(scan_.seen(at_row));
  scan_.measure(rows(0.15F), window);  // it lies on no plane beside it
  ASSERT_NE(scan_.patch(at_row), nullptr);
  EXPECT_FALSE(scan_.patch(at_row)->ground);
  EXPECT_FALSE(scan_.seen(at_row));
}

TEST_F(GroundScanTest, cellsTheCropBoxCutsAreNotMeasured)
{
  LidarScan scan;
  for (int i = 0; i < 200; ++i) {
    for (int j = 0; j < 100; ++j) scan.returns.push_back({-2.0F + 0.03F * i, 0.03F * j, 0.0F});
  }
  scan.x = 0.04;  // the vehicle stands across the cells
  scan.yaw = 0.3;
  scan_.measure(scan, window);
  const double c = std::cos(scan.yaw);
  const double s = std::sin(scan.yaw);
  const auto patch = [&](const double x, const double y) {
    return scan_.patch(index(window, scan.x + c * x - s * y, scan.y + s * x + c * y));
  };
  EXPECT_EQ(patch(0.6, 0.3), nullptr);
  EXPECT_EQ(patch(1.4, 0.4), nullptr);
  EXPECT_NE(patch(0.6, 0.9), nullptr);
  EXPECT_NE(patch(2.0, 0.3), nullptr);
}
}  // namespace autoware::costmap_generator
