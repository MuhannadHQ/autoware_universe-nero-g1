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

#include "autoware/shape_estimation/outline_without_own_vehicle.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace
{
using autoware::shape_estimation::ClusterPoints;
using autoware::shape_estimation::fit_without_own_vehicle;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

ClusterPoints points(const PointCloud & not_own, const PointCloud & own)
{
  ClusterPoints p;
  p.all = not_own;
  p.all += own;
  p.not_own = not_own;
  return p;
}

// with how many points the fit was asked, one after the other
std::vector<size_t> asked(
  const ClusterPoints & p, const std::function<bool(const PointCloud &)> & fit)
{
  std::vector<size_t> sizes;
  fit_without_own_vehicle(p, [&](const PointCloud & c) {
    sizes.push_back(c.size());
    return fit(c);
  });
  return sizes;
}
const auto yes = [](const PointCloud &) { return true; };

PointCloud own(const int n)
{
  PointCloud c;
  for (int i = 0; i < n; ++i) c.emplace_back(-0.6F, -0.3F, 0.4F + 0.05F * i);
  return c;
}
}  // namespace

// Ten points, six of them the vehicle's own: the outline is made of the other four.
TEST(FitWithoutOwnVehicle, OwnPointsAreLeftOut)
{
  PointCloud real;
  for (const float y : {0.0F, 0.2F})
    for (const float x : {-1.2F, -1.4F}) real.emplace_back(x, y, 0.5F);
  EXPECT_EQ(asked(points(real, own(6)), yes), std::vector<size_t>{4});
}

TEST(FitWithoutOwnVehicle, WithoutOwnPointsItIsAskedOnceWithAll)
{
  PointCloud real;
  for (int i = 0; i < 10; ++i) real.emplace_back(-1.2F, 0.1F * i, 0.5F);
  EXPECT_EQ(asked(points(real, {}), yes), std::vector<size_t>{10});
}

TEST(FitWithoutOwnVehicle, TwoPointsOrOneLineMakeNoOutline)
{
  PointCloud two;
  two.emplace_back(-1.2F, 0.0F, 0.5F);
  two.emplace_back(-1.4F, 0.3F, 0.5F);
  EXPECT_EQ(asked(points(two, own(8)), yes), std::vector<size_t>{10});
  PointCloud line;
  for (int i = 0; i < 5; ++i) line.emplace_back(-1.2F - 0.1F * i, 0.2F * i, 0.5F);
  EXPECT_EQ(asked(points(line, own(5)), yes), std::vector<size_t>{10});
  PointCloud one_place;
  for (int i = 0; i < 5; ++i) one_place.emplace_back(-1.2F, 0.2F, 0.1F * i);
  EXPECT_EQ(asked(points(one_place, own(5)), yes), std::vector<size_t>{10});
  line.emplace_back(-1.2F, 0.1F, 0.5F);
  EXPECT_EQ(asked(points(line, own(5)), yes), std::vector<size_t>{6});
}

// The fit says no without the own points: it is made again with all, and that answer counts, a no
// as well.
TEST(FitWithoutOwnVehicle, AFitThatSaysNoIsMadeAgainWithAll)
{
  PointCloud real;
  for (const float y : {0.0F, 0.2F})
    for (const float x : {-1.2F, -1.4F}) real.emplace_back(x, y, 0.5F);
  const auto p = points(real, own(6));
  const auto large = [](const PointCloud & c) { return c.size() > 5; };
  EXPECT_EQ(asked(p, large), (std::vector<size_t>{4, 10}));
  EXPECT_TRUE(fit_without_own_vehicle(p, large));
  EXPECT_FALSE(fit_without_own_vehicle(p, [](const PointCloud &) { return false; }));
}

// THE KNOWN LIMIT, written down and not wished for (p56/own/RESULT-own-dots.md): somebody in
// mid-stride whose front leg lies wholly on the door handle's beams. The outline is the rear leg,
// 0.8 m behind; the thing keeps all its points.
TEST(FitWithoutOwnVehicle, KnownLimitAFrontLegTakenForTheDoorHandle)
{
  PointCloud rear;
  for (int i = 0; i < 8; ++i)
    rear.emplace_back(-4.86F - 0.03F * i, -0.87F + 0.05F * (i % 3), 0.4F + 0.05F * i);
  PointCloud front;
  for (int i = 0; i < 5; ++i) front.emplace_back(-4.04F - 0.1F * i, -0.31F, 0.45F + 0.07F * i);
  const auto p = points(rear, front);
  EXPECT_EQ(asked(p, yes), std::vector<size_t>{8});
  EXPECT_EQ(p.all.size(), 13U);
}
