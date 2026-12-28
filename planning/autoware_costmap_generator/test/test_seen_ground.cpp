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

#include "autoware/costmap_generator/utils/seen_ground.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace autoware::costmap_generator
{
class SeenGroundTest : public ::testing::Test
{
protected:
  SeenGroundTest()
  {
    grid_.setGeometry(grid_map::Length(10.0, 10.0), 0.1, grid_map::Position(3700.05, 73735.05));
  }

  static pcl::PointCloud<pcl::PointXYZ> cloud(const std::vector<pcl::PointXYZ> & points)
  {
    pcl::PointCloud<pcl::PointXYZ> c;
    for (const auto & p : points) c.push_back(p);
    return c;
  }

  // the answer for the cell that holds this place
  bool seen(const double x, const double y, const double now)
  {
    grid_map::Index i;
    if (!grid_.getIndex(grid_map::Position(x, y), i)) return false;
    return ground_.unseen(grid_, now)(i.x(), i.y()) == 0.0F;
  }

  grid_map::GridMap grid_;
  SeenGround ground_{0.2, 0.6};
  static constexpr float x_ = 3700.0F + 1.04F;
  static constexpr float y_ = 73735.0F + 1.04F;
  static constexpr double t_ = 1.8e9;  // [s] a time as the vehicle has it
};

TEST_F(SeenGroundTest, nothingIsSeenWithoutAReturn)
{
  EXPECT_EQ(ground_.unseen(grid_, t_).minCoeff(), 1.0F);
  ground_.add(cloud({}), t_, 2.5, grid_);
  EXPECT_EQ(ground_.unseen(grid_, t_).minCoeff(), 1.0F);
}

TEST_F(SeenGroundTest, seenWithinTheRadiusOfAReturnAndNoFurther)
{
  grid_.setPosition(grid_map::Position(0.0, 0.0));
  ground_.add(cloud({{1.05F, 1.05F, 0.0F}}), t_, 2.5, grid_);
  EXPECT_TRUE(seen(1.05, 1.05, t_));
  for (const double d : {-0.2, 0.2}) {
    EXPECT_TRUE(seen(1.05 + d, 1.05, t_));
    EXPECT_TRUE(seen(1.05, 1.05 + d, t_));
  }
  for (const double d : {-0.3, 0.3}) {
    EXPECT_FALSE(seen(1.05 + d, 1.05, t_));
    EXPECT_FALSE(seen(1.05, 1.05 + d, t_));
  }
}

TEST_F(SeenGroundTest, forgottenAfterTheTime)
{
  ground_.add(cloud({{x_, y_, 0.0F}}), t_, 2.5, grid_);
  EXPECT_TRUE(seen(x_, y_, t_ + 0.55));
  EXPECT_FALSE(seen(x_, y_, t_ + 0.65));
  EXPECT_FALSE(seen(x_, y_, t_ - 0.65));  // the clock was set back
}

TEST_F(SeenGroundTest, aReturnFromAboveTheVehicleIsNotTheGround)
{
  ground_.add(cloud({{x_, y_, 3.0F}}), t_, 2.5, grid_);
  EXPECT_FALSE(seen(x_, y_, t_));
}

TEST_F(SeenGroundTest, theSamePlaceStaysSeenWhenTheGridMoves)
{
  ground_.add(cloud({{x_, y_, 0.0F}}), t_, 2.5, grid_);
  const auto before = (1.0F - ground_.unseen(grid_, t_).array()).sum();
  grid_.setPosition(grid_.getPosition() + grid_map::Position(1.3, -0.7));
  EXPECT_TRUE(seen(x_, y_, t_ + 0.1));
  EXPECT_EQ((1.0F - ground_.unseen(grid_, t_ + 0.1).array()).sum(), before);
  // what the grid left behind is not remembered
  grid_.setPosition(grid_.getPosition() + grid_map::Position(20.0, 0.0));
  EXPECT_EQ(ground_.unseen(grid_, t_ + 0.2).minCoeff(), 1.0F);
  grid_.setPosition(grid_.getPosition() - grid_map::Position(20.0, 0.0));
  EXPECT_EQ(ground_.unseen(grid_, t_ + 0.3).minCoeff(), 1.0F);
}

TEST_F(SeenGroundTest, returnsOutsideTheGridAreLeftOut)
{
  ground_.add(cloud({{0.0F, 0.0F, 0.0F}, {x_ + 40.0F, y_, 0.0F}}), t_, 2.5, grid_);
  EXPECT_EQ(ground_.unseen(grid_, t_).minCoeff(), 1.0F);
}
}  // namespace autoware::costmap_generator
