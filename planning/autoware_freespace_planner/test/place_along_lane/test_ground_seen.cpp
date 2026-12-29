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

#include "autoware/freespace_planner/ground_seen.hpp"

#include <gtest/gtest.h>

namespace autoware::freespace_planner
{
class GroundSeenTest : public ::testing::Test
{
protected:
  GroundSeenTest()
  {
    vehicle_.length = 1.6;
    vehicle_.width = 0.82;
    vehicle_.base2back = 0.35;
    ground_.info.resolution = 0.1F;
    ground_.info.width = ground_.info.height = 100;
    ground_.info.origin.position.x = ground_.info.origin.position.y = -5.0;
    ground_.data.assign(100 * 100, 0);
    pose_.orientation.w = 1.0;
  }

  // all cells from 0.5 to 0.7 m ahead of the pose
  void ahead(const int8_t value)
  {
    for (int j = 0; j < 100; ++j) ground_.data[j * 100 + 55] = ground_.data[j * 100 + 56] = value;
  }

  freespace_planning_algorithms::VehicleShape vehicle_;
  nav_msgs::msg::OccupancyGrid ground_;
  geometry_msgs::msg::Pose pose_;
  GroundSeen seen_;
};

TEST_F(GroundSeenTest, whatWasSeenOnceStaysSeen)
{
  EXPECT_FALSE(seen_.under({pose_}, vehicle_));
  seen_.add(ground_);
  EXPECT_TRUE(seen_.under({pose_}, vehicle_));
  ahead(100);  // not seen at the moment: the vehicle stands beside it by now
  seen_.add(ground_);
  EXPECT_TRUE(seen_.under({pose_}, vehicle_));
}

TEST_F(GroundSeenTest, whatLiesBetweenTwoGroundsIsTakenBack)
{
  seen_.add(ground_);
  ahead(-1);
  seen_.add(ground_);
  EXPECT_FALSE(seen_.under({pose_}, vehicle_));
  ahead(100);  // and it is not seen by saying nothing about it
  seen_.add(ground_);
  EXPECT_FALSE(seen_.under({pose_}, vehicle_));
  ahead(0);
  seen_.add(ground_);
  EXPECT_TRUE(seen_.under({pose_}, vehicle_));
}
}  // namespace autoware::freespace_planner
