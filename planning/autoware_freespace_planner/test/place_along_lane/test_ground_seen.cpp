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

#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/time.hpp>

#include <gtest/gtest.h>

#include <algorithm>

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

  // the vehicle drives, a position every 20 ms
  void drive_to(const double x, const double y, const double yaw, const double speed)
  {
    now_ += 0.02;
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = rclcpp::Time(static_cast<int64_t>(now_ * 1e9));
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
    odom.twist.twist.linear.x = speed;
    seen_.vehicle_at(odom);
  }
  void add()
  {
    ground_.header.stamp = rclcpp::Time(static_cast<int64_t>(now_ * 1e9));
    seen_.add(ground_);
  }

  double now_{1000.0};  // [s]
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

TEST_F(GroundSeenTest, itsWindowMovesWithTheMap)
{
  add();
  ground_.info.origin.position.x += 3.0;
  std::fill(ground_.data.begin(), ground_.data.end(), 100);
  for (int j = 0; j < 100; ++j) {  // seen are the 3 m that are new
    std::fill_n(ground_.data.begin() + j * 100 + 70, 30, 0);
  }
  add();
  pose_.position.x = 6.0;
  EXPECT_TRUE(seen_.under({pose_}, vehicle_));
  pose_.position.x = 0.0;  // from before
  EXPECT_TRUE(seen_.under({pose_}, vehicle_));
  pose_.position.x = -4.0;  // left behind
  EXPECT_FALSE(seen_.under({pose_}, vehicle_));
  ground_.info.origin.position.x -= 3.0;
  std::fill(ground_.data.begin(), ground_.data.end(), 100);
  add();
  EXPECT_FALSE(seen_.under({pose_}, vehicle_));
}

TEST_F(GroundSeenTest, nothingIsKnownAfterThePositionHasJumped)
{
  const auto known = [this] { return seen_.under({pose_}, vehicle_); };
  pose_.position.x = 2.0;
  drive_to(0.0, 0.0, 0.0, 1.0);
  add();
  for (int i = 1; i <= 50; ++i) drive_to(0.02 * i, 0.0, 0.0, 1.0);
  EXPECT_TRUE(known());  // it drives
  drive_to(1.08, 0.0, 0.0, 1.0);
  EXPECT_TRUE(known());  // as uneven as positions are
  now_ += 2.0;           // none came meanwhile
  drive_to(3.0, 0.0, 0.0, 1.0);
  EXPECT_TRUE(known());

  drive_to(3.0, 0.5, 0.0, 1.0);
  EXPECT_FALSE(known());
  now_ += 0.5;  // the map still says what it saw before the jump
  add();
  EXPECT_FALSE(known());
  now_ += 0.2;
  add();
  EXPECT_TRUE(known());

  drive_to(3.0, 0.5, 0.1, 0.0);  // it turns on the spot
  EXPECT_FALSE(known());
}

// the parking map comes near a stop only: on the street there is none that would move the window
TEST_F(GroundSeenTest, nothingIsKnownAfterItHasLeftThePlace)
{
  const auto there_and_back = [this](const double x) {
    for (double at = 0.0; at < x; at += 0.02) drive_to(at, 0.0, 0.0, 1.0);
    for (double at = x; at > 0.0; at -= 0.02) drive_to(at, 0.0, 0.0, -1.0);
  };
  drive_to(0.0, 0.0, 0.0, 0.0);
  add();
  there_and_back(4.9);
  EXPECT_TRUE(seen_.under({pose_}, vehicle_));
  there_and_back(5.2);
  EXPECT_FALSE(seen_.under({pose_}, vehicle_));
}
}  // namespace autoware::freespace_planner
