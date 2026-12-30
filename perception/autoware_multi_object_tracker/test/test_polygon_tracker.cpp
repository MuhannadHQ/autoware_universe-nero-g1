// Copyright 2026 TIER IV, Inc.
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

#include "autoware/multi_object_tracker/tracker/trackers/polygon_tracker.hpp"
#include "autoware/multi_object_tracker/types.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>
#include <tf2/LinearMath/Quaternion.h>

#include <utility>
#include <vector>

namespace
{
namespace mot = autoware::multi_object_tracker;

// An outline seen once is read as it was measured: place, height and heading
TEST(PolygonTrackerPlace, FirstOutlineIsReadWhereItWasMeasured)
{
  const rclcpp::Time time(1000000000LL, RCL_ROS_TIME);
  mot::types::DynamicObject object;
  object.time = time;
  object.classification = {{mot::classes::Label::UNKNOWN, 1.0F}};
  object.shape.type = autoware_perception_msgs::msg::Shape::POLYGON;
  const std::vector<std::pair<double, double>> corners{
    {2.0, 0.2}, {-2.0, 0.2}, {-2.0, -0.2}, {2.0, -0.2}};
  for (const auto & [x, y] : corners) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    object.shape.footprint.points.push_back(point);
  }
  object.pose.position.x = 12.0;
  object.pose.position.y = -7.0;
  object.pose.position.z = 1.5;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, 1.0);
  object.pose.orientation.z = q.z();
  object.pose.orientation.w = q.w();
  const mot::PolygonTracker tracker(time, object, mot::PolygonTrackerConfig{});

  mot::types::DynamicObject read;
  constexpr bool to_publish = true;
  ASSERT_TRUE(tracker.getTrackedObject(time, read, to_publish));
  EXPECT_NEAR(read.pose.position.x, 12.0, 1e-6);
  EXPECT_NEAR(read.pose.position.y, -7.0, 1e-6);
  EXPECT_NEAR(read.pose.position.z, 1.5, 1e-6);
  EXPECT_NEAR(read.pose.orientation.z, q.z(), 1e-6);
  EXPECT_NEAR(read.pose.orientation.w, q.w(), 1e-6);
}
}  // namespace
