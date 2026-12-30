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

// The outline of a thing is drawn without the points that the vehicle itself returns (field
// "return_type" = 255, set by the lidar's own step and handed on only while the vehicle parks). The
// thing, its points and its class stay as they are.

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "shape_estimation_node.hpp"

#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>

#include <boost/geometry.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <functional>
#include <memory>
#include <string>

namespace
{
using autoware::shape_estimation::ShapeEstimationNode;
using autoware_perception_msgs::msg::ObjectClassification;
using tier4_perception_msgs::msg::DetectedObjectsWithFeature;
using tier4_perception_msgs::msg::DetectedObjectWithFeature;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

// the mark that the lidar's own step writes (autoware_pointcloud_preprocessor, own_vehicle.hpp) and
// the thinning hands on: field "return_type", 255 = a part of the vehicle itself, in the byte
// behind x, y, z
void markOwnVehicle(
  sensor_msgs::msg::PointCloud2 & cloud, const std::function<bool(const pcl::PointXYZ &)> & own)
{
  pcl::PointCloud<pcl::PointXYZ> points;
  pcl::fromROSMsg(cloud, points);
  sensor_msgs::msg::PointField field;
  field.name = "return_type";
  field.offset = 12;
  field.datatype = sensor_msgs::msg::PointField::UINT8;
  field.count = 1;
  cloud.fields.push_back(field);
  for (size_t i = 0; i < points.size(); ++i) {
    cloud.data[i * cloud.point_step + field.offset] = own(points[i]) ? 255 : 0;
  }
}

// a wall behind the vehicle, 1.2 m from the origin, seen from the front: 0.8 m wide, two heights
void addWall(PointCloud & cloud)
{
  for (const float z : {0.4F, 0.7F}) {
    for (int i = 0; i <= 8; ++i) cloud.emplace_back(-1.2F - 0.02F * (i % 2), -0.4F + 0.1F * i, z);
  }
}

// what the vehicle's own door handle returns: weak points in free air, 0.55 m nearer than the wall
void addOwn(PointCloud & cloud)
{
  for (const float z : {0.5F, 0.6F, 0.7F}) cloud.emplace_back(-0.65F, -0.3F, z);
}
bool isOwn(const pcl::PointXYZ & p)
{
  return p.x > -0.9F && p.x < -0.3F;
}

DetectedObjectWithFeature thing(
  const uint8_t label, const PointCloud & cloud,
  const std::function<bool(const pcl::PointXYZ &)> & own = {})
{
  DetectedObjectWithFeature object;
  object.object.classification.resize(1);
  object.object.classification.front().label = label;
  object.object.classification.front().probability = 1.0F;
  object.object.kinematics.pose_with_covariance.pose.orientation.w = 1.0;
  pcl::toROSMsg(cloud, object.feature.cluster);
  if (own) markOwnVehicle(object.feature.cluster, own);
  return object;
}

// what the node makes of one thing, with the car's settings
DetectedObjectsWithFeature shaped(const DetectedObjectWithFeature & object)
{
  autoware::test_utils::AutowareTestManager manager;
  const auto share = ament_index_cpp::get_package_share_directory("autoware_shape_estimation");
  rclcpp::NodeOptions options;
  options.arguments(
    {"--ros-args", "--params-file", share + "/config/shape_estimation.param.yaml", "-r",
     "input:=/own_vehicle/input", "-r", "objects:=/own_vehicle/output"});
  const auto node = std::make_shared<ShapeEstimationNode>(options);
  DetectedObjectsWithFeature output;
  manager.set_subscriber<DetectedObjectsWithFeature>(
    "/own_vehicle/output",
    [&](const DetectedObjectsWithFeature::ConstSharedPtr msg) { output = *msg; });
  DetectedObjectsWithFeature input;
  input.header.frame_id = "base_link";
  input.header.stamp = node->get_clock()->now();
  input.feature_objects.push_back(object);
  manager.test_pub_msg<DetectedObjectsWithFeature>(node, "/own_vehicle/input", input);
  return output;
}

double distanceToOutline(const DetectedObjectsWithFeature & objects, const double x, const double y)
{
  auto polygon = autoware_utils::to_polygon2d(objects.feature_objects.front().object);
  boost::geometry::correct(polygon);
  return boost::geometry::distance(autoware_utils::Point2d(x, y), polygon);
}
}  // namespace

TEST(OutlineWithoutOwnVehicle, AMarkedPointIsNotInTheOutline)
{
  PointCloud cloud;
  addWall(cloud);
  addOwn(cloud);
  const auto output = shaped(thing(ObjectClassification::UNKNOWN, cloud, isOwn));

  ASSERT_EQ(output.feature_objects.size(), 1U);
  EXPECT_GT(distanceToOutline(output, -0.65, -0.3), 0.5);
  EXPECT_LT(distanceToOutline(output, -1.2, 0.4), 0.05);
  EXPECT_LT(distanceToOutline(output, -1.2, -0.4), 0.05);
  // the thing itself keeps every point
  EXPECT_EQ(output.feature_objects.front().feature.cluster.width, cloud.size());
}

TEST(OutlineWithoutOwnVehicle, WithoutTheMarkEveryPointCounts)
{
  PointCloud cloud;
  addWall(cloud);
  addOwn(cloud);
  const auto output = shaped(thing(ObjectClassification::UNKNOWN, cloud));

  ASSERT_EQ(output.feature_objects.size(), 1U);
  EXPECT_LT(distanceToOutline(output, -0.65, -0.3), 0.05);
}

// Two points make no outline, nor do points on one line: the thing keeps its whole one, and a stop
// stays a stop.
TEST(OutlineWithoutOwnVehicle, WhatIsLeftMakesNoOutline)
{
  for (const int left : {2, 5}) {
    PointCloud cloud;
    for (int i = 0; i < left; ++i) cloud.emplace_back(-1.2F, 0.1F * i, 0.5F);
    addOwn(cloud);
    cloud.emplace_back(-0.70F, -0.25F, 0.5F);
    const auto output = shaped(thing(ObjectClassification::UNKNOWN, cloud, isOwn));

    ASSERT_EQ(output.feature_objects.size(), 1U) << left;
    EXPECT_LT(distanceToOutline(output, -0.65, -0.3), 0.05) << left;
    EXPECT_LT(distanceToOutline(output, -1.2, 0.0), 0.05) << left;
  }
}

// A car whose unmarked points alone are too few for a car (narrower than the least width on both
// sides): the fit says no, and is made again with all points. It stays a car of the size it has
// today.
TEST(OutlineWithoutOwnVehicle, AFitThatFailsIsMadeAgainWithAllPoints)
{
  PointCloud cloud;
  for (int i = 0; i < 4; ++i) {
    cloud.emplace_back(-3.0F + 0.1F * i, 0.0F, 0.6F);
    cloud.emplace_back(-3.0F, 0.1F * i, 0.6F);
  }
  for (int i = 0; i <= 16; ++i) cloud.emplace_back(-3.0F, 0.4F + 0.1F * i, 0.6F);
  for (int i = 1; i <= 30; ++i) cloud.emplace_back(-3.0F - 0.1F * i, 0.0F, 0.6F);
  const auto own = [](const pcl::PointXYZ & p) { return p.y > 0.35F || p.x < -3.05F; };
  const auto today = shaped(thing(ObjectClassification::CAR, cloud));
  ASSERT_EQ(today.feature_objects.size(), 1U);
  ASSERT_EQ(
    today.feature_objects.front().object.classification.front().label, ObjectClassification::CAR);

  const auto output = shaped(thing(ObjectClassification::CAR, cloud, own));

  ASSERT_EQ(output.feature_objects.size(), 1U);
  EXPECT_EQ(output.feature_objects.front().object, today.feature_objects.front().object);
}
