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

// The clusters of a tracked thing are joined and its shape is fitted anew: without the points that
// the vehicle itself returns (field "return_type" = 255, handed on only while the vehicle parks). A
// tracked thing that is found today is found with them.

#include "detection_by_tracker_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace
{
using autoware::detection_by_tracker::DetectionByTracker;
using autoware_perception_msgs::msg::DetectedObjects;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::Shape;
using autoware_perception_msgs::msg::TrackedObject;
using autoware_perception_msgs::msg::TrackedObjects;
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

constexpr double length = 4.4;
constexpr double width = 1.8;
constexpr double front = -1.2;  // the car behind us: its front, 1.2 m behind the origin

template <class ObjectT>
void setCar(ObjectT & object)
{
  object.classification.resize(1);
  object.classification.front().label = ObjectClassification::CAR;
  object.classification.front().probability = 1.0F;
  auto & pose = object.kinematics.pose_with_covariance.pose;
  pose.position.x = front - 0.5 * length;
  pose.orientation.w = 1.0;
  object.shape.type = Shape::BOUNDING_BOX;
  object.shape.dimensions.x = length;
  object.shape.dimensions.y = width;
  object.shape.dimensions.z = 1.5;
}

void addFrontAndSide(PointCloud & cloud)
{
  for (int i = 0; i <= 18; ++i) cloud.emplace_back(front, -0.9F + 0.1F * i, 0.6F);
  for (int i = 1; i <= 43; ++i) cloud.emplace_back(front - 0.1F * i, 0.9F, 0.6F);
}

class OutlineWithoutOwnVehicle : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // what the node makes of a tracked car and one cluster on it
  std::optional<DetectedObjects> found(
    const PointCloud & cloud, const std::function<bool(const pcl::PointXYZ &)> & own = {})
  {
    const auto share =
      ament_index_cpp::get_package_share_directory("autoware_detection_by_tracker");
    rclcpp::NodeOptions options;
    options.arguments(
      {"--ros-args", "--params-file", share + "/config/detection_by_tracker.param.yaml"});
    const auto node = std::make_shared<DetectionByTracker>(options);
    const auto other = std::make_shared<rclcpp::Node>("test_outline_without_own_vehicle");
    tf2_ros::StaticTransformBroadcaster broadcaster(other);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "base_link";
    transform.transform.rotation.w = 1.0;
    broadcaster.sendTransform(transform);
    std::optional<DetectedObjects> output;
    const auto subscription = other->create_subscription<DetectedObjects>(
      "/detection_by_tracker/output", 1,
      [&](const DetectedObjects::ConstSharedPtr msg) { output = *msg; });
    const auto tracked_pub =
      other->create_publisher<TrackedObjects>("/detection_by_tracker/input/tracked_objects", 1);
    const auto clusters_pub = other->create_publisher<DetectedObjectsWithFeature>(
      "/detection_by_tracker/input/initial_objects", 1);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(other);
    const auto spin = [&](const std::function<bool()> & done) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (!done() && std::chrono::steady_clock::now() < end) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    };
    spin([&] {
      return tracked_pub->get_subscription_count() && clusters_pub->get_subscription_count() &&
             subscription->get_publisher_count();
    });

    TrackedObjects tracked;
    tracked.header.frame_id = "base_link";
    tracked.header.stamp = node->now();
    TrackedObject car;
    setCar(car);
    tracked.objects.push_back(car);
    DetectedObjectsWithFeature clusters;
    clusters.header = tracked.header;
    DetectedObjectWithFeature cluster;
    setCar(cluster.object);
    pcl::toROSMsg(cloud, cluster.feature.cluster);
    cluster.feature.cluster.header = clusters.header;
    if (own) markOwnVehicle(cluster.feature.cluster, own);
    clusters.feature_objects.push_back(cluster);
    tracked_pub->publish(tracked);
    spin([&, end = std::chrono::steady_clock::now() + std::chrono::milliseconds(200)] {
      return std::chrono::steady_clock::now() > end;
    });
    clusters_pub->publish(clusters);
    spin([&] { return output.has_value(); });
    return output;
  }

  static double frontOf(const DetectedObjects & objects)
  {
    const auto & object = objects.objects.front();
    return object.kinematics.pose_with_covariance.pose.position.x + 0.5 * object.shape.dimensions.x;
  }
};
}  // namespace

// The door handle's points hang 0.55 m before the front of the car behind us, on its line of sight.
TEST_F(OutlineWithoutOwnVehicle, AMarkedPointMakesTheCarNoLonger)
{
  PointCloud cloud;
  addFrontAndSide(cloud);
  const auto bare = found(cloud);
  ASSERT_TRUE(bare && bare->objects.size() == 1U);
  ASSERT_NEAR(frontOf(*bare), front, 0.1);
  for (const float z : {0.5F, 0.6F, 0.7F}) cloud.emplace_back(front + 0.55F, 0.3F, z);
  const auto longer = found(cloud);
  ASSERT_TRUE(longer && longer->objects.size() == 1U);
  ASSERT_GT(frontOf(*longer), front + 0.4);

  const auto output =
    found(cloud, [](const pcl::PointXYZ & p) { return p.x > static_cast<float>(front) + 0.3F; });

  ASSERT_TRUE(output && output->objects.size() == 1U);
  EXPECT_NEAR(frontOf(*output), front, 0.1);
}

// The unmarked points alone are too few for a car: the fit says no and is made again with all
// points, so that the tracked car is still found.
TEST_F(OutlineWithoutOwnVehicle, ATrackedCarIsStillFoundWhenTheFitFailsWithoutTheMarkedPoints)
{
  PointCloud cloud;
  addFrontAndSide(cloud);
  const auto today = found(cloud);
  ASSERT_TRUE(today && today->objects.size() == 1U);

  const auto output =
    found(cloud, [](const pcl::PointXYZ & p) { return p.y < 0.6F || p.x < front - 0.35F; });

  ASSERT_TRUE(output.has_value());
  ASSERT_EQ(output->objects.size(), 1U);
  EXPECT_EQ(output->objects.front().shape, today->objects.front().shape);
}
