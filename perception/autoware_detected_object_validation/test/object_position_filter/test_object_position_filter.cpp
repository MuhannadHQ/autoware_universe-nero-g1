// Copyright 2024 TIER IV, Inc.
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

#include "../../src/position_filter/position_filter.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

using autoware::detected_object_validation::position_filter::ObjectPositionFilterNode;
using autoware_perception_msgs::msg::DetectedObject;
using autoware_perception_msgs::msg::DetectedObjects;
using autoware_perception_msgs::msg::ObjectClassification;

std::shared_ptr<autoware::test_utils::AutowareTestManager> generateTestManager()
{
  auto test_manager = std::make_shared<autoware::test_utils::AutowareTestManager>();
  return test_manager;
}

std::shared_ptr<ObjectPositionFilterNode> generateNode()
{
  auto node_options = rclcpp::NodeOptions{};
  const auto detected_object_validation_dir =
    ament_index_cpp::get_package_share_directory("autoware_detected_object_validation");
  node_options.arguments(
    {"--ros-args", "--params-file",
     detected_object_validation_dir + "/config/object_position_filter.param.yaml"});
  return std::make_shared<ObjectPositionFilterNode>(node_options);
}

TEST(DetectedObjectValidationTest, testObjectPositionFilterEmptyObject)
{
  rclcpp::init(0, nullptr);
  const std::string input_topic = "/input/object";
  const std::string output_topic = "/output/object";
  auto test_manager = generateTestManager();
  auto test_target_node = generateNode();

  int counter = 0;
  auto callback = [&counter](const DetectedObjects::ConstSharedPtr msg) {
    (void)msg;
    ++counter;
  };
  test_manager->set_subscriber<DetectedObjects>(output_topic, callback);

  DetectedObjects msg;
  test_manager->test_pub_msg<DetectedObjects>(test_target_node, input_topic, msg);
  EXPECT_GE(counter, 1);
  rclcpp::shutdown();
}

TEST(DetectedObjectValidationTest, testObjectPositionFilterSeveralObjects)
{
  rclcpp::init(0, nullptr);
  const std::string input_topic = "/input/object";
  const std::string output_topic = "/output/object";
  auto test_manager = generateTestManager();
  auto test_target_node = generateNode();

  // Create a DetectedObjects message with several objects
  DetectedObjects msg;
  msg.header.frame_id = "base_link";

  // Object 1: Inside bounds
  {
    DetectedObject object;
    object.kinematics.pose_with_covariance.pose.position.x = 10.0;
    object.kinematics.pose_with_covariance.pose.position.y = 5.0;
    object.classification.resize(1);
    object.classification[0].label = ObjectClassification::UNKNOWN;
    msg.objects.push_back(object);
  }

  // Object 2: Outside bounds (x-axis)
  {
    DetectedObject object;
    object.kinematics.pose_with_covariance.pose.position.x = 110.0;
    object.kinematics.pose_with_covariance.pose.position.y = 5.0;
    object.classification.resize(1);
    object.classification[0].label = ObjectClassification::UNKNOWN;
    msg.objects.push_back(object);
  }

  // Object 3: Outside bounds (y-axis)
  {
    DetectedObject object;
    object.kinematics.pose_with_covariance.pose.position.x = 10.0;
    object.kinematics.pose_with_covariance.pose.position.y = 60.0;
    object.classification.resize(1);
    object.classification[0].label = ObjectClassification::UNKNOWN;
    msg.objects.push_back(object);
  }

  // Object 4: Inside bounds
  {
    DetectedObject object;
    object.kinematics.pose_with_covariance.pose.position.x = 20.0;
    object.kinematics.pose_with_covariance.pose.position.y = -5.0;
    object.classification.resize(1);
    object.classification[0].label = ObjectClassification::UNKNOWN;
    msg.objects.push_back(object);
  }

  DetectedObjects latest_msg;
  auto callback = [&latest_msg](const DetectedObjects::ConstSharedPtr msg) { latest_msg = *msg; };
  test_manager->set_subscriber<DetectedObjects>(output_topic, callback);

  test_manager->test_pub_msg<DetectedObjects>(test_target_node, input_topic, msg);
  EXPECT_EQ(latest_msg.objects.size(), 2);
  rclcpp::shutdown();
}

TEST(DetectedObjectValidationTest, testObjectPositionFilterLongObject)
{
  rclcpp::init(0, nullptr);
  auto test_manager = generateTestManager();
  auto test_target_node = generateNode();

  // a wall on the right of the vehicle, from x_rear to x_front, published at its center
  const auto wall = [](const double x_rear, const double x_front) {
    DetectedObject object;
    const double half = 0.5 * (x_front - x_rear);
    object.kinematics.pose_with_covariance.pose.position.x = x_rear + half;
    object.kinematics.pose_with_covariance.pose.position.y = -1.5;
    object.kinematics.pose_with_covariance.pose.orientation.w = 1.0;
    object.classification.resize(1);
    object.classification[0].label = ObjectClassification::UNKNOWN;
    object.shape.type = autoware_perception_msgs::msg::Shape::POLYGON;
    for (const auto & [x, y] : std::vector<std::pair<double, double>>{
           {half, 0.2}, {-half, 0.2}, {-half, -0.2}, {half, -0.2}}) {
      geometry_msgs::msg::Point32 point;
      point.x = static_cast<float>(x);
      point.y = static_cast<float>(y);
      object.shape.footprint.points.push_back(point);
    }
    return object;
  };
  DetectedObjects msg;
  msg.header.frame_id = "base_link";
  msg.objects.push_back(wall(-12.0, 9.0));   // center behind the vehicle, half of it ahead: stays
  msg.objects.push_back(wall(-22.0, -2.0));  // all of it behind the vehicle: goes

  DetectedObjects latest_msg;
  auto callback = [&latest_msg](const DetectedObjects::ConstSharedPtr msg) { latest_msg = *msg; };
  test_manager->set_subscriber<DetectedObjects>("/output/object", callback);
  test_manager->test_pub_msg<DetectedObjects>(test_target_node, "/input/object", msg);
  ASSERT_EQ(latest_msg.objects.size(), 1U);
  EXPECT_NEAR(latest_msg.objects.front().kinematics.pose_with_covariance.pose.position.x, -1.5, 1e-6);
  rclcpp::shutdown();
}
