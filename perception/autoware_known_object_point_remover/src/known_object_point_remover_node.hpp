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
#ifndef KNOWN_OBJECT_POINT_REMOVER_NODE_HPP_
#define KNOWN_OBJECT_POINT_REMOVER_NODE_HPP_

#include "autoware/known_object_point_remover/known_object_point_remover.hpp"

#include <autoware_utils/ros/debug_publisher.hpp>
#include <autoware_utils/ros/published_time_publisher.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <rclcpp/rclcpp.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <memory>

namespace autoware::known_object_point_remover
{
class KnownObjectPointRemoverNode : public rclcpp::Node
{
public:
  explicit KnownObjectPointRemoverNode(const rclcpp::NodeOptions & node_options);

private:
  using DetectedObjects = autoware_perception_msgs::msg::DetectedObjects;
  using DetectedObjectsWithFeature = tier4_perception_msgs::msg::DetectedObjectsWithFeature;
  using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<DetectedObjectsWithFeature, DetectedObjects>;

  void onObjects(
    const DetectedObjectsWithFeature::ConstSharedPtr & clusters,
    const DetectedObjects::ConstSharedPtr & known_objects);

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  message_filters::Subscriber<DetectedObjectsWithFeature> clusters_sub_;
  message_filters::Subscriber<DetectedObjects> known_objects_sub_;
  std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::Publisher<DetectedObjects>::SharedPtr pub_;

  std::unique_ptr<KnownObjectPointRemover> remover_;

  autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch_;
  std::unique_ptr<autoware_utils::DebugPublisher> debug_publisher_;
  std::unique_ptr<autoware_utils::PublishedTimePublisher> published_time_publisher_;
};
}  // namespace autoware::known_object_point_remover

#endif  // KNOWN_OBJECT_POINT_REMOVER_NODE_HPP_
