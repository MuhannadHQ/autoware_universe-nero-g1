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
#include "known_object_point_remover_node.hpp"

#include <autoware/euclidean_cluster/voxel_grid_based_euclidean_cluster.hpp>
#include <autoware/object_recognition_utils/object_recognition_utils.hpp>

#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>

#include <functional>
#include <memory>
#include <utility>

namespace autoware::known_object_point_remover
{
KnownObjectPointRemoverNode::KnownObjectPointRemoverNode(const rclcpp::NodeOptions & node_options)
: Node("known_object_point_remover", node_options),
  tf_buffer_(get_clock()),
  tf_listener_(tf_buffer_),
  clusters_sub_(this, "~/input/clusters", rclcpp::QoS{1}.get_rmw_qos_profile()),
  known_objects_sub_(this, "~/input/known_objects", rclcpp::QoS{1}.get_rmw_qos_profile())
{
  // the same parameters as the clustering before this node: the launch file gives both the same file
  auto cluster = std::make_shared<euclidean_cluster::VoxelGridBasedEuclideanCluster>(
    declare_parameter<bool>("use_height"), declare_parameter<int>("min_cluster_size"),
    declare_parameter<int>("max_cluster_size"),
    static_cast<float>(declare_parameter<double>("tolerance")),
    static_cast<float>(declare_parameter<double>("voxel_leaf_size")),
    declare_parameter<int>("min_points_number_per_voxel"),
    declare_parameter<int>("min_voxel_cluster_size_for_filtering"),
    declare_parameter<int>("max_points_per_voxel_in_large_cluster"),
    declare_parameter<int>("max_voxel_cluster_for_output"));
  remover_ = std::make_unique<KnownObjectPointRemover>(
    declare_parameter<double>("known_object_margin"), std::move(cluster));

  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
    SyncPolicy(declare_parameter<int>("sync_queue_size")), clusters_sub_, known_objects_sub_);
  sync_->registerCallback(std::bind(
    &KnownObjectPointRemoverNode::onObjects, this, std::placeholders::_1, std::placeholders::_2));

  pub_ = create_publisher<DetectedObjects>("~/output/objects", rclcpp::QoS{1});
  debug_publisher_ =
    std::make_unique<autoware_utils::DebugPublisher>(this, "known_object_point_remover");
  published_time_publisher_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
}

void KnownObjectPointRemoverNode::onObjects(
  const DetectedObjectsWithFeature::ConstSharedPtr & clusters,
  const DetectedObjects::ConstSharedPtr & known_objects)
{
  stop_watch_.tic();
  DetectedObjects known_in_cluster_frame;
  if (!object_recognition_utils::transformObjects(
        *known_objects, clusters->header.frame_id, tf_buffer_, known_in_cluster_frame)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 1000, "no transform from %s to %s: no unknown objects",
      known_objects->header.frame_id.c_str(), clusters->header.frame_id.c_str());
    return;
  }

  const auto output = remover_->remove(*clusters, known_in_cluster_frame);
  pub_->publish(output);
  published_time_publisher_->publish_if_subscribed(pub_, output.header.stamp);
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/processing_time_ms", stop_watch_.toc());
}
}  // namespace autoware::known_object_point_remover

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(
  autoware::known_object_point_remover::KnownObjectPointRemoverNode)
