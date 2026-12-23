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

#ifndef AUTOWARE__KNOWN_OBJECT_POINT_REMOVER__KNOWN_OBJECT_POINT_REMOVER_HPP_
#define AUTOWARE__KNOWN_OBJECT_POINT_REMOVER__KNOWN_OBJECT_POINT_REMOVER_HPP_

#include <autoware/euclidean_cluster/euclidean_cluster_interface.hpp>
#include <autoware/shape_estimation/shape_estimator.hpp>

#include <autoware_perception_msgs/msg/detected_objects.hpp>
#include <tier4_perception_msgs/msg/detected_objects_with_feature.hpp>

#include <memory>

namespace autoware::known_object_point_remover
{
/**
 * @brief Gives every lidar point to one object only.
 *
 * Euclidean clustering joins whatever stands closer than its tolerance: a wall and the car parked at it are one cluster. The
 * points inside a known object (a detector's box, cylinder or outline, grown by a margin) belong to that object. They leave the
 * unknown cluster, and what is left is clustered and shaped again. An unknown cluster without such points stays as it is.
 */
class KnownObjectPointRemover
{
public:
  /**
   * @param margin how far a known object's own points may lie outside its shape [m]
   * @param cluster the clustering that made the input clusters
   */
  KnownObjectPointRemover(
    const double margin, std::shared_ptr<euclidean_cluster::EuclideanClusterInterface> cluster);

  /**
   * @param clusters clusters with their points and estimated shapes
   * @param known_objects objects of the same time, in the frame of the clusters
   * @return the clusters' objects without the points of the known objects
   */
  autoware_perception_msgs::msg::DetectedObjects remove(
    const tier4_perception_msgs::msg::DetectedObjectsWithFeature & clusters,
    const autoware_perception_msgs::msg::DetectedObjects & known_objects) const;

private:
  double margin_;
  std::shared_ptr<euclidean_cluster::EuclideanClusterInterface> cluster_;
  std::unique_ptr<shape_estimation::ShapeEstimator> shape_estimator_;
};
}  // namespace autoware::known_object_point_remover

#endif  // AUTOWARE__KNOWN_OBJECT_POINT_REMOVER__KNOWN_OBJECT_POINT_REMOVER_HPP_
