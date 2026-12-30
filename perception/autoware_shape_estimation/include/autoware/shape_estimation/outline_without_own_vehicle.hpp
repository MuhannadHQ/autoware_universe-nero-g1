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

#ifndef AUTOWARE__SHAPE_ESTIMATION__OUTLINE_WITHOUT_OWN_VEHICLE_HPP_
#define AUTOWARE__SHAPE_ESTIMATION__OUTLINE_WITHOUT_OWN_VEHICLE_HPP_

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <functional>

namespace autoware::shape_estimation
{
/** The points of a thing: all of them, and those that are not returned by the vehicle itself (field
 * "return_type", own_vehicle_return_type). Without that field, which is there only while the
 * vehicle parks, both are the same. */
struct ClusterPoints
{
  ClusterPoints() = default;
  explicit ClusterPoints(const sensor_msgs::msg::PointCloud2 & cluster);
  /** joins the clusters of one thing */
  ClusterPoints & operator+=(const ClusterPoints & other);

  pcl::PointCloud<pcl::PointXYZ> all;
  pcl::PointCloud<pcl::PointXYZ> not_own;
};

/** Fits the shape of a thing to its points without the vehicle's own ones. The thing itself never
 * depends on them: if what is left makes no outline (fewer than 3 points, or all on one line), or
 * `fit` says no to it, the shape is fitted to all points, and that answer counts, whatever it is.
 *  Whoever draws the shape of a cluster asks this function, so that nobody forgets one half of the
 * rule.
 *  @param fit fits a shape to the points it is given and says whether it could */
bool fit_without_own_vehicle(
  const ClusterPoints & points,
  const std::function<bool(const pcl::PointCloud<pcl::PointXYZ> &)> & fit);
}  // namespace autoware::shape_estimation

#endif  // AUTOWARE__SHAPE_ESTIMATION__OUTLINE_WITHOUT_OWN_VEHICLE_HPP_
