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

#include "autoware/shape_estimation/outline_without_own_vehicle.hpp"

#include <autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp>

#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>

namespace autoware::shape_estimation
{
namespace
{
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

// [m] points that lie nearer than this to one line have no width that a lidar could measure
constexpr double line_width = 0.01;

bool makes_outline(const PointCloud & points)
{
  if (points.size() < 3) return false;
  const auto distance = [](const pcl::PointXYZ & a, const pcl::PointXYZ & b) {
    return std::hypot(static_cast<double>(a.x) - b.x, static_cast<double>(a.y) - b.y);
  };
  const auto & from = points.front();
  const auto & to = *std::max_element(
    points.begin(), points.end(),
    [&](const auto & a, const auto & b) { return distance(from, a) < distance(from, b); });
  const double length = distance(from, to);
  if (length < line_width) return false;
  return std::any_of(points.begin(), points.end(), [&](const auto & p) {
    const double cross =
      (static_cast<double>(to.x) - from.x) * (static_cast<double>(p.y) - from.y) -
      (static_cast<double>(to.y) - from.y) * (static_cast<double>(p.x) - from.x);
    return std::abs(cross) / length > line_width;
  });
}
}  // namespace

ClusterPoints::ClusterPoints(const sensor_msgs::msg::PointCloud2 & cluster)
{
  pcl::fromROSMsg(cluster, all);
  const auto field = std::find_if(cluster.fields.begin(), cluster.fields.end(), [](const auto & f) {
    return f.name == "return_type" && f.datatype == sensor_msgs::msg::PointField::UINT8;
  });
  if (field == cluster.fields.end()) {
    not_own = all;
    return;
  }
  for (size_t i = 0; i < all.size(); ++i) {
    const auto return_type = cluster.data[i * cluster.point_step + field->offset];
    if (return_type != pointcloud_preprocessor::own_vehicle_return_type) not_own.push_back(all[i]);
  }
}

ClusterPoints & ClusterPoints::operator+=(const ClusterPoints & other)
{
  all += other.all;
  not_own += other.not_own;
  return *this;
}

bool fit_without_own_vehicle(
  const ClusterPoints & points, const std::function<bool(const PointCloud &)> & fit)
{
  const bool has_own = points.not_own.size() < points.all.size();
  if (has_own && makes_outline(points.not_own) && fit(points.not_own)) return true;
  return fit(points.all);
}
}  // namespace autoware::shape_estimation
