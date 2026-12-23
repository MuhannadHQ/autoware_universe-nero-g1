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

#include "autoware/known_object_point_remover/known_object_point_remover.hpp"

#include <autoware/object_recognition_utils/object_recognition_utils.hpp>
#include <autoware_utils_geometry/boost_geometry.hpp>
#include <autoware_utils_geometry/boost_polygon_utils.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/distance.hpp>
#include <boost/geometry/algorithms/envelope.hpp>
#include <boost/geometry/geometries/box.hpp>

#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <iterator>
#include <memory>
#include <utility>
#include <vector>

namespace autoware::known_object_point_remover
{
namespace
{
namespace bg = boost::geometry;
using autoware_perception_msgs::msg::DetectedObject;
using autoware_perception_msgs::msg::DetectedObjects;
using autoware_utils_geometry::Point2d;
using autoware_utils_geometry::Polygon2d;
using Label = autoware_perception_msgs::msg::ObjectClassification;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

bool isUnknown(const DetectedObject & object)
{
  return object_recognition_utils::getHighestProbLabel(object.classification) == Label::UNKNOWN;
}

struct KnownArea
{
  Polygon2d outline;
  bg::model::box<Point2d> bounds;  // of the outline grown by the margin
};

std::vector<KnownArea> toKnownAreas(const DetectedObjects & objects, const double margin)
{
  std::vector<KnownArea> areas;
  for (const auto & object : objects.objects) {
    if (isUnknown(object)) continue;
    KnownArea area;
    area.outline = autoware_utils_geometry::to_polygon2d(object);
    if (area.outline.outer().empty()) continue;
    bg::correct(area.outline);
    bg::envelope(area.outline, area.bounds);
    area.bounds.min_corner() -= Point2d(margin, margin);
    area.bounds.max_corner() += Point2d(margin, margin);
    areas.push_back(std::move(area));
  }
  return areas;
}

bool belongsTo(const KnownArea & area, const pcl::PointXYZ & point, const double margin)
{
  const Point2d p(point.x, point.y);
  const auto & lower = area.bounds.min_corner();
  const auto & upper = area.bounds.max_corner();
  if (p.x() < lower.x() || p.x() > upper.x() || p.y() < lower.y() || p.y() > upper.y()) return false;
  return bg::distance(p, area.outline) <= margin;
}
}  // namespace

KnownObjectPointRemover::KnownObjectPointRemover(
  const double margin, std::shared_ptr<euclidean_cluster::EuclideanClusterInterface> cluster)
: margin_(margin),
  cluster_(std::move(cluster)),
  shape_estimator_(std::make_unique<shape_estimation::ShapeEstimator>(true, true))
{
}

DetectedObjects KnownObjectPointRemover::remove(
  const tier4_perception_msgs::msg::DetectedObjectsWithFeature & clusters,
  const DetectedObjects & known_objects) const
{
  DetectedObjects output;
  output.header = clusters.header;
  const auto areas = toKnownAreas(known_objects, margin_);

  for (const auto & feature_object : clusters.feature_objects) {
    const auto & object = feature_object.object;
    if (areas.empty() || !isUnknown(object)) {
      output.objects.push_back(object);
      continue;
    }

    PointCloud points;
    pcl::fromROSMsg(feature_object.feature.cluster, points);
    const auto rest = std::make_shared<PointCloud>();
    std::copy_if(
      points.begin(), points.end(), std::back_inserter(rest->points), [&](const auto & point) {
        return std::none_of(areas.begin(), areas.end(), [&](const auto & area) {
          return belongsTo(area, point, margin_);
        });
      });
    if (rest->size() == points.size()) {
      output.objects.push_back(object);
      continue;
    }
    if (rest->empty()) continue;
    rest->width = rest->size();
    rest->height = 1;

    const auto rest_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    pcl::toROSMsg(*rest, *rest_msg);
    rest_msg->header = clusters.header;
    tier4_perception_msgs::msg::DetectedObjectsWithFeature rest_clusters;
    cluster_->cluster(rest_msg, rest_clusters);
    for (const auto & rest_cluster : rest_clusters.feature_objects) {
      PointCloud rest_points;
      pcl::fromROSMsg(rest_cluster.feature.cluster, rest_points);
      auto rest_object = object;
      shape_estimator_->estimateShapeAndPose(
        Label::UNKNOWN, rest_points, boost::none, boost::none, boost::none, rest_object.shape,
        rest_object.kinematics.pose_with_covariance.pose);
      output.objects.push_back(std::move(rest_object));
    }
  }
  return output;
}
}  // namespace autoware::known_object_point_remover
