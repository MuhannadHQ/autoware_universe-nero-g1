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

#include <autoware/euclidean_cluster/voxel_grid_based_euclidean_cluster.hpp>
#include <autoware/shape_estimation/shape_estimator.hpp>
#include <autoware_utils_geometry/boost_polygon_utils.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>

#include <boost/geometry.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>

namespace
{
namespace bg = boost::geometry;
using autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster;
using autoware::known_object_point_remover::KnownObjectPointRemover;
using autoware_perception_msgs::msg::DetectedObject;
using autoware_perception_msgs::msg::DetectedObjects;
using autoware_perception_msgs::msg::Shape;
using autoware_utils_geometry::Polygon2d;
using tier4_perception_msgs::msg::DetectedObjectsWithFeature;
using Label = autoware_perception_msgs::msg::ObjectClassification;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

// the parameters of the car: 0.7 m tolerance, 0.3 m voxels, at least 10 points
std::shared_ptr<VoxelGridBasedEuclideanCluster> clustering()
{
  return std::make_shared<VoxelGridBasedEuclideanCluster>(
    false, 10, 3000, 0.7F, 0.3F, 1, 65, 10, 800);
}

// points every 0.1 m on the line from (x0, y0) to (x1, y1), at three heights
void addLine(PointCloud & cloud, double x0, double y0, double x1, double y1)
{
  const int n = std::max(1, static_cast<int>(std::hypot(x1 - x0, y1 - y0) / 0.1));
  for (int i = 0; i <= n; ++i) {
    for (const float z : {0.3F, 0.6F, 0.9F}) {
      cloud.emplace_back(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, z);
    }
  }
}

void addRectangle(PointCloud & cloud, double length, double width)
{
  const double l = length / 2;
  const double w = width / 2;
  addLine(cloud, -l, -w, l, -w);
  addLine(cloud, l, -w, l, w);
  addLine(cloud, l, w, -l, w);
  addLine(cloud, -l, w, -l, -w);
}

// a car 4.4 x 1.8 m at the origin: its sides are at y = +-0.9
DetectedObject car()
{
  DetectedObject object;
  object.classification.resize(1);
  object.classification.front().label = Label::CAR;
  object.classification.front().probability = 1.0F;
  object.kinematics.pose_with_covariance.pose.orientation.w = 1.0;
  object.shape.type = Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 4.4;
  object.shape.dimensions.y = 1.8;
  object.shape.dimensions.z = 1.5;
  return object;
}

DetectedObject pedestrian(const double x, const double y)
{
  auto object = car();
  object.classification.front().label = Label::PEDESTRIAN;
  object.kinematics.pose_with_covariance.pose.position.x = x;
  object.kinematics.pose_with_covariance.pose.position.y = y;
  object.shape.type = Shape::CYLINDER;
  object.shape.dimensions.x = 0.6;
  object.shape.dimensions.y = 0.6;
  return object;
}

DetectedObjects known(const std::vector<DetectedObject> & objects)
{
  DetectedObjects msg;
  msg.header.frame_id = "base_link";
  msg.objects = objects;
  return msg;
}

// the mark that the lidar's own step writes (autoware_pointcloud_preprocessor, own_vehicle.hpp) and the thinning hands on:
// field "return_type", 255 = a part of the vehicle itself, in the byte behind x, y, z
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

// what the clustering and the shape estimation in front of the node make of the points
DetectedObjectsWithFeature clusters(
  const PointCloud & cloud, const std::function<bool(const pcl::PointXYZ &)> & own = {})
{
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  if (own) markOwnVehicle(*msg, own);
  msg->header.frame_id = "base_link";
  DetectedObjectsWithFeature output;
  clustering()->cluster(msg, output);
  autoware::shape_estimation::ShapeEstimator estimator(true, true);
  for (auto & object : output.feature_objects) {
    PointCloud points;
    pcl::fromROSMsg(object.feature.cluster, points);
    estimator.estimateShapeAndPose(
      Label::UNKNOWN, points, boost::none, boost::none, boost::none, object.object.shape,
      object.object.kinematics.pose_with_covariance.pose);
  }
  return output;
}

Polygon2d outline(const DetectedObject & object)
{
  auto polygon = autoware_utils_geometry::to_polygon2d(object);
  bg::correct(polygon);
  return polygon;
}

double sharedArea(const DetectedObject & a, const DetectedObject & b)
{
  std::vector<Polygon2d> shared;
  bg::intersection(outline(a), outline(b), shared);
  double area = 0.0;
  for (const auto & polygon : shared) area += bg::area(polygon);
  return area;
}

bool covered(const DetectedObjects & objects, const double x, const double y)
{
  return std::any_of(objects.objects.begin(), objects.objects.end(), [&](const auto & object) {
    return bg::distance(autoware_utils_geometry::Point2d(x, y), outline(object)) < 0.11;
  });
}

const KnownObjectPointRemover & remover()
{
  static const KnownObjectPointRemover instance(0.2, clustering());
  return instance;
}
}  // namespace

// 2026-12-23 19:25: a car parked 0.4 m from a long barrier. One cluster, and it was deleted because the car is known.
TEST(KnownObjectPointRemover, BarrierAtAParkedCarStays)
{
  PointCloud cloud;
  addRectangle(cloud, 4.4, 1.8);
  addLine(cloud, -10.0, 1.3, 10.0, 1.3);
  const auto input = clusters(cloud);
  ASSERT_EQ(input.feature_objects.size(), 1U);
  ASSERT_GT(sharedArea(input.feature_objects.front().object, car()), 7.0);

  const auto output = remover().remove(input, known({car()}));

  ASSERT_EQ(output.objects.size(), 1U);
  EXPECT_EQ(output.objects.front().classification.front().label, Label::UNKNOWN);
  EXPECT_LT(sharedArea(output.objects.front(), car()), 0.01);
  for (double x = -10.0; x <= 10.0; x += 0.5) EXPECT_TRUE(covered(output, x, 1.3)) << x;
}

TEST(KnownObjectPointRemover, BarrierThatACarTouchesStaysOnBothSides)
{
  PointCloud cloud;
  addRectangle(cloud, 4.4, 1.8);
  addLine(cloud, -10.0, 1.0, 10.0, 1.0);

  const auto output = remover().remove(clusters(cloud), known({car()}));

  ASSERT_EQ(output.objects.size(), 2U);
  for (double x = 2.6; x <= 10.0; x += 0.5) {
    EXPECT_TRUE(covered(output, x, 1.0)) << x;
    EXPECT_TRUE(covered(output, -x, 1.0)) << -x;
  }
}

TEST(KnownObjectPointRemover, BarrierWithAPedestrianInFrontStays)
{
  PointCloud cloud;
  addLine(cloud, -10.0, 1.3, 10.0, 1.3);
  addLine(cloud, -0.2, 0.9, 0.2, 0.9);

  const auto output = remover().remove(clusters(cloud), known({pedestrian(0.0, 0.9)}));

  for (double x = 1.0; x <= 10.0; x += 0.5) {
    EXPECT_TRUE(covered(output, x, 1.3)) << x;
    EXPECT_TRUE(covered(output, -x, 1.3)) << -x;
  }
}

TEST(KnownObjectPointRemover, KnownObjectIsNotReportedTwice)
{
  PointCloud cloud;
  addRectangle(cloud, 4.7, 2.1);  // 0.15 m outside its box

  EXPECT_TRUE(remover().remove(clusters(cloud), known({car()})).objects.empty());
}

TEST(KnownObjectPointRemover, FewPointsLeftAreNoObject)
{
  PointCloud cloud;
  addRectangle(cloud, 4.4, 1.8);
  addLine(cloud, 2.6, 0.0, 2.7, 0.0);  // six points

  EXPECT_TRUE(remover().remove(clusters(cloud), known({car()})).objects.empty());
}

TEST(KnownObjectPointRemover, ClusterAwayFromKnownObjectsIsUnchanged)
{
  PointCloud cloud;
  addLine(cloud, -10.0, 4.0, 10.0, 4.0);
  const auto input = clusters(cloud);

  const auto output = remover().remove(input, known({car()}));

  ASSERT_EQ(output.objects.size(), 1U);
  EXPECT_EQ(output.objects.front(), input.feature_objects.front().object);
}

TEST(KnownObjectPointRemover, UnknownDetectionTakesNoPoints)
{
  PointCloud cloud;
  addRectangle(cloud, 4.4, 1.8);
  const auto input = clusters(cloud);
  auto unknown = car();
  unknown.classification.front().label = Label::UNKNOWN;

  const auto output = remover().remove(input, known({unknown}));

  ASSERT_EQ(output.objects.size(), 1U);
  EXPECT_EQ(output.objects.front(), input.feature_objects.front().object);
}

// a cluster that the camera named (roi_cluster_fusion) is a known object itself: the merger matches it with the detector's
TEST(KnownObjectPointRemover, NamedClusterIsUnchanged)
{
  PointCloud cloud;
  addRectangle(cloud, 4.4, 1.8);
  auto input = clusters(cloud);
  input.feature_objects.front().object.classification.front().label = Label::PEDESTRIAN;

  const auto output = remover().remove(input, known({car()}));

  ASSERT_EQ(output.objects.size(), 1U);
  EXPECT_EQ(output.objects.front(), input.feature_objects.front().object);
}

// The vehicle's own door handle returns a dot 0.5 m beside a barrier. It belongs to the same cluster, but not to the
// outline that is drawn anew from the points a known car leaves.
TEST(KnownObjectPointRemover, TheVehiclesOwnPointsStayOutOfTheNewOutline)
{
  PointCloud cloud;
  addRectangle(cloud, 4.4, 1.8);
  addLine(cloud, -10.0, 1.3, 10.0, 1.3);
  addLine(cloud, -10.0, 1.4, 10.0, 1.4);  // points on one line make no outline of their own
  addLine(cloud, 4.0, 0.8, 4.0, 0.8);
  const auto own = [](const pcl::PointXYZ & p) { return p.x > 3.0 && p.y < 1.2; };
  const auto input = clusters(cloud, own);
  ASSERT_EQ(input.feature_objects.size(), 1U);

  const auto output = remover().remove(input, known({car()}));

  ASSERT_EQ(output.objects.size(), 1U);
  EXPECT_FALSE(covered(output, 4.0, 0.8));
  for (double x = -10.0; x <= 10.0; x += 0.5) EXPECT_TRUE(covered(output, x, 1.3)) << x;
}

// Without the mark (the vehicle does not park) every point counts, as ever.
TEST(KnownObjectPointRemover, WithoutTheMarkEveryPointCounts)
{
  PointCloud cloud;
  addRectangle(cloud, 4.4, 1.8);
  addLine(cloud, -10.0, 1.3, 10.0, 1.3);
  addLine(cloud, -10.0, 1.4, 10.0, 1.4);  // points on one line make no outline of their own
  addLine(cloud, 4.0, 0.8, 4.0, 0.8);

  const auto output = remover().remove(clusters(cloud), known({car()}));

  ASSERT_EQ(output.objects.size(), 1U);
  EXPECT_TRUE(covered(output, 4.0, 0.8));
}
