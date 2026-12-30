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

#include "autoware/euclidean_cluster/voxel_grid_based_euclidean_cluster.hpp"

#include <autoware/point_types/types.hpp>
#include <experimental/random>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tier4_perception_msgs/msg/detected_objects_with_feature.hpp>

#include <gtest/gtest.h>

#include <iostream>
#include <memory>

using autoware::point_types::PointXYZI;
void setPointCloud2Fields(sensor_msgs::msg::PointCloud2 & pointcloud)
{
  pointcloud.fields.resize(4);
  pointcloud.fields[0].name = "x";
  pointcloud.fields[1].name = "y";
  pointcloud.fields[2].name = "z";
  pointcloud.fields[3].name = "intensity";
  pointcloud.fields[0].offset = 0;
  pointcloud.fields[1].offset = 4;
  pointcloud.fields[2].offset = 8;
  pointcloud.fields[3].offset = 12;
  pointcloud.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
  pointcloud.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
  pointcloud.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
  pointcloud.fields[3].datatype = sensor_msgs::msg::PointField::FLOAT32;
  pointcloud.fields[0].count = 1;
  pointcloud.fields[1].count = 1;
  pointcloud.fields[2].count = 1;
  pointcloud.fields[3].count = 1;
  pointcloud.height = 1;
  pointcloud.point_step = 16;
  pointcloud.is_bigendian = false;
  pointcloud.is_dense = true;
  pointcloud.header.frame_id = "dummy_frame_id";
  pointcloud.header.stamp.sec = 0;
  pointcloud.header.stamp.nanosec = 0;
}

sensor_msgs::msg::PointCloud2 generateClusterWithinVoxel(const int nb_points)
{
  sensor_msgs::msg::PointCloud2 pointcloud;
  setPointCloud2Fields(pointcloud);
  pointcloud.data.resize(nb_points * pointcloud.point_step);

  // generate one cluster with specified number of points within 1 voxel
  for (int i = 0; i < nb_points; ++i) {
    PointXYZI point;
    point.x = std::experimental::randint(0, 30) / 100.0;  // point.x within 0.0 to 0.3
    point.y = std::experimental::randint(0, 30) / 100.0;  // point.y within 0.0 to 0.3
    point.z = std::experimental::randint(0, 30) / 1.0;
    point.intensity = 0.0;
    memcpy(&pointcloud.data[i * pointcloud.point_step], &point, pointcloud.point_step);
  }
  pointcloud.width = nb_points;
  pointcloud.row_step = pointcloud.point_step * nb_points;
  return pointcloud;
}

sensor_msgs::msg::PointCloud2 generateClusterWithinVoxelUniform(const int nb_points)
{
  sensor_msgs::msg::PointCloud2 pointcloud;
  setPointCloud2Fields(pointcloud);
  const int total_points = nb_points * nb_points;
  pointcloud.data.resize(total_points * pointcloud.point_step);

  // generate one cluster with specified number of points within 1 voxel
  for (int i = 0; i < nb_points; ++i) {
    for (int j = 0; j < nb_points; ++j) {
      PointXYZI point;
      point.x = 0.3 * i / nb_points;  // point.x within 0.0 to 0.3
      point.y = 0.3 * j / nb_points;  // point.y within 0.0 to 0.3
      point.z = 0.0;
      point.intensity = 0.0;
      const int idx = (i * nb_points + j) * pointcloud.point_step;
      memcpy(&pointcloud.data[idx], &point, pointcloud.point_step);
    }
  }
  pointcloud.width = total_points;
  pointcloud.row_step = pointcloud.point_step * total_points;
  return pointcloud;
}

// The clustering hands every point on whole: a thing of 10 points, 6 of them returned by the vehicle itself (field
// "return_type" = 255), is a thing of 10 points, and the mark is still on the same 6. The outline is drawn behind it.
TEST(VoxelGridBasedEuclideanClusterTest, TheVehiclesOwnPointsCountAndKeepTheirMark)
{
  auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>(generateClusterWithinVoxel(10));
  cloud->fields[3].name = "return_type";
  cloud->fields[3].datatype = sensor_msgs::msg::PointField::UINT8;
  for (size_t i = 0; i < 10; ++i) cloud->data[i * cloud->point_step + 12] = i < 6 ? 255 : 0;

  // the parameters of the car: 0.7 m tolerance, 0.3 m voxels, at least 10 points
  autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster clustering(
    false, 10, 3000, 0.7F, 0.3F, 1, 65, 10, 800);
  tier4_perception_msgs::msg::DetectedObjectsWithFeature output;
  clustering.cluster(cloud, output);

  ASSERT_EQ(output.feature_objects.size(), 1U);
  const auto & cluster = output.feature_objects.front().feature.cluster;
  ASSERT_EQ(cluster.width * cluster.height, 10U);
  ASSERT_EQ(cluster.fields.size(), 4U);
  EXPECT_EQ(cluster.fields[3].name, "return_type");
  size_t own = 0;
  for (size_t i = 0; i < 10; ++i) own += cluster.data[i * cluster.point_step + 12] == 255;
  EXPECT_EQ(own, 6U);
}

// detection_by_tracker's dividing half asks for clusters of x, y, z only, where the mark of the vehicle's own points is lost.
// This clustering says no to that, so that half never draws an outline. If this ever says yes, that half has to be told
// about own points as well (autoware_shape_estimation, fit_without_own_vehicle).
TEST(VoxelGridBasedEuclideanClusterTest, ClustersWithoutTheirFieldsAreNotMade)
{
  autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster clustering(
    false, 10, 3000, 0.7F, 0.3F, 1, 65, 10, 800);
  auto points = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int i = 0; i < 20; ++i) points->emplace_back(0.05F * i, 0.0F, 0.5F);
  std::vector<pcl::PointCloud<pcl::PointXYZ>> clusters;
  EXPECT_FALSE(clustering.cluster(points, clusters));
  EXPECT_TRUE(clusters.empty());
}

// Test case 1: Test case when the input pointcloud has only one cluster with points number equal to
// max_cluster_size
TEST(VoxelGridBasedEuclideanClusterTest, testcase1)
{
  int nb_generated_points = 100;
  sensor_msgs::msg::PointCloud2 pointcloud = generateClusterWithinVoxel(nb_generated_points);

  const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud_msg =
    std::make_shared<sensor_msgs::msg::PointCloud2>(pointcloud);
  tier4_perception_msgs::msg::DetectedObjectsWithFeature output;
  std::shared_ptr<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster> cluster_;
  float tolerance = 0.7;
  float voxel_leaf_size = 0.3;
  int min_points_number_per_voxel = 1;
  int min_cluster_size = 1;
  int max_cluster_size = 100;
  int min_voxel_cluster_size_for_filtering = 150;
  int max_points_per_voxel_in_large_cluster = 10;
  int max_voxel_cluster_for_output = 500;
  bool use_height = false;
  cluster_ = std::make_shared<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster>(
    use_height, min_cluster_size, max_cluster_size, tolerance, voxel_leaf_size,
    min_points_number_per_voxel, min_voxel_cluster_size_for_filtering,
    max_points_per_voxel_in_large_cluster, max_voxel_cluster_for_output);
  if (cluster_->cluster(pointcloud_msg, output)) {
    std::cout << "cluster success" << std::endl;
  } else {
    std::cout << "cluster failed" << std::endl;
  }
  std::cout << "number of output clusters " << output.feature_objects.size() << std::endl;
  std::cout << "number points of first cluster: " << output.feature_objects[0].feature.cluster.width
            << std::endl;
  // the output clusters should has only one cluster with nb_generated_points points
  EXPECT_EQ(output.feature_objects.size(), 1);
  EXPECT_EQ(output.feature_objects[0].feature.cluster.width, nb_generated_points);
}

// Test case 2: Test case when the input pointcloud has only one cluster with points number less
// than min_cluster_size
TEST(VoxelGridBasedEuclideanClusterTest, testcase2)
{
  int nb_generated_points = 1;

  sensor_msgs::msg::PointCloud2 pointcloud = generateClusterWithinVoxel(nb_generated_points);

  const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud_msg =
    std::make_shared<sensor_msgs::msg::PointCloud2>(pointcloud);
  tier4_perception_msgs::msg::DetectedObjectsWithFeature output;
  std::shared_ptr<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster> cluster_;
  float tolerance = 0.7;
  float voxel_leaf_size = 0.3;
  int min_points_number_per_voxel = 1;
  int min_cluster_size = 2;
  int max_cluster_size = 100;
  int min_voxel_cluster_size_for_filtering = 150;
  int max_points_per_voxel_in_large_cluster = 10;
  int max_voxel_cluster_for_output = 500;
  bool use_height = false;
  cluster_ = std::make_shared<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster>(
    use_height, min_cluster_size, max_cluster_size, tolerance, voxel_leaf_size,
    min_points_number_per_voxel, min_voxel_cluster_size_for_filtering,
    max_points_per_voxel_in_large_cluster, max_voxel_cluster_for_output);
  if (cluster_->cluster(pointcloud_msg, output)) {
    std::cout << "cluster success" << std::endl;
  } else {
    std::cout << "cluster failed" << std::endl;
  }
  std::cout << "number of output clusters " << output.feature_objects.size() << std::endl;
  // the output clusters should be empty
  EXPECT_EQ(output.feature_objects.size(), 0);
}

// Test case 3: Test case when the input pointcloud has cluster with voxel greater than
// max_voxel_cluster_for_output
TEST(VoxelGridBasedEuclideanClusterTest, testcase3)
{
  int nb_generated_points = 10;
  sensor_msgs::msg::PointCloud2 pointcloud = generateClusterWithinVoxelUniform(nb_generated_points);

  const sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud_msg =
    std::make_shared<sensor_msgs::msg::PointCloud2>(pointcloud);
  tier4_perception_msgs::msg::DetectedObjectsWithFeature output;
  std::shared_ptr<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster> cluster_;
  float tolerance = 0.7;
  float voxel_leaf_size = 0.1;
  int min_points_number_per_voxel = 1;
  int min_cluster_size = 1;
  int max_cluster_size = 99;
  int min_voxel_cluster_size_for_filtering = 150;
  int max_points_per_voxel_in_large_cluster = 10;
  int max_voxel_cluster_for_output =
    8;  // voxel num is 0.3*0.3/0.1^2 = 9, so max_voxel_cluster_for_output = 8 will be filtered out
  bool use_height = false;
  cluster_ = std::make_shared<autoware::euclidean_cluster::VoxelGridBasedEuclideanCluster>(
    use_height, min_cluster_size, max_cluster_size, tolerance, voxel_leaf_size,
    min_points_number_per_voxel, min_voxel_cluster_size_for_filtering,
    max_points_per_voxel_in_large_cluster, max_voxel_cluster_for_output);
  if (cluster_->cluster(pointcloud_msg, output)) {
    std::cout << "cluster success" << std::endl;
  } else {
    std::cout << "cluster failed" << std::endl;
  }
  std::cout << "number of output clusters " << output.feature_objects.size() << std::endl;
  // the output clusters should be emtpy
  EXPECT_EQ(output.feature_objects.size(), 0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
