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

// From outside, over the topics: a cloud goes in, the map comes out. The dots are recorded ones:
// the vehicle's rear right edge (28 Dec 2026 16:12:30.3), its antenna (16:12:28.4), and a person
// right at that edge (23 Dec 21:09:18). And those of the top lidar in the empty air beside a black
// car (31 Dec 13:22:51.1), with the scans of the four lidars they came with.

#include "autoware/costmap_generator/costmap_generator.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "beside_a_car.hpp"

#include <gtest/gtest.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

namespace
{
namespace scan = autoware::costmap_generator::test;
constexpr uint8_t own = autoware::pointcloud_preprocessor::own_vehicle_return_type;
constexpr uint8_t strongest = 3;  // what the lidar drivers write

struct Dot
{
  float x;  // [m] from the vehicle
  float y;
  float z;
  uint8_t return_type;
};
constexpr Dot edge{-0.350f, -0.365f, 0.221f, own};
constexpr Dot antenna{-0.571f, 0.013f, 1.075f, own};
constexpr Dot person{-0.369f, -0.358f, 0.379f, strongest};
constexpr Dot wall{-2.5f, 1.5f, 1.0f, strongest};

class OwnVehicle : public ::testing::Test
{
protected:
  // in a parking lot of the test map
  static constexpr double vehicle_x = 3697.07;
  static constexpr double vehicle_y = 73735.49;
  // [m] ten times the car's: without it the dots would not be where the beams go past
  static constexpr double lidar_height = 0.45;

  static void SetUpTestSuite()
  {
    setenv("NERO_COSTMAP_POINTS_FLOOR", "1", 1);  // as on the car: a point lies in its own cell
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.arguments(
      {"--ros-args", "--params-file",
       ament_index_cpp::get_package_share_directory("autoware_costmap_generator") +
         "/config/costmap_generator.param.yaml"});
    options.append_parameter_override("grid_resolution", 0.1);  // [m] the car's
    options.append_parameter_override("lidar_heights", std::vector<double>(4, lidar_height));
    generator_ = std::make_shared<autoware::costmap_generator::CostmapGenerator>(options);
    outside_ = std::make_shared<rclcpp::Node>("outside");
    executor_.add_node(generator_);
    executor_.add_node(outside_);

    pub_map_ = outside_->create_publisher<autoware_map_msgs::msg::LaneletMapBin>(
      "/costmap_generator/input/vector_map", rclcpp::QoS{1}.transient_local());
    pub_map_->publish(autoware::test_utils::make_map_bin_msg(
      autoware::test_utils::get_absolute_path_to_lanelet_map(
        "autoware_test_utils", "overlap_map.osm"),
      5.0));
    pub_cloud_ = outside_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/costmap_generator/input/points_no_ground", 1);
    sub_grid_ = outside_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/costmap_generator/output/occupancy_grid", 1,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
        grid_ = grid;
        ++grids_;
      });
    tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(outside_);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = vehicle_x;
    tf.transform.translation.y = vehicle_y;
    tf.transform.rotation.w = 1.0;
    std::vector<geometry_msgs::msg::TransformStamped> places{tf};
    for (size_t lidar = 0; lidar < scan::lidars.size(); ++lidar) {
      tf.header.frame_id = "base_link";
      tf.child_frame_id = std::array{"fairy", "e1r", "airy_left", "airy_right"}[lidar];
      // as on the car: those at the sides look sideways
      const double left = std::array{0.0, 0.0, 1.0, -1.0}[lidar];
      tf.transform.rotation.x = -left * std::sqrt(0.5);
      tf.transform.rotation.w = left == 0.0 ? 1.0 : std::sqrt(0.5);
      tf.transform.translation.x = scan::lidars[lidar].at.x;
      tf.transform.translation.y = scan::lidars[lidar].at.y - left * lidar_height;
      tf.transform.translation.z = scan::lidars[lidar].at.z - (left == 0.0 ? lidar_height : 0.0);
      places.push_back(tf);
      pub_scans_.push_back(outside_->create_publisher<sensor_msgs::msg::PointCloud2>(
        std::string("/sensing/lidar/") + std::array{"top", "front", "left", "right"}[lidar] +
          "/pointcloud",
        rclcpp::SensorDataQoS().keep_last(5)));
    }
    tf_->sendTransform(places);
  }

  void TearDown() override
  {
    executor_.remove_node(outside_);
    executor_.remove_node(generator_);
    generator_.reset();
    tf_.reset();
    outside_.reset();
  }

  // the map after this cloud
  void send(const std::vector<Dot> & dots, const bool with_return_type = true)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "base_link";
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    using sensor_msgs::msg::PointField;
    if (with_return_type) {
      modifier.setPointCloud2Fields(
        4, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32,
        "return_type", 1, PointField::UINT8);
      cloud.point_step = 16;  // [byte] as from the lidar drivers: the next x is aligned
    } else {
      modifier.setPointCloud2Fields(
        3, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32);
    }
    modifier.resize(dots.size());
    sensor_msgs::PointCloud2Iterator<float> xyz(cloud, "x");
    for (const auto & dot : dots) {
      xyz[0] = dot.x;
      xyz[1] = dot.y;
      xyz[2] = dot.z;
      ++xyz;
    }
    if (with_return_type) {
      sensor_msgs::PointCloud2Iterator<uint8_t> return_type(cloud, "return_type");
      for (const auto & dot : dots) {
        *return_type = dot.return_type;
        ++return_type;
      }
    }
    // the node looks for a new cloud ten times a second: the third map from now on has this one in
    // it
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    grids_ = 0;
    for (int sent = -1; grids_ < 3 && std::chrono::steady_clock::now() < until;) {
      if (sent != grids_) {
        cloud.header.stamp = outside_->now();
        for (size_t lidar = 0; lidar < scans_.size(); ++lidar) {
          scans_[lidar].header.stamp = cloud.header.stamp;
          pub_scans_[lidar]->publish(scans_[lidar]);
        }
        pub_cloud_->publish(cloud);
        sent = grids_;
      }
      // without a limit of time every callback that is due gets its turn. With one the node's timer
      // could always be the first and the map never arrive
      executor_.spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_GE(grids_, 3) << "no map";
  }

  // from now on the lidars send these with every cloud
  void lidars_send(const std::vector<autoware::costmap_generator::LidarScan> & scans)
  {
    scans_.clear();
    for (const auto & scan : scans) {
      sensor_msgs::msg::PointCloud2 cloud;
      cloud.header.frame_id = "base_link";  // turned by the lidar steps
      sensor_msgs::PointCloud2Modifier modifier(cloud);
      using sensor_msgs::msg::PointField;
      modifier.setPointCloud2Fields(
        5, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32,
        "intensity", 1, PointField::UINT8, "return_type", 1, PointField::UINT8);
      cloud.point_step = 16;
      modifier.resize(scan.returns.size());
      sensor_msgs::PointCloud2Iterator<float> xyz(cloud, "x");
      sensor_msgs::PointCloud2Iterator<uint8_t> intensity(cloud, "intensity");
      sensor_msgs::PointCloud2Iterator<uint8_t> return_type(cloud, "return_type");
      for (size_t n = 0; n < scan.returns.size(); ++n, ++xyz, ++intensity, ++return_type) {
        xyz[0] = scan.returns[n].x;
        xyz[1] = scan.returns[n].y;
        xyz[2] = scan.returns[n].z;
        *intensity = scan.intensity[n];
        *return_type = strongest;
      }
      scans_.push_back(cloud);
    }
  }

  // is the place of this dot taken in the map (its cell or one beside it: a dot may lie on a
  // border)
  bool taken(const Dot & dot) const
  {
    if (!grid_) {
      ADD_FAILURE() << "no map";
      return false;
    }
    const auto & info = grid_->info;
    const int column =
      static_cast<int>(std::floor((vehicle_x + dot.x - info.origin.position.x) / info.resolution));
    const int row =
      static_cast<int>(std::floor((vehicle_y + dot.y - info.origin.position.y) / info.resolution));
    int8_t most = 0;
    for (int r = row - 1; r <= row + 1; ++r) {
      for (int c = column - 1; c <= column + 1; ++c) {
        most = std::max(
          most, grid_->data.at(static_cast<size_t>(r) * info.width + static_cast<size_t>(c)));
      }
    }
    return most >= 100;
  }

private:
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<autoware::costmap_generator::CostmapGenerator> generator_;
  rclcpp::Node::SharedPtr outside_;
  rclcpp::Publisher<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr pub_map_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> pub_scans_;
  std::vector<sensor_msgs::msg::PointCloud2> scans_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_grid_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  int grids_{0};
};
}  // namespace

TEST_F(OwnVehicle, ItsOwnPartsAreNoObstacleToItWhatStandsThereIs)
{
  send({wall});
  ASSERT_TRUE(taken(wall));
  ASSERT_FALSE(taken(edge));  // the ground of the test map is free there
  ASSERT_FALSE(taken(antenna));

  send({edge, wall});
  EXPECT_FALSE(taken(edge));
  EXPECT_TRUE(taken(wall));

  send({antenna, wall});
  EXPECT_FALSE(taken(antenna));
  EXPECT_TRUE(taken(wall));

  // somebody at the very place of the edge, on other beams
  send({edge, person, wall});
  EXPECT_TRUE(taken(person));
}

TEST_F(OwnVehicle, WithoutTheMarkEveryPointIsAnObstacle)
{
  for (const int return_type : {0, 1, 3, 8, 10, 254}) {
    auto dot = edge;
    dot.return_type = static_cast<uint8_t>(return_type);
    send({dot});
    EXPECT_TRUE(taken(dot)) << "return type " << return_type;
  }
  send({edge}, false);  // a cloud without that field
  EXPECT_TRUE(taken(edge));
}

class DotsBesideTheBlackCar : public OwnVehicle
{
protected:
  static constexpr Dot car{0.45f, -1.9f, 0.8f, strongest};
  static constexpr Dot somebody{0.45f, -0.65f, 1.0f, strongest};

  static std::vector<Dot> dots_and(std::vector<Dot> others)
  {
    for (const auto & r : scan::dots_of_t2181) others.push_back({r.x, r.y, r.z, strongest});
    return others;
  }
  static std::vector<autoware::costmap_generator::LidarScan> scans(
    std::vector<scan::Thing> things = {})
  {
    things.push_back(scan::street());
    things.push_back(scan::car(car.y));
    auto all = scan::scans_of(things);
    scan::add(scan::dots_of_t2181, scan::dark, all[scan::top]);
    return all;
  }
  bool any_dot_taken() const
  {
    return std::any_of(
      scan::dots_of_t2181.begin(), scan::dots_of_t2181.end(),
      [&](const auto & r) { return taken({r.x, r.y, r.z, strongest}); });
  }
};

TEST_F(DotsBesideTheBlackCar, areNoObstacleTheCarIs)
{
  lidars_send(scans());
  send(dots_and({car}));
  EXPECT_FALSE(any_dot_taken());
  EXPECT_TRUE(taken(car));
}

TEST_F(DotsBesideTheBlackCar, areOneWithSomebodyThere)
{
  lidars_send(scans({scan::upright(somebody.x, somebody.y, 0.15, 0.0, 1.7)}));
  send(dots_and({car, somebody}));
  EXPECT_TRUE(taken(somebody));
  EXPECT_TRUE(any_dot_taken());
  EXPECT_TRUE(taken(car));
}

TEST_F(DotsBesideTheBlackCar, areOneWithoutTheScanOfOneLidar)
{
  auto three = scans();
  three.pop_back();
  lidars_send(three);
  send(dots_and({car}));
  EXPECT_TRUE(any_dot_taken());
}

TEST_F(DotsBesideTheBlackCar, areOneWithoutAnyScan)
{
  send(dots_and({car}));
  EXPECT_TRUE(any_dot_taken());
}
