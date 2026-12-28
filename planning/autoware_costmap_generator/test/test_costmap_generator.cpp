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

#include "autoware/costmap_generator/costmap_generator.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <gtest/gtest.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

using autoware::costmap_generator::CostmapGenerator;
using autoware_internal_planning_msgs::msg::Scenario;

class TestCostmapGenerator : public ::testing::Test
{
public:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    set_up_node();
    setup_lanelet_map();
  }

  void set_up_node()
  {
    auto node_options = rclcpp::NodeOptions{};
    const auto costmap_generator_dir =
      ament_index_cpp::get_package_share_directory("autoware_costmap_generator");
    node_options.arguments(
      {"--ros-args", "--params-file",
       costmap_generator_dir + "/config/costmap_generator.param.yaml"});
    costmap_generator_ = std::make_shared<CostmapGenerator>(node_options);
  }

  void setup_lanelet_map()
  {
    const auto lanelet2_path = autoware::test_utils::get_absolute_path_to_lanelet_map(
      "autoware_test_utils", "overlap_map.osm");
    const auto map_bin_msg = autoware::test_utils::make_map_bin_msg(lanelet2_path, 5.0);
    lanelet_map_ = std::make_shared<lanelet::LaneletMap>();
    lanelet::utils::conversion::fromBinMsg(map_bin_msg, lanelet_map_);
  }

  [[nodiscard]] double get_grid_length_x() { return costmap_generator_->costmap_.getLength()[0]; }

  [[nodiscard]] double get_grid_length_y() { return costmap_generator_->costmap_.getLength()[1]; }

  [[nodiscard]] double get_grid_resolution()
  {
    return costmap_generator_->costmap_.getResolution();
  }

  [[nodiscard]] std::vector<std::string> get_grid_layers()
  {
    return costmap_generator_->costmap_.getLayers();
  }

  // the areas the node keeps after the same map arrived n times
  size_t test_receive_map(const int n)
  {
    const auto lanelet2_path = autoware::test_utils::get_absolute_path_to_lanelet_map(
      "autoware_test_utils", "overlap_map.osm");
    const auto map = std::make_shared<autoware_map_msgs::msg::LaneletMapBin>(
      autoware::test_utils::make_map_bin_msg(lanelet2_path, 5.0));
    for (int i = 0; i < n; ++i) {
      costmap_generator_->onLaneletMapBin(map);
    }
    return costmap_generator_->primitives_areas_.size();
  }

  size_t test_load_road_areas()
  {
    std::vector<geometry_msgs::msg::Polygon> road_areas;
    costmap_generator_->loadRoadAreasFromLaneletMap(lanelet_map_, road_areas);
    return road_areas.size();
  }

  size_t test_load_parking_areas()
  {
    std::vector<geometry_msgs::msg::Polygon> parking_areas;
    costmap_generator_->loadParkingAreasFromLaneletMap(lanelet_map_, parking_areas);
    return parking_areas.size();
  }

  bool test_is_active_by_pos(
    const bool is_within_parking_lot = true, const bool no_lanelet_map = false)
  {
    costmap_generator_->lanelet_map_.reset();
    if (no_lanelet_map) {
      return costmap_generator_->isActive();
    }

    costmap_generator_->lanelet_map_ = lanelet_map_;
    costmap_generator_->param_->activate_by_scenario = false;

    geometry_msgs::msg::PoseStamped::SharedPtr p(new geometry_msgs::msg::PoseStamped());
    p->pose.position.x = 3697.07;
    p->pose.position.y = 73735.49;
    if (!is_within_parking_lot) {
      p->pose.position.x += 10.0;
    }

    costmap_generator_->current_pose_ = p;
    return costmap_generator_->isActive();
  }

  bool test_is_active_by_scenario(
    const bool is_parking_scenario = true, const bool no_lanelet_map = false)
  {
    costmap_generator_->lanelet_map_.reset();
    if (no_lanelet_map) {
      return costmap_generator_->isActive();
    }

    costmap_generator_->lanelet_map_ = lanelet_map_;
    costmap_generator_->param_->activate_by_scenario = true;

    Scenario scenario;
    scenario.current_scenario = is_parking_scenario ? Scenario::PARKING : Scenario::LANEDRIVING;
    if (is_parking_scenario) {
      scenario.activating_scenarios.push_back(Scenario::PARKING);
    }

    costmap_generator_->scenario_ = std::make_shared<Scenario>(scenario);
    return costmap_generator_->isActive();
  }

  void TearDown() override
  {
    rclcpp::shutdown();
    costmap_generator_ = nullptr;
    lanelet_map_ = nullptr;
  }

  std::shared_ptr<CostmapGenerator> costmap_generator_;
  lanelet::LaneletMapPtr lanelet_map_;
};

TEST_F(TestCostmapGenerator, testInitializeGridmap)
{
  const double grid_resolution = get_grid_resolution();
  const double grid_length_x = get_grid_length_x();
  const double grid_length_y = get_grid_length_y();
  EXPECT_FLOAT_EQ(grid_resolution, 0.3);
  EXPECT_TRUE(70.0 - grid_length_x < grid_resolution);
  EXPECT_TRUE(70.0 - grid_length_y < grid_resolution);

  const auto grid_layers = get_grid_layers();

  EXPECT_TRUE(std::find(grid_layers.begin(), grid_layers.end(), "points") != grid_layers.end());
  EXPECT_TRUE(std::find(grid_layers.begin(), grid_layers.end(), "objects") != grid_layers.end());
  EXPECT_TRUE(std::find(grid_layers.begin(), grid_layers.end(), "primitives") != grid_layers.end());
  EXPECT_TRUE(std::find(grid_layers.begin(), grid_layers.end(), "combined") != grid_layers.end());
}

TEST_F(TestCostmapGenerator, testLoadAreasFromLaneletMap)
{
  EXPECT_EQ(test_load_road_areas(), 12ul);
  EXPECT_EQ(test_load_parking_areas(), 10ul);
}

TEST_F(TestCostmapGenerator, testNewMapReplacesTheAreas)
{
  const auto once = test_receive_map(1);
  EXPECT_GT(once, 0ul);
  EXPECT_EQ(test_receive_map(2), once);
}

TEST_F(TestCostmapGenerator, testIsActive)
{
  EXPECT_TRUE(test_is_active_by_pos());
  EXPECT_FALSE(test_is_active_by_pos(false));
  EXPECT_FALSE(test_is_active_by_pos(true, true));

  EXPECT_TRUE(test_is_active_by_scenario());
  EXPECT_FALSE(test_is_active_by_scenario(false));
  EXPECT_FALSE(test_is_active_by_scenario(true, true));
}

// Only over the topics, as the vehicle has it: standing in a parking lot, a lidar return on the
// ground 3 m ahead and nowhere else.
TEST_F(TestCostmapGenerator, testPublishesTheSeenGroundBesideTheParkingMap)
{
  const auto helper = std::make_shared<rclcpp::Node>("test_seen_ground");
  const auto name = std::string("/costmap_generator/");
  tf2_ros::StaticTransformBroadcaster tf(helper);
  geometry_msgs::msg::TransformStamped pose;
  pose.header.frame_id = "map";
  pose.child_frame_id = "base_link";
  pose.transform.translation.x = 3697.07;
  pose.transform.translation.y = 73735.49;
  pose.transform.rotation.w = 1.0;
  tf.sendTransform(pose);

  const auto pub_map = helper->create_publisher<autoware_map_msgs::msg::LaneletMapBin>(
    name + "input/vector_map", rclcpp::QoS{1}.transient_local());
  pub_map->publish(
    autoware::test_utils::make_map_bin_msg(
      autoware::test_utils::get_absolute_path_to_lanelet_map(
        "autoware_test_utils", "overlap_map.osm"),
      5.0));
  const auto pub_points = helper->create_publisher<sensor_msgs::msg::PointCloud2>(
    name + "input/points", rclcpp::SensorDataQoS().keep_last(1));

  std::map<int64_t, nav_msgs::msg::OccupancyGrid> parking_maps;
  std::vector<nav_msgs::msg::OccupancyGrid> seen_grounds;
  const auto stamp = [](const nav_msgs::msg::OccupancyGrid & g) {
    return rclcpp::Time(g.header.stamp).nanoseconds();
  };
  const auto sub_map = helper->create_subscription<nav_msgs::msg::OccupancyGrid>(
    name + "output/occupancy_grid", 10,
    [&](const nav_msgs::msg::OccupancyGrid & g) { parking_maps[stamp(g)] = g; });
  const auto sub_seen = helper->create_subscription<nav_msgs::msg::OccupancyGrid>(
    name + "output/seen_ground", 10,
    [&](const nav_msgs::msg::OccupancyGrid & g) { seen_grounds.push_back(g); });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(helper);
  executor.add_node(costmap_generator_);
  for (int i = 0; i < 30; ++i) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "base_link";
    cloud.header.stamp = helper->now();
    sensor_msgs::PointCloud2Modifier(cloud).setPointCloud2FieldsByString(1, "xyz");
    sensor_msgs::PointCloud2Modifier(cloud).resize(1);
    sensor_msgs::PointCloud2Iterator<float> p(cloud, "x");
    p[0] = 3.0F;
    p[1] = 0.0F;
    p[2] = 0.0F;
    pub_points->publish(cloud);
    executor.spin_some();
    rclcpp::sleep_for(std::chrono::milliseconds(50));
  }

  ASSERT_GT(parking_maps.size(), 5ul);
  ASSERT_GT(seen_grounds.size(), 5ul);
  const auto & seen = seen_grounds.back();
  ASSERT_EQ(parking_maps.count(stamp(seen)), 1ul);  // made in the same cycle
  const auto & parking_map = parking_maps[stamp(seen)];
  EXPECT_EQ(seen.info.width, parking_map.info.width);
  EXPECT_EQ(seen.info.height, parking_map.info.height);
  EXPECT_FLOAT_EQ(seen.info.resolution, parking_map.info.resolution);
  EXPECT_DOUBLE_EQ(seen.info.origin.position.x, parking_map.info.origin.position.x);
  EXPECT_DOUBLE_EQ(seen.info.origin.position.y, parking_map.info.origin.position.y);

  const auto at = [&](const double ahead, const double left) {
    const auto c = [&](const double v, const double o) {
      return static_cast<int>(std::floor((v - o) / seen.info.resolution));
    };
    const int i = c(3697.07 + ahead, seen.info.origin.position.x);
    const int j = c(73735.49 + left, seen.info.origin.position.y);
    return static_cast<int>(seen.data.at(j * seen.info.width + i));
  };
  EXPECT_EQ(at(3.0, 0.0), 0);
  EXPECT_EQ(at(5.0, 0.0), 100);
  EXPECT_EQ(at(-3.0, 0.0), 100);
  EXPECT_EQ(at(3.0, 2.0), 100);
}

// Only over the topics: a vehicle that drives in a parking lot, one return 1 m high, 3 m ahead of where it was then.
class TestPointsOfAMovingVehicle : public TestCostmapGenerator
{
public:
  static constexpr double x0 = 3697.07, y0 = 73735.49;

  void SetUp() override
  {
    TestCostmapGenerator::SetUp();
    helper_ = std::make_shared<rclcpp::Node>("test_points_of_a_moving_vehicle");
    const auto name = std::string("/costmap_generator/");
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(helper_);
    pub_map_ = helper_->create_publisher<autoware_map_msgs::msg::LaneletMapBin>(
      name + "input/vector_map", rclcpp::QoS{1}.transient_local());
    pub_map_->publish(
      autoware::test_utils::make_map_bin_msg(
        autoware::test_utils::get_absolute_path_to_lanelet_map(
          "autoware_test_utils", "overlap_map.osm"),
        5.0));
    pub_points_ = helper_->create_publisher<sensor_msgs::msg::PointCloud2>(
      name + "input/points_no_ground", rclcpp::SensorDataQoS().keep_last(1));
    sub_map_ = helper_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      name + "output/occupancy_grid", 1,
      [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr g) { parking_map_ = g; });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(helper_);
    executor_->add_node(costmap_generator_);
  }

  void vehicle_at(const double ahead, const rclcpp::Time & time)
  {
    geometry_msgs::msg::TransformStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = time;
    pose.child_frame_id = "base_link";
    pose.transform.translation.x = x0 + ahead;
    pose.transform.translation.y = y0;
    pose.transform.rotation.w = 1.0;
    tf_->sendTransform(pose);
  }

  void measured(const float ahead, const rclcpp::Time & time)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "base_link";
    cloud.header.stamp = time;
    sensor_msgs::PointCloud2Modifier(cloud).setPointCloud2FieldsByString(1, "xyz");
    sensor_msgs::PointCloud2Modifier(cloud).resize(1);
    sensor_msgs::PointCloud2Iterator<float> p(cloud, "x");
    p[0] = ahead;
    p[1] = 0.0F;
    p[2] = 1.0F;
    pub_points_->publish(cloud);
  }

  void run(const double seconds)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      executor_->spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // the parking map's highest value in the cells round a place so far ahead of where the vehicle was first (upstream's
  // rounding puts a point one cell beside the one it lies in)
  [[nodiscard]] int at(const double ahead) const
  {
    const auto c = [&](const double v, const double o) {
      return static_cast<int>(std::floor((v - o) / parking_map_->info.resolution));
    };
    const int i = c(x0 + ahead, parking_map_->info.origin.position.x);
    const int j = c(y0, parking_map_->info.origin.position.y);
    int highest = 0;
    for (int dj = -1; dj <= 1; ++dj) {
      for (int di = -1; di <= 1; ++di) {
        const auto k = (j + dj) * static_cast<int>(parking_map_->info.width) + i + di;
        highest = std::max(highest, static_cast<int>(parking_map_->data.at(k)));
      }
    }
    return highest;
  }

  void TearDown() override
  {
    executor_.reset();
    sub_map_.reset();
    pub_points_.reset();
    pub_map_.reset();
    tf_.reset();
    helper_.reset();
    TestCostmapGenerator::TearDown();
  }

  std::shared_ptr<rclcpp::Node> helper_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr pub_map_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_points_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_map_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr parking_map_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;  // made once rclcpp runs
};

TEST_F(TestPointsOfAMovingVehicle, pointsStayWhereTheyWereMeasured)
{
  run(0.5);  // the subscriptions find each other
  const auto then = helper_->now();
  vehicle_at(0.0, then);
  run(0.5);
  ASSERT_TRUE(parking_map_);
  ASSERT_EQ(at(3.0), 0);  // free ground, before anything is measured
  ASSERT_EQ(at(3.9), 0);

  measured(3.0F, then);
  run(0.4);
  EXPECT_EQ(at(3.0), 100);

  vehicle_at(0.9, helper_->now());  // it drives on, the points are still the same ones
  run(0.4);
  EXPECT_EQ(at(3.0), 100);
  EXPECT_EQ(at(3.9), 0);

  measured(3.0F, then);  // measured before it drove on, but only here now
  run(0.4);
  EXPECT_EQ(at(3.0), 100);
  EXPECT_EQ(at(3.9), 0);
}

TEST_F(TestPointsOfAMovingVehicle, pointsNewerThanThePositionWaitForIt)
{
  run(0.5);
  const auto then = helper_->now();
  vehicle_at(0.0, then);
  measured(3.0F, then);
  run(0.5);
  ASSERT_TRUE(parking_map_);
  ASSERT_EQ(at(3.0), 100);
  ASSERT_EQ(at(3.9), 0);

  const auto later = helper_->now();
  measured(3.0F, later);  // where the vehicle was then is not known yet: what was there stays
  run(0.4);
  EXPECT_EQ(at(3.0), 100);
  EXPECT_EQ(at(3.9), 0);

  vehicle_at(0.9, later);
  run(0.4);
  EXPECT_EQ(at(3.0), 0);
  EXPECT_EQ(at(3.9), 100);
}
