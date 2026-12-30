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
#include <Eigen/Geometry>
#include <autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/utility/Utilities.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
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

  virtual void set_up_node()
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

  // as if the clock had been so far ahead when the last clouds were taken in
  void clock_was_ahead(const double seconds) { costmap_generator_->last_moment_ += seconds; }

  void activate_by_scenario() { costmap_generator_->param_->activate_by_scenario = true; }

  [[nodiscard]] size_t moments_waiting() const { return costmap_generator_->moments_.size(); }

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

// Only over the topics, as the vehicle has it: standing in a parking lot, level ground from 2 to 4 m ahead and nowhere
// else.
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
    "/sensing/lidar/top/pointcloud", rclcpp::SensorDataQoS().keep_last(1));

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
    sensor_msgs::PointCloud2Modifier(cloud).resize(51 * 51);
    sensor_msgs::PointCloud2Iterator<float> p(cloud, "x");
    for (int k = 0; k < 51 * 51; ++k, ++p) {
      p[0] = 2.0F + 0.04F * static_cast<float>(k / 51);
      p[1] = -1.0F + 0.04F * static_cast<float>(k % 51);
      p[2] = 0.0F;
    }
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
  EXPECT_EQ(at(3.0, -0.6), 0);
}

// Only over the topics: a street along x without any parking lot, as it is at a customer, 1.5 m of lane to either side of y = 20
class TestAreaAtACustomer : public TestCostmapGenerator
{
public:
  static constexpr double lane_y = 20.0, goal_x = 60.0;

  void set_up_node() override
  {
    auto node_options = rclcpp::NodeOptions{};
    node_options.arguments(
      {"--ros-args", "--params-file",
       ament_index_cpp::get_package_share_directory("autoware_costmap_generator") +
         "/config/costmap_generator.param.yaml",
       "-p", "grid_resolution:=0.1", "-p", "grid_length_x:=40.0", "-p", "grid_length_y:=40.0"});
    costmap_generator_ = std::make_shared<CostmapGenerator>(node_options);
  }

  void SetUp() override
  {
    TestCostmapGenerator::SetUp();
    helper_ = std::make_shared<rclcpp::Node>("test_area_at_a_customer");
    tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(helper_);
    const auto latched = rclcpp::QoS{1}.transient_local();
    pub_street_ = helper_->create_publisher<autoware_map_msgs::msg::LaneletMapBin>(
      "/costmap_generator/input/vector_map", latched);
    pub_route_ = helper_->create_publisher<autoware_planning_msgs::msg::LaneletRoute>(
      "/costmap_generator/input/route", latched);
    sub_ = helper_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/costmap_generator/output/occupancy_grid", 1,
      [this](const nav_msgs::msg::OccupancyGrid & g) { last_ = g; });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(helper_);
    executor_->add_node(costmap_generator_);
    publish_street(false);
  }

  void TearDown() override
  {
    executor_ = nullptr;
    sub_ = nullptr;
    tf_ = nullptr;
    helper_ = nullptr;
    TestCostmapGenerator::TearDown();
  }

  // spot: a registered one lies on the lane at the goal
  void publish_street(const bool spot)
  {
    const auto id = [] { return lanelet::utils::getId(); };
    const auto line = [&](const double y) {
      return lanelet::LineString3d(
        id(), {lanelet::Point3d(id(), 0.0, y, 0.0), lanelet::Point3d(id(), 100.0, y, 0.0)});
    };
    lanelet::Lanelet lane(100, line(lane_y + 1.5), line(lane_y - 1.5));
    lane.attributes()["type"] = "lanelet";
    lane.attributes()["subtype"] = "road";
    auto map = std::make_shared<lanelet::LaneletMap>();
    map->add(lane);
    if (spot) {
      lanelet::LineString3d space(
        id(), {lanelet::Point3d(id(), goal_x - 1.0, lane_y, 0.0),
               lanelet::Point3d(id(), goal_x + 1.0, lane_y, 0.0)});
      space.attributes()["type"] = "parking_space";
      space.attributes()["width"] = "1.2";
      space.attributes()["nero_spot"] = "test";
      map->add(space);
    }
    autoware_map_msgs::msg::LaneletMapBin bin;
    lanelet::utils::conversion::toBinMsg(map, &bin);
    bin.header.frame_id = "map";
    pub_street_->publish(bin);
  }

  void publish_route(const double to_x)
  {
    autoware_planning_msgs::msg::LaneletRoute route;
    route.header.frame_id = "map";
    route.goal_pose.position.x = to_x;
    route.goal_pose.position.y = lane_y;
    route.goal_pose.orientation.w = 1.0;
    pub_route_->publish(route);
  }

  // the vehicle stands there for a second: is there a parking map in the end?
  bool map_at(const double x)
  {
    geometry_msgs::msg::TransformStamped pose;
    pose.header.frame_id = "map";
    pose.child_frame_id = "base_link";
    pose.transform.translation.x = x;
    pose.transform.translation.y = lane_y;
    pose.transform.rotation.w = 1.0;
    tf_->sendTransform(pose);
    const auto spin = [this](const int cycles) {
      for (int i = 0; i < cycles; ++i) {
        executor_->spin_some();
        rclcpp::sleep_for(std::chrono::milliseconds(20));
      }
    };
    spin(25);
    last_ = nav_msgs::msg::OccupancyGrid{};
    spin(25);
    return !last_.data.empty();
  }

  // may the vehicle drive there: so far ahead of the goal and to the right of it
  [[nodiscard]] bool open(const double ahead, const double right) const
  {
    const auto cell = [&](const double v, const double o) {
      return static_cast<size_t>(std::floor((v - o) / last_.info.resolution));
    };
    return last_.data.at(
             cell(lane_y - right, last_.info.origin.position.y) * last_.info.width +
             cell(goal_x + ahead, last_.info.origin.position.x)) == 0;
  }

  std::shared_ptr<rclcpp::Node> helper_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;  // (needs rclcpp::init)
  rclcpp::Publisher<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr pub_street_;
  rclcpp::Publisher<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr pub_route_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  nav_msgs::msg::OccupancyGrid last_;
};

TEST_F(TestAreaAtACustomer, openWhereTheRouteEnds)
{
  publish_route(goal_x);
  ASSERT_TRUE(map_at(goal_x - 1.0));
  EXPECT_TRUE(open(0.0, 0.0));
  EXPECT_TRUE(open(0.0, 5.0));
  EXPECT_TRUE(open(-15.8, 5.0));
  EXPECT_TRUE(open(13.8, 5.0));
  EXPECT_TRUE(open(0.0, 7.8));
  EXPECT_TRUE(open(0.0, -2.3));
  EXPECT_FALSE(open(-16.3, 5.0));
  EXPECT_FALSE(open(14.3, 5.0));
  EXPECT_FALSE(open(0.0, 8.3));
  EXPECT_FALSE(open(0.0, -2.8));
}

// the ground of the place is seen on the way to it
TEST_F(TestAreaAtACustomer, theMapBeginsOnTheWayIn)
{
  publish_route(goal_x);
  EXPECT_FALSE(map_at(goal_x - 20.0));
  EXPECT_TRUE(map_at(goal_x - 15.0));
}

TEST_F(TestAreaAtACustomer, noneWithoutARouteThatEndsThere)
{
  EXPECT_FALSE(map_at(goal_x));
  publish_route(goal_x);
  EXPECT_TRUE(map_at(goal_x));
  publish_route(goal_x + 35.0);  // the next customer
  EXPECT_FALSE(map_at(goal_x));
}

// home
TEST_F(TestAreaAtACustomer, noneWhereTheRouteEndsInARegisteredSpot)
{
  publish_street(true);
  publish_route(goal_x);
  EXPECT_FALSE(map_at(goal_x - 5.0));
}

TEST_F(TestAreaAtACustomer, theMapCanComeAfterTheRoute)
{
  publish_street(true);
  publish_route(goal_x);
  EXPECT_FALSE(map_at(goal_x - 5.0));
  publish_street(false);
  EXPECT_TRUE(map_at(goal_x - 5.0));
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

// how the vehicle stands or drives, and what its lidars send
struct Drive
{
  std::vector<std::string> lidars{"top"};  // those that send, all of them the same cloud; the others are dead
  Eigen::Isometry3d mounted{Eigen::Isometry3d::Identity()};  // where they sit on the vehicle, their clouds are in that frame
  double heading{0.0};  // [rad] of the vehicle in the map; the street does not turn with it
  double speed{0.0};    // [m/s] of the vehicle, along x of the map
  double late{0.0};     // [s] a cloud arrives so long after it was measured; 0 = before the vehicle's position is known
  double away{0.0};     // [m] the vehicle and all it measures, along x of the map
  std::function<void(const std::string &, sensor_msgs::msg::PointCloud2 &)> change;  // what one lidar sends otherwise
};

// Only over the topics, with the vehicle's own settings of the map: a street and what lies 3.2 m ahead of the vehicle
// across it, as one lidar measures it.
class TestGroundAhead : public TestCostmapGenerator
{
public:
  static constexpr double x0 = 3697.07, y0 = 73735.49, edge = 3.2;
  // closed: the planner is told so on both topics, it remembers the ground longer than the map does
  enum {
    free_ground = 0,
    closed = 1,
    not_seen = 2,
    between_two_grounds = 3,
    closed_and_called_ground = 4
  };

  void set_up_node() override { set_up_node(0.1); }

  void set_up_node(const double resolution)
  {
    auto node_options = rclcpp::NodeOptions{};
    node_options.arguments(
      {"--ros-args", "--params-file",
       ament_index_cpp::get_package_share_directory("autoware_costmap_generator") +
         "/config/costmap_generator.param.yaml",
       "-p", "grid_resolution:=" + std::to_string(resolution), "-p", "grid_length_x:=40.0", "-p",
       "grid_length_y:=40.0"});
    costmap_generator_ = std::make_shared<CostmapGenerator>(node_options);
  }

  // Returns every 4 cm, level within 1 cm, from 1.7 to 4.6 m ahead and 1.5 m to both sides. Behind the edge the ground
  // is higher by a step, from so far left on; no beam meets it so far before and behind the edge (between two rings of
  // a lidar).
  static sensor_msgs::msg::PointCloud2 street(
    const float step, const double hole, const double from_left = -10.0)
  {
    std::vector<std::array<float, 3>> points;
    for (int i = 0; i < 73; ++i) {
      for (int j = -37; j <= 37; ++j) {
        const double x = 1.7 + 0.04 * i;
        const double y = 0.04 * j;
        if (std::abs(x - edge) < hole) continue;
        const float uneven = 0.005F * static_cast<float>((i * 7 + j * 3 + 111) % 3 - 1);
        points.push_back(
          {static_cast<float>(x), static_cast<float>(y),
           uneven + (x < edge || y < from_left ? 0.0F : step)});
      }
    }
    return cloud_of(points);
  }

  static sensor_msgs::msg::PointCloud2 cloud_of(const std::vector<std::array<float, 3>> & points)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "base_link";
    sensor_msgs::PointCloud2Modifier(cloud).setPointCloud2FieldsByString(1, "xyz");
    sensor_msgs::PointCloud2Modifier(cloud).resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> p(cloud, "x");
    for (const auto & q : points) {
      for (int k = 0; k < 3; ++k) p[k] = q[k];
      ++p;
    }
    return cloud;
  }

  // both clouds in one, as the lidar steps send it: every point has a return type
  static sensor_msgs::msg::PointCloud2 with_return_types(
    const std::vector<std::pair<sensor_msgs::msg::PointCloud2, uint8_t>> & clouds)
  {
    using sensor_msgs::msg::PointField;
    sensor_msgs::msg::PointCloud2 all;
    all.header.frame_id = "base_link";
    sensor_msgs::PointCloud2Modifier modifier(all);
    modifier.setPointCloud2Fields(
      4, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32,
      "return_type", 1, PointField::UINT8);
    all.point_step = 16;  // [byte] as from the lidar drivers: the next x is aligned
    size_t size = 0;
    for (const auto & [cloud, return_type] : clouds) size += cloud.width * cloud.height;
    modifier.resize(size);
    sensor_msgs::PointCloud2Iterator<float> to(all, "x");
    sensor_msgs::PointCloud2Iterator<uint8_t> type(all, "return_type");
    for (const auto & [cloud, return_type] : clouds) {
      for (sensor_msgs::PointCloud2ConstIterator<float> p(cloud, "x"); p != p.end(); ++p) {
        for (int k = 0; k < 3; ++k) to[k] = p[k];
        *type = return_type;
        ++to;
        ++type;
      }
    }
    return all;
  }

  // the part of a cloud on one side of the vehicle, 1 = left, -1 = right, and 0.1 m of the other
  static void only_side(const int side, sensor_msgs::msg::PointCloud2 & cloud)
  {
    std::vector<std::array<float, 3>> points;
    for (sensor_msgs::PointCloud2ConstIterator<float> p(cloud, "x"); p != p.end(); ++p) {
      if (static_cast<float>(side) * p[1] > -0.1F) points.push_back({p[0], p[1], p[2]});
    }
    const auto header = cloud.header;
    cloud = cloud_of(points);
    cloud.header = header;
  }

  static void shift_stamp(const double seconds, sensor_msgs::msg::PointCloud2 & cloud)
  {
    cloud.header.stamp =
      rclcpp::Time(cloud.header.stamp) + rclcpp::Duration::from_seconds(seconds);
  }

  // what the planner reads after 1.5 s of it straight ahead of where the vehicle was first, see line()
  std::vector<int> ahead_after(const sensor_msgs::msg::PointCloud2 & cloud, const Drive & drive = {})
  {
    const auto helper = std::make_shared<rclcpp::Node>("test_ground_ahead");
    const auto name = std::string("/costmap_generator/");
    tf2_ros::StaticTransformBroadcaster static_tf(helper);
    tf2_ros::TransformBroadcaster tf(helper);
    auto mount = tf2::eigenToTransform(drive.mounted);
    mount.header.frame_id = "base_link";
    mount.child_frame_id = "lidar";
    static_tf.sendTransform(mount);
    const auto pub_map = helper->create_publisher<autoware_map_msgs::msg::LaneletMapBin>(
      name + "input/vector_map", rclcpp::QoS{1}.transient_local());
    pub_map->publish(
      autoware::test_utils::make_map_bin_msg(
        autoware::test_utils::get_absolute_path_to_lanelet_map(
          "autoware_test_utils", "overlap_map.osm"),
        5.0));
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> pubs;
    for (const auto & lidar : drive.lidars) {
      pubs[lidar] = helper->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/sensing/lidar/" + lidar + "/pointcloud", qos);
    }
    parking_map_ = nav_msgs::msg::OccupancyGrid{};
    seen_ground_ = nav_msgs::msg::OccupancyGrid{};
    const auto sub_map = helper->create_subscription<nav_msgs::msg::OccupancyGrid>(
      name + "output/occupancy_grid", 1,
      [this](const nav_msgs::msg::OccupancyGrid & g) { parking_map_ = g; });
    const auto sub_seen = helper->create_subscription<nav_msgs::msg::OccupancyGrid>(
      name + "output/seen_ground", 1,
      [this](const nav_msgs::msg::OccupancyGrid & g) { seen_ground_ = g; });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(helper);
    executor.add_node(costmap_generator_);
    std::deque<sensor_msgs::msg::PointCloud2> on_the_way;
    const auto start = helper->now();
    // by the clock, as a lidar does it, however long a cycle of the node takes here
    for (int measured = 0; (helper->now() - start).seconds() < 1.5;) {
      const auto time = helper->now();
      const double now = (time - start).seconds();
      const Eigen::Isometry3d driven =
        Eigen::Translation3d(drive.speed * now, 0.0, 0.0) *
        Eigen::AngleAxisd(drive.heading, Eigen::Vector3d::UnitZ()) * Eigen::Isometry3d::Identity();
      if (now >= 0.1 * measured) {
        ++measured;
        auto & c = on_the_way.emplace_back(cloud);
        c.header.stamp = time;
        c.header.frame_id = "lidar";
        const Eigen::Isometry3f into_lidar = (driven * drive.mounted).inverse().cast<float>();
        for (sensor_msgs::PointCloud2Iterator<float> p(c, "x"); p != p.end(); ++p) {
          const Eigen::Vector3f r = into_lidar * Eigen::Vector3f(p[0], p[1], p[2]);
          for (int k = 0; k < 3; ++k) p[k] = r[k];
        }
      }
      if (
        !on_the_way.empty() &&
        (time - on_the_way.front().header.stamp).seconds() >= drive.late) {
        for (const auto & [lidar, pub] : pubs) {
          auto c = on_the_way.front();
          if (drive.change) drive.change(lidar, c);
          pub->publish(c);
        }
        on_the_way.pop_front();
        executor.spin_some();
      }
      auto pose = tf2::eigenToTransform(
        Eigen::Isometry3d(Eigen::Translation3d(x0 + drive.away, y0, 0.0) * driven));
      pose.header.frame_id = "map";
      pose.header.stamp = time;
      pose.child_frame_id = "base_link";
      tf.sendTransform(pose);
      executor.spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(5));
    }
    return line(0.0);
  }

  // every cell of the last map on a line along x of the map, from 1.85 to 4.4 m ahead of where the vehicle was first
  // and so far left of it
  [[nodiscard]] std::vector<int> line(const double left) const
  {
    std::vector<int> cells;
    if (parking_map_.data.empty() || seen_ground_.data.size() != parking_map_.data.size()) return cells;
    const auto & info = parking_map_.info;
    const auto cell = [&](const double v, const double o) {
      return static_cast<int>(std::floor((v - o) / info.resolution));
    };
    for (double x = 1.85; x < 4.45; x += info.resolution) {
      const auto k = cell(y0 + left, info.origin.position.y) * static_cast<int>(info.width) +
                     cell(x0 + x, info.origin.position.x);
      const auto seen = seen_ground_.data.at(k);
      cells.push_back(
        parking_map_.data.at(k) != 0 ? (seen == -1 ? closed : closed_and_called_ground)
        : seen == 0                  ? free_ground
        : seen == 100                ? not_seen
        : seen == -1                 ? between_two_grounds
                                     : -1);
    }
    return cells;
  }

  static int count(const std::vector<int> & line, const int what)
  {
    return static_cast<int>(std::count(line.begin(), line.end(), what));
  }

  nav_msgs::msg::OccupancyGrid parking_map_, seen_ground_;  // the last ones that came
};

TEST_F(TestGroundAhead, levelStreetIsFree)
{
  const auto line = ahead_after(street(0.0F, 0.0));
  ASSERT_EQ(line.size(), 26ul);
  EXPECT_EQ(count(line, free_ground), 26);
}

TEST_F(TestGroundAhead, aKerbOf12CmIsClosed)
{
  const auto line = ahead_after(street(0.12F, 0.0));
  ASSERT_EQ(line.size(), 26ul);
  EXPECT_GE(count(line, closed), 1);  // at the edge
  EXPECT_EQ(std::count(line.begin(), line.begin() + 10, free_ground), 10);  // the street before it stays free
}

TEST_F(TestGroundAhead, aKerbWhoseEdgeNoBeamHasMetIsNotKnown)
{
  const auto line = ahead_after(street(0.12F, 0.15));
  ASSERT_EQ(line.size(), 26ul);
  EXPECT_GE(count(line, between_two_grounds), 1);  // the planner takes it out of what it has seen before
  EXPECT_EQ(std::count(line.begin(), line.begin() + 10, free_ground), 10);
  EXPECT_EQ(std::count(line.end() - 6, line.end(), free_ground), 6);  // the pavement itself is ground
}

// The lidar steps mark the returns that are the vehicle's own parts. As many of them in one cell as
// a step has, 0.6 m over the street as the door handle's are.
TEST_F(TestGroundAhead, itsOwnPartsAreNoStepWhatStandsThereIs)
{
  constexpr uint8_t own = autoware::pointcloud_preprocessor::own_vehicle_return_type;
  constexpr uint8_t strongest = 3;  // what the lidar drivers write
  std::vector<std::array<float, 3>> returns;
  for (int n = -2; n <= 2; ++n) {
    returns.push_back({3.18F + 0.01F * static_cast<float>(n), -0.04F, 0.6F});
  }
  const auto level = street(0.0F, 0.0);
  const auto part = cloud_of(returns);

  const auto post = ahead_after(with_return_types({{level, strongest}, {part, strongest}}));
  ASSERT_EQ(post.size(), 26ul);
  ASSERT_GE(count(post, closed), 1);

  set_up_node();
  const auto own_part = ahead_after(with_return_types({{level, strongest}, {part, own}}));
  ASSERT_EQ(own_part.size(), 26ul);
  EXPECT_EQ(count(own_part, free_ground), 26);

  set_up_node();  // the post at the very place of the own part
  EXPECT_EQ(
    ahead_after(with_return_types({{level, strongest}, {part, own}, {part, strongest}})), post);
}

// a kerb stone with the same ground before and behind it: ground lies within 0.2 m of it on both sides
TEST_F(TestGroundAhead, whatIsClosedIsNeverCalledGround)
{
  auto stone = street(0.0F, 0.0);
  for (sensor_msgs::PointCloud2Iterator<float> p(stone, "x"); p != p.end(); ++p) {
    if (std::abs(p[0] - edge) < 0.05) p[2] += 0.15F;
  }
  const auto line = ahead_after(stone);
  ASSERT_EQ(line.size(), 26ul);
  EXPECT_GE(count(line, closed), 1);
  EXPECT_EQ(count(line, closed_and_called_ground), 0);
}

TEST_F(TestGroundAhead, aMapWithLargerCellsTakesTheWorstOfWhatLiesInThem)
{
  set_up_node(0.3);
  auto line = ahead_after(street(0.12F, 0.0));
  ASSERT_EQ(line.size(), 9ul);
  EXPECT_GE(count(line, closed), 1);
  EXPECT_LE(count(line, closed), 2);
  EXPECT_EQ(std::count(line.begin(), line.begin() + 3, free_ground), 3);
  set_up_node(0.3);
  line = ahead_after(street(0.12F, 0.15));
  ASSERT_EQ(line.size(), 9ul);
  EXPECT_GE(count(line, between_two_grounds), 1);
  EXPECT_EQ(std::count(line.begin(), line.begin() + 3, free_ground), 3);
  EXPECT_EQ(line.back(), free_ground);
}

TEST_F(TestGroundAhead, aKerbOnTheLeftIsClosedOnTheLeft)
{
  const auto kerb_on_the_left = street(0.12F, 0.0, 0.0);
  ahead_after(kerb_on_the_left);
  const auto left = line(0.8);
  const auto right = line(-0.8);
  ASSERT_EQ(left.size(), 26ul);
  EXPECT_GE(count(left, closed), 1);
  EXPECT_EQ(count(right, free_ground), 26);
  // the vehicle stands askew, the street does not
  for (const double heading : {0.5, -0.5}) {
    set_up_node();
    Drive askew;
    askew.heading = heading;
    ahead_after(kerb_on_the_left, askew);
    EXPECT_EQ(line(0.8), left) << heading;
    EXPECT_EQ(line(-0.8), right) << heading;
  }
}

TEST_F(TestGroundAhead, everyCloudIsTakenInTheFrameOfItsLidar)
{
  Drive drive;
  drive.mounted = Eigen::Translation3d(0.7, 0.1, 0.8) *
                  Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()) *
                  Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()) *
                  Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitX());
  const auto line = ahead_after(street(0.12F, 0.0), drive);
  ASSERT_EQ(line.size(), 26ul);
  EXPECT_GE(count(line, closed), 1);
  EXPECT_LE(count(line, closed), 2);
  EXPECT_EQ(std::count(line.begin(), line.begin() + 10, free_ground), 10);
  EXPECT_EQ(std::count(line.end() - 6, line.end(), free_ground), 6);
}

TEST_F(TestGroundAhead, allLidarsOrOneMissing)
{
  Drive drive;
  drive.lidars = {"top", "front", "left", "right"};
  const auto all = ahead_after(street(0.12F, 0.0), drive);
  ASSERT_EQ(all.size(), 26ul);
  EXPECT_GE(count(all, closed), 1);
  set_up_node();
  drive.lidars.pop_back();
  EXPECT_EQ(ahead_after(street(0.12F, 0.0), drive), all);
}

TEST_F(TestGroundAhead, everyLidarSeesItsOwnSide)
{
  Drive drive;
  drive.change = [](const std::string & lidar, sensor_msgs::msg::PointCloud2 & cloud) {
    only_side(lidar == "left" ? 1 : -1, cloud);
  };
  drive.lidars = {"left", "right"};
  ahead_after(street(0.12F, 0.0), drive);
  ASSERT_EQ(line(0.8).size(), 26ul);
  EXPECT_GE(count(line(0.8), closed), 1);
  EXPECT_GE(count(line(-0.8), closed), 1);
  EXPECT_EQ(count(line(0.8), not_seen) + count(line(-0.8), not_seen), 0);
  set_up_node();
  drive.lidars = {"left"};
  ahead_after(street(0.12F, 0.0), drive);
  ASSERT_EQ(line(0.8).size(), 26ul);
  EXPECT_GE(count(line(0.8), closed), 1);
  EXPECT_EQ(count(line(-0.8), not_seen), 26);  // what only the dead one would see
}

TEST_F(TestGroundAhead, theKerbStaysWhereItIsWhileTheVehicleDrives)
{
  const auto standing = ahead_after(street(0.12F, 0.0));
  ASSERT_EQ(standing.size(), 26ul);
  ASSERT_GE(count(standing, closed), 1);
  for (const double late : {0.0, 0.25}) {
    set_up_node();
    Drive drive;
    drive.speed = -0.6;  // away from it, 0.9 m in all
    drive.late = late;
    EXPECT_EQ(ahead_after(street(0.12F, 0.0), drive), standing) << late;
  }
}

TEST_F(TestGroundAhead, withoutCloudsNothingIsSeenAndTheKerbStays)
{
  const auto before = ahead_after(street(0.12F, 0.0));
  ASSERT_GE(count(before, closed), 1);
  Drive silent;
  silent.lidars.clear();
  const auto after = ahead_after(street(0.12F, 0.0), silent);
  EXPECT_EQ(count(after, closed), count(before, closed));
  EXPECT_EQ(count(after, free_ground), 0);
}

TEST_F(TestGroundAhead, outsideTheParkingLotEverythingIsForgotten)
{
  ASSERT_GE(count(ahead_after(street(0.12F, 0.0)), closed), 1);
  Drive outside;
  outside.lidars.clear();
  outside.away = 10.0;
  EXPECT_TRUE(ahead_after(street(0.12F, 0.0), outside).empty());  // no map there
  Drive back;
  back.lidars.clear();
  EXPECT_EQ(count(ahead_after(street(0.12F, 0.0), back), not_seen), 26);
}

TEST_F(TestGroundAhead, cloudsThatComeLateAreTakenInToo)
{
  const auto in_time = ahead_after(street(0.12F, 0.0));
  ASSERT_GE(count(in_time, closed), 1);
  set_up_node();
  Drive drive;
  drive.late = 0.7;
  EXPECT_EQ(ahead_after(street(0.12F, 0.0), drive), in_time);
}

TEST_F(TestGroundAhead, aLidarWhoseClockIsWrongTakesNothingFromTheOthers)
{
  const auto alone = ahead_after(street(0.12F, 0.0));
  ASSERT_GE(count(alone, closed), 1);
  for (const double wrong : {-100.0, -1.2, -0.3, 0.3, 100.0}) {
    set_up_node();
    Drive drive;
    drive.lidars = {"top", "front"};
    drive.change = [&](const std::string & lidar, sensor_msgs::msg::PointCloud2 & cloud) {
      if (lidar == "front") shift_stamp(wrong, cloud);
    };
    EXPECT_EQ(ahead_after(street(0.12F, 0.0), drive), alone) << wrong;
  }
}

TEST_F(TestGroundAhead, theClockIsSetBack)
{
  const auto level = ahead_after(street(0.0F, 0.0));
  ASSERT_EQ(count(level, free_ground), 26);
  clock_was_ahead(100.0);
  EXPECT_GE(count(ahead_after(street(0.12F, 0.0)), closed), 1);
}

TEST_F(TestGroundAhead, aLidarThatCannotBePlacedTakesNoOtherWithIt)
{
  const auto alone = ahead_after(street(0.12F, 0.0));
  ASSERT_GE(count(alone, closed), 1);
  set_up_node();
  Drive drive;
  drive.lidars = {"top", "front"};
  drive.change = [](const std::string & lidar, sensor_msgs::msg::PointCloud2 & cloud) {
    if (lidar == "front") cloud.header.frame_id = "nobody_knows_where";
  };
  EXPECT_EQ(ahead_after(street(0.12F, 0.0), drive), alone);
}

TEST_F(TestGroundAhead, aCloudWithoutCoordinatesIsNoCloud)
{
  const auto alone = ahead_after(street(0.12F, 0.0));
  ASSERT_GE(count(alone, closed), 1);
  set_up_node();
  Drive drive;
  drive.lidars = {"top", "front"};
  drive.change = [](const std::string & lidar, sensor_msgs::msg::PointCloud2 & cloud) {
    if (lidar != "front") return;
    const auto header = cloud.header;
    cloud = sensor_msgs::msg::PointCloud2{};
    cloud.header = header;
  };
  std::vector<int> line;
  EXPECT_NO_THROW(line = ahead_after(street(0.12F, 0.0), drive));
  EXPECT_EQ(line, alone);
}

TEST_F(TestGroundAhead, cloudsDoNotPileUpWhileNobodyKnowsWhereTheVehicleIs)
{
  const auto helper = std::make_shared<rclcpp::Node>("test_no_position");
  const auto name = std::string("/costmap_generator/");
  activate_by_scenario();
  const auto pub_scenario = helper->create_publisher<Scenario>(name + "input/scenario", 1);
  const auto pub_map = helper->create_publisher<autoware_map_msgs::msg::LaneletMapBin>(
    name + "input/vector_map", rclcpp::QoS{1}.transient_local());
  pub_map->publish(
    autoware::test_utils::make_map_bin_msg(
      autoware::test_utils::get_absolute_path_to_lanelet_map(
        "autoware_test_utils", "overlap_map.osm"),
      5.0));
  const auto pub = helper->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/sensing/lidar/top/pointcloud", rclcpp::SensorDataQoS().keep_last(1));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(helper);
  executor.add_node(costmap_generator_);
  auto cloud = cloud_of({{2.0F, 0.0F, 0.0F}});
  Scenario scenario;
  scenario.current_scenario = Scenario::PARKING;
  scenario.activating_scenarios.push_back(Scenario::PARKING);
  for (int n = 0; n < 20; ++n) {
    pub_scenario->publish(scenario);
    cloud.header.stamp = helper->now();
    pub->publish(cloud);
    const auto next = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (std::chrono::steady_clock::now() < next) {
      executor.spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(5));
    }
  }
  EXPECT_LE(moments_waiting(), 6ul);
}
