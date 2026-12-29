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

// The component as the right Airy's container loads it (intra-process communication, the door
// handle's stage behind the parking gate): it takes out the handle's dots while the robot parks
// into a spot and nothing otherwise. The robot's rear edge is not its business: crop_box_filter
// marks it (return type 255), and the mark has to come through here.

#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>

#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_vehicle_msgs/msg/hazard_lights_command.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

using autoware_internal_planning_msgs::msg::Scenario;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_vehicle_msgs::msg::HazardLightsCommand;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using namespace std::chrono_literals;

namespace
{
struct Pt
{
  float x, y, z;
  uint8_t intensity;
  uint16_t channel;
  float azimuth;
  uint8_t return_type{3};
};
constexpr uint8_t kOwnVehicle = 255;  // as crop_box_filter writes it
const Pt kHandleDot{-0.50f, -0.281f, 0.578f,
                    10,     4,       -1.70f};  // on the handle's beams, weak and alone
// the robot's rear edge as recorded, with its mark, no other return near it
const Pt kEdgeDot{-0.350f, -0.365f, 0.221f, 34, 8, -2.079f, kOwnVehicle};
const Pt kPerson{-1.00f, -0.700f, 0.900f, 40, 20, -1.60f};
const Pt kRoad{-1.50f, -0.800f, 0.000f, 30, 25, -2.10f};

struct Kept
{
  uint16_t channel;
  uint8_t return_type;
  bool operator==(const Kept & other) const
  {
    return channel == other.channel && return_type == other.return_type;
  }
};
std::ostream & operator<<(std::ostream & out, const Kept & k)
{
  return out << "channel " << k.channel << " return type " << static_cast<int>(k.return_type);
}
std::vector<Kept> all_of(const std::vector<Pt> & pts)
{
  std::vector<Kept> v;
  for (const auto & p : pts) v.push_back({p.channel, p.return_type});
  return v;
}

PointCloud2 cloud_of(const std::vector<Pt> & pts, const rclcpp::Time & stamp)
{
  PointCloud2 c;
  c.header.frame_id = "base_link";
  c.header.stamp = stamp;
  const auto add = [&c](const char * name, uint32_t offset, uint8_t type) {
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    c.fields.push_back(f);
  };
  add("x", 0, PointField::FLOAT32);
  add("y", 4, PointField::FLOAT32);
  add("z", 8, PointField::FLOAT32);
  add("intensity", 12, PointField::UINT8);
  add("return_type", 13, PointField::UINT8);
  add("channel", 14, PointField::UINT16);
  add("azimuth", 16, PointField::FLOAT32);
  add("elevation", 20, PointField::FLOAT32);
  add("distance", 24, PointField::FLOAT32);
  add("time_stamp", 28, PointField::UINT32);
  c.point_step = 32;
  c.height = 1;
  c.width = pts.size();
  c.row_step = c.width * c.point_step;
  c.data.assign(c.row_step, 0);
  for (size_t k = 0; k < pts.size(); ++k) {
    uint8_t * p = c.data.data() + k * c.point_step;
    const float distance = std::hypot(pts[k].x, pts[k].y, pts[k].z);
    std::memcpy(p, &pts[k].x, 4);
    std::memcpy(p + 4, &pts[k].y, 4);
    std::memcpy(p + 8, &pts[k].z, 4);
    p[12] = pts[k].intensity;
    p[13] = pts[k].return_type;
    std::memcpy(p + 14, &pts[k].channel, 2);
    std::memcpy(p + 16, &pts[k].azimuth, 4);
    std::memcpy(p + 24, &distance, 4);
  }
  return c;
}

class HandleStageNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // what comes out of the component for a cloud with the handle's dot, the edge's dot, a person and
  // the road, once the component has heard whether the robot parks
  std::vector<Kept> kept(const std::vector<rclcpp::Parameter> & parameters, bool parking)
  {
    class_loader::ClassLoader loader(COMPONENT_LIBRARY);
    const auto factory = loader.createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<autoware::near_weak_return_filter::"
      "NearWeakReturnFilterComponent>");
    auto all =
      parameters;  // and the first stage as the Airy's launch file sets it: off (max_distance 0)
    all.insert(
      all.end(), {{"max_distance", 0.0},
                  {"max_intensity", 3},
                  {"neighbor_radius_ratio", 0.07},
                  {"max_neighbors", 10}});
    // topics of its own: nothing that runs beside this test may hear that the robot parks
    all.insert(
      all.end(), {{"handle.gate_scenario_topic", "/test_handle_stage/scenario"},
                  {"handle.gate_hazard_topic", "/test_handle_stage/hazard"},
                  {"handle.gate_odometry_topic", "/test_handle_stage/odometry"},
                  {"handle.gate_route_topic", "/test_handle_stage/route"}});
    auto options =
      rclcpp::NodeOptions().use_intra_process_comms(true).parameter_overrides(all).arguments(
        {"--ros-args", "-r", "__ns:=/test_handle_stage"});
    auto filter = factory->create_node_instance(options);
    auto world =
      std::make_shared<rclcpp::Node>("world", rclcpp::NodeOptions().use_intra_process_comms(false));
    const auto scenario = world->create_publisher<Scenario>("/test_handle_stage/scenario", 1);
    const auto hazard =
      world->create_publisher<HazardLightsCommand>("/test_handle_stage/hazard", 1);
    const auto odometry = world->create_publisher<Odometry>("/test_handle_stage/odometry", 1);
    const auto route = world->create_publisher<LaneletRoute>(
      "/test_handle_stage/route", rclcpp::QoS{1}.transient_local());
    const auto input =
      world->create_publisher<PointCloud2>("/test_handle_stage/input", rclcpp::SensorDataQoS());
    std::optional<PointCloud2> last;
    const auto output = world->create_subscription<PointCloud2>(
      "/test_handle_stage/output", rclcpp::SensorDataQoS(),
      [&last](PointCloud2::ConstSharedPtr m) { last = *m; });
    LaneletRoute r;
    r.goal_pose.position.x = 5.0;
    route->publish(r);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(filter.get_node_base_interface());
    executor.add_node(world);
    const auto connected = [&] {
      return input->get_subscription_count() > 0 && output->get_publisher_count() > 0 &&
             (!has(parameters, "handle.parking_only") ||
              (scenario->get_subscription_count() > 0 && hazard->get_subscription_count() > 0 &&
               odometry->get_subscription_count() > 0 && route->get_subscription_count() > 0));
    };
    for (int i = 0; i < 200 && !connected(); ++i) executor.spin_some(50ms), rclcpp::sleep_for(20ms);
    EXPECT_TRUE(connected());
    for (int i = 0; i < 20; ++i) {  // 1 s: every input has arrived well before the last cloud
      Scenario s;
      s.current_scenario = parking ? Scenario::PARKING : Scenario::LANEDRIVING;
      scenario->publish(s);
      HazardLightsCommand h;
      h.command = parking ? HazardLightsCommand::ENABLE : HazardLightsCommand::DISABLE;
      hazard->publish(h);
      odometry->publish(Odometry{});
      input->publish(cloud_of({kHandleDot, kEdgeDot, kPerson, kRoad}, world->now()));
      for (int j = 0; j < 5; ++j) executor.spin_some(10ms), rclcpp::sleep_for(10ms);
    }
    std::vector<Kept> points;
    EXPECT_TRUE(last.has_value());
    for (size_t k = 0; last && k < last->width; ++k) {
      const uint8_t * p = last->data.data() + k * last->point_step;
      Kept point{0, p[13]};
      std::memcpy(&point.channel, p + 14, 2);
      points.push_back(point);
    }
    return points;
  }
  static bool has(const std::vector<rclcpp::Parameter> & parameters, const std::string & name)
  {
    for (const auto & p : parameters) {
      if (p.get_name() == name) return true;
    }
    return false;
  }
  const rclcpp::Parameter handle_{"handle.enabled", true},
    parking_only_{"handle.parking_only", true};
};
}  // namespace

TEST_F(HandleStageNode, WhileParkingTheHandlesDotsGoAndNothingElse)
{
  EXPECT_EQ(kept({handle_, parking_only_}, true), all_of({kEdgeDot, kPerson, kRoad}));
}

// With the parameters as the launch files had them until 29 Dec 2026. Red on 6b070a9cc: there the
// last one took the rear edge out of the cloud for everybody, the emergency brake and the tracker
// too
TEST_F(HandleStageNode, TheRearEdgeStaysInTheCloudWithItsMark)
{
  EXPECT_EQ(
    kept({handle_, parking_only_, {"handle.rear_edge", true}}, true),
    all_of({kEdgeDot, kPerson, kRoad}));
}

TEST_F(HandleStageNode, NotParkingTheCloudPassesUnchanged)
{
  EXPECT_EQ(kept({handle_, parking_only_}, false), all_of({kHandleDot, kEdgeDot, kPerson, kRoad}));
}

TEST_F(HandleStageNode, WithoutTheParkingGateTheHandlesDotsAlwaysGo)
{
  EXPECT_EQ(kept({handle_}, false), all_of({kEdgeDot, kPerson, kRoad}));
}
