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

// The component as a lidar's container loads it (intra-process communication). The robot's own
// parts, its door handle and its rear edge, are not its business: crop_box_filter marks them (return
// type 255), and the points and their marks have to come through here.

#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>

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
// a dot of the door handle and the robot's rear edge as recorded, with their marks: weak and alone,
// no other return near them
const Pt kHandleDot{-0.50f, -0.281f, 0.578f, 10, 2, -1.70f, kOwnVehicle};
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

class OwnMarksNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // what comes out of the component for a cloud with both own parts, a person and the road
  std::vector<Kept> kept(std::vector<rclcpp::Parameter> parameters)
  {
    class_loader::ClassLoader loader(COMPONENT_LIBRARY);
    const auto factory = loader.createInstance<rclcpp_components::NodeFactory>(
      "rclcpp_components::NodeFactoryTemplate<autoware::near_weak_return_filter::"
      "NearWeakReturnFilterComponent>");
    // the first stage as the Airy's launch file sets it: off (max_distance 0)
    parameters.insert(
      parameters.end(), {{"max_distance", 0.0},
                         {"max_intensity", 3},
                         {"neighbor_radius_ratio", 0.07},
                         {"max_neighbors", 10}});
    auto options =
      rclcpp::NodeOptions().use_intra_process_comms(true).parameter_overrides(parameters).arguments(
        {"--ros-args", "-r", "__ns:=/test_own_marks"});
    auto filter = factory->create_node_instance(options);
    auto world =
      std::make_shared<rclcpp::Node>("world", rclcpp::NodeOptions().use_intra_process_comms(false));
    const auto input =
      world->create_publisher<PointCloud2>("/test_own_marks/input", rclcpp::SensorDataQoS());
    std::optional<PointCloud2> last;
    const auto output = world->create_subscription<PointCloud2>(
      "/test_own_marks/output", rclcpp::SensorDataQoS(),
      [&last](PointCloud2::ConstSharedPtr m) { last = *m; });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(filter.get_node_base_interface());
    executor.add_node(world);
    const auto connected = [&] {
      return input->get_subscription_count() > 0 && output->get_publisher_count() > 0;
    };
    for (int i = 0; i < 200 && !connected(); ++i) executor.spin_some(50ms), rclcpp::sleep_for(20ms);
    EXPECT_TRUE(connected());
    for (int i = 0; i < 20 && !last; ++i) {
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
};
}  // namespace

// The right Airy without and with its dust stage
TEST_F(OwnMarksNode, TheRobotsOwnPartsStayInTheCloudWithTheirMarks)
{
  EXPECT_EQ(kept({}), all_of({kHandleDot, kEdgeDot, kPerson, kRoad}));
  EXPECT_EQ(
    kept({{"dust.enabled", true}, {"dust.follow", true}}),
    all_of({kHandleDot, kEdgeDot, kPerson, kRoad}));
}

// Parameters of the rule that took the handle's dots and the rear edge out of the cloud for everybody
// (until 30 Dec 2026): an old launch file that still sets them changes nothing any more
TEST_F(OwnMarksNode, TheOldRulesParametersTakeNothingOut)
{
  EXPECT_EQ(
    kept({{"handle.enabled", true}, {"handle.rear_edge", true}}),
    all_of({kHandleDot, kEdgeDot, kPerson, kRoad}));
}
