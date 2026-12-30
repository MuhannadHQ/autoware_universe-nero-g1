// Copyright 2026 Nero (Ahmed Alqurashi)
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

// The thinning as it runs on the vehicle, only over the topics: the vehicle's own dots keep their
// mark while somebody says "it parks", and at no other time.
// A row that expects today's cloud first shows that the node listens to the word at all.

#include "autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp"
#include "autoware/pointcloud_preprocessor/downsample_filter/approximate_downsample_filter_node.hpp"

#include <autoware/pcl_extensions/voxel_grid_nearest_centroid.hpp>
#include <autoware/point_types/types.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_debug_msgs/msg/bool_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>
#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

using autoware::point_types::PointXYZIRC;
using autoware::pointcloud_preprocessor::ApproximateDownsampleFilterComponent;
using autoware::pointcloud_preprocessor::own_vehicle_return_type;
using autoware_internal_debug_msgs::msg::BoolStamped;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{
constexpr float leaf = 0.1f;  // [m] as on the vehicle

// Three cells: only own dots (x -0.55), own and real (x -1.55), only a real one (x -2.55)
PointCloud2 scene(const rclcpp::Time & stamp)
{
  const auto dot = [](const float x, const float y, const uint8_t type) {
    PointXYZIRC p;
    p.x = x;
    p.y = y;
    p.z = 0.25f;
    p.return_type = type;
    return p;
  };
  const std::vector<PointXYZIRC> dots{
    dot(-0.55f, 0.05f, own_vehicle_return_type), dot(-0.53f, 0.03f, own_vehicle_return_type),
    dot(-1.55f, 0.05f, own_vehicle_return_type), dot(-1.53f, 0.03f, 3), dot(-2.55f, 0.05f, 3)};
  PointCloud2 c;
  c.header.frame_id = "base_link";
  c.header.stamp = stamp;
  c.height = 1;
  c.width = dots.size();
  c.point_step = sizeof(PointXYZIRC);
  c.row_step = c.point_step * c.width;
  c.is_dense = true;
  const auto add = [&c](const std::string & name, const size_t offset, const uint8_t datatype) {
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = datatype;
    f.count = 1;
    c.fields.push_back(f);
  };
  add("x", offsetof(PointXYZIRC, x), PointField::FLOAT32);
  add("y", offsetof(PointXYZIRC, y), PointField::FLOAT32);
  add("z", offsetof(PointXYZIRC, z), PointField::FLOAT32);
  add("intensity", offsetof(PointXYZIRC, intensity), PointField::UINT8);
  add("return_type", offsetof(PointXYZIRC, return_type), PointField::UINT8);
  add("channel", offsetof(PointXYZIRC, channel), PointField::UINT16);
  c.data.resize(c.row_step);
  std::memcpy(c.data.data(), dots.data(), c.row_step);
  return c;
}

// What comes out today
PointCloud2 today(const PointCloud2 & input)
{
  const auto in = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::fromROSMsg(input, *in);
  pcl::PointCloud<pcl::PointXYZ> out;
  pcl::VoxelGridNearestCentroid<pcl::PointXYZ> filter;
  filter.setInputCloud(in);
  filter.setLeafSize(leaf, leaf, leaf);
  filter.filter(out);
  PointCloud2 thinned;
  pcl::toROSMsg(out, thinned);
  thinned.header = input.header;
  return thinned;
}

bool carries_mark(const PointCloud2 & c)
{
  for (const auto & f : c.fields) {
    if (f.name == "return_type") return true;
  }
  return false;
}
}  // namespace

class ThinningWhileParking : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }

  void start(const std::optional<double> word_timeout = std::nullopt)
  {
    const std::string ns = "/own_vehicle_" + std::to_string(getpid());
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    for (const std::string axis : {"x", "y", "z"}) {
      options.append_parameter_override("voxel_size_" + axis, static_cast<double>(leaf));
    }
    if (word_timeout) options.append_parameter_override("own_vehicle_word_timeout", *word_timeout);
    node_ = std::make_shared<ApproximateDownsampleFilterComponent>(options);
    helper_ = std::make_shared<rclcpp::Node>("vehicle", ns);
    cloud_pub_ = helper_->create_publisher<PointCloud2>("input", rclcpp::SensorDataQoS());
    word_pub_ = helper_->create_publisher<BoolStamped>(
      std::string(node_->get_name()) + "/input/is_parking_move", 1);
    out_sub_ = helper_->create_subscription<PointCloud2>(
      "output", rclcpp::SensorDataQoS(), [this](const PointCloud2 & c) { out_ = c; });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(helper_);
    ASSERT_TRUE(spin_until(
      10.0,
      [this]() {
        return cloud_pub_->get_subscription_count() > 0 && out_sub_->get_publisher_count() > 0;
      }))
      << "the thinning did not come up";
  }

  void TearDown() override
  {
    executor_ = nullptr;
    node_ = nullptr;
    helper_ = nullptr;
    rclcpp::shutdown();
  }

  template <class F>
  bool spin_until(const double seconds, const F & done)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      executor_->spin_some(std::chrono::milliseconds(20));
      if (done()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return done();
  }
  void spin(const double seconds)
  {
    spin_until(seconds, []() { return false; });
  }

  void say(const bool parks, const double age = 0.0)
  {
    BoolStamped word;
    word.stamp = helper_->now() - rclcpp::Duration::from_seconds(age);
    word.data = parks;
    word_pub_->publish(word);
    spin(0.1);
  }

  // One cloud through the thinning
  void thin()
  {
    in_ = scene(helper_->now());
    out_.reset();
    cloud_pub_->publish(in_);
    spin_until(5.0, [this]() { return out_.has_value(); });
    ASSERT_TRUE(out_.has_value()) << "no cloud came out";
  }

  // The control of every row that expects today's cloud
  bool listens()
  {
    for (int i = 0; i < 10; ++i) {
      say(true);
      thin();
      if (out_ && carries_mark(*out_)) return true;
    }
    return false;
  }
  void expect_as_today(const std::string & when)
  {
    thin();
    ASSERT_TRUE(out_.has_value());
    EXPECT_EQ(*out_, today(in_)) << when << ": not today's cloud, byte for byte";
  }

  std::shared_ptr<ApproximateDownsampleFilterComponent> node_;
  rclcpp::Node::SharedPtr helper_;
  rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<BoolStamped>::SharedPtr word_pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr out_sub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  PointCloud2 in_;
  std::optional<PointCloud2> out_;
};

// Green before the rule and after it: this row holds the door shut
TEST_F(ThinningWhileParking, NeverAWordIsToday)
{
  start();
  for (int i = 0; i < 3; ++i) expect_as_today("never a word");
}

TEST_F(ThinningWhileParking, ItParksAndTheMarkComesThrough)
{
  start();
  ASSERT_TRUE(listens()) << "it parks, and no field return_type comes out";
  const auto before = today(in_);
  ASSERT_EQ(out_->width, before.width);
  ASSERT_EQ(out_->point_step, before.point_step);
  EXPECT_EQ(out_->header, before.header);
  ASSERT_EQ(out_->fields.size(), before.fields.size() + 1);
  EXPECT_EQ(out_->fields.back().name, "return_type");
  EXPECT_EQ(out_->fields.back().offset, 12u);
  EXPECT_EQ(out_->fields.back().datatype, PointField::UINT8);
  for (size_t i = 0; i < before.width; ++i) {
    const uint8_t * p = &out_->data[i * out_->point_step];
    EXPECT_EQ(std::memcmp(p, &before.data[i * before.point_step], 12), 0) << "dot " << i;
    float x = 0.0f;
    std::memcpy(&x, p, 4);
    EXPECT_EQ(p[12], x > -1.0f ? 255 : 0) << "the dot at x " << x;
  }
}

TEST_F(ThinningWhileParking, ItDoesNotParkAndTheCloudIsToday)
{
  start();
  ASSERT_TRUE(listens()) << "it parks, and no field return_type comes out";
  say(false);
  expect_as_today("it does not park");
  EXPECT_TRUE(listens()) << "it parks again";
}

TEST_F(ThinningWhileParking, AnOldWordAndOneFromTheFutureAreToday)
{
  start();
  ASSERT_TRUE(listens()) << "it parks, and no field return_type comes out";
  say(true, 1.5);
  expect_as_today("the word is 1.5 s old");
  ASSERT_TRUE(listens());
  say(true, -5.0);
  expect_as_today("the word is 5 s ahead: the clock ran back");
}

TEST_F(ThinningWhileParking, WhenTheWordStopsItIsTodayAfterOneSecond)
{
  start();
  ASSERT_TRUE(listens()) << "it parks, and no field return_type comes out";
  spin(1.2);
  expect_as_today("no word for 1.2 s");
}

TEST_F(ThinningWhileParking, TheTimeoutIsAParameter)
{
  start(5.0);
  say(true, 3.0);
  thin();
  ASSERT_TRUE(out_.has_value());
  EXPECT_TRUE(carries_mark(*out_)) << "the word is 3 s old and may be 5 s old";
}
