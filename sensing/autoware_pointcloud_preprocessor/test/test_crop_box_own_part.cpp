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

// The antenna on the roof in the top lidar's view and the robot's own rear right edge in the right
// lidar's. The points are recorded ones: 28 Dec 2026 15:08 to 16:13, the robot at home; a person
// right behind that edge: 23 Dec 21:09:18.

#include "autoware/pointcloud_preprocessor/crop_box_filter/crop_box_filter_node.hpp"
#include "autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp"

#include <autoware/point_types/types.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

using autoware::point_types::PointXYZIRCAEDT;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using Points = std::vector<PointXYZIRCAEDT>;

namespace
{
PointXYZIRCAEDT at(
  float x, float y, float z, uint8_t intensity, uint16_t channel, float azimuth, float elevation,
  float distance)
{
  PointXYZIRCAEDT p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = intensity;
  p.return_type = 3;
  p.channel = channel;
  p.azimuth = azimuth;
  p.elevation = elevation;
  p.distance = distance;
  return p;
}

// the false dots of 16:12:28 to :36 (the same distances are listed once)
const Points & falseDots()
{
  static const Points dots{
    at(-0.758f, 0.010f, 1.043f, 102, 11, 3.111f, -0.108f, 1.180f),   // 16:12:28.4
    at(-0.571f, 0.013f, 1.075f, 100, 11, 3.115f, -0.101f, 0.990f),   // 16:12:28.4
    at(-0.556f, 0.012f, 1.077f, 101, 11, 3.115f, -0.100f, 0.975f),   // 16:12:29.2
    at(-0.566f, 0.012f, 1.075f, 101, 11, 3.115f, -0.100f, 0.985f),   // 16:12:29.3
    at(-0.536f, 0.012f, 1.080f, 101, 11, 3.115f, -0.099f, 0.955f),   // 16:12:30.6
    at(-0.591f, 0.013f, 1.071f, 100, 11, 3.115f, -0.102f, 1.010f),   // 16:12:33.9
    at(-0.546f, 0.012f, 1.079f, 102, 11, 3.115f, -0.099f, 0.965f)};  // 16:12:35.3, :35.8, :36.2
  return dots;
}

// the wall 3 m behind, seen by the same beam in the same sweep right beside the antenna
const Points & wall()
{
  static const Points dots{
    at(-2.524f, -0.011f, 0.748f, 10, 11, 3.0980f, -0.131f, 2.970f),
    at(-2.519f, 0.002f, 0.749f, 10, 11, 3.1020f, -0.131f, 2.965f),
    at(-2.495f, 0.168f, 0.755f, 9, 11, 3.1582f, -0.131f, 2.945f),
    at(-2.499f, 0.181f, 0.754f, 11, 11, 3.1632f, -0.131f, 2.950f)};
  return dots;
}

// the rear right edge as the right lidar returned it, standing and driving off (the same distances
// are listed once)
const Points & edgeDots()
{
  static const Points dots{
    at(-0.311f, -0.359f, 0.243f, 27, 8, -2.0790f, 0.175f, 1.065f),   // 15:08:29.8
    at(-0.315f, -0.360f, 0.240f, 28, 8, -2.0790f, 0.174f, 1.070f),   // 15:08:25.3
    at(-0.318f, -0.361f, 0.236f, 15, 8, -2.0790f, 0.174f, 1.080f),   // 16:13:08.5
    at(-0.333f, -0.362f, 0.231f, 29, 8, -2.0790f, 0.174f, 1.090f),   // 15:08:28.9
    at(-0.336f, -0.363f, 0.228f, 18, 8, -2.0790f, 0.173f, 1.095f),   // 16:13:08.9
    at(-0.346f, -0.364f, 0.224f, 27, 8, -2.0790f, 0.173f, 1.105f),   // 15:08:31.3
    at(-0.350f, -0.365f, 0.221f, 29, 8, -2.0790f, 0.173f, 1.110f),   // 16:12:30.3
    at(-0.359f, -0.366f, 0.216f, 29, 8, -2.0790f, 0.173f, 1.120f),   // 16:12:32.6
    at(-0.363f, -0.366f, 0.214f, 32, 8, -2.0790f, 0.172f, 1.125f),   // 16:12:29.8
    at(-0.348f, -0.365f, 0.209f, 16, 8, -2.0790f, 0.172f, 1.135f),   // 15:09:10.1
    at(-0.376f, -0.368f, 0.207f, 27, 8, -2.0790f, 0.172f, 1.140f),   // 16:12:33.9
    at(-0.380f, -0.369f, 0.204f, 12, 8, -2.0790f, 0.172f, 1.145f),   // 16:13:09.3
    at(-0.385f, -0.369f, 0.202f, 26, 8, -2.0790f, 0.171f, 1.150f)};  // 16:12:34.6
  return dots;
}

// what the beams round it returned: the road on the same beam and on its next firing, the channel
// beside it
const Points & roundTheEdge()
{
  static const Points dots{
    at(-0.515f, -0.387f, 0.141f, 10, 8, -2.0720f, 0.167f, 1.295f),   // 15:09:11.5, the nearest road
    at(-0.533f, -0.389f, 0.131f, 16, 8, -2.0720f, 0.166f, 1.315f),   // 16:12:59.9
    at(-0.658f, -0.405f, 0.062f, 15, 8, -2.0650f, 0.163f, 1.480f),   // 15:09:10.1
    at(-0.317f, -0.383f, 0.169f, 18, 9, -2.1350f, 0.190f, 1.110f),   // 15:08:28.9
    at(-0.308f, -0.393f, 0.137f, 10, 9, -2.1280f, 0.187f, 1.185f)};  // 16:13:05.1
  return dots;
}

// a person who stands at that edge, 23 Dec 21:09:18: returns at the edge's own distance, on its
// channel and on the two beside it
const Points & person()
{
  static const Points dots{
    at(-0.369f, -0.358f, 0.379f, 146, 8, -1.9400f, 0.175f, 1.060f),
    at(-0.301f, -0.362f, 1.265f, 119, 8, -1.0740f, 0.175f, 1.055f),
    at(-0.319f, -0.366f, 1.292f, 126, 8, -1.0600f, 0.174f, 1.085f),
    at(-0.391f, -0.340f, 0.286f, 150, 7, -2.0110f, 0.150f, 1.115f),
    at(-0.419f, -0.342f, 0.299f, 179, 7, -1.9900f, 0.150f, 1.135f),
    at(-0.327f, -0.379f, 1.196f, 144, 9, -1.1430f, 0.192f, 1.050f),
    at(-0.348f, -0.383f, 1.222f, 150, 9, -1.1290f, 0.191f, 1.080f)};
  return dots;
}

PointCloud2::SharedPtr cloudOf(const Points & points, const std::vector<std::string> & without = {})
{
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "base_link";
  const auto field = [&](const std::string & name, size_t offset, uint8_t type) {
    for (const auto & w : without) {
      if (w == name) return;
    }
    PointField f;
    f.name = name;
    f.offset = static_cast<uint32_t>(offset);
    f.datatype = type;
    f.count = 1;
    cloud->fields.push_back(f);
  };
  field("x", offsetof(PointXYZIRCAEDT, x), PointField::FLOAT32);
  field("y", offsetof(PointXYZIRCAEDT, y), PointField::FLOAT32);
  field("z", offsetof(PointXYZIRCAEDT, z), PointField::FLOAT32);
  field("intensity", offsetof(PointXYZIRCAEDT, intensity), PointField::UINT8);
  field("return_type", offsetof(PointXYZIRCAEDT, return_type), PointField::UINT8);
  field("channel", offsetof(PointXYZIRCAEDT, channel), PointField::UINT16);
  field("azimuth", offsetof(PointXYZIRCAEDT, azimuth), PointField::FLOAT32);
  field("elevation", offsetof(PointXYZIRCAEDT, elevation), PointField::FLOAT32);
  field("distance", offsetof(PointXYZIRCAEDT, distance), PointField::FLOAT32);
  field("time_stamp", offsetof(PointXYZIRCAEDT, time_stamp), PointField::UINT32);
  cloud->height = 1;
  cloud->width = static_cast<uint32_t>(points.size());
  cloud->point_step = sizeof(PointXYZIRCAEDT);
  cloud->row_step = cloud->width * cloud->point_step;
  cloud->is_dense = true;
  cloud->data.resize(cloud->row_step);
  std::memcpy(cloud->data.data(), points.data(), cloud->data.size());
  return cloud;
}

class Step : public autoware::pointcloud_preprocessor::CropBoxFilterComponent
{
public:
  using CropBoxFilterComponent::CropBoxFilterComponent;
  Points operator()(
    const PointCloud2::SharedPtr & in,
    const autoware::pointcloud_preprocessor::TransformInfo & transform =
      autoware::pointcloud_preprocessor::TransformInfo())
  {
    PointCloud2 out;
    faster_filter(in, nullptr, out, transform);
    Points points(out.width);
    std::memcpy(points.data(), out.data.data(), out.data.size());
    return points;
  }
};

// the car's box round the robot (crop_box_filter_self.param.yaml)
rclcpp::NodeOptions box()
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("input_frame", "base_link");
  options.append_parameter_override("output_frame", "base_link");
  options.append_parameter_override("negative", true);
  options.append_parameter_override("min_x", -0.3);
  options.append_parameter_override("max_x", 1.6);
  options.append_parameter_override("min_y", -0.55);
  options.append_parameter_override("max_y", 0.55);
  options.append_parameter_override("min_z", -0.1);
  options.append_parameter_override("max_z", 1.5);
  return options;
}

// the antenna as the top lidar's instance is told of it (top_lidar_own_part.param.yaml)
rclcpp::NodeOptions boxAndAntenna()
{
  auto options = box();
  options.append_parameter_override("own_part.channel", std::vector<int64_t>{0, 15});
  options.append_parameter_override("own_part.azimuth", std::vector<double>{3.1045, 3.156});
  options.append_parameter_override("own_part.distance", std::vector<double>{0.90, 1.25});
  return options;
}

// the rear right edge as the right lidar's instance is told of it (right_lidar_own_part.param.yaml)
rclcpp::NodeOptions boxAndEdge()
{
  auto options = box();
  options.append_parameter_override("own_part.channel", std::vector<int64_t>{8, 8});
  options.append_parameter_override("own_part.azimuth", std::vector<double>{4.1932, 4.2077});
  options.append_parameter_override("own_part.distance", std::vector<double>{1.04, 1.1575});
  return options;
}

constexpr uint8_t own = autoware::pointcloud_preprocessor::own_vehicle_return_type;

// the same points, those of the part with the mark and nothing else changed
Points marked(Points points)
{
  for (auto & p : points) p.return_type = own;
  return points;
}

void expectSameBytes(const Points & is, const Points & should)
{
  ASSERT_EQ(is.size(), should.size());
  for (size_t i = 0; i < is.size(); ++i) {
    EXPECT_EQ(std::memcmp(&is[i], &should[i], sizeof(PointXYZIRCAEDT)), 0) << "point " << i;
  }
}

Points together(std::initializer_list<Points> parts)
{
  Points all;
  for (const auto & part : parts) all.insert(all.end(), part.begin(), part.end());
  return all;
}

// one point through the step: it has to come out; true = with the mark
bool isMarked(Step & step, const PointXYZIRCAEDT & p)
{
  const auto out = step(cloudOf({p}));
  EXPECT_EQ(out.size(), 1u);
  return !out.empty() && out[0].return_type == own;
}

class OwnPart : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};
}  // namespace

TEST_F(OwnPart, TheAntennasDotsStayAndAreMarkedTheWallInTheSameSweepIsNot)
{
  Step step(boxAndAntenna());
  expectSameBytes(
    step(cloudOf(together({falseDots(), wall()}))), together({marked(falseDots()), wall()}));
}

TEST_F(OwnPart, TheRearEdgeStaysAndIsMarkedWhatIsRoundItIsNot)
{
  Step step(boxAndEdge());
  expectSameBytes(
    step(cloudOf(together({edgeDots(), roundTheEdge(), person()}))),
    together({marked(edgeDots()), roundTheEdge(), person()}));
}

TEST_F(OwnPart, WhatIsBesideNearerFartherOrOnAnotherBeamIsNotMarked)
{
  Step step(boxAndAntenna());
  auto change = [&](auto set) {
    auto p = falseDots()[2];
    set(p);
    return isMarked(step, p);
  };
  EXPECT_FALSE(
    change([](auto & p) { p.azimuth = 3.102f; }));  // the next firing beside the antenna, right
  EXPECT_FALSE(
    change([](auto & p) { p.azimuth = 3.157f; }));  // and left: the first one that gets past it
  EXPECT_FALSE(change([](auto & p) { p.azimuth = -3.110f; }));  // 3.173 written the other way round
  EXPECT_FALSE(change([](auto & p) { p.distance = 0.89f; }));
  EXPECT_FALSE(change([](auto & p) { p.distance = 1.26f; }));
  EXPECT_FALSE(change([](auto & p) { p.channel = 16; }));
  // and inside, also where the lidar counts on past half a turn
  EXPECT_TRUE(change([](auto & p) { p.azimuth = 3.150f; }));
  EXPECT_TRUE(change([](auto & p) { p.azimuth = 3.150f - 2.0f * static_cast<float>(M_PI); }));
}

TEST_F(OwnPart, OnlyTheEdgesOneFiringUpToWhereTheGroundFilterTakesOver)
{
  Step step(boxAndEdge());
  auto change = [&](auto set) {
    auto p = edgeDots()[6];
    set(p);
    return isMarked(step, p);
  };
  EXPECT_FALSE(change([](auto & p) { p.channel = 7; }));
  EXPECT_FALSE(change([](auto & p) { p.channel = 9; }));
  EXPECT_FALSE(change([](auto & p) { p.azimuth = -2.093f; }));
  EXPECT_FALSE(
    change([](auto & p) { p.azimuth = -2.065f; }));  // the firing that always reaches the road
  EXPECT_FALSE(change([](auto & p) {
    p.azimuth = -2.072f;
  }));  // the next firing never returned the edge at this distance
  EXPECT_FALSE(change([](auto & p) { p.distance = 1.035f; }));
  EXPECT_FALSE(change([](auto & p) {
    p.distance = 1.1600001f;
  }));  // as the lidar writes it: the ground filter takes it
  EXPECT_TRUE(
    change([](auto & p) { p.distance = 1.155f; }));  // the last step of 5 mm that is 0.2 m high
  EXPECT_TRUE(change(
    [](auto & p) { p.azimuth = -2.080f; }));  // the edge's own firing, a little off its usual place
}

TEST_F(OwnPart, TheLimitsThemselvesBelongToThePart)
{
  auto options = box();
  options.append_parameter_override("own_part.channel", std::vector<int64_t>{3, 15});
  options.append_parameter_override("own_part.azimuth", std::vector<double>{3.0, 3.25});
  options.append_parameter_override("own_part.distance", std::vector<double>{0.75, 1.25});
  Step step(options);
  auto is_own = [&](uint16_t channel, float azimuth, float distance) {
    return isMarked(step, at(-0.55f, 0.0f, 1.0f, 100, channel, azimuth, 0.0f, distance));
  };
  EXPECT_TRUE(is_own(3, 3.1f, 1.0f));
  EXPECT_TRUE(is_own(15, 3.1f, 1.0f));
  EXPECT_FALSE(is_own(2, 3.1f, 1.0f));
  EXPECT_FALSE(is_own(16, 3.1f, 1.0f));
  EXPECT_TRUE(is_own(9, 3.0f, 1.0f));
  EXPECT_TRUE(is_own(9, 3.25f, 1.0f));
  EXPECT_FALSE(is_own(9, 2.999f, 1.0f));
  EXPECT_FALSE(is_own(9, 3.251f, 1.0f));
  EXPECT_TRUE(is_own(9, 3.1f, 0.75f));
  EXPECT_TRUE(is_own(9, 3.1f, 1.25f));
  EXPECT_FALSE(is_own(9, 3.1f, 0.745f));
  EXPECT_FALSE(is_own(9, 3.1f, 1.255f));
  EXPECT_FALSE(is_own(9, std::nanf(""), 1.0f));  // what is not known to be the part is not marked
  EXPECT_FALSE(is_own(9, 3.1f, std::nanf("")));
}

// on the car the cloud comes in the lidar's frame and the step moves it into base_link
TEST_F(OwnPart, TheLidarsOwnFieldsCountAlsoWhenTheCloudIsMoved)
{
  autoware::pointcloud_preprocessor::TransformInfo mounting;
  mounting.need_transform = true;
  mounting.eigen_transform(0, 3) = 0.429f;
  mounting.eigen_transform(2, 3) = 1.127f;
  const auto should = together({marked(falseDots()), wall()});
  auto sweep = together({falseDots(), wall()});
  for (auto & p : sweep) {
    p.x -= 0.429f;
    p.z -= 1.127f;
  }
  Step step(boxAndAntenna());
  const auto out = step(cloudOf(sweep), mounting);
  ASSERT_EQ(out.size(), should.size());
  for (size_t i = 0; i < out.size(); ++i) {
    EXPECT_NEAR(out[i].x, should[i].x, 1e-5);
    EXPECT_NEAR(out[i].z, should[i].z, 1e-5);
    EXPECT_EQ(out[i].distance, should[i].distance);
    EXPECT_EQ(out[i].return_type, should[i].return_type);
  }
}

TEST_F(OwnPart, TheBoxDecidesAloneWhatLeavesTheCloud)
{
  auto options = boxAndAntenna();
  options.append_parameter_override("negative", false);
  options.append_parameter_override("min_x", -3.0);
  Step step(options);
  const Points inside{wall()[1]};
  const Points outside{at(5.0f, 0.0f, 1.0f, 10, 11, 0.0f, 0.0f, 4.6f)};
  expectSameBytes(
    step(cloudOf(together({falseDots(), inside, outside}))),
    together({marked(falseDots()), inside}));
}

TEST_F(OwnPart, ThePartCannotBeChangedWhileItRuns)
{
  Step step(boxAndAntenna());
  EXPECT_FALSE(
    step.set_parameter(rclcpp::Parameter("own_part.distance", std::vector<double>{0.0, 100.0}))
      .successful);
  expectSameBytes(step(cloudOf(wall())), wall());
}

TEST_F(OwnPart, WithoutAPartTheStepIsTheBoxAlone)
{
  Step step(box());
  const Points on_the_robot{at(0.5f, 0.0f, 1.0f, 10, 11, 0.0f, 0.0f, 0.1f)};
  const auto sweep = together({falseDots(), edgeDots(), wall()});
  Points should;  // the box takes what stands in it,
  for (const auto & p : sweep) {
    if (!(p.x > -0.3f && p.x < 1.6f && p.y > -0.55f && p.y < 0.55f && p.z > -0.1f && p.z < 1.5f))
      should.push_back(p);
  }
  expectSameBytes(step(cloudOf(together({sweep, on_the_robot}))), should);
}

TEST_F(OwnPart, ACloudWithoutTheFieldsComesOutAsItIs)
{
  Step step(boxAndAntenna());
  expectSameBytes(step(cloudOf(falseDots(), {"azimuth"})), falseDots());
  expectSameBytes(step(cloudOf(falseDots(), {"return_type"})), falseDots());
}

TEST_F(OwnPart, HalfADescriptionIsRefused)
{
  const std::vector<int64_t> channel{0, 15};
  const std::vector<double> azimuth{3.1045, 3.156}, distance{0.90, 1.25};
  auto options = [&](const auto & c, const auto & a, const auto & d) {
    auto o = box();
    o.append_parameter_override("own_part.channel", c);
    o.append_parameter_override("own_part.azimuth", a);
    o.append_parameter_override("own_part.distance", d);
    return o;
  };
  auto two = box();
  two.append_parameter_override("own_part.channel", channel);
  two.append_parameter_override("own_part.azimuth", azimuth);
  EXPECT_THROW(Step{two}, std::invalid_argument);
  EXPECT_THROW(
    Step{options(std::vector<int64_t>{15, 0}, azimuth, distance)}, std::invalid_argument);
  EXPECT_THROW(Step{options(channel, std::vector<double>{3.1}, distance)}, std::invalid_argument);
  EXPECT_THROW(
    Step{options(channel, azimuth, std::vector<double>{-0.1, 1.25})}, std::invalid_argument);
  EXPECT_THROW(
    Step{options(channel, azimuth, std::vector<double>{0.9, std::nan("")})}, std::invalid_argument);
  EXPECT_NO_THROW(Step{options(channel, azimuth, distance)});
}
