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

// Which dots of the thinned cloud are the vehicle itself, and how long the word "it parks" counts.
// Nothing over topics here (test_downsample_own_vehicle_node.cpp has that).
// Where a cell ends is asked of the filter itself (same_cell), never of a second copy of its
// formula.

#include "autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp"
#include "autoware/pointcloud_preprocessor/downsample_filter/own_vehicle_mark.hpp"

#include <autoware/pcl_extensions/voxel_grid_nearest_centroid.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

using autoware::pointcloud_preprocessor::carry_own_vehicle_mark;
using autoware::pointcloud_preprocessor::own_vehicle_return_type;
using autoware::pointcloud_preprocessor::ParkingWord;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{
constexpr uint8_t own = own_vehicle_return_type;
constexpr uint8_t real = 3;  // what a lidar driver writes
constexpr float no_place = std::numeric_limits<float>::quiet_NaN();
constexpr std::array<float, 3> car_voxel{0.1f, 0.1f, 0.1f};
using Voxel = std::array<float, 3>;

struct Dot
{
  float x, y, z;
  uint8_t type;
};

// Where the mark stands in the dots that come in
struct Layout
{
  uint32_t step;
  uint32_t offset;
  uint8_t datatype;
  std::string field;
};
const Layout xyzirc{16, 13, PointField::UINT8, "return_type"};
const Layout xyzircaedt{32, 13, PointField::UINT8, "return_type"};

PointCloud2 cloud(
  const std::vector<Dot> & dots, const Layout & layout = xyzirc, const bool dense = true)
{
  PointCloud2 c;
  c.header.frame_id = "base_link";
  c.height = 1;
  c.width = dots.size();
  c.point_step = layout.step;
  c.row_step = c.point_step * c.width;
  c.is_dense = dense;
  const auto add = [&c](const std::string & name, const uint32_t offset, const uint8_t datatype) {
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = datatype;
    f.count = 1;
    c.fields.push_back(f);
  };
  add("x", 0, PointField::FLOAT32);
  add("y", 4, PointField::FLOAT32);
  add("z", 8, PointField::FLOAT32);
  if (!layout.field.empty()) add(layout.field, layout.offset, layout.datatype);
  c.data.assign(c.row_step, 0);
  for (size_t i = 0; i < dots.size(); ++i) {
    uint8_t * p = &c.data[i * c.point_step];
    std::memcpy(p, &dots[i].x, 4);
    std::memcpy(p + 4, &dots[i].y, 4);
    std::memcpy(p + 8, &dots[i].z, 4);
    p[layout.offset] = dots[i].type;
  }
  return c;
}

// What ApproximateDownsampleFilterComponent makes of a cloud, before anybody carries a mark
PointCloud2 thin(const PointCloud2 & input, const Voxel & voxel = car_voxel)
{
  const auto in = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::fromROSMsg(input, *in);
  pcl::PointCloud<pcl::PointXYZ> out;
  pcl::VoxelGridNearestCentroid<pcl::PointXYZ> filter;
  filter.setInputCloud(in);
  filter.setLeafSize(voxel[0], voxel[1], voxel[2]);
  filter.filter(out);
  PointCloud2 thinned;
  pcl::toROSMsg(out, thinned);
  thinned.header = input.header;
  return thinned;
}

// The judge: two dots are in one cell if the filter makes one dot of them
bool same_cell(const Dot & a, const Dot & b, const Voxel & voxel)
{
  return thin(cloud({a, b}), voxel).width == 1;
}

Dot dot_at(const PointCloud2 & c, const size_t i)
{
  Dot d{};
  const uint8_t * p = &c.data[i * c.point_step];
  std::memcpy(&d.x, p, 4);
  std::memcpy(&d.y, p + 4, 4);
  std::memcpy(&d.z, p + 8, 4);
  d.type = c.point_step > 12 ? p[12] : 0;
  return d;
}

bool has_mark_field(const PointCloud2 & c)
{
  for (const auto & f : c.fields) {
    if (f.name == "return_type") {
      return f.datatype == PointField::UINT8 && f.offset == 12 && f.count == 1;
    }
  }
  return false;
}

// The mark of the one thinned dot that stands in the cell of `where`
int mark_near(const PointCloud2 & thinned, const Dot & where, const Voxel & voxel = car_voxel)
{
  int mark = -1;
  for (size_t i = 0; i < thinned.width; ++i) {
    const auto d = dot_at(thinned, i);
    if (!same_cell(d, where, voxel)) continue;
    EXPECT_EQ(mark, -1) << "two dots in one cell";
    mark = d.type;
  }
  EXPECT_NE(mark, -1) << "no dot in this cell";
  return mark;
}

// Number, order and place of the dots, and everything else that says how to read them
void expect_same_dots(const PointCloud2 & before, const PointCloud2 & after)
{
  EXPECT_EQ(after.header, before.header);
  EXPECT_EQ(after.width, before.width);
  EXPECT_EQ(after.height, before.height);
  EXPECT_EQ(after.point_step, before.point_step);
  EXPECT_EQ(after.row_step, before.row_step);
  EXPECT_EQ(after.is_dense, before.is_dense);
  EXPECT_EQ(after.is_bigendian, before.is_bigendian);
  ASSERT_EQ(after.data.size(), before.data.size());
  ASSERT_GE(after.fields.size(), before.fields.size());
  for (size_t i = 0; i < before.fields.size(); ++i) EXPECT_EQ(after.fields[i], before.fields[i]);
  for (size_t i = 0; i < before.width; ++i) {
    ASSERT_EQ(
      std::memcmp(
        &after.data[i * after.point_step], &before.data[i * before.point_step], 3 * sizeof(float)),
      0)
      << "dot " << i << " is another one";
  }
}

PointCloud2 carried(const PointCloud2 & input, const Voxel & voxel = car_voxel)
{
  const auto before = thin(input, voxel);
  auto after = before;
  carry_own_vehicle_mark(input, voxel, after);
  expect_same_dots(before, after);
  return after;
}
}  // namespace

// ---- test 1: which cell is the vehicle itself ----

TEST(OwnVehicleMark, ACellIsOwnOnlyIfAllItsDotsAre)
{
  const Dot own_only{-0.55f, 0.05f, 0.25f, own};
  const Dot mixed{-1.55f, 0.05f, 0.25f, own};
  const Dot real_only{-2.55f, 0.05f, 0.25f, real};
  for (const auto & layout : {xyzirc, xyzircaedt}) {
    const auto out = carried(cloud(
      {own_only,
       {-0.53f, 0.03f, 0.22f, own},
       mixed,
       {-1.53f, 0.03f, 0.22f, real},
       real_only,
       {-2.53f, 0.03f, 0.22f, real}},
      layout));
    ASSERT_EQ(out.width, 3u);
    ASSERT_TRUE(has_mark_field(out)) << "no field return_type, uint8, at 12";
    EXPECT_EQ(out.fields.size(), 4u);
    EXPECT_EQ(mark_near(out, own_only), 255);
    EXPECT_EQ(mark_near(out, mixed), 0) << "one real dot in it: not the vehicle";
    EXPECT_EQ(mark_near(out, real_only), 0);
  }
}

// The dot that is put out is the one nearest to the middle. Its own mark is not the cell's
TEST(OwnVehicleMark, TheCellDecidesNotTheDotThatIsPutOut)
{
  const Dot put_out{-0.55f, 0.05f, 0.25f, own};
  const Dot elsewhere{-3.55f, 0.05f, 0.25f, own};
  const auto out = carried(cloud(
    {{-0.53f, 0.05f, 0.25f, own},
     {-0.54f, 0.05f, 0.25f, own},
     put_out,
     {-0.58f, 0.05f, 0.25f, real},
     elsewhere}));
  ASSERT_EQ(out.width, 2u);
  bool found = false;
  for (size_t i = 0; i < out.width; ++i) found = found || dot_at(out, i).x == put_out.x;
  ASSERT_TRUE(found) << "the scene is wrong: another dot was put out";
  ASSERT_TRUE(has_mark_field(out));
  EXPECT_EQ(mark_near(out, put_out), 0) << "three own dots and one real one: not the vehicle";
  EXPECT_EQ(mark_near(out, elsewhere), 255);
}

// The order of the dots in the cloud says nothing
TEST(OwnVehicleMark, TheRealDotMayComeFirstOrLast)
{
  const Dot a{-0.55f, 0.05f, 0.25f, own}, b{-0.53f, 0.03f, 0.22f, real};
  const Dot other{-3.55f, 0.05f, 0.25f, own};
  for (const auto & dots : {std::vector<Dot>{a, b, other}, std::vector<Dot>{b, a, other}}) {
    const auto out = carried(cloud(dots));
    ASSERT_TRUE(has_mark_field(out));
    EXPECT_EQ(mark_near(out, a), 0);
    EXPECT_EQ(mark_near(out, other), 255);
  }
}

// Around zero: 4 cm behind and 4 cm ahead of the axle are two cells, cutting digits off makes one
TEST(OwnVehicleMark, BehindTheAxleIsAnotherCellThanAhead)
{
  const Dot behind{-0.04f, -0.04f, 0.25f, own}, ahead{0.04f, 0.04f, 0.25f, real};
  const auto out = carried(cloud({behind, ahead}));
  ASSERT_EQ(out.width, 2u);
  ASSERT_TRUE(has_mark_field(out));
  EXPECT_EQ(mark_near(out, behind), 255);
  EXPECT_EQ(mark_near(out, ahead), 0);
}

// 3,000 dots in a small room, half of them exactly on or one step beside a cell's border. For every
// thinned dot the filter itself says who is in its cell
TEST(OwnVehicleMark, EveryCellOfAFullCloud)
{
  std::mt19937 gen(1441);
  std::uniform_real_distribution<float> anywhere(-1.0f, 1.0f);
  std::uniform_int_distribution<int> line(-10, 10), kind(0, 3), percent(0, 99);
  const auto coordinate = [&](const float leaf) {
    const float border = static_cast<float>(line(gen)) * leaf;
    switch (kind(gen)) {
      case 0:
        return border;
      case 1:
        return std::nextafter(border, percent(gen) < 50 ? -10.0f : 10.0f);
      default:
        return anywhere(gen);
    }
  };
  for (const Voxel & voxel : {car_voxel, Voxel{0.1f, 0.2f, 0.4f}}) {
    std::vector<Dot> dots;
    for (int i = 0; i < 3000; ++i) {
      const Dot d{coordinate(voxel[0]), coordinate(voxel[1]), coordinate(voxel[2]), real};
      dots.push_back(d);
      dots.back().type = percent(gen) < 70 ? own : real;
    }
    const auto out = carried(cloud(dots), voxel);
    ASSERT_TRUE(has_mark_field(out));
    size_t own_cells = 0, mixed_cells = 0;
    for (size_t i = 0; i < out.width; ++i) {
      const auto d = dot_at(out, i);
      size_t owns = 0, reals = 0;
      for (const auto & q : dots) {
        if (
          std::abs(q.x - d.x) > voxel[0] || std::abs(q.y - d.y) > voxel[1] ||
          std::abs(q.z - d.z) > voxel[2] || !same_cell(q, d, voxel)) {
          continue;
        }
        ++(q.type == own ? owns : reals);
      }
      ASSERT_GT(owns + reals, 0u);
      ASSERT_EQ(d.type, reals == 0 ? 255 : 0)
        << "dot " << i << " at " << d.x << " " << d.y << " " << d.z << ": " << owns << " own and "
        << reals << " real dots in its cell";
      own_cells += reals == 0;
      mixed_cells += owns > 0 && reals > 0;
    }
    // the scene has both kinds, many times
    EXPECT_GT(own_cells, 100u);
    EXPECT_GT(mixed_cells, 50u);
  }
}

// Byte 12 is one of four spare bytes: whatever stood there may not come out as a mark
TEST(OwnVehicleMark, EveryDotGetsItsByte)
{
  const Dot a{-0.55f, 0.05f, 0.25f, own}, b{-1.55f, 0.05f, 0.25f, real};
  const auto input = cloud({a, b});
  for (const int garbage : {0x01, 0x80, 0xFF}) {
    auto out = thin(input);
    for (size_t i = 0; i < out.width; ++i) {
      std::memset(&out.data[i * out.point_step + 12], garbage, 4);
    }
    carry_own_vehicle_mark(input, car_voxel, out);
    ASSERT_TRUE(has_mark_field(out));
    EXPECT_EQ(mark_near(out, a), 255) << "with " << garbage;
    EXPECT_EQ(mark_near(out, b), 0) << "with " << garbage;
  }
}

// Nothing to carry: the message is what it was, byte for byte, and has no field more
TEST(OwnVehicleMark, WithoutAnOwnDotNothingChanges)
{
  const std::vector<Dot> reals{{-0.55f, 0.05f, 0.25f, real}, {-1.55f, 0.05f, 0.25f, 0}};
  const std::vector<Dot> owns{{-0.55f, 0.05f, 0.25f, own}, {-1.55f, 0.05f, 0.25f, real}};
  const std::vector<std::pair<std::string, PointCloud2>> rows{
    {"no own dot", cloud(reals)},
    {"no field", cloud(owns, Layout{16, 13, PointField::UINT8, ""})},
    {"the byte belongs to another field", cloud(owns, Layout{16, 13, PointField::UINT8, "ring"})},
    {"the field is of 2 bytes", cloud(owns, Layout{16, 14, PointField::UINT16, "return_type"})},
    {"the field is signed", cloud(owns, Layout{16, 13, PointField::INT8, "return_type"})},
    {"no dot at all", cloud({})}};
  for (const auto & [name, input] : rows) {
    SCOPED_TRACE(name);
    const auto before = thin(input);
    auto after = before;
    carry_own_vehicle_mark(input, car_voxel, after);
    EXPECT_EQ(after, before);
  }
}

// A cloud that says so may hold dots without a place; the filter leaves them out
TEST(OwnVehicleMark, DotsWithoutAPlaceSayNothing)
{
  const Dot a{-0.55f, 0.05f, 0.25f, own}, b{-1.55f, 0.05f, 0.25f, real};
  const auto out = carried(cloud(
    {{no_place, 0.05f, 0.25f, real},
     a,
     {-0.55f, no_place, 0.25f, real},
     b,
     {-1.55f, 0.05f, no_place, own},
     {no_place, no_place, no_place, own}},
    xyzirc, false));
  ASSERT_EQ(out.width, 2u);
  ASSERT_TRUE(has_mark_field(out));
  EXPECT_EQ(mark_near(out, a), 255);
  EXPECT_EQ(mark_near(out, b), 0);
}

// ---- test 2: how long the word "it parks" counts ----

namespace
{
constexpr int64_t ms = 1'000'000;
constexpr int64_t t0 = 1'798'650'000'000 * ms;  // a time as the clock on the car has it
ParkingWord said(const bool parks, const int64_t stamp = t0)
{
  ParkingWord word(1000 * ms);
  word.take(stamp, parks);
  return word;
}
}  // namespace

TEST(ParkingWordAge, NeverAWordIsNo)
{
  const ParkingWord word(1000 * ms);
  EXPECT_FALSE(word.parks(t0));
  EXPECT_FALSE(word.parks(0)) << "a clock that begins at zero: no word is still no word";
}

TEST(ParkingWordAge, YesCountsForOneSecond)
{
  EXPECT_TRUE(said(true).parks(t0));
  EXPECT_TRUE(said(true).parks(t0 + 100 * ms));
  EXPECT_TRUE(said(true).parks(t0 + 1000 * ms));
  EXPECT_FALSE(said(true).parks(t0 + 1000 * ms + 1));
  EXPECT_FALSE(said(true).parks(t0 + 1100 * ms));
  EXPECT_FALSE(said(true).parks(t0 + 3600'000 * ms));
}

TEST(ParkingWordAge, TheTimeoutIsTheOneThatWasGiven)
{
  ParkingWord word(300 * ms);
  word.take(t0, true);
  EXPECT_TRUE(word.parks(t0 + 300 * ms));
  EXPECT_FALSE(word.parks(t0 + 400 * ms));
}

TEST(ParkingWordAge, TheLastWordCounts)
{
  EXPECT_FALSE(said(false).parks(t0 + 100 * ms));
  auto word = said(true);
  word.take(t0 + 100 * ms, false);
  EXPECT_FALSE(word.parks(t0 + 110 * ms)) << "yes, then no";
  word.take(t0 + 200 * ms, true);
  EXPECT_TRUE(word.parks(t0 + 210 * ms)) << "and yes again";
}

// Both stamps come from one computer: a little ahead is rounding, a lot is a clock that ran back
TEST(ParkingWordAge, AWordFromTheFuture)
{
  EXPECT_TRUE(said(true).parks(t0 - 50 * ms));
  EXPECT_TRUE(said(true).parks(t0 - 100 * ms));
  EXPECT_FALSE(said(true).parks(t0 - 100 * ms - 1));
  EXPECT_FALSE(said(true).parks(t0 - 5000 * ms));
}

// Ten words a second and one of them is lost: no cloud may flicker
TEST(ParkingWordAge, OneLostWordChangesNothing)
{
  ParkingWord word(1000 * ms);
  for (int i = 0; i < 40; ++i) {
    if (i != 17) word.take(t0 + i * 100 * ms, true);
    for (int k = 0; k < 10; ++k) {
      ASSERT_TRUE(word.parks(t0 + i * 100 * ms + k * 10 * ms)) << "word " << i << ", cloud " << k;
    }
  }
}
