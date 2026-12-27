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

#include "autoware/near_weak_return_filter/near_weak_return_filter.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

using autoware::near_weak_return_filter::find_dropped;
using autoware::near_weak_return_filter::Params;
using autoware::near_weak_return_filter::remove_points;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{
struct Pt
{
  float x, y, z;
  uint8_t i;
};

// x y z intensity return_type channel(2) azimuth elevation distance time_stamp: the E1R's PointXYZIRCAEDT layout
PointCloud2 make_cloud(const std::vector<Pt> & pts)
{
  PointCloud2 c;
  auto add = [&](const char * n, uint32_t off, uint8_t t) {
    PointField f;
    f.name = n;
    f.offset = off;
    f.datatype = t;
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
    uint8_t * p = c.data.data() + k * 32;
    const float d = std::sqrt(pts[k].x * pts[k].x + pts[k].y * pts[k].y + pts[k].z * pts[k].z);
    std::memcpy(p, &pts[k].x, 4);
    std::memcpy(p + 4, &pts[k].y, 4);
    std::memcpy(p + 8, &pts[k].z, 4);
    p[12] = pts[k].i;
    std::memcpy(p + 24, &d, 4);
  }
  return c;
}

// a surface patch at range r: rows / cols on a 0.625 deg grid, all with intensity i
std::vector<Pt> patch(double r, int rows, int cols, uint8_t i)
{
  std::vector<Pt> v;
  const double step = 0.625 * M_PI / 180.0;
  for (int a = 0; a < cols; ++a)
    for (int e = 0; e < rows; ++e) {
      const double az = a * step, el = e * step;
      v.push_back(
        {static_cast<float>(r * std::cos(el) * std::cos(az)),
         static_cast<float>(r * std::cos(el) * std::sin(az)), static_cast<float>(r * std::sin(el)), i});
    }
  return v;
}
}  // namespace

TEST(NearWeakReturnFilter, DropsIsolatedWeakNearReturns)
{
  // scattered weak returns (dust): ~5 pixels apart
  std::vector<Pt> pts;
  for (int k = 0; k < 20; ++k) pts.push_back({0.8f + 0.01f * (k % 3), -0.4f + 0.04f * k, 0.1f, 2});
  const auto drop = find_dropped(make_cloud(pts), Params{});
  ASSERT_TRUE(drop.has_value());
  for (bool b : *drop) EXPECT_TRUE(b);
}

TEST(NearWeakReturnFilter, KeepsBlackSurface)
{
  // a black surface (intensity 1) at 1.0 m returns in every pixel: never dropped, edges and corners included
  const auto pts = patch(1.0, 6, 6, 1);
  const auto drop = find_dropped(make_cloud(pts), Params{});
  ASSERT_TRUE(drop.has_value());
  for (bool b : *drop) EXPECT_FALSE(b);
}

TEST(NearWeakReturnFilter, KeepsFarAndBright)
{
  std::vector<Pt> pts = {{2.0f, 0.0f, 0.1f, 1}, {0.8f, 0.0f, 0.1f, 4}, {1.49f, 0.0f, 0.0f, 3}};
  const auto drop = find_dropped(make_cloud(pts), Params{});
  ASSERT_TRUE(drop.has_value());
  EXPECT_FALSE((*drop)[0]);  // beyond max_distance
  EXPECT_FALSE((*drop)[1]);  // brighter than max_intensity
  EXPECT_TRUE((*drop)[2]);   // near, weak, alone
}

TEST(NearWeakReturnFilter, RemovePointsKeepsBytesAndOrder)
{
  const auto c = make_cloud({{0.5f, 0, 0, 1}, {3.0f, 0, 0, 9}, {0.6f, 0, 0, 2}, {4.0f, 0, 0, 7}});
  const auto out = remove_points(c, {true, false, true, false});
  ASSERT_EQ(out.width, 2u);
  EXPECT_EQ(0, std::memcmp(out.data.data(), c.data.data() + 32, 32));
  EXPECT_EQ(0, std::memcmp(out.data.data() + 32, c.data.data() + 96, 32));
}

TEST(NearWeakReturnFilter, MissingDistanceFieldIsNotFiltered)
{
  auto c = make_cloud({{0.5f, 0, 0, 1}});
  c.fields.pop_back();
  c.fields.pop_back();  // drop time_stamp and distance
  EXPECT_FALSE(find_dropped(c, Params{}).has_value());
}

TEST(NearWeakReturnFilter, EmptyCloud)
{
  const auto c = make_cloud({});
  const auto drop = find_dropped(c, Params{});
  ASSERT_TRUE(drop.has_value());
  EXPECT_TRUE(drop->empty());
  EXPECT_EQ(remove_points(c, *drop).width, 0u);
}

// [nero 2026-11-05 AEBD2] the dust stage
namespace
{
using autoware::near_weak_return_filter::DustParams;
using autoware::near_weak_return_filter::DustStage;
using autoware::near_weak_return_filter::DustStats;

struct Ret
{
  double az, el, d;
  uint8_t i;
};

// returns in base_link from an E1R at (1.19, 0, 0.16) looking along +x: azimuth / elevation / distance as the driver
// writes them (the sensor frame's azimuth = atan2(-y, x))
PointCloud2 e1r_cloud(const std::vector<Ret> & rs)
{
  std::vector<Pt> pts;
  for (const auto & r : rs) {
    const double ux = std::cos(r.el) * std::cos(r.az), uy = -std::cos(r.el) * std::sin(r.az), uz = std::sin(r.el);
    pts.push_back({static_cast<float>(1.19 + r.d * ux), static_cast<float>(r.d * uy), static_cast<float>(0.16 + r.d * uz), r.i});
  }
  auto c = make_cloud(pts);
  for (size_t k = 0; k < rs.size(); ++k) {
    uint8_t * p = c.data.data() + k * 32;
    const float az = rs[k].az, el = rs[k].el, d = rs[k].d;
    std::memcpy(p + 16, &az, 4);
    std::memcpy(p + 20, &el, 4);
    std::memcpy(p + 24, &d, 4);
  }
  return c;
}

uint32_t lcg_state = 12345;
double rnd()
{
  lcg_state = lcg_state * 1664525u + 1013904223u;
  return (lcg_state >> 8) / 16777216.0;
}

// a dust volume: n returns on random pixels of a 0.01 rad grid, at random ranges 0.7-1.6 m, intensity 2
std::vector<Ret> dust(int n)
{
  std::vector<Ret> v;
  for (int k = 0; k < n; ++k) {
    const double az = std::round((rnd() - 0.5) * 60.0) * 0.01, el = std::round(rnd() * 20.0) * 0.01;
    v.push_back({az, el, 0.7 + 0.9 * rnd(), 2});
  }
  return v;
}

// a black wall facing the sensor at range r: every pixel of a 0.01 rad grid
std::vector<Ret> wall(double r, double az0, double az1, double el0, double el1, uint8_t i)
{
  std::vector<Ret> v;
  for (double az = az0; az <= az1 + 1e-9; az += 0.01)
    for (double el = el0; el <= el1 + 1e-9; el += 0.01) v.push_back({az, el, r / (std::cos(az) * std::cos(el)), i});
  return v;
}

size_t count_drops(const std::optional<std::vector<bool>> & d, size_t from, size_t to)
{
  size_t n = 0;
  for (size_t k = from; k < to; ++k) n += (*d)[k] ? 1 : 0;
  return n;
}
}  // namespace

TEST(NearDustStage, EmptyCloud)
{
  DustParams p;
  p.enabled = true;
  DustStage s(p);
  DustStats st;
  const auto d = s.process(e1r_cloud({}), 0.0, st);
  ASSERT_TRUE(d.has_value());
  EXPECT_TRUE(d->empty());
}

TEST(NearDustStage, MissingAzimuthIsNotFiltered)
{
  auto c = e1r_cloud(dust(200));
  c.fields.erase(c.fields.begin() + 6);  // azimuth
  DustParams p;
  p.enabled = true;
  DustStage s(p);
  DustStats st;
  EXPECT_FALSE(s.process(c, 0.0, st).has_value());
}

TEST(NearDustStage, DustVolumeDroppedOnlyInABurst)
{
  DustParams p;
  p.enabled = true;
  {
    DustStage s(p);
    DustStats st;
    const auto v = dust(600);
    const auto d = s.process(e1r_cloud(v), 0.0, st);
    ASSERT_TRUE(d.has_value());
    EXPECT_TRUE(st.gate_open);
    EXPECT_GT(count_drops(d, 0, v.size()), v.size() * 8 / 10);
  }
  {
    DustStage s(p);  // a handful of dust-like returns and no burst before: nothing is touched
    DustStats st;
    const auto v = dust(30);
    const auto d = s.process(e1r_cloud(v), 0.0, st);
    ASSERT_TRUE(d.has_value());
    EXPECT_FALSE(st.gate_open);
    EXPECT_EQ(count_drops(d, 0, v.size()), 0u);
  }
}

TEST(NearDustStage, KeepsABlackWallInsideTheDust)
{
  DustParams p;
  p.enabled = true;
  DustStage s(p);
  DustStats st;
  auto v = wall(1.4, -0.15, 0.15, 0.0, 0.12, 1);  // black, 0.4 x 0.17 m
  const size_t nw = v.size();
  const auto dv = dust(600);
  v.insert(v.end(), dv.begin(), dv.end());
  const auto d = s.process(e1r_cloud(v), 0.0, st);
  ASSERT_TRUE(d.has_value());
  EXPECT_TRUE(st.gate_open);
  EXPECT_EQ(count_drops(d, 0, nw), 0u);              // the wall: every return kept
  EXPECT_GT(count_drops(d, nw, v.size()), 300u);      // the dust around it: removed
}

TEST(NearDustStage, BrightCarSideAloneNeverOpensTheGate)
{
  DustParams p;
  p.enabled = true;
  DustStage s(p);
  DustStats st;
  auto v = dust(200);
  for (auto & r : v) r.i = 120;  // fragmented but bright (reflectors, paint): the weak share is the gate's test
  const auto d = s.process(e1r_cloud(v), 0.0, st);
  ASSERT_TRUE(d.has_value());
  EXPECT_FALSE(st.gate_open);
  EXPECT_EQ(count_drops(d, 0, v.size()), 0u);
}

TEST(NearDustStage, HoldsOneSecondWhileWeakDustRemains)
{
  DustParams p;
  p.enabled = true;
  DustStage s(p);
  DustStats st;
  s.process(e1r_cloud(dust(600)), 10.0, st);
  EXPECT_TRUE(st.gate_open);
  const auto v = dust(40);  // the tail of the cloud: below the burst count
  auto d = s.process(e1r_cloud(v), 10.5, st);
  EXPECT_TRUE(st.gate_open);
  EXPECT_GT(count_drops(d, 0, v.size()), 0u);
  d = s.process(e1r_cloud(v), 11.6, st);  // more than hold_sec after the burst
  EXPECT_FALSE(st.gate_open);
  EXPECT_EQ(count_drops(d, 0, v.size()), 0u);
}

// [nero 2026-11-06 aebdust_1106] the gate's own volume, the follower, planes need returns
namespace
{
// dust beside the robot, |y| 1.4-1.9 (inside the drop box, outside the gate's volume)
std::vector<Ret> side_dust(int n)
{
  std::vector<Ret> v;
  while (static_cast<int>(v.size()) < n) {
    const double az = -0.7 - 0.6 * rnd(), el = std::round(rnd() * 20.0) * 0.01, d = 1.6 + 0.8 * rnd();
    const double y = -d * std::cos(el) * std::sin(az), x = 1.19 + d * std::cos(el) * std::cos(az);
    if (y > 1.4 && y < 1.9 && x > 1.05) v.push_back({az, el, d, 2});
  }
  return v;
}
}  // namespace

TEST(NearDustStage, GateCountsOnlyItsOwnVolume)
{
  DustParams p;
  p.enabled = true;
  {
    DustStage s(p);  // a burst beside the robot alone (outside |y| <= gate_max_abs_y) never opens the gate
    DustStats st;
    const auto v = side_dust(600);
    const auto d = s.process(e1r_cloud(v), 0.0, st);
    ASSERT_TRUE(d.has_value());
    EXPECT_FALSE(st.gate_open);
    EXPECT_EQ(count_drops(d, 0, v.size()), 0u);
  }
  {
    DustStage s(p);  // with a burst in front, the same side dust is dropped too (the wider box)
    DustStats st;
    auto v = side_dust(300);
    const size_t ns = v.size();
    const auto dv = dust(600);
    v.insert(v.end(), dv.begin(), dv.end());
    const auto d = s.process(e1r_cloud(v), 0.0, st);
    ASSERT_TRUE(d.has_value());
    EXPECT_TRUE(st.gate_open);
    EXPECT_GT(count_drops(d, 0, ns), ns * 7 / 10);
  }
}

TEST(NearDustStage, FollowerActsOnlyWithinTheLeadersGate)
{
  DustParams p;
  p.enabled = true;
  p.follow = true;
  DustStage s(p);
  DustStats st;
  const auto v = dust(600);
  auto d = s.process(e1r_cloud(v), 20.0, st);  // no open frame of the leader yet: nothing looked at
  ASSERT_TRUE(d.has_value());
  EXPECT_FALSE(st.gate_open);
  EXPECT_EQ(count_drops(d, 0, v.size()), 0u);
  s.external_gate_open(20.0);
  d = s.process(e1r_cloud(v), 20.1, st);
  EXPECT_TRUE(st.gate_open);
  EXPECT_GT(count_drops(d, 0, v.size()), v.size() * 8 / 10);
  d = s.process(e1r_cloud(v), 20.0 + p.follow_sec + 0.05, st);  // the leader's gate is stale
  EXPECT_FALSE(st.gate_open);
  EXPECT_EQ(count_drops(d, 0, v.size()), 0u);
  const auto few = dust(5);  // no own gate: a follower acts on a handful of dust-like returns while the leader's is open
  s.external_gate_open(30.0);
  d = s.process(e1r_cloud(few), 30.05, st);
  EXPECT_TRUE(st.gate_open);
}

TEST(NearDustStage, FollowerKeepsABlackWallInsideTheDust)
{
  DustParams p;
  p.enabled = true;
  p.follow = true;
  DustStage s(p);
  DustStats st;
  auto v = wall(1.4, -0.15, 0.15, 0.0, 0.12, 1);
  const size_t nw = v.size();
  const auto dv = dust(600);
  v.insert(v.end(), dv.begin(), dv.end());
  s.external_gate_open(5.0);
  const auto d = s.process(e1r_cloud(v), 5.0, st);
  ASSERT_TRUE(d.has_value());
  EXPECT_EQ(count_drops(d, 0, nw), 0u);
  EXPECT_GT(count_drops(d, nw, v.size()), 300u);
}

TEST(NearDustStage, KeepsADarkFaceWithDropoutsInsideTheDust)
{
  DustParams p;
  p.enabled = true;
  DustStage s(p);
  DustStats st;
  std::vector<Ret> v;
  for (const auto & r : wall(1.6, -0.2, 0.2, 0.0, 0.2, 1)) {
    if (rnd() < 0.5) v.push_back(r);  // half of its pixels return nothing (a dark, partly absorbing face)
  }
  const size_t nf = v.size();
  const auto dv = dust(600);
  v.insert(v.end(), dv.begin(), dv.end());
  const auto d = s.process(e1r_cloud(v), 0.0, st);
  ASSERT_TRUE(d.has_value());
  EXPECT_TRUE(st.gate_open);
  EXPECT_LE(count_drops(d, 0, nf), nf / 20);  // at most a few edge returns
}

TEST(NearDustStage, HoldStaysOpenOnAShortTail)
{
  DustParams p;
  p.enabled = true;
  DustStage s(p);
  DustStats st;
  s.process(e1r_cloud(dust(600)), 10.0, st);
  EXPECT_TRUE(st.gate_open);
  const auto v = dust(12);  // a tail of a few weak returns (>= hold_min of them dust-like)
  const auto d = s.process(e1r_cloud(v), 10.3, st);
  EXPECT_TRUE(st.gate_open);
  EXPECT_GT(count_drops(d, 0, v.size()), 0u);
}

// [nero 2026-12-03 UNKOUTLINE-1203, unkshape] the bloom stage
namespace
{
using autoware::near_weak_return_filter::BloomParams;
using autoware::near_weak_return_filter::BloomStats;
using autoware::near_weak_return_filter::find_bloom;

constexpr double kRow = 0.0107;   // E1R row spacing [rad]
constexpr double kCol = 0.0108;   // E1R column spacing [rad]

// 11-29 17:38:21.0 in miniature: a parked car's rear at 12.4 m (body intensity 15, rows -1..8, azimuth 0.108-0.173), its
// reflector saturated in rows 3-4 at azimuth 0.130-0.141, the halo (intensity 1-3) in rows 1-4 out to azimuth 0.054,
// the far background (33.9 m) showing through two pixels of row 2, and trees over the car at the car's range (z ~6 m).
struct Scene
{
  std::vector<Ret> rs;
  size_t halo_from{0}, halo_to{0};
};
Scene parked_car_with_reflector(double d)
{
  Scene s;
  for (int row = -1; row <= 8; ++row)
    for (double az = 0.108; az <= 0.173 + 1e-9; az += kCol) s.rs.push_back({az, row * kRow, d, 15});
  for (int row = 3; row <= 4; ++row)
    for (double az = 0.130; az <= 0.141 + 1e-9; az += kCol) s.rs.push_back({az, row * kRow + 0.0001, d - 0.05, 200});
  for (double az = 0.075; az <= 0.086 + 1e-9; az += kCol) s.rs.push_back({az, 2 * kRow, 33.9, 33});
  for (int row = 45; row <= 50; ++row)
    for (double az = 0.054; az <= 0.097 + 1e-9; az += kCol) s.rs.push_back({az, row * kRow, d, 60});
  s.halo_from = s.rs.size();
  for (int row = 1; row <= 4; ++row)
    for (double az = 0.054; az <= 0.097 + 1e-9; az += kCol) {
      if (row == 2 && az > 0.07 && az < 0.09) continue;  // the background pixels
      s.rs.push_back({az, row * kRow, d + 0.05, static_cast<uint8_t>(az < 0.08 ? 1 : 3)});
    }
  s.halo_to = s.rs.size();
  return s;
}

BloomParams on()
{
  BloomParams p;
  p.enabled = true;
  return p;
}
}  // namespace

TEST(BloomStage, DropsTheHaloBesideASaturatedReflector)
{
  const auto s = parked_car_with_reflector(12.4);
  BloomStats st;
  const auto b = find_bloom(e1r_cloud(s.rs), on(), st);
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(count_drops(b, s.halo_from, s.halo_to), s.halo_to - s.halo_from);
  EXPECT_EQ(count_drops(b, 0, s.halo_from), 0u);  // the car's body, its reflector, the background and the trees stay
  EXPECT_EQ(st.bloom, s.halo_to - s.halo_from);
}

TEST(BloomStage, KeepsADarkPersonStandingBesideTheReflector)
{
  auto s = parked_car_with_reflector(12.4);
  // a person in dark clothes (intensity 2) at the car's range, azimuth 0.043-0.054, from the road to ~1.9 m
  const size_t from = s.rs.size();
  for (double az = 0.043; az <= 0.054 + 1e-9; az += kCol)
    for (int row = -1; row <= 13; ++row) s.rs.push_back({az, row * kRow + 0.0002, 12.42, 2});
  BloomStats st;
  const auto b = find_bloom(e1r_cloud(s.rs), on(), st);
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(count_drops(b, from, s.rs.size()), 0u);
}

TEST(BloomStage, NeverTouchesNearReturns)
{
  const auto s = parked_car_with_reflector(5.0);  // inside min_distance 6 m: AEB's and the dust stages' range
  BloomStats st;
  const auto b = find_bloom(e1r_cloud(s.rs), on(), st);
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(count_drops(b, 0, s.rs.size()), 0u);
}

TEST(BloomStage, KeepsWeakReturnsAtAnotherRange)
{
  auto s = parked_car_with_reflector(12.4);
  const size_t from = s.rs.size();
  for (double az = 0.054; az <= 0.097 + 1e-9; az += kCol) s.rs.push_back({az, 5 * kRow, 13.5, 1});  // 1.1 m behind the reflector
  BloomStats st;
  const auto b = find_bloom(e1r_cloud(s.rs), on(), st);
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(count_drops(b, from, s.rs.size()), 0u);
}

TEST(BloomStage, NothingWithoutASaturatedCore)
{
  auto s = parked_car_with_reflector(12.4);
  for (auto & r : s.rs)
    if (r.i == 200) r.i = 90;  // below core_min_intensity
  BloomStats st;
  const auto b = find_bloom(e1r_cloud(s.rs), on(), st);
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(count_drops(b, 0, s.rs.size()), 0u);
  EXPECT_EQ(st.cores, 0u);
}

TEST(BloomStage, KeepsReturnsAboveTheIntensityCap)
{
  auto s = parked_car_with_reflector(12.4);
  for (size_t k = s.halo_from; k < s.halo_to; ++k) s.rs[k].i = 4;
  BloomStats st;
  const auto b = find_bloom(e1r_cloud(s.rs), on(), st);
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(count_drops(b, 0, s.rs.size()), 0u);
}

TEST(BloomStage, MissingAzimuthIsNotFiltered)
{
  const auto c = make_cloud({{12.0f, 0.5f, 0.5f, 1}, {12.0f, 0.4f, 0.5f, 250}});
  auto c2 = c;
  c2.fields.erase(c2.fields.begin() + 6);  // azimuth
  BloomStats st;
  EXPECT_FALSE(find_bloom(c2, on(), st).has_value());
}

// ---- [nero 2026-12-17 HANDLEDOTS] the door handle's dots on the right Airy
using autoware::near_weak_return_filter::find_handle_dots;
using autoware::near_weak_return_filter::HandleParams;
using autoware::near_weak_return_filter::HandleStats;

namespace
{
// the return at x of the beam that crosses the handle's plane at (hy, hz)
Pt on_beam(double x, double hy, double hz)
{
  const HandleParams p;
  const double s = (p.lidar_x - x) / (p.lidar_x - p.plane_x);
  return {
    static_cast<float>(x), static_cast<float>(p.lidar_y + s * (hy - p.lidar_y)),
    static_cast<float>(p.lidar_z + s * (hz - p.lidar_z)), 20};
}

// what the Airy sees of an upright board at x, y0..y1, z0..z1. It is mounted on its side: its channels lie 0.94 deg apart
// sideways and its azimuth steps 0.4 deg apart in height. The handle's own beams are blocked. shift: 0..1 of a channel spacing.
std::vector<Pt> board(double x, double y0, double y1, double z0, double z1, double shift = 0.0, uint8_t intensity = 10)
{
  const HandleParams p;
  std::vector<Pt> v;
  const double d = p.lidar_x - x, s = (p.lidar_x - p.plane_x) / d;
  for (double az = -60.0 + 0.94 * shift; az <= 60.0; az += 0.94) {
    const double y = p.lidar_y + d * std::tan(az * M_PI / 180.0);
    if (y < y0 || y > y1) continue;
    for (double el = -45.0; el <= 45.0; el += 0.4) {
      const double z = p.lidar_z + d / std::cos(az * M_PI / 180.0) * std::tan(el * M_PI / 180.0);
      if (z < z0 || z > z1) continue;
      const double hy = p.lidar_y + s * (y - p.lidar_y), hz = p.lidar_z + s * (z - p.lidar_z);
      if (hy > -0.27 && hy < -0.235 && hz > 0.59 && hz < 0.83) continue;
      v.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), intensity});
    }
  }
  return v;
}
size_t dropped(const std::vector<Pt> & pts)
{
  HandleStats st;
  const auto d = find_handle_dots(make_cloud(pts), HandleParams{}, st);
  return d ? static_cast<size_t>(std::count(d->begin(), d->end(), true)) : 0;
}
}  // namespace

TEST(HandleStage, DropsTheHandlesLoneDots)
{
  const std::vector<Pt> dots = {on_beam(-0.35, -0.236, 0.64), on_beam(-0.5, -0.25, 0.62), on_beam(-0.52, -0.25, 0.63), on_beam(-1.6, -0.22, 0.70)};
  std::vector<Pt> all = dots;
  for (double y = -3.0; y <= 3.0; y += 0.05) all.push_back({-1.0f, static_cast<float>(y), 0.0f, 10});  // the road behind
  HandleStats st;
  const auto d = find_handle_dots(make_cloud(all), HandleParams{}, st);
  ASSERT_TRUE(d.has_value());
  for (size_t k = 0; k < all.size(); ++k) EXPECT_EQ((*d)[k], k < dots.size()) << k;
  EXPECT_EQ(remove_points(make_cloud(all), *d).width, all.size() - dots.size());
}

// 2026-12-22, 5 parkings: the dots lie 2.2 to 6 m behind the robot as well, in groups of 1 to 5
TEST(HandleStage, DropsTheDotsAtEveryDistance)
{
  for (double x = -0.4; x >= -6.5; x -= 0.1) {
    for (const double hz : {0.71, 0.80, 0.92}) {  // lower ones come below min_height far behind
      const Pt p = on_beam(x, -0.211, hz);
      EXPECT_EQ(dropped({p}), 1u) << x << " " << hz;
      EXPECT_EQ(dropped({p, on_beam(x + 0.05, -0.211, hz - 0.02), on_beam(x - 0.05, -0.222, hz - 0.01)}), 3u) << x << " " << hz;
    }
  }
}

// weak (as dark as the dots) things behind the robot, everywhere across the handle's window and for every place of the channels
TEST(HandleStage, KeepsRealObjectsOnTheHandlesBeams)
{
  struct Thing
  {
    const char * name;
    double width, bottom, top;
  };
  const std::vector<Thing> things = {{"a person", 0.45, 0.0, 1.75}, {"a child", 0.25, 0.0, 0.95},  {"a leg", 0.12, 0.0, 0.85},
                                     {"a 3 cm pole", 0.03, 0.0, 1.0}, {"a bollard", 0.10, 0.0, 0.75}, {"a cone", 0.15, 0.0, 0.70},
                                     {"a cat", 0.12, 0.0, 0.25},    {"a kerb", 3.0, 0.0, 0.15},     {"a box", 0.40, 0.0, 0.50},
                                     {"a cart's side", 0.50, 0.15, 1.0}, {"a wall", 6.0, 0.0, 2.0},  {"a tailgate", 1.60, 0.60, 0.95}};
  for (const auto & t : things) {
    for (double x = -0.4; x >= -6.0; x -= 0.2) {
      const double y0 = on_beam(x, HandleParams{}.min_y, 0.7).y, y1 = on_beam(x, HandleParams{}.max_y, 0.7).y;
      for (double yc = y0; yc <= y1 + 1e-6; yc += (y1 - y0) / 8.0) {
        for (double shift = 0.0; shift < 1.0; shift += 0.2) {
          ASSERT_EQ(dropped(board(x, yc - t.width / 2.0, yc + t.width / 2.0, t.bottom, t.top, shift)), 0u)
            << t.name << " at " << x << ", y " << yc << ", shift " << shift;
        }
      }
    }
  }
}

TEST(HandleStage, KeepsTheEdgeOfAnObjectThatReachesIntoTheStrip)
{
  for (const double x : {-0.4, -0.85, -1.75, -3.0, -5.0}) {
    const double left = on_beam(x, HandleParams{}.max_y, 0.7).y;  // the strip's inner border at x
    for (double in = 0.0; in <= 0.06; in += 0.005) EXPECT_EQ(dropped(board(x, left - in, left + 0.4, 0.0, 1.75)), 0u) << x << " " << in;
  }
}

TEST(HandleStage, TouchesNothingOffTheHandlesBeams)
{
  EXPECT_EQ(dropped({on_beam(-0.6, -0.30, 0.65)}), 0u);  // beside the handle
  EXPECT_EQ(dropped({on_beam(-0.6, -0.19, 0.65)}), 0u);
  EXPECT_EQ(dropped({on_beam(-0.6, -0.25, 0.52)}), 0u);  // under it
  EXPECT_EQ(dropped({on_beam(-0.6, -0.25, 0.95)}), 0u);  // over it
  EXPECT_EQ(dropped({on_beam(-4.0, -0.25, 0.64)}), 0u);  // low (z 0.24): may stand on the ground
  EXPECT_EQ(dropped({{0.5f, -0.25f, 0.65f, 10}, {-0.2f, -0.25f, 0.65f, 10}, {2.0f, -0.25f, 0.65f, 10}}), 0u);  // not behind the body
  auto c = make_cloud({on_beam(-0.6, -0.25, 0.65)});
  c.fields[0].name = "a";
  HandleStats st;
  EXPECT_FALSE(find_handle_dots(c, HandleParams{}, st).has_value());
}

// a dot near a real object stays with it, one farther than the reach goes, whatever else stands on the beams
TEST(HandleStage, ADotBesideAnObjectStaysOneAwayFromItGoes)
{
  auto scene = board(-4.0, -3.0, 3.0, 0.0, 2.0, 0.0, 90);  // a wall: hundreds of returns on the handle's beams
  const size_t n = scene.size();
  scene.push_back(on_beam(-3.8, -0.211, 0.75));
  EXPECT_EQ(dropped(scene), 0u);
  scene.resize(n);
  scene.push_back(on_beam(-2.6, -0.211, 0.75));
  EXPECT_EQ(dropped(scene), 1u);
}

// ---- [izpark-16 2026-12-20] the window's edges seen on 12-17, and the intensity test
TEST(HandleStage, DropsTheEdgeDotsOf1217)
{
  // 12-17 lone dots the 12-17 window missed: beam crossings y -0.203 / z 0.545, 2.04-2.16 m behind
  EXPECT_EQ(dropped({on_beam(-1.26, -0.203, 0.617)}), 1u);
  EXPECT_EQ(dropped({on_beam(-0.46, -0.239, 0.545)}), 1u);
  EXPECT_EQ(dropped({on_beam(-2.14, -0.206, 0.623)}), 1u);
}

TEST(HandleStage, ABrightReturnIsNeverAHandleDot)
{
  auto bright = [](Pt p, uint8_t i) { p.i = i; return p; };
  EXPECT_EQ(dropped({bright(on_beam(-0.6, -0.25, 0.65), 20)}), 1u);  // as weak as the dots (4-18): dropped
  EXPECT_EQ(dropped({bright(on_beam(-0.6, -0.25, 0.65), 21)}), 0u);  // brighter: kept
  EXPECT_EQ(dropped({bright(on_beam(-1.2, -0.24, 0.70), 120)}), 0u);
  // a bright return on the beams keeps a weak one beside it (the same object) ...
  EXPECT_EQ(dropped({bright(on_beam(-1.0, -0.25, 0.65), 90), bright(on_beam(-1.02, -0.24, 0.66), 6)}), 0u);
}

TEST(HandleStage, WithoutIntensityTheCapDropsNothing)
{
  auto c = make_cloud({on_beam(-0.6, -0.25, 0.65)});
  c.fields[3].name = "reflectivity";
  HandleStats st;
  EXPECT_FALSE(find_handle_dots(c, HandleParams{}, st).has_value());
  HandleParams no_cap;
  no_cap.max_intensity = -1.0;
  EXPECT_TRUE(find_handle_dots(c, no_cap, st).has_value());
}

TEST(HandleStage, ACloudShorterThanItSaysIsLeftAlone)
{
  auto c = make_cloud({on_beam(-0.6, -0.25, 0.65)});
  HandleStats st;
  ASSERT_TRUE(find_handle_dots(c, HandleParams{}, st).has_value());
  c.width = 10000000;
  EXPECT_FALSE(find_handle_dots(c, HandleParams{}, st).has_value());
}

// [nero izpark-17 2026-12-21 HANDLEPARK] the gate: the handle stage only while parking into a spot
namespace
{
using autoware::near_weak_return_filter::HandleGate;
using autoware::near_weak_return_filter::HandleGateInputs;
using autoware::near_weak_return_filter::HandleGateParams;

// parking into the spot: Parking, hazard on, goal 5 m away, everything just received
HandleGateInputs parking_now(const double now)
{
  HandleGateInputs in;
  in.now = now;
  in.scenario_t = in.hazard_t = in.odom_t = now - 0.05;
  in.scenario = "Parking";
  in.hazard_on = true;
  in.has_route = true;
  in.x = 0.0;
  in.y = 0.0;
  in.goal_x = 3.0;
  in.goal_y = 4.0;
  in.speed = -0.4;
  return in;
}
bool gate(HandleGate & g, const HandleGateInputs & in)
{
  std::string change;
  return g.update(in, change);
}
}  // namespace

TEST(HandleGate, OpenWhileParkingIntoTheSpot)
{
  HandleGate g{HandleGateParams{true}};
  std::string change;
  EXPECT_TRUE(g.update(parking_now(100.0), change));
  EXPECT_EQ(change.rfind("on: Parking", 0), 0u) << change;
  EXPECT_TRUE(g.update(parking_now(100.1), change));
  EXPECT_TRUE(change.empty());  // one line per change
}

TEST(HandleGate, ClosedWhenAnInputIsMissingOrStale)
{
  for (int k = 0; k < 4; ++k) {
    HandleGate g{HandleGateParams{true}};
    auto in = parking_now(100.0);
    if (k == 0) in.scenario_t = -1.0;
    if (k == 1) in.hazard_t = 98.9;  // 1.1 s old
    if (k == 2) in.odom_t = -1.0;
    if (k == 3) in.has_route = false;
    EXPECT_FALSE(gate(g, in)) << k;
  }
  // open, then the scenario stops: closed at once once it is older than 1.0 s (no hold for a stale input)
  HandleGate g{HandleGateParams{true}};
  ASSERT_TRUE(gate(g, parking_now(100.0)));
  auto in = parking_now(101.2);
  in.scenario_t = 100.1;
  std::string change;
  EXPECT_FALSE(g.update(in, change));
  EXPECT_NE(change.find("off: the last scenario message is 1.1 s old"), std::string::npos) << change;
}

TEST(HandleGate, LaneDrivingOnlyInTheLastMetreIntoTheStopPastTheSpot)
{
  HandleGate g{HandleGateParams{true}};
  auto in = parking_now(100.0);
  in.scenario = "LaneDriving";
  in.speed = 4.0;  // driving toward the spot with the hazard lights on
  EXPECT_FALSE(gate(g, in));
  in.speed = 1.01;
  EXPECT_FALSE(gate(g, in));
  in.speed = 0.6;  // rolling into the stop past the spot
  EXPECT_TRUE(gate(g, in));
  // lane driving without the parking hazard (any other stop, a lane change, a turn): closed
  HandleGate g2{HandleGateParams{true}};
  in.hazard_on = false;
  in.speed = 0.0;
  EXPECT_FALSE(gate(g2, in));
}

TEST(HandleGate, PullOutAndParkedAreClosed)
{
  // pull-out: Parking scenario, the goal = the trip's destination far away (no parking hazard either)
  HandleGate g{HandleGateParams{true}};
  auto in = parking_now(100.0);
  in.goal_x = 400.0;
  EXPECT_FALSE(gate(g, in));
  in.hazard_on = false;
  EXPECT_FALSE(gate(g, in));
  // a backward lane-driving move with hazards (start_planner) far from the goal: closed
  in = parking_now(100.0);
  in.scenario = "LaneDriving";
  in.speed = -0.5;
  in.goal_x = 150.0;
  EXPECT_FALSE(gate(g, in));
  // parked: the parking planner turns the hazard lights off -> closed after the hold
  HandleGate p{HandleGateParams{true}};
  ASSERT_TRUE(gate(p, parking_now(100.0)));
  in = parking_now(100.2);
  in.hazard_on = false;
  EXPECT_TRUE(gate(p, in));  // within the 0.5 s hold
  in = parking_now(100.6);
  in.hazard_on = false;
  std::string change;
  EXPECT_FALSE(p.update(in, change));
  EXPECT_EQ(change.rfind("off: Parking, the parking hazard lights are off", 0), 0u) << change;
  // an unknown scenario string: closed
  HandleGate u{HandleGateParams{true}};
  in = parking_now(100.0);
  in.scenario = "";
  EXPECT_FALSE(gate(u, in));
}

TEST(HandleGate, AFlickerIsBridgedAndTheHandoverStaysOpen)
{
  HandleGate g{HandleGateParams{true}};
  auto in = parking_now(100.0);
  in.scenario = "LaneDriving";
  in.speed = 0.4;
  ASSERT_TRUE(gate(g, in));
  // the switch: Parking; behavior_path_planner's last hazard 0.3 s old, the parking planner's first one not yet in: open
  in = parking_now(100.3);
  in.hazard_t = 100.0;
  EXPECT_TRUE(gate(g, in));
  // one frame where the speed reads over the limit while still LaneDriving: held
  HandleGate h{HandleGateParams{true}};
  in = parking_now(100.0);
  in.scenario = "LaneDriving";
  in.speed = 0.9;
  ASSERT_TRUE(gate(h, in));
  in.now = 100.1;
  in.speed = 1.2;
  EXPECT_TRUE(gate(h, in));
  in.now = 100.2;
  in.speed = 0.8;
  EXPECT_TRUE(gate(h, in));
  // still asking for it 0.6 s later: closed
  in.now = 100.8;
  in.speed = 1.2;
  in.scenario_t = in.hazard_t = in.odom_t = 100.75;
  EXPECT_FALSE(gate(h, in));
}

TEST(HandleGate, NotParkingOnlyIsNotUsed)
{
  // the node builds no gate without handle.parking_only; the default parameters say so
  EXPECT_FALSE(HandleGateParams{}.parking_only);
  EXPECT_DOUBLE_EQ(HandleGateParams{}.fresh_sec, 1.0);
  EXPECT_DOUBLE_EQ(HandleGateParams{}.approach_max_speed, 1.0);
}
