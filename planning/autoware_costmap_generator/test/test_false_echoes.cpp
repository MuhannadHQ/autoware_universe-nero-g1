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

// Dots in the air beside a shiny car are nothing. Whatever else a lidar measures is something, also
// when it is dark, thin or seen by one lidar only.

#include "autoware/costmap_generator/utils/false_echoes.hpp"
#include "beside_a_car.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <vector>

namespace
{
using autoware::costmap_generator::LidarScan;
using autoware::costmap_generator::take_out_false_echoes;
using namespace autoware::costmap_generator::test;  // NOLINT

size_t count(const std::vector<LidarScan> & scans)
{
  size_t n = 0;
  for (const auto & scan : scans) {
    EXPECT_EQ(scan.returns.size(), scan.intensity.size());
    n += scan.returns.size();
  }
  return n;
}

// nothing of it is taken out
void expect_all_stays(std::vector<LidarScan> scans)
{
  const auto before = count(scans);
  EXPECT_TRUE(take_out_false_echoes(scans).empty());
  EXPECT_EQ(count(scans), before);
}

// the things as the lidars measure them behind something that sends nothing back
std::vector<LidarScan> scans_behind(const std::vector<Thing> & things, const Thing & black)
{
  auto scans = scans_of(things);
  for (auto & scan : scans) {
    std::vector<Return> kept;
    for (const auto & r : scan.returns) {
      const Return u{r.x - scan.lidar->x, r.y - scan.lidar->y, r.z - scan.lidar->z};
      const float d = std::hypot(u.x, u.y, u.z);
      if (black(*scan.lidar, {u.x / d, u.y / d, u.z / d}) > d) kept.push_back(r);
    }
    scan.returns = kept;
    scan.intensity.assign(kept.size(), dark);
  }
  return scans;
}

std::vector<LidarScan> beside_the_black_car(const uint8_t intensity = dark)
{
  auto scans = scans_of({street(), car(-1.9)});
  add(dots_of_t2181, intensity, scans[top]);
  return scans;
}
}  // namespace

TEST(FalseEchoes, theDotsBesideTheBlackCarAreNothingTheCarStays)
{
  auto scans = beside_the_black_car();
  const auto all = count(scans);
  const auto taken_out = take_out_false_echoes(scans);
  ASSERT_EQ(taken_out.size(), dots_of_t2181.size());
  for (const auto & r : taken_out) EXPECT_GT(r.y, -0.8F);
  EXPECT_EQ(count(scans), all - dots_of_t2181.size());
}

TEST(FalseEchoes, aLoneDotIsNothingToo)
{
  auto scans = scans_of({street(), car(-1.9)});
  add(std::vector<Return>{{0.45F, -0.65F, 0.95F}}, dark, scans[top]);
  EXPECT_EQ(take_out_false_echoes(scans).size(), 1U);
}

TEST(FalseEchoes, aDotWithOnlyTheSkyBehindItStays)  // no beam comes back that went past it
{
  auto scans = scans_of({street(), car(-1.9)});
  add(std::vector<Return>{{0.45F, -0.65F, 1.45F}}, dark, scans[top]);
  expect_all_stays(scans);
}

TEST(FalseEchoes, withoutDotsEverythingStays)
{
  expect_all_stays(scans_of({street(), car(-1.9)}));
  expect_all_stays(scans_of({street(), car(-0.7)}));  // the car itself so near
  expect_all_stays(scans_of({}));
}

TEST(FalseEchoes, somebodyInDarkClothesStays)
{
  for (const double y : {-0.6, -0.75, -1.0, -1.4}) {
    SCOPED_TRACE(y);
    expect_all_stays(scans_of({street(), car(-1.9), upright(0.45, y, 0.15, 0.0, 1.7)}));
    expect_all_stays(scans_of({street(), car(-1.9), upright(0.45, y, 0.15, 0.0, 1.1)}));  // a child
  }
}

TEST(FalseEchoes, somebodyOnlyTheTopLidarSeesStays)
{
  auto scans = scans_of({street(), car(-1.9)});
  scans[top] = scans_of({street(), car(-1.9), upright(0.45, -0.7, 0.15, 0.0, 1.7)})[top];
  expect_all_stays(scans);
}

TEST(FalseEchoes, aStickAFingerWideStays)
{
  for (const double y : {-0.6, -0.75, -1.0}) {
    SCOPED_TRACE(y);
    expect_all_stays(scans_of({street(), car(-1.9), upright(0.45, y, 0.005, 0.0, 1.2)}));
    // not even the lidar that looks at it from the side has met it
    auto scans = scans_of({street(), car(-1.9)});
    scans[top] =
      scans_of({street(), car(-1.9), upright(0.45, y, 0.005, 0.0, 1.2)})[top];
    expect_all_stays(scans);
  }
}

TEST(FalseEchoes, dotsAtSomebodyStay)
{
  auto scans = scans_of({street(), car(-1.9), upright(0.45, -0.75, 0.15, 0.0, 1.7)});
  add(dots_of_t2181, dark, scans[top]);
  expect_all_stays(scans);
}

TEST(FalseEchoes, whatAnotherLidarSeesTooStays)
{
  auto scans = beside_the_black_car();
  add(std::vector<Return>{{0.45F, -0.65F, 1.0F}}, dark, scans[right]);
  expect_all_stays(scans);
}

// a car so black that the right lidar gets nothing back from it: 22 December 2026
TEST(FalseEchoes, theirOwnLidarLooksThroughThemToo)
{
  auto scans = beside_the_black_car();
  scans[right].returns.clear();
  scans[right].intensity.clear();
  EXPECT_EQ(take_out_false_echoes(scans).size(), dots_of_t2181.size());
}

TEST(FalseEchoes, whatNoLidarLooksThroughStays)  // no lidar gets anything back from the car
{
  auto scans = scans_behind({street()}, car(-1.9));
  add(std::vector<Return>{dots_of_t2181[0]}, dark, scans[top]);
  expect_all_stays(scans);
}

// a black car sends something back now and then only: what went past there just before counts too
TEST(FalseEchoes, whatTheirLidarLookedThroughJustBeforeIsNothing)
{
  const auto now = [] {
    auto scans = scans_behind({street()}, car(-1.9));
    add(std::vector<Return>{dots_of_t2181[0]}, dark, scans[top]);
    for (auto & scan : scans) scan.stamp = 10.0;
    return scans;
  };
  const auto before = [](const double stamp, const double y) {
    auto scans = scans_of({street(), car(-1.9)});
    for (auto & scan : scans) {
      scan.stamp = stamp;
      scan.y = y;
    }
    return std::deque<std::vector<LidarScan>>{scans};
  };
  const auto taken_out = [&](const std::deque<std::vector<LidarScan>> & earlier) {
    auto scans = now();
    return take_out_false_echoes(scans, earlier).size();
  };
  EXPECT_EQ(taken_out({}), 0U);
  EXPECT_EQ(taken_out(before(9.9, 0.0)), 1U);
  EXPECT_EQ(taken_out(before(9.5, 0.02)), 1U);  // the vehicle has moved a little since
  EXPECT_EQ(taken_out(before(9.3, 0.0)), 0U);   // too long ago
  EXPECT_EQ(taken_out(before(10.1, 0.0)), 0U);  // the clock was set back
  EXPECT_EQ(taken_out(before(9.9, 3.0)), 0U);   // from there the place lay behind another car
}

TEST(FalseEchoes, somebodyWhoWasNotThereJustBeforeStays)
{
  auto before = scans_of({street(), car(-1.9)});
  for (auto & scan : before) scan.stamp = 9.9;
  for (const double radius : {0.005, 0.05, 0.15}) {  // a stick, an arm, somebody
    SCOPED_TRACE(radius);
    auto scans = scans_of({street(), car(-1.9), upright(0.45, -0.7, radius, 0.0, 1.7)});
    for (auto & scan : scans) scan.stamp = 10.0;
    const auto all = count(scans);
    EXPECT_TRUE(take_out_false_echoes(scans, {before}).empty());
    EXPECT_EQ(count(scans), all);
  }
}

// all of it sends back two weak returns to one lidar, and the beams it stops are missing behind it
TEST(FalseEchoes, somethingAlmostAsBlackAsNothingStays)
{
  for (const double radius : {0.025, 0.05, 0.15}) {  // a post, somebody
    SCOPED_TRACE(radius);
    auto scans = scans_behind({street(), car(-1.9)}, upright(0.45, -0.75, radius, 0.0, 1.7));
    // only its own lidar can tell
    scans[right].returns.clear();
    scans[right].intensity.clear();
    const auto y = static_cast<float>(-0.75 + radius);
    add(std::vector<Return>{{0.45F, y, 1.0F}, {0.45F, y, 0.92F}}, dark, scans[top]);
    expect_all_stays(scans);
  }
}

TEST(FalseEchoes, strongReturnsStay)
{
  expect_all_stays(beside_the_black_car(21));
}

TEST(FalseEchoes, moreThanClearAirEverHasStays)  // rain, smoke, a dirty lidar
{
  auto scans = scans_of({street(), car(-1.9)});
  std::vector<Return> cloud;
  for (int n = 0; n < 101; ++n) {
    cloud.push_back(
      {0.1F + 0.12F * (n % 5), -0.6F - 0.12F * (n / 5 % 5), 0.6F + 0.12F * (n / 25)});
  }
  add(cloud, dark, scans[top]);
  expect_all_stays(scans);
}

TEST(FalseEchoes, whatIsNotKnownLeavesEverythingAsItIs)
{
  auto scans = beside_the_black_car();
  scans[right].lidar.reset();
  expect_all_stays(scans);

  scans = beside_the_black_car();
  scans[top].beam = 0.0;
  expect_all_stays(scans);

  scans = beside_the_black_car();
  scans[top].intensity.clear();
  const auto returns = scans[top].returns.size();
  EXPECT_TRUE(take_out_false_echoes(scans).empty());
  EXPECT_EQ(scans[top].returns.size(), returns);

  std::vector<LidarScan> none;
  EXPECT_TRUE(take_out_false_echoes(none).empty());
}
