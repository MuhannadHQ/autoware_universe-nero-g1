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
#include "autoware/behavior_path_lane_change_module/decision/side_ramp.hpp"
#include "autoware/behavior_path_lane_change_module/decision/across.hpp"
#include "autoware/behavior_path_lane_change_module/decision/side_ramp.hpp"
#include "autoware/behavior_path_lane_change_module/decision/stop_place.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <utility>
#include <vector>

namespace decision = autoware::behavior_path_planner::lane_change::decision;
using decision::SideRamp;
using decision::SideRampLimits;
using decision::StopPlace;

namespace
{
constexpr double lane_width = 3.1;
const SideRampLimits stay_limits{0.8, 3.0, 0.2, 4.0, 0.0, 0.0, 0.04, 0.0};
const SideRampLimits finish_limits{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0};

/// Two changes are due and cars pass beside the first one until `cars_until`; the robot rolls on.
struct TwoChanges
{
  double road_left{0.0};  ///< [m] to the latest start of the second change, when it may begin
  double hardest{0.0};    ///< [m/s2] the hardest brake the stop place asks for
};

/// The robot stays across the lanes and finishes as the module draws it (scene_side_plan.cpp).
TwoChanges drive_two_changes(
  const double from_speed, const double to_latest_start, const double cars_until,
  const bool has_stop_place = true)
{
  constexpr double step = 0.1;         // [s]
  constexpr double finished = 0.3;     // [m] so close to the centre the next change may begin
  constexpr double next_change = 8.0;  // [m] the lane ends so far behind the latest start of it
  constexpr double spare = 3.0;        // [m]
  constexpr double stays_at = 1.7;     // [m]
  TwoChanges d;
  SideRamp ramp;
  ramp.start(0.0, {1.6, 0.05, 0.0});
  StopPlace stop_place;
  double station = 0.0;
  double speed = from_speed;
  double & to_next = d.road_left;
  to_next = to_latest_start;
  const auto to_finish = [&]() {
    auto rest = ramp;
    rest.redraw(station, lane_width, speed, finish_limits);
    return rest.end_station() - station;
  };
  for (double t = 0.0; t < 60.0; t += step) {
    const bool stays = t < cars_until;
    ramp.aim(station, stays ? stays_at : lane_width, speed, stays ? stay_limits : finish_limits);
    if (!stays && lane_width - ramp.at(station).offset < finished) break;
    // the stop for the next change goes ahead of the robot until this change is finished
    double stop = std::max(to_next, to_finish() + 1.0);
    bool is_too_fast = false;
    if (stays && has_stop_place) {
      const auto way = stop_place.update(
        {station, speed, to_next - to_finish() - spare, to_next + next_change});
      if (way && speed > 0.3) {
        d.hardest = std::max(d.hardest, speed * speed / (2.0 * std::max(0.05, *way)));
      }
      if (way) stop = std::min(stop, *way);
    } else if (has_stop_place) {
      const auto slow = decision::speed_to_finish_before(to_next, to_finish(), speed);
      is_too_fast = slow && speed > *slow;
    }
    const bool brakes = stop <= decision::gentle_stop_way(speed) || is_too_fast;
    speed = std::clamp(speed + (brakes ? -step : step / 2.0), 0.0, 5.5);
    station += speed * step;
    to_next -= speed * step;
  }
  return d;
}
}  // namespace

TEST(StopPlace, theNextChangeStillFitsAfterTheCarsHavePassed)
{
  // 22 December, 14:39 in the simulator: two changes are due before the opening in the median. Two
  // cars passed one after the other while the robot rolled on across the line. It finished the
  // first change 7 m before the end of its lane and stood there for good.
  for (double cars_until = 4.0; cars_until <= 20.0; cars_until += 1.0) {
    EXPECT_GT(drive_two_changes(5.0, 44.0, cars_until).road_left, 1.0) << cars_until;
  }
  EXPECT_LT(drive_two_changes(5.0, 44.0, 12.0, false).road_left, 0.0);
}

TEST(StopPlace, itStaysWhereItWasPut)
{
  // Too near for a gentle stop at the wanted place, near enough for one before the last place. The
  // place ran on in front of the robot and was gone when it had nearly stopped.
  for (const auto & [speed, to_latest_start] :
       std::vector<std::pair<double, double>>{{5.5, 22.0}, {4.0, 13.0}, {2.5, 6.0}}) {
    const auto d = drive_two_changes(speed, to_latest_start, 1e3);
    EXPECT_GT(d.road_left, 0.0) << speed;
    EXPECT_LT(d.hardest, 1.6) << speed;
  }
}

TEST(StopPlace, itIsWhereItIsWantedWhenAGentleStopGetsThere)
{
  for (double speed = 0.0; speed <= 6.0; speed += 0.5) {
    const double gentle = decision::gentle_stop_way(speed);
    for (double more = 0.0; more <= 20.0; more += 0.5) {
      StopPlace place;
      const auto way = place.update({0.0, speed, gentle + more, gentle + more + 5.0});
      ASSERT_TRUE(way.has_value()) << speed;
      EXPECT_DOUBLE_EQ(*way, gentle + more) << speed;
    }
  }
}

TEST(StopPlace, thereIsNoneWhenOnlyAHardBrakeWouldGetThere)
{
  for (double speed = 1.0; speed <= 6.0; speed += 0.5) {
    const double gentle = decision::gentle_stop_way(speed);
    const double firm = decision::firm_stop_way(speed);
    for (double latest = 0.5; latest <= gentle + 5.0; latest += 0.25) {
      StopPlace place;
      const auto way = place.update({0.0, speed, -1.0, latest});
      ASSERT_EQ(way.has_value(), latest >= firm) << speed << " " << latest;
      if (!way) continue;
      EXPECT_LE(*way, latest);
      EXPECT_GE(*way, firm);
    }
  }
}

TEST(StopPlace, itMovesOnWhenThereIsMoreRoad)
{
  StopPlace place;
  const double speed = 3.0;
  ASSERT_DOUBLE_EQ(*place.update({0.0, speed, 8.0, 12.0}), 8.0);
  EXPECT_DOUBLE_EQ(*place.update({1.0, speed, 20.0, 24.0}), 20.0);
  // measured closer again: it is not nearer than where it is wanted
  EXPECT_DOUBLE_EQ(*place.update({2.0, speed, 9.0, 13.0}), 9.0);
}
