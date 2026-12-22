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

#include "autoware/behavior_path_lane_change_module/decision/rear_view.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace decision = autoware::behavior_path_planner::lane_change::decision;
using decision::Eye;
using decision::LaneFrame;
using decision::look_back;
using decision::needed_view;
using decision::Point;
using decision::RearViewParameters;
using decision::SeenObject;

namespace
{
constexpr double lane_width = 3.1;
constexpr double ego_rear = -0.35;

/// the ego is at x = 0 in the lane y = 0 and drives to +x; the target lane is on its left
const std::vector<LaneFrame> left_lane{LaneFrame({{-100.0, lane_width}, {100.0, lane_width}}, 0)};

/// station 0 of the frame is its first point
double station(const double x)
{
  return x + 100.0;
}

SeenObject car_at(
  const std::string & id, const double x, const double y, const bool in_lane = false)
{
  constexpr double half_length = 2.25;
  constexpr double half_width = 0.9;
  return {
    id,
    {{x + half_length, y + half_width},
     {x - half_length, y + half_width},
     {x - half_length, y - half_width},
     {x + half_length, y - half_width}},
    in_lane,
    station(x + half_length)};
}

decision::RearView look(const double ego_y, const std::vector<SeenObject> & objects)
{
  return look_back(left_lane, station(ego_rear), -1.0, {Eye{{0.4, ego_y}, 60.0}}, objects, {});
}
}  // namespace

TEST(RearView, aFasterRobotNeedsLessView)
{
  // DESIGN.md section 4: 39 m standing, 31 m at 8 km/h, 26 m at 12 km/h, 21 m at 20 km/h
  const RearViewParameters p;
  EXPECT_NEAR(needed_view(0.0, p), 39.0, 1.0);
  EXPECT_NEAR(needed_view(8.0 / 3.6, p), 30.0, 1.5);
  EXPECT_NEAR(needed_view(12.0 / 3.6, p), 26.5, 1.0);
  EXPECT_NEAR(needed_view(20.0 / 3.6, p), 21.0, 1.0);
}

TEST(RearView, anEmptyRoadIsSeenToTheEnd)
{
  const auto view = look(0.0, {});
  EXPECT_DOUBLE_EQ(view.length, 60.0);
  EXPECT_TRUE(view.hidden_by.empty());
}

TEST(RearView, theOwnFollowerHidesTheLaneAndTheLeanUncoversIt)
{
  const auto follower = car_at("follower", -8.0, 0.0);
  const auto centred = look(0.0, {follower});
  EXPECT_EQ(centred.hidden_by, "follower");
  EXPECT_LT(centred.length, needed_view(3.0, {}));
  EXPECT_DOUBLE_EQ(look(0.9, {follower}).length, 60.0);
}

TEST(RearView, aCarSeenInTheLaneEndsTheQuestion)
{
  // whoever is hidden behind it has to pass it first; it is judged itself
  const auto view =
    look(0.0, {car_at("follower", -8.0, 0.0), car_at("seen", -14.0, lane_width, true)});
  EXPECT_DOUBLE_EQ(view.length, 60.0);
}

TEST(RearView, aPersonInTheLaneDoesNotEndTheQuestion)
{
  // a car behind it has not seen the robot yet; the person hides a part of the lane as well
  auto person = car_at("person", -14.0, lane_width);
  person.is_car_in_target_lane = false;
  const auto view = look(0.0, {car_at("follower", -8.0, 0.0), person});
  EXPECT_LT(view.length, 60.0);
}

TEST(RearView, aCarBesideTheEgoInTheTargetLaneCoversNothingBehind)
{
  const auto view =
    look(0.0, {car_at("follower", -8.0, 0.0), car_at("beside", 1.0, lane_width, true)});
  EXPECT_EQ(view.hidden_by, "follower");
}

TEST(RearView, everyWayIntoTheLaneCounts)
{
  // a second way joins from the left 20 m behind; a parked bus hides only that one
  const LaneFrame straight{{{-100.0, lane_width}, {0.0, lane_width}, {100.0, lane_width}}, 1};
  const LaneFrame joining{
    {{-100.0, 60.0}, {-20.0, lane_width}, {0.0, lane_width}, {100.0, lane_width}}, 2};
  const SeenObject bus{
    "bus", {{-24.0, 5.5}, {-34.0, 5.5}, {-34.0, 7.5}, {-24.0, 7.5}}, false, -24.0};
  const std::vector<Eye> eyes{Eye{{0.4, 0.9}, 80.0}};
  EXPECT_TRUE(look_back({straight}, ego_rear, -1.0, eyes, {bus}, {}).hidden_by.empty());
  EXPECT_EQ(look_back({straight, joining}, ego_rear, -1.0, eyes, {bus}, {}).hidden_by, "bus");
}

TEST(RearView, aSensorWithAShortRangeSeesOnlyTheNearPart)
{
  const auto view = look_back(
    left_lane, station(ego_rear), -1.0, {Eye{{0.4, 0.0}, 30.0}}, {}, RearViewParameters{});
  EXPECT_NEAR(view.length, 29.0, 2.0);
}
