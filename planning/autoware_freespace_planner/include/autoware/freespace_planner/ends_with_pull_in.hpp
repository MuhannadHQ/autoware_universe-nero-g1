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

#ifndef AUTOWARE__FREESPACE_PLANNER__ENDS_WITH_PULL_IN_HPP_
#define AUTOWARE__FREESPACE_PLANNER__ENDS_WITH_PULL_IN_HPP_

#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>

#include <autoware_utils/ros/uuid_helper.hpp>

#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>

#include <boost/geometry/algorithms/within.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/LaneletMap.h>
#include <lanelet2_core/geometry/Polygon.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace autoware::freespace_planner
{
/// Does a route to this goal end with the vehicle pulling in beside the lane? It does when the goal
/// lies on a road lanelet and not in a registered parking spot (home). The map says nothing about a
/// customer: no parking lot is drawn there.
/// The planner that pulls in, the scenario selector that hands over to it, the parking map and the
/// arrival check that waits for it all ask this function. It goes through the whole map: ask once
/// per route.
inline bool ends_with_pull_in(
  const lanelet::LaneletMapPtr & map, const geometry_msgs::msg::Point & goal)
{
  if (!map) return false;
  const lanelet::BasicPoint2d p(goal.x, goal.y);
  const auto lanes = lanelet::geometry::findWithin2d(map->laneletLayer, p, 0.0);
  if (std::none_of(lanes.begin(), lanes.end(), [](const auto & lane) {
        return lane.second.attributeOr(lanelet::AttributeName::Subtype, std::string()) == "road";
      })) {
    return false;
  }
  const auto spaces = lanelet::utils::query::getAllParkingSpaces(map);
  return std::none_of(spaces.begin(), spaces.end(), [&](const auto & space) {
    lanelet::ConstPolygon3d spot;
    return space.hasAttribute("nero_spot") &&
           lanelet::utils::lineStringWithWidthToPolygon(space, &spot) &&
           boost::geometry::within(p, lanelet::utils::to2D(spot).basicPolygon());
  });
}

/// A route that begins in the spot at home has two parking moves: out of the spot, and the pull-in at
/// its end. Which one the Parking scenario is about, the scenario selector knows from its own states.
/// It says so in the same message: this word stands beside Parking in activating_scenarios. The
/// parking planner and the arrival check ask here and do not work it out themselves.
/// The word names its route: a node that has a new route already can still hold, or still receive,
/// what the selector said on the one before.
inline std::string pull_in_scenario(const unique_identifier_msgs::msg::UUID & route)
{
  return "PullIn " + autoware_utils::to_hex_string(route);
}

inline bool is_pulling_in(
  const autoware_internal_planning_msgs::msg::Scenario & scenario,
  const unique_identifier_msgs::msg::UUID & route)
{
  const auto & s = scenario.activating_scenarios;
  return std::find(s.begin(), s.end(), pull_in_scenario(route)) != s.end();
}

/// Where the vehicle may drive beside the lanes when it pulls in at this goal, and where the ground
/// is looked at on the way there: a rectangle along the goal's heading. Its corners, against the
/// clock.
/// A place lies at most 5 m from the goal along the lane and 5 m to the right (pull_in.hpp); the
/// vehicle drives up to 7 m past it, turns out to the left by 0.35 m at most, and needs its own
/// length and margin round all of that. The lidar recordings of the customer stops, on which all of
/// it was tried, cover this ground (December 2026).
inline lanelet::BasicPolygon2d pull_in_area(const geometry_msgs::msg::Pose & goal)
{
  constexpr double ahead = 14.0;   // [m]
  constexpr double behind = 16.0;  // [m]
  constexpr double right = 8.0;    // [m]
  constexpr double left = 2.5;     // [m]
  const auto & q = goal.orientation;
  const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  lanelet::BasicPolygon2d area;
  for (const auto & [u, v] : std::array<std::array<double, 2>, 4>{
         {{-behind, -right}, {ahead, -right}, {ahead, left}, {-behind, left}}}) {
    area.emplace_back(
      goal.position.x + u * std::cos(yaw) - v * std::sin(yaw),
      goal.position.y + u * std::sin(yaw) + v * std::cos(yaw));
  }
  return area;
}

inline bool in_pull_in_area(
  const geometry_msgs::msg::Pose & goal, const geometry_msgs::msg::Point & point)
{
  return boost::geometry::within(lanelet::BasicPoint2d(point.x, point.y), pull_in_area(goal));
}
}  // namespace autoware::freespace_planner

#endif  // AUTOWARE__FREESPACE_PLANNER__ENDS_WITH_PULL_IN_HPP_
