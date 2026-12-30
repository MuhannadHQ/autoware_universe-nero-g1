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

/// A parking task: one parking move of one route. A route that begins in the spot at home has two of
/// them, out of the spot and the pull-in at its end, and a new route can come at any moment. So
/// whatever is said about parking names its task: what was said about another one is no word about
/// this one, however late it comes.
/// The scenario selector alone orders a task (it stands beside Parking in activating_scenarios) and
/// says when it is over ("Done" and the name, beside it). The parking planner does what is ordered
/// and answers with the name of the task it has completed. The arrival check listens to the selector.
/// The route message, not the route: a second leg keeps the uuid and has another goal and stamp.
namespace parking_task
{
constexpr char pull_in_move[] = "PullIn ";  // at a customer, beside the lane
constexpr char spot_move[] = "Spot ";       // at a registered spot: out of it or into it

/// \param[in] route: whatever carries the header and the uuid of the route message
template <class Route>
std::string name(const char * move, const Route & route)
{
  const auto & stamp = route.header.stamp;
  return move + autoware_utils::to_hex_string(route.uuid) + " " + std::to_string(stamp.sec) + "." +
         std::to_string(stamp.nanosec);
}
template <class Route>
std::string pull_in(const Route & route)
{
  return name(pull_in_move, route);
}
template <class Route>
std::string spot(const Route & route)
{
  return name(spot_move, route);
}
inline std::string done(const std::string & task)
{
  return "Done " + task;
}

/// what the scenario selector orders; empty: it names no task (a selector that does not know them)
inline std::string ordered(const autoware_internal_planning_msgs::msg::Scenario & scenario)
{
  for (const auto & s : scenario.activating_scenarios) {
    if (s.rfind(pull_in_move, 0) == 0 || s.rfind(spot_move, 0) == 0) return s;
  }
  return {};
}
inline bool is_done(
  const autoware_internal_planning_msgs::msg::Scenario & scenario, const std::string & task)
{
  const auto & s = scenario.activating_scenarios;
  return std::find(s.begin(), s.end(), done(task)) != s.end();
}
}  // namespace parking_task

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

/// Is a vehicle that pulls in at this goal still there? The distance, not the area: where the lane bends it
/// follows the lane out of the area on its way past the place and back.
inline bool at_pull_in(
  const geometry_msgs::msg::Pose & goal, const geometry_msgs::msg::Point & point)
{
  constexpr double reach = 16.0;  // [m] as the area; the furthest it drives itself is 12 m past the goal
  return std::hypot(point.x - goal.position.x, point.y - goal.position.y) < reach;
}
}  // namespace autoware::freespace_planner

#endif  // AUTOWARE__FREESPACE_PLANNER__ENDS_WITH_PULL_IN_HPP_
