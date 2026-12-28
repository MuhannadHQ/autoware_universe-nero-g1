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

#include <geometry_msgs/msg/point.hpp>

#include <boost/geometry/algorithms/within.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/LaneletMap.h>
#include <lanelet2_core/geometry/Polygon.h>

#include <algorithm>
#include <string>

namespace autoware::freespace_planner
{
/// Does a route to this goal end with the vehicle pulling in beside the lane? It does when the goal
/// lies on a road lanelet inside a parking lot, and not in a registered parking spot (home).
/// The planner that pulls in, the scenario selector that hands over to it and the arrival check
/// that waits for it all ask this function. It goes through the whole map: ask once per route.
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
  const auto lots = lanelet::utils::query::getAllParkingLots(map);
  if (std::none_of(lots.begin(), lots.end(), [&](const auto & lot) {
        return boost::geometry::within(p, lanelet::utils::to2D(lot).basicPolygon());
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
}  // namespace autoware::freespace_planner

#endif  // AUTOWARE__FREESPACE_PLANNER__ENDS_WITH_PULL_IN_HPP_
