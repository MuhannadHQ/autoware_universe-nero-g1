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

#ifndef AUTOWARE__FREESPACE_PLANNER__GROUND_SEEN_HPP_
#define AUTOWARE__FREESPACE_PLANNER__GROUND_SEEN_HPP_

#include <autoware/freespace_planning_algorithms/abstract_algorithm.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <cstdint>
#include <vector>

namespace autoware::freespace_planner
{
/// The ground a lidar has seen since the vehicle came to a place, and the ground it has stood on.
/// The costmap generator says what is seen now. From where the vehicle turns back, its own rear
/// hides part of the ground it is going to reverse over; it saw that ground from where it stood
/// before, and the ground does not move. What comes onto it is on the parking map.
class GroundSeen
{
public:
  void clear() { seen_.clear(); }
  /// \param[in] ground: on the cells of the parking map, 0 = seen, 100 = not seen at the moment: what was seen before stays, -1 = between
  /// two grounds of different height, with an edge no beam has met: that takes back what was seen there
  void add(const nav_msgs::msg::OccupancyGrid & ground);
  /// the vehicle stands there
  void add_body(
    const geometry_msgs::msg::Pose & pose,
    const freespace_planning_algorithms::VehicleShape & vehicle);
  /// all the ground under the vehicle's body, at every one of these poses
  bool under(
    const std::vector<geometry_msgs::msg::Pose> & poses,
    const freespace_planning_algorithms::VehicleShape & vehicle) const;

private:
  // the cells under the body; -1 = outside
  template <class F>
  bool for_cells(
    const geometry_msgs::msg::Pose & pose,
    const freespace_planning_algorithms::VehicleShape & vehicle, F && f) const;

  nav_msgs::msg::MapMetaData grid_;  // of the first map since clear()
  std::vector<uint8_t> seen_;        // empty = none yet
};
}  // namespace autoware::freespace_planner

#endif  // AUTOWARE__FREESPACE_PLANNER__GROUND_SEEN_HPP_
