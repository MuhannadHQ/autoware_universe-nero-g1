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

#ifndef AUTOWARE__FREESPACE_PLANNER__PULL_IN_HPP_
#define AUTOWARE__FREESPACE_PLANNER__PULL_IN_HPP_

#include <autoware/freespace_planning_algorithms/abstract_algorithm.hpp>

#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <optional>
#include <string>
#include <vector>

/// Pulling in at a stop on a lane inside a parking lot: which place beside the lane
namespace autoware::freespace_planner::pull_in
{
/// A place parallel to the lane, seen from where the vehicle stopped
struct Offset
{
  double along;  // [m] along the lane, + = ahead
  double right;  // [m] to the right of the vehicle's own line
};

/// The places in the order they are looked at; the first one that can be entered is taken.
/// 2.0 m to the right and more, nearest to the stop first: metres along + 2 x metres beyond 2.0 (a
/// grid of places sorted by weighted distance, as in Autoware's goal planner, goal_searcher.cpp).
/// Only after all of these the ones closer to the lane, down to 1.2 m, the furthest from it first.
std::vector<Offset> offsets();

/// Would a vehicle in this place stand in front of somebody who waits?
/// A person who stands beside it, on the side away from the lane; or a car that drove a moment ago
/// and now stands beside the lane, within the place's length: it waits to come out. A parked car
/// does not count.
/// \param[in] drove_just_now: the object drove in the last seconds
/// \param[in] own_line: [m] how far the vehicle's own line in the lane lies to the left of the
/// place
bool somebody_waits(
  const autoware_perception_msgs::msg::PredictedObject & object, const bool drove_just_now,
  const geometry_msgs::msg::Pose & place, const double own_line,
  const freespace_planning_algorithms::VehicleShape & vehicle);

/// Why the places looked at could not be taken: how many for which reason, each place once
struct Refused
{
  int taken{0};     // something stands in the place
  int waits{0};     // somebody waits there
  int blocked{0};   // something stands on every way into it
  int not_seen{0};  // a way into it is free, but leads over ground no lidar has seen
  int no_way{0};    // no way fits
};
std::string to_text(const Refused & refused);

/// What has been decided on this route
struct State
{
  std::optional<bool> wanted;                     // the route ends where the vehicle pulls in
  std::optional<geometry_msgs::msg::Pose> stop;   // where it stood when it first looked for a place
  std::optional<geometry_msgs::msg::Pose> place;  // the place taken
  bool changed{false};                            // for another one: that happens once
  double since{-1.0};     // [s] there is neither a plan nor a way since then
  double tried_at{-1e9};  // [s] last looked for a way
  std::string reason;     // why there is none
  bool looked{false};     // at all places, and none could be taken
  Refused refused;        // ... why, at the last look
};
}  // namespace autoware::freespace_planner::pull_in

#endif  // AUTOWARE__FREESPACE_PLANNER__PULL_IN_HPP_
