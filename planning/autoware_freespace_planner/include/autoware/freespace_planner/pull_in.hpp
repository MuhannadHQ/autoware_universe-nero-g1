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
/// A place parallel to the lane
struct Offset
{
  double along;  // [m] along the lane from the goal, + = ahead
  double right;  // [m] to the right of the vehicle's own line
};

/// [m] the places reach so far along the lane, to either side of the goal
constexpr double reach = 5.0;
/// [m] to the right: a place further away lies beside another lane
constexpr double most_right = 5.0;
/// [m] the place nearest to the lane: a vehicle that moves to the side by less than its own width
/// (0.82 m) gets no way with one reverse
constexpr double least_right = 1.0;

/// The places in the order they are looked at; the first one that can be entered is taken.
/// The goal is the customer's house, on the right: the nearest to it along the lane comes first,
/// before it or behind it, and there the furthest to the right (Ahmed, 2026-12-29).
std::vector<Offset> offsets();

/// Would a vehicle in this place stand in front of a car that waits to come out: one that drove a
/// moment ago and now stands beside the lane, within the place's length? A parked car does not
/// count. (People: people.hpp)
/// \param[in] drove_just_now: the object drove in the last seconds
/// \param[in] own_line: [m] how far the vehicle's own line in the lane lies to the left of the
/// place
bool a_car_waits(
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
  size_t next{0};         // the place a look goes on with in the next cycle; 0 = no look is going on
  Refused so_far;         // ... why those before it could not be taken
  std::optional<Offset> closer;  // ... a way leads into this one, but nearer to somebody than the aim
  std::optional<size_t> again;   // ... it had come this far when it found one, and asks the nearer ones once more
  std::string reason;     // why there is none
  bool looked{false};     // at all places, and none could be taken
  Refused refused;        // ... why, at the last look
};
}  // namespace autoware::freespace_planner::pull_in

#endif  // AUTOWARE__FREESPACE_PLANNER__PULL_IN_HPP_
