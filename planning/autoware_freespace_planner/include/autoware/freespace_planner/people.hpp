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

#ifndef AUTOWARE__FREESPACE_PLANNER__PEOPLE_HPP_
#define AUTOWARE__FREESPACE_PLANNER__PEOPLE_HPP_

#include <autoware/freespace_planning_algorithms/abstract_algorithm.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>

#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/trajectory_point.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <vector>

/// People beside the vehicle that pulls in at a customer. Ahmed, 2026-12-28: 1.0 m is the aim, 0.5 m
/// is hard, between them the vehicle goes slower.
/// Here: the aim, the slower, and on which side of a customer it stands. The hard distance has its
/// owners: to who stands the map (expand_person_size of autoware_costmap_generator), to who walks
/// the hold for road users (neroPredictedHold).
namespace autoware::freespace_planner::people
{
constexpr double aim = 1.0;     // [m] body to person
constexpr double slowly = 0.5;  // [m/s] nearer than the aim: it stops within 0.5 m, 0.5 s to notice included

struct Person
{
  autoware_utils::Polygon2d outline;  // in the map
  double speed{0.0};                  // [m/s]
};

/// Somebody on foot, or on or beside a two-wheeler: the tracker takes one for the other. Now and
/// then it also calls a parked car a person: people and riders are at most 2.0 m long (recorded
/// 23 and 24 Dec 2026), those cars 3.6 m and more. The same as on the map.
bool is_person(const autoware_perception_msgs::msg::PredictedObject & object);

std::vector<Person> find(const autoware_perception_msgs::msg::PredictedObjects & objects);

/// [m] from the vehicle's body to the nearest person, 0 = touching, infinite = nobody
double gap(
  const geometry_msgs::msg::Pose & vehicle_pose, const std::vector<Person> & people,
  const freespace_planning_algorithms::VehicleShape & vehicle);

/// Would the vehicle in this place stand between somebody who waits and the house? The stop is the
/// customer's house, on the right of the lane: a person who stands between the lane and the place,
/// within its length, would have to walk round the vehicle to their door.
/// \param[in] own_line: [m] how far the vehicle's own line in the lane lies to the left of the
/// place
bool stands_before(
  const Person & person, const geometry_msgs::msg::Pose & place, const double own_line,
  const freespace_planning_algorithms::VehicleShape & vehicle);

/// Where the way leaves less than the aim to somebody, it is driven slowly, ahead or in reverse
/// \return at how many of the points
size_t slow_down(
  std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & way,
  const std::vector<Person> & people,
  const freespace_planning_algorithms::VehicleShape & vehicle);
}  // namespace autoware::freespace_planner::people

#endif  // AUTOWARE__FREESPACE_PLANNER__PEOPLE_HPP_
