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

#ifndef AUTOWARE__FREESPACE_PLANNER__ROOM_HPP_
#define AUTOWARE__FREESPACE_PLANNER__ROOM_HPP_

#include <autoware/freespace_planning_algorithms/abstract_algorithm.hpp>

#include <autoware_planning_msgs/msg/trajectory_point.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <array>
#include <cstdint>
#include <deque>
#include <utility>
#include <vector>

/// The room between the vehicle's body and what is closed on the parking map, the way it takes to
/// stand, and how fast it may roll with that room while it pulls in
namespace autoware::freespace_planner::room
{
/// [m] in the frame of the map: the middle of a cell
using Cell = std::array<double, 2>;

/// The closed cells (taken or unknown) not further than `reach` from the box round these points
std::vector<Cell> closed_cells(
  const nav_msgs::msg::OccupancyGrid & map, const int closed_from,
  const std::vector<geometry_msgs::msg::Point> & points, const double reach);

/// The vehicle's body where it stands at a pose
class Body
{
public:
  Body(
    const geometry_msgs::msg::Pose & pose,
    const freespace_planning_algorithms::VehicleShape & vehicle);

  /// What is beside its line of travel is passed, what is on it is met
  enum Side : size_t { LEFT, RIGHT, FRONT, REAR };
  /// How far it is from the body to there [m], 0 = under it, and on which side of the body
  std::pair<double, Side> look(const Cell & at) const;
  const geometry_msgs::msg::Point & middle() const { return middle_; }

private:
  geometry_msgs::msg::Point middle_;
  double cos_, sin_, half_length_, half_width_;
};

/// [m] from the moment something comes onto the map until the vehicle stands
double stopping_distance(const double speed);
/// [m/s] the speed from which it stands within that distance
double speed_to_stand_within(const double distance);

/// How fast the vehicle may roll while it pulls in: as many metres a second as it has metres of
/// room, wherever it can still be before it stands. The lidars cannot tell a child from a post, so
/// it is one rule for everything on the map. It limits how hard the vehicle and somebody it does
/// not know can meet; no distance to somebody who walks up to it follows from it.
/// (T-2119_corner_points, 2026-12-30: somebody who was not in the list of objects was passed at
/// 0.23 m with 0.61 m/s)
/// In reverse it asks for no more than `fastest_backwards`, however much room there is: who steps
/// behind the tail at the last moment is touched at about that speed, no brake is in time for that.
/// (While the vehicle sets off the velocity smoother goes over it: 0.44 m/s at 0.35)
class SpeedByRoom
{
public:
  /// \param[in] fastest_backwards: [m/s] from `slowest` to `fastest_planned`, anything else throws
  explicit SpeedByRoom(const double fastest_backwards);

  /// [m/s] with no room at all: the velocity smoother starts a standing vehicle from 0.25 on
  static constexpr double slowest = 0.28;
  /// [m/s] a pull-in is planned with: a limit above it would limit nothing
  static constexpr double fastest_planned = 1.0;
  /// [s] everywhere the lowest speed of that long counts: a thing that is on the map in every other
  /// cycle makes no jerks (as long as the hold for road users waits before it goes on)
  static constexpr double remembered = 1.0;

  /// A piece of a plan, from one change of direction to the next
  struct Piece
  {
    int64_t plan;  // its stamp
    size_t from;   // its first point
  };

  /// How fast is the way with the room there is now? Asked in every cycle, also while the vehicle
  /// waits: somebody the lidars lose for a moment is not forgotten
  /// \param[in] way: ahead or in reverse, at the speeds it was planned with
  /// \param[in] vehicle_now: its pose now. It is not exactly on its way (up to 0.3 m beside it
  /// were measured): over the stretch it needs to stand the room counts beside the way and as far
  /// beside it as the vehicle is now, whichever is less
  /// \param[in] now_s: [s] the time of this cycle
  void look(
    const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & way,
    const geometry_msgs::msg::Pose & vehicle_now, const Piece & piece,
    const nav_msgs::msg::OccupancyGrid & map, const int closed_from,
    const freespace_planning_algorithms::VehicleShape & vehicle, const double now_s);
  /// Lowers the speeds of the way last looked at where there is too little room for them
  void limit(std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & way) const;

private:
  struct Speeds
  {
    double time;               // [s]
    std::vector<double> most;  // [m/s] at each point of the way
  };
  double fastest_backwards_;  // [m/s]
  Piece piece_{0, 0};
  std::deque<Speeds> last_;
};
}  // namespace autoware::freespace_planner::room

#endif  // AUTOWARE__FREESPACE_PLANNER__ROOM_HPP_
