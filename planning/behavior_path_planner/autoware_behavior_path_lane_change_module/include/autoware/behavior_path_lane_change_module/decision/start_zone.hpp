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
/// \file
/// \brief From where on may a change begin? The robot keeps right on a long road, and
/// starts early enough to find its gap in a busy lane.

#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__START_ZONE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__START_ZONE_HPP_

#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
struct StartZoneParameters
{
  double reserve{130.0};     ///< [m] kept free before the lane leaves the route
  double per_change{150.0};  ///< [m] for every change that is due
  double hysteresis{
    30.0};  ///< [m] a change that waits already is withdrawn only so much farther out
};

/// A piece of the way where no change may start: a junction.
struct Junction
{
  double end_before_exit;  ///< [m] from its end to the place where the lane leaves the route
  double length;           ///< [m]
};

/// [m] before the place where the ego's lane leaves the route. Every junction in the zone makes it
/// longer by its length and by `preparation`, the way that is driven before the robot moves
/// sideways.
[[nodiscard]] double start_zone(
  int changes_due, const std::vector<Junction> & junctions, double preparation,
  const StartZoneParameters & p);

/// A piece of the ego's own lanes, in driving order.
struct LanePiece
{
  double length;       ///< [m]
  bool turns;          ///< a junction in which it does not go straight on
  bool is_change_due;  ///< the route asks for a change to the side in question from here on
};

/// Where the ego's lanes turn next.
struct TurnAhead
{
  bool exists{false};
  double distance{0.0};              ///< [m] to its start, the largest number where none exists
  bool is_change_due_before{false};  ///< and not only on the road behind it
};

/// `driven` [m] is the ego's place on the first piece.
[[nodiscard]] TurnAhead find_turn(const std::vector<LanePiece> & pieces, double driven);

/// May a change start to signal before the turn? It needs `needed` metres to be done by then. The
/// preferred lanes of a route reach back from the goal as far as they connect: where none of the
/// lanes before the turn asks for the change, it belongs to the road behind the turn and the lamp
/// to the turn itself.
[[nodiscard]] bool may_start_before(const TurnAhead & turn, double needed);
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__START_ZONE_HPP_
