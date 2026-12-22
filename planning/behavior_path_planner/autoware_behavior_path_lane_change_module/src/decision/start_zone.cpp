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
#include "autoware/behavior_path_lane_change_module/decision/start_zone.hpp"

#include <algorithm>
#include <limits>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
double start_zone(
  const int changes_due, const std::vector<Junction> & junctions, const double preparation,
  const StartZoneParameters & p)
{
  // The one nearest to the exit first: it may push the zone's start into the next one.
  auto nearest_first = junctions;
  std::sort(nearest_first.begin(), nearest_first.end(), [](const auto & a, const auto & b) {
    return a.end_before_exit < b.end_before_exit;
  });
  double zone = p.reserve + p.per_change * std::max(1, changes_due);
  for (const auto & junction : nearest_first) {
    if (junction.end_before_exit >= zone) break;
    zone += junction.length + preparation;
  }
  return zone;
}

TurnAhead find_turn(const std::vector<LanePiece> & pieces, const double driven)
{
  TurnAhead turn;
  turn.distance = -driven;
  for (const auto & piece : pieces) {
    // a piece that goes straight on may lie right before the turn
    if (piece.turns) {
      turn.exists = true;
      return turn;
    }
    turn.is_change_due_before = turn.is_change_due_before || piece.is_change_due;
    turn.distance += piece.length;
  }
  turn.distance = std::numeric_limits<double>::max();
  return turn;
}

bool may_start_before(const TurnAhead & turn, const double needed)
{
  if (!turn.exists) return true;
  return turn.is_change_due_before && turn.distance > needed;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
