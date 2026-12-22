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

#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__STOP_PLACE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__STOP_PLACE_HPP_

#include <optional>

// Where the robot stops during a change, while it waits and while it stays across the lanes. A stop
// that is worked out anew in every cycle runs on in front of the robot: this one stays where it was
// put.

namespace autoware::behavior_path_planner::lane_change::decision
{
/// All places are [m] ahead of the robot.
struct StopRequest
{
  double station{0.0};  ///< [m] driven: the axis on which a place stands still
  double speed{0.0};    ///< [m/s]
  double wanted{0.0};
  double latest{0.0};  ///< a stop beyond it is of no use
};

/// [m] a gentle stop takes, and one that is firm but no hard brake
[[nodiscard]] double gentle_stop_way(double speed);
[[nodiscard]] double firm_stop_way(double speed);

class StopPlace
{
public:
  /// The wanted place when a gentle stop gets there. Else the place set before; else the nearest one
  /// for a gentle stop, or the latest one when a firm stop gets there. Else nothing.
  std::optional<double> update(const StopRequest & now);
  void reset() { place_.reset(); }

private:
  std::optional<double> place_;  // [m] station
};
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__STOP_PLACE_HPP_
