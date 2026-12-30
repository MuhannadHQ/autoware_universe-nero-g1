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

#ifndef AUTOWARE__SCENARIO_SELECTOR__PARKING_MOVE_HPP_
#define AUTOWARE__SCENARIO_SELECTOR__PARKING_MOVE_HPP_

#include <string>
#include <vector>

namespace autoware::scenario_selector
{
/** what start_planner says about one way out, in its cooperate status */
struct PullOutEntry
{
  double age_s;  // by the entry's own stamp: the list is stamped anew every cycle, a finished entry
                 // stays in it up to 10 s
  bool safe;     // it has found a way it may drive
};

struct ParkingMoveInput
{
  std::string scenario;  // autoware_internal_planning_msgs/Scenario
  double speed_mps;      // the newest sample, so that the first movement counts
  std::vector<PullOutEntry> pull_out_entries;  // empty: start_planner says nothing
};

struct ParkingMoveParam
{
  double standing_speed_mps;  // up to this speed the vehicle stands
  double entry_timeout_s;     // an older entry says nothing any more
};

/** Does the vehicle park, pull in or pull out?
 *  Yes in the scenario Parking: out of a parking space, into one, and the pull-in at the end of a
 * route, also while the vehicle stands there afterwards. When it leaves the side of a lane the
 * scenario is LaneDriving. There it is yes as long as the vehicle stands and start_planner still
 * looks for a way; from the first movement on it drives: no. Anything that is missing, old or no
 * number is a no. */
bool is_parking_move(const ParkingMoveInput & input, const ParkingMoveParam & param);
}  // namespace autoware::scenario_selector

#endif  // AUTOWARE__SCENARIO_SELECTOR__PARKING_MOVE_HPP_
