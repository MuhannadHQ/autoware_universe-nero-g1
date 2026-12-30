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

#include "autoware/scenario_selector/parking_move.hpp"

#include <autoware_internal_planning_msgs/msg/scenario.hpp>

#include <algorithm>
#include <cmath>

namespace autoware::scenario_selector
{
bool is_parking_move(const ParkingMoveInput & input, const ParkingMoveParam & param)
{
  if (input.scenario == autoware_internal_planning_msgs::msg::Scenario::PARKING) return true;

  // [s] a stamp of another program on this computer may lie this much ahead; more means that the
  // clock ran backwards
  constexpr double ahead_s = 0.1;
  const bool stands = std::abs(input.speed_mps) <= param.standing_speed_mps;
  const bool looks_for_a_way = std::any_of(
    input.pull_out_entries.begin(), input.pull_out_entries.end(), [&](const PullOutEntry & entry) {
      return !entry.safe && -ahead_s <= entry.age_s && entry.age_s <= param.entry_timeout_s;
    });
  return stands && looks_for_a_way;
}
}  // namespace autoware::scenario_selector
