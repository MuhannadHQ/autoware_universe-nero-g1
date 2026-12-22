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

#include "autoware/behavior_path_lane_change_module/decision/stop_place.hpp"

#include <algorithm>

namespace autoware::behavior_path_planner::lane_change::decision
{
namespace
{
constexpr double lag = 0.5;           // [s] until the robot brakes
constexpr double gentle_brake = 1.0;  // [m/s2]
constexpr double firm_brake = 2.0;    // [m/s2]
constexpr double passed = 0.5;        // [m]
}  // namespace

double gentle_stop_way(const double speed)
{
  return lag * speed + speed * speed / (2.0 * gentle_brake);
}

double firm_stop_way(const double speed)
{
  return lag * speed + speed * speed / (2.0 * firm_brake);
}

std::optional<double> StopPlace::update(const StopRequest & now)
{
  const double gentle = gentle_stop_way(now.speed);
  std::optional<double> ahead;
  if (now.wanted >= gentle) {
    ahead = now.wanted;
  } else {
    const double soonest = std::min(gentle, now.latest);
    const double kept = place_ ? *place_ - now.station : soonest;
    if (kept >= -passed && kept < soonest) {
      ahead = std::max(kept, now.wanted);
    } else if (gentle <= now.latest || firm_stop_way(now.speed) <= now.latest) {
      ahead = soonest;
    }
  }
  if (!ahead) {
    place_.reset();
    return {};
  }
  place_ = now.station + *ahead;
  return ahead;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
