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
#include "autoware/behavior_path_lane_change_module/decision/angled_change.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autoware::behavior_path_planner::lane_change::decision
{
double time_until_inside(const ShiftShape & shape, const double body_width)
{
  constexpr double margin = 0.1;  // [m] past the line
  constexpr double step = 1e-3;   // [s]
  const double jerk = shape.lateral_jerk;
  const double most = shape.lateral_acceleration;
  if (shape.shift <= 0.0 || jerk <= 0.0 || most <= 0.0) return std::numeric_limits<double>::max();
  double rising = most / jerk;
  double constant =
    (std::sqrt(most * most + 4.0 * jerk * jerk * shape.shift / most) - 3.0 * most) / (2.0 * jerk);
  if (constant < 0.0) {
    constant = 0.0;
    rising = std::cbrt(shape.shift / (2.0 * jerk));
  }
  const double total = 4.0 * rising + 2.0 * constant;
  const double needed = 0.5 * shape.shift + 0.5 * body_width + margin;
  const auto jerk_at = [&](const double t) {
    if (t < rising) return jerk;
    if (t < rising + constant) return 0.0;
    if (t < 3.0 * rising + constant) return -jerk;
    if (t < 3.0 * rising + 2.0 * constant) return 0.0;
    return jerk;
  };
  double acceleration = 0.0;
  double speed = 0.0;
  double offset = 0.0;
  for (double t = 0.0; t < total; t += step) {
    acceleration += jerk_at(t) * step;
    speed += acceleration * step;
    offset += speed * step;
    if (offset >= needed) return t;
  }
  return total;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
