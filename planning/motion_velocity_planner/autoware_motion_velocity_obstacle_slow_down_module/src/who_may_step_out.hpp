// Copyright 2027 TIER IV, Inc.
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

#ifndef WHO_MAY_STEP_OUT_HPP_
#define WHO_MAY_STEP_OUT_HPP_

#include <algorithm>

namespace autoware::motion_velocity_planner
{
// How fast we pass a person who stands beside our way. They may set off at any moment, whatever way we have left to them, and they need
// gap / walking speed to get to us. We go on as we are until our brake acts, and then get slower as our brake can. So we drive no faster
// than lets us be down to the speed we have right beside a person when they get to us. Near them that is this speed itself, farther aside it
// rises by itself until it is no limit any more: no edge beside our way, and no speed of its own for any distance.
struct WhoMayStepOut
{
  double walking_speed{};       // [m/s] theirs, from the first moment on
  double time_until_braking{};  // [s] from their first step until our brake acts: seen as walking, a stop asked for, the brake's own delay
  double speed_beside_us{};     // [m/s] ours when they get to us
  double soft_deceleration{};   // [m/ss] how our brake begins ...
  double soft_time{};           // [s] ... for so long ...
  double jerk{};                // [m/sss] ... then it rises ...
  double full_deceleration{};   // [m/ss] ... to this
  double fastest{};             // [m/s] we never drive faster: who is so far aside that this is allowed sets no limit

  double speed(const double gap) const
  {
    const double braking = std::max(0.0, gap / walking_speed - time_until_braking);
    const double soft = std::min(braking, soft_time);
    const double rising = std::min(braking - soft, (full_deceleration - soft_deceleration) / jerk);
    const double full = braking - soft - rising;
    return speed_beside_us + soft_deceleration * (soft + rising) + 0.5 * jerk * rising * rising + full_deceleration * full;
  }

  // [m] beside us: who is farther aside sets no limit
  double reach() const
  {
    double near = 0.0;
    double far = walking_speed * (time_until_braking + soft_time + fastest / soft_deceleration);
    for (int i = 0; i < 40; ++i) {
      const double middle = 0.5 * (near + far);
      (speed(middle) < fastest ? near : far) = middle;
    }
    return far;
  }
};
}  // namespace autoware::motion_velocity_planner

#endif  // WHO_MAY_STEP_OUT_HPP_
