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

#include "autoware/behavior_path_lane_change_module/decision/lean.hpp"

#include <algorithm>
#include <cmath>

namespace autoware::behavior_path_planner::lane_change::decision
{
namespace
{
constexpr double still = 0.1;  // [m/s] neither faster nor slower than the robot

/// [s] until the object is beside the robot; 0 = it is there
double time_to_beside(const SideObject & object, const LeanParameters & p)
{
  const bool is_behind = object.behind > object.ahead;
  const double gap = std::max(object.behind, object.ahead);
  if (gap <= p.beside) return 0.0;
  const double closing = is_behind ? object.faster : -object.faster;
  constexpr double never = std::numeric_limits<double>::max();
  if (closing <= still) return never;
  if (!is_behind || object.slowing <= 0.0) return gap / closing;
  // a car behind that brakes to let the robot in does not come alongside; it may brake less soon
  const double braking = 0.5 * object.slowing;
  const double left = closing * closing - 2.0 * braking * gap;
  return left > 0.0 ? (closing - std::sqrt(left)) / braking : never;
}

/// [m] beyond the line at the time it passes the robot
double beyond_line_when_beside(
  const SideObject & object, const double arrival, const LeanParameters & p)
{
  if (object.side_speed > -p.coming_speed || arrival > p.max_coming_time) return object.beyond_line;
  double beside_for = p.max_coming_time;
  if (object.faster > still) {
    beside_for = std::clamp(-object.ahead / object.faster, 0.0, p.max_coming_time);
  }
  return object.beyond_line + std::max(object.side_speed, -1.0) * beside_for;
}
}  // namespace

bool is_on_change_side(const SideObject & object, const RobotInLane & robot)
{
  return robot.to_line + object.beyond_line >= -robot.half_width;
}

std::optional<SideObject> beside_in_own_lane(
  const std::string & id, const FilteredCar & car, const RobotInLane & robot)
{
  constexpr double overlap = 0.2;  // [m] of both bodies: it is behind or ahead, not beside
  const double near_side =
    car.lateral - car.width / 2.0 - robot.lateral;  // from the robot's middle
  if (near_side < robot.half_width - overlap || near_side >= robot.to_line) return {};
  SideObject side;
  side.id = id;
  side.behind = -robot.rear - (car.x + car.length / 2.0);
  side.ahead = car.x - car.length / 2.0 - robot.front;
  side.faster = car.speed - robot.speed;
  side.beyond_line = near_side - robot.to_line;
  side.side_speed = car.lateral_speed;
  side.slowing = std::max(0.0, -car.acceleration);
  return side;
}

LeanLimit limit_lean(
  const std::vector<SideObject> & objects, const double to_line, const LeanParameters & p)
{
  LeanLimit limit;
  for (const auto & object : objects) {
    const double arrival = time_to_beside(object, p);
    if (arrival > p.look_ahead) continue;
    const double offset = to_line + beyond_line_when_beside(object, arrival, p) - p.side_room;
    if (offset >= limit.offset) continue;
    const bool is_coming = object.side_speed < -p.coming_speed;
    const double time_left =
      is_coming ? 0.0 : std::clamp(arrival - p.back_early, 0.0, p.max_back_time);
    limit = {offset, time_left, object.id};
  }
  return limit;
}

LeanLevel::Level LeanLevel::update(
  const double time, const double wanted, const LeanLimit & limit, const LeanParameters & p)
{
  constexpr double same = 0.05;  // [m] the same car still holds the lean there
  constexpr double spare = 0.1;  // [m] above what is wanted: a lean that is not limited
  const double passed = std::clamp(time - updated_, 0.0, 0.5);
  updated_ = time;
  const double offset = std::clamp(limit.offset, 0.0, wanted + spare);
  if (offset < wanted && offset <= limit_ + same) {
    // a car that speeds up brings the time forward, nothing puts it off
    const double due = time + limit.time_left;
    due_ = due_ > time ? std::min(due_, due) : due;
  }
  if (offset < limit_) {
    limit_ = offset;
    if (offset < wanted) lowered_ = time;
  } else if (time - lowered_ > p.stay_back) {
    limit_ = std::min(offset, limit_ + p.out_again_speed * passed);
  }
  Level level;
  level.offset = std::min(wanted, limit_);
  level.time_left = std::max(0.0, due_ - time);
  level.is_for_car = limit_ < wanted - 0.02;
  return level;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
