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

#include "autoware/behavior_path_lane_change_module/decision/rear_view.hpp"

#include <algorithm>
#include <cmath>

namespace autoware::behavior_path_planner::lane_change::decision
{
namespace
{
constexpr double step = 1.0;       // [m] between the places looked at
constexpr double near_side = 0.6;  // [m] beside the centre line: half of a car there is enough

double cross(const Point & a, const Point & b, const Point & c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

/// does the line of sight touch the convex outline?
bool hides(const std::vector<Point> & outline, const Point & eye, const Point & place)
{
  // the part of the line of sight that is inside every edge's half plane (Cyrus-Beck)
  if (outline.size() < 3) return false;
  double area = 0.0;
  for (std::size_t i = 1; i + 1 < outline.size(); ++i) {
    area += cross(outline[0], outline[i], outline[i + 1]);
  }
  const double turn = area >= 0.0 ? 1.0 : -1.0;
  double enter = 0.0;
  double leave = 1.0;
  for (std::size_t i = 0; i < outline.size(); ++i) {
    const auto & a = outline[i];
    const auto & b = outline[(i + 1) % outline.size()];
    const double from = turn * cross(a, b, eye);
    const double to = turn * cross(a, b, place);
    if (from < 0.0 && to < 0.0) return false;
    if (from < 0.0) enter = std::max(enter, from / (from - to));
    if (to < 0.0) leave = std::min(leave, from / (from - to));
  }
  return enter <= leave;
}

const SeenObject * who_hides(
  const std::vector<SeenObject> & objects, const Point & eye, const Point & place)
{
  for (const auto & object : objects) {
    if (!object.is_car_in_target_lane && hides(object.outline, eye, place)) return &object;
  }
  return nullptr;
}
}  // namespace

double needed_view(const double ego_speed, const RearViewParameters & p)
{
  const double faster = std::max(0.0, p.hidden_speed - ego_speed);
  const double need =
    faster * p.reaction_time + faster * faster / (2.0 * p.brake) + ego_speed * p.time_gap;
  return std::min(need, p.range);
}

RearView look_back(
  const std::vector<LaneFrame> & ways, const double ego_rear_station, const double ego_side,
  const std::vector<Eye> & eyes, const std::vector<SeenObject> & objects,
  const RearViewParameters & p)
{
  RearView view{p.range, {}};
  double nearest_car = -p.range;  // [m] station relative to the ego's rear
  for (const auto & object : objects) {
    const double front = object.front - ego_rear_station;
    if (object.is_car_in_target_lane && front < 0.0) nearest_car = std::max(nearest_car, front);
  }
  for (const auto & way : ways) {
    if (way.empty()) continue;
    for (double back = 0.0; back < std::min(view.length, -nearest_car); back += step) {
      const auto here = way.at(ego_rear_station - back);
      if (!here) break;  // the map ends there
      const Point centre = here->first;
      const double heading = here->second;
      const Point near{
        centre.x - std::sin(heading) * ego_side * near_side,
        centre.y + std::cos(heading) * ego_side * near_side};
      const SeenObject * hidden_by = nullptr;
      const bool is_seen = std::any_of(eyes.begin(), eyes.end(), [&](const Eye & eye) {
        if (std::hypot(centre.x - eye.position.x, centre.y - eye.position.y) > eye.range) {
          return false;
        }
        for (const auto & place : {near, centre}) {
          const auto * by = who_hides(objects, eye.position, place);
          if (by == nullptr) return true;
          hidden_by = by;
        }
        return false;
      });
      if (is_seen) continue;
      view = {back, hidden_by != nullptr ? hidden_by->id : ""};
      break;
    }
  }
  return view;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
