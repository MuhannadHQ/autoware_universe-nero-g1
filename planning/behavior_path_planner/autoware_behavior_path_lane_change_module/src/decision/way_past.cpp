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

#include "autoware/behavior_path_lane_change_module/decision/way_past.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
namespace
{
struct Corner
{
  double along;   // [m] ahead of the reference point of the body it is seen from
  double beside;  // [m] to its left
};

/// the corners of `body`, in order around it, as seen from `from`
std::array<Corner, 4> corners_seen_from(const Body & from, const Body & body)
{
  const double dx = body.x - from.x;
  const double dy = body.y - from.y;
  const double along = dx * std::cos(from.yaw) + dy * std::sin(from.yaw);
  const double beside = -dx * std::sin(from.yaw) + dy * std::cos(from.yaw);
  const double c = std::cos(body.yaw - from.yaw);
  const double s = std::sin(body.yaw - from.yaw);
  const auto at = [&](const double x, const double y) {
    return Corner{along + x * c - y * s, beside + x * s + y * c};
  };
  return {
    at(body.front, body.half_width), at(body.front, -body.half_width),
    at(-body.rear, -body.half_width), at(-body.rear, body.half_width)};
}

/// the part of `corners` that lies in the strip of a body with this half width: [nearest, farthest]
/// along it, nothing when it is all beside the strip
std::optional<std::array<double, 2>> part_in_strip(
  const std::array<Corner, 4> & corners, const double half_width)
{
  double nearest = std::numeric_limits<double>::max();
  double farthest = std::numeric_limits<double>::lowest();
  const auto add = [&](const double along) {
    nearest = std::min(nearest, along);
    farthest = std::max(farthest, along);
  };
  for (std::size_t i = 0; i < corners.size(); ++i) {
    const auto & a = corners.at(i);
    const auto & b = corners.at((i + 1) % corners.size());
    if (std::abs(a.beside) < half_width) add(a.along);
    for (const double edge : {-half_width, half_width}) {
      if ((a.beside - edge) * (b.beside - edge) >= 0.0) continue;
      add(a.along + (edge - a.beside) / (b.beside - a.beside) * (b.along - a.along));
    }
  }
  if (nearest > farthest) return {};
  return std::array<double, 2>{nearest, farthest};
}
}  // namespace

double room_between(const Body & a, const Body & b)
{
  double room = std::numeric_limits<double>::max();
  // two rectangles apart are nearest at a corner of one of them, or their sides cross
  for (const auto & [from, other] : {std::array{a, b}, std::array{b, a}}) {
    const auto corners = corners_seen_from(from, other);
    for (const auto & corner : corners) {
      const double along = std::max({0.0, corner.along - from.front, -from.rear - corner.along});
      const double beside = std::max(0.0, std::abs(corner.beside) - from.half_width);
      room = std::min(room, std::hypot(along, beside));
    }
    const auto part = part_in_strip(corners, from.half_width);
    if (part && part->front() < from.front && part->back() > -from.rear) return 0.0;
  }
  return room;
}

WayPast way_past(const std::vector<Body> & way, const Body & standing)
{
  WayPast past{false, std::numeric_limits<double>::max(), {}};
  if (way.empty()) return past;
  const auto seen_at_end = corners_seen_from(way.back(), standing);
  past.is_passed = std::all_of(seen_at_end.begin(), seen_at_end.end(), [&](const auto & corner) {
    return corner.along < -way.back().rear;
  });
  if (!past.is_passed) return past;

  const auto reach = [](const Body & body) {
    return std::hypot(std::max(body.front, body.rear), body.half_width);
  };
  for (const auto & body : way) {
    const double apart = std::hypot(body.x - standing.x, body.y - standing.y);
    if (apart - reach(body) - reach(standing) < past.room) {
      past.room = std::min(past.room, room_between(standing, body));
    }
    const auto part = part_in_strip(corners_seen_from(standing, body), standing.half_width);
    if (!part || part->front() + part->back() < standing.front - standing.rear) continue;
    const double ahead = std::max(0.0, part->front() - standing.front);
    past.ahead = std::min(past.ahead.value_or(ahead), ahead);
  }
  return past;
}

WayUpTo way_up_to(const std::vector<Body> & way, const Body & other)
{
  WayUpTo up_to{std::numeric_limits<double>::max(), {}, {}};
  double driven = 0.0;
  for (std::size_t i = 0; i < way.size(); ++i) {
    const auto & body = way.at(i);
    if (i > 0) driven += std::hypot(body.x - way.at(i - 1).x, body.y - way.at(i - 1).y);
    up_to.room = std::min(up_to.room, room_between(other, body));
    const auto part = part_in_strip(corners_seen_from(body, other), body.half_width);
    if (!part || part->back() < -body.rear) continue;
    const double clear = std::max(0.0, part->front() - body.front);
    up_to.clear = std::min(up_to.clear.value_or(clear), clear);
    if (i + 1 == way.size()) up_to.until = driven + clear;
  }
  return up_to;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
