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
#include "autoware/behavior_path_lane_change_module/decision/lane_frame.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace autoware::behavior_path_planner::lane_change::decision
{
LaneFrame::LaneFrame(const std::vector<Point> & centerline, const std::size_t origin)
{
  constexpr double min_segment = 1e-3;
  double station = 0.0;
  double origin_station = 0.0;
  for (std::size_t i = 0; i < centerline.size(); ++i) {
    const auto & point = centerline.at(i);
    if (!points_.empty()) {
      const double step = std::hypot(point.x - points_.back().x, point.y - points_.back().y);
      if (step > min_segment) {
        station += step;
        points_.push_back(point);
        stations_.push_back(station);
      }
    } else {
      points_.push_back(point);
      stations_.push_back(station);
    }
    if (i == origin) origin_station = station;
  }
  for (auto & s : stations_) s -= origin_station;
  for (std::size_t i = 0; i + 1 < points_.size(); ++i) {
    const auto & a = points_.at(i);
    const auto & b = points_.at(i + 1);
    const double length = stations_.at(i + 1) - stations_.at(i);
    pieces_.push_back({(b.x - a.x) / length, (b.y - a.y) / length, length});
  }
}

LanePlace LaneFrame::locate(const Point & point) const
{
  struct Foot
  {
    double along;  // the piece, from its first point
    double off_x;  // from there to the point
    double off_y;
    double squared;  // [m2] the distance
  };
  const std::size_t last = pieces_.size() - 1;
  const auto foot_on = [&](const std::size_t i) -> Foot {
    const auto & piece = pieces_[i];
    const double dx = point.x - points_[i].x;
    const double dy = point.y - points_[i].y;
    double along = dx * piece.ux + dy * piece.uy;
    if (i > 0) along = std::max(along, 0.0);
    if (i < last) along = std::min(along, piece.length);
    const double off_x = dx - along * piece.ux;
    const double off_y = dy - along * piece.uy;
    return {along, off_x, off_y, off_x * off_x + off_y * off_y};
  };
  double least = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i <= last; ++i) least = std::min(least, foot_on(i).squared);

  // Between pieces that are equally near, as two that meet in a corner, the root decides, and then
  // the first: only for those is it taken
  constexpr double rounding = 1e-9;
  LanePlace best;
  double best_distance = std::numeric_limits<double>::max();
  std::size_t nearest = pieces_.size();
  for (std::size_t i = 0; i <= last; ++i) {
    const auto foot = foot_on(i);
    if (!(foot.squared <= least * (1.0 + rounding))) continue;
    const double distance = std::hypot(foot.off_x, foot.off_y);
    if (distance >= best_distance) continue;
    best_distance = distance;
    nearest = i;
    const double side = pieces_[i].ux * foot.off_y - pieces_[i].uy * foot.off_x;
    best.station = stations_[i] + foot.along;
    best.lateral = std::copysign(distance, side);
  }
  if (nearest < pieces_.size()) best.heading = std::atan2(pieces_[nearest].uy, pieces_[nearest].ux);
  return best;
}

std::optional<std::pair<Point, double>> LaneFrame::at(const double station) const
{
  if (empty() || station < stations_.front() || station > stations_.back()) return {};
  const auto next = std::lower_bound(stations_.begin() + 1, stations_.end(), station);
  const auto i = static_cast<std::size_t>(std::distance(stations_.begin(), next));
  const auto & a = points_.at(i - 1);
  const auto & b = points_.at(i);
  const double share = (station - stations_.at(i - 1)) / (stations_.at(i) - stations_.at(i - 1));
  return std::make_pair(
    Point{a.x + share * (b.x - a.x), a.y + share * (b.y - a.y)}, std::atan2(b.y - a.y, b.x - a.x));
}

Point LaneFrame::on_line(const double station) const
{
  const auto next = std::lower_bound(stations_.begin() + 1, stations_.end() - 1, station);
  const auto i = static_cast<std::size_t>(std::distance(stations_.begin(), next));
  const auto & a = points_.at(i - 1);
  const auto & b = points_.at(i);
  const double share = (station - stations_.at(i - 1)) / (stations_.at(i) - stations_.at(i - 1));
  return {a.x + share * (b.x - a.x), a.y + share * (b.y - a.y)};
}

double LaneFrame::heading_around(const double station) const
{
  // about the wheelbase to both sides: what the robot can follow
  constexpr double reach = 1.0;  // [m]
  const auto from = on_line(station - reach);
  const auto to = on_line(station + reach);
  return std::atan2(to.y - from.y, to.x - from.x);
}

namespace
{
std::pair<const LaneFrame *, LanePlace> nearest_frame(
  const std::vector<LaneFrame> & frames, const Point & point)
{
  std::pair<const LaneFrame *, LanePlace> best{nullptr, {}};
  for (const auto & frame : frames) {
    if (frame.empty()) continue;
    const auto place = frame.locate(point);
    if (!best.first || std::abs(place.lateral) < std::abs(best.second.lateral)) {
      best = {&frame, place};
    }
  }
  return best;
}
}  // namespace

std::optional<LanePlace> locate_in_nearest(
  const std::vector<LaneFrame> & frames, const Point & point)
{
  const auto [frame, place] = nearest_frame(frames, point);
  return frame ? std::optional{place} : std::nullopt;
}

std::optional<LanePlace> locate_steadily(const std::vector<LaneFrame> & frames, const Point & point)
{
  auto [frame, place] = nearest_frame(frames, point);
  if (!frame) return {};
  place.heading = frame->heading_around(place.station);
  return place;
}

std::vector<LaneFrame> ways_past(
  const std::vector<LaneFrame> & frames, const Point & ego, const double heading)
{
  constexpr double max_turn = M_PI_4;  // [rad] between the robot and a way it is on
  constexpr double same_place = 1.0;   // [m] beside the nearest way
  std::vector<LaneFrame> along;
  std::copy_if(frames.begin(), frames.end(), std::back_inserter(along), [&](const auto & frame) {
    return !frame.empty() && std::cos(frame.locate(ego).heading - heading) > std::cos(max_turn);
  });
  if (along.empty()) along = frames;
  const auto nearest = locate_in_nearest(along, ego);
  if (!nearest) return {};
  along.erase(
    std::remove_if(
      along.begin(), along.end(),
      [&](const auto & frame) {
        return frame.empty() || std::abs(frame.locate(ego).lateral - nearest->lateral) > same_place;
      }),
    along.end());
  return along;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
