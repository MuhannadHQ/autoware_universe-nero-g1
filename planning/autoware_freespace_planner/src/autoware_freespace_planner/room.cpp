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

#include "autoware/freespace_planner/room.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::freespace_planner::room
{
namespace
{
constexpr double reaction = 0.5;      // [s] from a new map to the brake
constexpr double deceleration = 0.6;  // [m/s2] of the stop when something is on the path, measured
                                      // on the vehicle
}  // namespace

std::vector<Cell> closed_cells(
  const nav_msgs::msg::OccupancyGrid & map, const int closed_from,
  const std::vector<geometry_msgs::msg::Point> & points, const double reach)
{
  const auto & info = map.info;
  const auto & origin = info.origin.position;
  const double yaw = tf2::getYaw(info.origin.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  double x_min = std::numeric_limits<double>::max(), x_max = std::numeric_limits<double>::lowest();
  double y_min = x_min, y_max = x_max;
  for (const auto & p : points) {  // along the columns and the rows of the map
    const double dx = p.x - origin.x;
    const double dy = p.y - origin.y;
    x_min = std::min(x_min, c * dx + s * dy);
    x_max = std::max(x_max, c * dx + s * dy);
    y_min = std::min(y_min, -s * dx + c * dy);
    y_max = std::max(y_max, -s * dx + c * dy);
  }
  std::vector<Cell> out;
  if (points.empty()) return out;
  const auto first = [&](const double at) {
    return std::max(0, static_cast<int>((at - reach) / info.resolution));
  };
  const auto last = [&](const double at, const unsigned size) {
    return std::min(static_cast<int>(size) - 1, static_cast<int>((at + reach) / info.resolution));
  };
  for (int j = first(y_min); j <= last(y_max, info.height); ++j) {
    for (int i = first(x_min); i <= last(x_max, info.width); ++i) {
      const int8_t cost = map.data[j * info.width + i];
      if (cost >= 0 && cost < closed_from) continue;
      const double x = (i + 0.5) * info.resolution;
      const double y = (j + 0.5) * info.resolution;
      out.push_back({origin.x + c * x - s * y, origin.y + s * x + c * y});
    }
  }
  return out;
}

Body::Body(
  const geometry_msgs::msg::Pose & pose,
  const freespace_planning_algorithms::VehicleShape & vehicle)
: middle_(pose.position), half_length_(0.5 * vehicle.length), half_width_(0.5 * vehicle.width)
{
  const double yaw = tf2::getYaw(pose.orientation);
  cos_ = std::cos(yaw);
  sin_ = std::sin(yaw);
  const double ahead = half_length_ - vehicle.base2back;
  middle_.x += ahead * cos_;
  middle_.y += ahead * sin_;
}

std::pair<double, Body::Side> Body::look(const Cell & at) const
{
  const double u = cos_ * (at[0] - middle_.x) + sin_ * (at[1] - middle_.y);
  const double v = -sin_ * (at[0] - middle_.x) + cos_ * (at[1] - middle_.y);
  const double distance =
    std::hypot(std::max(0.0, std::abs(u) - half_length_), std::max(0.0, std::abs(v) - half_width_));
  const Side side = std::abs(v) > half_width_ ? (v > 0.0 ? LEFT : RIGHT) : (u > 0.0 ? FRONT : REAR);
  return {distance, side};
}

double stopping_distance(const double speed)
{
  return speed * reaction + speed * speed / (2.0 * deceleration);
}

double speed_to_stand_within(const double distance)
{
  constexpr double lost = deceleration * reaction;
  return std::sqrt(lost * lost + 2.0 * deceleration * std::max(0.0, distance)) - lost;
}

SpeedByRoom::SpeedByRoom(const double fastest_backwards) : fastest_backwards_(fastest_backwards)
{
  if (!(fastest_backwards >= slowest && fastest_backwards <= fastest_planned)) {  // (nor NaN)
    throw std::invalid_argument(
      "pulling in: the fastest speed in reverse has to be from " + std::to_string(slowest) +
      " to " + std::to_string(fastest_planned) + " m/s, not " + std::to_string(fastest_backwards));
  }
}

void SpeedByRoom::look(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & way,
  const geometry_msgs::msg::Pose & vehicle_now, const Piece & piece,
  const nav_msgs::msg::OccupancyGrid & map, const int closed_from,
  const freespace_planning_algorithms::VehicleShape & vehicle, const double now_s)
{
  if (way.empty()) return;
  double fastest = slowest;
  for (const auto & p : way) {
    fastest = std::max(fastest, std::abs(static_cast<double>(p.longitudinal_velocity_mps)));
  }
  const auto moving = std::find_if(
    way.begin(), way.end(), [](const auto & p) { return p.longitudinal_velocity_mps != 0.0; });
  if (moving != way.end() && moving->longitudinal_velocity_mps < 0.0) {
    fastest = std::min(fastest, fastest_backwards_);
  }

  // the body at each point of the way, and as far beside it as now over the stretch it needs to
  // stand
  std::vector<std::pair<size_t, Body>> bodies;
  for (size_t i = 0; i < way.size(); ++i) bodies.emplace_back(i, Body(way[i].pose, vehicle));
  const size_t nearest = autoware::motion_utils::findNearestIndex(way, vehicle_now.position);
  const auto beside = autoware_utils::inverse_transform_pose(vehicle_now, way[nearest].pose);
  double along = 0.0;
  for (size_t i = nearest; i < way.size(); ++i) {
    if (i > nearest) along += autoware_utils::calc_distance2d(way[i - 1], way[i]);
    if (along > stopping_distance(fastest)) break;
    bodies.emplace_back(i, Body(autoware_utils::transform_pose(beside, way[i].pose), vehicle));
  }

  // by the room at each point alone; more room than `fastest` changes nothing
  std::vector<geometry_msgs::msg::Point> middles;
  for (const auto & [i, body] : bodies) middles.push_back(body.middle());
  const double to_the_edge = 0.5 * map.info.resolution;  // [m] from the middle of a cell
  const double reach =
    fastest + to_the_edge + std::hypot(0.5 * vehicle.length, 0.5 * vehicle.width);
  const auto closed = closed_cells(map, closed_from, middles, reach);
  std::vector<double> alone(way.size(), fastest);
  for (const auto & [i, body] : bodies) {
    double room = alone[i];
    for (const auto & at : closed) {
      const double dx = at[0] - body.middle().x;
      const double dy = at[1] - body.middle().y;
      if (dx * dx + dy * dy > reach * reach) continue;
      room = std::min(room, body.look(at).first - to_the_edge);
    }
    alone[i] = std::max(room, slowest);
  }

  // and so that it is as slow as each point further on asks for when it comes there, or could stand
  // before it
  Speeds now{now_s, alone};
  for (size_t i = 0; i < alone.size(); ++i) {
    double distance = 0.0;
    for (size_t j = i + 1; j < alone.size(); ++j) {
      distance += autoware_utils::calc_distance2d(way[j - 1], way[j]);
      const double before_it = speed_to_stand_within(distance);
      if (before_it >= now.most[i]) break;
      now.most[i] = std::min(now.most[i], std::max(alone[j], before_it));
    }
  }

  if (piece.plan != piece_.plan || piece.from != piece_.from) last_.clear();
  piece_ = piece;
  last_.push_back(now);
  while (std::abs(now_s - last_.front().time) > remembered) last_.pop_front();
}

void SpeedByRoom::limit(std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & way) const
{
  for (size_t i = 0; i < way.size(); ++i) {
    auto & v = way[i].longitudinal_velocity_mps;
    for (const auto & speeds : last_) {  // (the last straight can have been made longer since)
      if (i >= speeds.most.size()) continue;
      const auto most = static_cast<float>(speeds.most[i]);
      v = std::clamp(v, -most, most);
    }
  }
}
}  // namespace autoware::freespace_planner::room
