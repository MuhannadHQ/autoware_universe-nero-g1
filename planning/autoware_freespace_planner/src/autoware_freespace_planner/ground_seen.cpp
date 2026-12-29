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

#include "autoware/freespace_planner/ground_seen.hpp"

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>

namespace autoware::freespace_planner
{
void GroundSeen::add(const nav_msgs::msg::OccupancyGrid & ground)
{
  if (seen_.empty()) {
    grid_ = ground.info;
    seen_.assign(ground.data.size(), 0);
  }
  // the map moves with the vehicle, by whole cells
  const auto cells = [this](const double d) {
    return static_cast<int>(std::lround(d / grid_.resolution));
  };
  const int dx = cells(ground.info.origin.position.x - grid_.origin.position.x);
  const int dy = cells(ground.info.origin.position.y - grid_.origin.position.y);
  const int width = static_cast<int>(grid_.width);
  const int height = static_cast<int>(grid_.height);
  const int from_width = static_cast<int>(ground.info.width);
  const int from_height = static_cast<int>(ground.info.height);
  for (int j = std::max(0, -dy); j < std::min(from_height, height - dy); ++j) {
    for (int i = std::max(0, -dx); i < std::min(from_width, width - dx); ++i) {
      const auto value = ground.data[j * from_width + i];
      auto & seen = seen_[(j + dy) * width + i + dx];
      if (value == 0) seen = 1;
      if (value < 0) seen = 0;
    }
  }
}

template <class F>
bool GroundSeen::for_cells(
  const geometry_msgs::msg::Pose & pose,
  const freespace_planning_algorithms::VehicleShape & vehicle, F && f) const
{
  const double yaw = tf2::getYaw(pose.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double rear = -vehicle.base2back;
  const double right = -vehicle.width / 2.0;
  // two samples a cell and the far edge: no cell between two of them
  const int nu = static_cast<int>(std::ceil(vehicle.length / (0.5 * grid_.resolution)));
  const int nv = static_cast<int>(std::ceil(vehicle.width / (0.5 * grid_.resolution)));
  for (int a = 0; a <= nu; ++a) {
    const double u = rear + vehicle.length * a / nu;
    for (int b = 0; b <= nv; ++b) {
      const double v = right + vehicle.width * b / nv;
      const double x = pose.position.x + c * u - s * v - grid_.origin.position.x;
      const double y = pose.position.y + s * u + c * v - grid_.origin.position.y;
      const int i = static_cast<int>(std::floor(x / grid_.resolution));
      const int j = static_cast<int>(std::floor(y / grid_.resolution));
      const bool inside =
        i >= 0 && j >= 0 && i < static_cast<int>(grid_.width) && j < static_cast<int>(grid_.height);
      if (!f(inside ? j * static_cast<int>(grid_.width) + i : -1)) return false;
    }
  }
  return true;
}

void GroundSeen::add_body(
  const geometry_msgs::msg::Pose & pose,
  const freespace_planning_algorithms::VehicleShape & vehicle)
{
  if (seen_.empty()) return;
  for_cells(pose, vehicle, [this](const int cell) {
    if (cell >= 0) seen_[cell] = 1;
    return true;
  });
}

bool GroundSeen::under(
  const std::vector<geometry_msgs::msg::Pose> & poses,
  const freespace_planning_algorithms::VehicleShape & vehicle) const
{
  if (seen_.empty()) return false;
  return std::all_of(poses.begin(), poses.end(), [&](const auto & pose) {
    return for_cells(pose, vehicle, [this](const int cell) { return cell >= 0 && seen_[cell]; });
  });
}
}  // namespace autoware::freespace_planner
