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

#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <rclcpp/time.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace autoware::freespace_planner
{
void GroundSeen::add(const nav_msgs::msg::OccupancyGrid & ground)
{
  // The map says what most of the last scans saw: so long after a jump some of it is from before,
  // and lies in the wrong place.
  constexpr double memory_of_the_map = 0.6;  // [s] MeasuredGround::moments * period
  if (rclcpp::Time(ground.header.stamp).seconds() < jumped_at_ + memory_of_the_map) return;

  // the map moves with the vehicle, by whole cells
  const auto cells = [&](const double d) {
    return static_cast<int>(std::lround(d / ground.info.resolution));
  };
  const int dx = cells(ground.info.origin.position.x - grid_.origin.position.x);
  const int dy = cells(ground.info.origin.position.y - grid_.origin.position.y);
  const int width = static_cast<int>(ground.info.width);
  const int height = static_cast<int>(ground.info.height);
  const int old_width = static_cast<int>(grid_.width);
  const int old_height = static_cast<int>(grid_.height);
  if (seen_.empty() || dx != 0 || dy != 0 || width != old_width || height != old_height) {
    std::vector<uint8_t> moved(ground.data.size(), 0);
    const int from = std::max(0, -dx);
    const int to = std::min(width, old_width - dx);
    for (int j = std::max(0, -dy); !seen_.empty() && from < to && j < std::min(height, old_height - dy); ++j) {
      const auto row = seen_.begin() + (j + dy) * old_width + dx;
      std::copy(row + from, row + to, moved.begin() + j * width + from);
    }
    seen_.swap(moved);
    grid_ = ground.info;
  }
  for (size_t k = 0; k < seen_.size(); ++k) {
    if (ground.data[k] == 0) seen_[k] = 1;
    if (ground.data[k] < 0) seen_[k] = 0;
  }
}

bool GroundSeen::jumps_to(const nav_msgs::msg::Odometry & odom) const
{
  // Farther than its own speed can have brought it. Less than that, and what is remembered is as true as the map, which
  // calls ground seen so far beside what was measured (GroundScan::seen_reach). Measured at 20 stops of the vehicle: 0.08 m
  // and 0.033 rad at most.
  constexpr double beside = 0.2;             // [m]
  constexpr double turned = beside / 5.0;    // [rad] so far aside 5 m away, as far as a way ahead goes
  if (!last_) return false;
  const double dt =
    (rclcpp::Time(odom.header.stamp) - rclcpp::Time(last_->header.stamp)).seconds();
  if (dt < 0.0) return true;  // the clock was set back
  const auto & a = last_->twist.twist;
  const auto & b = odom.twist.twist;
  const double speed = std::max(std::abs(a.linear.x), std::abs(b.linear.x));
  const double turning = std::max(std::abs(a.angular.z), std::abs(b.angular.z));
  const double turn = autoware_utils::normalize_radian(
    tf2::getYaw(odom.pose.pose.orientation) - tf2::getYaw(last_->pose.pose.orientation));
  return autoware_utils::calc_distance2d(last_->pose.pose, odom.pose.pose) > speed * dt + beside ||
         std::abs(turn) > turning * dt + turned;
}

void GroundSeen::vehicle_at(const nav_msgs::msg::Odometry & odom)
{
  if (jumps_to(odom)) {
    clear();
    jumped_at_ = rclcpp::Time(odom.header.stamp).seconds();
  }
  // near a stop the window goes with the vehicle, on the street there is no map that would move it
  const double x = odom.pose.pose.position.x - grid_.origin.position.x;
  const double y = odom.pose.pose.position.y - grid_.origin.position.y;
  if (x < 0.0 || y < 0.0 || x > grid_.width * grid_.resolution || y > grid_.height * grid_.resolution) clear();
  last_ = odom;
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
