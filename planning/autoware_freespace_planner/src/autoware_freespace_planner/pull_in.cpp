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

#include "autoware/freespace_planner/pull_in.hpp"

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace autoware::freespace_planner::pull_in
{
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;
using autoware_perception_msgs::msg::Shape;
using geometry_msgs::msg::Pose;

std::vector<Offset> offsets()
{
  constexpr double reach = 5.0;       // [m] along the lane, either side of the stop
  constexpr double step = 0.5;        // [m] along the lane
  constexpr double step_right = 0.2;  // [m]
  constexpr double wanted = 2.0;      // [m] to the right (Ahmed, 2026-12-28)
  constexpr double least = 1.2;       // [m] where there is not more room
  constexpr double most = 3.2;        // [m]
  const auto add = [&](std::vector<Offset> & out, const double right) {
    const int n = static_cast<int>(std::lround(reach / step));
    for (int i = -n; i <= n; ++i) out.push_back({i * step, right});
  };
  const auto sort = [](std::vector<Offset> & out, const auto & cost) {
    std::stable_sort(out.begin(), out.end(), [&](const Offset & a, const Offset & b) {
      return cost(a) < cost(b) - 1e-6;
    });
  };
  std::vector<Offset> far, near;
  for (int k = 0; wanted + k * step_right < most + 1e-6; ++k) add(far, wanted + k * step_right);
  for (int k = 1; wanted - k * step_right > least - 1e-6; ++k) add(near, wanted - k * step_right);
  sort(far, [&](const Offset & o) { return std::abs(o.along) + 2.0 * (o.right - wanted); });
  // (10 m along the lane count like half a metre to the side)
  sort(near, [&](const Offset & o) { return 0.1 * std::abs(o.along) - 2.0 * o.right; });
  far.insert(far.end(), near.begin(), near.end());
  return far;
}

namespace
{
// where the object lies in the frame of the place: u ahead, v to the left [m]
struct Extent
{
  double u_min{std::numeric_limits<double>::max()}, u_max{std::numeric_limits<double>::lowest()};
  double v_min{std::numeric_limits<double>::max()}, v_max{std::numeric_limits<double>::lowest()};
};
Extent extent(const PredictedObject & object, const Pose & place)
{
  const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  const double l = object.shape.dimensions.x / 2.0;
  const double w = object.shape.dimensions.y / 2.0;
  std::vector<std::array<double, 2>> corners;
  if (object.shape.type == Shape::POLYGON) {
    for (const auto & p : object.shape.footprint.points) corners.push_back({p.x, p.y});
  } else if (object.shape.type == Shape::CYLINDER) {
    corners = {{l, l}, {l, -l}, {-l, -l}, {-l, l}};
  } else {
    corners = {{l, w}, {l, -w}, {-l, -w}, {-l, w}};
  }
  if (corners.empty()) corners.push_back({0.0, 0.0});
  const double yaw = tf2::getYaw(pose.orientation);
  const double heading = tf2::getYaw(place.orientation);
  Extent e;
  for (const auto & c : corners) {
    const double dx =
      pose.position.x + std::cos(yaw) * c[0] - std::sin(yaw) * c[1] - place.position.x;
    const double dy =
      pose.position.y + std::sin(yaw) * c[0] + std::cos(yaw) * c[1] - place.position.y;
    const double u = std::cos(heading) * dx + std::sin(heading) * dy;
    const double v = -std::sin(heading) * dx + std::cos(heading) * dy;
    e.u_min = std::min(e.u_min, u);
    e.u_max = std::max(e.u_max, u);
    e.v_min = std::min(e.v_min, v);
    e.v_max = std::max(e.v_max, v);
  }
  return e;
}
}  // namespace

bool somebody_waits(
  const PredictedObject & object, const bool drove_just_now, const Pose & place,
  const double own_line, const freespace_planning_algorithms::VehicleShape & vehicle)
{
  constexpr double beside = 0.5;    // [m] before and behind the vehicle in the place
  constexpr double standing = 0.5;  // [m/s] slower than that
  const auto label = std::max_element(
    object.classification.begin(), object.classification.end(),
    [](const auto & a, const auto & b) { return a.probability < b.probability; });
  if (label == object.classification.end()) return false;
  const auto & twist = object.kinematics.initial_twist_with_covariance.twist;
  if (std::hypot(twist.linear.x, twist.linear.y) >= standing) return false;

  const auto e = extent(object, place);
  const double front = vehicle.length - vehicle.base2back + beside;
  const double rear = -vehicle.base2back - beside;
  if (e.u_max < rear || e.u_min > front) return false;
  const double half = vehicle.width / 2.0;
  switch (label->label) {
    case ObjectClassification::PEDESTRIAN:
      return e.v_min < half;
    case ObjectClassification::CAR:
    case ObjectClassification::TRUCK:
    case ObjectClassification::BUS:
    case ObjectClassification::TRAILER:
      // not one that stands behind or before the vehicle in its own lane
      return drove_just_now && (e.v_min > own_line + half || e.v_max < -half);
    default:
      return false;
  }
}

std::string to_text(const Refused & refused)
{
  const auto & r = refused;
  return "of " + std::to_string(r.taken + r.waits + r.blocked + r.not_seen + r.no_way) + " places " +
         std::to_string(r.taken) + " taken, " + std::to_string(r.waits) + " where somebody waits, " +
         std::to_string(r.blocked) + " with something on every way, " + std::to_string(r.not_seen) +
         " only over ground no lidar has seen, " + std::to_string(r.no_way) + " no way fits";
}
}  // namespace autoware::freespace_planner::pull_in
