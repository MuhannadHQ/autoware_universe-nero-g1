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

#include "autoware/freespace_planner/people.hpp"

#include <autoware_utils/geometry/boost_polygon_utils.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>

#include <boost/geometry/geometry.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace autoware::freespace_planner::people
{
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_perception_msgs::msg::Shape;
using autoware_planning_msgs::msg::TrajectoryPoint;
using freespace_planning_algorithms::VehicleShape;
using geometry_msgs::msg::Pose;

bool is_person(const PredictedObject & object)
{
  constexpr double longest = 3.0;  // [m]
  const auto label = std::max_element(
    object.classification.begin(), object.classification.end(),
    [](const auto & a, const auto & b) { return a.probability < b.probability; });
  if (label == object.classification.end()) return false;
  return (label->label == ObjectClassification::PEDESTRIAN ||
          label->label == ObjectClassification::BICYCLE ||
          label->label == ObjectClassification::MOTORCYCLE) &&
         std::max(object.shape.dimensions.x, object.shape.dimensions.y) < longest;
}

std::vector<Person> find(const PredictedObjects & objects)
{
  std::vector<Person> out;
  for (const auto & object : objects.objects) {
    if (!is_person(object)) continue;
    const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
    const auto & v = object.kinematics.initial_twist_with_covariance.twist.linear;
    Person person;
    if (object.shape.type == Shape::POLYGON && object.shape.footprint.points.empty()) {
      // an outline without points (to_polygon2d throws on it): where they are is known
      person.outline.outer().emplace_back(pose.position.x, pose.position.y);
    } else {
      person.outline = autoware_utils::to_polygon2d(pose, object.shape);
    }
    person.speed = std::hypot(v.x, v.y);
    out.push_back(person);
  }
  return out;
}

double gap(
  const Pose & vehicle_pose, const std::vector<Person> & people, const VehicleShape & vehicle)
{
  double out = std::numeric_limits<double>::infinity();
  if (people.empty()) return out;
  const auto body = autoware_utils::to_footprint(
    vehicle_pose, vehicle.length - vehicle.base2back, vehicle.base2back, vehicle.width);
  for (const auto & person : people) {
    out = std::min(out, boost::geometry::distance(body, person.outline));
  }
  return out;
}

bool stands_before(
  const Person & person, const Pose & place, const double own_line, const VehicleShape & vehicle)
{
  constexpr double beside = 0.5;    // [m] before and behind the vehicle in the place
  constexpr double standing = 0.5;  // [m/s] slower than that
  if (person.speed >= standing) return false;

  const double heading = tf2::getYaw(place.orientation);
  double u_min = std::numeric_limits<double>::max(), u_max = std::numeric_limits<double>::lowest();
  double v_min = u_min, v_max = u_max;
  for (const auto & p : person.outline.outer()) {
    const double dx = p.x() - place.position.x;
    const double dy = p.y() - place.position.y;
    const double u = std::cos(heading) * dx + std::sin(heading) * dy;
    const double v = -std::sin(heading) * dx + std::cos(heading) * dy;
    u_min = std::min(u_min, u);
    u_max = std::max(u_max, u);
    v_min = std::min(v_min, v);
    v_max = std::max(v_max, v);
  }
  const double front = vehicle.length - vehicle.base2back + beside;
  const double rear = -vehicle.base2back - beside;
  return u_max >= rear && u_min <= front && v_min + v_max > 0.0 &&
         v_min < own_line + vehicle.width / 2.0;
}

size_t slow_down(
  std::vector<TrajectoryPoint> & way, const std::vector<Person> & people,
  const VehicleShape & vehicle)
{
  size_t slowed = 0;
  for (auto & point : way) {
    auto & v = point.longitudinal_velocity_mps;
    if (gap(point.pose, people, vehicle) >= aim) continue;
    v = std::clamp(v, static_cast<float>(-slowly), static_cast<float>(slowly));
    ++slowed;
  }
  return slowed;
}
}  // namespace autoware::freespace_planner::people
