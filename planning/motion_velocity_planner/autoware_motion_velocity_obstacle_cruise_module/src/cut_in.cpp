// Copyright 2025 TIER IV, Inc. All rights reserved.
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

#include "cut_in.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/unit_conversion.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/LaneletMap.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace autoware::motion_velocity_planner
{
namespace
{
constexpr double dt = 0.1;                 // [s] of the look ahead
constexpr double deceleration_step = 0.25;  // [m/s2]
constexpr double same_conflict = 0.25;      // [s] between two cycles that belong together
constexpr double same_yield = 1.0;          // [s] a pause shorter than this is the same yield in the log

double offset_from_line(const std::vector<std::pair<double, double>> & line, const double x, const double y)
{
  double best = std::numeric_limits<double>::max(), lat = 0.0;
  for (size_t i = 1; i < line.size(); ++i) {
    const double ax = line[i - 1].first, ay = line[i - 1].second;
    const double dx = line[i].first - ax, dy = line[i].second - ay;
    const double l2 = dx * dx + dy * dy;
    if (l2 < 1e-9) {
      continue;
    }
    const double u = std::clamp(((x - ax) * dx + (y - ay) * dy) / l2, 0.0, 1.0);
    const double d = std::hypot(x - ax - u * dx, y - ay - u * dy);
    if (d < best) {
      best = d;
      lat = (dx * (y - ay) - dy * (x - ax)) / std::sqrt(l2);
    }
  }
  return lat;
}

// How far a car moved toward `toward` (+1 left, -1 right) from (x0, y0) to (x1, y1), across the road lanelet it was in at (x0, y0)
// (its heading within 45 deg of `yaw`) and its successors; 0 when there is no such lane. Against the robot's way a lane change or
// a bend of the robot's own would look like the car moving over.
double moved_across_its_lane(
  const autoware::route_handler::RouteHandler & route_handler, const double x0, const double y0,
  const double yaw, const double x1, const double y1, const int toward)
{
  const auto map = route_handler.getLaneletMapPtr();
  if (!map) {
    return 0.0;
  }
  const lanelet::BasicPoint2d p0(x0, y0);
  for (const auto & [dist, ll] : lanelet::geometry::findNearest(map->laneletLayer, p0, 6)) {
    if (0.5 < dist) {
      break;
    }
    if (ll.attributeOr(lanelet::AttributeName::Subtype, "") != std::string("road")) {
      continue;
    }
    std::vector<std::pair<double, double>> line;
    lanelet::ConstLanelet cur = ll;
    for (int k = 0; k < 4; ++k) {
      for (const auto & q : cur.centerline2d()) {
        if (line.empty() || std::hypot(q.x() - line.back().first, q.y() - line.back().second) > 1e-3) {
          line.emplace_back(q.x(), q.y());
        }
      }
      const auto next = route_handler.getNextLanelets(cur);
      if (next.empty()) {
        break;
      }
      cur = next.front();
    }
    if (line.size() < 2) {
      continue;
    }
    // the lane runs along the car (the segment nearest it within 45 deg of its heading)
    double best = std::numeric_limits<double>::max(), seg_yaw = 0.0;
    for (size_t i = 1; i < line.size(); ++i) {
      const double mx = 0.5 * (line[i - 1].first + line[i].first);
      const double my = 0.5 * (line[i - 1].second + line[i].second);
      const double d = std::hypot(x0 - mx, y0 - my);
      if (d < best) {
        best = d;
        seg_yaw = std::atan2(line[i].second - line[i - 1].second, line[i].first - line[i - 1].first);
      }
    }
    if (std::abs(autoware_utils::normalize_radian(yaw - seg_yaw)) > M_PI / 4.0) {
      continue;
    }
    return (offset_from_line(line, x1, y1) - offset_from_line(line, x0, y0)) * toward;
  }
  return 0.0;
}

// the robot's boxes along its trajectory while it eases off with one deceleration after the other, and its speeds
class RobotMotion
{
public:
  RobotMotion(
    const std::vector<TrajectoryPoint> & traj_points, const VehicleInfo & vehicle_info, const double s0,
    const double v0, const double jerk, const double horizon)
  : traj_points_(traj_points), vehicle_info_(vehicle_info), s0_(s0), v0_(v0), jerk_(jerk), horizon_(horizon)
  {
  }

  // the least distance to his boxes with the deceleration `step`, and the robot's speed there
  std::pair<double, double> nearest(const int step, const std::vector<Polygon2d> & object_polys)
  {
    const auto & [footprints, speeds] = at(step);
    std::pair<double, double> best{std::numeric_limits<double>::max(), v0_};
    for (size_t i = 0; i < std::min(footprints.size(), object_polys.size()); ++i) {
      const double d = boost::geometry::distance(footprints.at(i), object_polys.at(i));
      if (d < best.first) best = {d, speeds.at(i)};
    }
    return best;
  }

private:
  using Motion = std::pair<std::vector<Polygon2d>, std::vector<double>>;

  const Motion & at(const int step)
  {
    const auto it = motions_.find(step);
    if (it != motions_.end()) return it->second;
    Motion motion;
    double v = v0_;
    double s = s0_;
    double acc = 0.0;
    for (double t = dt; t <= horizon_ + 1e-6; t += dt) {
      acc = std::min(deceleration_step * step, acc + jerk_ * dt);
      v = std::max(0.0, v - acc * dt);
      s += v * dt;
      const auto pose = autoware::motion_utils::calcLongitudinalOffsetPose(traj_points_, 0, s);
      if (!pose) break;
      motion.first.push_back(autoware_utils::to_footprint(
        *pose, vehicle_info_.max_longitudinal_offset_m, vehicle_info_.rear_overhang_m, vehicle_info_.vehicle_width_m));
      motion.second.push_back(v);
    }
    return motions_.emplace(step, std::move(motion)).first->second;
  }

  const std::vector<TrajectoryPoint> & traj_points_;
  const VehicleInfo & vehicle_info_;
  double s0_, v0_, jerk_, horizon_;
  std::map<int, Motion> motions_;
};
}  // namespace

CutInParam::CutInParam(rclcpp::Node & node)
{
  const std::string ns = "obstacle_cruise.cut_in.";
  horizon = get_or_declare_parameter<double>(node, ns + "horizon");
  side_room = get_or_declare_parameter<double>(node, ns + "side_room");
  reach = get_or_declare_parameter<double>(node, ns + "reach");
  max_heading = get_or_declare_parameter<double>(node, ns + "max_heading");
  max_deceleration = get_or_declare_parameter<double>(node, ns + "max_deceleration");
  cycles = get_or_declare_parameter<int>(node, ns + "cycles");
  least_gain = get_or_declare_parameter<double>(node, ns + "least_gain");
  critical_room = get_or_declare_parameter<double>(node, ns + "critical_room");
  taper = get_or_declare_parameter<double>(node, ns + "taper");
  hold_gain = get_or_declare_parameter<double>(node, ns + "hold_gain");
  from_behind.reach_behind = get_or_declare_parameter<double>(node, ns + "from_behind.reach_behind");
  from_behind.reach = get_or_declare_parameter<double>(node, ns + "from_behind.reach");
  from_behind.faster_by = get_or_declare_parameter<double>(node, ns + "from_behind.faster_by");
  from_behind.moved = get_or_declare_parameter<double>(node, ns + "from_behind.moved");
  from_behind.moved_within = get_or_declare_parameter<double>(node, ns + "from_behind.moved_within");
  from_behind.sideways_speed = get_or_declare_parameter<double>(node, ns + "from_behind.sideways_speed");
  from_behind.max_deceleration = get_or_declare_parameter<double>(node, ns + "from_behind.max_deceleration");
  turning_in.min_heading = get_or_declare_parameter<double>(node, ns + "turning_in.min_heading");
  turning_in.max_heading = get_or_declare_parameter<double>(node, ns + "turning_in.max_heading");
  turning_in.stops_with = get_or_declare_parameter<double>(node, ns + "turning_in.stops_with");
  turning_in.reach = get_or_declare_parameter<double>(node, ns + "turning_in.reach");
  turning_in.max_deceleration = get_or_declare_parameter<double>(node, ns + "turning_in.max_deceleration");
}

bool CutInRule::is_target(const uint8_t label) const
{
  return std::find(object_types_.begin(), object_types_.end(), label) != object_types_.end();
}

void CutInRule::forget_old(const double now)
{
  for (auto it = conflicts_.begin(); it != conflicts_.end();) {
    it = 10.0 < now - it->second.last ? conflicts_.erase(it) : std::next(it);
  }
  for (auto it = places_.begin(); it != places_.end();) {
    it = it->second.empty() || 2.0 < now - it->second.back().t ? places_.erase(it) : std::next(it);
  }
}

double CutInRule::moved_across_lane(
  const std::string & id, const double now, const geometry_msgs::msg::Pose & pose, const int toward,
  const PlannerData & planner_data)
{
  auto & places = places_[id];
  places.push_back({now, pose.position.x, pose.position.y});
  while (2.0 < now - places.front().t) places.pop_front();
  const auto before = std::find_if(
    places.rbegin(), places.rend(), [&](const Place & q) { return p_.from_behind.moved_within <= now - q.t; });
  if (before == places.rend()) return 0.0;
  return moved_across_its_lane(
    *planner_data.route_handler, before->x, before->y, tf2::getYaw(pose.orientation), pose.position.x, pose.position.y,
    toward);
}

void CutInRule::tell(
  const std::vector<CutInYield> & yields, const double now, const double robot_speed, const rclcpp::Logger & logger)
{
  for (const auto & y : yields) {
    const auto id = autoware_utils::to_hex_string(y.object_id);
    const auto [it, is_new] = told_.try_emplace(id, Told{now, now, y.room_then, y.deceleration});
    auto & told = it->second;
    told.last = now;
    told.least_room = std::min(told.least_room, y.room_then);
    told.max_deceleration = std::max(told.max_deceleration, y.deceleration);
    if (is_new) {
      RCLCPP_INFO(
        logger,
        "[cut_in] begins: %s %s, %.2f m beside the way at %.1f m/s; %.2f m of room foreseen (limit %.2f), eases off with "
        "%.2f m/s2 from %.1f m/s",
        id.substr(0, 8).c_str(), y.is_turning_in ? "turns in" : "comes over", y.room_now, y.speed, y.room_then,
        p_.side_room, y.deceleration, robot_speed);
    }
  }
  for (auto it = told_.begin(); it != told_.end();) {
    if (now - it->second.last < same_yield) {
      ++it;
      continue;
    }
    RCLCPP_INFO(
      logger, "[cut_in] ended: %s after %.1f s; least room foreseen %.2f m, at most %.2f m/s2, now %.1f m/s",
      it->first.substr(0, 8).c_str(), it->second.last - it->second.begin, it->second.least_room,
      it->second.max_deceleration, robot_speed);
    it = told_.erase(it);
  }
}

std::vector<CutInYield> CutInRule::plan(
  const std::vector<TrajectoryPoint> & traj_points, const PlannerData & planner_data,
  const std::vector<Polygon2d> & traj_polys, const rclcpp::Time & stamp, const rclcpp::Logger & logger,
  VelocityPlanningResult & result)
{
  std::vector<CutInYield> yields;
  if (traj_points.size() < 2) return yields;
  const double now = stamp.seconds();
  forget_old(now);
  const auto & ego = planner_data.current_odometry.pose.pose;
  const double v0 = planner_data.current_odometry.twist.twist.linear.x;
  if (v0 < 1.0) {  // standing or creeping: obstacle_stop's ground
    tell(yields, now, v0, logger);
    return yields;
  }
  const double nose = planner_data.vehicle_info_.max_longitudinal_offset_m;
  const double s0 = autoware::motion_utils::calcSignedArcLength(traj_points, 0, ego.position);
  RobotMotion robot(
    traj_points, planner_data.vehicle_info_, s0, v0, std::abs(common_param_.limit_min_jerk), p_.horizon);

  const auto steps = [](const double deceleration) {
    return static_cast<int>(std::round(deceleration / deceleration_step));
  };
  int comes_over = 0;  // the largest deceleration step asked for somebody who comes over ...
  int turns_in = 0;    // ... and for somebody who turns in
  for (const auto & object : planner_data.objects) {
    const auto & predicted = object->predicted_object;
    const auto id = autoware_utils::to_hex_string(predicted.object_id);
    const auto & pose = predicted.kinematics.initial_pose_with_covariance.pose;
    const auto & twist = predicted.kinematics.initial_twist_with_covariance.twist;
    const double length = predicted.shape.dimensions.x;
    const double speed = std::hypot(twist.linear.x, twist.linear.y);
    // cheap checks first (parked cars, who is behind, far away or crossing), then the distance to the way
    if (!is_target(predicted.classification.at(0).label) || speed < min_object_speed_) {
      conflicts_.erase(id);
      continue;
    }
    const double ahead = object->get_dist_from_ego_longitudinal(traj_points, ego.position);
    const auto way =
      traj_points.at(autoware::motion_utils::findNearestIndex(traj_points, pose.position)).pose.orientation;
    const double yaw = autoware_utils::normalize_radian(tf2::getYaw(pose.orientation) - tf2::getYaw(way));
    const double heading = autoware_utils::rad2deg(std::abs(yaw));
    const bool is_turning_in =
      p_.turning_in.min_heading <= heading && heading <= p_.turning_in.max_heading && nose < ahead;
    const double front = ahead + 0.5 * length;
    const bool is_behind = front < 0.0;
    if (front < -10.0 || 30.0 < ahead || (p_.max_heading < heading && !is_turning_in)) {
      conflicts_.erase(id);
      continue;
    }
    const double offset = autoware::motion_utils::calcLateralOffset(traj_points, pose.position);
    const double moved = !is_turning_in && planner_data.route_handler
                           ? moved_across_lane(id, now, pose, 0.0 < offset ? -1 : 1, planner_data)
                           : 0.0;
    const double room_now = object->get_dist_to_traj_poly(traj_polys);
    // in the way with his rear ahead of the robot's nose: cruise and obstacle_stop have him
    const bool is_lead = !is_turning_in && room_now < 1e-6 && nose < ahead - 0.5 * length;
    // who turns in counts once he can no longer stop before the way like somebody who gives way
    const bool is_committed =
      room_now < 0.3 ||
      p_.turning_in.stops_with < speed * speed / (2.0 * room_now / std::max(std::sin(autoware_utils::deg2rad(heading)), 0.3));
    const bool is_far = !is_turning_in && p_.reach < room_now;
    if (
      front < -p_.from_behind.reach_behind || is_lead ||
      (is_turning_in ? p_.turning_in.reach < room_now || !is_committed : p_.from_behind.reach < room_now && is_far)) {
      conflicts_.erase(id);
      continue;
    }

    // his box carried on in the trajectory's frame
    const double direction = autoware_utils::normalize_radian(yaw + std::atan2(twist.linear.y, twist.linear.x));
    const double along = speed * std::cos(direction);
    double across = speed * std::sin(direction);
    const double offset_then = offset + across * p_.horizon;
    const double comes_nearer =
      std::abs(offset) -
      ((0.0 < offset) != (0.0 < offset_then) ? 0.0 : std::min(std::abs(offset), std::abs(offset_then)));
    // faster, and his place shows it: he will finish the move, at the speed of a lane change
    const bool is_confirmed = !is_turning_in && v0 + p_.from_behind.faster_by <= along &&
                              p_.from_behind.moved <= moved && 0.3 <= comes_nearer;
    if (is_confirmed && std::abs(across) < p_.from_behind.sideways_speed) {
      across = std::copysign(p_.from_behind.sideways_speed, -offset);
    }
    if ((is_behind || is_far) && !is_confirmed) {
      conflicts_.erase(id);
      continue;
    }
    const double s_object = autoware::motion_utils::calcSignedArcLength(traj_points, 0, pose.position);
    std::vector<Polygon2d> object_polys;
    for (double t = dt; t <= p_.horizon + 1e-6; t += dt) {
      const auto base = autoware::motion_utils::calcLongitudinalOffsetPose(traj_points, 0, s_object + along * t);
      if (!base) break;
      const double way_yaw = tf2::getYaw(base->orientation);
      const double d = offset + across * t;
      auto then = pose;
      then.position.x = base->position.x - d * std::sin(way_yaw);
      then.position.y = base->position.y + d * std::cos(way_yaw);
      then.orientation = autoware_utils::create_quaternion_from_yaw(way_yaw + yaw);
      object_polys.push_back(autoware_utils::to_polygon2d(then, predicted.shape));
    }

    // Too near within the horizon, and he is the one who comes nearer: not somebody the robot catches up with in the next lane. Once
    // begun it holds while the room is short, also after he has reached the way beside the robot.
    const auto known = conflicts_.find(id);
    const bool was_near = known != conflicts_.end() && now - known->second.last < same_conflict;
    const bool was_yielding = known != conflicts_.end() && now - known->second.yielded < same_conflict;
    const double room = p_.side_room + (was_near ? 0.3 : 0.0);
    const double room_driving_on = robot.nearest(0, object_polys).first;
    if (room <= room_driving_on || (!was_near && comes_nearer < 0.3)) {
      conflicts_.erase(id);
      continue;
    }
    auto & conflict = conflicts_[id];
    conflict.cycles = was_near ? conflict.cycles + 1 : 1;
    conflict.last = now;
    if (conflict.cycles < p_.cycles) continue;

    const int max_step = is_turning_in ? steps(p_.turning_in.max_deceleration)
                         : is_behind   ? steps(std::min(p_.max_deceleration, p_.from_behind.max_deceleration))
                                       : steps(p_.max_deceleration);
    if (max_step < 1) continue;  // a deceleration of 0 takes this part of the rule out
    std::vector<double> rooms;  // with step 1, 2, ... until one keeps the room
    while (static_cast<int>(rooms.size()) < max_step && (rooms.empty() || rooms.back() < room)) {
      rooms.push_back(robot.nearest(static_cast<int>(rooms.size()) + 1, object_polys).first);
    }
    int step = static_cast<int>(rooms.size());
    const double best = std::max(room_driving_on, *std::max_element(rooms.begin(), rooms.end()));
    // behind the robot: easing off has to open the gap (for somebody who goes in behind the robot it closes it)
    if (is_behind && best < room_driving_on + p_.hold_gain) {
      conflicts_.erase(id);
      continue;
    }
    if (!is_turning_in && rooms.back() < room && p_.critical_room <= room_driving_on) {
      // no brake keeps the room, and he does not come critically near
      if (rooms.back() - room_driving_on < p_.least_gain && !was_yielding) {
        conflicts_.erase(id);
        continue;
      }
      if (best - room_driving_on < p_.hold_gain) {
        conflict.yielded = now;
        continue;
      }
      step = static_cast<int>(std::distance(
               rooms.begin(),
               std::find_if(rooms.begin(), rooms.end(), [&](const double r) { return best - p_.taper <= r; }))) + 1;
    }
    conflict.yielded = now;
    auto & largest = is_turning_in ? turns_in : comes_over;
    largest = std::max(largest, step);
    yields.push_back(
      {predicted.object_id, pose, is_turning_in, speed, room_now, room_driving_on, deceleration_step * step});
  }
  tell(yields, now, v0, logger);

  if (0 < comes_over) {
    // Be 1 s x the deceleration slower 1 s ahead, judged again every cycle, as a slow stretch of the trajectory: the smoother keeps
    // braking at about that while the conflict lasts and stops when it ends. A velocity limit at the speed of the closest moment was
    // reached over the smoother's own distance (-1.4 of the -2.0 asked for).
    const double from_nose = std::max(v0 * 1.0, 2.0);
    const auto from = autoware::motion_utils::calcLongitudinalOffsetPoint(traj_points, 0, s0 + from_nose);
    const auto to = autoware::motion_utils::calcLongitudinalOffsetPoint(traj_points, 0, s0 + from_nose + 20.0);
    if (from && to) {
      result.slowdown_intervals.emplace_back(*from, *to, std::max(0.0, v0 - deceleration_step * comes_over * 1.0));
    }
  }
  if (0 < turns_in) {
    // the speed after 2 s at the deceleration: it brakes while the conflict lasts
    VelocityLimit limit;
    limit.stamp = stamp;
    limit.sender = "obstacle_cruise";
    limit.use_constraints = true;
    limit.max_velocity = std::max(0.0, v0 - deceleration_step * turns_in * 2.0);
    limit.constraints.min_acceleration = -deceleration_step * turns_in;
    limit.constraints.max_jerk = common_param_.max_jerk;
    limit.constraints.min_jerk = common_param_.limit_min_jerk;
    if (!result.velocity_limit || limit.max_velocity < result.velocity_limit->max_velocity) {
      result.velocity_limit = limit;
    }
  }
  return yields;
}
}  // namespace autoware::motion_velocity_planner
