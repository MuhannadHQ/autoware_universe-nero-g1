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
// A change is never given up early: lamp, lean and search stay until the last place where it can
// start. When it is passed without a gap, the robot goes straight on and asks the mission planner
// for the route from there. Where the map has no way straight on, it waits at the last place.

#include "autoware/behavior_path_lane_change_module/scene.hpp"

#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <lanelet2_core/geometry/LineString.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
constexpr double shortest_lane = 15.0;  // [m] shorter pieces belong to a junction

double length_of(const lanelet::ConstLanelet & lane)
{
  return lanelet::utils::getLaneletLength2d(lane);
}

double direction_of(const lanelet::BasicPoint2d & from, const lanelet::BasicPoint2d & to)
{
  return std::atan2(to.y() - from.y(), to.x() - from.x());
}

/// the one of `next` that goes straight on from `lane`
lanelet::ConstLanelet straight_on(
  const lanelet::ConstLanelet & lane, const lanelet::ConstLanelets & next)
{
  const auto line = lane.centerline2d();
  const double heading =
    direction_of(line[line.size() - 2].basicPoint2d(), line[line.size() - 1].basicPoint2d());
  const auto turned = [&](const lanelet::ConstLanelet & candidate) {
    const auto candidate_line = candidate.centerline2d();
    const double to_end =
      direction_of(candidate_line.front().basicPoint2d(), candidate_line.back().basicPoint2d());
    const bool is_straight =
      std::string(candidate.attributeOr("turn_direction", "else")) == "straight";
    return std::abs(autoware_utils::normalize_radian(to_end - heading)) -
           (is_straight ? 10.0 : 0.0);
  };
  return *std::min_element(next.begin(), next.end(), [&](const auto & a, const auto & b) {
    return turned(a) < turned(b);
  });
}

/// The first place where the way is back on a road (any of its lanes) that it has used before: a
/// route may use a road only once. 0: nowhere.
size_t back_on_used_road(
  const lanelet::ConstLanelets & way, const lanelet::routing::RoutingGraph & graph)
{
  std::vector<std::set<lanelet::Id>> roads;
  const auto add = [&](std::set<lanelet::Id> & road, const lanelet::ConstLanelet & lane) {
    road.insert(lane.id());
    for (const auto & beside :
         {graph.lefts(lane), graph.rights(lane), graph.adjacentLefts(lane),
          graph.adjacentRights(lane)}) {
      for (const auto & other : beside) road.insert(other.id());
    }
  };
  for (size_t i = 0; i < way.size(); ++i) {
    const auto id = way[i].id();
    if (!roads.empty() && roads.back().count(id) > 0) {
      add(roads.back(), way[i]);
      continue;
    }
    if (std::any_of(roads.begin(), roads.end(), [&](const auto & r) { return r.count(id) > 0; })) {
      return i;
    }
    roads.emplace_back();
    add(roads.back(), way[i]);
  }
  return 0;
}

geometry_msgs::msg::Pose pose_on(const lanelet::ConstLanelet & lane, const double at)
{
  const auto p = lanelet::geometry::interpolatedPointAtDistance(lane.centerline2d(), at);
  geometry_msgs::msg::Point position;
  position.x = p.x();
  position.y = p.y();
  return lanelet::utils::getClosestCenterPose(lane, position);
}
}  // namespace

bool NormalLaneChange::has_way_on() const
{
  return way_on_.exists;
}

bool NormalLaneChange::ends_with_new_route()
{
  if (
    !common_data_ptr_ || !common_data_ptr_->is_data_available() ||
    !common_data_ptr_->is_lanes_available() || type_ != LaneChangeModuleType::NORMAL) {
    return false;
  }
  const auto & lanes = *common_data_ptr_->lanes_ptr;
  if (way_on_.asked && way_on_.route != getRouteHeader().stamp) {
    const bool is_same_change = std::any_of(
      lanes.target.begin(), lanes.target.end(),
      [&](const auto & lane) { return lane.id() == way_on_.target; });
    const bool is_needed =
      std::any_of(lanes.current.begin(), lanes.current.end(), [&](const auto & lane) {
        return !common_data_ptr_->route_handler_ptr
                  ->getLateralIntervalsToPreferredLane(lane, direction_)
                  .empty();
      });
    way_on_ = WayOn{};
    if (is_same_change && !is_needed) return true;
  }
  update_way_on();
  return false;
}

double NormalLaneChange::distance_from_lane_end_to_goal() const
{
  const auto & target = common_data_ptr_->lanes_ptr->target;
  const auto & route_handler = *common_data_ptr_->route_handler_ptr;
  double to_goal = 0.0;
  bool is_found = false;
  for (const auto & lane : target) {
    if ((is_found = route_handler.isInGoalRouteSection(lane))) break;
    to_goal += length_of(lane);
  }
  lanelet::ConstLanelet next;
  if (!is_found && route_handler.getNextLaneletWithinRoute(target.back(), &next)) {
    is_found = route_handler.isInGoalRouteSection(next);
  }
  if (!is_found) return std::numeric_limits<double>::max();
  const double ego = lanelet::utils::getArcCoordinates(target, getEgoPose()).length;
  return to_goal - ego - common_data_ptr_->transient_data.dist_to_terminal_end;
}

void NormalLaneChange::update_way_on()
{
  const auto & route_handler = *common_data_ptr_->route_handler_ptr;
  const auto & lane = common_data_ptr_->lanes_ptr->current.back();
  lanelet::ConstLanelet next;
  const bool leaves_route =
    !route_handler.isInGoalRouteSection(lane) &&
    !route_handler.getNextLaneletWithinRoute(lane, &next) &&
    !route_handler.getLateralIntervalsToPreferredLane(lane, direction_).empty();
  // near its goal a new route would be a loop: it waits instead
  if (
    !leaves_route ||
    distance_from_lane_end_to_goal() <= lane_change_parameters_->missed_goal_near) {
    way_on_ = WayOn{};
    return;
  }
  const auto route = getRouteHeader().stamp;
  if (way_on_.from != lane.id() || way_on_.route != route) {
    way_on_ = find_way_on(lane);
    way_on_.from = lane.id();
    way_on_.route = route;
    decision_trace_.event(
      "way on", way_on_.exists ? "there is a way straight on" : "no way straight on in the map");
  }
  if (!way_on_.exists || status_.is_safe) return;

  // The last place is passed: with no path left a moment early, with one only at the place itself.
  constexpr double at_place = 0.05;   // [m]
  constexpr double early = 0.3;       // [s]
  constexpr double farthest = 1.0e5;  // [m] there is no last place on this road
  const double to_last = common_data_ptr_->transient_data.dist_to_terminal_start;
  if (std::abs(to_last) > farthest) return;
  const double reached =
    status_.is_valid_path ? at_place : std::max(at_place, early * getEgoVelocity());
  if (to_last > reached) return;
  note_missed();
  if (waits_for_car_on_way_back()) return;

  constexpr double interval = 1.0;  // [s] asked again until the new route is there
  const double now = data_time();
  if (way_on_.asked && now - *way_on_.asked < interval) return;
  auto start = lane;
  lanelet::utils::query::getClosestLanelet(get_current_lanes(), getEgoPose(), &start);
  way_on_.request.poses.front() = lanelet::utils::getClosestCenterPose(start, getEgoPosition());
  way_on_.target = get_target_lanes().front().id();
  way_on_.asked = now;
  if (lane_change_parameters_->new_route_publisher) {
    lane_change_parameters_->new_route_publisher->publish(way_on_.request);
  }
  decision_trace_.event("way on", "the last place is passed: asks for a new route");
  tell(
    lane_change::Step::asks_route,
    lane_change::trace::Reason{"the last place is passed [m]", "", to_last, reached});
}

NormalLaneChange::WayOn NormalLaneChange::find_way_on(const lanelet::ConstLanelet & from) const
{
  const auto & route_handler = *common_data_ptr_->route_handler_ptr;
  const auto graph = route_handler.getRoutingGraphPtr();
  WayOn found;
  lanelet::ConstLanelet goal;
  if (from.centerline2d().size() < 2 || !route_handler.getGoalLanelet(&goal)) return found;

  // to the first ordinary lane: a piece of a junction belongs to several roads
  constexpr int most_pieces = 4;
  lanelet::ConstLanelets way{from};
  for (int i = 0; i < most_pieces; ++i) {
    const auto next = route_handler.getNextLanelets(way.back());
    if (next.empty()) break;
    way.push_back(straight_on(way.back(), next));
    if (length_of(way.back()) >= shortest_lane && !way.back().hasAttribute("turn_direction")) break;
  }
  if (way.size() < 2) return found;
  const auto through = way.size() - 1;
  const auto rest = graph->getRoute(way.back(), goal, 0);
  if (!rest) return found;
  const auto shortest = rest->shortestPath();
  way.insert(way.end(), std::next(shortest.begin()), shortest.end());

  constexpr double inside = 20.0;  // [m]
  auto & request = found.request;
  request.header.frame_id = "map";
  request.header.stamp = getRouteHeader().stamp;
  request.poses.push_back(getEgoPose());  // the place to start from, set when it is asked for
  request.poses.push_back(
    pose_on(way.at(through), std::min(0.5 * length_of(way.at(through)), inside)));

  // back over a road it used: a first leg that ends before it
  if (const auto back = back_on_used_road(way, *graph); back > 0) {
    auto last = back - 1;
    if (length_of(way.at(last)) < shortest_lane && last > through + 1) --last;
    if (last <= through)
      return WayOn{};  // straight back onto its own road: no route the planner takes
    request.poses.push_back(pose_on(way.at(last), 0.5 * length_of(way.at(last))));
  }
  found.exists = true;
  return found;
}

bool NormalLaneChange::waits_for_car_on_way_back()
{
  // The new route brings the robot back to the centre of its lane: it leans out for longer when a
  // car comes past there now.
  constexpr double seen_behind = 30.0;  // [m]
  constexpr double seen_ahead = 15.0;   // [m]
  constexpr double soon = 3.0;          // [s] until it is beside
  constexpr double least_lean = 0.2;    // [m]
  if (way_on_.asked) return false;
  const double side = direction_ == Direction::LEFT ? 1.0 : -1.0;
  const double lean = side * common_data_ptr_->transient_data.current_lanes_ego_arc.distance;
  if (lean < least_lean) return false;

  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const auto & ego = getEgoPose();
  const double yaw = tf2::getYaw(ego.orientation);
  const double speed = std::max(0.0, getEgoVelocity());
  const double rear = -vehicle.rear_overhang_m;
  const double front = vehicle.max_longitudinal_offset_m;
  std::string car;
  double least_room = lane_change_parameters_->lean.side_room;
  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
    const double turned = autoware_utils::normalize_radian(tf2::getYaw(pose.orientation) - yaw);
    double from = std::numeric_limits<double>::max();
    double to = std::numeric_limits<double>::lowest();
    double near_edge = std::numeric_limits<double>::max();  // on the side it goes back to
    for (const auto & corner : utils::lane_change::corners_on_map(object)) {
      const double dx = corner.x - ego.position.x;
      const double dy = corner.y - ego.position.y;
      const double along = std::cos(yaw) * dx + std::sin(yaw) * dy;
      from = std::min(from, along);
      to = std::max(to, along);
      near_edge = std::min(near_edge, -side * (-std::sin(yaw) * dx + std::cos(yaw) * dy));
    }
    if (near_edge <= 0.0 || to < rear - seen_behind || from > front + seen_ahead) continue;
    const double closing =
      object.kinematics.initial_twist_with_covariance.twist.linear.x * std::cos(turned) - speed;
    double beside_in = 0.0;
    if (to < rear) beside_in = closing > 0.3 ? (rear - to) / closing : 2.0 * soon;
    if (from > front) beside_in = closing < -0.3 ? (from - front) / -closing : 2.0 * soon;
    constexpr double along_road = 0.5;  // [rad]
    if (beside_in > soon || (beside_in > 0.0 && std::abs(turned) > along_road)) continue;
    const double room = near_edge - 0.5 * vehicle.vehicle_width_m - lean;
    if (room < least_room) {
      least_room = room;
      car = autoware_utils::to_hex_string(object.object_id).substr(0, 8);
    }
  }
  if (car.empty()) return false;

  const double now = data_time();
  if (!way_on_.waits_since) way_on_.waits_since = now;
  const double to_end = common_data_ptr_->transient_data.dist_to_terminal_end;
  const bool may_wait = now - *way_on_.waits_since < lane_change_parameters_->missed_max_wait &&
                        to_end > 1.5 * speed + 3.0;
  if (may_wait) {
    decision_trace_.event(
      "way on", "the last place is passed: waits for a car on the way back", car, least_room,
      lane_change_parameters_->lean.side_room);
  }
  return may_wait;
}
}  // namespace autoware::behavior_path_planner
