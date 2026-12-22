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
// The last change before a turn may end at an angle toward it (decision/angled_change.hpp). Ahmed,
// 19 December: "allow the last lane change to be steeper since we are almost there ... directed
// toward the turn". It is used only when the usual last place to start is reached.

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/object_recognition_utils/object_classification.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/math/normalization.hpp>

#include <boost/geometry/algorithms/disjoint.hpp>
#include <boost/geometry/algorithms/distance.hpp>

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/Polygon.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
using autoware_perception_msgs::msg::ObjectClassification;

double heading_at(const lanelet::ConstLineString2d & line, const size_t segment)
{
  const auto & a = line[segment];
  const auto & b = line[segment + 1];
  return std::atan2(b.y() - a.y(), b.x() - a.x());
}

/// A U-turn is no turn to end in at an angle: it needs the whole width from the start.
bool is_u_turn(const lanelet::ConstLanelet & lane)
{
  constexpr double half_round = 2.3;  // [rad]
  const auto line = lane.centerline2d();
  double turned = 0.0;
  for (size_t i = 0; i + 2 < line.size(); ++i) {
    turned += autoware_utils::normalize_radian(heading_at(line, i + 1) - heading_at(line, i));
  }
  return std::abs(turned) > half_round;
}

/// the lane of `lanes` that begins where `end` is
std::optional<lanelet::ConstLanelet> lane_that_begins_at(
  const lanelet::ConstLanelets & lanes, const geometry_msgs::msg::Pose & end)
{
  constexpr double near = 3.0;  // [m]
  const double at = lanelet::utils::getArcCoordinates(lanes, end).length;
  double begin = 0.0;
  for (const auto & lane : lanes) {
    if (std::abs(begin - at) < near) return lane;
    begin += lanelet::utils::getLaneletLength2d(lane);
  }
  return {};
}
}  // namespace

double NormalLaneChange::later_start_if_angled(const bool is_approved)
{
  const auto & p = lane_change_parameters_->angled_change;
  auto & data = common_data_ptr_->transient_data;
  const bool was_on = angled_.is_on;
  angled_.is_on = false;
  angled_.later = 0.0;
  if (!p.enable || type_ != LaneChangeModuleType::NORMAL) return 0.0;
  if (!is_approved) {
    angled_.started.reset();
  } else if (!angled_.started) {
    angled_.started = was_on;  // decided at the start, kept until the change ends
  }
  if (angled_.started && !*angled_.started) return 0.0;
  constexpr double no_next_change = 1e-3;  // [m]
  if (data.next_dist_buffer.min > no_next_change) return 0.0;
  const auto & current = get_current_lanes();
  if (current.empty() || current.back().centerline2d().size() < 2) return 0.0;
  const auto lane_end =
    utils::to_geom_msg_pose(current.back().centerline2d().back(), current.back());
  const auto turn = lane_that_begins_at(get_target_lanes(), lane_end);
  const std::string side = direction_ == Direction::LEFT ? "left" : "right";
  if (!turn || turn->attributeOr("turn_direction", "else") != side || is_u_turn(*turn)) return 0.0;

  const auto shifts = common_data_ptr_->route_handler_ptr->getLateralIntervalsToPreferredLane(
    current.back(), direction_);
  if (shifts.empty()) return 0.0;
  const auto & trajectory = lane_change_parameters_->trajectory;
  const double speed = trajectory.min_lane_changing_velocity;
  const lane_change::decision::ShiftShape shape{
    std::abs(shifts.front()), trajectory.lateral_jerk, trajectory.lat_acc_map.find(speed).second};
  const double needed = speed * lane_change::decision::time_until_inside(
                                  shape, common_data_ptr_->bpp_param_ptr->vehicle_width) +
                        p.inside_before;
  const double later = data.current_dist_buffer.min - needed;
  constexpr double worth = 0.1;    // [m]
  constexpr double reached = 0.5;  // [m]
  if (later < worth) return 0.0;
  angled_.later = later;
  const bool is_running = angled_.started.has_value();
  if (
    !is_running &&
    data.dist_to_terminal_start > lane_change_parameters_->stop_before_last_place + reached) {
    return 0.0;
  }
  angled_.is_on = true;
  angled_.turn = turn->id();
  if (!was_on) {
    decision_trace_.event(
      "path", "the last change before the turn may end at an angle", "",
      data.dist_to_terminal_start, later);
  }
  return later;
}

bool NormalLaneChange::is_angled_into_turn() const
{
  return angled_.is_on;
}

bool NormalLaneChange::is_committed_into_turn() const
{
  return angled_.started && *angled_.started;
}

bool NormalLaneChange::is_corner_clear() const
{
  if (!angled_.is_on || is_committed_into_turn()) return true;
  const auto & route_handler = *common_data_ptr_->route_handler_ptr;
  const auto map = route_handler.getLaneletMapPtr();
  if (!map->laneletLayer.exists(angled_.turn)) return false;
  const lanelet::ConstLanelet turn = map->laneletLayer.get(angled_.turn);
  const auto area = turn.polygon2d().basicPolygon();

  // where nothing may be: a robot at an angle that has to stop would stand across the line
  std::vector<lanelet::BasicPolygon2d> crosswalks;
  auto box = lanelet::geometry::boundingBox2d(turn);
  constexpr double around = 10.0;  // [m]
  box.min() -= lanelet::BasicPoint2d(around, around);
  box.max() += lanelet::BasicPoint2d(around, around);
  for (const auto & lane : map->laneletLayer.search(box)) {
    if (std::string(lane.attributeOr(lanelet::AttributeName::Subtype, "")) != "crosswalk") continue;
    auto walk = lane.polygon2d().basicPolygon();
    if (!boost::geometry::disjoint(walk, area)) crosswalks.push_back(std::move(walk));
  }
  std::vector<lanelet::BasicPolygon2d> conflicts;
  for (const auto & conflict : route_handler.getRoutingGraphPtr()->conflicting(turn)) {
    if (const auto lane = conflict.lanelet()) conflicts.push_back(lane->polygon2d().basicPolygon());
  }
  std::optional<lanelet::BasicPolygon2d> after;
  const auto & target = get_target_lanes();
  for (size_t i = 0; i + 1 < target.size(); ++i) {
    if (target[i].id() == turn.id()) after = target[i + 1].polygon2d().basicPolygon();
  }

  const auto & p = lane_change_parameters_->angled_change;
  constexpr double on_lane = 0.3;   // [m]
  constexpr double standing = 1.0;  // [m/s]
  const auto obstacle = [&](const PredictedObject & object) -> std::string {
    const auto label =
      autoware::object_recognition_utils::getHighestProbLabel(object.classification);
    const auto & at = object.kinematics.initial_pose_with_covariance.pose.position;
    const lanelet::BasicPoint2d point(at.x, at.y);
    const auto to = [&](const lanelet::BasicPolygon2d & polygon) {
      return static_cast<double>(boost::geometry::distance(point, polygon));
    };
    const double to_turn = to(area);
    const bool is_person = label == ObjectClassification::PEDESTRIAN;
    if (
      is_person || label == ObjectClassification::BICYCLE ||
      label == ObjectClassification::MOTORCYCLE) {
      double nearest = to_turn;
      for (const auto & walk : crosswalks) nearest = std::min(nearest, to(walk));
      if (nearest < p.person_distance) return "a person or bicycle at the turn";
    }
    if (is_person) return "";
    const auto & twist = object.kinematics.initial_twist_with_covariance.twist.linear;
    const bool stands = std::hypot(twist.x, twist.y) < standing;
    if (stands && to_turn < on_lane) return "something stands in the turn";
    if (label == ObjectClassification::UNKNOWN) return "";
    if (stands && after && to(*after) < on_lane && to_turn < p.queue_distance) {
      return "cars stand after the turn";
    }
    const bool is_beside_turn = to_turn > on_lane && to_turn < p.conflict_distance;
    const bool crosses = is_beside_turn && std::any_of(
                                             conflicts.begin(), conflicts.end(),
                                             [&](const auto & lane) { return to(lane) < on_lane; });
    return crosses ? "a car on a lane that crosses the turn" : "";
  };
  for (const auto & object : planner_data_->dynamic_object->objects) {
    if (object.classification.empty()) continue;
    if (const auto why = obstacle(object); !why.empty()) {
      decision_trace_.event("hold", why);
      return false;
    }
  }
  return true;
}
}  // namespace autoware::behavior_path_planner
