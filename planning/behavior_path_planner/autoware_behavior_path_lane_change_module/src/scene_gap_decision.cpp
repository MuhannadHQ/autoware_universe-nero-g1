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
// The gap decision of a lane change inside Autoware: this file turns the planner's data into the
// plain numbers of decision/gap_decision.hpp and the answer back. No rule about other cars belongs
// here.

#include "autoware/behavior_path_lane_change_module/scene.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware/object_recognition_utils/object_recognition_utils.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
namespace decision = lane_change::decision;
using autoware_perception_msgs::msg::ObjectClassification;

constexpr double range_along = 100.0;  // [m] the tracker sees no farther
constexpr double max_age = 0.5;        // [s] an object message is carried forward by at most this
constexpr double min_lane_width = 2.5;
constexpr double max_lane_width = 4.5;

decision::Point to_point(const geometry_msgs::msg::Point & p)
{
  return {p.x, p.y};
}

void append(std::vector<decision::Point> & line, const lanelet::ConstLanelet & lane)
{
  for (const auto & p : lane.centerline2d()) line.push_back({p.x(), p.y()});
}

/// the way into the target lane, in driving order
std::vector<decision::Point> way_into(
  const lanelet::ConstLanelets & preceding, const decision::Point & target_start)
{
  if (preceding.empty()) return {};
  const auto to_start = [&](const lanelet::ConstLanelet & lane) {
    const auto end = lane.centerline2d().back();
    return std::hypot(end.x() - target_start.x, end.y() - target_start.y);
  };
  auto lanes = preceding;
  if (to_start(lanes.front()) < to_start(lanes.back())) std::reverse(lanes.begin(), lanes.end());
  std::vector<decision::Point> line;
  for (const auto & lane : lanes) append(line, lane);
  return line;
}
}  // namespace

void NormalLaneChange::update_target_frames()
{
  const auto & lanes = *common_data_ptr_->lanes_ptr;
  std::vector<lanelet::Id> ids;
  for (const auto & lane : lanes.target) ids.push_back(lane.id());
  for (const auto & way : lanes.preceding_target) {
    for (const auto & lane : way) ids.push_back(lane.id());
  }
  if (ids == target_frame_ids_) return;
  target_frame_ids_ = std::move(ids);
  target_frames_.clear();

  std::vector<decision::Point> target;
  for (const auto & lane : lanes.target) append(target, lane);
  if (target.size() < 2) return;
  const auto add_frame = [&](std::vector<decision::Point> line) {
    const auto origin = line.size();
    line.insert(line.end(), target.begin(), target.end());
    target_frames_.emplace_back(line, origin);
  };
  for (const auto & way : lanes.preceding_target) add_frame(way_into(way, target.front()));
  if (target_frames_.empty()) add_frame({});
}

void NormalLaneChange::observe_cars()
{
  if (!common_data_ptr_->is_data_available() || !common_data_ptr_->is_lanes_available()) {
    ego_place_.reset();
    return;
  }
  update_target_frames();
  target_ways_ = decision::ways_past(
    target_frames_, to_point(getEgoPosition()), tf2::getYaw(getEgoPose().orientation));
  ego_place_ = decision::locate_in_nearest(target_ways_, to_point(getEgoPosition()));
  if (!ego_place_) return;
  // another target lane: what is known sideways about the cars does not hold there
  constexpr double other_lane = 1.0;  // [m] in one cycle
  if (memory_->ego_lateral && std::abs(*memory_->ego_lateral - ego_place_->lateral) > other_lane) {
    memory_->gap_decision.reset();
  }
  memory_->ego_lateral = ego_place_->lateral;

  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  const double off_own_lane = common_data_ptr_->transient_data.current_lanes_ego_arc.distance;
  gap_lane_width_ =
    std::clamp(side * (off_own_lane - ego_place_->lateral), min_lane_width, max_lane_width);

  const rclcpp::Time now(planner_data_->self_odometry->header.stamp);
  const auto & objects = *planner_data_->dynamic_object;
  const double age = std::clamp((now - rclcpp::Time(objects.header.stamp)).seconds(), 0.0, max_age);
  std::vector<decision::ObservedCar> cars;
  for (const auto & object : objects.objects) {
    if (!utils::lane_change::is_vehicle(object)) continue;
    const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
    const auto & twist = object.kinematics.initial_twist_with_covariance.twist.linear;
    const auto place = decision::locate_in_nearest(target_ways_, to_point(pose.position));
    if (!place) continue;
    const double yaw = tf2::getYaw(pose.orientation) + std::atan2(twist.y, twist.x);
    const double speed = std::hypot(twist.x, twist.y) * std::cos(yaw - place->heading);
    const double x = place->station - ego_place_->station + speed * age;
    if (std::abs(x) > range_along) continue;
    cars.push_back(
      {autoware_utils::to_hex_string(object.object_id), x, gap_lane_width_ + side * place->lateral,
       speed, object.shape.dimensions.x, object.shape.dimensions.y});
  }

  auto parameters = lane_change_parameters_->gap_decision;
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  parameters.ego_front = vehicle.max_longitudinal_offset_m;
  parameters.ego_rear = vehicle.rear_overhang_m;
  memory_->gap_decision.set_parameters(parameters);
  memory_->gap_decision.observe(
    now.seconds(), gap_lane_width_, cars, common_data_ptr_->get_ego_speed());
  look_back();
}

void NormalLaneChange::look_back()
{
  rear_view_.reset();
  if (!ego_place_) return;
  constexpr double min_height = 0.9;     // [m] the lidars look over what is lower
  constexpr double max_ahead = 2.0;      // [m] of the base link
  constexpr double max_distance = 65.0;  // [m]
  const auto & pose = getEgoPose();
  const double c = std::cos(tf2::getYaw(pose.orientation));
  const double s = std::sin(tf2::getYaw(pose.orientation));
  const auto on_map = [&](const double x, const double y) {
    return decision::Point{pose.position.x + c * x - s * y, pose.position.y + s * x + c * y};
  };
  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;

  std::vector<decision::SeenObject> objects;
  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto & at = object.kinematics.initial_pose_with_covariance.pose;
    const double dx = at.position.x - pose.position.x;
    const double dy = at.position.y - pose.position.y;
    if (c * dx + s * dy > max_ahead || std::hypot(dx, dy) > max_distance) continue;
    const auto place = decision::locate_in_nearest(target_ways_, to_point(at.position));
    if (!place) continue;
    decision::SeenObject seen;
    seen.id = autoware_utils::to_hex_string(object.object_id);
    seen.is_car_in_target_lane =
      utils::lane_change::is_vehicle(object) && std::abs(place->lateral) < 0.5 * gap_lane_width_;
    seen.front = place->station + 0.5 * object.shape.dimensions.x;
    if (!seen.is_car_in_target_lane && object.shape.dimensions.z < min_height) continue;
    seen.outline = utils::lane_change::corners_on_map(object);
    objects.push_back(std::move(seen));
  }

  // The lidars: the top one and the one on the side of the change, whose low rays end at 30 m.
  const auto & p = lane_change_parameters_->rear_view;
  const std::vector<decision::Eye> eyes{
    {on_map(0.43, 0.0), p.range + 2.0}, {on_map(0.65, side * 0.13), 30.0}};
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const double rear = ego_place_->station - vehicle.rear_overhang_m;
  rear_view_ = decision::look_back(target_ways_, rear, -side, eyes, objects, p);
  needed_view_ = decision::needed_view(common_data_ptr_->get_ego_speed(), p);
}

bool NormalLaneChange::is_view_short() const
{
  return rear_view_ && rear_view_->length < needed_view_;
}

double NormalLaneChange::ego_lateral() const
{
  if (!ego_place_) return 0.0;
  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  return gap_lane_width_ + side * ego_place_->lateral;
}

double NormalLaneChange::body_over_line() const
{
  if (!ego_place_) return std::numeric_limits<double>::lowest();
  const double half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  return ego_lateral() + half_width - 0.5 * gap_lane_width_;
}

double NormalLaneChange::distance_to_line() const
{
  if (is_body_over_line()) return 0.0;
  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  const double half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  if (phase_.is_running() && is_beside(lane_change::SidePlan::Beside::lanes)) {
    // it stayed for somebody: from there on
    const auto ramp = finishing_ramp();
    const double end = ramp.end_station() - memory_->station;
    const double at_line = 0.5 * gap_lane_width_ - half_width;
    constexpr double step = 0.5;  // [m]
    double ahead = 0.0;
    while (ahead < end && ramp.at(memory_->station + ahead).offset < at_line) ahead += step;
    return ahead;
  }
  if (status_.is_valid_path) {
    for (const auto & point : status_.lane_change_path.path.points) {
      const auto place =
        decision::locate_in_nearest(target_ways_, to_point(point.point.pose.position));
      if (!place || place->station <= ego_place_->station) continue;
      const double over = side * place->lateral + half_width + 0.5 * gap_lane_width_;
      if (over >= 0.0) return place->station - ego_place_->station;
    }
  }
  // no path yet: a usual change at this speed
  const double v = common_data_ptr_->get_ego_speed();
  return decision::line_within_shift(std::max(2.0, 2.0 * v), std::max(14.0, 5.0 * v));
}

bool NormalLaneChange::is_body_in_target_lane() const
{
  const double width = common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  return body_over_line() >= width;
}

bool NormalLaneChange::is_body_over_line() const
{
  return body_over_line() >= 0.0;
}

std::optional<decision::Obstacle> NormalLaneChange::place_across(
  const PredictedObject & object) const
{
  const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
  const auto place = decision::locate_in_nearest(target_ways_, to_point(pose.position));
  if (!ego_place_ || !place) return {};
  const double side = direction_ == Direction::RIGHT ? -1.0 : 1.0;
  const double c = std::cos(place->heading);
  const double s = std::sin(place->heading);
  decision::Obstacle obstacle;
  obstacle.x = place->station - ego_place_->station;
  obstacle.lateral = gap_lane_width_ + side * place->lateral;
  for (const auto & corner : utils::lane_change::corners_on_map(object)) {
    const double dx = corner.x - pose.position.x;
    const double dy = corner.y - pose.position.y;
    obstacle.half_length = std::max(obstacle.half_length, std::abs(dx * c + dy * s));
    obstacle.half_width = std::max(obstacle.half_width, std::abs(-dx * s + dy * c));
  }
  const auto & twist = object.kinematics.initial_twist_with_covariance.twist.linear;
  const double course = tf2::getYaw(pose.orientation) + std::atan2(twist.y, twist.x);
  obstacle.speed = std::hypot(twist.x, twist.y) * std::cos(course - place->heading);
  return obstacle;
}

bool NormalLaneChange::stands_beside_change(const PredictedObject & object) const
{
  // A car that stands or creeps in the lane beyond, beside the target lane: the change passes it.
  if (!utils::lane_change::is_vehicle(object)) return false;
  const auto & speed = object.kinematics.initial_twist_with_covariance.twist.linear;
  if (std::hypot(speed.x, speed.y) >= lane_change_parameters_->gap_decision.min_car_speed) {
    return false;
  }
  const auto place = place_across(object);
  if (!place) return false;
  const double half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  const double room = place->lateral - place->half_width - (gap_lane_width_ + half_width);
  return room >= lane_change_parameters_->passed_object_margin;
}

bool NormalLaneChange::is_judged_by_gap_decision(const std::string & id) const
{
  // a car the filter did not get in this cycle (its class changed) belongs to the path check
  const auto & filter = memory_->gap_decision.filter();
  const auto * car = filter.is_seen(id) ? filter.find(id) : nullptr;
  return car != nullptr && decision::is_judged(*car, lane_change_parameters_->gap_decision);
}

decision::Verdict NormalLaneChange::decide_gap(const decision::Phase phase)
{
  decision::Verdict verdict;
  if (!ego_place_) {
    // no lanes or no data in this cycle: do not start, but do not turn a running change back for it
    verdict.go = phase != decision::Phase::waiting;
    return verdict;
  }
  decision::Situation situation;
  situation.time = rclcpp::Time(planner_data_->self_odometry->header.stamp).seconds();
  situation.phase = phase;
  situation.ego_speed = common_data_ptr_->get_ego_speed();
  situation.lane_width = gap_lane_width_;
  situation.ego_lateral = ego_lateral();
  situation.ego_half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  situation.to_line = distance_to_line();
  situation.is_held = phase == decision::Phase::merging && phase_.is_staying();
  if (rear_view_) {
    situation.clear_view = rear_view_->length;
    situation.needed_view = needed_view_;
    situation.may_feel_out = may_feel_out();
  }
  verdict = memory_->gap_decision.decide(situation);
  if (verdict.reason == decision::Reason::short_view && rear_view_) {
    verdict.car = rear_view_->hidden_by;
    verdict.brake = rear_view_->length;
    verdict.limit = needed_view_;
  }
  if (verdict.reason != decision::Reason::none) {
    decision_trace_.event(
      verdict.go ? "watch" : (phase == decision::Phase::waiting ? "hold" : "take back"),
      decision::to_string(verdict.reason), verdict.car.substr(0, 8), verdict.brake, verdict.limit);
  }
  return verdict;
}
}  // namespace autoware::behavior_path_planner
