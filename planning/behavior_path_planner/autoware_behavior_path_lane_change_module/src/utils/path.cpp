// Copyright 2024 TIER IV, Inc.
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

#include "autoware/behavior_path_lane_change_module/utils/path.hpp"

#include "autoware/behavior_path_lane_change_module/structs/data.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/decision_trace.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/motion_utils/trajectory/path_shift.hpp>
#include <autoware_frenet_planner/frenet_planner.hpp>
#include <range/v3/action/insert.hpp>
#include <range/v3/action/remove_if.hpp>
#include <range/v3/algorithm.hpp>
#include <range/v3/numeric/accumulate.hpp>
#include <range/v3/view.hpp>

#include <fmt/format.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace
{
using autoware::behavior_path_planner::LaneChangeInfo;
using autoware::behavior_path_planner::PathPointWithLaneId;
using autoware::behavior_path_planner::PathShifter;
using autoware::behavior_path_planner::PathWithLaneId;
using autoware::behavior_path_planner::ShiftedPath;
using autoware::behavior_path_planner::lane_change::CommonDataPtr;
using autoware::behavior_path_planner::lane_change::LCParamPtr;

using autoware::behavior_path_planner::LaneChangePhaseMetrics;
using autoware::behavior_path_planner::ShiftLine;
using autoware::behavior_path_planner::lane_change::TrajectoryGroup;
using autoware::frenet_planner::FrenetState;
using autoware::frenet_planner::SamplingParameters;
using autoware::route_handler::Direction;
using autoware::sampler_common::FrenetPoint;
using autoware::sampler_common::transform::Spline2D;
using autoware_utils::LineString2d;
using autoware_utils::Point2d;
using geometry_msgs::msg::Pose;

template <typename T>
T sign(const Direction direction)
{
  return static_cast<T>(direction == Direction::LEFT ? 1.0 : -1.0);
}

double calc_resample_interval(
  const double lane_changing_length, const double lane_changing_velocity)
{
  constexpr auto min_resampling_points{30.0};
  constexpr auto resampling_dt{0.2};
  return std::max(
    lane_changing_length / min_resampling_points, lane_changing_velocity * resampling_dt);
}

PathWithLaneId get_reference_path_from_target_lane(
  const CommonDataPtr & common_data_ptr, const Pose & lane_changing_start_pose,
  const double lane_changing_length, const double resample_interval)
{
  const auto & route_handler = *common_data_ptr->route_handler_ptr;
  const auto & target_lanes = common_data_ptr->lanes_ptr->target;
  const auto target_lane_length = common_data_ptr->transient_data.target_lane_length;
  const auto is_goal_in_route = common_data_ptr->lanes_ptr->target_lane_in_goal_section;
  const auto next_lc_buffer = common_data_ptr->transient_data.next_dist_buffer.min;
  const auto forward_path_length = common_data_ptr->bpp_param_ptr->forward_path_length;

  const auto lane_change_start_arc_position =
    lanelet::utils::getArcCoordinates(target_lanes, lane_changing_start_pose);

  const double s_start = lane_change_start_arc_position.length;
  const double s_end = std::invoke([&]() {
    const auto dist_from_lc_start = s_start + lane_changing_length + forward_path_length;
    if (is_goal_in_route) {
      const double s_goal =
        lanelet::utils::getArcCoordinates(target_lanes, route_handler.getGoalPose()).length -
        next_lc_buffer;
      return std::min(dist_from_lc_start, s_goal);
    }
    return std::min(dist_from_lc_start, target_lane_length - next_lc_buffer);
  });

  // Too short a reference path has nothing to resample: the resampling throws and would take the
  // node down (upstream #13566).
  constexpr double epsilon = 1e-4;
  if (lane_changing_length <= 0.0 || s_end - s_start + epsilon < lane_changing_length) {
    return PathWithLaneId();
  }

  const auto lane_changing_reference_path =
    route_handler.getCenterLinePath(target_lanes, s_start, s_end);
  const auto & points = lane_changing_reference_path.points;
  if (
    points.size() < 2 ||
    autoware::motion_utils::calcArcLength(points) + epsilon < lane_changing_length) {
    return PathWithLaneId();
  }

  try {
    return autoware::behavior_path_planner::utils::resamplePathWithSpline(
      lane_changing_reference_path, resample_interval, true, {0.0, lane_changing_length});
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      autoware::behavior_path_planner::utils::lane_change::get_logger(),
      "failed to resample the target lane reference path: %s", e.what());
    return PathWithLaneId();
  }
}

ShiftLine get_lane_changing_shift_line(
  const Pose & lane_changing_start_pose, const Pose & lane_changing_end_pose,
  const PathWithLaneId & reference_path, const double shift_length)
{
  ShiftLine shift_line;
  shift_line.end_shift_length = shift_length;
  shift_line.start = lane_changing_start_pose;
  shift_line.end = lane_changing_end_pose;
  shift_line.start_idx = autoware::motion_utils::findNearestIndex(
    reference_path.points, lane_changing_start_pose.position);
  shift_line.end_idx = autoware::motion_utils::findNearestIndex(
    reference_path.points, lane_changing_end_pose.position);

  return shift_line;
}

ShiftedPath get_shifted_path(
  const PathWithLaneId & target_lane_reference_path, const LaneChangeInfo & lane_change_info)
{
  const auto longitudinal_acceleration = lane_change_info.longitudinal_acceleration;

  PathShifter path_shifter;
  path_shifter.setPath(target_lane_reference_path);
  path_shifter.addShiftLine(lane_change_info.shift_line);
  path_shifter.setLongitudinalAcceleration(longitudinal_acceleration.lane_changing);
  const auto initial_lane_changing_velocity = lane_change_info.velocity.lane_changing;
  path_shifter.setVelocity(initial_lane_changing_velocity);
  path_shifter.setLateralAccelerationLimit(std::abs(lane_change_info.lateral_acceleration));

  constexpr auto offset_back = false;
  ShiftedPath shifted_path;
  [[maybe_unused]] const auto success = path_shifter.generate(&shifted_path, offset_back);
  return shifted_path;
}

/// [1/m] The sharpest turn that the robot can drive `distance` ahead: as far as it can steer, and not
/// with more sideways acceleration than a change may have at the speed that it really has there.
double calc_sharpest_turn(
  const CommonDataPtr & common_data_ptr, const double planned_speed, const double distance)
{
  const auto & p = *common_data_ptr->bpp_param_ptr;
  const auto & vehicle = p.vehicle_info;
  const double v = common_data_ptr->get_ego_speed();
  const double reached = std::sqrt(v * v + 2.0 * p.max_acc * std::max(0.0, distance));
  const double speed = std::min(planned_speed, reached);
  const double steered = vehicle.calcCurvatureFromSteerAngle(vehicle.max_steer_angle_rad);
  const double lateral = common_data_ptr->lc_param_ptr->trajectory.lat_acc_map.find(speed).second;
  return lateral < steered * speed * speed ? lateral / (speed * speed) : steered;
}

struct Kink
{
  double yaw{0.0};      ///< [rad]
  double allowed{0.0};  ///< [rad]
};

/// The change begins with a turn that is too sharp. `yaw_th_rad` is the limit for the road; at walking
/// pace the robot can turn farther on the way between the two points (`sharpest_turn`).
std::optional<Kink> find_kink(
  const PathWithLaneId & prepare_segment, const PathWithLaneId & lane_changing_segment,
  const double yaw_th_rad, const double sharpest_turn)
{
  const auto & prepare = prepare_segment.points;
  const auto & lane_changing = lane_changing_segment.points;

  if (prepare.size() <= 1 || lane_changing.size() <= 1) {
    return std::nullopt;
  }

  const auto & p1 = std::prev(prepare.end() - 1)->point.pose;
  const auto & p2 = std::next(lane_changing.begin())->point.pose;
  const Kink kink{
    std::abs(
      autoware_utils::normalize_radian(tf2::getYaw(p1.orientation) - tf2::getYaw(p2.orientation))),
    std::max(yaw_th_rad, sharpest_turn * autoware_utils::calc_distance2d(p1, p2))};
  if (kink.yaw > kink.allowed) {
    return kink;
  }
  return std::nullopt;
}

std::string describe(const Kink & kink)
{
  return fmt::format(
    "Excessive yaw difference {yaw_diff:2.2f}[deg]. The threshold is {th_yaw_diff:2.2f}[deg].",
    fmt::arg("yaw_diff", autoware_utils::rad2deg(kink.yaw)),
    fmt::arg("th_yaw_diff", autoware_utils::rad2deg(kink.allowed)));
}

Spline2D init_reference_spline(const std::vector<PathPointWithLaneId> & target_lanes_ref_path)
{
  std::vector<double> xs;
  std::vector<double> ys;
  xs.reserve(target_lanes_ref_path.size());
  ys.reserve(target_lanes_ref_path.size());
  for (const auto & p : target_lanes_ref_path) {
    xs.push_back(p.point.pose.position.x);
    ys.push_back(p.point.pose.position.y);
  }

  return {xs, ys};
}

FrenetState init_frenet_state(
  const FrenetPoint & start_position, const LaneChangePhaseMetrics & prepare_metrics)
{
  FrenetState initial_state;
  initial_state.position = start_position;
  initial_state.longitudinal_velocity = prepare_metrics.velocity;
  initial_state.lateral_velocity =
    0.0;  // TODO(Maxime): this can be sampled if we want but it would impact the LC duration
  initial_state.longitudinal_acceleration = prepare_metrics.sampled_lon_accel;
  initial_state.lateral_acceleration = prepare_metrics.lat_accel;
  return initial_state;
}

SamplingParameters init_sampling_parameters(
  const CommonDataPtr & common_data_ptr, const LaneChangePhaseMetrics & prepare_metrics,
  const FrenetState & initial_state, const Spline2D & ref_spline)
{
  const auto & trajectory = common_data_ptr->lc_param_ptr->trajectory;
  const auto min_lc_vel = trajectory.min_lane_changing_velocity;
  const auto [min_lateral_acc, max_lateral_acc] =
    trajectory.lat_acc_map.find(std::max(min_lc_vel, prepare_metrics.velocity));
  const auto duration = autoware::motion_utils::calc_shift_time_from_jerk(
    std::abs(initial_state.position.d), trajectory.lateral_jerk, max_lateral_acc);
  const auto final_velocity =
    std::max(min_lc_vel, prepare_metrics.velocity + prepare_metrics.sampled_lon_accel * duration);
  const auto lc_length = duration * (prepare_metrics.velocity + final_velocity) * 0.5;
  const auto target_s = std::min(ref_spline.lastS(), initial_state.position.s + lc_length);
  // for smooth lateral motion we want a constant lateral acceleration profile
  // this means starting from a 0 lateral velocity and setting a positive target lateral velocity
  const auto max_lat_vel = duration * max_lateral_acc;
  const auto target_lat_vel = std::min(max_lat_vel, initial_state.position.d / duration);

  SamplingParameters sampling_parameters;
  const auto & safety = common_data_ptr->lc_param_ptr->safety;
  sampling_parameters.resolution = safety.collision_check.prediction_time_resolution;
  sampling_parameters.parameters.emplace_back();
  sampling_parameters.parameters.back().target_duration = duration;
  sampling_parameters.parameters.back().target_state.position = {target_s, 0.0};
  sampling_parameters.parameters.back().target_state.lateral_velocity =
    std::copysign(target_lat_vel, sign<double>(common_data_ptr->direction));
  sampling_parameters.parameters.back().target_state.lateral_acceleration = 0.0;
  sampling_parameters.parameters.back().target_state.longitudinal_velocity = final_velocity;
  sampling_parameters.parameters.back().target_state.longitudinal_acceleration =
    prepare_metrics.sampled_lon_accel;
  return sampling_parameters;
}

std::vector<double> calc_curvatures(
  const std::vector<PathPointWithLaneId> & points, const Pose & current_pose)
{
  const auto nearest_segment_idx =
    autoware::motion_utils::findNearestSegmentIndex(points, current_pose.position);

  // Ignore all path points behind ego vehicle.
  if (points.size() <= nearest_segment_idx + 2) {
    return {};
  }

  std::vector<double> curvatures;
  curvatures.reserve(points.size() - nearest_segment_idx + 2);
  for (const auto & [p1, p2, p3] : ranges::views::zip(
         points | ranges::views::drop(nearest_segment_idx),
         points | ranges::views::drop(nearest_segment_idx + 1),
         points | ranges::views::drop(nearest_segment_idx + 2))) {
    const auto point1 = autoware_utils::get_point(p1);
    const auto point2 = autoware_utils::get_point(p2);
    const auto point3 = autoware_utils::get_point(p3);

    curvatures.push_back(autoware_utils::calc_curvature(point1, point2, point3));
  }

  return curvatures;
}

double calc_average_curvature(const std::vector<double> & curvatures)
{
  const auto filter_zeros = [](const auto & k) { return k != 0.0; };
  auto filtered_k = curvatures | ranges::views::filter(filter_zeros);
  if (filtered_k.empty()) {
    return 0.0;
  }
  const auto sums_of_curvatures = [](float sum, const double k) { return sum + std::abs(k); };
  const auto sum_of_k = ranges::accumulate(filtered_k, 0.0, sums_of_curvatures);
  const auto count_k = static_cast<double>(ranges::distance(filtered_k));
  return sum_of_k / count_k;
}

LineString2d get_linestring_bound(const lanelet::ConstLanelets & lanes, const Direction direction)
{
  LineString2d line_string;
  const auto & get_bound = [&](const lanelet::ConstLanelet & lane) {
    return (direction == Direction::LEFT) ? lane.leftBound2d() : lane.rightBound2d();
  };

  const auto reserve_size = ranges::accumulate(
    lanes, 0UL,
    [&](auto sum, const lanelet::ConstLanelet & lane) { return sum + get_bound(lane).size(); });
  line_string.reserve(reserve_size);
  for (const auto & lane : lanes) {
    ranges::for_each(get_bound(lane), [&line_string](const auto & point) {
      boost::geometry::append(line_string, Point2d(point.x(), point.y()));
    });
  }
  return line_string;
}

Point2d shift_point(const Point2d & p1, const Point2d & p2, const double offset)
{
  // Calculate the perpendicular vector
  double dx = p2.x() - p1.x();
  double dy = p2.y() - p1.y();
  double length = std::sqrt(dx * dx + dy * dy);

  // Normalize and find the perpendicular direction
  double nx = -dy / length;
  double ny = dx / length;

  return {p1.x() + nx * offset, p1.y() + ny * offset};
}

bool check_out_of_bound_paths(
  const CommonDataPtr & common_data_ptr, const std::vector<Pose> & lane_changing_poses,
  const LineString2d & lane_boundary, const Direction direction)
{
  const auto distance = (0.5 * common_data_ptr->bpp_param_ptr->vehicle_width + 0.1);
  const auto offset = sign<double>(direction) * distance;  // invert direction
  if (lane_changing_poses.size() <= 2) {
    return true;  // Remove candidates with insufficient poses
  }

  LineString2d path_ls;
  path_ls.reserve(lane_changing_poses.size());

  const auto segments = lane_changing_poses | ranges::views::sliding(2);
  ranges::for_each(segments | ranges::views::drop(1), [&](const auto & segment) {
    const auto & p1 = segment[0].position;
    const auto & p2 = segment[1].position;
    boost::geometry::append(path_ls, shift_point({p2.x, p2.y}, {p1.x, p1.y}, offset));
  });

  return boost::geometry::disjoint(path_ls, lane_boundary);  // Remove if disjoint
}

/// [m] on the target lanes from `lc_start_pose` to where the next change needs its room, or the
/// goal
double calc_room_before_next_change(
  const CommonDataPtr & common_data_ptr, const Pose & lc_start_pose)
{
  const auto & lanes = *common_data_ptr->lanes_ptr;
  const auto & transient_data = common_data_ptr->transient_data;
  const auto station_of = [&](const Pose & pose) {
    return lanelet::utils::getArcCoordinates(lanes.target, pose).length;
  };
  const auto end = lanes.target_lane_in_goal_section
                     ? station_of(common_data_ptr->route_handler_ptr->getGoalPose())
                     : transient_data.target_lane_length;
  return end - transient_data.next_dist_buffer.min - station_of(lc_start_pose);
}

/// [m] on the target lanes from `pose` to their end, or to the goal
double calc_distance_to_target_end(const CommonDataPtr & common_data_ptr, const Pose & pose)
{
  const auto & points = common_data_ptr->target_lanes_path.points;
  const auto end = common_data_ptr->lanes_ptr->target_lane_in_goal_section
                     ? common_data_ptr->route_handler_ptr->getGoalPose().position
                     : points.back().point.pose.position;
  return nero_mu::calcSignedArcLength(points, pose.position, end);
}

/// No point of a change is driven faster than the robot can still stop from there before the target
/// lane ends. Each point has its own way to go: the speed of the end is no limit for the start.
void limit_to_target_end(const CommonDataPtr & common_data_ptr, TrajectoryGroup & group)
{
  auto & change = group.lane_changing;
  if (change.poses.empty()) return;
  const double from_end = calc_distance_to_target_end(common_data_ptr, change.poses.back());
  const double brake = std::abs(common_data_ptr->bpp_param_ptr->min_acc);
  const double slowest = common_data_ptr->lc_param_ptr->trajectory.min_lane_changing_velocity;
  const double fastest = common_data_ptr->bpp_param_ptr->max_vel;
  const double end = change.frenet_points.back().s;
  for (auto && [speed, point] :
       ranges::views::zip(change.longitudinal_velocities, change.frenet_points)) {
    const double left = std::max(0.0, from_end + end - point.s);
    const double limit = std::clamp(std::sqrt(2.0 * brake * left), slowest, fastest);
    speed = std::clamp(speed, 0.0, limit);
  }
}

};  // namespace

namespace autoware::behavior_path_planner::utils::lane_change
{
namespace trace = behavior_path_planner::lane_change::trace;
using behavior_path_planner::lane_change::CommonDataPtr;
using behavior_path_planner::lane_change::PathType;

void move_sideways(
  PathWithLaneId & path, const geometry_msgs::msg::Point & ego,
  const std::function<SidewaysMove(double, const geometry_msgs::msg::Pose &)> & move)
{
  double ahead = autoware::motion_utils::calcSignedArcLength(path.points, ego, size_t{0});
  auto last = path.points.front().point.pose.position;
  for (auto & point : path.points) {
    auto & pose = point.point.pose;
    ahead += autoware_utils::calc_distance2d(last, pose.position);
    last = pose.position;
    const auto [to_left, direction] = move(ahead, pose);
    pose.position.x -= std::sin(direction) * to_left;
    pose.position.y += std::cos(direction) * to_left;
  }
  autoware::motion_utils::insertOrientation(path.points, true);
}

void refine_near(PathWithLaneId & path, const geometry_msgs::msg::Point & ego)
{
  constexpr double interval = 0.5;  // [m]
  constexpr double behind = 4.0;    // [m]
  constexpr double ahead = 15.0;    // [m]
  const double at = autoware::motion_utils::calcSignedArcLength(path.points, size_t{0}, ego);
  if (at + ahead <= 0.0) return;
  constexpr bool keep_points = true;
  path = behavior_path_planner::utils::resamplePathWithSpline(path, interval, keep_points, {at - behind, at + ahead});
}

PathWithLaneId without_stops(const PathWithLaneId & path, const PathWithLaneId & road)
{
  constexpr double standing = 1e-3;  // [m/s]
  auto result = path;
  if (road.points.empty()) return result;
  for (auto & point : result.points) {
    auto & speed = point.point.longitudinal_velocity_mps;
    if (std::abs(speed) >= standing) continue;
    const auto nearest =
      autoware::motion_utils::findNearestIndex(road.points, point.point.pose.position);
    speed = road.points.at(nearest).point.longitudinal_velocity_mps;
  }
  return result;
}

namespace
{
size_t find_ego_segment(const CommonDataPtr & common_data_ptr, const PathWithLaneId & path)
{
  return nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
    path.points, common_data_ptr->get_ego_pose(), 3.0, 1.0);
}

/// @throws std::logic_error when the change would start before the target lane begins
WayToStart find_way_to_start(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & prev_module_path,
  const size_t ego_segment, const double prep_length)
{
  const auto & current_lanes = common_data_ptr->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr->lanes_ptr->target;

  WayToStart way;
  way.path = prev_module_path;
  utils::clipPathLength(
    way.path, ego_segment, prep_length, common_data_ptr->bpp_param_ptr->backward_path_length);
  if (way.path.points.empty()) return way;

  const auto & lc_start_pose = way.path.points.back().point.pose;

  // TODO(Quda, Azu): Is it possible to remove these checks if we ensure prepare segment length is
  // larger than distance to target lane start
  way.is_in_lanes = is_valid_start_point(common_data_ptr, lc_start_pose);
  if (!way.is_in_lanes) return way;

  // lane changing start is at the end of prepare segment
  const auto target_length_from_lane_change_start_pose =
    utils::getArcLengthToTargetLanelet(current_lanes, target_lanes.front(), lc_start_pose);

  // Check if the lane changing start point is not on the lanes next to target lanes,
  if (target_length_from_lane_change_start_pose > std::numeric_limits<double>::epsilon()) {
    throw std::logic_error("lane change start is behind target lanelet!");
  }

  const auto curvatures = calc_curvatures(way.path.points, common_data_ptr->get_ego_pose());

  // curvatures may be empty if ego is near the terminal start of the path.
  if (!curvatures.empty()) way.bend = calc_average_curvature(curvatures);
  return way;
}

/// May a change begin at the end of `way`, `prep_length` ahead?
bool may_begin_after(
  const CommonDataPtr & common_data_ptr, const WayToStart & way, const double prep_length,
  const RefusedShape & refused)
{
  if (way.path.points.empty()) {
    refused("there is no path to its start", trace::unknown, trace::unknown);
    return false;
  }
  if (!way.is_in_lanes) {
    refused("its start lies outside of the lanes [m] ahead", prep_length, trace::unknown);
    return false;
  }
  if (!way.bend) return true;

  RCLCPP_DEBUG(get_logger(), "average curvature: %.3f", *way.bend);
  // The robot drives this way with or without the change. The parameter is the limit for the road.
  constexpr double as_it_is = std::numeric_limits<double>::max();
  const auto limit = std::max(
    common_data_ptr->lc_param_ptr->trajectory.th_prepare_curvature,
    calc_sharpest_turn(common_data_ptr, as_it_is, prep_length));
  if (*way.bend <= limit) return true;
  refused("the way to its start bends too much [1/m]", *way.bend, limit);
  return false;
}
}  // namespace

bool get_prepare_segment(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & prev_module_path,
  const double prep_length, PathWithLaneId & prepare_segment, const RefusedShape & refused)
{
  if (common_data_ptr->lanes_ptr->current.empty() || common_data_ptr->lanes_ptr->target.empty()) {
    throw std::logic_error("Empty lanes!");
  }
  auto way = find_way_to_start(
    common_data_ptr, prev_module_path, find_ego_segment(common_data_ptr, prev_module_path),
    prep_length);
  const bool may_begin = may_begin_after(common_data_ptr, way, prep_length, refused);
  prepare_segment = std::move(way.path);
  return may_begin;
}

LaneChangePath get_candidate_path(
  const CommonDataPtr & common_data_ptr, const LaneChangePhaseMetrics & prep_metric,
  const LaneChangePhaseMetrics & lc_metric, const PathWithLaneId & prep_segment,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids, const double shift_length)
{
  const auto & route_handler = *common_data_ptr->route_handler_ptr;
  const auto & target_lanes = common_data_ptr->lanes_ptr->target;

  const auto resample_interval = calc_resample_interval(lc_metric.length, prep_metric.velocity);

  if (prep_segment.points.empty()) {
    throw std::logic_error("Empty prepare segment!");
  }

  const auto & lc_start_pose = prep_segment.points.back().point.pose;
  const auto target_lane_reference_path = get_reference_path_from_target_lane(
    common_data_ptr, lc_start_pose, lc_metric.length, resample_interval);

  if (target_lane_reference_path.points.empty()) {
    throw std::logic_error("Empty target reference!");
  }

  const auto lc_end_pose = std::invoke([&]() {
    const auto dist_to_lc_start =
      lanelet::utils::getArcCoordinates(target_lanes, lc_start_pose).length;
    const auto dist_to_lc_end = dist_to_lc_start + lc_metric.length;
    return route_handler.get_pose_from_2d_arc_length(target_lanes, dist_to_lc_end);
  });

  const auto shift_line = get_lane_changing_shift_line(
    lc_start_pose, lc_end_pose, target_lane_reference_path, shift_length);

  LaneChangeInfo lane_change_info{prep_metric, lc_metric, lc_start_pose, lc_end_pose, shift_line};
  lane_change_info.speed_limit = calculation::calc_speed_limit_on_change(
    *common_data_ptr->lc_param_ptr, shift_length, lc_metric.length, lc_metric.velocity);

  if (
    lane_change_info.length.sum() + common_data_ptr->transient_data.next_dist_buffer.min >
    common_data_ptr->transient_data.dist_to_terminal_end) {
    throw std::logic_error("invalid candidate path length!");
  }

  return utils::lane_change::construct_candidate_path(
    lane_change_info, prep_segment, target_lane_reference_path, sorted_lane_ids,
    calc_sharpest_turn(common_data_ptr, lc_metric.velocity, prep_metric.length));
}

LaneChangePath construct_candidate_path(
  const LaneChangeInfo & lane_change_info, const PathWithLaneId & prepare_segment,
  const PathWithLaneId & target_lane_reference_path,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids, const double sharpest_turn)
{
  const auto & shift_line = lane_change_info.shift_line;
  const auto speed_limit = static_cast<float>(lane_change_info.speed_limit);

  auto shifted_path = get_shifted_path(target_lane_reference_path, lane_change_info);

  if (shifted_path.path.points.empty()) {
    throw std::logic_error("Failed to generate shifted path.");
  }

  if (shifted_path.path.points.size() < shift_line.end_idx + 1) {
    throw std::logic_error("Path points are removed by PathShifter.");
  }

  const auto lc_end_idx_opt = autoware::motion_utils::findNearestIndex(
    shifted_path.path.points, lane_change_info.lane_changing_end);

  if (!lc_end_idx_opt) {
    throw std::logic_error("Lane change end idx not found on target path.");
  }

  // Most of the shapes that are given up fail here: before the lanes of every point are looked up.
  constexpr auto yaw_diff_th = autoware_utils::deg2rad(5.0);
  if (const auto kink = find_kink(prepare_segment, shifted_path.path, yaw_diff_th, sharpest_turn)) {
    throw std::logic_error(describe(*kink));
  }

  std::vector<int64_t> prev_ids;
  std::vector<int64_t> prev_sorted_ids;
  for (size_t i = 0; i < shifted_path.path.points.size(); ++i) {
    auto & point = shifted_path.path.points.at(i);
    if (i < *lc_end_idx_opt) {
      const auto & current_ids = point.lane_ids;
      point.lane_ids =
        replace_with_sorted_ids(current_ids, sorted_lane_ids, prev_ids, prev_sorted_ids);
      point.point.longitudinal_velocity_mps =
        std::min(point.point.longitudinal_velocity_mps, speed_limit);
      continue;
    }
    const auto nearest_idx = autoware::motion_utils::findNearestIndex(
      target_lane_reference_path.points, point.point.pose.position);
    point.lane_ids = target_lane_reference_path.points.at(nearest_idx).lane_ids;
  }

  LaneChangePath candidate_path;
  candidate_path.path = utils::combinePath(prepare_segment, shifted_path.path);
  candidate_path.shifted_path = shifted_path;
  candidate_path.info = lane_change_info;
  candidate_path.type = PathType::ConstantJerk;

  return candidate_path;
}

FrenetCandidates::FrenetCandidates(
  CommonDataPtr common_data_ptr, const PathWithLaneId & approach, RefusedShape refused)
: common_data_ptr_(std::move(common_data_ptr)),
  approach_(approach),
  refused_(std::move(refused)),
  own_lane_edge_(
    get_linestring_bound(common_data_ptr_->lanes_ptr->current, common_data_ptr_->direction))
{
}

FrenetCandidates::Place & FrenetCandidates::place_after(const double prepare_length)
{
  if (!ego_segment_) ego_segment_ = find_ego_segment(common_data_ptr_, approach_);
  const auto end = utils::getIdxByArclength(approach_, *ego_segment_, prepare_length);
  const auto known = places_.find(end);
  if (known != places_.end()) return known->second;
  // A place that throws is not kept: the next candidate there is refused in the same way.
  auto way = find_way_to_start(common_data_ptr_, approach_, *ego_segment_, prepare_length);
  auto & place = places_[end];
  place.way = std::move(way);
  return place;
}

void FrenetCandidates::work_out(Place & place) const
{
  const auto & transient_data = common_data_ptr_->transient_data;
  const auto & lc_start_pose = place.way.path.points.back().point.pose;

  const auto dist_to_end_from_lc_start =
    calculation::calc_dist_from_pose_to_terminal_end(
      common_data_ptr_, common_data_ptr_->lanes_ptr->target, lc_start_pose) -
    common_data_ptr_->lc_param_ptr->lane_change_finish_judge_buffer;
  // The longest change has to leave room for the next one, or its reference path is refused below
  // although a shorter change fits.
  const auto max_lc_len = std::min(
    transient_data.lane_changing_length.max,
    calc_room_before_next_change(common_data_ptr_, lc_start_pose));
  if (max_lc_len < transient_data.lane_changing_length.min) {
    place.refusal = {
      "it leaves too little road for the next change [m]", max_lc_len,
      transient_data.lane_changing_length.min};
    return;
  }

  auto start = std::make_shared<ChangeStart>();
  start->longest_change = std::min(dist_to_end_from_lc_start, max_lc_len);

  constexpr auto resample_interval = 0.5;
  start->line = get_reference_path_from_target_lane(
    common_data_ptr_, lc_start_pose, start->longest_change, resample_interval);
  const auto & line = start->line.points;
  if (line.empty()) {
    place.refusal = {
      "the target lane has no line to follow for its length [m]", start->longest_change,
      trace::unknown};
    return;
  }

  start->line_lengths.reserve(line.size());
  start->line_lengths.push_back(0.0);
  double ref_s = 0.0;
  for (auto it = line.begin(); std::next(it) != line.end(); ++it) {
    ref_s += autoware_utils::calc_distance2d(*it, *std::next(it));
    start->line_lengths.push_back(ref_s);
  }

  place.curve = init_reference_spline(line);
  place.on_curve = place.curve.frenet({lc_start_pose.position.x, lc_start_pose.position.y});
  start->prepare = place.way.path;
  place.start = std::move(start);
}

std::optional<TrajectoryGroup> FrenetCandidates::after(
  const LaneChangePhaseMetrics & prepare_metric)
{
  Place * place = nullptr;
  try {
    place = &place_after(prepare_metric.length);
    if (!may_begin_after(common_data_ptr_, place->way, prepare_metric.length, refused_)) return {};
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "%s", e.what());
    refused_(e.what(), trace::unknown, trace::unknown);
    return {};
  }

  if (!place->start && !place->refusal) work_out(*place);
  if (place->refusal) {
    refused_(place->refusal->why, place->refusal->value, place->refusal->limit);
    return {};
  }

  const auto initial_state = init_frenet_state(place->on_curve, prepare_metric);

  RCLCPP_DEBUG(
    get_logger(), "Initial state [s=%2.2f, d=%2.2f, s'=%2.2f, d'=%2.2f, s''=%2.2f, d''=%2.2f]",
    initial_state.position.s, initial_state.position.d, initial_state.longitudinal_velocity,
    initial_state.lateral_velocity, initial_state.longitudinal_acceleration,
    initial_state.lateral_acceleration);

  const auto trajectories = frenet_planner::generateTrajectories(
    place->curve, initial_state,
    init_sampling_parameters(common_data_ptr_, prepare_metric, initial_state, place->curve));
  const auto & trajectory = trajectories.front();  // one set of parameters gives one of them

  if (check_out_of_bound_paths(
        common_data_ptr_, trajectory.poses, own_lane_edge_, common_data_ptr_->direction)) {
    refused_("it would cut across the other side of the lane", trace::unknown, trace::unknown);
    return {};
  }

  TrajectoryGroup candidate{place->start, prepare_metric, trajectory, initial_state};
  limit_to_target_end(common_data_ptr_, candidate);
  return candidate;
}

std::optional<LaneChangePath> get_candidate_path(
  const TrajectoryGroup & trajectory_group, const CommonDataPtr & common_data_ptr,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids)
{
  if (trajectory_group.lane_changing.frenet_points.empty()) {
    return std::nullopt;
  }

  ShiftedPath shifted_path;
  std::vector<int64_t> prev_ids;
  std::vector<int64_t> prev_sorted_ids;
  const auto & lane_changing_candidate = trajectory_group.lane_changing;
  const auto & target_lane_ref_path = trajectory_group.start->line;
  const auto & prepare_segment = trajectory_group.start->prepare;
  const auto & prepare_metric = trajectory_group.prepare_metric;
  const auto & initial_state = trajectory_group.initial_state;
  const auto & target_ref_sums = trajectory_group.start->line_lengths;
  auto zipped_candidates = ranges::views::zip(
    lane_changing_candidate.poses, lane_changing_candidate.frenet_points,
    lane_changing_candidate.longitudinal_velocities, lane_changing_candidate.lateral_velocities,
    lane_changing_candidate.curvatures);

  shifted_path.path.points.reserve(zipped_candidates.size());
  shifted_path.shift_length.reserve(zipped_candidates.size());
  for (const auto & [pose, frenet_point, longitudinal_velocity, lateral_velocity, curvature] :
       zipped_candidates) {
    // Find the reference index. A change may last to the end of the line: there it is the last
    // point.
    const auto & s = frenet_point.s;
    const auto next = std::find_if(
      target_ref_sums.begin(), target_ref_sums.end(),
      [s](const double ref_s) { return ref_s > s; });
    const auto ref_i = std::min<size_t>(
      std::distance(target_ref_sums.begin(), next), target_lane_ref_path.points.size() - 1);

    PathPointWithLaneId point;
    point.point.pose = pose;
    point.point.longitudinal_velocity_mps = static_cast<float>(longitudinal_velocity);
    point.point.lateral_velocity_mps = static_cast<float>(lateral_velocity);
    point.point.heading_rate_rps = static_cast<float>(curvature);
    point.point.pose.position.z = target_lane_ref_path.points[ref_i].point.pose.position.z;
    const auto & current_ids = target_lane_ref_path.points[ref_i].lane_ids;
    point.lane_ids =
      replace_with_sorted_ids(current_ids, sorted_lane_ids, prev_ids, prev_sorted_ids);

    // Add to shifted path
    shifted_path.shift_length.push_back(frenet_point.d);
    shifted_path.path.points.push_back(point);
  }

  if (shifted_path.path.points.empty()) {
    return std::nullopt;
  }

  const auto th_yaw_diff_deg = common_data_ptr->lc_param_ptr->frenet.th_yaw_diff_deg;
  const auto sharpest_turn =
    calc_sharpest_turn(common_data_ptr, initial_state.longitudinal_velocity, prepare_metric.length);
  if (
    const auto kink = find_kink(
      prepare_segment, shifted_path.path, autoware_utils::deg2rad(th_yaw_diff_deg),
      sharpest_turn)) {
    throw std::logic_error(describe(*kink));
  }

  LaneChangeInfo info;
  info.longitudinal_acceleration = {
    prepare_metric.actual_lon_accel, lane_changing_candidate.longitudinal_accelerations.front()};
  info.velocity = {prepare_metric.velocity, initial_state.longitudinal_velocity};
  info.duration = {
    prepare_metric.duration, lane_changing_candidate.sampling_parameter.target_duration};
  info.length = {prepare_metric.length, lane_changing_candidate.lengths.back()};
  info.lane_changing_start = prepare_segment.points.back().point.pose;
  info.lane_changing_end = lane_changing_candidate.poses.back();

  ShiftLine sl;

  sl.start = lane_changing_candidate.poses.front();
  sl.end = lane_changing_candidate.poses.back();
  sl.start_shift_length = 0.0;
  sl.end_shift_length = initial_state.position.d;
  sl.start_idx = 0UL;
  sl.end_idx = shifted_path.shift_length.size() - 1;

  info.shift_line = sl;
  info.speed_limit = ranges::max(lane_changing_candidate.longitudinal_velocities);
  info.lateral_acceleration = lane_changing_candidate.lateral_accelerations.front();

  LaneChangePath candidate_path;
  candidate_path.path = utils::combinePath(prepare_segment, shifted_path.path);
  candidate_path.info = info;
  candidate_path.shifted_path = std::move(shifted_path);
  candidate_path.frenet_path = trajectory_group;
  candidate_path.type = PathType::FrenetPlanner;

  return candidate_path;
}

void append_target_ref_to_candidate(
  LaneChangePath & frenet_candidate, const double th_curvature_smoothing)
{
  const auto & target_lane_ref_path = frenet_candidate.frenet_path.start->line.points;
  const auto & lc_end_pose = frenet_candidate.info.lane_changing_end;
  const auto lc_end_idx =
    motion_utils::findNearestIndex(target_lane_ref_path, lc_end_pose.position);
  auto & candidate_path = frenet_candidate.path.points;
  const auto & points = target_lane_ref_path;
  if (target_lane_ref_path.size() <= lc_end_idx + 2) {
    for (const auto & pt : points | ranges::views::drop(lc_end_idx + 1)) {
      candidate_path.push_back(pt);
    }
    return;
  }
  const auto add_size = target_lane_ref_path.size() - (lc_end_idx + 1);
  candidate_path.reserve(candidate_path.size() + add_size);
  // Leave out points only to smooth the joint. Where the target lane itself curves, into a U-turn
  // for example, every point is needed.
  constexpr double joint_length = 5.0;  // [m]
  bool is_joined = false;
  for (size_t i = lc_end_idx + 1; i + 1 < points.size(); ++i) {
    if (!is_joined) {
      const auto point1 = autoware_utils::get_point(candidate_path.back().point.pose);
      const auto point2 = autoware_utils::get_point(points.at(i));
      const auto point3 = autoware_utils::get_point(points.at(i + 1));
      const auto before = autoware_utils::get_point(points.at(i - 1));
      const auto is_sharp = [&](const auto & from) {
        return std::abs(autoware_utils::calc_curvature(from, point2, point3)) >=
               th_curvature_smoothing;
      };
      const auto distance = autoware_utils::calc_distance2d(lc_end_pose.position, point2);
      if (is_sharp(point1) && !is_sharp(before) && distance < joint_length) continue;
      is_joined = true;
    }
    candidate_path.push_back(points.at(i));
  }
  candidate_path.push_back(target_lane_ref_path.back());
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
