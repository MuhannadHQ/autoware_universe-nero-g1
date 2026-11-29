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
#include "autoware/behavior_path_lane_change_module/utils/nero_geom_fast.hpp"  // NERO_LC_GEOM_FAST (gapperf_1117)
#include "autoware/behavior_path_lane_change_module/utils/nero_wait_fast.hpp"  // NERO_LC_WAIT_FAST (lcwaitcost)

#include "autoware/behavior_path_lane_change_module/structs/data.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/motion_utils/trajectory/path_shift.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_frenet_planner/frenet_planner.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <range/v3/action/insert.hpp>
#include <range/v3/action/remove_if.hpp>
#include <range/v3/algorithm.hpp>
#include <range/v3/numeric/accumulate.hpp>
#include <range/v3/view.hpp>

#include <fmt/format.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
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

// NERO_LC_WAIT_FAST (nero_wait_fast.hpp): within ONE search every candidate with the same lane-changing start asked for the
// same arc coordinates on the target lanes (twice per candidate) and, when the target-lane length caps the end, the same
// target-lane centerline (RouteHandler::getCenterLinePath, a pure function of the map, the lanes and s_start / s_end). Both
// are computed once per (lanes, bit-identical inputs) and shared until the next search starts (nero_wait_fast::new_search).
struct NeroArcEntry
{
  uint64_t gen{0};
  std::vector<int64_t> ids;
  std::array<uint64_t, 3> key{};
  lanelet::ArcCoordinates arc{};
};
struct NeroClEntry
{
  uint64_t gen{0};
  std::vector<int64_t> ids;
  std::array<uint64_t, 2> key{};
  std::shared_ptr<const PathWithLaneId> path;
};
std::vector<int64_t> nero_lane_ids(const lanelet::ConstLanelets & lanes)
{
  std::vector<int64_t> ids;
  ids.reserve(lanes.size());
  for (const auto & l : lanes) ids.push_back(l.id());
  return ids;
}
bool nero_same_ids(const std::vector<int64_t> & ids, const lanelet::ConstLanelets & lanes)
{
  if (ids.size() != lanes.size()) return false;
  for (size_t i = 0; i < ids.size(); ++i) {
    if (ids[i] != lanes[i].id()) return false;
  }
  return true;
}
lanelet::ArcCoordinates nero_arc_on(const lanelet::ConstLanelets & lanes, const Pose & pose)
{
  const int mode = nero_wait_fast::mode();
  if (mode <= 0) return lanelet::utils::getArcCoordinates(lanes, pose);
  auto & st = nero_wait_fast::stats();
  ++st.arc_calls;
  // getArcCoordinates reads the pose's position only
  const double v[3] = {pose.position.x, pose.position.y, pose.position.z};
  std::array<uint64_t, 3> key{};
  std::memcpy(key.data(), v, sizeof(v));
  static thread_local std::vector<NeroArcEntry> memo;
  const uint64_t gen = nero_wait_fast::generation();
  for (const auto & e : memo) {
    if (e.gen == gen && e.key == key && nero_same_ids(e.ids, lanes)) {
      ++st.arc_hits;
      if (mode == 2) {
        const auto ref = lanelet::utils::getArcCoordinates(lanes, pose);
        if (std::memcmp(&ref.length, &e.arc.length, sizeof(double)) != 0 ||
            std::memcmp(&ref.distance, &e.arc.distance, sizeof(double)) != 0) {
          ++st.arc_mismatch;
        }
        nero_wait_fast::maybe_print();
        return ref;
      }
      return e.arc;
    }
  }
  if (!memo.empty() && memo.front().gen != gen) memo.clear();
  NeroArcEntry e;
  e.gen = gen;
  e.ids = nero_lane_ids(lanes);
  e.key = key;
  e.arc = lanelet::utils::getArcCoordinates(lanes, pose);
  memo.push_back(e);
  return e.arc;
}
std::shared_ptr<const PathWithLaneId> nero_centerline(
  const autoware::route_handler::RouteHandler & rh, const lanelet::ConstLanelets & lanes, const double s_start,
  const double s_end)
{
  const int mode = nero_wait_fast::mode();
  auto & st = nero_wait_fast::stats();
  ++st.cl_calls;
  const double v[2] = {s_start, s_end};
  std::array<uint64_t, 2> key{};
  std::memcpy(key.data(), v, sizeof(v));
  static thread_local std::vector<NeroClEntry> memo;
  const uint64_t gen = nero_wait_fast::generation();
  for (const auto & e : memo) {
    if (e.gen == gen && e.key == key && nero_same_ids(e.ids, lanes)) {
      ++st.cl_hits;
      if (mode == 2) {
        auto ref = std::make_shared<const PathWithLaneId>(rh.getCenterLinePath(lanes, s_start, s_end));
        if (!(*ref == *e.path)) ++st.cl_mismatch;
        nero_wait_fast::maybe_print();
        return ref;
      }
      return e.path;
    }
  }
  if (!memo.empty() && memo.front().gen != gen) memo.clear();
  NeroClEntry e;
  e.gen = gen;
  e.ids = nero_lane_ids(lanes);
  e.key = key;
  e.path = std::make_shared<const PathWithLaneId>(rh.getCenterLinePath(lanes, s_start, s_end));
  memo.push_back(e);
  return e.path;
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

  const auto lane_change_start_arc_position = nero_arc_on(target_lanes, lane_changing_start_pose);  // NERO_LC_WAIT_FAST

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

  // NERO_LC_FIX_13566=1: port of upstream #13566: no target-lane reference path (an empty one, as for a too-short lane)
  // when the lane-changing length is <= 0 or longer than the centreline path, and a resampling exception is caught
  // (logged) instead of escaping into the candidate search. Unset = the car.
  static const bool fix_13566 = [] {
    const char * v = std::getenv("NERO_LC_FIX_13566");
    return v != nullptr && std::atoi(v) > 0;
  }();

  constexpr double epsilon = 1e-4;
  if ((fix_13566 && lane_changing_length <= 0.0) || s_end - s_start + epsilon < lane_changing_length) {
    return PathWithLaneId();
  }

  // NERO_LC_WAIT_FAST: the centerline shared by the candidates of this search (no copy); else as the car
  std::shared_ptr<const PathWithLaneId> nero_cl;
  PathWithLaneId nero_cl_local;
  if (nero_wait_fast::mode() > 0) {
    nero_cl = nero_centerline(route_handler, target_lanes, s_start, s_end);
  } else {
    nero_cl_local = route_handler.getCenterLinePath(target_lanes, s_start, s_end);
  }
  const PathWithLaneId & lane_changing_reference_path = nero_cl ? *nero_cl : nero_cl_local;

  if (fix_13566) {
    // the resampling below needs lane_changing_length within the arc length of the centerline path
    if (
      lane_changing_reference_path.points.size() < 2 ||
      autoware::motion_utils::calcArcLength(lane_changing_reference_path.points) + epsilon <
        lane_changing_length) {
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

  return autoware::behavior_path_planner::utils::resamplePathWithSpline(
    lane_changing_reference_path, resample_interval, true, {0.0, lane_changing_length});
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

std::optional<double> exceed_yaw_threshold(
  const PathWithLaneId & prepare_segment, const PathWithLaneId & lane_changing_segment,
  const double yaw_th_rad)
{
  const auto & prepare = prepare_segment.points;
  const auto & lane_changing = lane_changing_segment.points;

  if (prepare.size() <= 1 || lane_changing.size() <= 1) {
    return std::nullopt;
  }

  const auto & p1 = std::prev(prepare.end() - 1)->point.pose;
  const auto & p2 = std::next(lane_changing.begin())->point.pose;
  const auto yaw_diff_rad = std::abs(
    autoware_utils::normalize_radian(tf2::getYaw(p1.orientation) - tf2::getYaw(p2.orientation)));
  if (yaw_diff_rad > yaw_th_rad) {
    return yaw_diff_rad;
  }
  return std::nullopt;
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

std::optional<SamplingParameters> init_sampling_parameters(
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

double calc_limit(const CommonDataPtr & common_data_ptr, const Pose & lc_end_pose)
{
  const auto dist_to_target_end = std::invoke([&]() {
    if (common_data_ptr->lanes_ptr->target_lane_in_goal_section) {
      return autoware::motion_utils::calcSignedArcLength(
        common_data_ptr->target_lanes_path.points, lc_end_pose.position,
        common_data_ptr->route_handler_ptr->getGoalPose().position);
    }
    return autoware::motion_utils::calcSignedArcLength(
      common_data_ptr->target_lanes_path.points, lc_end_pose.position,
      common_data_ptr->target_lanes_path.points.back().point.pose.position);
  });

  // v2 = u2 + 2ad
  // u = sqrt(2ad)
  return std::clamp(
    std::sqrt(
      std::abs(2.0 * common_data_ptr->bpp_param_ptr->min_acc * std::max(dist_to_target_end, 0.0))),
    common_data_ptr->lc_param_ptr->trajectory.min_lane_changing_velocity,
    common_data_ptr->bpp_param_ptr->max_vel);
}

};  // namespace

namespace autoware::behavior_path_planner::utils::lane_change
{
using behavior_path_planner::lane_change::CommonDataPtr;
using behavior_path_planner::lane_change::PathType;

bool get_prepare_segment(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & prev_module_path,
  const double prep_length, PathWithLaneId & prepare_segment)
{
  const auto & current_lanes = common_data_ptr->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr->lanes_ptr->target;
  const auto backward_path_length = common_data_ptr->bpp_param_ptr->backward_path_length;

  if (current_lanes.empty() || target_lanes.empty()) {
    throw std::logic_error("Empty lanes!");
  }

  if (nero_wait_fast::mode() > 0) {
    // NERO_LC_WAIT_FAST: the clipped range copied once (the base copies the whole previous path, then the clipped range
    // again): clipPathLength's own steps on the previous path itself, the same points / header / bounds
    auto & st = nero_wait_fast::stats();
    ++st.seg_calls;
    // ego's segment index on the previous path: the same for every prepare metric of one search (motion_utils copies the whole path
    // per call); shared while a search runs, keyed by the path's storage, size and the ego pose bit for bit
    const auto & ego_pose = common_data_ptr->get_ego_pose();
    size_t seg_idx = 0;
    {
      struct IdxMemo
      {
        uint64_t gen{0};
        const void * data{nullptr};
        size_t n{0};
        std::array<uint64_t, 7> pose{};
        size_t idx{0};
        bool valid{false};
      };
      static thread_local IdxMemo m;
      const double pv[7] = {ego_pose.position.x,    ego_pose.position.y,    ego_pose.position.z,   ego_pose.orientation.x,
                            ego_pose.orientation.y, ego_pose.orientation.z, ego_pose.orientation.w};
      std::array<uint64_t, 7> pk{};
      std::memcpy(pk.data(), pv, sizeof(pv));
      const bool hit = nero_wait_fast::in_search() && m.valid && m.gen == nero_wait_fast::generation() &&
                       m.data == static_cast<const void *>(prev_module_path.points.data()) &&
                       m.n == prev_module_path.points.size() && m.pose == pk;
      ++st.idx_calls;
      if (hit) {
        ++st.idx_hits;
        seg_idx = m.idx;
        if (nero_wait_fast::mode() == 2) {
          const size_t ref = autoware::motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
            prev_module_path.points, ego_pose, 3.0, 1.0);
          if (ref != seg_idx) ++st.idx_mismatch;
          seg_idx = ref;
        }
      } else {
        seg_idx = autoware::motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
          prev_module_path.points, ego_pose, 3.0, 1.0);
        m = {nero_wait_fast::generation(), prev_module_path.points.data(), prev_module_path.points.size(), pk, seg_idx,
             nero_wait_fast::in_search()};
      }
    }
    prepare_segment.header = prev_module_path.header;
    prepare_segment.left_bound = prev_module_path.left_bound;
    prepare_segment.right_bound = prev_module_path.right_bound;
    if (prev_module_path.points.size() < 3) {
      prepare_segment.points = prev_module_path.points;
    } else {
      const auto start_idx = utils::getIdxByArclength(prev_module_path, seg_idx, -backward_path_length);
      const auto end_idx = utils::getIdxByArclength(prev_module_path, seg_idx, prep_length);
      prepare_segment.points.assign(
        prev_module_path.points.begin() + start_idx, prev_module_path.points.begin() + end_idx + 1);
    }
    if (nero_wait_fast::mode() == 2) {
      PathWithLaneId ref = prev_module_path;
      const size_t ref_idx = autoware::motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
        ref.points, common_data_ptr->get_ego_pose(), 3.0, 1.0);
      utils::clipPathLength(ref, ref_idx, prep_length, backward_path_length);
      if (!(ref == prepare_segment)) ++st.seg_mismatch;
      nero_wait_fast::maybe_print();
    }
  } else {
  prepare_segment = prev_module_path;
  const size_t current_seg_idx =
    autoware::motion_utils::findFirstNearestSegmentIndexWithSoftConstraints(
      prepare_segment.points, common_data_ptr->get_ego_pose(), 3.0, 1.0);
  utils::clipPathLength(prepare_segment, current_seg_idx, prep_length, backward_path_length);
  }

  if (prepare_segment.points.empty()) return false;

  const auto & lc_start_pose = prepare_segment.points.back().point.pose;

  // TODO(Quda, Azu): Is it possible to remove these checks if we ensure prepare segment length is
  // larger than distance to target lane start
  if (!is_valid_start_point(common_data_ptr, lc_start_pose)) return false;

  // lane changing start is at the end of prepare segment
  // NERO_LC_WAIT_FAST: utils::getArcLengthToTargetLanelet's three arc coordinates through the search's shared ones (two depend on the
  // lanes only, the third on the lane-changing start that many prepare metrics share); the same formula, compared in check mode
  const auto target_length_from_lane_change_start_pose = std::invoke([&]() {
    if (nero_wait_fast::mode() <= 0) {
      return utils::getArcLengthToTargetLanelet(current_lanes, target_lanes.front(), lc_start_pose);
    }
    const auto & tl = target_lanes.front();
    const auto cl = tl.centerline().basicLineString();
    Pose front_pose;
    front_pose.position.x = cl.front().x();
    front_pose.position.y = cl.front().y();
    front_pose.position.z = cl.front().z();
    Pose back_pose;
    back_pose.position.x = cl.back().x();
    back_pose.position.y = cl.back().y();
    back_pose.position.z = cl.back().z();
    const double arc_pose = nero_arc_on(current_lanes, lc_start_pose).length;
    const double arc_front = nero_arc_on(current_lanes, front_pose).length;
    const double arc_back = nero_arc_on(current_lanes, back_pose).length;
    const double fast = std::max(std::min(arc_front - arc_pose, arc_back - arc_pose), 0.0);
    if (nero_wait_fast::mode() == 2) {
      const double ref = utils::getArcLengthToTargetLanelet(current_lanes, target_lanes.front(), lc_start_pose);
      auto & st = nero_wait_fast::stats();
      ++st.tl_calls;
      if (std::memcmp(&ref, &fast, sizeof(double)) != 0) ++st.tl_mismatch;
      return ref;
    }
    return fast;
  });

  // Check if the lane changing start point is not on the lanes next to target lanes,
  if (target_length_from_lane_change_start_pose > std::numeric_limits<double>::epsilon()) {
    throw std::logic_error("lane change start is behind target lanelet!");
  }

  const auto curvatures = calc_curvatures(prepare_segment.points, common_data_ptr->get_ego_pose());

  // curvatures may be empty if ego is near the terminal start of the path.
  if (curvatures.empty()) {
    return true;
  }

  const auto average_curvature = calc_average_curvature(curvatures);

  RCLCPP_DEBUG(get_logger(), "average curvature: %.3f", average_curvature);
  return average_curvature <= common_data_ptr->lc_param_ptr->trajectory.th_prepare_curvature;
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
    const auto dist_to_lc_start = nero_arc_on(target_lanes, lc_start_pose).length;  // NERO_LC_WAIT_FAST
    const auto dist_to_lc_end = dist_to_lc_start + lc_metric.length;
    return route_handler.get_pose_from_2d_arc_length(target_lanes, dist_to_lc_end);
  });

  const auto shift_line = get_lane_changing_shift_line(
    lc_start_pose, lc_end_pose, target_lane_reference_path, shift_length);

  LaneChangeInfo lane_change_info{prep_metric, lc_metric, lc_start_pose, lc_end_pose, shift_line};

  if (
    lane_change_info.length.sum() + common_data_ptr->transient_data.next_dist_buffer.min >
    common_data_ptr->transient_data.dist_to_terminal_end) {
    throw std::logic_error("invalid candidate path length!");
  }

  return utils::lane_change::construct_candidate_path(
    lane_change_info, prep_segment, target_lane_reference_path, sorted_lane_ids);
}

LaneChangePath construct_candidate_path(
  const LaneChangeInfo & lane_change_info, const PathWithLaneId & prepare_segment,
  const PathWithLaneId & target_lane_reference_path,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids)
{
  const auto & shift_line = lane_change_info.shift_line;
  const auto terminal_lane_changing_velocity = lane_change_info.terminal_lane_changing_velocity;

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

  std::vector<int64_t> prev_ids;
  std::vector<int64_t> prev_sorted_ids;
  for (size_t i = 0; i < shifted_path.path.points.size(); ++i) {
    auto & point = shifted_path.path.points.at(i);
    if (i < *lc_end_idx_opt) {
      const auto & current_ids = point.lane_ids;
      point.lane_ids =
        replace_with_sorted_ids(current_ids, sorted_lane_ids, prev_ids, prev_sorted_ids);
      point.point.longitudinal_velocity_mps = std::min(
        point.point.longitudinal_velocity_mps, static_cast<float>(terminal_lane_changing_velocity));
      continue;
    }
    // NERO_LC_GEOM_FAST (gapperf_1117, nero_geom_fast.hpp (b)): the position overload = the same index without the
    // never-rejecting yaw test per new minimum
    const int nero_gf = nero_geom_fast::mode();
    std::optional<size_t> nearest_idx;
    if (nero_gf == 0) {
      nearest_idx =
        autoware::motion_utils::findNearestIndex(target_lane_reference_path.points, point.point.pose);
    } else {
      nero_geom_fast::stats().nearest_calls++;
      nearest_idx =
        autoware::motion_utils::findNearestIndex(target_lane_reference_path.points, point.point.pose.position);
      if (nero_gf == 2) {
        const auto ref =
          autoware::motion_utils::findNearestIndex(target_lane_reference_path.points, point.point.pose);
        if (ref != nearest_idx) nero_geom_fast::stats().nearest_mismatch++;
        nearest_idx = ref;
      }
    }
    point.lane_ids = target_lane_reference_path.points.at(*nearest_idx).lane_ids;
  }

  constexpr auto yaw_diff_th = autoware_utils::deg2rad(5.0);
  if (
    const auto yaw_diff_opt =
      exceed_yaw_threshold(prepare_segment, shifted_path.path, yaw_diff_th)) {
    std::stringstream err_msg;
    err_msg << "Excessive yaw difference " << yaw_diff_opt.value() << " which exceeds the "
            << yaw_diff_th << " radian threshold.";
    throw std::logic_error(err_msg.str());
  }

  LaneChangePath candidate_path;
  candidate_path.path = utils::combinePath(prepare_segment, shifted_path.path);
  if (nero_wait_fast::mode() > 0) {
    candidate_path.shifted_path = std::move(shifted_path);  // NERO_LC_WAIT_FAST: not used after this line
  } else {
    candidate_path.shifted_path = shifted_path;
  }
  candidate_path.info = lane_change_info;
  candidate_path.type = PathType::ConstantJerk;

  return candidate_path;
}

namespace
{
// NERO_LC_FRENET_REF_MEMO (bppstall job 2026-11-03, QUEUE TRJ2: 11-02 13:27:50-59 the robot stood at the 153664 lane-change
// hold while cars passed and behavior_path_planner's cycle grew to 0.48-0.50 s -> trajectory-rate WARN -> emergency stops).
// In generate_frenet_candidates every prepare metric (57 at a wait near the lane end) built its own target-lane reference
// path (getCenterLinePath + resamplePathWithSpline) and Spline2D (an iterative linear solve). Both depend only on the
// lane-changing start pose and the length cap; the prepare segment ends on a PATH POINT (clipPathLength), so many metrics
// share the same start pose. Profiled at F (planning sim, no load): 22-25 % of behavior_path_planner's CPU. Metrics with
// bit-identical (start pose, length cap) now share ONE reference path + spline within the same call (nothing is kept
// across cycles: the same numbers by construction). 0 / unset = the car; 1 = share; 2 = check (re-compute every reuse,
// compare bit for bit, count, print).
int nero_frenet_ref_memo_mode()
{
  static const int m = [] {
    const char * v = std::getenv("NERO_LC_FRENET_REF_MEMO");
    const int r = v ? std::atoi(v) : 0;
    if (r > 0) {
      std::fprintf(stderr, "[NERO_LC_FRENET_REF_MEMO] %d (1: share the target reference per start pose, 2: check)\n", r);
    }
    return r;
  }();
  return m;
}

struct NeroFrenetRef
{
  std::array<uint64_t, 8> key{};
  PathWithLaneId path;
  std::vector<double> sums;
  std::optional<Spline2D> spline;
};

std::array<uint64_t, 8> nero_frenet_ref_key(const Pose & p, const double len)
{
  const double v[8] = {p.position.x,    p.position.y,    p.position.z,    p.orientation.x,
                       p.orientation.y, p.orientation.z, p.orientation.w, len};
  std::array<uint64_t, 8> k{};
  std::memcpy(k.data(), v, sizeof(v));
  return k;
}

bool nero_same_ref(const NeroFrenetRef & a, const NeroFrenetRef & b)
{
  if (a.path.points.size() != b.path.points.size() || a.sums.size() != b.sums.size()) return false;
  if (std::memcmp(a.sums.data(), b.sums.data(), a.sums.size() * sizeof(double)) != 0) return false;
  for (size_t i = 0; i < a.path.points.size(); ++i) {
    const auto & x = a.path.points[i];
    const auto & y = b.path.points[i];
    if (x.lane_ids != y.lane_ids) return false;
    const double u[8] = {x.point.pose.position.x,    x.point.pose.position.y,    x.point.pose.position.z,
                         x.point.pose.orientation.x, x.point.pose.orientation.y, x.point.pose.orientation.z,
                         x.point.pose.orientation.w, x.point.longitudinal_velocity_mps};
    const double w[8] = {y.point.pose.position.x,    y.point.pose.position.y,    y.point.pose.position.z,
                         y.point.pose.orientation.x, y.point.pose.orientation.y, y.point.pose.orientation.z,
                         y.point.pose.orientation.w, y.point.longitudinal_velocity_mps};
    if (std::memcmp(u, w, sizeof(u)) != 0) return false;
  }
  return true;
}
}  // namespace

std::vector<lane_change::TrajectoryGroup> generate_frenet_candidates(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & prev_module_path,
  const std::vector<LaneChangePhaseMetrics> & prep_metrics)
{
  std::vector<lane_change::TrajectoryGroup> trajectory_groups;
  autoware_utils::StopWatch<std::chrono::microseconds> sw;

  const auto & transient_data = common_data_ptr->transient_data;
  const auto & current_lanes = common_data_ptr->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr->lanes_ptr->target;
  const auto direction = common_data_ptr->direction;
  const auto current_lane_boundary = get_linestring_bound(current_lanes, direction);
  // NERO_LC_DEBUG=1 (log only, routelc job): why the frenet search gives no candidate (once a second)
  struct NeroFrenetCount
  {
    size_t prep_fail{0}, ref_empty{0}, no_sampling{0}, generated{0}, duplicate{0}, out_of_bound{0};
  } nero_count;

  // NERO_LC_FRENET_REF_MEMO: the target references of this call, by (start pose, length cap)
  const int nero_ref_memo = nero_frenet_ref_memo_mode();
  std::vector<std::shared_ptr<NeroFrenetRef>> nero_refs;
  size_t nero_ref_hits = 0;
  size_t nero_ref_mismatch = 0;

  for (const auto & metric : prep_metrics) {
    PathWithLaneId prepare_segment;
    try {
      if (!utils::lane_change::get_prepare_segment(
            common_data_ptr, prev_module_path, metric.length, prepare_segment)) {
        RCLCPP_DEBUG(get_logger(), "Reject: failed to get valid prepare segment!");
        ++nero_count.prep_fail;
        continue;
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "%s", e.what());
      break;
    }
    const auto lc_start_pose = prepare_segment.points.back().point.pose;

    const auto dist_to_end_from_lc_start =
      calculation::calc_dist_from_pose_to_terminal_end(
        common_data_ptr, target_lanes, lc_start_pose) -
      common_data_ptr->lc_param_ptr->lane_change_finish_judge_buffer;
    const auto max_lc_len = transient_data.lane_changing_length.max;
    auto max_lane_changing_length = std::min(dist_to_end_from_lc_start, max_lc_len);
    // NERO_LC_FRENET_ROOM=1 (routelc job 2026-10-26): lane_changing_length.max is an upper bound (a 3 s prepare at the
    // highest acceleration + the change), and the target reference below is rejected when the target lane gives less
    // room than that before the next change's buffer. Near the terminal with two changes due (93643 -> 41986 -> 93649)
    // that rejected every candidate from the waiting stop (57 of 57 metrics "no target reference", sim 1026-215257)
    // although the change itself needs ~9-14 m: the robot could never start from its stand. Cap the length at that
    // room; below the minimum change length there is no candidate (as the gate says). Unset = upstream (same in main).
    static const bool nero_frenet_room = [] {
      const char * v = std::getenv("NERO_LC_FRENET_ROOM");
      return v != nullptr && std::atoi(v) > 0;
    }();
    if (nero_frenet_room) {
      const double s_lc_start = lanelet::utils::getArcCoordinates(target_lanes, lc_start_pose).length;
      const double s_limit =
        (common_data_ptr->lanes_ptr->target_lane_in_goal_section
           ? lanelet::utils::getArcCoordinates(target_lanes, common_data_ptr->route_handler_ptr->getGoalPose()).length
           : transient_data.target_lane_length) -
        transient_data.next_dist_buffer.min;
      const double room = s_limit - s_lc_start;
      if (room < transient_data.lane_changing_length.min) {
        ++nero_count.ref_empty;
        continue;
      }
      max_lane_changing_length = std::min(max_lane_changing_length, room);
    }

    constexpr auto resample_interval = 0.5;
    const auto nero_compute_ref = [&]() {
      auto r = std::make_shared<NeroFrenetRef>();
      r->path = get_reference_path_from_target_lane(
        common_data_ptr, lc_start_pose, max_lane_changing_length, resample_interval);
      if (r->path.points.empty()) {
        return r;
      }
      r->sums.push_back(0.0);
      r->sums.reserve(r->path.points.size() - 1);
      double ref_s = 0.0;
      for (auto it = r->path.points.begin(); std::next(it) != r->path.points.end(); ++it) {
        ref_s += autoware_utils::calc_distance2d(*it, *std::next(it));
        r->sums.push_back(ref_s);
      }
      r->spline.emplace(init_reference_spline(r->path.points));
      return r;
    };
    std::shared_ptr<const NeroFrenetRef> nero_ref;
    if (nero_ref_memo > 0) {  // NERO_LC_FRENET_REF_MEMO
      const auto key = nero_frenet_ref_key(lc_start_pose, max_lane_changing_length);
      for (const auto & e : nero_refs) {
        if (e->key == key) {
          nero_ref = e;
          break;
        }
      }
      if (!nero_ref) {
        auto r = nero_compute_ref();
        r->key = key;
        nero_refs.push_back(r);
        nero_ref = r;
      } else {
        ++nero_ref_hits;
        if (nero_ref_memo == 2 && !nero_same_ref(*nero_compute_ref(), *nero_ref)) {
          ++nero_ref_mismatch;
        }
      }
    } else {
      nero_ref = nero_compute_ref();
    }
    const auto & target_lane_reference_path = nero_ref->path;
    if (target_lane_reference_path.points.empty()) {
      ++nero_count.ref_empty;
      continue;
    }

    const auto & target_ref_path_sums = nero_ref->sums;

    const auto & reference_spline = *nero_ref->spline;

    const auto initial_state = init_frenet_state(
      reference_spline.frenet({lc_start_pose.position.x, lc_start_pose.position.y}), metric);

    RCLCPP_DEBUG(
      get_logger(), "Initial state [s=%2.2f, d=%2.2f, s'=%2.2f, d'=%2.2f, s''=%2.2f, d''=%2.2f]",
      initial_state.position.s, initial_state.position.d, initial_state.longitudinal_velocity,
      initial_state.lateral_velocity, initial_state.longitudinal_acceleration,
      initial_state.lateral_acceleration);

    const auto sampling_parameters_opt =
      init_sampling_parameters(common_data_ptr, metric, initial_state, reference_spline);

    if (!sampling_parameters_opt) {
      ++nero_count.no_sampling;
      continue;
    }

    auto frenet_trajectories = frenet_planner::generateTrajectories(
      reference_spline, initial_state, *sampling_parameters_opt);
    nero_count.generated += frenet_trajectories.size();

    trajectory_groups.reserve(trajectory_groups.size() + frenet_trajectories.size());
    std::shared_ptr<const PathWithLaneId> nero_prep_shared;  // NERO_LC_WAIT_FAST: this metric's prepare segment, shared
    for (const auto & traj : frenet_trajectories) {
      if (!trajectory_groups.empty()) {
        const auto diff = std::abs(
          traj.frenet_points.back().s -
          trajectory_groups.back().lane_changing.frenet_points.back().s);
        if (diff < common_data_ptr->lc_param_ptr->trajectory.th_lane_changing_length_diff) {
          ++nero_count.duplicate;
          continue;
        }
      }

      const auto out_of_bound =
        check_out_of_bound_paths(common_data_ptr, traj.poses, current_lane_boundary, direction);

      if (out_of_bound) {
        ++nero_count.out_of_bound;
        continue;
      }

      if (nero_wait_fast::mode() > 0) {
        // NERO_LC_WAIT_FAST: the groups of this metric share one prepare segment and the reference (no copy per group)
        if (!nero_prep_shared) nero_prep_shared = std::make_shared<const PathWithLaneId>(prepare_segment);
        TrajectoryGroup g;
        g.prepare_metric = metric;
        g.lane_changing = traj;
        g.initial_state = initial_state;
        g.max_lane_changing_length = max_lane_changing_length;
        g.nero_prepare_shared = nero_prep_shared;
        g.nero_ref_shared = std::shared_ptr<const PathWithLaneId>(nero_ref, &nero_ref->path);
        g.nero_ref_dist_shared = std::shared_ptr<const std::vector<double>>(nero_ref, &nero_ref->sums);
        trajectory_groups.push_back(std::move(g));
      } else {
      trajectory_groups.emplace_back(
        prepare_segment, target_lane_reference_path, target_ref_path_sums, metric, traj,
        initial_state, max_lane_changing_length);
      }
    }
  }

  const auto limit_vel = [&](TrajectoryGroup & group) {
    const auto max_vel = calc_limit(common_data_ptr, group.lane_changing.poses.back());
    for (auto & vel : group.lane_changing.longitudinal_velocities) {
      vel = std::clamp(vel, 0.0, max_vel);
    }
  };

  ranges::for_each(trajectory_groups, limit_vel);

  if (nero_ref_memo == 2) {  // NERO_LC_FRENET_REF_MEMO check mode: totals (stderr; also at exit)
    struct Totals
    {
      size_t calls{0}, hits{0}, refs{0}, bad{0};
      ~Totals()
      {
        if (calls > 0) {
          std::fprintf(
            stderr,
            "[NERO_LC_FRENET_REF_MEMO] check total: %zu searches, %zu references built, %zu reused, %zu mismatches\n",
            calls, refs, hits, bad);
        }
      }
    };
    static Totals t;
    ++t.calls;
    t.hits += nero_ref_hits;
    t.refs += nero_refs.size();
    t.bad += nero_ref_mismatch;
    if (nero_ref_mismatch > 0 || t.calls % 50 == 0) {
      std::fprintf(
        stderr, "[NERO_LC_FRENET_REF_MEMO] check: %zu searches, %zu references built, %zu reused, %zu mismatches\n",
        t.calls, t.refs, t.hits, t.bad);
    }
  }

  static const bool nero_debug = std::getenv("NERO_LC_DEBUG") != nullptr;
  static double nero_last = 0.0;
  const double nero_now = rclcpp::Clock(RCL_STEADY_TIME).now().seconds();
  if (nero_debug && nero_now - nero_last > 1.0) {
    nero_last = nero_now;
    RCLCPP_INFO(
      get_logger(),
      "[NERO_LC] frenet %zu metrics -> %zu groups: prepare segment failed %zu, no target reference %zu, no sampling "
      "%zu, generated %zu, same length %zu, out of bound %zu",
      prep_metrics.size(), trajectory_groups.size(), nero_count.prep_fail, nero_count.ref_empty,
      nero_count.no_sampling, nero_count.generated, nero_count.duplicate, nero_count.out_of_bound);
  }

  ranges::sort(trajectory_groups, [&](const auto & p1, const auto & p2) {
    return calc_average_curvature(p1.lane_changing.curvatures) <
           calc_average_curvature(p2.lane_changing.curvatures);
  });

  return trajectory_groups;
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
  const auto & target_lane_ref_path = trajectory_group.nero_ref();  // NERO_LC_WAIT_FAST: shared or own (the same values)
  const auto & prepare_segment = trajectory_group.nero_prepare();
  const auto & prepare_metric = trajectory_group.prepare_metric;
  const auto & initial_state = trajectory_group.initial_state;
  const auto & target_ref_sums = trajectory_group.nero_ref_dist();
  auto zipped_candidates = ranges::views::zip(
    lane_changing_candidate.poses, lane_changing_candidate.frenet_points,
    lane_changing_candidate.longitudinal_velocities, lane_changing_candidate.lateral_velocities,
    lane_changing_candidate.curvatures);

  shifted_path.path.points.reserve(zipped_candidates.size());
  shifted_path.shift_length.reserve(zipped_candidates.size());
  for (const auto & [pose, frenet_point, longitudinal_velocity, lateral_velocity, curvature] :
       zipped_candidates) {
    // Find the reference index
    const auto & s = frenet_point.s;
    auto ref_i_itr = std::find_if(
      target_ref_sums.begin(), target_ref_sums.end(),
      [s](const double ref_s) { return ref_s > s; });
    auto ref_i = std::distance(target_ref_sums.begin(), ref_i_itr);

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

  for (auto & point : shifted_path.path.points) {
    point.point.longitudinal_velocity_mps = std::min(
      point.point.longitudinal_velocity_mps,
      static_cast<float>(shifted_path.path.points.back().point.longitudinal_velocity_mps));
  }

  const auto th_yaw_diff_deg = common_data_ptr->lc_param_ptr->frenet.th_yaw_diff_deg;
  if (
    const auto yaw_diff_opt = exceed_yaw_threshold(
      prepare_segment, shifted_path.path, autoware_utils::deg2rad(th_yaw_diff_deg))) {
    const auto yaw_diff_deg = autoware_utils::rad2deg(yaw_diff_opt.value());
    const auto err_msg = fmt::format(
      "Excessive yaw difference {yaw_diff:2.2f}[deg]. The threshold is {th_yaw_diff:2.2f}[deg].",
      fmt::arg("yaw_diff", yaw_diff_deg), fmt::arg("th_yaw_diff", th_yaw_diff_deg));
    throw std::logic_error(err_msg);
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
  info.terminal_lane_changing_velocity = lane_changing_candidate.longitudinal_velocities.back();
  info.lateral_acceleration = lane_changing_candidate.lateral_accelerations.front();

  LaneChangePath candidate_path;
  candidate_path.path = utils::combinePath(prepare_segment, shifted_path.path);
  candidate_path.info = info;
  if (nero_wait_fast::mode() > 0) {
    // NERO_LC_WAIT_FAST: the shifted path moved in; the group copied WITHOUT its target-lane reference path (hundreds of points):
    // the safety check never reads it (convert_to_predicted_path reads prepare, prepare_metric, lane_changing); the search fills
    // it in (nero_fill_frenet_ref) for a candidate it keeps (the accepted one, the first one listed) before anything else sees it
    candidate_path.shifted_path = std::move(shifted_path);
    auto & fp = candidate_path.frenet_path;
    if (trajectory_group.nero_prepare_shared) {
      fp.nero_prepare_shared = trajectory_group.nero_prepare_shared;
    } else {
      fp.prepare = trajectory_group.prepare;
    }
    fp.prepare_metric = trajectory_group.prepare_metric;
    fp.lane_changing = trajectory_group.lane_changing;
    fp.initial_state = trajectory_group.initial_state;
    fp.max_lane_changing_length = trajectory_group.max_lane_changing_length;
  } else {
    candidate_path.shifted_path = shifted_path;
    candidate_path.frenet_path = trajectory_group;
  }
  candidate_path.type = PathType::FrenetPlanner;

  return candidate_path;
}

void nero_fill_frenet_ref(LaneChangePath & candidate_path, const TrajectoryGroup & trajectory_group)
{
  if (nero_wait_fast::mode() <= 0) return;  // NERO_LC_WAIT_FAST: the base copied the whole group already
  candidate_path.frenet_path.target_lane_ref_path = trajectory_group.nero_ref();
  candidate_path.frenet_path.target_lane_ref_path_dist = trajectory_group.nero_ref_dist();
}

void append_target_ref_to_candidate(
  LaneChangePath & frenet_candidate, const double th_curvature_smoothing)
{
  const auto & target_lane_ref_path = frenet_candidate.frenet_path.target_lane_ref_path.points;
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
  // NERO (NERO_LC_FRENET_JOIN_FIX=<m>): upstream drops EVERY target-lane point whose curvature, seen from the
  // candidate's last point, is >= th_curvature_smoothing — meant to smooth the joint after the lane changing
  // end, but where the target lane itself curves (here: it runs into a U-turn, radius ~3 m) the whole curve is
  // dropped and the lane's last point (the far side of the U-turn) is appended: a 180 deg jump that trips
  // planning_validator (relative angle / curvature) -> MRM. Fixed: skip points only to smooth the joint (the
  // reference path itself straight there, within <m> of the lane changing end); once one point is appended,
  // every following one is.
  static const double nero_join_fix = [] {
    const char * v = std::getenv("NERO_LC_FRENET_JOIN_FIX");
    return v != nullptr ? std::atof(v) : -1.0;
  }();
  if (nero_join_fix > 0.0) {
    bool joined = false;
    for (size_t i = lc_end_idx + 1; i + 1 < points.size(); ++i) {
      const auto & p2 = points.at(i);
      if (!joined) {
        const auto point1 = autoware_utils::get_point(candidate_path.back().point.pose);
        const auto point2 = autoware_utils::get_point(p2);
        const auto point3 = autoware_utils::get_point(points.at(i + 1));
        const auto joint_curv = std::abs(autoware_utils::calc_curvature(point1, point2, point3));
        const auto ref_curv = std::abs(autoware_utils::calc_curvature(
          autoware_utils::get_point(points.at(i - 1)), point2, point3));
        const auto dist = autoware_utils::calc_distance2d(lc_end_pose.position, point2);
        if (joint_curv >= th_curvature_smoothing && ref_curv < th_curvature_smoothing && dist < nero_join_fix) {
          continue;
        }
        joined = true;
      }
      candidate_path.push_back(p2);
    }
    candidate_path.push_back(target_lane_ref_path.back());
    return;
  }
  for (const auto & [p2, p3] : ranges::views::zip(
         points | ranges::views::drop(lc_end_idx + 1),
         points | ranges::views::drop(lc_end_idx + 2))) {
    const auto point1 = autoware_utils::get_point(candidate_path.back().point.pose);
    const auto point2 = autoware_utils::get_point(p2);
    const auto point3 = autoware_utils::get_point(p3);
    const auto curvature = std::abs(autoware_utils::calc_curvature(point1, point2, point3));
    if (curvature < th_curvature_smoothing) {
      candidate_path.push_back(p2);
    }
  }
  candidate_path.push_back(target_lane_ref_path.back());
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
