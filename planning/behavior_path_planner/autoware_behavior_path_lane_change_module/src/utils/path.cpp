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
#include "autoware/behavior_path_lane_change_module/utils/nero_tail_lazy.hpp"  // NERO_LC_TAIL_LAZY (lcjitter)
#include "autoware/behavior_path_lane_change_module/utils/nero_arc_nocopy.hpp"  // NERO_LC_ARC_NOCOPY (lcwaitcost3)

#include "autoware/behavior_path_lane_change_module/structs/data.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/motion_utils/resample/resample.hpp>  // NERO_LC_TAIL_LAZY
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
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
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

// NERO_LC_WAIT_FAST (nero_wait_fast.hpp): within ONE search every candidate with the same lane-changing start asked for the
// same arc coordinates on the target lanes (twice per candidate) and, when the target-lane length caps the end, the same
// target-lane centerline (RouteHandler::getCenterLinePath, a pure function of the map, the lanes and s_start / s_end). Both
// are computed once per (lanes, bit-identical inputs) and shared until the next search starts (nero_wait_fast::new_search).
struct NeroArcEntry
{
  uint64_t gen{0};
  std::vector<int64_t> ids;
  std::array<uint64_t, 7> key{};  // lcjitter: position AND orientation (lanelet2's getClosestLanelet breaks distance ties by yaw)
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
  // lcjitter 2026-11-28: keyed on the whole pose: getArcCoordinates -> getClosestLanelet breaks a distance tie between lanelets by the
  // pose's yaw (lcwaitcost keyed the position only and built the target lanelet's front / back poses without their yaw: c01_uturnq check
  // 1128-015914 "arc to target lanelet 6696 mismatch 8")
  const double v[7] = {pose.position.x,    pose.position.y,    pose.position.z,   pose.orientation.x,
                       pose.orientation.y, pose.orientation.z, pose.orientation.w};
  std::array<uint64_t, 7> key{};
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
// NERO_LC_TL_POSE_MEMO (lcwaitcost3, 2026-11-28): the target lanelet's front / back poses of the shared
// getArcLengthToTargetLanelet below (NERO_LC_WAIT_FAST) depend on that lanelet only, but were built for every prepare metric:
// a copy of its centerline and two lanelet::utils::getLaneletAngle scans of it each (research r2, ls_lc dense: 1.3-3.1 ms of a
// creeping frenet cycle with 57 metrics). Built once per search (key: the search generation, the lanelet's data object and id);
// the same function on the same inputs. 0 / unset = built per call as before; 2 = check (rebuilt on every hit, compared bit for
// bit, the rebuilt poses used).
int nero_tl_pose_memo_mode()
{
  static const int m = [] {
    const char * v = std::getenv("NERO_LC_TL_POSE_MEMO");
    int r = (v != nullptr && *v != '\0') ? std::atoi(v) : 0;
    if (r < 0 || r > 2) r = 0;
    if (r > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"), "[NERO_LC_TL_POSE_MEMO] %d: the target lanelet's front / back poses once per search%s",
        r, r == 2 ? " (check mode)" : "");
    }
    return r;
  }();
  return m;
}
struct NeroTlPoseStats
{
  uint64_t calls{0}, hits{0}, checked{0}, mismatch{0};
  std::chrono::steady_clock::time_point last{std::chrono::steady_clock::now()};
  ~NeroTlPoseStats()
  {
    if (calls > 0) {
      std::fprintf(
        stderr, "[NERO_LC_TL_POSE_MEMO] total: calls %lu, reused %lu | check: %lu MISMATCH %lu\n", static_cast<unsigned long>(calls),
        static_cast<unsigned long>(hits), static_cast<unsigned long>(checked), static_cast<unsigned long>(mismatch));
    }
  }
};
NeroTlPoseStats & nero_tl_pose_stats()
{
  static NeroTlPoseStats s;
  return s;
}
void nero_tl_poses(const lanelet::ConstLanelet & tl, Pose & front_pose, Pose & back_pose)
{
  const auto build = [&tl](Pose & f, Pose & b) {
    const auto cl = tl.centerline().basicLineString();
    // lcjitter 2026-11-28: the same poses as the base (with the lane's yaw at that point: getClosestLanelet breaks ties by it)
    f = autoware::behavior_path_planner::utils::to_geom_msg_pose(cl.front(), tl);
    b = autoware::behavior_path_planner::utils::to_geom_msg_pose(cl.back(), tl);
  };
  const int m = nero_tl_pose_memo_mode();
  if (m <= 0) {
    build(front_pose, back_pose);
    return;
  }
  struct Entry
  {
    bool valid{false};
    uint64_t gen{0};
    const void * data{nullptr};
    int64_t id{0};
    Pose f, b;
  };
  static thread_local Entry c;
  auto & st = nero_tl_pose_stats();
  ++st.calls;
  const uint64_t gen = nero_wait_fast::generation();
  const void * data = tl.constData().get();
  if (c.valid && c.gen == gen && c.data == data && c.id == tl.id()) {
    ++st.hits;
    if (m == 2) {
      build(front_pose, back_pose);
      ++st.checked;
      const auto same = [](const Pose & x, const Pose & y) {
        const double u[7] = {x.position.x,    x.position.y,    x.position.z,   x.orientation.x,
                             x.orientation.y, x.orientation.z, x.orientation.w};
        const double w[7] = {y.position.x,    y.position.y,    y.position.z,   y.orientation.x,
                             y.orientation.y, y.orientation.z, y.orientation.w};
        return std::memcmp(u, w, sizeof(u)) == 0;
      };
      if (!same(front_pose, c.f) || !same(back_pose, c.b)) {
        ++st.mismatch;
        RCLCPP_WARN(rclcpp::get_logger("lane_change"), "[NERO_LC_TL_POSE_MEMO] MISMATCH lanelet %ld", static_cast<long>(tl.id()));
      }
    } else {
      front_pose = c.f;
      back_pose = c.b;
    }
  } else {
    build(front_pose, back_pose);
    c.valid = true;
    c.gen = gen;
    c.data = data;
    c.id = tl.id();
    c.f = front_pose;
    c.b = back_pose;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now - st.last >= std::chrono::seconds(10)) {
    st.last = now;
    RCLCPP_INFO(
      rclcpp::get_logger("lane_change"), "[NERO_LC_TL_POSE_MEMO] calls %lu, reused %lu | check: %lu MISMATCHES %lu",
      static_cast<unsigned long>(st.calls), static_cast<unsigned long>(st.hits), static_cast<unsigned long>(st.checked),
      static_cast<unsigned long>(st.mismatch));
  }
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

// the end calc_limit measures to: the goal (target lane in the goal section) or the target lanes' path end
geometry_msgs::msg::Point calc_limit_end(const CommonDataPtr & common_data_ptr)
{
  if (common_data_ptr->lanes_ptr->target_lane_in_goal_section) {
    return common_data_ptr->route_handler_ptr->getGoalPose().position;
  }
  return common_data_ptr->target_lanes_path.points.back().point.pose.position;
}

double calc_limit_from_dist(const CommonDataPtr & common_data_ptr, const double dist_to_target_end);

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
  return calc_limit_from_dist(common_data_ptr, dist_to_target_end);
}

double calc_limit_from_dist(const CommonDataPtr & common_data_ptr, const double dist_to_target_end)
{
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
    Pose front_pose;
    Pose back_pose;
    nero_tl_poses(tl, front_pose, back_pose);  // NERO_LC_TL_POSE_MEMO: once per search (0 = built here as before)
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

// ---------------------------------------------------------------------------------------------------------------------
// NERO_LC_TAIL_LAZY (utils/nero_tail_lazy.hpp; every reader, bound and proof: /work/ahmed/lcjitter/research/fable/TAIL.md)
//
// The base candidate = prepare segment + PathShifter(resamplePathWithSpline(centerline, interval, keep input points,
// section [0, lane-changing length])). Past the lane-changing length the resampled reference holds exactly the
// centerline's own points ("knots": the input points the 0.2 m rule keeps), each evaluated on its own (Akima / linear /
// zero-order hold are computed per query), the PathShifter leaves them unshifted, and the lane-id pass gives each its own
// ids back. So the points of a candidate past its lane-changing end do not depend on the candidate: they are
// motion_utils::resamplePath(centerline, knots) from some knot on (the "canon" of the centerline, below).
// A candidate is built from a centerline cut 3 points past its last knot (Akima's value in a segment reads 3 knots on
// each side) with the same functions (motion_utils::resamplePath, PathShifter, combinePath); its points before the last
// are the base's. Whatever cannot be guaranteed cheaply sends the candidate to the base builder.
namespace nero_tail_lazy
{
struct PosKey
{
  uint64_t x{0}, y{0};
  uint32_t idx{0};
};
struct Canon
{
  // identity: the target lanes, the centerline's arc range, the centerline's content
  std::vector<int64_t> ids;
  std::array<uint64_t, 2> key{};
  std::shared_ptr<const PathWithLaneId> cl;
  uint64_t gen{0};               // the search that last confirmed the content
  const void * cl_ptr{nullptr};  // that search's centerline object
  bool regular{false};           // false: candidates on this centerline are built the base way (why)
  const char * why{""};
  double cl_len{0.0};          // calcArcLength of the centerline
  std::vector<double> s_vec;   // arc length of every centerline point
  std::vector<double> s_in;    // the knots: the arc lengths resamplePathWithSpline keeps of the input points
  std::vector<size_t> in_idx;  // their centerline indices
  PathWithLaneId canon;        // motion_utils::resamplePath(centerline, knots): one point per knot, with the orientations
                               // PathShifter::generate leaves (insertOrientation)
  bool same_stage{true};       // those are the resampled orientations, bit for bit
  std::vector<double> bx0, bx1, by0, by1;  // the box of the knots' positions from each knot to the last
  std::vector<PosKey> pos;                 // the knots' positions, sorted (exact lookups)
  PathWithLaneId trunc;                    // the centerline's first points (grown on demand)
  // footprint-vs-target-bound: is a knot at or after j beyond the bound
  bool bound_valid{false};
  int bound_gf{0};
  int bound_dir{0};
  uint64_t bound_gen{0};
  std::shared_ptr<const nero_geom_fast::Bound> bound_obj;
  double bound_veh[3]{0.0, 0.0, 0.0};
  std::vector<char> bound_any_from;
};
}  // namespace nero_tail_lazy

namespace
{
constexpr size_t kTailGuard = 2;      // the cut candidate's last points that nearest searches must not reach
// NERO_LC_TAIL_BOUND (lcwaitcost3, 2026-11-28; see nero_lazy_exceeds_bound)
int nero_tail_bound_mode()
{
  static const int m = [] {
    const char * v = std::getenv("NERO_LC_TAIL_BOUND");
    int r = (v != nullptr && *v != '\0') ? std::atoi(v) : 0;
    if (r < 0 || r > 2) r = 0;
    if (r > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_TAIL_BOUND] %d: the lazy candidates' footprint-vs-bound test reads the canon's flags for the knots before the cut%s", r,
        r == 2 ? " (check mode)" : "");
    }
    return r;
  }();
  return m;
}
struct NeroTailBoundStats
{
  uint64_t calls{0}, skipped{0}, checked{0}, mismatch{0};
  ~NeroTailBoundStats()
  {
    if (calls > 0) {
      std::fprintf(
        stderr, "[NERO_LC_TAIL_BOUND] total: candidates %lu, points read from the canon %lu | check: %lu MISMATCH %lu\n",
        static_cast<unsigned long>(calls), static_cast<unsigned long>(skipped), static_cast<unsigned long>(checked),
        static_cast<unsigned long>(mismatch));
    }
  }
};
NeroTailBoundStats & nero_tail_bound_stats()
{
  static NeroTailBoundStats s;
  return s;
}
constexpr size_t kTailMinKnots = 12;  // a shorter tail is not worth cutting

inline uint64_t tl_bits(const double v)
{
  uint64_t u = 0;
  std::memcpy(&u, &v, sizeof(u));
  return u;
}

// the first differing field of two path points ("" = bit-identical)
const char * tl_point_diff(const PathPointWithLaneId & a, const PathPointWithLaneId & b)
{
  const auto & p = a.point;
  const auto & q = b.point;
  const double u[3] = {p.pose.position.x, p.pose.position.y, p.pose.position.z};
  const double w[3] = {q.pose.position.x, q.pose.position.y, q.pose.position.z};
  if (std::memcmp(u, w, sizeof(u)) != 0) return "position";
  const double o[4] = {p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w};
  const double r[4] = {q.pose.orientation.x, q.pose.orientation.y, q.pose.orientation.z, q.pose.orientation.w};
  if (std::memcmp(o, r, sizeof(o)) != 0) return "orientation";
  const float f[3] = {p.longitudinal_velocity_mps, p.lateral_velocity_mps, p.heading_rate_rps};
  const float g[3] = {q.longitudinal_velocity_mps, q.lateral_velocity_mps, q.heading_rate_rps};
  if (std::memcmp(f, g, sizeof(f)) != 0) return "velocity";
  if (p.is_final != q.is_final) return "is_final";
  if (a.lane_ids != b.lane_ids) return "lane_ids";
  return "";
}
bool tl_same_point(const PathPointWithLaneId & a, const PathPointWithLaneId & b)
{
  return tl_point_diff(a, b)[0] == '\0';
}
bool tl_same_frame(const PathWithLaneId & a, const PathWithLaneId & b)
{
  if (
    a.header.frame_id != b.header.frame_id || a.header.stamp.sec != b.header.stamp.sec ||
    a.header.stamp.nanosec != b.header.stamp.nanosec || a.left_bound.size() != b.left_bound.size() ||
    a.right_bound.size() != b.right_bound.size()) {
    return false;
  }
  const auto same = [](const auto & x, const auto & y) {
    for (size_t i = 0; i < x.size(); ++i) {
      const double u[3] = {x[i].x, x[i].y, x[i].z};
      const double w[3] = {y[i].x, y[i].y, y[i].z};
      if (std::memcmp(u, w, sizeof(u)) != 0) return false;
    }
    return true;
  };
  return same(a.left_bound, b.left_bound) && same(a.right_bound, b.right_bound);
}
bool tl_same_path(const PathWithLaneId & a, const PathWithLaneId & b)
{
  if (!tl_same_frame(a, b) || a.points.size() != b.points.size()) return false;
  for (size_t i = 0; i < a.points.size(); ++i) {
    if (!tl_same_point(a.points[i], b.points[i])) return false;
  }
  return true;
}

// the canon of a centerline; regular = every assumption the lazy builder makes about resamplePathWithSpline on it holds
void tl_build_canon(nero_tail_lazy::Canon & c)
{
  NERO_TAIL_PROF(canon)
  c.regular = false;
  c.why = "";
  c.s_vec.clear();
  c.s_in.clear();
  c.in_idx.clear();
  c.canon = PathWithLaneId{};
  c.bx0.clear();
  c.bx1.clear();
  c.by0.clear();
  c.by1.clear();
  c.pos.clear();
  c.trunc = PathWithLaneId{};
  c.bound_valid = false;
  c.bound_obj.reset();
  c.bound_any_from.clear();

  const auto & pts = c.cl->points;
  const size_t n = pts.size();
  c.cl_len = autoware::motion_utils::calcArcLength(pts);
  if (n < 8) {
    c.why = "few centerline points";
    return;
  }
  // resamplePathWithSpline's stop-point branch (calcDistanceToForwardStopPoint: the first |v| < 1e-3) is not taken
  constexpr double stop_epsilon = 1e-3;
  for (size_t i = 0; i < n; ++i) {
    if (std::fabs(pts[i].point.longitudinal_velocity_mps) < stop_epsilon) {
      c.why = "a stop point on the centerline";
      return;
    }
  }
  // arc lengths: resamplePathWithSpline's (calcSignedArcLengthPartialSum) and resamplePath's (ds + back) are the same sums;
  // no two points closer than 1 mm (no overlap removal in resamplePoseVector, no validate_points_duplication failure)
  c.s_vec = autoware::motion_utils::calcSignedArcLengthPartialSum(pts, 0, n);
  if (c.s_vec.size() != n) {
    c.why = "arc sums";
    return;
  }
  double acc = 0.0;
  for (size_t i = 1; i < n; ++i) {
    const double ds =
      autoware_utils::calc_distance2d(pts[i - 1].point.pose.position, pts[i].point.pose.position);
    if (!(ds >= 1e-3)) {
      c.why = "centerline points closer than 1 mm";
      return;
    }
    acc = ds + acc;
    if (tl_bits(acc) != tl_bits(c.s_vec[i])) {
      c.why = "arc sums differ";
      return;
    }
  }
  // the knots: resamplePathWithSpline's s_in with keep_input_points (a point's arc is kept unless a kept one is within
  // 0.2 m; the arcs increase, so the nearest kept one is the last)
  for (size_t i = 0; i < n; ++i) {
    const double s = c.s_vec[i];
    for (size_t k = 0; k < pts[i].lane_ids.size(); ++k) {
      if (c.s_in.empty() || !(std::abs(c.s_in.back() - s) < 0.2)) {
        c.s_in.push_back(s);
        c.in_idx.push_back(i);
      }
    }
  }
  const size_t m = c.s_in.size();
  if (m < 8 || c.in_idx.front() != 0) {
    c.why = "few knots";
    return;
  }
  // motion_utils::resamplePath's pass over the input points with two or more lane ids changes nothing when such a point's
  // arc length (calcSignedArcLength(points, 0, i): the same running sum as s_vec, checked on the last point) is itself a
  // resampling arc length
  if (tl_bits(c.cl_len) != tl_bits(c.s_vec.back())) {
    c.why = "arc sums differ";
    return;
  }
  {
    size_t k = 0;
    for (size_t i = 0; i < n; ++i) {
      while (k < m && c.in_idx[k] < i) ++k;
      if (pts[i].lane_ids.size() >= 2 && !(k < m && c.in_idx[k] == i)) {
        c.why = "a centerline point with two lane ids is not a knot";
        return;
      }
    }
  }
  // resamplePath's range checks, and the forward direction resamplePoseVector reads off the first two points
  if (!(c.cl_len >= c.s_in.back()) || !(acc >= c.s_in.back())) {
    c.why = "resampling range";
    return;
  }
  if (!autoware_utils::is_driving_forward(pts[0].point.pose, pts[1].point.pose)) {
    c.why = "centerline not forward";
    return;
  }
  try {
    c.canon = autoware::motion_utils::resamplePath(*c.cl, c.s_in);
  } catch (const std::exception &) {
    c.why = "resampling the knots threw";
    return;
  }
  if (c.canon.points.size() != m) {
    c.why = "resampling the knots failed";
    return;
  }
  for (size_t k = 0; k < m; ++k) {
    if (!(autoware_utils::calc_distance2d(
            c.canon.points[k].point.pose.position, pts[c.in_idx[k]].point.pose.position) < 1e-6)) {
      c.why = "a knot off the centerline";
      return;
    }
  }
  // PathShifter::generate and combinePath remove no knot: removeOverlapPoints' test on consecutive knots (1e-8 per
  // axis), removeFirstInvalidOrientationPoints on the resampled orientations (generate's first pass), insertOrientation
  // (the orientations generate leaves; the knots are stored with them), and the pass after it when they differ at all
  for (size_t k = 1; k < m; ++k) {
    const auto & a = c.canon.points[k - 1].point.pose.position;
    const auto & b = c.canon.points[k].point.pose.position;
    constexpr double eps = 1.0E-08;
    if (std::abs(a.x - b.x) < eps && std::abs(a.y - b.y) < eps) {
      c.why = "overlapping knots";
      return;
    }
  }
  auto c2 = c.canon.points;
  autoware::motion_utils::removeFirstInvalidOrientationPoints(c2);
  if (c2.size() != m) {
    c.why = "a knot with an invalid orientation";
    return;
  }
  autoware::motion_utils::insertOrientation(c2, true);
  c.same_stage = true;
  for (size_t k = 0; k < m && c.same_stage; ++k) {
    const auto & a = c2[k].point.pose.orientation;
    const auto & b = c.canon.points[k].point.pose.orientation;
    const double u[4] = {a.x, a.y, a.z, a.w};
    const double w[4] = {b.x, b.y, b.z, b.w};
    c.same_stage = std::memcmp(u, w, sizeof(u)) == 0;
  }
  if (!c.same_stage) {
    auto c3 = c2;
    autoware::motion_utils::removeFirstInvalidOrientationPoints(c3);
    if (c3.size() != m) {
      c.why = "a knot with an invalid orientation";
      return;
    }
  }
  c.canon.points = std::move(c2);
  // no two knots at one position (the lane-id pass gives a tail point the ids of the first reference point at its position)
  c.pos.resize(m);
  for (size_t k = 0; k < m; ++k) {
    const auto & p = c.canon.points[k].point.pose.position;
    c.pos[k] = {tl_bits(p.x), tl_bits(p.y), static_cast<uint32_t>(k)};
  }
  std::sort(c.pos.begin(), c.pos.end(), [](const auto & a, const auto & b) {
    return a.x != b.x ? a.x < b.x : a.y < b.y;
  });
  for (size_t k = 1; k < m; ++k) {
    if (c.pos[k].x == c.pos[k - 1].x && c.pos[k].y == c.pos[k - 1].y) {
      c.why = "two knots at one position";
      return;
    }
  }
  c.bx0.resize(m);
  c.bx1.resize(m);
  c.by0.resize(m);
  c.by1.resize(m);
  for (size_t k = m; k-- > 0;) {
    const auto & p = c.canon.points[k].point.pose.position;
    const bool last = k + 1 == m;
    c.bx0[k] = last ? p.x : std::min(p.x, c.bx0[k + 1]);
    c.bx1[k] = last ? p.x : std::max(p.x, c.bx1[k + 1]);
    c.by0[k] = last ? p.y : std::min(p.y, c.by0[k + 1]);
    c.by1[k] = last ? p.y : std::max(p.y, c.by1[k + 1]);
  }
  c.regular = true;
}

// the canon of this search's centerline: kept across searches while (lanes, arc range) and the centerline's content match
std::shared_ptr<nero_tail_lazy::Canon> tl_canon(
  const lanelet::ConstLanelets & lanes, const double s_start, const double s_end,
  const std::shared_ptr<const PathWithLaneId> & cl)
{
  auto & st = nero_tail_lazy::stats();
  const double v[2] = {s_start, s_end};
  std::array<uint64_t, 2> key{};
  std::memcpy(key.data(), v, sizeof(v));
  const uint64_t gen = nero_wait_fast::generation();
  static std::mutex mtx;
  static std::vector<std::shared_ptr<nero_tail_lazy::Canon>> cache;
  const std::lock_guard<std::mutex> lock(mtx);
  for (size_t i = 0; i < cache.size(); ++i) {
    auto e = cache[i];
    if (e->key != key || !nero_same_ids(e->ids, lanes)) continue;
    if (i > 0) {
      cache.erase(cache.begin() + static_cast<std::ptrdiff_t>(i));
      cache.insert(cache.begin(), e);
    }
    if (e->gen == gen && e->cl_ptr == static_cast<const void *>(cl.get())) return e;
    if (tl_same_path(*e->cl, *cl)) {
      if (e->gen != gen) {
        ++st.canon_kept;
        if (nero_tail_lazy::mode() == 2) {
          // check mode: the kept canon against one built now
          nero_tail_lazy::Canon fresh;
          fresh.cl = cl;
          tl_build_canon(fresh);
          ++st.chk_canon_n;
          bool same = fresh.regular == e->regular && fresh.s_in.size() == e->s_in.size() &&
                      fresh.same_stage == e->same_stage && tl_same_path(fresh.canon, e->canon);
          for (size_t k = 0; same && k < fresh.s_in.size(); ++k) {
            same = tl_bits(fresh.s_in[k]) == tl_bits(e->s_in[k]) && fresh.in_idx[k] == e->in_idx[k];
          }
          if (!same) {
            ++st.chk_canon;
            RCLCPP_WARN(
              rclcpp::get_logger("lane_change"),
              "[NERO_LC_TAIL_LAZY] MISMATCH canon: kept regular %d (%zu knots), built now regular %d (%zu knots)",
              e->regular ? 1 : 0, e->s_in.size(), fresh.regular ? 1 : 0, fresh.s_in.size());
          }
        }
      }
      e->gen = gen;
      e->cl_ptr = cl.get();
      e->cl = cl;
      return e;
    }
    // same lanes and range, another centerline (another map): built anew
    ++st.canon_changed;
    e->cl = cl;
    e->gen = gen;
    e->cl_ptr = cl.get();
    tl_build_canon(*e);
    ++st.canon_built;
    return e;
  }
  auto e = std::make_shared<nero_tail_lazy::Canon>();
  e->ids = nero_lane_ids(lanes);
  e->key = key;
  e->cl = cl;
  e->gen = gen;
  e->cl_ptr = cl.get();
  tl_build_canon(*e);
  ++st.canon_built;
  cache.insert(cache.begin(), e);
  if (cache.size() > 64) cache.pop_back();
  return e;
}

// true when every knot from j_from on is farther from q than sqrt(d2), with a margin against the last bits of the distance
bool tl_knots_farther(
  const nero_tail_lazy::Canon & c, const size_t j_from, const geometry_msgs::msg::Point & q, const double d2)
{
  const size_t m = c.canon.points.size();
  if (j_from >= m) return true;
  if (!(d2 >= 0.0) || !std::isfinite(d2)) return false;
  const double need = d2 * (1.0 + 1e-9) + 1e-12;
  const double dx = std::max({c.bx0[j_from] - q.x, 0.0, q.x - c.bx1[j_from]});
  const double dy = std::max({c.by0[j_from] - q.y, 0.0, q.y - c.by1[j_from]});
  if (dx * dx + dy * dy > need) return true;
  for (size_t j = j_from; j < m; ++j) {
    const auto & p = c.canon.points[j].point.pose.position;
    const double ex = p.x - q.x;
    const double ey = p.y - q.y;
    if (!(ex * ex + ey * ey > need)) return false;
  }
  return true;
}

// the footprint-vs-target-bound flags of a canon's knots for this module (kept while the bound object, the side and the
// vehicle are the same; without NERO_LC_GEOM_FAST for one search)
const std::vector<char> & tl_bound_flags(
  nero_tail_lazy::Canon & c, const CommonDataPtr & common_data_ptr,
  const autoware::vehicle_info_utils::VehicleInfo & ego_info)
{
  using autoware::route_handler::Direction;
  const int gf = nero_geom_fast::mode();
  const int dir = static_cast<int>(common_data_ptr->direction);
  const bool left = common_data_ptr->direction == Direction::LEFT;
  const auto bound_obj =
    (gf > 0 && common_data_ptr->direction != Direction::NONE)
      ? nero_geom_fast::bound(common_data_ptr->lanes_ptr->target, left)
      : nullptr;
  const double veh[3] = {ego_info.wheel_base_m, ego_info.front_overhang_m, ego_info.vehicle_width_m};
  const uint64_t gen = nero_wait_fast::generation();
  const bool hit = c.bound_valid && c.bound_gf == gf && c.bound_dir == dir &&
                   std::memcmp(veh, c.bound_veh, sizeof(veh)) == 0 &&
                   (gf > 0 ? c.bound_obj == bound_obj : c.bound_gen == gen);
  if (hit) return c.bound_any_from;
  NERO_TAIL_PROF(bound_flags)
  std::vector<char> each;
  utils::lane_change::nero_path_footprint_exceeds_bound_range(
    common_data_ptr, c.canon, ego_info, 0, c.canon.points.size(), &each);
  c.bound_any_from.assign(each.size() + 1, 0);
  for (size_t k = each.size(); k-- > 0;) {
    c.bound_any_from[k] = (each[k] != 0 || c.bound_any_from[k + 1] != 0) ? 1 : 0;
  }
  c.bound_valid = true;
  c.bound_gf = gf;
  c.bound_dir = dir;
  c.bound_gen = gen;
  c.bound_obj = bound_obj;
  std::memcpy(c.bound_veh, veh, sizeof(veh));
  ++nero_tail_lazy::stats().bound_built;
  return c.bound_any_from;
}
}  // namespace

bool nero_lazy_tail_farther(
  const nero_tail_lazy::Info & info, const geometry_msgs::msg::Point & q, const double d2)
{
  if (!info.canon || info.j_cut < info.guard) return false;
  return tl_knots_farther(*info.canon, info.j_cut - info.guard, q, d2);
}

void nero_lazy_append_tail(LaneChangePath & candidate_path, nero_tail_lazy::Info & info)
{
  if (!info.head || !info.canon) return;
  NERO_TAIL_PROF(append)
  const auto & knots = info.canon->canon.points;
  const auto first = knots.begin() + static_cast<std::ptrdiff_t>(info.j_cut);
  auto & shifted = candidate_path.shifted_path.path.points;
  shifted.insert(shifted.end(), first, knots.end());
  candidate_path.shifted_path.shift_length.resize(shifted.size(), 0.0);
  auto & points = candidate_path.path.points;
  points.insert(points.end(), first, knots.end());
  info.head = false;
}

bool nero_lazy_exceeds_bound(
  const CommonDataPtr & common_data_ptr, const LaneChangePath & candidate_path, const nero_tail_lazy::Info & info,
  const autoware::vehicle_info_utils::VehicleInfo & ego_info)
{
  using autoware::route_handler::Direction;
  const auto & path = candidate_path.shifted_path.path;
  if (common_data_ptr->direction == Direction::NONE || path.points.empty()) {
    return false;
  }
  // the candidate's own points up to the cut, then the knots after it (the same poses as the base candidate's points there)
  const auto as_built = [&]() {
    if (utils::lane_change::nero_path_footprint_exceeds_bound_range(
          common_data_ptr, path, ego_info, 0, info.n_shifted_head, nullptr)) {
      return true;
    }
    ++nero_tail_lazy::stats().bound_tail_calls;
    const auto & any_from = tl_bound_flags(*info.canon, common_data_ptr, ego_info);
    return info.j_cut < any_from.size() && any_from[info.j_cut] != 0;
  };
  // NERO_LC_TAIL_BOUND (lcwaitcost3): the candidate's last n_canon_suffix points ARE canon knots [j_cut - n, j_cut) (the guard
  // knots compared equal field by field at the build, then the knots copied from the canon up to the cut) and the test is per point
  // on its pose alone: their verdicts are the canon's flags, which the tail reads anyway. The own points are tested up to them.
  // 0 / unset = as built; 2 = check (both, the as-built verdict used).
  const int tb = nero_tail_bound_mode();
  if (tb <= 0 || info.n_canon_suffix == 0 || info.n_canon_suffix > info.n_shifted_head || info.n_canon_suffix > info.j_cut) {
    return as_built();
  }
  const auto split = [&]() {
    const size_t own = info.n_shifted_head - info.n_canon_suffix;
    if (utils::lane_change::nero_path_footprint_exceeds_bound_range(common_data_ptr, path, ego_info, 0, own, nullptr)) {
      return true;
    }
    ++nero_tail_lazy::stats().bound_tail_calls;
    const auto & any_from = tl_bound_flags(*info.canon, common_data_ptr, ego_info);
    const size_t from = info.j_cut - info.n_canon_suffix;
    return from < any_from.size() && any_from[from] != 0;
  };
  auto & bs = nero_tail_bound_stats();
  ++bs.calls;
  if (tb == 2) {
    const bool ref = as_built();
    const bool fast = split();
    ++bs.checked;
    if (ref != fast) {
      ++bs.mismatch;
      RCLCPP_WARN(rclcpp::get_logger("lane_change"), "[NERO_LC_TAIL_BOUND] MISMATCH as built %d split %d", ref ? 1 : 0, fast ? 1 : 0);
    }
    return ref;
  }
  bs.skipped += info.n_canon_suffix;
  return split();
}

std::string nero_lazy_diff(const LaneChangePath & base, const LaneChangePath & lazy, const bool head_only)
{
  char b[240];
  const auto num = [&](const char * what, const double x, const double y) -> std::string {
    if (tl_bits(x) == tl_bits(y)) return "";
    std::snprintf(b, sizeof(b), "%s base %.17g lazy %.17g", what, x, y);
    return b;
  };
  const auto pose = [&](const char * what, const geometry_msgs::msg::Pose & x, const geometry_msgs::msg::Pose & y) -> std::string {
    const double u[7] = {x.position.x,    x.position.y,    x.position.z,   x.orientation.x,
                         x.orientation.y, x.orientation.z, x.orientation.w};
    const double w[7] = {y.position.x,    y.position.y,    y.position.z,   y.orientation.x,
                         y.orientation.y, y.orientation.z, y.orientation.w};
    if (std::memcmp(u, w, sizeof(u)) == 0) return "";
    std::snprintf(
      b, sizeof(b), "%s base (%.17g, %.17g) lazy (%.17g, %.17g)", what, x.position.x, x.position.y, y.position.x,
      y.position.y);
    return b;
  };
  const auto & i = base.info;
  const auto & j = lazy.info;
  std::string d;
  const auto first = [&](std::string s) {
    if (d.empty()) d = std::move(s);
  };
  first(num("info.longitudinal_acceleration.prepare", i.longitudinal_acceleration.prepare, j.longitudinal_acceleration.prepare));
  first(num("info.longitudinal_acceleration.lane_changing", i.longitudinal_acceleration.lane_changing, j.longitudinal_acceleration.lane_changing));
  first(num("info.velocity.prepare", i.velocity.prepare, j.velocity.prepare));
  first(num("info.velocity.lane_changing", i.velocity.lane_changing, j.velocity.lane_changing));
  first(num("info.duration.prepare", i.duration.prepare, j.duration.prepare));
  first(num("info.duration.lane_changing", i.duration.lane_changing, j.duration.lane_changing));
  first(num("info.length.prepare", i.length.prepare, j.length.prepare));
  first(num("info.length.lane_changing", i.length.lane_changing, j.length.lane_changing));
  first(pose("info.lane_changing_start", i.lane_changing_start, j.lane_changing_start));
  first(pose("info.lane_changing_end", i.lane_changing_end, j.lane_changing_end));
  first(pose("info.shift_line.start", i.shift_line.start, j.shift_line.start));
  first(pose("info.shift_line.end", i.shift_line.end, j.shift_line.end));
  first(num("info.shift_line.start_shift_length", i.shift_line.start_shift_length, j.shift_line.start_shift_length));
  first(num("info.shift_line.end_shift_length", i.shift_line.end_shift_length, j.shift_line.end_shift_length));
  first(num("info.shift_line.start_idx", static_cast<double>(i.shift_line.start_idx), static_cast<double>(j.shift_line.start_idx)));
  first(num("info.shift_line.end_idx", static_cast<double>(i.shift_line.end_idx), static_cast<double>(j.shift_line.end_idx)));
  first(num("info.lateral_acceleration", i.lateral_acceleration, j.lateral_acceleration));
  first(num("info.terminal_lane_changing_velocity", i.terminal_lane_changing_velocity, j.terminal_lane_changing_velocity));
  if (!d.empty()) return d;
  if (base.type != lazy.type) return "type";
  const auto points = [&](const char * what, const PathWithLaneId & x, const PathWithLaneId & y) -> std::string {
    if (!tl_same_frame(x, y)) return std::string(what) + " header / bounds";
    if (head_only ? y.points.size() > x.points.size() : y.points.size() != x.points.size()) {
      std::snprintf(b, sizeof(b), "%s size base %zu lazy %zu", what, x.points.size(), y.points.size());
      return b;
    }
    for (size_t k = 0; k < y.points.size(); ++k) {
      const char * f = tl_point_diff(x.points[k], y.points[k]);
      if (f[0] == '\0') continue;
      const auto & p = x.points[k].point;
      const auto & q = y.points[k].point;
      std::snprintf(
        b, sizeof(b), "%s[%zu of %zu / %zu] %s: base (%.17g, %.17g, v %.9g, %zu ids) lazy (%.17g, %.17g, v %.9g, %zu ids)",
        what, k, x.points.size(), y.points.size(), f, p.pose.position.x, p.pose.position.y,
        static_cast<double>(p.longitudinal_velocity_mps), x.points[k].lane_ids.size(), q.pose.position.x,
        q.pose.position.y, static_cast<double>(q.longitudinal_velocity_mps), y.points[k].lane_ids.size());
      return b;
    }
    return "";
  };
  first(points("path.points", base.path, lazy.path));
  first(points("shifted_path.path.points", base.shifted_path.path, lazy.shifted_path.path));
  if (!d.empty()) return d;
  const auto & sx = base.shifted_path.shift_length;
  const auto & sy = lazy.shifted_path.shift_length;
  if (head_only ? sy.size() > sx.size() : sy.size() != sx.size()) {
    std::snprintf(b, sizeof(b), "shift_length size base %zu lazy %zu", sx.size(), sy.size());
    return b;
  }
  for (size_t k = 0; k < sy.size(); ++k) {
    if (tl_bits(sx[k]) != tl_bits(sy[k])) {
      std::snprintf(b, sizeof(b), "shift_length[%zu] base %.17g lazy %.17g", k, sx[k], sy[k]);
      return b;
    }
  }
  return "";
}

LaneChangePath nero_lazy_candidate_path(
  const CommonDataPtr & common_data_ptr, const LaneChangePhaseMetrics & prep_metric,
  const LaneChangePhaseMetrics & lc_metric, const PathWithLaneId & prep_segment,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids, const double shift_length, const double tail_margin,
  nero_tail_lazy::Info & info)
{
  auto & st = nero_tail_lazy::stats();
  ++st.cands;
  info = nero_tail_lazy::Info{};
  const auto full = [&](const char * why, uint64_t & counter) {
    ++counter;
    info = nero_tail_lazy::Info{};
    info.why = why;
    return get_candidate_path(
      common_data_ptr, prep_metric, lc_metric, prep_segment, sorted_lane_ids, shift_length);
  };

  // get_reference_path_from_target_lane's NERO_LC_FIX_13566 form is the one mirrored below
  static const bool fix_13566 = [] {
    const char * v = std::getenv("NERO_LC_FIX_13566");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (!fix_13566 || nero_wait_fast::mode() <= 0) return full("needs NERO_LC_FIX_13566 and NERO_LC_WAIT_FAST", st.full_other);

  const auto & route_handler = *common_data_ptr->route_handler_ptr;
  const auto & target_lanes = common_data_ptr->lanes_ptr->target;
  const double lane_changing_length = lc_metric.length;
  const auto resample_interval = calc_resample_interval(lane_changing_length, prep_metric.velocity);

  // ---- get_candidate_path / get_reference_path_from_target_lane, in their order, up to the centerline ----
  if (prep_segment.points.empty()) {
    throw std::logic_error("Empty prepare segment!");
  }
  const auto & lc_start_pose = prep_segment.points.back().point.pose;

  const auto target_lane_length = common_data_ptr->transient_data.target_lane_length;
  const auto is_goal_in_route = common_data_ptr->lanes_ptr->target_lane_in_goal_section;
  const auto next_lc_buffer = common_data_ptr->transient_data.next_dist_buffer.min;
  const auto forward_path_length = common_data_ptr->bpp_param_ptr->forward_path_length;
  NERO_TAIL_LAP_BEGIN
  const double s_start = nero_arc_on(target_lanes, lc_start_pose).length;
  const double s_end = std::invoke([&]() {
    // NERO_LC_BUSY_SEARCH 2nd field (seg_lc_len > 0): the prepare segment's longest lane-changing length (>= this candidate's)
    const double nero_seg_len = nero_tail_lazy::seg_lc_len();
    const auto dist_from_lc_start =
      s_start + (nero_seg_len > 0.0 ? std::max(nero_seg_len, lane_changing_length) : lane_changing_length) + forward_path_length;
    if (is_goal_in_route) {
      // the goal's arc coordinates on the target lanes: the same value for every candidate of the search (nero_arc_on:
      // getArcCoordinates once per position and lanes)
      const double s_goal = nero_arc_on(target_lanes, route_handler.getGoalPose()).length - next_lc_buffer;
      return std::min(dist_from_lc_start, s_goal);
    }
    return std::min(dist_from_lc_start, target_lane_length - next_lc_buffer);
  });
  constexpr double epsilon = 1e-4;
  if (lane_changing_length <= 0.0 || s_end - s_start + epsilon < lane_changing_length) {
    throw std::logic_error("Empty target reference!");
  }
  const auto cl = nero_centerline(route_handler, target_lanes, s_start, s_end);
  NERO_TAIL_LAP(l_prelude)
  const auto canon = tl_canon(target_lanes, s_start, s_end, cl);
  NERO_TAIL_LAP(l_canon)
  // (the centerline's length is calcArcLength(cl->points), kept with the canon)
  if (cl->points.size() < 2 || canon->cl_len + epsilon < lane_changing_length) {
    throw std::logic_error("Empty target reference!");
  }
  if (!canon->regular) {
    // said once per reason
    static std::vector<const char *> said;
    if (std::find(said.begin(), said.end(), canon->why) == said.end()) {
      said.push_back(canon->why);
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_TAIL_LAZY] candidates on a target-lane centerline are built the base way: %s (first lane %ld, arc %.2f to "
        "%.2f, %zu points)",
        canon->why, target_lanes.empty() ? 0L : static_cast<long>(target_lanes.front().id()), s_start, s_end,
        cl->points.size());
    }
    return full(canon->why, st.full_irregular);
  }
  if (!(resample_interval > 1e-3) || !(tail_margin >= 0.0)) return full("resample interval", st.full_other);
  const auto & c = *canon;

  // ---- where to cut ----
  // jc0 = the first knot past the lane-changing length. The candidate is CONSTRUCTED on the reference up to knot
  // j_build = jc0 + kTailGuard + 1: the knots jc0 .. j_build - 1 are kept (the last kTailGuard of them are the guard of the
  // construction's nearest searches) and knot j_build is resampled only to give its predecessor its orientation.
  // The knots j_build .. j_cut - 1 (tail_margin of reference for the safety check) come from the canon, like the tail.
  const auto & s_in = c.s_in;
  const size_t n_in = s_in.size();
  const double end_s = std::min(lane_changing_length, c.s_vec.back());
  const size_t jc0 = static_cast<size_t>(std::upper_bound(s_in.begin(), s_in.end(), end_s) - s_in.begin());
  const size_t j1 =
    static_cast<size_t>(std::lower_bound(s_in.begin(), s_in.end(), end_s + tail_margin) - s_in.begin());
  const size_t j_build = jc0 + kTailGuard + 1;
  const size_t j_cut = std::max(j1 + 1, j_build);
  if (j_cut + kTailMinKnots > n_in || c.in_idx[j_build] + 4 > cl->points.size()) {
    return full("short tail", st.full_short);
  }

  // ---- the target-lane reference up to knot j_build: resamplePathWithSpline's arc lengths (no stop point: the canon is
  // regular), then motion_utils::resamplePath on the centerline's first points ----
  const auto any_close = [](const double * first, const double * last, const double x) {
    constexpr double eps = 0.2;
    for (auto it = std::lower_bound(first, last, x - 0.25); it != last && *it <= x + 0.25; ++it) {
      if (std::abs(*it - x) < eps) return true;
    }
    return false;
  };
  std::vector<double> arcs;
  arcs.reserve(jc0 + 48 + kTailGuard + 2);
  arcs.insert(arcs.end(), s_in.begin(), s_in.begin() + static_cast<std::ptrdiff_t>(jc0));
  {
    // the samples 0, interval, 2 interval, ... < end_s, then end_s, each kept unless a knot or a kept sample is within
    // 0.2 m (the kept samples increase: they sit at arcs[jc0 ..])
    const double * k0 = s_in.data();
    const double * k1 = s_in.data() + n_in;
    for (double s = 0.0; s < end_s; s += resample_interval) {
      if (!any_close(k0, k1, s) && !any_close(arcs.data() + jc0, arcs.data() + arcs.size(), s)) arcs.push_back(s);
    }
    if (!any_close(k0, k1, end_s) && !any_close(arcs.data() + jc0, arcs.data() + arcs.size(), end_s)) {
      arcs.push_back(end_s);
    }
  }
  std::inplace_merge(arcs.begin(), arcs.begin() + static_cast<std::ptrdiff_t>(jc0), arcs.end());
  const size_t n_le = arcs.size();  // the arc lengths within the lane-changing length
  arcs.insert(
    arcs.end(), s_in.begin() + static_cast<std::ptrdiff_t>(jc0), s_in.begin() + static_cast<std::ptrdiff_t>(j_build) + 1);

  const size_t m_need = c.in_idx[j_build] + 4;
  if (canon->trunc.points.size() < m_need) {
    const size_t m_new = std::min(cl->points.size(), m_need + 24);
    canon->trunc.header = cl->header;
    canon->trunc.left_bound = cl->left_bound;
    canon->trunc.right_bound = cl->right_bound;
    canon->trunc.points.assign(cl->points.begin(), cl->points.begin() + static_cast<std::ptrdiff_t>(m_new));
  }

  const size_t n_ref = arcs.size();
  if (n_ref < kTailGuard + 4) return full("short reference", st.full_short);
  const size_t n_int = n_ref - 1 - kTailGuard;  // the points the construction's nearest searches may end on
  const size_t j_guard = j_build - kTailGuard;
  const auto guard_ok = [&](const size_t idx, const geometry_msgs::msg::Point & at, const geometry_msgs::msg::Point & q) {
    return idx < n_int && tl_knots_farther(c, j_guard, q, autoware_utils::calc_squared_distance2d(at, q));
  };

  std::optional<LaneChangePath> candidate_path;
  std::optional<double> yaw_diff_opt;
  constexpr auto yaw_diff_th = autoware_utils::deg2rad(5.0);
  std::string thrown;  // an exception of get_candidate_path's own, raised below as the base raises it
  try {
    NERO_TAIL_LAP(l_arcs)
    const auto target_lane_reference_path = autoware::motion_utils::resamplePath(canon->trunc, arcs);
    NERO_TAIL_LAP(l_resample)
    if (target_lane_reference_path.points.size() != n_ref) return full("resampling", st.full_other);
    const auto & ref_pts = target_lane_reference_path.points;

    const auto lc_end_pose = std::invoke([&]() {
      const auto dist_to_lc_start = nero_arc_on(target_lanes, lc_start_pose).length;
      const auto dist_to_lc_end = dist_to_lc_start + lc_metric.length;
      return route_handler.get_pose_from_2d_arc_length(target_lanes, dist_to_lc_end);
    });

    NERO_TAIL_LAP(l_endpose)
    const auto shift_line = get_lane_changing_shift_line(
      lc_start_pose, lc_end_pose, target_lane_reference_path, shift_length);
    if (
      !guard_ok(shift_line.start_idx, ref_pts[shift_line.start_idx].point.pose.position, lc_start_pose.position) ||
      !guard_ok(shift_line.end_idx, ref_pts[shift_line.end_idx].point.pose.position, lc_end_pose.position)) {
      return full("shift line near the tail", st.full_guard);
    }

    LaneChangeInfo lane_change_info{prep_metric, lc_metric, lc_start_pose, lc_end_pose, shift_line};

    if (
      lane_change_info.length.sum() + common_data_ptr->transient_data.next_dist_buffer.min >
      common_data_ptr->transient_data.dist_to_terminal_end) {
      thrown = "invalid candidate path length!";
    } else {
      // ---- construct_candidate_path on the cut reference ----
      // PathShifter::generate returns early (the reference unshifted, its resampled orientations kept) for a shift line of
      // less than two points; the canon holds the orientations generate leaves otherwise
      if (!c.same_stage && !(shift_line.end_idx >= shift_line.start_idx + 2)) {
        return full("unshifted with other orientations", st.full_other);
      }
      const auto terminal_lane_changing_velocity = lane_change_info.terminal_lane_changing_velocity;
      NERO_TAIL_LAP(l_shiftline)
      auto shifted_path = get_shifted_path(target_lane_reference_path, lane_change_info);
      NERO_TAIL_LAP(l_shifter)
      if (shifted_path.path.points.size() != n_ref || shifted_path.shift_length.size() != n_ref) {
        return full("points removed by the path shifter", st.full_removed);
      }
      const auto lc_end_idx_opt = autoware::motion_utils::findNearestIndex(
        shifted_path.path.points, lane_change_info.lane_changing_end);
      if (!lc_end_idx_opt) return full("lane change end idx", st.full_other);
      if (!guard_ok(
            *lc_end_idx_opt, shifted_path.path.points[*lc_end_idx_opt].point.pose.position,
            lane_change_info.lane_changing_end.position)) {
        return full("lane-changing end near the tail", st.full_guard);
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
        const int nero_gf = nero_geom_fast::mode();
        std::optional<size_t> nearest_idx;
        if (nero_gf == 0) {
          nearest_idx = autoware::motion_utils::findNearestIndex(ref_pts, point.point.pose);
        } else {
          nearest_idx = autoware::motion_utils::findNearestIndex(ref_pts, point.point.pose.position);
          if (nero_gf == 2) {
            nearest_idx = autoware::motion_utils::findNearestIndex(ref_pts, point.point.pose);
          }
        }
        if (!nearest_idx) return full("nearest reference point", st.full_other);
        // a shifted point (before the shift line's end): the nearest reference point must not be in the tail; an
        // unshifted one is its own reference point (distance 0: the first such index, the same on the whole reference)
        if (
          i < shift_line.end_idx &&
          !guard_ok(*nearest_idx, ref_pts[*nearest_idx].point.pose.position, point.point.pose.position)) {
          return full("lane ids near the tail", st.full_guard);
        }
        point.lane_ids = ref_pts.at(*nearest_idx).lane_ids;
      }

      // a reference point within the lane-changing length at the exact position of a later knot would give that knot its
      // lane ids on the whole reference
      for (size_t i = 0; i < n_le; ++i) {
        const auto & p = ref_pts[i].point.pose.position;
        const nero_tail_lazy::PosKey k{tl_bits(p.x), tl_bits(p.y), 0};
        const auto it = std::lower_bound(c.pos.begin(), c.pos.end(), k, [](const auto & a, const auto & b) {
          return a.x != b.x ? a.x < b.x : a.y < b.y;
        });
        if (it != c.pos.end() && it->x == k.x && it->y == k.y && it->idx >= jc0) {
          return full("a reference point on a tail knot", st.full_guard);
        }
      }

      NERO_TAIL_LAP(l_ids)
      yaw_diff_opt = exceed_yaw_threshold(prep_segment, shifted_path.path, yaw_diff_th);
      if (!yaw_diff_opt) {
        // the last point is the cut's (its orientation copies its predecessor's): dropped
        shifted_path.path.points.pop_back();
        shifted_path.shift_length.pop_back();
        auto path = utils::combinePath(prep_segment, shifted_path.path);

        // the last kTailGuard points of both paths are the knots before j_build, as the canon holds them
        auto & sp = shifted_path.path.points;
        auto & pp = path.points;
        if (sp.size() != n_ref - 1 || pp.size() < kTailGuard + 2) return full("cut", st.full_other);
        for (size_t g = 1; g <= kTailGuard; ++g) {
          const auto & knot = c.canon.points[j_build - g];
          if (!tl_same_point(sp[sp.size() - g], knot) || !tl_same_point(pp[pp.size() - g], knot)) {
            return full("the knots before the cut differ", st.full_guard);
          }
        }
        // the knots up to the safety check's cut, from the canon (as the tail later)
        if (j_cut > j_build) {
          const auto first = c.canon.points.begin() + static_cast<std::ptrdiff_t>(j_build);
          const auto last = c.canon.points.begin() + static_cast<std::ptrdiff_t>(j_cut);
          sp.insert(sp.end(), first, last);
          shifted_path.shift_length.resize(sp.size(), 0.0);
          pp.insert(pp.end(), first, last);
        }
        candidate_path.emplace(LaneChangePath{
          lane_change_info, std::move(path), std::move(shifted_path), TrajectoryGroup{}, PathType::ConstantJerk});
        NERO_TAIL_LAP(l_combine)
      }
    }
  } catch (const std::exception &) {
    // whatever it was, the base builder raises it (or not) on the whole reference
    return full("exception", st.full_other);
  }

  if (!thrown.empty()) {
    throw std::logic_error(thrown);
  }
  if (yaw_diff_opt) {
    std::stringstream err_msg;
    err_msg << "Excessive yaw difference " << yaw_diff_opt.value() << " which exceeds the "
            << yaw_diff_th << " radian threshold.";
    throw std::logic_error(err_msg.str());
  }
  if (!candidate_path) return full("no candidate", st.full_other);

  ++st.heads;
  info.head = true;
  info.canon = canon;
  info.j_cut = j_cut;
  info.guard = kTailGuard;
  info.n_shifted_head = candidate_path->shifted_path.path.points.size();
  info.n_path_head = candidate_path->path.points.size();
  info.n_canon_suffix = std::min(info.n_shifted_head, kTailGuard + (j_cut - j_build));
  return std::move(*candidate_path);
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

// NERO_LC_FRENET_DIST_MEMO (lcjitter 2026-11-28, LCWAITCOST2-1127): in generate_frenet_candidates every prepare metric computed the
// distance from its lane-changing start to the target lanes' terminal (calc_dist_from_pose_to_terminal_end: closest lanelet + arc
// coordinates + the lanes' length) and, with NERO_LC_FRENET_ROOM, the start's arc length on the target lanes again (getArcCoordinates)
// and the goal's: 2.5 ms of the 5.5 ms generation per creeping cycle (research timers, no load). They depend only on that start pose
// (the target lanes, the route and the goal are the same for the whole call), and the prepare segments end on path points, so many
// metrics share a bit-identical start pose (as NERO_LC_FRENET_REF_MEMO uses). Shared within one call (nothing kept across cycles):
// the same numbers by construction. 0 / unset = the base; 1 = share; 2 = check (recompute every reuse, compare bit for bit, count).
int nero_frenet_dist_memo_mode()
{
  static const int m = [] {
    const char * v = std::getenv("NERO_LC_FRENET_DIST_MEMO");
    const int r = v ? std::atoi(v) : 0;
    if (r > 0) {
      std::fprintf(stderr, "[NERO_LC_FRENET_DIST_MEMO] %d (1: share the terminal distance / arc length per start pose, 2: check)\n", r);
    }
    return r;
  }();
  return m;
}
struct NeroDistMemoStats
{
  uint64_t calls{0}, metrics{0}, computed{0}, shared{0}, checked{0}, mismatch{0};
  ~NeroDistMemoStats()
  {
    if (calls > 0) {
      std::fprintf(
        stderr, "[NERO_LC_FRENET_DIST_MEMO] total: %lu searches, %lu metrics, computed %lu, shared %lu, checked %lu, mismatches %lu\n",
        static_cast<unsigned long>(calls), static_cast<unsigned long>(metrics), static_cast<unsigned long>(computed),
        static_cast<unsigned long>(shared), static_cast<unsigned long>(checked), static_cast<unsigned long>(mismatch));
    }
  }
};
NeroDistMemoStats & nero_dist_memo_stats()
{
  static NeroDistMemoStats s;
  return s;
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
  // NERO_LC_FRENET_DIST_MEMO: per bit-identical start pose: the terminal distance and the start's arc length on the target lanes;
  // the goal's arc length once per call
  const int nero_dist_memo = nero_frenet_dist_memo_mode();
  struct NeroDistEntry
  {
    std::array<uint64_t, 8> key{};
    double term{0.0};
    double s_start{0.0};
    bool has_s{false};
  };
  std::vector<NeroDistEntry> nero_dists;
  std::optional<double> nero_s_goal;
  if (nero_dist_memo > 0 && ++nero_dist_memo_stats().calls % 300 == 0) {
    const auto & st = nero_dist_memo_stats();
    std::fprintf(
      stderr, "[NERO_LC_FRENET_DIST_MEMO] %lu searches, %lu metrics, computed %lu, shared %lu, checked %lu, mismatches %lu\n",
      static_cast<unsigned long>(st.calls), static_cast<unsigned long>(st.metrics), static_cast<unsigned long>(st.computed),
      static_cast<unsigned long>(st.shared), static_cast<unsigned long>(st.checked), static_cast<unsigned long>(st.mismatch));
  }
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

    NeroDistEntry * nero_de = nullptr;
    if (nero_dist_memo > 0) {
      ++nero_dist_memo_stats().metrics;
      const auto k = nero_frenet_ref_key(lc_start_pose, 0.0);
      for (auto & d : nero_dists) {
        if (d.key == k) {
          nero_de = &d;
          break;
        }
      }
      if (nero_de == nullptr) {
        nero_dists.push_back({k, calculation::calc_dist_from_pose_to_terminal_end(common_data_ptr, target_lanes, lc_start_pose),
                              0.0, false});
        nero_de = &nero_dists.back();
        ++nero_dist_memo_stats().computed;
      } else {
        ++nero_dist_memo_stats().shared;
        if (nero_dist_memo == 2) {
          const double b = calculation::calc_dist_from_pose_to_terminal_end(common_data_ptr, target_lanes, lc_start_pose);
          ++nero_dist_memo_stats().checked;
          if (std::memcmp(&b, &nero_de->term, sizeof(double)) != 0) ++nero_dist_memo_stats().mismatch;
        }
      }
    }
    const auto dist_to_end_from_lc_start =
      (nero_de != nullptr ? nero_de->term
                          : calculation::calc_dist_from_pose_to_terminal_end(
                              common_data_ptr, target_lanes, lc_start_pose)) -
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
      double s_lc_start = 0.0;
      if (nero_de != nullptr && nero_de->has_s) {
        s_lc_start = nero_de->s_start;
        if (nero_dist_memo == 2) {
          const double b = lanelet::utils::getArcCoordinates(target_lanes, lc_start_pose).length;
          ++nero_dist_memo_stats().checked;
          if (std::memcmp(&b, &s_lc_start, sizeof(double)) != 0) ++nero_dist_memo_stats().mismatch;
        }
      } else {
        s_lc_start = lanelet::utils::getArcCoordinates(target_lanes, lc_start_pose).length;
        if (nero_de != nullptr) {
          nero_de->s_start = s_lc_start;
          nero_de->has_s = true;
        }
      }
      double s_goal_arc = 0.0;
      if (common_data_ptr->lanes_ptr->target_lane_in_goal_section) {
        if (nero_dist_memo > 0 && nero_s_goal) {
          s_goal_arc = *nero_s_goal;
          if (nero_dist_memo == 2) {
            const double b =
              lanelet::utils::getArcCoordinates(target_lanes, common_data_ptr->route_handler_ptr->getGoalPose()).length;
            ++nero_dist_memo_stats().checked;
            if (std::memcmp(&b, &s_goal_arc, sizeof(double)) != 0) ++nero_dist_memo_stats().mismatch;
          }
        } else {
          s_goal_arc = lanelet::utils::getArcCoordinates(target_lanes, common_data_ptr->route_handler_ptr->getGoalPose()).length;
          if (nero_dist_memo > 0) nero_s_goal = s_goal_arc;
        }
      }
      const double s_limit =
        (common_data_ptr->lanes_ptr->target_lane_in_goal_section ? s_goal_arc : transient_data.target_lane_length) -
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

  // NERO_LC_ARC_NOCOPY (utils/nero_arc_nocopy.hpp): every group's distance to the same end on the same path, without the
  // library's whole-path copies; the end's segment and offset computed once for the search
  const int nero_arc = nero_arc::mode();
  const auto & nero_tl_points = common_data_ptr->target_lanes_path.points;
  std::optional<nero_arc::End> nero_arc_end;
  if (nero_arc > 0 && !nero_tl_points.empty() && !trajectory_groups.empty()) {
    nero_arc_end = nero_arc::end_of(nero_tl_points, calc_limit_end(common_data_ptr));
  }
  const auto limit_vel = [&](TrajectoryGroup & group) {
    double max_vel = 0.0;
    if (nero_arc_end) {
      auto & st = nero_arc::stats();
      ++st.calls;
      const double fast =
        nero_arc::signed_arc_length(nero_tl_points, group.lane_changing.poses.back().position, *nero_arc_end);
      if (nero_arc == 2) {
        const double ref = autoware::motion_utils::calcSignedArcLength(
          nero_tl_points, group.lane_changing.poses.back().position, calc_limit_end(common_data_ptr));
        ++st.checked;
        if (std::memcmp(&ref, &fast, sizeof(double)) != 0) {
          ++st.mismatch;
          if (st.mismatch <= 20) {
            RCLCPP_WARN(get_logger(), "[NERO_LC_ARC_NOCOPY] MISMATCH calc_limit distance: library %.17g fast %.17g", ref, fast);
          }
        }
        max_vel = calc_limit(common_data_ptr, group.lane_changing.poses.back());
      } else {
        max_vel = calc_limit_from_dist(common_data_ptr, fast);
      }
      nero_arc::maybe_print();
    } else {
      max_vel = calc_limit(common_data_ptr, group.lane_changing.poses.back());
    }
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
