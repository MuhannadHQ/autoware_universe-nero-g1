// Copyright 2020 Tier IV, Inc.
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

#include "util.hpp"

#include "interpolated_path_info.hpp"
#include "nero_geom_cache.hpp"  // NERO_IX_GEOM_CACHE (trjrate)
#include "nero_resample.hpp"  // NERO_IX_GEOM_CACHE (trjrate-2)

#include <autoware/behavior_velocity_planner_common/utilization/boost_geometry_helper.hpp>
#include <autoware/behavior_velocity_planner_common/utilization/path_utilization.hpp>
#include <autoware/behavior_velocity_planner_common/utilization/util.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>  // NERO_IX_INSERT_PLACE
#include <tf2/utils.h>  // NERO_IX_INSERT_PLACE

#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/intersects.hpp>

#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_core/primitives/BasicRegulatoryElements.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>  // NERO_IX_INSERT_PLACE
#include <limits>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::behavior_velocity_planner::util
{
namespace bg = boost::geometry;

static std::optional<size_t> getDuplicatedPointIdx(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  const geometry_msgs::msg::Point & point)
{
  for (size_t i = 0; i < path.points.size(); i++) {
    const auto & p = path.points.at(i).point.pose.position;

    constexpr double min_dist = 0.001;
    if (autoware_utils::calc_distance2d(p, point) < min_dist) {
      return i;
    }
  }

  return std::nullopt;
}

// NERO_IX_INSERT_PLACE=1 (soarow 2026-12-01, QUEUE UTVALID-1130): place a stop / judge-line pose on the segment it belongs to when
// the stock insertion would misplace it. findFirstNearestIndexWithSoftConstraints stops at the first point that leaves its yaw window,
// so on a U-turn bend with sparse path points it returns a point 2.6-2.9 m away (just inside ego_nearest_dist_threshold) and the pose
// is inserted between two points ~0.1 m apart: the path makes a ~5 m detour there, behavior_velocity_planner's interpolatePath spline
// loops through it and planning_validator rejects the trajectory (relative angle / curvature -> EMERGENCY_STOP MRM; sim 1201-051835
// 129.4 s inside U-turn 2123447; placed scene scenarios/soarow/utfold.yaml swing8: 10 misplaced inserts at 21.4-21.8 s). Stock is kept
// whenever its pose lies within 0.5 m of the segment it is inserted into (every ordinary insertion is unchanged); only a misplaced one
// is moved to the nearest segment within 2 x ego_nearest_dist_threshold of arc around the stock point whose direction is within 90 deg
// of the pose's (never the other leg of a U-turn), if that segment is at least 0.3 m nearer and under 1.0 m. Unset = as shipped.
namespace
{
bool nero_insert_place_on()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_IX_INSERT_PLACE");
    const bool v = e && *e && std::atoi(e) > 0;
    if (v) {
      RCLCPP_INFO(
        rclcpp::get_logger("intersection_module"),
        "[NERO_IX_INSERT_PLACE] on: a misplaced stop / judge-line insertion goes onto its nearest same-direction segment");
    }
    return v;
  }();
  return on;
}

// distance of q to segment [a, b] and the projection parameter t (unclamped)
std::pair<double, double> nero_seg_dist(
  const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b, const geometry_msgs::msg::Point & q)
{
  const double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
  const double t = l2 > 1e-9 ? ((q.x - a.x) * dx + (q.y - a.y) * dy) / l2 : 0.0;
  const double tc = std::clamp(t, 0.0, 1.0);
  return {std::hypot(a.x + tc * dx - q.x, a.y + tc * dy - q.y), t};
}

// the segment index k (pose goes between k and k+1) for a misplaced stock insertion, or nullopt to keep stock
std::optional<size_t> nero_place_segment(
  const geometry_msgs::msg::Pose & in_pose,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, const size_t closest_idx,
  const size_t stock_insert_idx, const double window_m, double * stock_d, double * best_d)
{
  const auto & pts = path.points;
  const size_t n = pts.size();
  if (n < 2) return std::nullopt;
  const auto & q = in_pose.position;
  // the stock choice: between stock_insert_idx - 1 and stock_insert_idx
  double d0 = 0.0;
  double t0 = 0.5;
  if (stock_insert_idx > 0 && stock_insert_idx < n) {
    std::tie(d0, t0) = nero_seg_dist(
      pts.at(stock_insert_idx - 1).point.pose.position, pts.at(stock_insert_idx).point.pose.position, q);
  } else {
    const size_t k = stock_insert_idx == 0 ? 0 : n - 1;
    d0 = std::hypot(pts.at(k).point.pose.position.x - q.x, pts.at(k).point.pose.position.y - q.y);
  }
  *stock_d = d0;
  if (d0 < 0.5 && t0 > -0.2 && t0 < 1.2) return std::nullopt;
  const double yaw = tf2::getYaw(in_pose.orientation);
  // arc window around the stock point
  auto arc_ok = [&](size_t from, size_t to) {
    double s = 0.0;
    const size_t lo = std::min(from, to), hi = std::max(from, to);
    for (size_t i = lo; i < hi; ++i) {
      s += autoware_utils::calc_distance2d(pts.at(i).point.pose.position, pts.at(i + 1).point.pose.position);
      if (s > window_m) return false;
    }
    return true;
  };
  std::optional<size_t> best;
  double bd = std::numeric_limits<double>::max();
  size_t lo = closest_idx;
  while (lo > 0 && arc_ok(lo - 1, closest_idx)) --lo;
  size_t hi = closest_idx;
  while (hi + 1 < n && arc_ok(closest_idx, hi + 1)) ++hi;
  for (size_t k = lo; k + 1 <= hi && k + 1 < n; ++k) {
    const auto & a = pts.at(k).point.pose.position;
    const auto & b = pts.at(k + 1).point.pose.position;
    const double seg_yaw = std::atan2(b.y - a.y, b.x - a.x);
    const double dyaw = std::abs(autoware_utils::normalize_radian(seg_yaw - yaw));
    if (dyaw > M_PI_2) continue;
    const auto [d, t] = nero_seg_dist(a, b, q);
    if (d < bd) {
      bd = d;
      best = k;
    }
  }
  *best_d = bd;
  if (!best || bd > 1.0 || bd > d0 - 0.3) return std::nullopt;
  return best;
}
}  // namespace


std::optional<size_t> insertPointIndex(
  const geometry_msgs::msg::Pose & in_pose,
  autoware_internal_planning_msgs::msg::PathWithLaneId * inout_path,
  const double ego_nearest_dist_threshold, const double ego_nearest_yaw_threshold)
{
  const auto duplicate_idx_opt = getDuplicatedPointIdx(*inout_path, in_pose.position);
  if (duplicate_idx_opt) {
    return duplicate_idx_opt.value();
  }

  const size_t closest_idx = autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
    inout_path->points, in_pose, ego_nearest_dist_threshold, ego_nearest_yaw_threshold);
  // vector.insert(i) inserts element on the left side of v[i]
  // the velocity need to be zero order hold(from prior point)
  int insert_idx = closest_idx;
  autoware_internal_planning_msgs::msg::PathPointWithLaneId inserted_point =
    inout_path->points.at(closest_idx);
  if (planning_utils::isAheadOf(in_pose, inout_path->points.at(closest_idx).point.pose)) {
    ++insert_idx;
  } else {
    // copy with velocity from prior point
    const size_t prior_ind = closest_idx > 0 ? closest_idx - 1 : 0;
    inserted_point.point.longitudinal_velocity_mps =
      inout_path->points.at(prior_ind).point.longitudinal_velocity_mps;
  }
  if (nero_insert_place_on()) {
    double stock_d = 0.0;
    double best_d = 0.0;
    const auto seg = nero_place_segment(
      in_pose, *inout_path, closest_idx, static_cast<size_t>(insert_idx), 2.0 * ego_nearest_dist_threshold, &stock_d,
      &best_d);
    if (seg) {
      // as the stock "ahead of the closest point" case with the closest point = the segment's start
      static rclcpp::Clock nero_place_clock{RCL_STEADY_TIME};
      RCLCPP_INFO_THROTTLE(
        rclcpp::get_logger("intersection_module"), nero_place_clock, 1000,
        "[NERO_IX_INSERT_PLACE] re-placed (%.2f, %.2f): stock insert %d (%.2f m from its segment, closest %zu) -> insert %zu "
        "(%.2f m) of %zu",
        in_pose.position.x, in_pose.position.y, insert_idx, stock_d, closest_idx, seg.value() + 1, best_d,
        inout_path->points.size());
      inserted_point = inout_path->points.at(seg.value());
      insert_idx = static_cast<int>(seg.value()) + 1;
    }
  }
  inserted_point.point.pose = in_pose;

  auto it = inout_path->points.begin() + insert_idx;
  inout_path->points.insert(it, inserted_point);

  return insert_idx;
}

bool hasLaneIds(
  const autoware_internal_planning_msgs::msg::PathPointWithLaneId & p,
  const std::set<lanelet::Id> & ids)
{
  for (const auto & pid : p.lane_ids) {
    if (ids.find(pid) != ids.end()) {
      return true;
    }
  }
  return false;
}

std::optional<std::pair<size_t, size_t>> findLaneIdsInterval(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & p, const std::set<lanelet::Id> & ids)
{
  bool found = false;
  size_t start = 0;
  size_t end = p.points.size() > 0 ? p.points.size() - 1 : 0;
  if (start == end) {
    // there is only one point in the path
    return std::nullopt;
  }
  for (size_t i = 0; i < p.points.size(); ++i) {
    if (hasLaneIds(p.points.at(i), ids)) {
      if (!found) {
        // found interval for the first time
        found = true;
        start = i;
      }
    } else if (found) {
      // prior point was in the interval. interval ended
      end = i;
      break;
    }
  }
  start = start > 0 ? start - 1 : 0;  // the idx of last point before the interval
  return found ? std::make_optional(std::make_pair(start, end)) : std::nullopt;
}

std::optional<size_t> getFirstPointInsidePolygonByFootprint(
  const lanelet::CompoundPolygon3d & polygon, const InterpolatedPathInfo & interpolated_path_info,
  const autoware_utils::LinearRing2d & footprint, const double vehicle_length)
{
  const auto & path_ip = interpolated_path_info.path;
  const auto [lane_start, lane_end] = interpolated_path_info.lane_id_interval.value();
  const size_t vehicle_length_idx = static_cast<size_t>(vehicle_length / interpolated_path_info.ds);
  const size_t start =
    static_cast<size_t>(std::max<int>(0, static_cast<int>(lane_start) - vehicle_length_idx));
  const auto area_2d = lanelet::utils::to2D(polygon).basicPolygon();
  for (auto i = start; i <= lane_end; ++i) {
    const auto & base_pose = path_ip.points.at(i).point.pose;
    const auto path_footprint =
      autoware_utils::transform_vector(footprint, autoware_utils::pose2transform(base_pose));
    if (bg::intersects(path_footprint, area_2d)) {
      return std::make_optional<size_t>(i);
    }
  }
  return std::nullopt;
}

std::optional<std::pair<
  size_t /* the index of interpolated PathPoint*/, size_t /* the index of corresponding Polygon */>>
getFirstPointInsidePolygonsByFootprint(
  const std::vector<lanelet::CompoundPolygon3d> & polygons,
  const InterpolatedPathInfo & interpolated_path_info,
  const autoware_utils::LinearRing2d & footprint, const double vehicle_length)
{
  const auto & path_ip = interpolated_path_info.path;
  const auto [lane_start, lane_end] = interpolated_path_info.lane_id_interval.value();
  const size_t vehicle_length_idx = static_cast<size_t>(vehicle_length / interpolated_path_info.ds);
  const size_t start =
    static_cast<size_t>(std::max<int>(0, static_cast<int>(lane_start) - vehicle_length_idx));

  for (size_t i = start; i <= lane_end; ++i) {
    const auto & pose = path_ip.points.at(i).point.pose;
    const auto path_footprint =
      autoware_utils::transform_vector(footprint, autoware_utils::pose2transform(pose));
    for (size_t j = 0; j < polygons.size(); ++j) {
      const auto area_2d = lanelet::utils::to2D(polygons.at(j)).basicPolygon();
      const bool is_in_polygon = bg::intersects(area_2d, path_footprint);
      if (is_in_polygon) {
        return std::make_optional<std::pair<size_t, size_t>>(i, j);
      }
    }
  }
  return std::nullopt;
}

std::optional<size_t> getFirstPointInsidePolygon(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  const std::pair<size_t, size_t> lane_interval, const lanelet::CompoundPolygon3d & polygon,
  const bool search_forward)
{
  // NOTE: if first point is already inside the polygon, returns nullopt
  const auto polygon_2d = lanelet::utils::to2D(polygon);
  if (search_forward) {
    const auto & p0 = path.points.at(lane_interval.first).point.pose.position;
    if (bg::within(to_bg2d(p0), polygon_2d)) {
      return std::nullopt;
    }
    for (size_t i = lane_interval.first; i <= lane_interval.second; ++i) {
      const auto & p = path.points.at(i).point.pose.position;
      const auto is_in_lanelet = bg::within(to_bg2d(p), polygon_2d);
      if (is_in_lanelet) {
        return std::make_optional<size_t>(i);
      }
    }
  } else {
    const auto & p0 = path.points.at(lane_interval.second).point.pose.position;
    if (bg::within(to_bg2d(p0), polygon_2d)) {
      return std::nullopt;
    }
    for (size_t i = lane_interval.second; i >= lane_interval.first; --i) {
      const auto & p = path.points.at(i).point.pose.position;
      const auto is_in_lanelet = bg::within(to_bg2d(p), polygon_2d);
      if (is_in_lanelet) {
        return std::make_optional<size_t>(i);
      }
      if (i == 0) {
        break;
      }
    }
  }
  return std::nullopt;
}

void retrievePathsBackward(
  const std::vector<std::vector<bool>> & adjacency, const size_t src_index,
  const std::vector<size_t> & visited_indices, std::vector<std::vector<size_t>> & paths)
{
  const auto & next_indices = adjacency.at(src_index);
  const bool is_terminal =
    (std::find(next_indices.begin(), next_indices.end(), true) == next_indices.end());
  if (is_terminal) {
    std::vector<size_t> path(visited_indices.begin(), visited_indices.end());
    path.push_back(src_index);
    paths.emplace_back(std::move(path));
    return;
  }
  for (size_t next = 0; next < next_indices.size(); next++) {
    if (!next_indices.at(next)) {
      continue;
    }
    if (std::find(visited_indices.begin(), visited_indices.end(), next) != visited_indices.end()) {
      // loop detected
      std::vector<size_t> path(visited_indices.begin(), visited_indices.end());
      path.push_back(src_index);
      paths.emplace_back(std::move(path));
      continue;
    }
    auto new_visited_indices = visited_indices;
    new_visited_indices.push_back(src_index);
    retrievePathsBackward(adjacency, next, new_visited_indices, paths);
  }
  return;
}

std::pair<lanelet::ConstLanelets, std::vector<lanelet::ConstLanelets>>
mergeLaneletsByTopologicalSort(
  const lanelet::ConstLanelets & lanelets, const lanelet::ConstLanelets & terminal_lanelets,
  const lanelet::routing::RoutingGraphPtr routing_graph_ptr)
{
  std::set<lanelet::Id> lanelet_Ids;
  std::unordered_map<lanelet::Id, size_t> Id2ind;
  std::unordered_map<size_t, lanelet::Id> ind2Id;
  std::unordered_map<lanelet::Id, lanelet::ConstLanelet> Id2lanelet;
  for (const auto & lanelet : lanelets) {
    size_t ind = ind2Id.size();
    const auto Id = lanelet.id();
    lanelet_Ids.insert(Id);
    Id2ind[Id] = ind;
    ind2Id[ind] = Id;
    Id2lanelet[Id] = lanelet;
  }
  std::set<size_t> terminal_indices;
  for (const auto & terminal_lanelet : terminal_lanelets) {
    if (Id2ind.count(terminal_lanelet.id()) > 0) {
      terminal_indices.insert(Id2ind[terminal_lanelet.id()]);
    }
  }

  // create adjacency matrix
  const auto n_node = lanelets.size();
  std::vector<std::vector<bool>> adjacency(n_node);
  for (size_t dst = 0; dst < n_node; ++dst) {
    adjacency[dst].resize(n_node);
    for (size_t src = 0; src < n_node; ++src) {
      adjacency[dst][src] = false;
    }
  }
  // NOTE: this function aims to traverse the detection lanelet in the lane direction, so if lane B
  // follows lane A on the routing_graph, adj[A][B] = true
  for (const auto & lanelet : lanelets) {
    const auto & followings = routing_graph_ptr->following(lanelet);
    const auto src = lanelet.id();
    for (const auto & following : followings) {
      if (const auto dst = following.id(); lanelet_Ids.find(dst) != lanelet_Ids.end()) {
        adjacency[(Id2ind[dst])][(Id2ind[src])] = true;
      }
    }
  }

  std::unordered_map<size_t, std::vector<std::vector<size_t>>> branches;
  for (const auto & terminal_ind : terminal_indices) {
    std::vector<std::vector<size_t>> paths;
    std::vector<size_t> visited;
    retrievePathsBackward(adjacency, terminal_ind, visited, paths);
    branches[terminal_ind] = std::move(paths);
  }

  for (auto it = branches.begin(); it != branches.end(); it++) {
    auto & paths = it->second;
    for (auto & path : paths) {
      std::reverse(path.begin(), path.end());
    }
  }
  lanelet::ConstLanelets merged;
  std::vector<lanelet::ConstLanelets> originals;
  for (const auto & [ind, sub_branches] : branches) {
    if (sub_branches.size() == 0) {
      continue;
    }
    for (const auto & sub_indices : sub_branches) {
      lanelet::ConstLanelets to_be_merged;
      originals.push_back(lanelet::ConstLanelets({}));
      auto & original = originals.back();
      for (const auto & sub_ind : sub_indices) {
        to_be_merged.push_back(Id2lanelet[ind2Id[sub_ind]]);
        original.push_back(Id2lanelet[ind2Id[sub_ind]]);
      }
      merged.push_back(lanelet::utils::combineLaneletsShape(to_be_merged));
    }
  }
  return {merged, originals};
}

bool isOverTargetIndex(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, const size_t closest_idx,
  const geometry_msgs::msg::Pose & current_pose, const size_t target_idx)
{
  if (closest_idx == target_idx) {
    const geometry_msgs::msg::Pose target_pose = path.points.at(target_idx).point.pose;
    return planning_utils::isAheadOf(current_pose, target_pose);
  }
  return static_cast<bool>(closest_idx > target_idx);
}

std::optional<autoware_utils::Polygon2d> getIntersectionArea(
  lanelet::ConstLanelet assigned_lane, lanelet::LaneletMapConstPtr lanelet_map_ptr)
{
  const std::string area_id_str = assigned_lane.attributeOr("intersection_area", "else");
  if (area_id_str == "else") return std::nullopt;
  if (!std::atoi(area_id_str.c_str())) return std::nullopt;

  const lanelet::Id area_id = std::atoi(area_id_str.c_str());
  const auto polygon_opt = lanelet_map_ptr->polygonLayer.find(area_id);
  if (polygon_opt == lanelet_map_ptr->polygonLayer.end()) return std::nullopt;

  const auto poly_3d = lanelet_map_ptr->polygonLayer.get(area_id);
  Polygon2d poly{};
  for (const auto & p : poly_3d) poly.outer().emplace_back(p.x(), p.y());
  return std::make_optional(poly);
}

std::optional<InterpolatedPathInfo> generateInterpolatedPath(
  const lanelet::Id lane_id, const std::set<lanelet::Id> & associative_lane_ids,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & input_path, const double ds,
  const rclcpp::Logger logger)
{
  InterpolatedPathInfo interpolated_path_info;
  const int nero_mode = nero_geom::mode();
  if (nero_mode == 0) {
    if (!splineInterpolate(input_path, ds, interpolated_path_info.path, logger)) {
      return std::nullopt;
    }
  } else {
    // NERO_IX_GEOM_CACHE (trjrate-2): = splineInterpolate (behavior_velocity_planner_common: resamplePath(input, ds, false,
    // true, true, false), false below 2 points) through the exact replica
    if (input_path.points.size() < 2) {
      RCLCPP_DEBUG(logger, "Do not interpolate because path size is 1.");
      return std::nullopt;
    }
    nero_geom::stats().sp_calls++;
    bool reused = false;
    interpolated_path_info.path =
      nero_resample::resamplePathReuse(input_path, ds, false, true, true, &reused);
    if (reused) nero_geom::stats().sp_reused++;
    if (nero_mode == 2) {
      autoware_internal_planning_msgs::msg::PathWithLaneId ref;
      splineInterpolate(input_path, ds, ref, logger);
      if (!nero_resample::same_path(ref, interpolated_path_info.path)) nero_geom::stats().sp_mismatch++;
      interpolated_path_info.path = std::move(ref);
    }
  }
  interpolated_path_info.ds = ds;
  interpolated_path_info.lane_id = lane_id;
  interpolated_path_info.associative_lane_ids = associative_lane_ids;
  interpolated_path_info.lane_id_interval =
    findLaneIdsInterval(interpolated_path_info.path, associative_lane_ids);
  return interpolated_path_info;
}

geometry_msgs::msg::Pose getObjectPoseWithVelocityDirection(
  const autoware_perception_msgs::msg::PredictedObjectKinematics & obj_state)
{
  // ==========================================================================================
  // Nero c3: if the object moves (|v| > 0.5 m/s), use the heading of its velocity vector in the
  // map frame (yaw + atan2(vy, vx)). Tracked UNKNOWN convex-hull objects keep an identity
  // orientation (yaw = ego yaw) and move mostly in vy, so the stock "flip on sign of vx" gave a
  // crossing UNKNOWN car a heading ~86 deg off its lane. For vehicles (vy ~ 0) this equals the
  // stock result: atan2(0, vx>0) = 0, atan2(0, vx<0) = pi.
  // ==========================================================================================
  static constexpr double velocity_heading_min_speed = 0.5;  // [m/s]
  {
    const auto & v = obj_state.initial_twist_with_covariance.twist.linear;
    if (std::hypot(v.x, v.y) > velocity_heading_min_speed) {
      auto obj_pose = obj_state.initial_pose_with_covariance.pose;
      double yaw, pitch, roll;
      tf2::getEulerYPR(obj_pose.orientation, yaw, pitch, roll);
      tf2::Quaternion q;
      q.setRPY(roll, pitch, yaw + std::atan2(v.y, v.x));
      obj_pose.orientation = tf2::toMsg(q);
      return obj_pose;
    }
  }

  if (obj_state.initial_twist_with_covariance.twist.linear.x >= 0) {
    return obj_state.initial_pose_with_covariance.pose;
  }

  // When the object velocity is negative, invert orientation (yaw)
  auto obj_pose = obj_state.initial_pose_with_covariance.pose;
  double yaw, pitch, roll;
  tf2::getEulerYPR(obj_pose.orientation, yaw, pitch, roll);
  tf2::Quaternion inv_q;
  inv_q.setRPY(roll, pitch, yaw + M_PI);
  obj_pose.orientation = tf2::toMsg(inv_q);
  return obj_pose;
}

std::vector<lanelet::CompoundPolygon3d> getPolygon3dFromLanelets(
  const lanelet::ConstLanelets & ll_vec)
{
  std::vector<lanelet::CompoundPolygon3d> polys;
  for (auto && ll : ll_vec) {
    polys.push_back(ll.polygon3d());
  }
  return polys;
}

}  // namespace autoware::behavior_velocity_planner::util
