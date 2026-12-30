// Copyright 2021 Tier IV, Inc.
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

#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"

#include "autoware/behavior_path_lane_change_module/structs/data.hpp"
#include "autoware/behavior_path_lane_change_module/structs/path.hpp"
#include "autoware/behavior_path_planner_common/parameters.hpp"
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"
#include "autoware/behavior_path_planner_common/utils/path_shifter/path_shifter.hpp"
#include "autoware/behavior_path_planner_common/utils/traffic_light_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"
#include "autoware/object_recognition_utils/object_classification.hpp"
#include "autoware/object_recognition_utils/predicted_path_utils.hpp"
#include "autoware_utils/math/unit_conversion.hpp"

// for the geometry types
#include <autoware/motion_utils/trajectory/path_shift.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
// for the svg mapper
#include <autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp>
#include <autoware/motion_utils/trajectory/interpolation.hpp>
#include <autoware/motion_utils/trajectory/path_with_lane_id.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_frenet_planner/frenet_planner.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <autoware_vehicle_info_utils/vehicle_info.hpp>
#include <range/v3/action/remove_if.hpp>
#include <range/v3/algorithm.hpp>
#include <range/v3/numeric.hpp>
#include <range/v3/range/conversion.hpp>
#include <range/v3/view.hpp>
#include <rclcpp/rclcpp.hpp>

#include <boost/geometry/algorithms/buffer.hpp>
#include <boost/geometry/algorithms/detail/disjoint/interface.hpp>
#include <boost/geometry/io/svg/svg_mapper.hpp>
#include <boost/geometry/io/svg/write.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Point.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <tf2/utils.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace autoware::behavior_path_planner::utils::lane_change
{
using autoware::route_handler::RouteHandler;
using autoware_internal_planning_msgs::msg::PathWithLaneId;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_utils::LineString2d;
using autoware_utils::Point2d;
using autoware_utils::Polygon2d;
using behavior_path_planner::lane_change::PathType;
using geometry_msgs::msg::Pose;

using autoware_internal_planning_msgs::msg::PathPointWithLaneId;

rclcpp::Logger get_logger()
{
  constexpr const char * name{"lane_change.utils"};
  static rclcpp::Logger logger = rclcpp::get_logger(name);
  return logger;
}

bool is_mandatory_lane_change(const ModuleType lc_type)
{
  // Avoidance by lane change leaves the preferred lane for the one beside it. As a mandatory change
  // it would look for a lane toward the preferred lane and find none whenever the ego drives in it.
  return lc_type == LaneChangeModuleType::NORMAL;
}

void set_prepare_velocity(
  PathWithLaneId & prepare_segment, const double current_velocity, const double prepare_velocity)
{
  if (current_velocity >= prepare_velocity) {
    // deceleration
    prepare_segment.points.back().point.longitudinal_velocity_mps = std::min(
      prepare_segment.points.back().point.longitudinal_velocity_mps,
      static_cast<float>(prepare_velocity));
    return;
  }
  // acceleration
  for (auto & point : prepare_segment.points) {
    point.point.longitudinal_velocity_mps =
      std::min(point.point.longitudinal_velocity_mps, static_cast<float>(prepare_velocity));
  }
}

lanelet::ConstLanelets get_target_neighbor_lanes(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & current_lanes,
  const LaneChangeModuleType & type)
{
  lanelet::ConstLanelets neighbor_lanes;

  for (const auto & current_lane : current_lanes) {
    const auto mandatory_lane_change = is_mandatory_lane_change(type);
    if (route_handler.getNumLaneToPreferredLane(current_lane) != 0) {
      if (mandatory_lane_change) {
        neighbor_lanes.push_back(current_lane);
      }
    } else {
      if (!mandatory_lane_change) {
        neighbor_lanes.push_back(current_lane);
      }
    }
  }
  return neighbor_lanes;
}

bool path_footprint_exceeds_target_lane_bound(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & path, const VehicleInfo & ego_info,
  const LaneEdge & edge, const double margin)
{
  if (common_data_ptr->direction == Direction::NONE || path.points.empty()) {
    return false;
  }

  const bool is_left = common_data_ptr->direction == Direction::LEFT;

  for (const auto & path_point : path.points) {
    const auto & pose = path_point.point.pose;
    const auto front_vertex = getEgoFrontVertex(pose, ego_info, is_left);

    const auto sign = is_left ? -1.0 : 1.0;
    const auto dist_to_boundary = sign * edge.signed_distance(front_vertex);

    if (dist_to_boundary < margin) {
      RCLCPP_DEBUG(get_logger(), "Path footprint exceeds target lane boundary");
      return true;
    }
  }

  return false;
}

bool is_same_line(const lanelet::ConstLineString3d & a, const lanelet::ConstLineString3d & b)
{
  constexpr double tolerance = 0.2;  // [m]
  const auto is_near = [](const auto & p, const auto & q) {
    return std::hypot(p.x() - q.x(), p.y() - q.y()) < tolerance;
  };
  return a.size() > 1 && b.size() > 1 && is_near(a.front(), b.front()) &&
         is_near(a.back(), b.back());
}

std::vector<DrivableLanes> generateDrivableLanes(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & current_lanes,
  const lanelet::ConstLanelets & lane_change_lanes)
{
  size_t current_lc_idx = 0;
  std::vector<DrivableLanes> drivable_lanes(current_lanes.size());
  for (size_t i = 0; i < current_lanes.size(); ++i) {
    const auto & current_lane = current_lanes.at(i);
    drivable_lanes.at(i).left_lane = current_lane;
    drivable_lanes.at(i).right_lane = current_lane;

    const auto left_lane = route_handler.getLeftLanelet(current_lane, false, false);
    const auto right_lane = route_handler.getRightLanelet(current_lane, false, false);
    const auto pair_with = [&](const auto & is_left_lane, const auto & is_right_lane) {
      for (size_t lc_idx = current_lc_idx; lc_idx < lane_change_lanes.size(); ++lc_idx) {
        const auto & lc_lane = lane_change_lanes.at(lc_idx);
        if (lc_lane.id() == current_lane.id()) continue;
        const bool is_left = is_left_lane(lc_lane);
        if (!is_left && !is_right_lane(lc_lane)) continue;
        (is_left ? drivable_lanes.at(i).left_lane : drivable_lanes.at(i).right_lane) = lc_lane;
        current_lc_idx = lc_idx;
        return true;
      }
      return false;
    };
    const auto is_paired = pair_with(
      [&](const auto & lane) { return left_lane && lane.id() == left_lane->id(); },
      [&](const auto & lane) { return right_lane && lane.id() == right_lane->id(); });
    if (is_paired) continue;

    // On junction pieces the line between two lanes is drawn twice, so they are no routing
    // neighbors. Without the target lane the drivable area would end at the line the path crosses.
    pair_with(
      [&](const auto & lane) { return is_same_line(current_lane.leftBound(), lane.rightBound()); },
      [&](const auto & lane) { return is_same_line(current_lane.rightBound(), lane.leftBound()); });
  }

  for (size_t i = current_lc_idx + 1; i < lane_change_lanes.size(); ++i) {
    const auto & lc_lane = lane_change_lanes.at(i);
    DrivableLanes drivable_lane;
    drivable_lane.left_lane = lc_lane;
    drivable_lane.right_lane = lc_lane;
    drivable_lanes.push_back(drivable_lane);
  }

  return drivable_lanes;
}

double getLateralShift(const LaneChangePath & path)
{
  if (path.shifted_path.shift_length.empty()) {
    return 0.0;
  }

  const auto start_idx =
    std::min(path.info.shift_line.start_idx, path.shifted_path.shift_length.size() - 1);
  const auto end_idx =
    std::min(path.info.shift_line.end_idx, path.shifted_path.shift_length.size() - 1);

  return path.shifted_path.shift_length.at(end_idx) - path.shifted_path.shift_length.at(start_idx);
}

std::vector<std::vector<int64_t>> get_sorted_lane_ids(const CommonDataPtr & common_data_ptr)
{
  const auto & current_lanes = common_data_ptr->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr->lanes_ptr->target;
  const auto & route_handler = *common_data_ptr->route_handler_ptr;
  const auto & current_pose = common_data_ptr->get_ego_pose();

  const auto rough_shift_length =
    lanelet::utils::getArcCoordinates(target_lanes, current_pose).distance;

  std::vector<std::vector<int64_t>> sorted_lane_ids{};
  sorted_lane_ids.reserve(target_lanes.size());
  const auto get_sorted_lane_ids = [&](const lanelet::ConstLanelet & target_lane) {
    const auto routing_graph_ptr = route_handler.getRoutingGraphPtr();
    lanelet::ConstLanelet lane;
    if (rough_shift_length < 0.0) {
      // lane change to the left, so i wan to take the lane right to target
      const auto has_target_right = routing_graph_ptr->right(target_lane);
      if (has_target_right) {
        lane = *has_target_right;
      }
    } else if (rough_shift_length > 0.0) {
      const auto has_target_left = routing_graph_ptr->left(target_lane);
      if (has_target_left) {
        lane = *has_target_left;
      }
    } else {
      lane = target_lane;
    }

    const auto find_same_id = std::find_if(
      current_lanes.cbegin(), current_lanes.cend(),
      [&lane](const lanelet::ConstLanelet & orig) { return orig.id() == lane.id(); });

    if (find_same_id == current_lanes.cend()) {
      return std::vector{target_lane.id()};
    }

    // In driving order, not by number: the velocity planner takes the lanes from the first id
    // onward. With the target lane first its speed bumps and stop lines drop out until the change
    // is done.
    return std::vector{find_same_id->id(), target_lane.id()};
  };

  std::transform(
    target_lanes.cbegin(), target_lanes.cend(), std::back_inserter(sorted_lane_ids),
    get_sorted_lane_ids);

  return sorted_lane_ids;
}

std::vector<int64_t> replace_with_sorted_ids(
  const std::vector<int64_t> & current_lane_ids,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids, std::vector<int64_t> & prev_lane_ids,
  std::vector<int64_t> & prev_sorted_lane_ids)
{
  if (current_lane_ids == prev_lane_ids) {
    return prev_sorted_lane_ids;
  }

  for (const auto original_id : current_lane_ids) {
    for (const auto & sorted_id : sorted_lane_ids) {
      if (std::find(sorted_id.cbegin(), sorted_id.cend(), original_id) != sorted_id.cend()) {
        prev_lane_ids = current_lane_ids;
        prev_sorted_lane_ids = sorted_id;
        return prev_sorted_lane_ids;
      }
    }
  }

  return current_lane_ids;
}

CandidateOutput assignToCandidate(
  const LaneChangePath & lane_change_path, const Point & ego_position)
{
  CandidateOutput candidate_output;
  candidate_output.path_candidate = lane_change_path.path;
  candidate_output.lateral_shift = utils::lane_change::getLateralShift(lane_change_path);
  candidate_output.start_distance_to_path_change = nero_mu::calcSignedArcLength(
    lane_change_path.path.points, ego_position, lane_change_path.info.shift_line.start.position);
  candidate_output.finish_distance_to_path_change = nero_mu::calcSignedArcLength(
    lane_change_path.path.points, ego_position, lane_change_path.info.shift_line.end.position);

  return candidate_output;
}

std::optional<lanelet::ConstLanelet> get_lane_change_target_lane(
  const CommonDataPtr & common_data_ptr, const lanelet::ConstLanelets & current_lanes)
{
  const auto direction = common_data_ptr->direction;
  const auto route_handler_ptr = common_data_ptr->route_handler_ptr;
  if (is_mandatory_lane_change(common_data_ptr->lc_type)) {
    return route_handler_ptr->getLaneChangeTarget(current_lanes, direction);
  }

  return route_handler_ptr->getLaneChangeTargetExceptPreferredLane(current_lanes, direction);
}

std::vector<PoseWithVelocityStamped> convert_to_predicted_path(
  const CommonDataPtr & common_data_ptr, const LaneChangePath & lane_change_path,
  const double lane_changing_acceleration)
{
  if (lane_change_path.path.points.empty()) {
    return {};
  }

  const auto & path = lane_change_path.path;
  const auto & vehicle_pose = common_data_ptr->get_ego_pose();
  const auto & bpp_param_ptr = common_data_ptr->bpp_param_ptr;
  const auto nearest_seg_idx = nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
    path.points, vehicle_pose, bpp_param_ptr->ego_nearest_dist_threshold,
    bpp_param_ptr->ego_nearest_yaw_threshold);

  const auto vehicle_pose_frenet =
    convertToFrenetPoint(path.points, vehicle_pose.position, nearest_seg_idx);

  const auto initial_velocity = common_data_ptr->get_ego_speed();
  const auto prepare_acc = lane_change_path.info.longitudinal_acceleration.prepare;
  const auto duration = lane_change_path.info.duration.sum();
  const auto prepare_time = lane_change_path.info.duration.prepare;
  const auto & lc_param_ptr = common_data_ptr->lc_param_ptr;
  const auto resolution = lc_param_ptr->safety.collision_check.prediction_time_resolution;
  std::vector<PoseWithVelocityStamped> predicted_path;
  predicted_path.reserve(static_cast<size_t>(std::ceil(duration / resolution)));

  // prepare segment
  for (double t = 0.0; t < prepare_time; t += resolution) {
    const auto velocity =
      std::clamp(initial_velocity + prepare_acc * t, 0.0, lane_change_path.info.velocity.prepare);
    const auto length = initial_velocity * t + 0.5 * prepare_acc * t * t;
    const auto pose = autoware::motion_utils::calcInterpolatedPose(
      path.points, vehicle_pose_frenet.length + length);
    predicted_path.emplace_back(t, pose, velocity);
  }

  // lane changing segment
  const auto lane_changing_velocity = std::clamp(
    initial_velocity + prepare_acc * prepare_time, 0.0, lane_change_path.info.velocity.prepare);
  const auto offset =
    initial_velocity * prepare_time + 0.5 * prepare_acc * prepare_time * prepare_time;

  for (double t = prepare_time; t < duration; t += resolution) {
    const auto delta_t = t - prepare_time;
    const auto velocity = std::clamp(
      lane_changing_velocity + lane_changing_acceleration * delta_t, 0.0,
      lane_change_path.info.velocity.lane_changing);
    const auto length = lane_changing_velocity * delta_t +
                        0.5 * lane_changing_acceleration * delta_t * delta_t + offset;
    const auto pose = autoware::motion_utils::calcInterpolatedPose(
      path.points, vehicle_pose_frenet.length + length);

    predicted_path.emplace_back(t, pose, velocity);
  }

  return predicted_path;
}

/// The approved path at the measured acceleration of the ego (upstream #11360).
std::vector<PoseWithVelocityStamped> convert_to_predicted_path(
  const CommonDataPtr & common_data_ptr, const LaneChangePath & lane_change_path)
{
  if (lane_change_path.path.points.empty()) {
    return {};
  }

  const auto & path = lane_change_path.path;
  const auto & vehicle_pose = common_data_ptr->get_ego_pose();
  const auto & bpp_param_ptr = common_data_ptr->bpp_param_ptr;
  const auto calc_arc_length = [&](const geometry_msgs::msg::Pose & pose) {
    const auto nearest_seg_idx = nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
      path.points, pose, bpp_param_ptr->ego_nearest_dist_threshold,
      bpp_param_ptr->ego_nearest_yaw_threshold);
    return convertToFrenetPoint(path.points, pose.position, nearest_seg_idx).length;
  };
  const auto ego_arc_length = calc_arc_length(vehicle_pose);

  const auto & lc_start = lane_change_path.info.lane_changing_start;
  const auto lc_start_arc_length = calc_arc_length(lc_start);

  const auto & lc_end = lane_change_path.info.lane_changing_end;
  const auto lc_end_arc_length = calc_arc_length(lc_end);

  const auto initial_velocity = common_data_ptr->get_ego_speed();
  const auto duration = lane_change_path.info.duration.sum();
  const auto & lc_param_ptr = common_data_ptr->lc_param_ptr;
  const auto resolution = lc_param_ptr->safety.collision_check.prediction_time_resolution;
  std::vector<PoseWithVelocityStamped> predicted_path;
  predicted_path.reserve(static_cast<size_t>(std::ceil(duration / resolution)));
  const auto curr_acc = std::max(common_data_ptr->get_current_accel(), 0.0);

  // on the sideways part it may get as fast as the road and the shape allow
  const auto min_speed = lc_param_ptr->trajectory.min_lane_changing_velocity;
  const auto & info = lane_change_path.info;
  const auto top_speed = std::max(
    {min_speed, info.velocity.lane_changing,
     std::min(info.speed_limit, common_data_ptr->transient_data.current_path_velocity)});
  const auto limited = [&](const double speed, const double arc_length) {
    return arc_length < lc_start_arc_length ? std::clamp(speed, 0.0, info.velocity.prepare)
                                            : std::clamp(speed, min_speed, top_speed);
  };

  auto arc_length = ego_arc_length;
  auto velocity = limited(initial_velocity, arc_length);
  for (double t = 0.0; t < duration; t += resolution) {
    const auto pose = autoware::motion_utils::calcInterpolatedPose(
      path.points, std::min(arc_length, lc_end_arc_length));
    predicted_path.emplace_back(t, pose, velocity);
    if (arc_length + std::numeric_limits<double>::epsilon() > lc_end_arc_length) break;
    const auto next = limited(velocity + curr_acc * resolution, arc_length);
    arc_length += 0.5 * (velocity + next) * resolution;
    velocity = next;
  }

  return predicted_path;
}

bool isParkedObject(
  const PathWithLaneId & path, const RouteHandler & route_handler,
  const ExtendedPredictedObject & object, const double object_check_min_road_shoulder_width,
  const double object_shiftable_ratio_threshold, const double static_object_velocity_threshold)
{
  // ============================================ <- most_left_lanelet.leftBound()
  // y              road shoulder
  // ^ ------------------------------------------
  // |   x                                +
  // +---> --- object closest lanelet --- o ----- <- object_closest_lanelet.centerline()
  //
  // --------------------------------------------
  // +: object position
  // o: nearest point on centerline

  const double object_vel_norm =
    std::hypot(object.initial_twist.linear.x, object.initial_twist.linear.y);
  if (object_vel_norm > static_object_velocity_threshold) {
    return false;
  }

  const auto & object_pose = object.initial_pose;
  const auto object_closest_index =
    autoware::motion_utils::findNearestIndex(path.points, object_pose.position);
  const auto object_closest_pose = path.points.at(object_closest_index).point.pose;

  lanelet::ConstLanelet closest_lanelet;
  if (!nero_mu::getClosestLaneletWithinRoute(
        route_handler, object_closest_pose, &closest_lanelet)) {
    return false;
  }

  const double lat_dist = nero_mu::calcLateralOffset(path.points, object_pose.position);
  const auto most_side_lanelet =
    lat_dist > 0.0 ? route_handler.getMostLeftLanelet(closest_lanelet, false, true)
                   : route_handler.getMostRightLanelet(closest_lanelet, false, true);
  const auto bound = lat_dist > 0.0 ? most_side_lanelet.leftBound2d().basicLineString()
                                    : most_side_lanelet.rightBound2d().basicLineString();
  const lanelet::Attribute lanelet_sub_type =
    most_side_lanelet.attribute(lanelet::AttributeName::Subtype);
  const auto center_to_bound_buffer =
    lanelet_sub_type.value() == "road_shoulder" ? 0.0 : object_check_min_road_shoulder_width;

  return isParkedObject(
    closest_lanelet, bound, object, center_to_bound_buffer, object_shiftable_ratio_threshold);
}

bool isParkedObject(
  const lanelet::ConstLanelet & closest_lanelet, const lanelet::BasicLineString2d & boundary,
  const ExtendedPredictedObject & object, const double buffer_to_bound,
  const double ratio_threshold)
{
  using lanelet::geometry::distance2d;

  const auto & obj_pose = object.initial_pose;
  const auto & obj_shape = object.shape;
  const auto obj_poly = autoware_utils::to_polygon2d(obj_pose, obj_shape);
  const auto obj_point = obj_pose.position;

  double max_dist_to_bound = std::numeric_limits<double>::lowest();
  double min_dist_to_bound = std::numeric_limits<double>::max();
  for (const auto & edge : obj_poly.outer()) {
    const auto ll_edge = lanelet::Point2d(lanelet::InvalId, edge.x(), edge.y());
    const auto dist = distance2d(boundary, ll_edge);
    max_dist_to_bound = std::max(dist, max_dist_to_bound);
    min_dist_to_bound = std::min(dist, min_dist_to_bound);
  }
  const double obj_width = std::max(max_dist_to_bound - min_dist_to_bound, 0.0);

  // distance from centerline to the boundary line with object width
  const auto centerline_pose = lanelet::utils::getClosestCenterPose(closest_lanelet, obj_point);
  const lanelet::BasicPoint3d centerline_point(
    centerline_pose.position.x, centerline_pose.position.y, centerline_pose.position.z);
  const double dist_bound_to_centerline =
    std::abs(distance2d(boundary, centerline_point)) - 0.5 * obj_width + buffer_to_bound;

  // distance from object point to centerline
  const auto centerline = closest_lanelet.centerline();
  const auto ll_obj_point = lanelet::Point2d(lanelet::InvalId, obj_point.x, obj_point.y);
  const double dist_obj_to_centerline = std::abs(distance2d(centerline, ll_obj_point));

  const double ratio = dist_obj_to_centerline / std::max(dist_bound_to_centerline, 1e-6);
  const double clamped_ratio = std::clamp(ratio, 0.0, 1.0);
  return clamped_ratio > ratio_threshold;
}

bool is_delay_lane_change(
  const CommonDataPtr & common_data_ptr, const LaneChangePath & lane_change_path,
  const ExtendedPredictedObjects & target_objects, CollisionCheckDebugMap & object_debug)
{
  const auto & current_lane_path = common_data_ptr->current_lanes_path;
  const auto & delay_lc_param = common_data_ptr->lc_param_ptr->delay;

  if (
    !delay_lc_param.enable || target_objects.empty() || lane_change_path.path.points.empty() ||
    current_lane_path.points.empty()) {
    return false;
  }

  const auto dist_to_end = common_data_ptr->transient_data.dist_to_terminal_end;
  const auto dist_buffer = common_data_ptr->transient_data.current_dist_buffer.min;
  auto is_near_end = [&dist_to_end, &dist_buffer](const ExtendedPredictedObject & obj) {
    const auto dist_obj_to_end = dist_to_end - obj.dist_from_ego;
    return dist_obj_to_end <= dist_buffer;
  };

  const auto ego_vel = common_data_ptr->get_ego_speed();
  const auto min_lon_acc = common_data_ptr->lc_param_ptr->trajectory.min_longitudinal_acc;
  const auto gap_threshold = std::abs((ego_vel * ego_vel) / (2 * min_lon_acc));
  auto is_sufficient_gap = [&gap_threshold](const auto & current_obj, const auto & next_obj) {
    const auto curr_obj_half_length = current_obj.shape.dimensions.x;
    const auto next_obj_half_length = next_obj.shape.dimensions.x;
    const auto dist_current_to_next = next_obj.dist_from_ego - current_obj.dist_from_ego;
    const auto gap_length = dist_current_to_next - curr_obj_half_length - next_obj_half_length;
    return gap_length > gap_threshold;
  };

  for (auto it = target_objects.begin(); it < target_objects.end(); ++it) {
    if (is_near_end(*it)) break;

    if (it->dist_from_ego < lane_change_path.info.length.lane_changing) continue;

    if (
      delay_lc_param.check_only_parked_vehicle &&
      !isParkedObject(
        lane_change_path.path, *common_data_ptr->route_handler_ptr, *it,
        delay_lc_param.min_road_shoulder_width, delay_lc_param.th_parked_vehicle_shift_ratio)) {
      continue;
    }

    auto next_it = std::next(it);
    if (next_it == target_objects.end() || is_sufficient_gap(*it, *next_it)) {
      auto debug = utils::path_safety_checker::createObjectDebug(*it);
      debug.second.unsafe_reason = "delay lane change";
      utils::path_safety_checker::updateCollisionCheckDebugMap(object_debug, debug, false);
      return true;
    }
  }

  return false;
}

lanelet::BasicPolygon2d create_polygon(
  const lanelet::ConstLanelets & lanes, const double start_dist, const double end_dist)
{
  if (lanes.empty()) {
    return {};
  }

  const auto polygon_3d = lanelet::utils::getPolygonFromArcLength(lanes, start_dist, end_dist);
  return lanelet::utils::to2D(polygon_3d).basicPolygon();
}

ExtendedPredictedObject without_predicted_outlines(
  const PredictedObject & object, const LaneChangeParameters & lane_change_parameters)
{
  ExtendedPredictedObject extended_object(object);

  const auto & time_resolution =
    lane_change_parameters.safety.collision_check.prediction_time_resolution;
  const double obj_vel_norm =
    std::hypot(extended_object.initial_twist.linear.x, extended_object.initial_twist.linear.y);

  extended_object.predicted_paths.resize(object.kinematics.predicted_paths.size());
  for (size_t i = 0; i < object.kinematics.predicted_paths.size(); ++i) {
    const auto & path = object.kinematics.predicted_paths.at(i);
    const double end_time =
      rclcpp::Duration(path.time_step).seconds() * static_cast<double>(path.path.size() - 1);
    extended_object.predicted_paths.at(i).confidence = path.confidence;

    // create path
    for (double t = 0.0; t < end_time + std::numeric_limits<double>::epsilon();
         t += time_resolution) {
      const auto obj_pose = autoware::object_recognition_utils::calcInterpolatedPose(path, t);
      if (obj_pose) {
        extended_object.predicted_paths.at(i).path.emplace_back(
          t, *obj_pose, obj_vel_norm, Polygon2d{});
      }
    }
  }

  return extended_object;
}

std::vector<double> lengths_ahead(
  const std::vector<PathPointWithLaneId> & points, const geometry_msgs::msg::Point & position,
  const size_t first)
{
  namespace mu = autoware::motion_utils;
  const auto segment = mu::findNearestSegmentIndex(points, position);
  const double offset = mu::calcLongitudinalOffsetToSegment(points, segment, position);
  double length = mu::calcSignedArcLength(points, segment, first);
  std::vector<double> lengths;
  lengths.reserve(points.size() - first);
  for (size_t i = first; i < points.size(); ++i) {
    if (i > first) length += autoware_utils::calc_distance2d(points.at(i - 1), points.at(i));
    lengths.push_back(length - offset);
  }
  return lengths;
}

void add_predicted_outlines(ExtendedPredictedObject & object)
{
  for (auto & predicted : object.predicted_paths) {
    for (auto & point : predicted.path) {
      point.poly = autoware_utils::to_polygon2d(point.pose, object.shape);
    }
  }
}

ExtendedPredictedObject transform(
  const PredictedObject & object, const LaneChangeParameters & lane_change_parameters)
{
  auto extended_object = without_predicted_outlines(object, lane_change_parameters);
  add_predicted_outlines(extended_object);
  return extended_object;
}

bool is_collided_polygons_in_lanelet(
  const std::vector<Polygon2d> & collided_polygons, const lanelet::BasicPolygon2d & lanes_polygon)
{
  const auto is_in_lanes = [&](const auto & collided_polygon) {
    return !lanes_polygon.empty() && !boost::geometry::disjoint(collided_polygon, lanes_polygon);
  };

  return std::any_of(collided_polygons.begin(), collided_polygons.end(), is_in_lanes);
}

lanelet::ConstLanelets generateExpandedLanelets(
  const lanelet::ConstLanelets & lanes, const Direction direction, const double left_offset,
  const double right_offset)
{
  const auto left_extend_offset = (direction == Direction::LEFT) ? left_offset : 0.0;
  const auto right_extend_offset = (direction == Direction::RIGHT) ? -right_offset : 0.0;
  return lanelet::utils::getExpandedLanelets(lanes, left_extend_offset, right_extend_offset);
}

rclcpp::Logger getLogger(const std::string & type)
{
  return rclcpp::get_logger("lane_change").get_child(type);
}

Polygon2d get_ego_footprint(const Pose & ego_pose, const VehicleInfo & ego_info)
{
  const auto base_to_front = ego_info.max_longitudinal_offset_m;
  const auto base_to_rear = ego_info.rear_overhang_m;
  const auto width = ego_info.vehicle_width_m;

  return autoware_utils::to_footprint(ego_pose, base_to_front, base_to_rear, width);
}

Point getEgoFrontVertex(
  const Pose & ego_pose, const autoware::vehicle_info_utils::VehicleInfo & ego_info, bool left)
{
  const double lon_offset = ego_info.wheel_base_m + ego_info.front_overhang_m;
  const double lat_offset = 0.5 * (left ? ego_info.vehicle_width_m : -ego_info.vehicle_width_m);
  return autoware_utils::calc_offset_pose(ego_pose, lon_offset, lat_offset, 0.0).position;
}

bool is_within_intersection(
  const std::shared_ptr<RouteHandler> & route_handler, const lanelet::ConstLanelet & lanelet,
  const Polygon2d & polygon)
{
  const std::string id = lanelet.attributeOr("intersection_area", "else");
  if (id == "else" || !std::atoi(id.c_str())) {
    return false;
  }

  if (!route_handler || !route_handler->getLaneletMapPtr()) {
    return false;
  }

  const auto & polygon_layer = route_handler->getLaneletMapPtr()->polygonLayer;
  const auto lanelet_polygon_opt = polygon_layer.find(std::atoi(id.c_str()));
  if (lanelet_polygon_opt == polygon_layer.end()) {
    return false;
  }
  const auto & lanelet_polygon = *lanelet_polygon_opt;

  return boost::geometry::within(
    polygon, utils::toPolygon2d(lanelet::utils::to2D(lanelet_polygon.basicPolygon())));
}

bool is_within_turn_direction_lanes(
  const lanelet::ConstLanelet & lanelet, const Polygon2d & polygon)
{
  const std::string turn_direction = lanelet.attributeOr("turn_direction", "else");
  if (turn_direction == "else" || turn_direction == "straight") {
    return false;
  }

  return !boost::geometry::disjoint(
    polygon, utils::toPolygon2d(lanelet::utils::to2D(lanelet.polygon2d().basicPolygon())));
}

LanesPolygon create_lanes_polygon(const CommonDataPtr & common_data_ptr)
{
  const auto & lanes = common_data_ptr->lanes_ptr;
  LanesPolygon lanes_polygon;

  lanes_polygon.current =
    utils::lane_change::create_polygon(lanes->current, 0.0, std::numeric_limits<double>::max());

  lanes_polygon.target =
    utils::lane_change::create_polygon(lanes->target, 0.0, std::numeric_limits<double>::max());

  const auto & params = common_data_ptr->lc_param_ptr->safety;
  const auto expanded_target_lanes = utils::lane_change::generateExpandedLanelets(
    lanes->target, common_data_ptr->direction, params.lane_expansion_left_offset,
    params.lane_expansion_right_offset);
  lanes_polygon.expanded_target = utils::lane_change::create_polygon(
    expanded_target_lanes, 0.0, std::numeric_limits<double>::max());

  lanes_polygon.target_neighbor = utils::lane_change::create_polygon(
    lanes->target_neighbor, 0.0, std::numeric_limits<double>::max());

  lanes_polygon.preceding_target.reserve(lanes->preceding_target.size());
  for (const auto & preceding_lane : lanes->preceding_target) {
    auto lane_polygon =
      utils::lane_change::create_polygon(preceding_lane, 0.0, std::numeric_limits<double>::max());

    if (!lane_polygon.empty()) {
      lanes_polygon.preceding_target.push_back(lane_polygon);
    }
  }
  return lanes_polygon;
}

bool is_same_lane_with_prev_iteration(
  const CommonDataPtr & common_data_ptr, const lanelet::ConstLanelets & current_lanes,
  const lanelet::ConstLanelets & target_lanes)
{
  if (current_lanes.empty() || target_lanes.empty()) {
    return false;
  }
  const auto & prev_current_lanes = common_data_ptr->lanes_ptr->current;
  const auto & prev_target_lanes = common_data_ptr->lanes_ptr->target;
  if (prev_current_lanes.empty() || prev_target_lanes.empty()) {
    return false;
  }

  if (
    (prev_current_lanes.front().id() != current_lanes.front().id()) ||
    (prev_current_lanes.back().id() != current_lanes.back().id())) {
    return false;
  }
  return (prev_target_lanes.front().id() == target_lanes.front().id()) &&
         (prev_target_lanes.back().id() == target_lanes.back().id());
}

MinMaxValue calc_polygon_dist_range_from_terminal_end(
  const PathWithLaneId & path, const Polygon2d & polygon)
{
  MinMaxValue dist_from_terminal_end;

  const auto & vertices = polygon.outer();
  if (path.points.empty() || vertices.empty()) {
    return {};
  }

  dist_from_terminal_end.max = -std::numeric_limits<double>::infinity();
  dist_from_terminal_end.min = std::numeric_limits<double>::infinity();

  for (const auto & vertex : vertices) {
    const auto vertex_pt = autoware_utils::create_point(vertex.x(), vertex.y(), 0.0);
    const auto dist_to_end =
      nero_mu::calcSignedArcLength(path.points, vertex_pt, path.points.back().point.pose.position);
    dist_from_terminal_end.min = std::min(dist_to_end, dist_from_terminal_end.min);
    dist_from_terminal_end.max = std::max(dist_to_end, dist_from_terminal_end.max);
  }

  return dist_from_terminal_end;
}

EgoObjectProximity calc_ego_object_proximity(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & path,
  const ExtendedPredictedObject & object)
{
  const auto & ego_info = common_data_ptr->bpp_param_ptr->vehicle_info;
  const auto lon_dev = std::max(
    ego_info.max_longitudinal_offset_m + ego_info.rear_overhang_m, object.shape.dimensions.x);

  // we don't always have to check the distance accurately.
  EgoObjectProximity ego_obj_proximity;
  if (std::abs(object.dist_from_ego) > lon_dev) {
    ego_obj_proximity.is_ahead_of_ego = object.dist_from_ego >= 0.0;
    return ego_obj_proximity;
  }

  ego_obj_proximity.ego_dist_to_terminal_end =
    common_data_ptr->transient_data.ego_to_terminal_end_proximity;
  ego_obj_proximity.object_dist_to_terminal_end =
    calc_polygon_dist_range_from_terminal_end(path, object.initial_polygon);

  if (ego_obj_proximity.ego_dist_to_terminal_end && ego_obj_proximity.object_dist_to_terminal_end) {
    ego_obj_proximity.is_ahead_of_ego =
      (ego_obj_proximity.ego_dist_to_terminal_end->min >=
       ego_obj_proximity.object_dist_to_terminal_end->max);
  }

  return ego_obj_proximity;
}

bool is_vehicle(const PredictedObject & object)
{
  const auto label = autoware::object_recognition_utils::getHighestProbLabel(object.classification);
  return label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
         label == ObjectClassification::BUS || label == ObjectClassification::TRAILER ||
         label == ObjectClassification::MOTORCYCLE;
}

std::vector<behavior_path_planner::lane_change::decision::Point> corners_on_map(
  const PredictedObject & object)
{
  const auto polygon = autoware_utils::to_polygon2d(object);
  std::vector<behavior_path_planner::lane_change::decision::Point> corners;
  for (const auto & corner : polygon.outer()) corners.push_back({corner.x(), corner.y()});
  if (!corners.empty()) corners.pop_back();  // the ring is closed
  return corners;
}

bool is_moving_object(const CommonDataPtr & common_data_ptr, const ExtendedPredictedObject & object)
{
  return object.initial_twist.linear.x >
         common_data_ptr->lc_param_ptr->safety.th_stopped_object_velocity;
}

bool is_before_terminal(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & path,
  const ExtendedPredictedObject & object)
{
  const auto & route_handler_ptr = common_data_ptr->route_handler_ptr;
  const auto & lanes_ptr = common_data_ptr->lanes_ptr;
  const auto terminal_position = (lanes_ptr->current_lane_in_goal_section)
                                   ? route_handler_ptr->getGoalPose().position
                                   : path.points.back().point.pose.position;
  double current_max_dist = std::numeric_limits<double>::lowest();

  const auto & obj_position = object.initial_pose.position;
  const auto dist_to_base_link =
    nero_mu::calcSignedArcLength(path.points, obj_position, terminal_position);
  // we don't always have to check the distance accurately.
  if (std::abs(dist_to_base_link) > object.shape.dimensions.x) {
    return dist_to_base_link >= 0.0;
  }

  for (const auto & polygon_p : object.initial_polygon.outer()) {
    const auto obj_p = autoware_utils::create_point(polygon_p.x(), polygon_p.y(), 0.0);
    const auto dist_obj_to_terminal =
      nero_mu::calcSignedArcLength(path.points, obj_p, terminal_position);
    current_max_dist = std::max(dist_obj_to_terminal, current_max_dist);
  }
  return current_max_dist >= 0.0;
}

double calc_angle_to_lanelet_segment(const lanelet::ConstLanelets & lanelets, const Pose & pose)
{
  lanelet::ConstLanelet closest_lanelet;

  if (!lanelet::utils::query::getClosestLanelet(lanelets, pose, &closest_lanelet)) {
    return autoware_utils::deg2rad(180);
  }
  const auto closest_pose = lanelet::utils::getClosestCenterPose(closest_lanelet, pose.position);
  return std::abs(autoware_utils::calc_yaw_deviation(closest_pose, pose));
}

double get_distance_to_next_regulatory_element(
  const CommonDataPtr & common_data_ptr, const bool ignore_crosswalk,
  const bool ignore_intersection)
{
  double distance = std::numeric_limits<double>::max();

  const auto current_pose = common_data_ptr->get_ego_pose();
  const auto & current_lanes = common_data_ptr->lanes_ptr->current;
  const auto & route_handler = *common_data_ptr->route_handler_ptr;
  const auto overall_graphs_ptr = route_handler.getOverallGraphPtr();

  if (!ignore_intersection && common_data_ptr->lc_param_ptr->regulate_on_intersection) {
    distance =
      std::min(distance, utils::getDistanceToNextIntersection(current_pose, current_lanes));
  }
  if (!ignore_crosswalk && common_data_ptr->lc_param_ptr->regulate_on_crosswalk) {
    distance = std::min(
      distance, utils::getDistanceToCrosswalk(current_pose, current_lanes, *overall_graphs_ptr));
  }
  if (common_data_ptr->lc_param_ptr->regulate_on_traffic_light) {
    distance = std::min(
      distance, utils::traffic_light::getDistanceToNextTrafficLight(current_pose, current_lanes));
  }

  return distance;
}

double get_min_dist_to_current_lanes_obj(
  const CommonDataPtr & common_data_ptr, const FilteredLanesObjects & filtered_objects,
  const double dist_to_target_lane_start, const PathWithLaneId & path)
{
  const auto & path_points = path.points;
  auto min_dist_to_obj = std::numeric_limits<double>::max();
  for (const auto & object : filtered_objects.current_lane) {
    // check if stationary
    const auto obj_v = std::abs(object.initial_twist.linear.x);
    if (obj_v > common_data_ptr->lc_param_ptr->th_stop_velocity) {
      continue;
    }

    // provide "estimation" based on size of object
    const auto dist_to_obj =
      motion_utils::calcSignedArcLength(
        path_points, path_points.front().point.pose.position, object.initial_pose.position) -
      (object.shape.dimensions.x / 2);

    if (dist_to_obj < dist_to_target_lane_start) {
      continue;
    }

    // check if object is on ego path
    const auto obj_half_width = object.shape.dimensions.y / 2;
    const auto obj_lat_dist_to_path =
      std::abs(motion_utils::calcLateralOffset(path_points, object.initial_pose.position)) -
      obj_half_width;
    if (obj_lat_dist_to_path > (common_data_ptr->bpp_param_ptr->vehicle_width / 2)) {
      continue;
    }

    min_dist_to_obj = std::min(min_dist_to_obj, dist_to_obj);
    break;
  }
  return min_dist_to_obj;
}

bool has_blocking_target_object(
  const TargetLaneLeadingObjects & target_leading_objects, const double stop_arc_length,
  const PathWithLaneId & path)
{
  return ranges::any_of(target_leading_objects.stopped, [&](const auto & object) {
    const auto arc_length_to_target_lane_obj = motion_utils::calcSignedArcLength(
      path.points, path.points.front().point.pose.position, object.initial_pose.position);
    const auto width_margin = object.shape.dimensions.x / 2;
    return (arc_length_to_target_lane_obj - width_margin) >= stop_arc_length;
  });
}

bool has_passed_intersection_turn_direction(const CommonDataPtr & common_data_ptr)
{
  const auto & transient_data = common_data_ptr->transient_data;
  if (transient_data.in_intersection && transient_data.in_turn_direction_lane) {
    return false;
  }

  return transient_data.dist_from_prev_intersection >
         common_data_ptr->lc_param_ptr->backward_length_from_intersection;
}

std::vector<LineString2d> get_line_string_paths(const ExtendedPredictedObject & object)
{
  const auto to_linestring_2d = [](const auto & predicted_path) -> LineString2d {
    LineString2d line_string;
    const auto & path = predicted_path.path;
    line_string.reserve(path.size());
    for (const auto & path_point : path) {
      const auto point = autoware_utils::from_msg(path_point.pose.position).to_2d();
      line_string.push_back(point);
    }

    return line_string;
  };

  return object.predicted_paths | ranges::views::transform(to_linestring_2d) |
         ranges::to<std::vector>();
}

bool has_overtaking_turn_lane_object(
  const CommonDataPtr & common_data_ptr, const ExtendedPredictedObjects & trailing_objects)
{
  // Note: This situation is only applicable if the ego is in a turn lane.
  if (has_passed_intersection_turn_direction(common_data_ptr)) {
    return false;
  }

  const auto is_object_overlap_with_target = [&](const auto & object) {
    // to compensate for perception issue, or if object is from behind ego, and tries to overtake,
    // but stop all of sudden
    if (!boost::geometry::disjoint(
          object.initial_polygon, common_data_ptr->lanes_polygon_ptr->current)) {
      return true;
    }

    return object_path_overlaps_lanes(object, common_data_ptr->lanes_polygon_ptr->target);
  };

  return std::any_of(
    trailing_objects.begin(), trailing_objects.end(), is_object_overlap_with_target);
}

double depth_in_lanes(
  const autoware_utils::Polygon2d & object, const lanelet::BasicPolygon2d & lanes)
{
  if (lanes.size() < 3) return 0.0;
  lanelet::BasicLineString2d outline(lanes.begin(), lanes.end());
  outline.push_back(lanes.front());
  double depth = 0.0;
  for (const auto & corner : object.outer()) {
    const lanelet::BasicPoint2d point(corner.x(), corner.y());
    if (boost::geometry::within(point, lanes)) {
      depth = std::max(depth, static_cast<double>(boost::geometry::distance(point, outline)));
    }
  }
  return depth;
}

bool filter_target_lane_objects(
  const CommonDataPtr & common_data_ptr, const ExtendedPredictedObject & object,
  const double dist_ego_to_current_lanes_center, const bool ahead_of_ego,
  const bool before_terminal, TargetLaneLeadingObjects & leading_objects,
  ExtendedPredictedObjects & trailing_objects, const bool overlapping_with_ego)
{
  using behavior_path_planner::utils::path_safety_checker::filter::is_vehicle;
  using behavior_path_planner::utils::path_safety_checker::filter::velocity_filter;
  const auto & current_lanes = common_data_ptr->lanes_ptr->current;
  const auto & vehicle_width = common_data_ptr->bpp_param_ptr->vehicle_info.vehicle_width_m;
  const auto & lanes_polygon = *common_data_ptr->lanes_polygon_ptr;
  const auto stopped_obj_vel_th = common_data_ptr->lc_param_ptr->safety.th_stopped_object_velocity;

  const auto is_lateral_far = std::invoke([&]() -> bool {
    const auto dist_object_to_current_lanes_center =
      lanelet::utils::getLateralDistanceToClosestLanelet(current_lanes, object.initial_pose);
    const auto lateral = dist_object_to_current_lanes_center - dist_ego_to_current_lanes_center;
    return std::abs(lateral) > (vehicle_width / 2);
  });

  const auto is_stopped = velocity_filter(
    object.initial_twist, -std::numeric_limits<double>::epsilon(), stopped_obj_vel_th);
  if (is_lateral_far && before_terminal) {
    const auto overlapping_with_target_lanes =
      !boost::geometry::disjoint(object.initial_polygon, lanes_polygon.target) ||
      (!is_stopped && is_vehicle(object.classification) &&
       object_path_overlaps_lanes(object, lanes_polygon.target));

    if (overlapping_with_target_lanes) {
      if ((!ahead_of_ego && !is_stopped) || overlapping_with_ego) {
        trailing_objects.push_back(object);
        return true;
      }

      if (ahead_of_ego) {
        // one that only reaches over the edge of the lane is no reason to pass it first
        constexpr double min_depth = 0.5;  // [m]
        if (
          is_stopped && depth_in_lanes(object.initial_polygon, lanes_polygon.target) < min_depth) {
          leading_objects.stopped_at_bound.push_back(object);
        } else if (is_stopped) {
          leading_objects.stopped.push_back(object);
        } else {
          leading_objects.moving.push_back(object);
        }
        return true;
      }
    }

    // Check if the object is positioned outside the lane boundary but still close to its edge.
    const auto in_expanded_target_lanes =
      !boost::geometry::disjoint(object.initial_polygon, lanes_polygon.expanded_target);

    if (in_expanded_target_lanes && is_stopped && ahead_of_ego) {
      leading_objects.stopped_at_bound.push_back(object);
      return true;
    }
  }

  const auto is_overlap_target_backward =
    ranges::any_of(lanes_polygon.preceding_target, [&](const auto & target_backward_polygon) {
      return !boost::geometry::disjoint(object.initial_polygon, target_backward_polygon);
    });

  // check if the object intersects with target backward lanes
  if (is_overlap_target_backward && !is_stopped) {
    trailing_objects.push_back(object);
    return true;
  }

  return false;
}

std::vector<lanelet::ConstLanelets> get_preceding_lanes(const CommonDataPtr & common_data_ptr)
{
  const auto & route_handler_ptr = common_data_ptr->route_handler_ptr;
  const auto & target_lanes = common_data_ptr->lanes_ptr->target;
  const auto & ego_pose = common_data_ptr->get_ego_pose();
  const auto backward_lane_length = common_data_ptr->lc_param_ptr->backward_lane_length;

  const auto preceding_lanes_list =
    utils::getPrecedingLanelets(*route_handler_ptr, target_lanes, ego_pose, backward_lane_length);

  const auto & current_lanes = common_data_ptr->lanes_ptr->current;
  std::unordered_set<lanelet::Id> current_lanes_id;
  for (const auto & lane : current_lanes) {
    current_lanes_id.insert(lane.id());
  }
  const auto is_overlapping = [&](const lanelet::ConstLanelet & lane) {
    return current_lanes_id.find(lane.id()) != current_lanes_id.end();
  };

  std::vector<lanelet::ConstLanelets> non_overlapping_lanes_vec;
  for (const auto & lanes : preceding_lanes_list) {
    auto lanes_reversed = lanes | ranges::views::reverse;
    auto overlapped_itr = ranges::find_if(lanes_reversed, is_overlapping);

    if (overlapped_itr == lanes_reversed.begin()) {
      continue;
    }

    // Lanes are not reversed by default. Avoid returning reversed lanes to prevent undefined
    // behavior.
    lanelet::ConstLanelets non_overlapping_lanes(overlapped_itr.base(), lanes.end());
    non_overlapping_lanes_vec.push_back(non_overlapping_lanes);
  }

  return non_overlapping_lanes_vec;
}

bool object_path_overlaps_lanes(
  const ExtendedPredictedObject & object, const lanelet::BasicPolygon2d & lanes_polygon)
{
  return ranges::any_of(get_line_string_paths(object), [&](const auto & path) {
    return !boost::geometry::disjoint(path, lanes_polygon);
  });
}

namespace
{
/// The robot does not reach the planned speeds faster than it can: same path, later.
void limit_to_launch_acceleration(
  std::vector<PoseWithVelocityStamped> & predicted_path, const double ego_speed)
{
  constexpr double launch_acceleration = 0.33;  // [m/s2]
  if (predicted_path.size() < 2) return;
  const auto planned = predicted_path;
  std::vector<double> stations(planned.size(), 0.0);
  for (size_t i = 1; i < planned.size(); ++i) {
    stations.at(i) = stations.at(i - 1) +
                     autoware_utils::calc_distance2d(planned.at(i - 1).pose, planned.at(i).pose);
  }
  double driven = 0.0;
  predicted_path.front().velocity = std::min(planned.front().velocity, std::max(ego_speed, 0.0));
  for (size_t i = 1; i < planned.size(); ++i) {
    const double reached =
      std::max(ego_speed, 0.0) + launch_acceleration * (planned.at(i).time - planned.front().time);
    predicted_path.at(i).velocity = std::min(planned.at(i).velocity, reached);
    const double duration = std::max(0.0, planned.at(i).time - planned.at(i - 1).time);
    driven += 0.5 * (predicted_path.at(i - 1).velocity + predicted_path.at(i).velocity) * duration;
    if (driven >= stations.at(i) - 1e-3) continue;
    const auto next = std::upper_bound(stations.begin(), stations.end(), driven) - stations.begin();
    const auto j = std::clamp<size_t>(static_cast<size_t>(next), 1, stations.size() - 1);
    const double segment = stations.at(j) - stations.at(j - 1);
    const double ratio = segment > 1e-6 ? (driven - stations.at(j - 1)) / segment : 0.0;
    predicted_path.at(i).pose = autoware_utils::calc_interpolated_pose(
      planned.at(j - 1).pose, planned.at(j).pose, ratio, false);
  }
}
}  // namespace

std::vector<std::vector<PoseWithVelocityStamped>> convert_to_predicted_paths(
  const CommonDataPtr & common_data_ptr, const LaneChangePath & lane_change_path,
  const size_t deceleration_sampling_num, const bool is_approved)
{
  static constexpr double floating_err_th{1e-3};
  const auto bpp_param = *common_data_ptr->bpp_param_ptr;
  const auto global_min_acc = bpp_param.min_acc;
  const auto lane_changing_acc = lane_change_path.info.longitudinal_acceleration.lane_changing;

  const auto min_acc = std::min(lane_changing_acc, global_min_acc);
  const auto sampling_num =
    std::abs(min_acc - lane_changing_acc) > floating_err_th ? deceleration_sampling_num : 1;
  const auto acc_resolution = (min_acc - lane_changing_acc) / static_cast<double>(sampling_num);

  const auto planned_path = [&](size_t n) {
    if (lane_change_path.type == PathType::FrenetPlanner) {
      return convert_to_predicted_path(
        common_data_ptr, lane_change_path.frenet_path, deceleration_sampling_num);
    }
    if (is_approved) {
      return utils::lane_change::convert_to_predicted_path(common_data_ptr, lane_change_path);
    }
    auto acc = lane_changing_acc + static_cast<double>(n) * acc_resolution;
    return utils::lane_change::convert_to_predicted_path(common_data_ptr, lane_change_path, acc);
  };
  const auto ego_predicted_path = [&](size_t n) {
    auto predicted_path = planned_path(n);
    limit_to_launch_acceleration(predicted_path, common_data_ptr->get_ego_speed());
    return predicted_path;
  };

  return ranges::views::iota(0UL, sampling_num) | ranges::views::transform(ego_predicted_path) |
         ranges::to<std::vector>();
}

std::vector<PoseWithVelocityStamped> convert_to_predicted_path(
  const CommonDataPtr & common_data_ptr, const lane_change::TrajectoryGroup & frenet_candidate,
  [[maybe_unused]] const size_t deceleration_sampling_num)
{
  const auto initial_velocity = common_data_ptr->get_ego_speed();
  const auto prepare_time = frenet_candidate.prepare_metric.duration;
  const auto resolution =
    common_data_ptr->lc_param_ptr->safety.collision_check.prediction_time_resolution;
  const auto prepare_acc = frenet_candidate.prepare_metric.sampled_lon_accel;
  std::vector<PoseWithVelocityStamped> predicted_path;
  const auto & path = frenet_candidate.start->prepare.points;
  const auto & vehicle_pose = common_data_ptr->get_ego_pose();
  const auto & bpp_param_ptr = common_data_ptr->bpp_param_ptr;
  const auto nearest_seg_idx = nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
    path, vehicle_pose, bpp_param_ptr->ego_nearest_dist_threshold,
    bpp_param_ptr->ego_nearest_yaw_threshold);

  const auto vehicle_pose_frenet =
    convertToFrenetPoint(path, vehicle_pose.position, nearest_seg_idx);

  for (double t = 0.0; t < prepare_time; t += resolution) {
    const auto velocity =
      std::clamp(initial_velocity + prepare_acc * t, 0.0, frenet_candidate.prepare_metric.velocity);
    const auto length = initial_velocity * t + 0.5 * prepare_acc * t * t;
    const auto pose =
      autoware::motion_utils::calcInterpolatedPose(path, vehicle_pose_frenet.length + length);
    predicted_path.emplace_back(t, pose, velocity);
  }

  const auto & poses = frenet_candidate.lane_changing.poses;
  const auto & velocities = frenet_candidate.lane_changing.longitudinal_velocities;
  const auto & times = frenet_candidate.lane_changing.times;

  for (const auto [t, pose, velocity] :
       ranges::views::zip(times, poses, velocities) | ranges::views::drop(1)) {
    predicted_path.emplace_back(prepare_time + t, pose, velocity);
  }

  return predicted_path;
}

bool is_valid_start_point(const lane_change::CommonDataPtr & common_data_ptr, const Pose & pose)
{
  const lanelet::BasicPoint2d lc_start_point(pose.position.x, pose.position.y);

  const auto & target_neighbor_poly = common_data_ptr->lanes_polygon_ptr->target_neighbor;
  const auto & target_lane_poly = common_data_ptr->lanes_polygon_ptr->target;

  // Check the target lane because the previous approved path might be shifted by avoidance module
  return boost::geometry::covered_by(lc_start_point, target_neighbor_poly) ||
         boost::geometry::covered_by(lc_start_point, target_lane_poly);
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
