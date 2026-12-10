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
#include "autoware/behavior_path_lane_change_module/utils/nero_geom_fast.hpp"  // NERO_LC_GEOM_FAST (gapperf_1117)
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"  // NERO_BPP_PROJ_FAST

#include "autoware/behavior_path_lane_change_module/structs/data.hpp"
#include "autoware/behavior_path_lane_change_module/structs/path.hpp"
#include "autoware/behavior_path_planner_common/parameters.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"
#include "autoware/behavior_path_planner_common/utils/path_shifter/path_shifter.hpp"
#include "autoware/behavior_path_planner_common/utils/traffic_light_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"
#include "autoware/object_recognition_utils/predicted_path_utils.hpp"
#include "autoware_utils/math/unit_conversion.hpp"
#include "autoware_utils/math/normalization.hpp"  // NERO_LC_NEXT_LANE_SLOW (mainlc-27)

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

#include <chrono>
#include <deque>
#include <unordered_map>
#include <cstring>
#include <cstdlib>

#include <boost/geometry/algorithms/buffer.hpp>
#include <boost/geometry/algorithms/distance.hpp>
#include <boost/geometry/algorithms/within.hpp>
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
#include <cstdlib>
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
  // NERO_ABLC_LANES=1 (mainlane 2026-11-11): avoidance_by_lane_change is NOT a route (mandatory) lane change. As one, its target
  // lane came from getLaneChangeTarget (toward the preferred lane), which is empty while ego drives in its preferred lane, i.e.
  // whenever it meets an object to pass: the module could never change lanes (sim: "path_cur 41680 -> tgt 0" with 41678 free).
  // Non-mandatory: the lane beside that is not toward the preferred lane (getLaneChangeTargetExceptPreferredLane), the
  // preferred current lane as the target neighbour. NORMAL lane changes unchanged; unset = upstream.
  static const bool nero_ablc_lanes = [] {
    const char * v = std::getenv("NERO_ABLC_LANES");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (nero_ablc_lanes && lc_type == LaneChangeModuleType::AVOIDANCE_BY_LANE_CHANGE) {
    return false;
  }
  return lc_type == LaneChangeModuleType::NORMAL ||
         lc_type == LaneChangeModuleType::AVOIDANCE_BY_LANE_CHANGE;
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
  const double margin)
{
  if (common_data_ptr->direction == Direction::NONE || path.points.empty()) {
    return false;
  }

  const auto & target_lanes = common_data_ptr->lanes_ptr->target;
  const bool is_left = common_data_ptr->direction == Direction::LEFT;

  // NERO_LC_GEOM_FAST (gapperf_1117, nero_geom_fast.hpp (a)): the combined bound + lanelet2's R-tree kept per (lanes, side)
  const int nero_gf = nero_geom_fast::mode();
  const auto nero_bound = nero_gf > 0 ? nero_geom_fast::bound(target_lanes, is_left) : nullptr;
  if (nero_gf > 0) {
    nero_geom_fast::stats().bound_calls++;
    nero_geom_fast::maybe_print();
  }
  const auto combined_target_lane =
    nero_gf == 1 ? lanelet::ConstLanelet{} : lanelet::utils::combineLaneletsShape(target_lanes);

  for (const auto & path_point : path.points) {
    const auto & pose = path_point.point.pose;
    const auto front_vertex = getEgoFrontVertex(pose, ego_info, is_left);

    const auto sign = is_left ? -1.0 : 1.0;
    double dist_to_boundary = 0.0;
    if (nero_gf == 0) {
      dist_to_boundary =
        sign * utils::getSignedDistanceFromLaneBoundary(combined_target_lane, front_vertex, is_left);
    } else {
      nero_geom_fast::stats().bound_pts++;
      const double fast = sign * nero_geom_fast::signed_distance(
                                   *nero_bound, lanelet::BasicPoint2d(front_vertex.x, front_vertex.y));
      dist_to_boundary = fast;
      if (nero_gf == 2) {
        dist_to_boundary =
          sign * utils::getSignedDistanceFromLaneBoundary(combined_target_lane, front_vertex, is_left);
        if (std::memcmp(&fast, &dist_to_boundary, sizeof(double)) != 0) {
          nero_geom_fast::stats().bound_mismatch++;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *rclcpp::Clock::make_shared(RCL_STEADY_TIME), 1000,
            "[NERO_LC_GEOM_FAST] bound mismatch: fast %.17g original %.17g at (%.3f, %.3f)", fast,
            dist_to_boundary, front_vertex.x, front_vertex.y);
        }
      }
    }

    if (dist_to_boundary < margin) {
      RCLCPP_DEBUG(get_logger(), "Path footprint exceeds target lane boundary");
      return true;
    }
  }

  return false;
}

// NERO_LC_TAIL_LAZY (nero_tail_lazy.hpp): path_footprint_exceeds_target_lane_bound's own test (the same calls, the same
// numbers) for the points [first, last) of the path. With `each` every point of the range is tested and its flag stored
// (the canonical tail of a centerline, tested once and shared by the candidates on it); without it the scan returns at the
// first point beyond the bound, as the function above does.
bool nero_path_footprint_exceeds_bound_range(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & path, const VehicleInfo & ego_info,
  const size_t first, const size_t last, std::vector<char> * each, const double margin)
{
  if (each != nullptr) each->assign(path.points.size(), 0);
  if (common_data_ptr->direction == Direction::NONE || path.points.empty()) {
    return false;
  }

  const auto & target_lanes = common_data_ptr->lanes_ptr->target;
  const bool is_left = common_data_ptr->direction == Direction::LEFT;

  const int nero_gf = nero_geom_fast::mode();
  const auto nero_bound = nero_gf > 0 ? nero_geom_fast::bound(target_lanes, is_left) : nullptr;
  const auto combined_target_lane =
    nero_gf == 1 ? lanelet::ConstLanelet{} : lanelet::utils::combineLaneletsShape(target_lanes);

  bool any = false;
  const size_t end = std::min(last, path.points.size());
  for (size_t i = first; i < end; ++i) {
    const auto & pose = path.points[i].point.pose;
    const auto front_vertex = getEgoFrontVertex(pose, ego_info, is_left);

    const auto sign = is_left ? -1.0 : 1.0;
    double dist_to_boundary = 0.0;
    if (nero_gf == 0) {
      dist_to_boundary =
        sign * utils::getSignedDistanceFromLaneBoundary(combined_target_lane, front_vertex, is_left);
    } else {
      const double fast = sign * nero_geom_fast::signed_distance(
                                   *nero_bound, lanelet::BasicPoint2d(front_vertex.x, front_vertex.y));
      dist_to_boundary = fast;
      if (nero_gf == 2) {
        dist_to_boundary =
          sign * utils::getSignedDistanceFromLaneBoundary(combined_target_lane, front_vertex, is_left);
        if (std::memcmp(&fast, &dist_to_boundary, sizeof(double)) != 0) {
          nero_geom_fast::stats().bound_mismatch++;
        }
      }
    }

    if (dist_to_boundary < margin) {
      any = true;
      if (each == nullptr) return true;
      (*each)[i] = 1;
    }
  }

  return any;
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
    // NERO_LC_DRIVABLE_SIDE=1 (izlanechange-3, 2026-11-23): lanes side by side whose shared line is drawn as two bound
    // ways on the same nodes (the map's junction pieces: e9 / e16 2097045 | 2097046, ways 2095074 / 2095075, 277 pairs in
    // e16) are not routing neighbours, so the stock loop below never pairs them and the approved change's drivable area on
    // that piece is the old lane alone while its own path runs in the target lane. reg_1822 with the gentler change (lateral
    // jerk 0.5, lateral acc 0.3-0.6; runs 1123-151916 / 1123-164427): the path optimizer held the robot inside the old lane
    // for 39 m, the module stayed RUNNING 20 s, and where the area opened again the finish judge fired astride the line,
    // the robot's rear corner was 0.2 m outside the lane-following area and the path optimizer's outside-drivable-area stop
    // braked it to a stand at -3.0 m/s2 (research/finishbrake/FINISH_BRAKE.md). Here a current lanelet that has no routing
    // neighbour among the lane change lanes takes the lane change lanelet whose facing bound lies on its own (both ends
    // within 0.2 m, same direction). It only widens an approved change's area onto lanelets its path already runs on.
    // Unset = the car.
    static const bool nero_side = [] {
      const char * v = std::getenv("NERO_LC_DRIVABLE_SIDE");
      return v != nullptr && std::atoi(v) > 0;
    }();
    bool paired = false;
    if (left_lane || right_lane) {
      for (size_t lc_idx = current_lc_idx; lc_idx < lane_change_lanes.size(); ++lc_idx) {
        const auto & lc_lane = lane_change_lanes.at(lc_idx);
        if (left_lane && lc_lane.id() == left_lane->id()) {
          drivable_lanes.at(i).left_lane = lc_lane;
          current_lc_idx = lc_idx;
          paired = true;
          break;
        }

        if (right_lane && lc_lane.id() == right_lane->id()) {
          drivable_lanes.at(i).right_lane = lc_lane;
          current_lc_idx = lc_idx;
          paired = true;
          break;
        }
      }
    }
    if (paired || !nero_side) {
      continue;
    }
    const auto same_line = [](const lanelet::ConstLineString3d & a, const lanelet::ConstLineString3d & b) {
      if (a.size() < 2 || b.size() < 2) return false;
      const auto d = [](const auto & p, const auto & q) { return std::hypot(p.x() - q.x(), p.y() - q.y()); };
      return d(a.front(), b.front()) < 0.2 && d(a.back(), b.back()) < 0.2;
    };
    for (size_t lc_idx = current_lc_idx; lc_idx < lane_change_lanes.size(); ++lc_idx) {
      const auto & lc_lane = lane_change_lanes.at(lc_idx);
      if (lc_lane.id() == current_lane.id()) continue;
      if (same_line(current_lane.leftBound(), lc_lane.rightBound())) {
        drivable_lanes.at(i).left_lane = lc_lane;
        current_lc_idx = lc_idx;
        break;
      }
      if (same_line(current_lane.rightBound(), lc_lane.leftBound())) {
        drivable_lanes.at(i).right_lane = lc_lane;
        current_lc_idx = lc_idx;
        break;
      }
    }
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

    // NERO_LC_IDS_CURRENT_FIRST=1 (lcearly 2026-11-24): the pair on the lane-changing points is {current, target} whatever
    // the ids. With {target, current} (target id < current id: every left change on the 24 Nov three-lane road) the behaviour
    // velocity planner's "lanes from ego's lane onward" (getSubsequentLaneIdsSetOnPath) cut the target lane once the path
    // started on a lane-changing point: its speed bump 2118780 vanished for 3.3 s and came back 2.3 m ahead at 4.6 m/s
    // (-4.3 m/s2 to a stand; the same for target-lane stop lines, crosswalks, lights). {current, target} is the order every
    // change with a higher target id already produces. Unset = the car (numeric order).
    static const bool current_first = [] {
      const char * v = std::getenv("NERO_LC_IDS_CURRENT_FIRST");
      return v != nullptr && std::atoi(v) > 0;
    }();
    if (current_first || target_lane.id() > find_same_id->id()) {
      return std::vector{find_same_id->id(), target_lane.id()};
    }

    return std::vector{target_lane.id(), find_same_id->id()};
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
  // NERO_LC_FIX_12039=1: port of upstream #12039's lane change half: the target lane is searched from the current lanes
  // that are not behind ego (a current lane whose end is behind ego no longer yields a target lane; route_handler's
  // getLaneChangeTarget / ...ExceptPreferredLane took the first current lane with a neighbour, behind ego or not: the
  // module activated for a change already done). The rules per lanelet are upstream's copy of the route_handler ones.
  // Unset = the car.
  static const bool fix_12039 = [] {
    const char * v = std::getenv("NERO_LC_FIX_12039");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (fix_12039) {
    const bool is_mandatory_lc = is_mandatory_lane_change(common_data_ptr->lc_type);
    return get_target_lane(common_data_ptr, current_lanes, is_mandatory_lc);
  }

  const auto direction = common_data_ptr->direction;
  const auto route_handler_ptr = common_data_ptr->route_handler_ptr;
  if (is_mandatory_lane_change(common_data_ptr->lc_type)) {
    return route_handler_ptr->getLaneChangeTarget(current_lanes, direction);
  }

  return route_handler_ptr->getLaneChangeTargetExceptPreferredLane(current_lanes, direction);
}

std::optional<lanelet::ConstLanelet> get_target_lane_for_mandatory_lane_change(
  const CommonDataPtr & common_data_ptr, const lanelet::ConstLanelet & ref_lane)
{
  const auto direction = common_data_ptr->direction;
  const auto route_handler_ptr = common_data_ptr->route_handler_ptr;
  const auto routing_graph_ptr = route_handler_ptr->getRoutingGraphPtr();

  const bool is_intersection_ll = std::invoke([&]() -> bool {
    const std::string id = ref_lane.attributeOr("intersection_area", "else");
    return id != "else" && std::atoi(id.c_str());
  });

  const int num = route_handler_ptr->getNumLaneToPreferredLane(ref_lane, direction);
  if (num == 0) return std::nullopt;
  if (direction == Direction::NONE || direction == Direction::RIGHT) {
    if (num < 0) {
      const auto right_lanes = is_intersection_ll ? routing_graph_ptr->adjacentRight(ref_lane)
                                                  : routing_graph_ptr->right(ref_lane);
      if (right_lanes) return *right_lanes;
    }
  }

  if (direction == Direction::NONE || direction == Direction::LEFT) {
    if (num > 0) {
      const auto left_lanes = is_intersection_ll ? routing_graph_ptr->adjacentLeft(ref_lane)
                                                 : routing_graph_ptr->left(ref_lane);
      if (left_lanes) return *left_lanes;
    }
  }
  return std::nullopt;
}

std::optional<lanelet::ConstLanelet> get_target_lane_for_non_mandatory_lane_change(
  const CommonDataPtr & common_data_ptr, const lanelet::ConstLanelet & ref_lane)
{
  const auto direction = common_data_ptr->direction;
  const auto route_handler_ptr = common_data_ptr->route_handler_ptr;
  const auto routing_graph_ptr = route_handler_ptr->getRoutingGraphPtr();

  if (direction == Direction::RIGHT) {
    // Get right lanelet if preferred lane is on the left
    if (route_handler_ptr->getNumLaneToPreferredLane(ref_lane, direction) < 0) {
      return std::nullopt;
    }

    const auto right_lanes = routing_graph_ptr->right(ref_lane);
    if (right_lanes) {
      return *right_lanes;
    }
  }

  if (direction == Direction::LEFT) {
    // Get left lanelet if preferred lane is on the right
    if (route_handler_ptr->getNumLaneToPreferredLane(ref_lane, direction) > 0) {
      return std::nullopt;
    }
    const auto left_lanes = routing_graph_ptr->left(ref_lane);
    if (left_lanes) {
      return *left_lanes;
    }
  }
  return std::nullopt;
}

std::optional<lanelet::ConstLanelet> get_target_lane(
  const CommonDataPtr & common_data_ptr, const lanelet::ConstLanelets & current_lanes,
  const bool is_mandatory_lc)
{
  const auto & ego_pose = common_data_ptr->get_ego_pose();
  const auto & route_handler_ptr = common_data_ptr->route_handler_ptr;
  const auto current_lanes_path =
    route_handler_ptr->getCenterLinePath(current_lanes, 0.0, std::numeric_limits<double>::max());

  auto is_lanelet_behind_ego = [&](const lanelet::ConstLanelet & lanelet) {
    const auto lanelet_end = lanelet.centerline2d().back().basicPoint2d();
    const auto lanelet_end_position =
      autoware_utils::create_point(lanelet_end.x(), lanelet_end.y(), 0.0);
    // mainlane-5 (nero_lint): called per current lanelet every cycle -> nero_mu (copy-free with the car's NERO_BPP_PROJ_FAST=1, the
    // same numbers: bppstall_1103's check mode 2), not upstream's motion_utils call that copies the path per call
    const auto dist_from_ego = nero_mu::calcSignedArcLength(
      current_lanes_path.points, ego_pose.position, lanelet_end_position);
    return dist_from_ego < 0.0;
  };

  for (const auto & lanelet : current_lanes) {
    if (is_lanelet_behind_ego(lanelet)) continue;

    const auto target_lane =
      is_mandatory_lc ? get_target_lane_for_mandatory_lane_change(common_data_ptr, lanelet)
                      : get_target_lane_for_non_mandatory_lane_change(common_data_ptr, lanelet);

    if (target_lane) return target_lane;
  }

  return std::nullopt;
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
  const auto nearest_seg_idx =
    nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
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

// NERO_LC_FIX_11360=1: port of upstream #11360. Read once. Unset = the car.
bool nero_lc_fix_11360()
{
  static const bool fix = [] {
    const char * v = std::getenv("NERO_LC_FIX_11360");
    return v != nullptr && std::atoi(v) > 0;
  }();
  return fix;
}

std::vector<PoseWithVelocityStamped> convert_to_predicted_path(
  const CommonDataPtr & common_data_ptr, const LaneChangePath & lane_change_path)
{
  if (lane_change_path.path.points.empty()) {
    return {};
  }

  const auto & path = lane_change_path.path;
  const auto & vehicle_pose = common_data_ptr->get_ego_pose();
  const auto & bpp_param_ptr = common_data_ptr->bpp_param_ptr;
  // upstream's calc_arc_length (nearest segment with soft constraints, then the frenet length)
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

  auto prev_vel = initial_velocity;
  const auto calc_velocity = [&](const auto dt) {
    auto vel = prev_vel + curr_acc * dt;
    if (ego_arc_length < lc_start_arc_length) {
      vel = std::clamp(vel, 0.0, lane_change_path.info.velocity.prepare);
    } else {
      vel = std::clamp(
        vel, lc_param_ptr->trajectory.min_lane_changing_velocity,
        lane_change_path.info.velocity.lane_changing);
    }
    return vel;
  };

  for (double t = 0.0; t < duration; t += resolution) {
    const auto velocity = calc_velocity(t);
    const auto length = velocity * t + 0.5 * curr_acc * t * t;
    const auto offset = std::min(ego_arc_length + length, lc_end_arc_length);
    const auto pose = autoware::motion_utils::calcInterpolatedPose(path.points, offset);

    predicted_path.emplace_back(t, pose, velocity);
    if (offset + std::numeric_limits<double>::epsilon() > lc_end_arc_length) {
      break;
    }
    prev_vel = velocity;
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
  if (!nero_mu::getClosestLaneletWithinRoute(route_handler, object_closest_pose, &closest_lanelet)) {  // NERO_BPP_PROJ_FAST: memo
    return false;
  }

  const double lat_dist =
    nero_mu::calcLateralOffset(path.points, object_pose.position);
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

  // NERO_LC_DEBUG (log only, streamjoin job): the delay check's inputs (NERO_LC_DELAY_NO_ROOM acts at its call site)
  static const bool nero_debug = std::getenv("NERO_LC_DEBUG") != nullptr;
  const auto dist_to_terminal_start = common_data_ptr->transient_data.dist_to_terminal_start;

  for (auto it = target_objects.begin(); it < target_objects.end(); ++it) {
    const double far_end = it->dist_from_ego + 0.5 * it->shape.dimensions.x;
    if (nero_debug) {
      static double last = 0.0;
      const double now =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (now - last > 0.5) {
        last = now;
        RCLCPP_INFO(
          get_logger(),
          "[NERO_LC_DELAY] obj %.1f m (far end %.1f), to end %.1f, buffer %.1f, latest start %.1f, lc length %.1f, "
          "near_end %d, ego v %.2f",
          it->dist_from_ego, far_end, dist_to_end, dist_buffer, dist_to_terminal_start,
          lane_change_path.info.length.lane_changing, is_near_end(*it) ? 1 : 0, ego_vel);
      }
    }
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

ExtendedPredictedObject transform(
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
        const auto obj_polygon = autoware_utils::to_polygon2d(*obj_pose, object.shape);
        extended_object.predicted_paths.at(i).path.emplace_back(
          t, *obj_pose, obj_vel_norm, obj_polygon);
      }
    }
  }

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

  // NERO_LC_PREV_LANES_FIX=1 (stops job 2026-11-25): upstream compares each previous BACK lane with itself (always equal),
  // so only the front lanes are checked: after a re-route that keeps the same first current / target lanes (NERO_LC_GIVEUP
  // from before a U-turn) the module kept the old route's target lanes (2097024 alone instead of 2097024 -> 27 -> 30: two
  // changes judged due, a 15 s stand). With the switch the back lanes are compared as intended. Unset = upstream (the car).
  static const bool back_fix = [] {
    const char * e = std::getenv("NERO_LC_PREV_LANES_FIX");
    return e != nullptr && std::atoi(e) > 0;
  }();
  const auto & cur_back_cmp = back_fix ? current_lanes.back() : prev_current_lanes.back();
  const auto & tgt_back_cmp = back_fix ? target_lanes.back() : prev_target_lanes.back();
  if (
    (prev_current_lanes.front().id() != current_lanes.front().id()) ||
    (prev_current_lanes.back().id() != cur_back_cmp.id())) {
    return false;
  }
  return (prev_target_lanes.front().id() == target_lanes.front().id()) &&
         (prev_target_lanes.back().id() == tgt_back_cmp.id());
}

bool is_ahead_of_ego(
  const CommonDataPtr & common_data_ptr, const PathWithLaneId & path,
  const ExtendedPredictedObject & object)
{
  const auto & ego_info = common_data_ptr->bpp_param_ptr->vehicle_info;
  const auto lon_dev = std::max(
    ego_info.max_longitudinal_offset_m + ego_info.rear_overhang_m, object.shape.dimensions.x);

  // we don't always have to check the distance accurately.
  if (std::abs(object.dist_from_ego) > lon_dev) {
    return object.dist_from_ego >= 0.0;
  }

  const auto & current_footprint = common_data_ptr->transient_data.current_footprint.outer();
  auto ego_min_dist_to_end = std::numeric_limits<double>::max();
  for (const auto & ego_edge_point : current_footprint) {
    const auto ego_edge = autoware_utils::create_point(ego_edge_point.x(), ego_edge_point.y(), 0.0);
    const auto dist_to_end = nero_mu::calcSignedArcLength(
      path.points, ego_edge, path.points.back().point.pose.position);
    ego_min_dist_to_end = std::min(dist_to_end, ego_min_dist_to_end);
  }

  auto current_min_dist_to_end = std::numeric_limits<double>::max();
  for (const auto & polygon_p : object.initial_polygon.outer()) {
    const auto obj_p = autoware_utils::create_point(polygon_p.x(), polygon_p.y(), 0.0);
    const auto dist_ego_to_obj = nero_mu::calcSignedArcLength(
      path.points, obj_p, path.points.back().point.pose.position);
    current_min_dist_to_end = std::min(dist_ego_to_obj, current_min_dist_to_end);
  }
  return ego_min_dist_to_end - current_min_dist_to_end >= 0.0;
}

// NERO_LC_FIX_11342=1: port of upstream #11342 (include a stopping object beside ego as target; trailing objects checked
// on the un-braked ego prediction only). Read once. Unset = the car.
bool nero_lc_fix_11342()
{
  static const bool fix = [] {
    const char * v = std::getenv("NERO_LC_FIX_11342");
    return v != nullptr && std::atoi(v) > 0;
  }();
  return fix;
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
    const auto dist_to_end = nero_mu::calcSignedArcLength(
      path.points, vertex_pt, path.points.back().point.pose.position);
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

// NERO_LC_STOPPED_MIN_INTRUSION=<m> (session 4, keep right): a stopped object counts as standing IN the target lane
// (target_lane_leading.stopped: it can delay the lane change, "parked vehicle exists in the target lane") only when it
// reaches more than <m> into the target lanes' polygon; one that only grazes the lane edge — an angle-parked car at the
// curb whose corner is 0.1-0.4 m over the line — is kept as stopped_at_bound (still in the collision check). Upstream:
// any overlap, so a row of cars parked along the curb of the target lane delayed a keep-right lane change for good.
double nero_stopped_min_intrusion()
{
  static const double v = [] {
    const char * e = std::getenv("NERO_LC_STOPPED_MIN_INTRUSION");
    return e ? std::atof(e) : -1.0;
  }();
  return v;
}

double nero_intrusion_depth(const autoware_utils::Polygon2d & obj, const lanelet::BasicPolygon2d & lanes)
{
  if (lanes.size() < 3) return 0.0;
  lanelet::BasicLineString2d ring(lanes.begin(), lanes.end());
  ring.push_back(lanes.front());
  double depth = 0.0;
  for (const auto & p : obj.outer()) {
    const lanelet::BasicPoint2d q(p.x(), p.y());
    if (boost::geometry::within(q, lanes)) {
      depth = std::max(depth, boost::geometry::distance(q, ring));
    }
  }
  return depth;
}

// NERO_LC_NEXT_LANE_SLOW=<v_max m/s>,<intrusion m> (mainlc-26 S5B, 2026-12-09; TASK-21 candidate 2): for a LEFT change, a SLOW
// vehicle of the lane beyond the target lane (the U-turn queue in the left lane while the robot changes right -> middle) is not a
// target-lane object (it goes to `others`: no lane-change RSS, YIELD_SEEN, WAIT_STEADY or QUEUE rear pick on it) when ALL hold:
// its speed <= v_max; its centre lies outside the true target lanes, their preceding lanes and the current lanes; its body reaches
// at most <intrusion> m into the true target lanes (a car hugging the line); its most likely predicted path keeps its centre out of
// the true target lanes. Field / twin: the real-traffic trip's change 1 before Hussain U-turn 2123447 (left-lane queue cars at
// +2.3..+2.8 m left of the middle centre, 1.4-3.8 m/s: stock RSS `T:` on 1d9b06); twin s5c c_stand on s1 (1209-112301): approved
// at 10.1 s, then held 10-42 s by `WAIT other` = the stock RSS on the line-huggers q03 / q05 / q07 / q09 (gap to the robot's body at
// the middle centre >= ~0.55 m at 0.5 m intrusion). A faster car, one that reaches deeper or is predicted into the target lanes keeps
// today's rule; obstacle_stop / obstacle_cruise / the hard brake still see every object. RIGHT changes are untouched (the lane
// beyond is the kerb: cars pulling out of parking must stay in the check). Unset = the car.
// mainlc-27 s4 (2026-12-09), the guards the Fable safety review asked for before the car: the car must have kept its lane for >= 1.0 s
// (its centre drifting toward the target lane < 0.2 m/s, its heading < 8 deg toward the target lane vs its own lane) and any break puts
// it back in the target-lane lists for >= 2 s; CAR / TRUCK / BUS only (no motorcycle: it fits beside the robot inside the target lane),
// length <= 6.5 m; no predicted path = not skipped, and EVERY predicted path with confidence >= 0.3 (plus the most likely one) must keep
// its centre out of the target lanes; the intrusion is measured against the NEAR bound (the target lane's left bound, not the nearest
// edge of the lanes' polygon ring), and is at most half the target lane - half the robot - 0.55 m (the robot at the target lane's
// centre keeps >= 0.55 m from the body).
namespace
{
struct NeroNextLaneSlow
{
  double v_max{-1.0};
  double intrusion{0.5};
};
const NeroNextLaneSlow & nero_next_lane_slow()
{
  static const NeroNextLaneSlow p = [] {
    NeroNextLaneSlow r;
    if (const char * e = std::getenv("NERO_LC_NEXT_LANE_SLOW")) {
      std::sscanf(e, "%lf,%lf", &r.v_max, &r.intrusion);
    }
    return r;
  }();
  return p;
}
struct NeroNlsHist
{
  std::deque<std::pair<double, double>> d;  // (steady s, signed distance of the centre from the near bound, + = away from the target)
  double first{0.0};
  double bad_until{0.0};
  double last{0.0};
  std::string why;
};
std::unordered_map<std::string, NeroNlsHist> & nero_nls_hist()
{
  static std::unordered_map<std::string, NeroNlsHist> m;
  return m;
}
}  // namespace

bool nero_next_lane_slow_skip(const CommonDataPtr & common_data_ptr, const ExtendedPredictedObject & object)
{
  const auto & p = nero_next_lane_slow();
  if (p.v_max <= 0.0 || common_data_ptr->direction != Direction::LEFT) return false;
  // CAR / TRUCK / BUS only (the most likely class), length <= 6.5 m
  {
    using autoware_perception_msgs::msg::ObjectClassification;
    const uint8_t label = object.classification.label;  // ExtendedPredictedObject keeps the most likely class
    if (label != ObjectClassification::CAR && label != ObjectClassification::TRUCK && label != ObjectClassification::BUS) {
      return false;
    }
    if (object.shape.dimensions.x > 6.5) return false;
  }
  const double v = std::hypot(object.initial_twist.linear.x, object.initial_twist.linear.y);
  if (v > p.v_max) return false;
  const auto & lp = *common_data_ptr->lanes_polygon_ptr;
  if (lp.target.size() < 3) return false;
  const auto in_target_poly = [&](const lanelet::BasicPoint2d & q) {
    if (boost::geometry::within(q, lp.target)) return true;
    return std::any_of(lp.preceding_target.begin(), lp.preceding_target.end(), [&](const auto & pt) {
      return pt.size() >= 3 && boost::geometry::within(q, pt);
    });
  };
  const lanelet::BasicPoint2d c(object.initial_pose.position.x, object.initial_pose.position.y);
  if (in_target_poly(c) || (lp.current.size() >= 3 && boost::geometry::within(c, lp.current))) return false;
  // the lane BEYOND the target lane: the left neighbours (same direction, no shoulder) of the target lanelets and of the lanelets
  // leading into them, each with the target lanelet it borders; the object's centre must lie in one (not a car behind ego in its own
  // lane, nor one past the target lanes' end)
  const auto & lanes = *common_data_ptr->lanes_ptr;
  std::string key;
  for (const auto & ll : lanes.target) key += std::to_string(ll.id()) + ",";
  key += "|";
  for (const auto & seq : lanes.preceding_target) {
    for (const auto & ll : seq) key += std::to_string(ll.id()) + ",";
  }
  static std::string beyond_key;
  static std::vector<std::pair<lanelet::ConstLanelet, lanelet::ConstLanelet>> beyond;  // (beyond lanelet, the target lanelet it borders)
  if (key != beyond_key) {
    beyond_key = key;
    beyond.clear();
    const auto & rh = *common_data_ptr->route_handler_ptr;
    const auto add = [&](const lanelet::ConstLanelet & ll) {
      if (const auto l = rh.getLeftLanelet(ll, false, false)) {
        if (std::none_of(beyond.begin(), beyond.end(), [&](const auto & b) { return b.first.id() == l->id(); })) {
          beyond.emplace_back(*l, ll);
        }
      }
    };
    for (const auto & ll : lanes.target) add(ll);
    for (const auto & seq : lanes.preceding_target) {
      for (const auto & ll : seq) add(ll);
    }
  }
  const auto bit = std::find_if(beyond.begin(), beyond.end(), [&](const auto & b) {
    return lanelet::utils::isInLanelet(object.initial_pose, b.first);
  });
  if (bit == beyond.end()) return false;
  // the near bound = the left bound of the target lanelets (the line between the target lane and the lane beyond); a point is measured
  // against the bound of the target lanelet nearest to it
  std::vector<std::pair<lanelet::ConstLanelet, lanelet::ConstLineString2d>> tgt;
  for (const auto & b : beyond) {
    if (std::none_of(tgt.begin(), tgt.end(), [&](const auto & t) { return t.first.id() == b.second.id(); })) {
      tgt.emplace_back(b.second, b.second.leftBound2d());
    }
  }
  const auto near_signed = [&](const lanelet::BasicPoint2d & q) {
    double best = std::numeric_limits<double>::max();
    double sd = 0.0;
    for (const auto & t : tgt) {
      const double dd = boost::geometry::distance(q, t.first.polygon2d().basicPolygon());
      if (dd < best) {
        best = dd;
        sd = lanelet::geometry::signedDistance(t.second, q);  // + = left of the bound = away from the target lane
      }
    }
    return sd;
  };
  // the lateral history (kept across cycles per track): >= 1.0 s in the lists' sense of "kept its lane", centre drifting toward the
  // target < 0.2 m/s, heading < 8 deg toward the target lane; ANY break (drift, heading, a deeper body, a path into the target lanes)
  // keeps it in the target-lane lists for >= 2 s
  const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  auto & hm = nero_nls_hist();
  if (hm.size() > 300) {
    for (auto it = hm.begin(); it != hm.end();) {
      it = now - it->second.last > 5.0 ? hm.erase(it) : std::next(it);
    }
  }
  const std::string uid = autoware_utils::to_hex_string(object.uuid);
  auto & h = hm[uid];
  if (now - h.last > 1.0) h = NeroNlsHist{};  // a new (or long lost) track
  if (h.first == 0.0) h.first = now;
  h.last = now;
  const double d_now = near_signed(c);
  if (h.d.empty() || now - h.d.back().first > 0.08) h.d.emplace_back(now, d_now);
  while (h.d.size() > 2 && now - h.d.front().first > 1.5) h.d.pop_front();
  double drift = 0.0;  // toward the target lane, m/s
  for (const auto & smp : h.d) {
    if (now - smp.first < 0.8) break;
    drift = (smp.second - d_now) / (now - smp.first);
  }
  const double lane_yaw = lanelet::utils::getLaneletAngle(bit->first, object.initial_pose.position);
  const double rel_yaw = autoware_utils::normalize_radian(tf2::getYaw(object.initial_pose.orientation) - lane_yaw);
  const double toward_deg = -rel_yaw * 180.0 / M_PI;  // + = heading right, toward the target lane
  // intrusion into the target lane past the near bound, capped by the room the robot keeps at the target lane's centre
  double depth = 0.0;
  for (const auto & q : object.initial_polygon.outer()) {
    depth = std::max(depth, -near_signed(lanelet::BasicPoint2d(q.x(), q.y())));
  }
  const auto & vi = common_data_ptr->bpp_param_ptr->vehicle_info;
  const double lane_w =
    lanelet::geometry::distance2d(bit->second.leftBound2d(), bit->second.rightBound2d());  // the bordering target lanelet's width
  const double intrusion = std::min(p.intrusion, std::max(0.0, 0.5 * lane_w - 0.5 * vi.vehicle_width_m - 0.55));
  // every predicted path with confidence >= 0.3 (and the most likely one) keeps its centre out of the target lanes; no path = kept
  bool path_in = object.predicted_paths.empty();
  {
    const PredictedPathWithPolygon * best = nullptr;
    for (const auto & pp : object.predicted_paths) {
      if (best == nullptr || pp.confidence > best->confidence) best = &pp;
    }
    for (const auto & pp : object.predicted_paths) {
      if (path_in) break;
      if (&pp != best && pp.confidence < 0.3) continue;
      for (const auto & ps : pp.path) {
        if (in_target_poly(lanelet::BasicPoint2d(ps.pose.position.x, ps.pose.position.y))) {
          path_in = true;
          break;
        }
      }
    }
  }
  if (drift >= 0.2 || toward_deg >= 8.0 || depth > intrusion || path_in) {
    h.bad_until = now + 2.0;
    char buf[160];
    std::snprintf(
      buf, sizeof(buf), "drift %.2f m/s, heading %.1f deg, into the target lane %.2f m (max %.2f)%s", drift, toward_deg, depth,
      intrusion, path_in ? (object.predicted_paths.empty() ? ", no predicted path" : ", a predicted path into the target lane") : "");
    h.why = buf;
    return false;
  }
  if (now - h.first < 1.0 || now < h.bad_until) {
    return false;
  }
  static std::unordered_map<std::string, double> last_log;
  if (last_log.size() > 500) last_log.clear();
  const std::string id = uid.substr(0, 6);
  if (now - last_log[id] > 2.0) {
    last_log[id] = now;
    RCLCPP_INFO(
      get_logger(),
      "[NERO_LC_NEXT_LANE_SLOW] %s at %.2f m/s in the lane beyond the target lane (into it %.2f m <= %.2f, drift %.2f m/s, heading "
      "%.1f deg, kept %.1f s, its paths stay out): not a target-lane object",
      id.c_str(), v, depth, intrusion, drift, toward_deg, now - h.first);
  }
  return true;
}

bool filter_target_lane_objects(
  const CommonDataPtr & common_data_ptr, const ExtendedPredictedObject & object,
  const double dist_ego_to_current_lanes_center, const bool ahead_of_ego,
  const bool before_terminal, TargetLaneLeadingObjects & leading_objects,
  ExtendedPredictedObjects & trailing_objects, const bool overlapping_with_ego)
{
  using behavior_path_planner::utils::path_safety_checker::filter::is_vehicle;
  using behavior_path_planner::utils::path_safety_checker::filter::velocity_filter;
  if (nero_next_lane_slow_skip(common_data_ptr, object)) {
    return false;  // NERO_LC_NEXT_LANE_SLOW: -> others
  }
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
      // NERO_LC_FIX_11342: an object (stopped or not) whose extent along the lanes overlaps ego's is a trailing target
      // (overlapping_with_ego is false unless the switch is set)
      if ((!ahead_of_ego && !is_stopped) || overlapping_with_ego) {
        trailing_objects.push_back(object);
        return true;
      }

      if (ahead_of_ego) {
        if (
          is_stopped && nero_stopped_min_intrusion() > 0.0 &&
          nero_intrusion_depth(object.initial_polygon, lanes_polygon.target) < nero_stopped_min_intrusion()) {
          leading_objects.stopped_at_bound.push_back(object);  // NERO: only grazes the lane edge
          return true;
        }
        if (is_stopped) {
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
// NERO (NERO_LC_PRED_LAUNCH_ACC=<m/s^2>): the ego prediction the safety check uses assumes ego reaches the prepare /
// lane changing speed, which is clamped up to min_lane_changing_velocity (2.0 m/s): from standstill that is
// 2 m/s^2 with a 1 s prepare, and the frenet path's lane changing phase simply starts at 2 m/s — while the vehicle
// launches at ~0.33-0.5 m/s^2. Merging from a stop or a crawl (exactly what the rolling wait produces) was thus
// judged with ego several metres further ahead than it will be (full_mixed:1: approved from standstill with a car
// 29 m behind at 22 km/h -> collision). Cap the predicted speed at v0 + a t and re-place each predicted pose that
// far along the predicted poses (never forward): the path is unchanged, only the check gets realistic.
void nero_cap_predicted_launch(std::vector<PoseWithVelocityStamped> & pp, const double v0)
{
  static const double a_l = [] {
    const char * v = std::getenv("NERO_LC_PRED_LAUNCH_ACC");
    return v != nullptr ? std::atof(v) : -1.0;
  }();
  if (a_l <= 0.0 || pp.size() < 2) {
    return;
  }
  const auto orig = pp;
  std::vector<double> d(orig.size(), 0.0);
  for (size_t i = 1; i < orig.size(); ++i) {
    d.at(i) = d.at(i - 1) + autoware_utils::calc_distance2d(orig.at(i - 1).pose, orig.at(i).pose);
  }
  const double t0 = orig.front().time;
  double r = 0.0;
  double v_prev = std::min(orig.front().velocity, std::max(v0, 0.0));
  pp.front().velocity = v_prev;
  for (size_t i = 1; i < orig.size(); ++i) {
    const double v_cap = std::max(v0, 0.0) + a_l * (orig.at(i).time - t0);
    const double v = std::min(orig.at(i).velocity, v_cap);
    r += 0.5 * (v_prev + v) * std::max(0.0, orig.at(i).time - orig.at(i - 1).time);
    v_prev = v;
    pp.at(i).velocity = v;
    if (r >= d.at(i) - 1e-3) {
      continue;  // never move a predicted pose forward
    }
    const auto it = std::upper_bound(d.begin(), d.end(), r);
    const size_t j = std::clamp<size_t>(static_cast<size_t>(std::distance(d.begin(), it)), 1, d.size() - 1);
    const double seg = d.at(j) - d.at(j - 1);
    const double ratio = seg > 1e-6 ? (r - d.at(j - 1)) / seg : 0.0;
    pp.at(i).pose = autoware_utils::calc_interpolated_pose(orig.at(j - 1).pose, orig.at(j).pose, ratio, false);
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

  const auto ego_predicted_path = [&](size_t n) {
    auto pp = std::invoke([&]() {
      if (lane_change_path.type == PathType::FrenetPlanner) {
        return convert_to_predicted_path(
          common_data_ptr, lane_change_path.frenet_path, deceleration_sampling_num);
      }
      auto acc = lane_changing_acc + static_cast<double>(n) * acc_resolution;
      // NERO_LC_FIX_11360=1: port of upstream #11360: the approved path's prediction (every sample alike, as upstream)
      // runs at ego's measured acceleration (>= 0) and stops at the lane changing end (before: on along the path to the
      // full duration at the sampled accelerations: cancels for objects beyond the change). nero_cap_predicted_launch
      // below applies to it as to every prediction. Unset = the car.
      if (is_approved && nero_lc_fix_11360()) {
        return utils::lane_change::convert_to_predicted_path(common_data_ptr, lane_change_path);
      }
      return utils::lane_change::convert_to_predicted_path(common_data_ptr, lane_change_path, acc);
    });
    nero_cap_predicted_launch(pp, common_data_ptr->get_ego_speed());
    return pp;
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
  const auto & path = frenet_candidate.nero_prepare().points;  // NERO_LC_WAIT_FAST: shared or own (the same values)
  const auto & vehicle_pose = common_data_ptr->get_ego_pose();
  const auto & bpp_param_ptr = common_data_ptr->bpp_param_ptr;
  const auto nearest_seg_idx =
    nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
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

// NERO_LC_FIX_11599: port of upstream #11599.
bool is_lanelet_in_lanelet_collections(
  const lanelet::ConstLanelets & lanelet_collections, const lanelet::ConstLanelet & lanelet)
{
  return std::any_of(
    lanelet_collections.begin(), lanelet_collections.end(),
    [&](const auto & lane) { return lane.id() == lanelet.id(); });
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
