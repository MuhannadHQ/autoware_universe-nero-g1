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

#include "scene_intersection.hpp"
#include "nero_yield_intent.hpp"

#include <cstdio>
#include <cstdlib>

#include "util.hpp"

#include <autoware/behavior_velocity_planner_common/utilization/boost_geometry_helper.hpp>  // for toGeomPoly
#include <autoware/behavior_velocity_planner_common/utilization/util.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/regulatory_elements/autoware_traffic_light.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>  // for toPolygon2d
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>  // NERO_IX_STOP_WHY
#include <autoware_utils/ros/uuid_helper.hpp>

#include <boost/geometry/algorithms/intersects.hpp>  // NERO_IX_PRIORITY_NO_EXIT
#include <boost/geometry/algorithms/within.hpp>

#include <lanelet2_core/geometry/Polygon.h>
#include <tf2/utils.h>  // NERO_IX_PRIORITY_NO_EXIT
#include <fmt/format.h>  // NERO_IX_PRIORITY_NO_EXIT
#include <lanelet2_core/primitives/BasicRegulatoryElements.h>
#include <lanelet2_core/primitives/CompoundPolygon.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <algorithm>
#include <array>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace autoware::behavior_velocity_planner
{
double & nero_creep_last_exempt_ref();  // scene_intersection_collision.cpp (NERO_IX_CREEP)
double nero_creep_steady_now();
namespace bg = boost::geometry;

IntersectionModule::IntersectionModule(
  const int64_t module_id, const int64_t lane_id,
  [[maybe_unused]] std::shared_ptr<const PlannerData> planner_data,
  const PlannerParam & planner_param, const std::set<lanelet::Id> & associative_ids,
  const std::string & turn_direction, const bool has_traffic_light, rclcpp::Node & node,
  const rclcpp::Logger logger, const rclcpp::Clock::SharedPtr clock,
  const std::shared_ptr<autoware_utils::TimeKeeper> time_keeper,
  const std::shared_ptr<planning_factor_interface::PlanningFactorInterface>
    planning_factor_interface)
: SceneModuleInterfaceWithRTC(module_id, logger, clock, time_keeper, planning_factor_interface),
  planner_param_(planner_param),
  lane_id_(lane_id),
  associative_ids_(associative_ids),
  turn_direction_(turn_direction),
  has_traffic_light_(has_traffic_light),
  occlusion_uuid_(autoware_utils::generate_uuid())
{
  {
    collision_state_machine_.setMarginTime(
      planner_param_.collision_detection.collision_detection_hold_time);
  }
  {
    before_creep_state_machine_.setMarginTime(
      planner_param_.occlusion.temporal_stop_time_before_peeking);
    before_creep_state_machine_.setState(StateMachine::State::STOP);
  }
  {
    occlusion_stop_state_machine_.setMarginTime(
      planner_param_.occlusion.occlusion_detection_hold_time);
    occlusion_stop_state_machine_.setState(StateMachine::State::GO);
  }
  {
    temporal_stop_before_attention_state_machine_.setMarginTime(
      planner_param_.occlusion.occlusion_detection_hold_time);
    temporal_stop_before_attention_state_machine_.setState(StateMachine::State::STOP);
  }
  {
    static_occlusion_timeout_state_machine_.setMarginTime(
      planner_param_.occlusion.static_occlusion_with_traffic_light_timeout);
    static_occlusion_timeout_state_machine_.setState(StateMachine::State::STOP);
  }

  ego_ttc_pub_ = node.create_publisher<autoware_internal_debug_msgs::msg::Float64MultiArrayStamped>(
    "~/debug/intersection/ego_ttc", 1);
  object_ttc_pub_ =
    node.create_publisher<autoware_internal_debug_msgs::msg::Float64MultiArrayStamped>(
      "~/debug/intersection/object_ttc", 1);
}

bool IntersectionModule::modifyPathVelocity(PathWithLaneId * path)
{
  debug_data_ = DebugData();

  initializeRTCStatus();

  nero_ready_stop_known_ = false;  // NERO_IX_PRIORITY_READY: set this cycle by isOverPassJudgeLinesStatus
  const auto decision_result = modifyPathVelocityDetail(path);
  prev_decision_result_ = decision_result;
  neroStopLog(decision_result);  // NERO_IX_STOP_WHY (log only)
  {  // NERO_IX_INTERP_PROBE=1 (ixinterp, 2026-11-28, log only): the decision of every cycle beside the per-object lines
    static const bool nero_interp_probe = [] {
      const char * e = std::getenv("NERO_IX_INTERP_PROBE");
      return e != nullptr && std::atoi(e) == 1;
    }();
    if (nero_interp_probe) {
      static constexpr const char * kinds[] = {
        "InternalError",          "OverPassJudge",          "StuckStop",
        "YieldStuckStop",         "CollisionStop",          "FirstWaitBeforeOcclusion",
        "PeekingTowardOcclusion", "OccludedCollisionStop", "OccludedAbsenceTrafficLight",
        "Safe",                   "FullyPrioritized"};
      static_assert(std::variant_size_v<DecisionResult> == 11);
      const auto & ego = planner_data_->current_odometry->pose;
      RCLCPP_INFO(
        logger_, "[NERO_IX] interp cycle: lane %ld t %.2f decision %s activated %d ego (%.1f, %.1f) v %.2f", lane_id_,
        clock_->now().seconds(), kinds[decision_result.index()], activated_ ? 1 : 0, ego.position.x, ego.position.y,
        planner_data_->current_velocity->twist.linear.x);
    }
  }

  {
    const std::string decision_type =
      "intersection" + std::to_string(module_id_) + " : " +
      formatDecisionResult(decision_result, activated_, occlusion_activated_);
    internal_debug_data_.decision_type = decision_type;
  }

  prepareRTCStatus(decision_result, *path);

  reactRTCApproval(decision_result, path);

  // NERO_IX_PRIORITY_READY: ready for a car that could still turn across ego (a gentle cap, never a stop)
  if (!std::holds_alternative<InternalError>(decision_result)) {
    neroReadyCap(path);
  }

  // NERO_IX_CROSSING_HOLD: a stop-sign lane where this module has no attention lane (InternalError) holds ego for
  // crossing traffic on roads the map lacks (scene_intersection_nero_crossing.cpp)
  if (std::holds_alternative<InternalError>(decision_result)) {
    neroCrossingHold(path);
  }

  return true;
}

void IntersectionModule::initializeRTCStatus()
{
  setSafe(true);
  setDistance(std::numeric_limits<double>::lowest());
  // occlusion
  occlusion_safety_ = true;
  occlusion_stop_distance_ = std::numeric_limits<double>::lowest();
  occlusion_first_stop_required_ = false;
  // activated_ and occlusion_activated_ must be set from manager's RTC callback
}

static std::string formatOcclusionType(const IntersectionModule::OcclusionType & type)
{
  if (std::holds_alternative<IntersectionModule::NotOccluded>(type)) {
    return "NotOccluded and the best occlusion clearance is " +
           std::to_string(std::get<IntersectionModule::NotOccluded>(type).best_clearance_distance);
  }
  if (std::holds_alternative<IntersectionModule::StaticallyOccluded>(type)) {
    return "StaticallyOccluded and the best occlusion clearance is " +
           std::to_string(
             std::get<IntersectionModule::StaticallyOccluded>(type).best_clearance_distance);
  }
  if (std::holds_alternative<IntersectionModule::DynamicallyOccluded>(type)) {
    return "DynamicallyOccluded and the best occlusion clearance is " +
           std::to_string(
             std::get<IntersectionModule::DynamicallyOccluded>(type).best_clearance_distance);
  }
  return "RTCOccluded";
}

DecisionResult IntersectionModule::modifyPathVelocityDetail(PathWithLaneId * path)
{
  const auto prepare_data = prepareIntersectionData(path);
  if (!prepare_data) {
    return prepare_data.err();
  }
  // trjrate-2: bound to the result (lives to the end of this function) instead of a copy of it
  const auto & [interpolated_path_info, intersection_stoplines, path_lanelets] = prepare_data.ok();
  const auto & intersection_lanelets = intersection_lanelets_.value();

  // NOTE: this level is based on the updateTrafficSignalObservation() which is latest
  const auto traffic_prioritized_level = getTrafficPrioritizedLevel();
  const bool is_prioritized =
    traffic_prioritized_level == TrafficPrioritizedLevel::FULLY_PRIORITIZED;

  // ==========================================================================================
  // stuck detection
  //
  // stuck vehicle detection is viable even if attention area is empty
  // so this needs to be checked before attention area validation
  // ==========================================================================================
  const auto is_stuck_status = isStuckStatus(*path, intersection_stoplines, path_lanelets);
  if (is_stuck_status) {
    return is_stuck_status.value();
  }

  // ==========================================================================================
  // basic data validation
  //
  // if attention area is empty, collision/occlusion detection is impossible
  //
  // if attention area is not null but default stop line is not available, ego/backward-path has
  // already passed the stop line, so ego is already in the middle of the intersection, or the
  // end of the ego path has just entered the entry of this intersection
  //
  // occlusion stop line is generated from the intersection of ego footprint along the path with the
  // attention area, so if this is null, ego has already passed the intersection, or the end of the
  // ego path has just entered the entry of this intersection
  // ==========================================================================================
  if (!intersection_lanelets.first_attention_area()) {
    return InternalError{"attention area is empty"};
  }
  const auto first_attention_area = intersection_lanelets.first_attention_area().value();
  const auto default_stopline_idx_opt = intersection_stoplines.default_stopline;
  if (!default_stopline_idx_opt) {
    return InternalError{"default stop line is null"};
  }
  const auto default_stopline_idx = default_stopline_idx_opt.value();
  const auto first_attention_stopline_idx_opt = intersection_stoplines.first_attention_stopline;
  const auto occlusion_peeking_stopline_idx_opt = intersection_stoplines.occlusion_peeking_stopline;
  if (!first_attention_stopline_idx_opt || !occlusion_peeking_stopline_idx_opt) {
    return InternalError{"occlusion stop line is null"};
  }
  const auto first_attention_stopline_idx = first_attention_stopline_idx_opt.value();
  const auto occlusion_stopline_idx = occlusion_peeking_stopline_idx_opt.value();

  // ==========================================================================================
  // classify the objects to attention_area/intersection_area and update their position, velocity,
  // belonging attention lanelet, distance to corresponding stopline
  // ==========================================================================================
  // NERO_IX_YIELD_INTENT fields 11-12 (yieldroll, 2026-11-03): is this module's collision stop (held since last cycle)
  // bringing ego to its line now? Then a car that stops for ego may be read as yielding although ego still rolls
  nero_yi_roll_d_ = -1.0;
  if (
    nero_yield_intent::param().roll_v > 0.0 &&
    collision_state_machine_.getState() == StateMachine::State::STOP &&
    std::abs(planner_data_->current_velocity->twist.linear.x) <= nero_yield_intent::param().roll_v &&
    !util::isOverTargetIndex(
      *path, intersection_stoplines.closest_idx, planner_data_->current_odometry->pose, default_stopline_idx)) {
    const double d_line = autoware::motion_utils::calcSignedArcLength(
      path->points, planner_data_->current_odometry->pose.position, default_stopline_idx);
    if (d_line >= 0.0 && d_line <= nero_yield_intent::param().roll_d) nero_yi_roll_d_ = d_line;
  }
  updateObjectInfoManagerArea();

  // ==========================================================================================
  // occlusion_status is type of occlusion,
  // is_occlusion_cleared_with_margin indicates if occlusion is physically detected
  // is_occlusion_state indicates if occlusion is detected. OR occlusion is not detected but RTC for
  // intersection_occlusion is disapproved, which means ego is virtually occluded
  //
  // so is_occlusion_cleared_with_margin should be sent to RTC as module decision
  // and is_occlusion_status should be only used to decide ego action
  // !is_occlusion_state == !physically_occluded && !externally_occluded, so even if occlusion is
  // not detected but not approved, SAFE is not sent.
  // ==========================================================================================
  const auto [occlusion_status, is_occlusion_cleared_with_margin, is_occlusion_state] =
    getOcclusionStatus(traffic_prioritized_level, interpolated_path_info);

  const auto
    [is_over_1st_pass_judge_line, is_over_2nd_pass_judge_line, safely_passed_1st_judge_line,
     safely_passed_2nd_judge_line] =
      isOverPassJudgeLinesStatus(*path, is_occlusion_state, intersection_stoplines);
  neroYieldRevokeCommit();  // NERO_IX_YIELD_REVOKE

  // ==========================================================================================
  // calculate the expected vehicle speed and obtain the spatiotemporal profile of ego to the
  // exit of intersection
  // ==========================================================================================
  autoware_internal_debug_msgs::msg::Float64MultiArrayStamped ego_ttc_time_array;
  const auto time_distance_array =
    calcIntersectionPassingTime(*path, is_prioritized, intersection_stoplines, &ego_ttc_time_array);

  // ==========================================================================================
  // run collision checking for each objects considering traffic light level. Also if ego just
  // passed each pass judge line for the first time, save current collision status for late
  // diagnosis
  // ==========================================================================================
  autoware_internal_debug_msgs::msg::Float64MultiArrayStamped object_ttc_time_array;
  updateObjectInfoManagerCollision(
    path_lanelets, time_distance_array, traffic_prioritized_level, safely_passed_1st_judge_line,
    safely_passed_2nd_judge_line, &object_ttc_time_array);
  {
    const auto & debug = planner_param_.debug.ttc;
    if (
      std::find(debug.begin(), debug.end(), lane_id_) != debug.end() ||
      std::find(debug.begin(), debug.end(), -1) != debug.end()) {
      ego_ttc_pub_->publish(ego_ttc_time_array);
      object_ttc_pub_->publish(object_ttc_time_array);
    }
  }
  // NERO_IX_SIGHT (see scene_intersection_occlusion.cpp neroSightUpdate)
  neroSightUpdate(interpolated_path_info, intersection_stoplines, *path, time_distance_array);

  for (const auto & object_info : object_info_manager_.attentionObjects()) {
    if (!object_info->unsafe_info()) {
      continue;
    }
    setObjectsOfInterestData(
      object_info->predicted_object().kinematics.initial_pose_with_covariance.pose,
      object_info->predicted_object().shape, ColorName::RED);
  }

  const auto [nero_has_collision_detected, collision_position, too_late_detect_objects, misjudge_objects] =
    detectCollision(is_over_1st_pass_judge_line, is_over_2nd_pass_judge_line);
  bool has_collision = nero_has_collision_detected;  // NERO_IX_NO_REONSET may clear it below (unset = the car)
  const std::string safety_diag =
    generateDetectionBlameDiagnosis(too_late_detect_objects, misjudge_objects);
  std::string occlusion_diag = formatOcclusionType(occlusion_status);
  if (nero_sight_.unsafe) {  // NERO_IX_SIGHT
    occlusion_diag += "\nnero_sight: unexplained vehicle reaches the conflict in " +
                      std::to_string(nero_sight_.arrival) + " s, ego leaves the first attention lane in " +
                      std::to_string(nero_sight_.ego_clear) + " s";
  }

  if (is_permanent_go_) {
    // NERO_IX_YIELD_REVOKE: a yielder the commit rested on drives on after all: ego stops where its own stop still
    // ends short of his way (port of upstream e672f2dd9's stop after the commit, for his path instead of a merge)
    if (const auto yr_idx = neroYieldRevokeStop(interpolated_path_info, intersection_stoplines.closest_idx)) {
      return NonOccludedCollisionStop{
        intersection_stoplines.closest_idx, yr_idx.value(), yr_idx.value(),
        "yield_revoke: a driver who yielded drives on after all, ego stops short of his way"};
    }
    // ==========================================================================================
    // Nero c3 (wrong_way_watch): stock never stops after this point. With wrong_way_watch on, ego
    // still stops for an UNSAFE vehicle driving against ego's exit lane towards ego, if it can stop
    // no harsher than wrong_way_watch.max_decel. A lead car driving away (same direction) or ego's
    // follower (behind ego) are never wrong-way targets.
    // ==========================================================================================
    if (const auto ww_stop_idx =
          findWrongWayWatchStopIndex(*path, path_lanelets, intersection_stoplines.closest_idx)) {
      return NonOccludedCollisionStop{
        intersection_stoplines.closest_idx, ww_stop_idx.value(), ww_stop_idx.value(),
        "wrong_way_watch: wrong-way vehicle ahead on ego's lane"};
    }
    if (has_collision) {
      const auto closest_idx = intersection_stoplines.closest_idx;
      const std::string evasive_diag = generateEgoRiskEvasiveDiagnosis(
        *path, closest_idx, time_distance_array, too_late_detect_objects, misjudge_objects);
      debug_data_.too_late_stop_wall_pose = path->points.at(default_stopline_idx).point.pose;
      return OverPassJudge{safety_diag, evasive_diag};
    }
    return OverPassJudge{
      "no collision is detected", "ego can safely pass the intersection at this rate"};
  }

  // ==========================================================================================
  // this state is very dangerous because ego is very close/over the boundary of 1st attention lane
  // and collision is detected on the 1st lane. Since the 2nd attention lane also exists in this
  // case, possible another collision may be expected on the 2nd attention lane too.
  // ==========================================================================================
  std::string safety_report = safety_diag;
  if (const bool collision_on_1st_attention_lane =
        has_collision && (collision_position == CollisionInterval::LanePosition::FIRST);
      is_over_1st_pass_judge_line && is_over_2nd_pass_judge_line.has_value() &&
      !is_over_2nd_pass_judge_line.value() && collision_on_1st_attention_lane) {
    safety_report +=
      "\nego is between the 1st and 2nd pass judge line but collision is expected on the 1st "
      "attention lane, which is dangerous.";
  }

  const auto closest_idx = intersection_stoplines.closest_idx;
  const bool is_over_default_stopline = util::isOverTargetIndex(
    *path, closest_idx, planner_data_->current_odometry->pose, default_stopline_idx);
  auto collision_stopline_idx = is_over_default_stopline ? closest_idx : default_stopline_idx;

  // ==========================================================================================
  // pseudo collision detection on green light
  // ==========================================================================================
  const auto is_green_pseudo_collision_status =
    isGreenPseudoCollisionStatus(closest_idx, collision_stopline_idx, intersection_stoplines);
  if (is_green_pseudo_collision_status) {
    return is_green_pseudo_collision_status.value();
  }

  // ==========================================================================================
  // yield stuck detection
  // ==========================================================================================
  const auto is_yield_stuck_status =
    isYieldStuckStatus(*path, interpolated_path_info, intersection_stoplines);
  if (is_yield_stuck_status) {
    auto yield_stuck = is_yield_stuck_status.value();
    yield_stuck.occlusion_report = occlusion_diag;
    return yield_stuck;
  }

  // NERO_IX_PRIORITY_NO_EXIT: is this cycle's collision only from cars that can take no way on (judged from first
  // sight, before their braking can show)?
  bool nero_nx_unsafe = false, nero_other_unsafe = nero_sight_.unsafe;
  std::set<std::string> nero_nx_unsafe_uuids;
  if (!nero_priority_no_exit_.empty() || nero_no_exit_only_stop_) {
    for (const auto & object_info : object_info_manager_.attentionObjects()) {
      if (!object_info->unsafe_info()) continue;
      const auto key = uuidKey(object_info->predicted_object().object_id);
      const auto it = nero_priority_no_exit_.find(key);
      if (it != nero_priority_no_exit_.end() && nero_creep_steady_now() - it->second < 2.0) {
        nero_nx_unsafe = true;
        nero_nx_unsafe_uuids.insert(key);
      } else {
        nero_other_unsafe = true;
      }
    }
  }
  const bool nero_was_stop = collision_state_machine_.getState() == StateMachine::State::STOP;
  // NERO_IX_NO_REONSET=<v_min m/s>[,<tol m>[,<pad m>]] (ixbehind, 2026-11-30, QUEUE IXBEHIND-1129; e.g. 2.0,0.5,0.5; <pad>
  // below). 11-29 17:34 at 2096573:
  // a collision stop was born with ego 1.25 m before its default stop line at 3.43 m/s (its own pass-judge formula needs
  // 4.9 m; ego was already 1.4 m past the 1st pass judge line), ego overran the line, the stop moved to ego's own position
  // (collision_stopline_idx = closest_idx above) and the controller braked at -3.7 m/s2 to a stand inside the merging lane
  // with a car 6 m behind. The commit had not latched because it needs "over the default stop line" and, on this lanelet,
  // the 2nd pass judge line that NERO_IX_NO_CENTERLINE_KEEP_CHECK puts at the last attention lane's first touch.
  // Port of upstream main's rule (#11247 dedb38cbd / #11445 e6a712930, can_smoothly_stop_at: "non-occluded collision
  // detected, but give up stop to avoid overrun"), per lane: a collision stop is not STARTED (the collision state machine
  // was GO: no stop is in progress or being held) while ego moves at >= <v_min> and, for EVERY unsafe object, can no longer
  // stop before the place of that collision: braking distance = calcJudgeLineDistWithJerkLimit(v, a, common.max_accel,
  // max_jerk, delay_response_time), the 1st pass judge line's formula, against the first footprint touch of the lane the
  // collision is on (first attention lane -> the first attention stop line, second -> the second attention stop line; a
  // collision on neither -> the object's own place where it enters ego's way, less ego's front and the object's half
  // diagonal), + <tol> (default common.stopline_overshoot_margin, as upstream). The decision is then Safe for this cycle and
  // judged again in the next (nothing is latched here: the commit latches by its own conditions; a robot that slows below
  // <v_min> or can stop again gets the car's stop back; NERO_IX_STANDSTILL_REJUDGE, wrong_way_watch and the yield_revoke stop
  // run as before). While ego can still stop before the lane of any unsafe object, below <v_min>, during a stop / its hold,
  // for NERO_IX_SIGHT's blobs, NO_EXIT cars, wrong-way cars, traffic lights and occlusion: the car as before.
  // Log `[NERO_IX_NO_REONSET]` (2 /s) when it acts. Unset = the car.
  // 3rd field <pad m> (>= 0: on; Opus' b2, 2026-11-30): a collision stop that is kept but can no longer be made smoothly at
  // the car's place (the default stop line ahead, or ego's own position once past it: braking distance >= distance +
  // stopline_overshoot_margin; ix2 at 1078137: 0.6 m before the line at 1.64 m/s -> cmd -3.4 and a 1 m overrun anyway) is
  // put at ego + braking distance instead (upstream main's collision stop line "closest + braking_dist", #11445), if that
  // point is at least <pad> short of the place of EVERY unsafe object's collision (the lane lines / entry point above), and
  // held there until the stop ends (#11247's held stop pose). Else the car's stop. Log `[NERO_IX_SMOOTH_STOP]` once per stop.
  struct NeroNoReonset
  {
    double v_min{-1.0};
    double tol{-1.0};
    double pad{-1.0};
  };
  static const NeroNoReonset nero_nr = [] {
    NeroNoReonset r;
    if (const char * e = std::getenv("NERO_IX_NO_REONSET")) std::sscanf(e, "%lf,%lf,%lf", &r.v_min, &r.tol, &r.pad);
    return r;
  }();
  // the distance from ego (base link) to where ego must have stopped for an unsafe object: the first footprint touch of
  // the attention lane its collision is on, or its own entry into ego's way; nullopt = not this rule's case (the car's stop)
  const auto nero_place_of = [&](
                               const ObjectInfo & object_info, const CollisionInterval & unsafe,
                               const char ** where) -> std::optional<double> {
    const auto & o = object_info.predicted_object();
    if (wrong_way_ego_lane_object_uuids_.count(uuidKey(o.object_id)) > 0 || unsafe.path.empty()) return std::nullopt;
    const auto & ego_pos = planner_data_->current_odometry->pose.position;
    if (unsafe.lane_position == CollisionInterval::LanePosition::FIRST) {
      *where = "the first attention lane";
      return autoware::motion_utils::calcSignedArcLength(path->points, ego_pos, first_attention_stopline_idx);
    }
    if (
      unsafe.lane_position == CollisionInterval::LanePosition::SECOND &&
      intersection_stoplines.second_attention_stopline) {
      *where = "the second attention lane";
      return autoware::motion_utils::calcSignedArcLength(
        path->points, ego_pos, intersection_stoplines.second_attention_stopline.value());
    }
    *where = "where it enters ego's way";
    const auto & q = unsafe.path.at(std::min(unsafe.interval_position.first, unsafe.path.size() - 1));
    return autoware::motion_utils::calcSignedArcLength(path->points, ego_pos, q.position) -
           planner_data_->vehicle_info_.max_longitudinal_offset_m -
           0.5 * std::hypot(o.shape.dimensions.x, o.shape.dimensions.y);
  };
  const auto nero_braking_dist = [&]() {
    return planning_utils::calcJudgeLineDistWithJerkLimit(
      planner_data_->current_velocity->twist.linear.x, planner_data_->current_acceleration->accel.accel.linear.x,
      planner_param_.common.max_accel, planner_param_.common.max_jerk, planner_param_.common.delay_response_time);
  };
  const auto nero_node_logger = [&]() {
    std::string name = logger_.get_name();
    const auto dot = name.rfind('.');
    if (dot != std::string::npos) name = name.substr(0, dot);
    return rclcpp::get_logger(name);
  };
  {
    const double v = planner_data_->current_velocity->twist.linear.x;
    if (
      nero_nr.v_min > 0.0 && has_collision && !nero_was_stop && !nero_sight_.unsafe && !nero_nx_unsafe &&
      !has_traffic_light_ && !is_occlusion_state && v >= nero_nr.v_min) {
      const double tol = nero_nr.tol >= 0.0 ? nero_nr.tol : planner_param_.common.stopline_overshoot_margin;
      const double braking = nero_braking_dist();
      int n = 0;
      bool can_stop_for_one = false;
      double d_max = std::numeric_limits<double>::lowest();
      std::string id_max = "-";
      const char * where_max = "";
      for (const auto & object_info : object_info_manager_.attentionObjects()) {
        const auto unsafe = object_info->unsafe_info();  // (none for a car that is safe under traffic control)
        if (!unsafe) continue;
        ++n;
        const char * where = "";
        const auto d = nero_place_of(*object_info, unsafe.value(), &where);
        if (!d) {
          can_stop_for_one = true;
          break;
        }
        if (d.value() > d_max) {
          d_max = d.value();
          where_max = where;
          const auto & u = object_info->predicted_object().object_id.uuid;
          char id[16];
          std::snprintf(id, sizeof(id), "%02x%02x%02x%02x", u[0], u[1], u[2], u[3]);
          id_max = id;
        }
        if (d.value() + tol > braking) can_stop_for_one = true;
      }
      if (n > 0 && !can_stop_for_one) {
        has_collision = false;
        static std::map<lanelet::Id, double> last_log;
        const double now = clock_->now().seconds();
        auto & last = last_log[lane_id_];
        if (now - last >= 0.5 || now < last) {
          last = now;
          const auto & ego_pos = planner_data_->current_odometry->pose.position;
          RCLCPP_INFO(
            nero_node_logger(),
            "[NERO_IX_NO_REONSET] lane %ld ego (%.1f, %.1f) v %.2f a %+.2f: a stop needs %.1f m, %d unsafe object(s), the "
            "farthest place to stop before is %.1f m ahead (%s, %s; tol %.1f m): the collision stop is not started, ego goes on "
            "(default stop line %.1f m ahead, first attention lane %.1f m)",
            lane_id_, ego_pos.x, ego_pos.y, v, planner_data_->current_acceleration->accel.accel.linear.x, braking, n, d_max,
            id_max.c_str(), where_max, tol,
            autoware::motion_utils::calcSignedArcLength(path->points, ego_pos, default_stopline_idx),
            autoware::motion_utils::calcSignedArcLength(path->points, ego_pos, first_attention_stopline_idx));
        }
      }
    }
  }
  collision_state_machine_.setStateWithMarginTime(
    (has_collision || nero_sight_.unsafe) ? StateMachine::State::STOP : StateMachine::State::GO,
    logger_.get_child("collision state_machine"), *clock_);
  // NERO_IX_PRIORITY_NO_EXIT: a stop made only by such cars ends without the collision hold once each of them is judged
  // yielding again (seen braking toward its line: a late braker, a signal as for any car); anything else that was
  // unsafe meanwhile keeps the hold
  if (has_collision && !nero_was_stop) {
    nero_no_exit_only_stop_ = nero_nx_unsafe && !nero_other_unsafe;
    nero_no_exit_stop_uuids_ = nero_nx_unsafe_uuids;
  } else if (has_collision || nero_other_unsafe) {
    nero_no_exit_only_stop_ = nero_no_exit_only_stop_ && !nero_other_unsafe;
    nero_no_exit_stop_uuids_.insert(nero_nx_unsafe_uuids.begin(), nero_nx_unsafe_uuids.end());
  }
  if (
    !has_collision && nero_no_exit_only_stop_ && !nero_no_exit_stop_uuids_.empty() &&
    collision_state_machine_.getState() == StateMachine::State::STOP &&
    std::all_of(nero_no_exit_stop_uuids_.begin(), nero_no_exit_stop_uuids_.end(), [&](const auto & k) {
      return nero_priority_yield_uuids_.count(k) > 0;
    })) {
    collision_state_machine_.setState(StateMachine::State::GO);
    nero_no_exit_only_stop_ = false;
    nero_no_exit_stop_uuids_.clear();
    nero_no_exit_stop_pose_ = std::nullopt;
    RCLCPP_INFO(
      logger_, "[NERO_IX] priority no_exit: lane %ld the no-exit car is braking toward its line: stop released",
      lane_id_);
  }
  if (collision_state_machine_.getState() == StateMachine::State::GO) nero_no_exit_only_stop_ = false;
  // NERO_IX_YIELD_INTENT (yieldsignal, 2026-11-01): a collision stop whose every cause since it began now yields to ego
  // (braked, stands / crawls clear of ego's path: left out of the attention objects this cycle) ends without the
  // collision hold: the driver's stop is the signal (Ahmed 11-01). Anything else that was unsafe meanwhile (another car,
  // the sight rule) keeps the hold as before.
  if (nero_yield_intent::param().on) {
    std::set<std::string> unsafe_now;
    for (const auto & object_info : object_info_manager_.attentionObjects()) {
      if (object_info->unsafe_info()) unsafe_now.insert(uuidKey(object_info->predicted_object().object_id));
    }
    if (!nero_was_stop) {
      nero_yi_stop_causes_.clear();
      nero_yi_stop_other_ = false;
    }
    if (has_collision || nero_sight_.unsafe) {
      nero_yi_stop_causes_.insert(unsafe_now.begin(), unsafe_now.end());
      nero_yi_stop_other_ = nero_yi_stop_other_ || nero_sight_.unsafe || (has_collision && unsafe_now.empty());
    }
    if (
      !has_collision && !nero_sight_.unsafe && !nero_yi_stop_other_ && !nero_yi_stop_causes_.empty() &&
      collision_state_machine_.getState() == StateMachine::State::STOP &&
      std::all_of(nero_yi_stop_causes_.begin(), nero_yi_stop_causes_.end(), [&](const auto & k) {
        return nero_yi_yielders_.count(k) > 0;
      })) {
      collision_state_machine_.setState(StateMachine::State::GO);
      RCLCPP_INFO(
        logger_,
        "[NERO_IX] yield_intent: lane %ld the collision stop's %zu cause(s) all yield to ego now: stop released "
        "without the %.1f s hold",
        lane_id_, nero_yi_stop_causes_.size(), planner_param_.collision_detection.collision_detection_hold_time);
      nero_yi_stop_causes_.clear();
    }
    if (collision_state_machine_.getState() == StateMachine::State::GO) {
      nero_yi_stop_causes_.clear();
      nero_yi_stop_other_ = false;
    }
  }
  const bool has_collision_with_margin =
    collision_state_machine_.getState() == StateMachine::State::STOP;
  if (!has_collision_with_margin) nero_smooth_stop_pose_ = std::nullopt;  // NERO_IX_NO_REONSET 3rd field

  // NERO_IX_SIGHT: ego stood at its line clear of the first attention lane and is moving off. The stock collision stop
  // goes at ego's position, which the car's controller makes a docking stop (a_stop, then -3.4 m/s2 once 0.5 m past the
  // point; QUEUE SMS): if that stop would end inside the first attention lane (b01: a car published just after the
  // take-off stopped the robot ~1 m inside the priority lane and hit it there), ego goes through instead when it leaves
  // that lane before the colliding car / blob arrives (+go_margin_s; ego at a_go up to the path's speed) and no
  // colliding car is on a later attention lane;
  // otherwise (it can stop before the lane, or going through would not clear) the stock stop stays
  if (
    nero_sight_.in_scope && nero_sight_stood_clear_ && has_collision_with_margin && is_over_default_stopline &&
    planner_data_->current_velocity->twist.linear.x > 0.2) {
    static const std::array<double, 4> ad = [] {
      double q[9] = {-1.0, 1.5, 2.0, 0.8, 0.4, 3.0, 12.0, 0.5, 0.5};
      if (const char * e = std::getenv("NERO_IX_SIGHT")) {
        std::sscanf(
          e, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &q[0], &q[1], &q[2], &q[3], &q[4], &q[5], &q[6], &q[7], &q[8]);
      }
      return std::array<double, 4>{q[3], q[4], q[7], q[8]};
    }();
    constexpr double strong_stop_acc = 3.4;  // the car's pid strong stop after a 0.5 m overrun of the stop point
    // the stop the car really makes from here: for t_delay the robot keeps its current acceleration (the command
    // ramps down jerk-limited: b03 ls3 0.60 -> 0.78 m/s after the decision), then the docking stop
    const double v = planner_data_->current_velocity->twist.linear.x;
    const double a0 = std::max(0.0, planner_data_->current_acceleration->accel.accel.linear.x);
    const double d_touch = autoware::motion_utils::calcSignedArcLength(
      path->points, planner_data_->current_odometry->pose.position, first_attention_stopline_idx);
    const double v1 = v + a0 * ad[1];
    const double d_soft = v1 * v1 / (2.0 * ad[0]);
    const double d_need =
      v * ad[1] + 0.5 * a0 * ad[1] * ad[1] +
      (d_soft <= 0.5 ? d_soft : 0.5 + (v1 * v1 - 2.0 * ad[0] * 0.5) / (2.0 * strong_stop_acc));
    // ego's time to leave the first attention lane if it goes on: from v at a_go up to the path's own speed
    double t_go = 0.0;
    {
      double s_acc = 0.0;
      double v_cur = std::max(v, 0.1);
      const auto & pts = path->points;
      for (size_t i = closest_idx; i + 1 < pts.size() && s_acc < nero_sight_.d_exit; ++i) {
        const double ds = autoware_utils::calc_distance2d(pts.at(i), pts.at(i + 1));
        const double v_cap = std::max(0.3, static_cast<double>(pts.at(i + 1).point.longitudinal_velocity_mps));
        const double v_next = std::min(v_cap, std::sqrt(v_cur * v_cur + 2.0 * ad[2] * ds));
        t_go += ds / std::max(0.1, 0.5 * (v_cur + v_next));
        v_cur = v_next;
        s_acc += ds;
      }
    }
    // blobs count only while ego can stop short (see neroSightUpdate); here it cannot: the published cars decide
    double arrival = nero_sight_.can_stop_short ? nero_sight_.arrival : std::numeric_limits<double>::infinity();
    bool later_lane = false;  // a colliding car on a later attention lane: never go through toward it
    for (const auto & object_info : object_info_manager_.attentionObjects()) {
      if (const auto u = object_info->unsafe_info(); u) {
        arrival = std::min(arrival, u.value().interval_time.first);
        later_lane |= u.value().lane_position != CollisionInterval::LanePosition::FIRST;
      }
    }
    if (d_touch < d_need && !later_lane && arrival >= t_go + ad[3]) {
      is_permanent_go_ = true;
      RCLCPP_INFO(
        logger_,
        "[NERO_IX] sight lane %ld: moving off at %.2f m/s %.2f m before the first attention lane (a stop needs "
        "%.2f m): go through, ego leaves it in %.1f s, the car arrives in %.1f s",
        lane_id_, v, d_touch, d_need, t_go, arrival);
      return OverPassJudge{
        "nero_sight: a stop would end inside the first attention lane, ego leaves it before the car arrives",
        "go through"};
    }
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 500,
      "[NERO_IX] sight lane %ld: moving off at %.2f m/s %.2f m before the first attention lane (a stop needs %.2f m), "
      "the car arrives in %.1f s, ego would leave it in %.1f s%s: stock stop",
      lane_id_, v, d_touch, d_need, arrival, t_go, later_lane ? ", a car on a later lane" : "");
  }

  if (is_prioritized) {
    return FullyPrioritized{
      has_collision_with_margin, closest_idx, collision_stopline_idx, occlusion_stopline_idx,
      safety_report};
  }

  // Safe
  if (!is_occlusion_state && !has_collision_with_margin) {
    return Safe{closest_idx, collision_stopline_idx, occlusion_stopline_idx, occlusion_diag};
  }
  // Only collision
  if (!is_occlusion_state && has_collision_with_margin) {
    // NERO_IX_PRIORITY_NO_EXIT: a car that can take no way on goes straight across: ego stops where it keeps the margin
    // from that straight band (the default stop line is drawn for the turn lanes' area)
    auto nero_occlusion_stopline_idx = occlusion_stopline_idx;
    if (const auto nx_idx = neroNoExitStopIndex(path, interpolated_path_info, closest_idx)) {
      if (nx_idx.value() > closest_idx && nero_occlusion_stopline_idx >= nx_idx.value()) {
        ++nero_occlusion_stopline_idx;  // the inserted point shifts the indices after it
      }
      if (nx_idx.value() > closest_idx && collision_stopline_idx >= nx_idx.value()) ++collision_stopline_idx;
      collision_stopline_idx = std::min(collision_stopline_idx, nx_idx.value());
    } else if (nero_nr.pad >= 0.0 && !has_traffic_light_) {
      // NERO_IX_NO_REONSET 3rd field: the stop at ego + braking distance when the car's place can no longer be made smoothly
      const auto & ego_pose = planner_data_->current_odometry->pose;
      if (!nero_smooth_stop_pose_ && has_collision) {
        const double braking = nero_braking_dist();
        // from ego's own position (closest_idx is a point of the 2 m path: up to ~1 m off ego)
        const double d_car = std::max(
          0.0, autoware::motion_utils::calcSignedArcLength(path->points, ego_pose.position, collision_stopline_idx));
        if (d_car + planner_param_.common.stopline_overshoot_margin > braking && !nero_was_stop) {
          static std::map<lanelet::Id, double> last_ok_log;
          const double now = clock_->now().seconds();
          if (now - last_ok_log[lane_id_] >= 1.0 || now < last_ok_log[lane_id_]) {
            last_ok_log[lane_id_] = now;
            RCLCPP_INFO(
              nero_node_logger(), "[NERO_IX_SMOOTH_STOP] lane %ld v %.2f: the stop %.1f m ahead can be made (needs %.1f m): the car's stop",
              lane_id_, planner_data_->current_velocity->twist.linear.x, d_car, braking);
          }
        }
        if (d_car + planner_param_.common.stopline_overshoot_margin <= braking) {
          int n = 0;
          bool ok = true;
          double d_min = std::numeric_limits<double>::max();
          for (const auto & object_info : object_info_manager_.attentionObjects()) {
            const auto unsafe = object_info->unsafe_info();
            if (!unsafe) continue;
            ++n;
            const char * where = "";
            const auto d = nero_place_of(*object_info, unsafe.value(), &where);
            if (!d) {
              ok = false;
              break;
            }
            d_min = std::min(d_min, d.value());
          }
          const auto & path_ip = interpolated_path_info.path;
          if (!(ok && n > 0 && braking <= d_min - nero_nr.pad)) {
            RCLCPP_INFO(
              nero_node_logger(),
              "[NERO_IX_SMOOTH_STOP] lane %ld v %.2f: the stop %.1f m ahead cannot be made (needs %.1f m), but the nearest "
              "place of a collision is %.1f m ahead (pad %.1f, %d unsafe, %s): the car's stop",
              lane_id_, planner_data_->current_velocity->twist.linear.x, d_car, braking, d_min, nero_nr.pad, n,
              ok ? "all placed" : "one not placeable");
          }
          if (ok && n > 0 && braking <= d_min - nero_nr.pad && !path_ip.points.empty()) {
            const auto ego_ip = autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
              path_ip.points, ego_pose, planner_data_->ego_nearest_dist_threshold,
              planner_data_->ego_nearest_yaw_threshold);
            const size_t stop_ip = std::min(
              path_ip.points.size() - 1,
              ego_ip + static_cast<size_t>(std::ceil(braking / std::max(1e-3, interpolated_path_info.ds))));
            nero_smooth_stop_pose_ = path_ip.points.at(stop_ip).point.pose;
            RCLCPP_INFO(
              nero_node_logger(),
              "[NERO_IX_SMOOTH_STOP] lane %ld ego (%.1f, %.1f) v %.2f a %+.2f: the collision stop %.1f m ahead (%s) needs "
              "%.1f m: stop put %.1f m ahead at (%.1f, %.1f), the nearest place of a collision is %.1f m ahead (%d unsafe "
              "object(s), pad %.1f m)",
              lane_id_, ego_pose.position.x, ego_pose.position.y, planner_data_->current_velocity->twist.linear.x,
              planner_data_->current_acceleration->accel.accel.linear.x, d_car,
              is_over_default_stopline ? "ego's own position, past the default stop line" : "the default stop line",
              braking, braking, nero_smooth_stop_pose_->position.x, nero_smooth_stop_pose_->position.y, d_min, n,
              nero_nr.pad);
          }
        }
      }
      if (nero_smooth_stop_pose_) {
        std::optional<size_t> sm_idx = closest_idx;  // ego is at / past the point: the car's stop at its own position
        if (
          autoware::motion_utils::calcSignedArcLength(
            path->points, ego_pose.position, nero_smooth_stop_pose_->position) > 0.05) {
          sm_idx = util::insertPointIndex(
            nero_smooth_stop_pose_.value(), path, planner_data_->ego_nearest_dist_threshold,
            planner_data_->ego_nearest_yaw_threshold);
        }
        if (sm_idx) {
          if (sm_idx.value() > closest_idx && nero_occlusion_stopline_idx >= sm_idx.value()) {
            ++nero_occlusion_stopline_idx;  // the inserted point shifts the indices after it
          }
          collision_stopline_idx = sm_idx.value();
        }
      }
    }
    return NonOccludedCollisionStop{
      closest_idx, collision_stopline_idx, nero_occlusion_stopline_idx, occlusion_diag};
  }
  // Occluded
  // utility functions
  auto fromEgoDist = [&](const size_t index) {
    return autoware::motion_utils::calcSignedArcLength(path->points, closest_idx, index);
  };
  auto stoppedForDuration =
    [&](const size_t pos, const double duration, StateMachine & state_machine) {
      const double dist_stopline = fromEgoDist(pos);
      const bool approached_dist_stopline =
        (std::fabs(dist_stopline) < planner_param_.common.stopline_overshoot_margin);
      const bool over_stopline = (dist_stopline < 0.0);
      const bool is_stopped_duration = planner_data_->isVehicleStopped(duration);
      if (over_stopline || (is_stopped_duration && approached_dist_stopline)) {
        state_machine.setState(StateMachine::State::GO);
      }
      return state_machine.getState() == StateMachine::State::GO;
    };
  auto stoppedAtPosition = [&](const size_t pos, const double duration) {
    const double dist_stopline = fromEgoDist(pos);
    const bool approached_dist_stopline =
      (std::fabs(dist_stopline) < planner_param_.common.stopline_overshoot_margin);
    const bool over_stopline = (dist_stopline < -planner_param_.common.stopline_overshoot_margin);
    const bool is_stopped = planner_data_->isVehicleStopped(duration);
    return over_stopline || (is_stopped && approached_dist_stopline);
  };

  const auto occlusion_wo_tl_pass_judge_line_idx =
    intersection_stoplines.occlusion_wo_tl_pass_judge_line;
  const bool stopped_at_default_line = stoppedForDuration(
    default_stopline_idx, planner_param_.occlusion.temporal_stop_time_before_peeking,
    before_creep_state_machine_);
  if (stopped_at_default_line) {
    // ==========================================================================================
    // if specified the parameter occlusion.temporal_stop_before_attention_area OR
    // has_no_traffic_light_, ego will temporarily stop before entering attention area
    // ==========================================================================================
    const bool temporal_stop_before_attention_required =
      (planner_param_.occlusion.temporal_stop_before_attention_area || !has_traffic_light_)
        ? !stoppedForDuration(
            first_attention_stopline_idx,
            planner_param_.occlusion.temporal_stop_time_before_peeking,
            temporal_stop_before_attention_state_machine_)
        : false;
    if (!has_traffic_light_) {
      if (fromEgoDist(occlusion_wo_tl_pass_judge_line_idx) < 0) {
        // Nero c3 (wrong_way_watch): same as in the is_permanent_go_ branch above
        if (const auto ww_stop_idx = findWrongWayWatchStopIndex(*path, path_lanelets, closest_idx)) {
          return NonOccludedCollisionStop{
            closest_idx, ww_stop_idx.value(), ww_stop_idx.value(),
            "wrong_way_watch: wrong-way vehicle ahead on ego's lane"};
        }
        if (has_collision) {
          const std::string evasive_diag = generateEgoRiskEvasiveDiagnosis(
            *path, closest_idx, time_distance_array, too_late_detect_objects, misjudge_objects);
          return OverPassJudge{
            "already passed maximum peeking line in the absence of traffic light.\n" +
              safety_report,
            evasive_diag};
        }
        return OverPassJudge{
          "already passed maximum peeking line in the absence of traffic light safely",
          "no evasive action required"};
      }
      return OccludedAbsenceTrafficLight{
        is_occlusion_cleared_with_margin,
        has_collision_with_margin,
        temporal_stop_before_attention_required,
        closest_idx,
        first_attention_stopline_idx,
        occlusion_wo_tl_pass_judge_line_idx,
        occlusion_diag};
    }

    // ==========================================================================================
    // following remaining block is "has_traffic_light_"
    //
    // if ego is stuck by static occlusion in the presence of traffic light, start timeout count
    // ==========================================================================================
    const bool is_static_occlusion = std::holds_alternative<StaticallyOccluded>(occlusion_status);
    const bool is_stuck_by_static_occlusion =
      stoppedAtPosition(
        occlusion_stopline_idx, planner_param_.occlusion.temporal_stop_time_before_peeking) &&
      is_static_occlusion;
    if (has_collision_with_margin) {
      // if collision is detected, timeout is reset
      static_occlusion_timeout_state_machine_.setState(StateMachine::State::STOP);
    } else if (is_stuck_by_static_occlusion) {
      static_occlusion_timeout_state_machine_.setStateWithMarginTime(
        StateMachine::State::GO, logger_.get_child("static_occlusion"), *clock_);
    }
    const bool release_static_occlusion_stuck =
      (static_occlusion_timeout_state_machine_.getState() == StateMachine::State::GO);
    if (!has_collision_with_margin && release_static_occlusion_stuck) {
      return Safe{closest_idx, collision_stopline_idx, occlusion_stopline_idx, occlusion_diag};
    }
    // occlusion_status is either STATICALLY_OCCLUDED or DYNAMICALLY_OCCLUDED
    const double max_timeout =
      planner_param_.occlusion.static_occlusion_with_traffic_light_timeout +
      planner_param_.occlusion.occlusion_detection_hold_time;
    const std::optional<double> static_occlusion_timeout =
      is_stuck_by_static_occlusion
        ? std::make_optional<double>(
            max_timeout - static_occlusion_timeout_state_machine_.getDuration() -
            occlusion_stop_state_machine_.getDuration())
        : (is_static_occlusion ? std::make_optional<double>(max_timeout) : std::nullopt);
    if (has_collision_with_margin) {
      return OccludedCollisionStop{
        is_occlusion_cleared_with_margin,
        temporal_stop_before_attention_required,
        closest_idx,
        collision_stopline_idx,
        first_attention_stopline_idx,
        occlusion_stopline_idx,
        static_occlusion_timeout,
        occlusion_diag};
    } else {
      return PeekingTowardOcclusion{
        is_occlusion_cleared_with_margin,
        temporal_stop_before_attention_required,
        closest_idx,
        collision_stopline_idx,
        first_attention_stopline_idx,
        occlusion_stopline_idx,
        static_occlusion_timeout,
        occlusion_diag};
    }
  } else {
    const auto occlusion_stopline =
      (planner_param_.occlusion.temporal_stop_before_attention_area || !has_traffic_light_)
        ? first_attention_stopline_idx
        : occlusion_stopline_idx;
    return FirstWaitBeforeOcclusion{
      is_occlusion_cleared_with_margin, closest_idx, default_stopline_idx, occlusion_stopline,
      occlusion_diag};
  }
}

// template-specification based visitor pattern
// https://en.cppreference.com/w/cpp/utility/variant/visit
template <class... Ts>
struct VisitorSwitch : Ts...
{
  using Ts::operator()...;
};
template <class... Ts>
VisitorSwitch(Ts...) -> VisitorSwitch<Ts...>;

template <typename T>
void prepareRTCByDecisionResult(
  [[maybe_unused]] const T & result,
  [[maybe_unused]] const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  [[maybe_unused]] bool * default_safety, [[maybe_unused]] double * default_distance,
  [[maybe_unused]] bool * occlusion_safety, [[maybe_unused]] double * occlusion_distance)
{
  static_assert("Unsupported type passed to prepareRTCByDecisionResult");
  return;
}

template <>
void prepareRTCByDecisionResult(
  [[maybe_unused]] const InternalError & result,
  [[maybe_unused]] const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  [[maybe_unused]] bool * default_safety, [[maybe_unused]] double * default_distance,
  [[maybe_unused]] bool * occlusion_safety, [[maybe_unused]] double * occlusion_distance)
{
  return;
}

template <>
void prepareRTCByDecisionResult(
  [[maybe_unused]] const OverPassJudge & result,
  [[maybe_unused]] const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  [[maybe_unused]] bool * default_safety, [[maybe_unused]] double * default_distance,
  [[maybe_unused]] bool * occlusion_safety, [[maybe_unused]] double * occlusion_distance)
{
  return;
}

template <>
void prepareRTCByDecisionResult(
  const StuckStop & result, const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  bool * default_safety, double * default_distance, bool * occlusion_safety,
  double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "StuckStop");
  const auto closest_idx = result.closest_idx;
  const auto stopline_idx = result.stuck_stopline_idx;
  *default_safety = false;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, stopline_idx);
  *occlusion_safety = true;
  if (result.occlusion_stopline_idx) {
    const auto occlusion_stopline_idx = result.occlusion_stopline_idx.value();
    *occlusion_distance =
      autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, occlusion_stopline_idx);
  }
  return;
}

template <>
void prepareRTCByDecisionResult(
  const YieldStuckStop & result, const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  bool * default_safety, double * default_distance, bool * occlusion_safety,
  [[maybe_unused]] double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "YieldStuckStop");
  const auto closest_idx = result.closest_idx;
  const auto stopline_idx = result.stuck_stopline_idx;
  *default_safety = false;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, stopline_idx);
  *occlusion_safety = true;
  return;
}

template <>
void prepareRTCByDecisionResult(
  const NonOccludedCollisionStop & result,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, bool * default_safety,
  double * default_distance, bool * occlusion_safety, double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "NonOccludedCollisionStop");
  const auto closest_idx = result.closest_idx;
  const auto collision_stopline_idx = result.collision_stopline_idx;
  *default_safety = false;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, collision_stopline_idx);
  const auto occlusion_stopline = result.occlusion_stopline_idx;
  *occlusion_safety = true;
  *occlusion_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, occlusion_stopline);
  return;
}

template <>
void prepareRTCByDecisionResult(
  const FirstWaitBeforeOcclusion & result,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, bool * default_safety,
  double * default_distance, bool * occlusion_safety, double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "FirstWaitBeforeOcclusion");
  const auto closest_idx = result.closest_idx;
  const auto first_stopline_idx = result.first_stopline_idx;
  const auto occlusion_stopline_idx = result.occlusion_stopline_idx;
  *default_safety = false;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, first_stopline_idx);
  *occlusion_safety = result.is_actually_occlusion_cleared;
  *occlusion_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, occlusion_stopline_idx);
  return;
}

template <>
void prepareRTCByDecisionResult(
  const PeekingTowardOcclusion & result,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, bool * default_safety,
  double * default_distance, bool * occlusion_safety, double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "PeekingTowardOcclusion");
  const auto closest_idx = result.closest_idx;
  const auto collision_stopline_idx = result.collision_stopline_idx;
  const auto occlusion_stopline_idx = result.occlusion_stopline_idx;
  *default_safety = true;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, collision_stopline_idx);
  *occlusion_safety = result.is_actually_occlusion_cleared;
  *occlusion_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, occlusion_stopline_idx);
  return;
}

template <>
void prepareRTCByDecisionResult(
  const OccludedAbsenceTrafficLight & result,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, bool * default_safety,
  double * default_distance, bool * occlusion_safety, double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "OccludedAbsenceTrafficLight");
  const auto closest_idx = result.closest_idx;
  const auto collision_stopline_idx = result.closest_idx;
  *default_safety = !result.collision_detected;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, collision_stopline_idx);
  *occlusion_safety = result.is_actually_occlusion_cleared;
  *occlusion_distance = 0;
  return;
}

template <>
void prepareRTCByDecisionResult(
  const OccludedCollisionStop & result,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, bool * default_safety,
  double * default_distance, bool * occlusion_safety, double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "OccludedCollisionStop");
  const auto closest_idx = result.closest_idx;
  const auto collision_stopline_idx = result.collision_stopline_idx;
  const auto occlusion_stopline_idx = result.occlusion_stopline_idx;
  *default_safety = false;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, collision_stopline_idx);
  *occlusion_safety = result.is_actually_occlusion_cleared;
  *occlusion_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, occlusion_stopline_idx);
  return;
}

template <>
void prepareRTCByDecisionResult(
  const Safe & result, const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  bool * default_safety, double * default_distance, bool * occlusion_safety,
  double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "Safe");
  const auto closest_idx = result.closest_idx;
  const auto collision_stopline_idx = result.collision_stopline_idx;
  const auto occlusion_stopline_idx = result.occlusion_stopline_idx;
  *default_safety = true;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, collision_stopline_idx);
  *occlusion_safety = true;
  *occlusion_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, occlusion_stopline_idx);
  return;
}

template <>
void prepareRTCByDecisionResult(
  const FullyPrioritized & result,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, bool * default_safety,
  double * default_distance, bool * occlusion_safety, double * occlusion_distance)
{
  RCLCPP_DEBUG(rclcpp::get_logger("prepareRTCByDecisionResult"), "FullyPrioritized");
  const auto closest_idx = result.closest_idx;
  const auto collision_stopline_idx = result.collision_stopline_idx;
  const auto occlusion_stopline_idx = result.occlusion_stopline_idx;
  *default_safety = !result.collision_detected;
  *default_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, collision_stopline_idx);
  *occlusion_safety = true;
  *occlusion_distance =
    autoware::motion_utils::calcSignedArcLength(path.points, closest_idx, occlusion_stopline_idx);
}

void IntersectionModule::prepareRTCStatus(
  const DecisionResult & decision_result,
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path)
{
  bool default_safety = true;
  double default_distance = std::numeric_limits<double>::lowest();
  std::visit(
    VisitorSwitch{[&](const auto & decision) {
      prepareRTCByDecisionResult(
        decision, path, &default_safety, &default_distance, &occlusion_safety_,
        &occlusion_stop_distance_);
    }},
    decision_result);
  setSafe(default_safety);
  setDistance(default_distance);
  occlusion_first_stop_required_ =
    std::holds_alternative<FirstWaitBeforeOcclusion>(decision_result);
}

template <typename T>
void reactRTCApprovalByDecisionResult(
  [[maybe_unused]] const bool rtc_default_approved,
  [[maybe_unused]] const bool rtc_occlusion_approved, [[maybe_unused]] const T & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  [[maybe_unused]] const double baselink2front,
  [[maybe_unused]] autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  [[maybe_unused]] planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  [[maybe_unused]] IntersectionModule::DebugData * debug_data)
{
  static_assert("Unsupported type passed to reactRTCByDecisionResult");
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  [[maybe_unused]] const bool rtc_default_approved,
  [[maybe_unused]] const bool rtc_occlusion_approved,
  [[maybe_unused]] const InternalError & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  [[maybe_unused]] const double baselink2front,
  [[maybe_unused]] autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  [[maybe_unused]] planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  [[maybe_unused]] IntersectionModule::DebugData * debug_data)
{
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  [[maybe_unused]] const bool rtc_default_approved,
  [[maybe_unused]] const bool rtc_occlusion_approved,
  [[maybe_unused]] const OverPassJudge & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  [[maybe_unused]] const double baselink2front,
  [[maybe_unused]] autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  [[maybe_unused]] planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  [[maybe_unused]] IntersectionModule::DebugData * debug_data)
{
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved,
  const StuckStop & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  const double baselink2front, autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "StuckStop, approval = (default: %d, occlusion: %d)", rtc_default_approved,
    rtc_occlusion_approved);
  const auto closest_idx = decision_result.closest_idx;
  if (!rtc_default_approved) {
    // use default_rtc uuid for stuck vehicle detection
    const auto stopline_idx = decision_result.stuck_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->collision_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(pure StuckStop)");
    }
  }
  if (!rtc_occlusion_approved && decision_result.occlusion_stopline_idx) {
    const auto occlusion_stopline_idx = decision_result.occlusion_stopline_idx.value();
    planning_utils::setVelocityFromIndex(occlusion_stopline_idx, 0.0, path);
    debug_data->occlusion_stop_wall_pose =
      planning_utils::getAheadPose(occlusion_stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(closest_idx).point.pose,
        path->points.at(occlusion_stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(StuckStop with occlusion)");
    }
  }
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved,
  const YieldStuckStop & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  const double baselink2front, autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "YieldStuckStop, approval = (default: %d, occlusion: %d)", rtc_default_approved,
    rtc_occlusion_approved);
  const auto closest_idx = decision_result.closest_idx;
  if (!rtc_default_approved) {
    // use default_rtc uuid for stuck vehicle detection
    const auto stopline_idx = decision_result.stuck_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->collision_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(Yield Stuck)");
    }
  }
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved,
  const NonOccludedCollisionStop & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  const double baselink2front, autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "NonOccludedCollisionStop, approval = (default: %d, occlusion: %d)", rtc_default_approved,
    rtc_occlusion_approved);
  if (!rtc_default_approved) {
    const auto stopline_idx = decision_result.collision_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->collision_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(CollisionStop)");
    }
  }
  if (!rtc_occlusion_approved) {
    const auto stopline_idx = decision_result.occlusion_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->occlusion_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(CollisionStop with occlusion)");
    }
  }
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved,
  const FirstWaitBeforeOcclusion & decision_result,
  const IntersectionModule::PlannerParam & planner_param, const double baselink2front,
  autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "FirstWaitBeforeOcclusion, approval = (default: %d, occlusion: %d)", rtc_default_approved,
    rtc_occlusion_approved);
  if (!rtc_default_approved) {
    const auto stopline_idx = decision_result.first_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->occlusion_first_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(FirstWaitBeforeOcclusion with collision)");
    }
  }
  if (!rtc_occlusion_approved) {
    if (planner_param.occlusion.creep_during_peeking.enable) {
      const size_t occlusion_peeking_stopline = decision_result.occlusion_stopline_idx;
      const size_t closest_idx = decision_result.closest_idx;
      for (size_t i = closest_idx; i < occlusion_peeking_stopline; i++) {
        planning_utils::setVelocityFromIndex(
          i, planner_param.occlusion.creep_during_peeking.creep_velocity, path);
      }
    }
    const auto stopline_idx = decision_result.occlusion_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->occlusion_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(FirstWaitBeforeOcclusion with occlusion)");
    }
  }
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved,
  const PeekingTowardOcclusion & decision_result,
  const IntersectionModule::PlannerParam & planner_param, const double baselink2front,
  autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "PeekingTowardOcclusion, approval = (default: %d, occlusion: %d)", rtc_default_approved,
    rtc_occlusion_approved);
  // NOTE: creep_velocity should be inserted first at closest_idx if !rtc_default_approved
  if (!rtc_occlusion_approved) {
    const size_t occlusion_peeking_stopline =
      decision_result.temporal_stop_before_attention_required
        ? decision_result.first_attention_stopline_idx
        : decision_result.occlusion_stopline_idx;
    if (planner_param.occlusion.creep_during_peeking.enable) {
      const size_t closest_idx = decision_result.closest_idx;
      for (size_t i = closest_idx; i < occlusion_peeking_stopline; i++) {
        planning_utils::setVelocityFromIndex(
          i, planner_param.occlusion.creep_during_peeking.creep_velocity, path);
      }
    }
    planning_utils::setVelocityFromIndex(occlusion_peeking_stopline, 0.0, path);
    debug_data->occlusion_stop_wall_pose =
      planning_utils::getAheadPose(occlusion_peeking_stopline, baselink2front, *path);
    debug_data->static_occlusion_with_traffic_light_timeout =
      decision_result.static_occlusion_timeout;
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(occlusion_peeking_stopline).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(PeekingToOcclusion)");
    }
  }
  if (!rtc_default_approved) {
    const auto stopline_idx = decision_result.collision_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->collision_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(PeekingToOcclusion while stopping for collision)");
    }
  }
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved,
  const OccludedCollisionStop & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  const double baselink2front, autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "OccludedCollisionStop, approval = (default: %d, occlusion: %d)", rtc_default_approved,
    rtc_occlusion_approved);
  if (!rtc_default_approved) {
    const auto stopline_idx = decision_result.collision_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->collision_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(CollisionStop with occlusion)");
    }
  }
  if (!rtc_occlusion_approved) {
    const auto stopline_idx = decision_result.temporal_stop_before_attention_required
                                ? decision_result.first_attention_stopline_idx
                                : decision_result.occlusion_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->occlusion_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    debug_data->static_occlusion_with_traffic_light_timeout =
      decision_result.static_occlusion_timeout;
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(CollisionStop with occlusion)");
    }
  }
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved,
  const OccludedAbsenceTrafficLight & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  const double baselink2front, autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "OccludedAbsenceTrafficLight, approval = (default: %d, occlusion: %d)", rtc_default_approved,
    rtc_occlusion_approved);
  if (!rtc_default_approved) {
    const auto stopline_idx = decision_result.closest_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->collision_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/,
        "intersection(Occlusion without traffic light, collision detected)");
    }
  }
  if (!rtc_occlusion_approved && decision_result.temporal_stop_before_attention_required) {
    const auto stopline_idx = decision_result.first_attention_area_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->occlusion_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(Occlusion without traffic light)");
    }
  }
  if (!rtc_occlusion_approved && !decision_result.temporal_stop_before_attention_required) {
    const auto closest_idx = decision_result.closest_idx;
    const auto peeking_limit_line = decision_result.peeking_limit_line_idx;
    for (auto i = closest_idx; i <= peeking_limit_line; ++i) {
      planning_utils::setVelocityFromIndex(
        i, planner_param.occlusion.creep_velocity_without_traffic_light, path);
    }
    debug_data->absence_traffic_light_creep_wall =
      planning_utils::getAheadPose(closest_idx, baselink2front, *path);
  }
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved, const Safe & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  const double baselink2front, autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "Safe, approval = (default: %d, occlusion: %d)", rtc_default_approved, rtc_occlusion_approved);
  if (!rtc_default_approved) {
    const auto stopline_idx = decision_result.collision_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->collision_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(Safe, but RTC interrupted for collision)");
    }
  }
  if (!rtc_occlusion_approved) {
    const auto stopline_idx = decision_result.occlusion_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->occlusion_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(Safe, but RTC interrupted for occlusion)");
    }
  }
  return;
}

template <>
void reactRTCApprovalByDecisionResult(
  const bool rtc_default_approved, const bool rtc_occlusion_approved,
  const FullyPrioritized & decision_result,
  [[maybe_unused]] const IntersectionModule::PlannerParam & planner_param,
  const double baselink2front, autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  planning_factor_interface::PlanningFactorInterface * planning_factor_interface,
  IntersectionModule::DebugData * debug_data)
{
  RCLCPP_DEBUG(
    rclcpp::get_logger("reactRTCApprovalByDecisionResult"),
    "FullyPrioritized, approval = (default: %d, occlusion: %d)", rtc_default_approved,
    rtc_occlusion_approved);
  if (!rtc_default_approved) {
    const auto stopline_idx = decision_result.collision_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->collision_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/, "intersection(FullyPrioritized, collision detected)");
    }
  }
  if (!rtc_occlusion_approved) {
    const auto stopline_idx = decision_result.occlusion_stopline_idx;
    planning_utils::setVelocityFromIndex(stopline_idx, 0.0, path);
    debug_data->occlusion_stop_wall_pose =
      planning_utils::getAheadPose(stopline_idx, baselink2front, *path);
    {
      planning_factor_interface->add(
        path->points, path->points.at(decision_result.closest_idx).point.pose,
        path->points.at(stopline_idx).point.pose,
        autoware_internal_planning_msgs::msg::PlanningFactor::STOP,
        autoware_internal_planning_msgs::msg::SafetyFactorArray{}, true /*is_driving_forward*/, 0.0,
        0.0 /*shift distance*/,
        "intersection(FullyPrioritized, RTC for occlusion is interrupting)");
    }
  }
  return;
}

void IntersectionModule::reactRTCApproval(
  const DecisionResult & decision_result,
  autoware_internal_planning_msgs::msg::PathWithLaneId * path)
{
  const double baselink2front = planner_data_->vehicle_info_.max_longitudinal_offset_m;
  std::visit(
    VisitorSwitch{[&](const auto & decision) {
      reactRTCApprovalByDecisionResult(
        activated_, occlusion_activated_, decision, planner_param_, baselink2front, path,
        planning_factor_interface_.get(), &debug_data_);
    }},
    decision_result);
  return;
}

bool IntersectionModule::isGreenSolidOn() const
{
  using TrafficSignalElement = autoware_perception_msgs::msg::TrafficLightElement;

  if (!last_tl_valid_observation_) {
    return false;
  }
  const auto & tl_info = last_tl_valid_observation_.value();
  for (auto && tl_light : tl_info.signal.elements) {
    if (
      tl_light.color == TrafficSignalElement::GREEN &&
      tl_light.shape == TrafficSignalElement::CIRCLE) {
      return true;
    }
  }
  return false;
}

IntersectionModule::TrafficPrioritizedLevel IntersectionModule::getTrafficPrioritizedLevel() const
{
  using TrafficSignalElement = autoware_perception_msgs::msg::TrafficLightElement;

  auto corresponding_arrow = [&](const TrafficSignalElement & element) {
    if (turn_direction_ == "straight" && element.shape == TrafficSignalElement::UP_ARROW) {
      return true;
    }
    if (turn_direction_ == "left" && element.shape == TrafficSignalElement::LEFT_ARROW) {
      return true;
    }
    if (turn_direction_ == "right" && element.shape == TrafficSignalElement::RIGHT_ARROW) {
      return true;
    }
    return false;
  };

  // ==========================================================================================
  // if no traffic light information has been available, it is UNKNOWN state which is treated as
  // NOT_PRIORITIZED
  //
  // if there has been any information available in the past more than once, the last valid
  // information is kept and used for planning
  // ==========================================================================================
  auto level = TrafficPrioritizedLevel::NOT_PRIORITIZED;
  if (last_tl_valid_observation_) {
    auto color = TrafficSignalElement::GREEN;
    const auto & tl_info = last_tl_valid_observation_.value();
    bool has_amber_signal{false};
    for (auto && tl_light : tl_info.signal.elements) {
      if (
        tl_light.color == TrafficSignalElement::AMBER &&
        tl_light.shape == TrafficSignalElement::CIRCLE) {
        has_amber_signal = true;
      }
      if (
        (tl_light.color == TrafficSignalElement::RED &&
         tl_light.shape == TrafficSignalElement::CIRCLE) ||
        (tl_light.color == TrafficSignalElement::GREEN && corresponding_arrow(tl_light))) {
        // NOTE: Return here since the red signal has the highest priority.
        level = TrafficPrioritizedLevel::FULLY_PRIORITIZED;
        color = TrafficSignalElement::RED;
        break;
      }
    }
    if (has_amber_signal) {
      level = TrafficPrioritizedLevel::PARTIALLY_PRIORITIZED;
      color = TrafficSignalElement::AMBER;
    }
    if (tl_id_and_point_) {
      const auto [tl_id, point] = tl_id_and_point_.value();
      debug_data_.traffic_light_observation =
        std::make_tuple(planner_data_->current_odometry->pose, point, tl_id, color);
    }
  }
  return level;
}

void IntersectionModule::updateTrafficSignalObservation()
{
  const auto lanelet_map_ptr = planner_data_->route_handler_->getLaneletMapPtr();
  const auto & lane = lanelet_map_ptr->laneletLayer.get(lane_id_);

  if (!tl_id_and_point_) {
    for (auto && tl_reg_elem :
         lane.regulatoryElementsAs<lanelet::autoware::AutowareTrafficLight>()) {
      for (const auto & ls : tl_reg_elem->lightBulbs()) {
        if (ls.hasAttribute("traffic_light_id")) {
          tl_id_and_point_ = std::make_pair(tl_reg_elem->id(), ls.front());
          break;
        }
      }
    }
  }
  if (!tl_id_and_point_) {
    // this lane has no traffic light
    return;
  }
  const auto [tl_id, point] = tl_id_and_point_.value();
  const auto tl_info_opt =
    planner_data_->getTrafficSignal(tl_id, true /* traffic light module keeps last observation*/);
  if (!tl_info_opt) {
    // the info of this traffic light is not available
    return;
  }
  last_tl_valid_observation_ = tl_info_opt.value();
  internal_debug_data_.tl_observation = tl_info_opt.value();
}

std::optional<size_t> IntersectionModule::neroNoExitStopIndex(
  autoware_internal_planning_msgs::msg::PathWithLaneId * path,
  const InterpolatedPathInfo & interpolated_path_info, const size_t closest_idx)
{
  // NERO_IX_PRIORITY_NO_EXIT=<margin m>: see scene_intersection_collision.cpp
  static const double margin = [] {
    const char * v = std::getenv("NERO_IX_PRIORITY_NO_EXIT");
    return (v == nullptr || std::string(v).empty()) ? -1.0 : std::atof(v);
  }();
  if (margin <= 0.0 || path->points.empty()) return std::nullopt;
  static const bool dbg_nx = [] {  // NERO_IX_PRIORITY_DEBUG=1: log only
    const char * v = std::getenv("NERO_IX_PRIORITY_DEBUG");
    return v != nullptr && std::string(v) == "1";
  }();
  const double now = nero_creep_steady_now();
  std::vector<const autoware_utils::Polygon2d *> bands;
  for (const auto & object_info : object_info_manager_.attentionObjects()) {
    if (!object_info->unsafe_info()) continue;
    const auto it = nero_no_exit_bands_.find(uuidKey(object_info->predicted_object().object_id));
    if (it != nero_no_exit_bands_.end()) bands.push_back(&it->second);
  }
  const auto & ego_pose = planner_data_->current_odometry->pose;
  if (!bands.empty()) {
    // the last pose along ego's path whose footprint, grown by the margin, is clear of every band
    const auto & path_ip = interpolated_path_info.path;
    if (path_ip.points.empty()) return std::nullopt;
    const auto local_footprint = planner_data_->vehicle_info_.createFootprint(margin, margin);
    const size_t ego_ip = autoware::motion_utils::findNearestIndex(path_ip.points, ego_pose.position);
    const size_t n_max = static_cast<size_t>(30.0 / std::max(0.05, interpolated_path_info.ds));
    std::optional<size_t> clear_ip{std::nullopt};
    bool hit = false;
    double yaw = tf2::getYaw(ego_pose.orientation);
    for (size_t i = ego_ip; i < path_ip.points.size() && i < ego_ip + n_max; ++i) {
      // heading from the path's own geometry (an interpolated point's stored orientation can be degenerate at a
      // duplicated stop-line point)
      auto pose = path_ip.points.at(i).point.pose;
      const auto & a = path_ip.points.at(i == 0 ? 0 : i - 1).point.pose.position;
      const auto & b = path_ip.points.at(std::min(i + 1, path_ip.points.size() - 1)).point.pose.position;
      if (std::hypot(b.x - a.x, b.y - a.y) > 1e-3) yaw = std::atan2(b.y - a.y, b.x - a.x);
      pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
      const auto fp = autoware_utils::transform_vector(local_footprint, autoware_utils::pose2transform(pose));
      if (std::any_of(bands.begin(), bands.end(), [&](const auto * band) { return bg::intersects(fp, *band); })) {
        hit = true;
        break;
      }
      clear_ip = i;
    }
    if (!hit) return std::nullopt;  // the band does not reach ego's path ahead: the default stop line holds
    if (!clear_ip) {
      nero_no_exit_stop_pose_ = ego_pose;  // ego is already within the margin: stop where it is
    } else {
      nero_no_exit_stop_pose_ = path_ip.points.at(clear_ip.value()).point.pose;
      nero_no_exit_stop_pose_->orientation = ego_pose.orientation;  // only its position is used (path index)
    }
    if (dbg_nx) {
      RCLCPP_INFO(
        logger_, "[NERO_IX] priority no_exit dbg: lane %ld ego_ip %zu of %zu, clear_ip %ld, ego (%.2f, %.2f), stop (%.2f, %.2f)",
        lane_id_, ego_ip, path_ip.points.size(), clear_ip ? static_cast<long>(clear_ip.value()) : -1L,
        ego_pose.position.x, ego_pose.position.y, nero_no_exit_stop_pose_->position.x,
        nero_no_exit_stop_pose_->position.y);
    }
    if (now - nero_no_exit_stop_time_ > 1.5) {
      RCLCPP_INFO(
        logger_, "[NERO_IX] priority no_exit: lane %ld stops %.1f m ahead, %.1f m clear of a no-exit car's straight path",
        lane_id_,
        autoware::motion_utils::calcSignedArcLength(
          path->points, ego_pose.position, nero_no_exit_stop_pose_->position),
        margin);
    }
    nero_no_exit_stop_time_ = now;
  } else if (!nero_no_exit_stop_pose_ || now - nero_no_exit_stop_time_ > 1.5) {
    nero_no_exit_stop_pose_ = std::nullopt;  // kept for the collision hold only
    return std::nullopt;
  }
  const double dist = autoware::motion_utils::calcSignedArcLength(
    path->points, ego_pose.position, nero_no_exit_stop_pose_->position);
  if (dist <= 0.05) return closest_idx;
  return util::insertPointIndex(
    nero_no_exit_stop_pose_.value(), path, planner_data_->ego_nearest_dist_threshold,
    planner_data_->ego_nearest_yaw_threshold);
}

std::optional<size_t> IntersectionModule::findWrongWayWatchStopIndex(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
  const PathLanelets & path_lanelets, const size_t closest_idx)
{
  // ==========================================================================================
  // Nero c3 (wrong_way_watch)
  // ==========================================================================================
  const auto & ww = planner_param_.collision_detection.wrong_way_watch;
  if (!ww.enable || wrong_way_ego_lane_object_uuids_.empty() || path.points.empty()) {
    wrong_way_stop_point_ = std::nullopt;
    return std::nullopt;
  }
  const auto & concat_lanelets = path_lanelets.all;
  const auto & ego_pose = planner_data_->current_odometry->pose;
  const double ego_s = lanelet::utils::getArcCoordinates(concat_lanelets, ego_pose).length;
  const double baselink2front = planner_data_->vehicle_info_.max_longitudinal_offset_m;

  // free distance along ego's path from ego's front to the nearest UNSAFE wrong-way object ahead
  std::optional<double> min_gap{std::nullopt};
  for (const auto & object_info : object_info_manager_.attentionObjects()) {
    const auto & object = object_info->predicted_object();
    if (wrong_way_ego_lane_object_uuids_.count(uuidKey(object.object_id)) == 0) {
      continue;
    }
    if (!object_info->unsafe_info()) {
      continue;  // its predicted footprint does not reach ego's remaining path
    }
    const double obj_s =
      lanelet::utils::getArcCoordinates(
        concat_lanelets, object.kinematics.initial_pose_with_covariance.pose)
        .length;
    if (obj_s <= ego_s) {
      continue;  // behind ego (e.g. it has already passed ego): no head-on threat
    }
    const double gap = obj_s - ego_s - baselink2front - object.shape.dimensions.x / 2.0;
    if (!min_gap || gap < min_gap.value()) {
      min_gap = gap;
    }
  }
  if (!min_gap) {
    wrong_way_stop_point_ = std::nullopt;
    return std::nullopt;
  }

  const auto & ego_pos = ego_pose.position;
  // keep the stop point latched while the threat persists, so it does not creep with ego
  if (wrong_way_stop_point_) {
    const double dist_to_latched = autoware::motion_utils::calcSignedArcLength(
      path.points, ego_pos, wrong_way_stop_point_.value());
    if (dist_to_latched <= 0.0) {
      return closest_idx;
    }
    const size_t nearest_idx =
      autoware::motion_utils::findNearestIndex(path.points, wrong_way_stop_point_.value());
    return std::max(closest_idx, nearest_idx);
  }

  // braking distance (incl. response delay) at the allowed deceleration
  const double v = std::max(0.0, planner_data_->current_velocity->twist.linear.x);
  const double decel = std::max(ww.max_decel, 0.1);
  const double braking_dist =
    v * planner_param_.common.delay_response_time + v * v / (2.0 * decel);
  if (braking_dist > min_gap.value()) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000,
      "wrong_way_watch: wrong-way vehicle %.1f m ahead but stopping needs %.1f m at %.1f m/s^2, "
      "keep going (OverPassJudge)",
      min_gap.value(), braking_dist, decel);
    return std::nullopt;
  }
  // first path point at least braking_dist ahead of ego, but not beyond the free gap
  size_t stop_idx = path.points.size() - 1;
  for (size_t i = closest_idx; i < path.points.size(); ++i) {
    if (autoware::motion_utils::calcSignedArcLength(path.points, ego_pos, i) >= braking_dist) {
      stop_idx = i;
      break;
    }
  }
  if (
    stop_idx > closest_idx &&
    autoware::motion_utils::calcSignedArcLength(path.points, ego_pos, stop_idx) > min_gap.value()) {
    --stop_idx;
  }
  wrong_way_stop_point_ = path.points.at(stop_idx).point.pose.position;
  RCLCPP_WARN(
    logger_,
    "wrong_way_watch: STOP for wrong-way vehicle %.1f m ahead (braking %.1f m at %.1f m/s, "
    "max_decel %.1f)",
    min_gap.value(), braking_dist, v, decel);
  return stop_idx;
}

IntersectionModule::PassJudgeStatus IntersectionModule::isOverPassJudgeLinesStatus(
  const autoware_internal_planning_msgs::msg::PathWithLaneId & path, const bool is_occlusion_state,
  const IntersectionStopLines & intersection_stoplines)
{
  const auto & current_pose = planner_data_->current_odometry->pose;
  const auto closest_idx = intersection_stoplines.closest_idx;
  const auto default_stopline_idx = intersection_stoplines.default_stopline.value();
  const auto first_pass_judge_line_idx = intersection_stoplines.first_pass_judge_line;
  const auto occlusion_wo_tl_pass_judge_line_idx =
    intersection_stoplines.occlusion_wo_tl_pass_judge_line;
  const auto occlusion_stopline_idx = intersection_stoplines.occlusion_peeking_stopline.value();
  const size_t pass_judge_line_idx = [&]() {
    if (planner_param_.occlusion.enable) {
      if (has_traffic_light_) {
        // ==========================================================================================
        // if ego passed the first_pass_judge_line while it is peeking to occlusion, then its
        // position is changed to occlusion_stopline_idx. even if occlusion is cleared by peeking,
        // its position should be occlusion_stopline_idx as before
        // ==========================================================================================
        if (passed_1st_judge_line_while_peeking_) {
          return occlusion_stopline_idx;
        }
        const bool is_over_first_pass_judge_line =
          util::isOverTargetIndex(path, closest_idx, current_pose, first_pass_judge_line_idx);
        if (is_occlusion_state && is_over_first_pass_judge_line) {
          passed_1st_judge_line_while_peeking_ = true;
          return occlusion_stopline_idx;
        }
        // ==========================================================================================
        // Otherwise it is first_pass_judge_line
        // ==========================================================================================
        return first_pass_judge_line_idx;
      } else if (is_occlusion_state) {
        // ==========================================================================================
        // if there is no traffic light and occlusion is detected, pass_judge position is beyond
        // the boundary of first attention area
        // ==========================================================================================
        return occlusion_wo_tl_pass_judge_line_idx;
      } else {
        // ==========================================================================================
        // if there is no traffic light and occlusion is not detected, pass_judge position is
        // default position
        // ==========================================================================================
        return first_pass_judge_line_idx;
      }
    }
    return first_pass_judge_line_idx;
  }();

  // ==========================================================================================
  // at intersection without traffic light, this module ignores occlusion even if occlusion is
  // detected for real, so if collision is not detected in that context, that should be interpreted
  // as "was_safe"
  // ==========================================================================================
  const bool was_safe = [&]() {
    if (std::holds_alternative<Safe>(prev_decision_result_)) {
      return true;
    }
    if (std::holds_alternative<FullyPrioritized>(prev_decision_result_)) {
      const auto & prev_decision = std::get<FullyPrioritized>(prev_decision_result_);
      return !prev_decision.collision_detected;
    }
    if (std::holds_alternative<OccludedAbsenceTrafficLight>(prev_decision_result_)) {
      const auto & state = std::get<OccludedAbsenceTrafficLight>(prev_decision_result_);
      return !state.collision_detected;
    }
    return false;
  }();

  const bool is_over_1st_pass_judge_line =
    util::isOverTargetIndex(path, closest_idx, current_pose, pass_judge_line_idx);
  nero_over_1st_pass_judge_ = is_over_1st_pass_judge_line;  // NERO_IX_PRIORITY_FROM_SIGNS
  nero_dist_to_1st_pass_judge_ = autoware::motion_utils::calcSignedArcLength(
    path.points, current_pose.position, pass_judge_line_idx);  // NERO_IX_PRIORITY_CAN_STOP
  nero_ready_dist_to_stop_ = autoware::motion_utils::calcSignedArcLength(
    path.points, current_pose.position, default_stopline_idx);  // NERO_IX_PRIORITY_READY
  nero_ready_stop_known_ = true;
  bool safely_passed_1st_judge_line_first_time = false;
  if (is_over_1st_pass_judge_line && was_safe && !safely_passed_1st_judge_line_time_) {
    safely_passed_1st_judge_line_time_ = std::make_pair(clock_->now(), current_pose);
    safely_passed_1st_judge_line_first_time = true;
  }
  const double baselink2front = planner_data_->vehicle_info_.max_longitudinal_offset_m;
  debug_data_.first_pass_judge_wall_pose =
    planning_utils::getAheadPose(pass_judge_line_idx, baselink2front, path);
  debug_data_.passed_first_pass_judge = safely_passed_1st_judge_line_time_.has_value();
  const auto second_pass_judge_line_idx_opt = intersection_stoplines.second_pass_judge_line;
  const std::optional<bool> is_over_2nd_pass_judge_line =
    second_pass_judge_line_idx_opt
      ? std::make_optional(util::isOverTargetIndex(
          path, closest_idx, current_pose, second_pass_judge_line_idx_opt.value()))
      : std::nullopt;
  bool safely_passed_2nd_judge_line_first_time = false;
  if (
    is_over_2nd_pass_judge_line && is_over_2nd_pass_judge_line.value() && was_safe &&
    !safely_passed_2nd_judge_line_time_) {
    safely_passed_2nd_judge_line_time_ = std::make_pair(clock_->now(), current_pose);
    safely_passed_2nd_judge_line_first_time = true;
  }
  if (second_pass_judge_line_idx_opt) {
    debug_data_.second_pass_judge_wall_pose =
      planning_utils::getAheadPose(second_pass_judge_line_idx_opt.value(), baselink2front, path);
  }
  debug_data_.passed_second_pass_judge = safely_passed_2nd_judge_line_time_.has_value();

  const bool is_over_default_stopline =
    util::isOverTargetIndex(path, closest_idx, current_pose, default_stopline_idx);

  const bool over_default_stopline_for_pass_judge =
    is_over_default_stopline || planner_param_.common.enable_pass_judge_before_default_stopline;
  const bool over_pass_judge_line_overall =
    is_over_2nd_pass_judge_line ? is_over_2nd_pass_judge_line.value() : is_over_1st_pass_judge_line;
  // NERO_IX_STANDSTILL_REJUDGE=<zone_m>[,<creep_m>] (overrunyield, 2026-10-26): the permanent GO is upstream's "ego can
  // no longer stop before the attention area, so it must not stop inside it". A robot that STANDS still has not passed
  // that point: it can simply stay. After an overrun of the stop line (10-25 #11: stop line 100199 at 62907, 0.9 m
  // over, the nose in the priority lane 63049) the module had latched the GO while the decision was still "safe"
  // (upstream main: the same latch, never reset) and, although it detected the priority car on 63049 every cycle
  // after that ("collision is detected after 2~6 seconds on the first attention lanelet"), it let the robot pull out
  // in front of it. With the switch, while ego stands still less than zone_m past the default stop line the latch is
  // cleared and not set, so every car is judged every cycle and a collision holds ego where it stands (upstream's
  // collision stop at ego's own position past the default stop line); after such a standstill the latch waits until
  // ego has crept creep_m (default 0.5) from where it stood, so a car first seen as ego starts off still stops it, as
  // it would a robot that had stopped at its line (there upstream commits ~0.3-0.4 m after moving off). Apollo's
  // stop-sign scenario does the same (the conflict check runs after the standstill and during the creep). A robot
  // that crosses moving without having stood keeps upstream's commit. Unset = the car as before.
  bool nero_defer_commit_standstill = false;
  {
    static const std::pair<double, double> sr = [] {
      const char * e = std::getenv("NERO_IX_STANDSTILL_REJUDGE");
      double zone = -1.0, creep = 0.5;
      if (e != nullptr) std::sscanf(e, "%lf,%lf", &zone, &creep);
      return std::make_pair(zone, creep);
    }();
    const auto & [zone_m, creep_m] = sr;
    if (zone_m > 0.0) {
      const double past =
        autoware::motion_utils::calcSignedArcLength(path.points, default_stopline_idx, closest_idx);
      // (from 1 m short of the line: a standstill further back, e.g. in a queue, is followed by the one at the line)
      const bool standing_in_zone = past > -1.0 && past < zone_m && planner_data_->isVehicleStopped();
      if (standing_in_zone) {
        if (!nero_standing_in_zone_) {
          RCLCPP_INFO(
            logger_,
            "[NERO_IX] standstill_rejudge lane %ld: ego stands %.2f m past the default stop line (zone %.1f m): %s",
            lane_id_, past, zone_m,
            is_permanent_go_ ? "permanent GO cleared, every car judged again"
                             : "no commit while standing, every car judged");
        }
        is_permanent_go_ = false;
        nero_stand_point_ = current_pose.position;
        nero_defer_commit_standstill = true;
      } else if (nero_stand_point_ && !is_permanent_go_) {
        nero_defer_commit_standstill =
          autoware::motion_utils::calcSignedArcLength(
            path.points, nero_stand_point_.value(), current_pose.position) < creep_m;
      }
      nero_standing_in_zone_ = standing_in_zone;
    }
  }
  const bool nero_was_permanent_go = is_permanent_go_;  // NERO_IX_STANDSTILL_REJUDGE (the deferred commit below)
  // NERO_IX_CREEP_COMMIT_M=<m> (session 4): while a creeper is being treated as yielding (NERO_IX_CREEP, within the
  // last second), ego does not commit (permanent GO) until it is <m> past the default stop line: during the slow
  // launch the module keeps checking every cycle, so a creeper that goes the moment ego goes stops ego at 1-3 km/h
  // (it otherwise passed the 1st pass judge line ~1 m after the stop line and only AEB was left: 0.29 m, ut_press_mod:5).
  const bool nero_defer_commit = [&]() {
    static const double d = [] {
      const char * e = std::getenv("NERO_IX_CREEP_COMMIT_M");
      return e ? std::atof(e) : -1.0;
    }();
    if (d <= 0.0 || is_permanent_go_) return false;
    if (nero_creep_steady_now() - nero_creep_last_exempt_ref() > 1.0) return false;
    const double past =
      autoware::motion_utils::calcSignedArcLength(path.points, default_stopline_idx, closest_idx);
    return past < d;
  }();
  // NERO_IX_PRIORITY_FROM_SIGNS: while a car that has to yield to ego (and has not committed) is near (exempted within
  // the last second), ego does not commit either, so one that turns across after all is still checked and stops ego
  const bool nero_defer_commit_priority =
    !is_permanent_go_ && nero_creep_steady_now() - nero_priority_last_yield_ < 1.0;
  if (
    (over_default_stopline_for_pass_judge && over_pass_judge_line_overall && was_safe &&
     !nero_defer_commit && !nero_defer_commit_priority) ||
    is_permanent_go_) {
    // ==========================================================================================
    // this body is active if ego is
    // - over the default stopline AND
    // - over the 1st && 2nd pass judge line AND
    // - previously safe
    // ,
    // which means ego can stop even if it is over the 1st pass judge line but
    // - before default stopline OR
    // - before the 2nd pass judge line OR
    // - or previously unsafe
    // .
    //
    // in order for ego to continue peeking or collision detection when occlusion is detected
    // after ego passed the 1st pass judge line, it needs to be
    // - before the default stopline OR
    // - before the 2nd pass judge line OR
    // - previously unsafe
    // ==========================================================================================
    is_permanent_go_ = true;
  }
  // NERO_IX_STANDSTILL_REJUDGE: after a standstill in the zone the commit waits until ego has crept creep_m from there
  if (is_permanent_go_ && !nero_was_permanent_go && nero_stand_point_) {
    if (nero_defer_commit_standstill) {
      is_permanent_go_ = false;
    } else {
      RCLCPP_INFO(
        logger_,
        "[NERO_IX] standstill_rejudge lane %ld: commit %.2f m past the default stop line, %.2f m from the standstill",
        lane_id_, autoware::motion_utils::calcSignedArcLength(path.points, default_stopline_idx, closest_idx),
        autoware::motion_utils::calcSignedArcLength(
          path.points, nero_stand_point_.value(), current_pose.position));
    }
  }
  return {
    is_over_1st_pass_judge_line, is_over_2nd_pass_judge_line,
    safely_passed_1st_judge_line_first_time, safely_passed_2nd_judge_line_first_time};
}


// NERO_IX_STOP_WHY=1 (stops-2, 2026-11-25, QUEUE JXFOLLOW-1123): log only, see scene_intersection.hpp. Unset = the car.
namespace
{
bool nero_stop_log_on()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_IX_STOP_WHY");
    return e != nullptr && std::atoi(e) == 1;
  }();
  return on;
}
const char * nero_stoplog_label(const autoware_perception_msgs::msg::PredictedObject & o)
{
  if (o.classification.empty()) return "?";
  switch (o.classification.front().label) {
    case autoware_perception_msgs::msg::ObjectClassification::CAR: return "CAR";
    case autoware_perception_msgs::msg::ObjectClassification::TRUCK: return "TRUCK";
    case autoware_perception_msgs::msg::ObjectClassification::BUS: return "BUS";
    case autoware_perception_msgs::msg::ObjectClassification::TRAILER: return "TRAILER";
    case autoware_perception_msgs::msg::ObjectClassification::MOTORCYCLE: return "MOTORCYCLE";
    case autoware_perception_msgs::msg::ObjectClassification::BICYCLE: return "BICYCLE";
    case autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN: return "PEDESTRIAN";
    default: return "UNKNOWN";
  }
}
}  // namespace

void IntersectionModule::neroStopLog(const DecisionResult & decision)
{
  if (!nero_stop_log_on()) return;
  const char * kind = nullptr;
  if (std::holds_alternative<StuckStop>(decision)) kind = "StuckStop";
  else if (std::holds_alternative<YieldStuckStop>(decision)) kind = "YieldStuckStop";
  else if (std::holds_alternative<NonOccludedCollisionStop>(decision)) kind = "CollisionStop";
  else if (std::holds_alternative<FirstWaitBeforeOcclusion>(decision)) kind = "FirstWaitBeforeOcclusion";
  else if (std::holds_alternative<PeekingTowardOcclusion>(decision)) kind = "PeekingTowardOcclusion";
  else if (std::holds_alternative<OccludedCollisionStop>(decision)) kind = "OccludedCollisionStop";
  else if (std::holds_alternative<OccludedAbsenceTrafficLight>(decision)) kind = "OccludedAbsenceTrafficLight";
  if (kind == nullptr) {
    nero_stoplog_key_.clear();
    return;
  }
  const double now = clock_->now().seconds();
  const auto & ego = planner_data_->current_odometry->pose;
  const double ey = tf2::getYaw(ego.orientation);
  std::string targets;
  std::string first_id = "-";
  int n = 0;
  for (const auto & oi : object_info_manager_.attentionObjects()) {
    const auto unsafe = oi->unsafe_info();
    if (!unsafe) continue;
    const auto & o = oi->predicted_object();
    const auto & p = o.kinematics.initial_pose_with_covariance.pose;
    const double dx = p.position.x - ego.position.x, dy = p.position.y - ego.position.y;
    char id[16];
    std::snprintf(id, sizeof(id), "%02x%02x%02x%02x", o.object_id.uuid[0], o.object_id.uuid[1], o.object_id.uuid[2], o.object_id.uuid[3]);
    if (n == 0) first_id = id;
    if (++n > 3) continue;
    char buf[320];
    std::snprintf(
      buf, sizeof(buf), "%s %s at (%.1f, %.1f) = %.1f ahead %.1f left of ego, v %.2f, heading %+.0f deg vs ego, "
      "in ego's way %.1f-%.1f s; ",
      id, nero_stoplog_label(o), p.position.x, p.position.y, dx * std::cos(ey) + dy * std::sin(ey),
      -dx * std::sin(ey) + dy * std::cos(ey), std::hypot(o.kinematics.initial_twist_with_covariance.twist.linear.x,
                                                         o.kinematics.initial_twist_with_covariance.twist.linear.y),
      autoware_utils::normalize_radian(tf2::getYaw(p.orientation) - ey) * 180.0 / M_PI, unsafe->interval_time.first,
      unsafe->interval_time.second);
    targets += buf;
  }
  const std::string key = std::string(kind) + "/" + first_id;
  const bool onset = nero_stoplog_key_.empty();
  if (onset) nero_stoplog_t0_ = now;
  if (key == nero_stoplog_key_ && now - nero_stoplog_last_ < 1.0) return;
  const bool changed = !onset && key != nero_stoplog_key_;
  nero_stoplog_key_ = key;
  nero_stoplog_last_ = now;
  // the node's own logger (the module's child logger never reaches /rosout in Humble)
  std::string name = logger_.get_name();
  const auto dot = name.rfind('.');
  if (dot != std::string::npos) name = name.substr(0, dot);
  RCLCPP_INFO(
    rclcpp::get_logger(name),
    "[NERO_IX_STOP] lane %ld %s %s %.1f s, ego (%.1f, %.1f) v %.2f: %d unsafe object(s)%s %s", lane_id_, kind,
    onset ? "onset" : (changed ? "changed" : "holding"), now - nero_stoplog_t0_, ego.position.x, ego.position.y,
    planner_data_->current_velocity->twist.linear.x, n,
    n > 0 ? ":" : " (stuck / occlusion / the state machine's hold)", targets.c_str());
}

}  // namespace autoware::behavior_velocity_planner
