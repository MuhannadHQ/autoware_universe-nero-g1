// Copyright 2023 TIER IV, Inc.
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

#ifndef AUTOWARE__BEHAVIOR_PATH_STATIC_OBSTACLE_AVOIDANCE_MODULE__SCENE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_STATIC_OBSTACLE_AVOIDANCE_MODULE__SCENE_HPP_

#include "autoware/behavior_path_planner_common/interface/scene_module_interface.hpp"
#include "autoware/behavior_path_planner_common/interface/scene_module_visitor.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/data_structs.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/helper.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/shift_line_generator.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/type_alias.hpp"

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/time.hpp>

#include <array>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{

using helper::static_obstacle_avoidance::AvoidanceHelper;
using tier4_planning_msgs::msg::AvoidanceDebugMsg;

class StaticObstacleAvoidanceModule : public SceneModuleInterface
{
public:
  StaticObstacleAvoidanceModule(
    const std::string & name, rclcpp::Node & node, std::shared_ptr<AvoidanceParameters> parameters,
    const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> & rtc_interface_ptr_map,
    std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>> &
      objects_of_interest_marker_interface_ptr_map,
    const std::shared_ptr<PlanningFactorInterface> & planning_factor_interface);

  CandidateOutput planCandidate() const override;
  BehaviorModuleOutput plan() override;
  BehaviorModuleOutput planWaitingApproval() override;
  bool isExecutionRequested() const override;
  bool isExecutionReady() const override;
  void processOnEntry() override;
  void processOnExit() override;
  void updateData() override;
  void acceptVisitor(const std::shared_ptr<SceneModuleVisitor> & visitor) const override;

  void updateModuleParams(const std::any & parameters) override
  {
    parameters_ = std::any_cast<std::shared_ptr<AvoidanceParameters>>(parameters);
  }
  std::shared_ptr<AvoidanceDebugMsgArray> get_debug_msg_array() const;

private:
  ModuleStatus setInitState() const override { return ModuleStatus::WAITING_APPROVAL; };

  /**
   * @brief return the result whether the module can stop path generation process.
   * @param avoidance data.
   * @return it will return AvoidanceState::RUNNING when there are obstacles ego should avoid.
   *         it will return AvoidanceState::CANCEL when all obstacles have gone.
   *         it will return AvoidanceState::SUCCEEDED when the ego avoid all obstacles.
   */
  AvoidanceState getCurrentModuleState(const AvoidancePlanningData & data) const;

  bool canTransitSuccessState() override;

  bool canTransitFailureState() override { return false; }

  /**
   * @brief update RTC status for candidate shift line.
   * @param candidate path.
   */
  void updateCandidateRTCStatus(const CandidateOutput & candidate)
  {
    if (candidate.lateral_shift > 0.0) {
      rtc_interface_ptr_map_.at("left")->updateCooperateStatus(
        uuid_map_.at("left"), isExecutionReady(), State::WAITING_FOR_EXECUTION,
        candidate.start_distance_to_path_change, candidate.finish_distance_to_path_change,
        clock_->now(), avoid_data_.request_operator);
      candidate_uuid_ = uuid_map_.at("left");
      return;
    }
    if (candidate.lateral_shift < 0.0) {
      rtc_interface_ptr_map_.at("right")->updateCooperateStatus(
        uuid_map_.at("right"), isExecutionReady(), State::WAITING_FOR_EXECUTION,
        candidate.start_distance_to_path_change, candidate.finish_distance_to_path_change,
        clock_->now(), avoid_data_.request_operator);
      candidate_uuid_ = uuid_map_.at("right");
      return;
    }

    RCLCPP_WARN_STREAM(
      getLogger(),
      "Direction is UNKNOWN, start_distance = " << candidate.start_distance_to_path_change);
  }

  /**
   * @brief update RTC status for approved shift line.
   * @param approved avoidance path.
   */
  void updateRegisteredRTCStatus(const PathWithLaneId & path)
  {
    const auto ego_idx = planner_data_->findEgoIndex(path.points);

    for (const auto & left_shift : left_shift_array_) {
      const double start_distance = autoware::motion_utils::calcSignedArcLength(
        path.points, ego_idx, left_shift.start_pose.position);
      const double finish_distance = start_distance + left_shift.relative_longitudinal;

      // If force activated keep safety to false
      if (rtc_interface_ptr_map_.at("left")->isForceActivated(left_shift.uuid)) {
        rtc_interface_ptr_map_.at("left")->updateCooperateStatus(
          left_shift.uuid, false, State::RUNNING, start_distance, finish_distance, clock_->now());
      } else {
        rtc_interface_ptr_map_.at("left")->updateCooperateStatus(
          left_shift.uuid, true, State::RUNNING, start_distance, finish_distance, clock_->now());
      }

      if (finish_distance > -1.0e-03) {
        planning_factor_interface_->add(
          start_distance, finish_distance, left_shift.start_pose, left_shift.finish_pose,
          PlanningFactor::SHIFT_LEFT,
          utils::path_safety_checker::to_safety_factor_array(debug_data_.collision_check));
      }
    }

    for (const auto & right_shift : right_shift_array_) {
      const double start_distance = autoware::motion_utils::calcSignedArcLength(
        path.points, ego_idx, right_shift.start_pose.position);
      const double finish_distance = start_distance + right_shift.relative_longitudinal;

      if (rtc_interface_ptr_map_.at("right")->isForceActivated(right_shift.uuid)) {
        rtc_interface_ptr_map_.at("right")->updateCooperateStatus(
          right_shift.uuid, false, State::RUNNING, start_distance, finish_distance, clock_->now());
      } else {
        rtc_interface_ptr_map_.at("right")->updateCooperateStatus(
          right_shift.uuid, true, State::RUNNING, start_distance, finish_distance, clock_->now());
      }

      if (finish_distance > -1.0e-03) {
        planning_factor_interface_->add(
          start_distance, finish_distance, right_shift.start_pose, right_shift.finish_pose,
          PlanningFactor::SHIFT_RIGHT,
          utils::path_safety_checker::to_safety_factor_array(debug_data_.collision_check));
      }
    }
  }

  /**
   * @brief remove RTC status for candidate path.
   */
  void removeCandidateRTCStatus()
  {
    bool candidate_registered = false;

    if (rtc_interface_ptr_map_.at("left")->isRegistered(candidate_uuid_)) {
      rtc_interface_ptr_map_.at("left")->updateCooperateStatus(
        candidate_uuid_, true, State::FAILED, std::numeric_limits<double>::lowest(),
        std::numeric_limits<double>::lowest(), clock_->now());
      candidate_registered = true;
    }

    if (rtc_interface_ptr_map_.at("right")->isRegistered(candidate_uuid_)) {
      rtc_interface_ptr_map_.at("right")->updateCooperateStatus(
        candidate_uuid_, true, State::FAILED, std::numeric_limits<double>::lowest(),
        std::numeric_limits<double>::lowest(), clock_->now());
      candidate_registered = true;
    }

    if (candidate_registered) {
      uuid_map_.at("left") = generate_uuid();
      uuid_map_.at("right") = generate_uuid();
      candidate_uuid_ = generate_uuid();
    }
  }

  /**
   * @brief remove RTC status for left approved path.
   */
  void removePreviousRTCStatusLeft()
  {
    if (rtc_interface_ptr_map_.at("left")->isRegistered(uuid_map_.at("left"))) {
      rtc_interface_ptr_map_.at("left")->removeCooperateStatus(uuid_map_.at("left"));
    }
  }

  /**
   * @brief remove RTC status for right approved path.
   */
  void removePreviousRTCStatusRight()
  {
    if (rtc_interface_ptr_map_.at("right")->isRegistered(uuid_map_.at("right"))) {
      rtc_interface_ptr_map_.at("right")->removeCooperateStatus(uuid_map_.at("right"));
    }
  }

  // initializer

  /**
   * @brief init member variables.
   */
  void initVariables();

  /**
   * @brief init RTC status.
   */
  void initRTCStatus();

  /**
   * @brief update RTC status.
   */
  void updateRTCData();

  // ego behavior update

  /**
   * @brief insert stop/decel point in output path.
   * @param avoidance data.
   * @param target path.
   */
  void updateEgoBehavior(const AvoidancePlanningData & data, ShiftedPath & path);

  /**
   * @brief insert stop point in output path.
   * @param flag. if it is true, the ego decelerates within accel/jerk constraints.
   * @param target path.
   */
  void insertWaitPoint(const bool use_constraints_for_decel, ShiftedPath & shifted_path) const;

  /**
   * @brief NERO_SOA_HOLD_IN_LANE: whether a stop before the vehicle leaves its lane on the candidate path is still gentle.
   * Keeps the distance it has looked at for the log lines (nero_hold_cand_m_).
   * @param avoidance data.
   * @return if it stands with 1.0 m/s2 one meter before the last point at which its body is in the lane, return true.
   */
  bool neroHoldReachable(const AvoidancePlanningData & data) const;

  /**
   * @brief insert stop point to yield. (stop in the lane if possible, even if the shift has
   * initiated.)
   * @param flag. if it is true, the ego decelerates within accel/jerk constraints.
   * @param target path.
   */
  void insertStopPoint(const bool use_constraints_for_decel, ShiftedPath & shifted_path) const;

  /**
   * @brief insert stop point in return path to original lane.
   * @param flag. if it is true, the ego decelerates within accel/jerk constraints.
   * @param target path.
   */
  void insertReturnDeadLine(const bool use_constraints_for_decel, ShiftedPath & shifted_path) const;

  /**
   * @brief insert stop point in output path.
   * @param target path.
   */
  void insertPrepareVelocity(ShiftedPath & shifted_path) const;

  /**
   * @brief insert max velocity in output path to limit acceleration.
   * @param target path.
   */
  void insertAvoidanceVelocity(ShiftedPath & shifted_path) const;

  /**
   * @brief calculate stop distance based on object's overhang.
   * @param stop distance.
   */
  double calcDistanceToStopLine(const ObjectData & object) const;

  // avoidance data preparation

  /**
   * @brief update main avoidance data for avoidance path generation based on latest planner data.
   */
  void fillFundamentalData(AvoidancePlanningData & data, DebugData & debug);

  /**
   * @brief fill additional data so that the module judges target objects.
   * @return object that has additional data.
   */
  ObjectData createObjectData(
    const AvoidancePlanningData & data, const PredictedObject & object) const;

  /**
   * @brief fill additional data so that the module judges target objects.
   * @param avoidance data.
   * @param debug data.
   */
  void fillAvoidanceTargetObjects(AvoidancePlanningData & data, DebugData & debug) const;

  /**
   * @brief fill additional data which are necessary to plan avoidance path/velocity.
   * @param avoidance target objects.
   */
  void fillAvoidanceTargetData(ObjectDataArray & objects) const;

  /**
   * @brief fill candidate shift lines.
   * @param avoidance data.
   * @param debug data.
   * @details in this function, following two shift line arrays are generated.
   * - unapproved raw shift lines.
   * - unapproved new shift lines.
   * and check whether the new shift lines are safe or not.
   */
  void fillShiftLine(AvoidancePlanningData & data, DebugData & debug) const;

  /**
   * @brief fill ego status based on the candidate path safety check result.
   * @param avoidance data.
   * @param debug data.
   */
  void fillEgoStatus(AvoidancePlanningData & data, DebugData & debug) const;

  /**
   * @brief fill debug data.
   * @param avoidance data.
   * @param debug data.
   */
  void fillDebugData(const AvoidancePlanningData & data, DebugData & debug) const;

  /**
   * @brief check whether the ego can transit yield maneuver.
   * @param avoidance data.
   */
  bool canYieldManeuver(const AvoidancePlanningData & data) const;

  /**
   * @brief add new shift line to path shifter if the RTC status is activated.
   * @param new shift lines.
   */
  void updatePathShifter(const AvoidLineArray & point);

  /**
   * @brief add new shift line to path shifter.
   * @param new shift lines.
   */
  void addNewShiftLines(PathShifter & path_shifter, const AvoidLineArray & shift_lines) const;

  /**
   * @brief once generate avoidance path from new shift lines, and calculate lateral offset between
   * ego and the path.
   * @param new shift lines.
   * @param path shifter.
   * @return result. if there is huge gap between the ego position and candidate path, return false.
   */
  bool isValidShiftLine(const AvoidLineArray & shift_lines, const PathShifter & shifter) const;

  // generate output data

  /**
   * @brief fill debug markers.
   */
  void updateDebugMarker(
    const BehaviorModuleOutput & output, const AvoidancePlanningData & data,
    const PathShifter & shifter, const DebugData & debug) const;

  /**
   * @brief fill information markers that are shown in Rviz by default.
   */
  void updateInfoMarker(const AvoidancePlanningData & data) const;

  /**
   * @brief fill debug msg that are published as a topic.
   */
  void updateAvoidanceDebugData(std::vector<AvoidanceDebugMsg> & avoidance_debug_msg_array) const;

  // safety check

  /**
   * @brief check avoidance path safety for surround moving objects.
   * @param avoidance path.
   * @param debug data.
   * @return result.
   */
  bool isSafePath(ShiftedPath & shifted_path, DebugData & debug) const;

  // ---- nero (session 5, 2026-10-17): moving around objects with traffic in the next lane. Inert unless the
  // NERO_SOA_* environment variables are set (scene.cpp, namespace nero_soa). Members of this class only: the data
  // structs are shared with avoidance_by_lane_change, so their layout stays stock.
  // ego's predicted motion: from the current speed toward v_hold (decel / accel limited) until s_hold metres along
  // the path, then back up to max_vel; never above max_vel (stock: +0.5 m/s² uncapped)
  // NERO_SOA_GAP_FAST: what every check of one cycle's gap search shares (none of it depends on the speed tried)
  struct NeroGapCtx
  {
    bool has_left_shift{false};
    bool has_right_shift{false};
    std::vector<utils::path_safety_checker::ExtendedPredictedObject> targets;
    std::vector<std::pair<double, double>> bumps;  // [start, end] arc length from ego
    bool side_plan_out{false};  // NERO_SOA_SIDE_LANE: the candidate path's body leaves the lane
  };
  std::vector<utils::path_safety_checker::PoseWithVelocityStamped> neroEgoPredictedPath(
    const ShiftedPath & shifted_path, bool for_front_object, double v_hold, double s_hold,
    const std::vector<std::pair<double, double>> * bumps = nullptr) const;
  // NERO_SOA_BUMP_V: the speed bumps on the path, [start, end] arc length from ego
  std::vector<std::pair<double, double>> neroBumpsOnPath(const ShiftedPath & shifted_path) const;
  // NERO_SOA_GAP_FAST: the lowest speed neroEgoPredictedPath's braking toward v_hold reaches before s_hold
  double neroGapFloor(
    const ShiftedPath & shifted_path, double s_hold, const std::vector<std::pair<double, double>> & bumps) const;
  // the stock collision test of isSafePath with that prediction, no hysteresis counters touched
  bool neroIsSafeRaw(
    const ShiftedPath & shifted_path, double v_hold, double s_hold, DebugData & debug,
    const NeroGapCtx * ctx = nullptr) const;
  // distance from ego to where the candidate path starts to move sideways (< 0: already moving / no shift)
  double neroShiftStartDistance(const ShiftedPath & shifted_path) const;
  // gap timing: when the move is unsafe at the current speed, the highest approach speed at which it is safe
  void neroGapTiming(AvoidancePlanningData & data, DebugData & debug) const;
  void neroInsertGapVelocity(ShiftedPath & shifted_path) const;
  mutable double nero_gap_v_{-1.0};  // < 0: no gap plan
  mutable double nero_gap_s_hold_{0.0};
  mutable int nero_gap_safe_n_{0};
  mutable int nero_gap_up_n_{0};
  mutable int nero_cruise_safe_n_{0};
  // NERO_SOA_APPROVAL_KEEPS_SAFETY: ambiguous objects the operator approved moving around (object id -> last seen, s):
  // not asked again (the yield after an approval drops the shift line and the next one would be a new request)
  mutable std::unordered_map<std::string, double> nero_approved_;
  // NERO_SOA_HOLD_IN_LANE at (nearly) standstill: stop where ego is (set in fillEgoStatus, used in updateEgoBehavior)
  mutable bool nero_hold_now_{false};
  // ---- nero (2026-11-27, holdreach): NERO_SOA_HOLD_REACH / NERO_SOA_HOLD_CROSSING (scene.cpp, namespaces nero_hreach / nero_hcross)
  mutable bool nero_hold_moving_{false};     // this cycle NERO_SOA_HOLD_IN_LANE keeps "unsafe" while ego moves (stop: insertStopPoint)
  mutable bool nero_hold_latched_{false};    // the hold's stop was placed (feasible) and the hold has lasted since
  mutable bool nero_forced_unsafe_{false};   // this cycle a rule other than the safety check made the verdict unsafe
  mutable std::string nero_unsafe_id_;       // isSafePath's unsafe object of its last call ("" = none: safe or hysteresis only)
  mutable bool nero_unsafe_crossing_{false};  // ... ahead, crossing the path, its conflict with the robot's body inside its lane
  mutable std::string nero_unsafe_why_;      // ... in words (debug)
  mutable bool nero_streak_crossing_{false};  // every object behind the current unsafe streak was such a crossing object
  mutable std::string nero_streak_who_;      // the streak's objects (debug)
  mutable double nero_hold_cand_m_{-1.0};    // the hold guard's distance on the candidate path (debug)
  // NERO_SOA_STILL_SHARP_S: since when ego stands still with an avoidance target (s, clock; < 0 = moving)
  mutable double nero_still_since_{-1.0};

  // ---- nero (2026-10-24, oncominglate job): an oncoming car that comes into view once ego is out in the oncoming
  // lane (scene.cpp, namespace nero_ovl). Members of this class only (the data structs stay stock).
  // how far ego's body is over its own lane's bound on the shift side (m, > 0 = over; NaN = no lane)
  double neroBodyOverLaneBound() const;
  // NERO_SOA_ONCOMING_DEBUG: one log line per cycle (ego's shift and overhang, verdicts, moving safety-check objects)
  void neroOncomingDebugLog() const;
  struct NeroOncoming
  {
    std::string id;
    double v{0.0};             // speed now (m/s)
    double v_recent_max{0.0};  // highest speed of the last 2 s
    double gap{0.0};           // its front to ego's front along the path (m)
    bool slowing{false};
    bool can_stop{false};      // a driver reacting now could still stop before ego
    bool vehicle{false};
  };
  // the nearest oncoming car (see scene.cpp nero_ovl), with its speed history (kept across track ids)
  std::optional<NeroOncoming> neroFindOncoming(const AvoidancePlanningData & data) const;
  // the largest |shift| that keeps the body `margin` inside ego's lane on that side (nullopt: no lane)
  std::optional<double> neroInLaneShiftLimit(
    const AvoidancePlanningData & data, bool left, double margin) const;
  // the first standing object (avoidance targets skipped if asked) within obstacle_stop's lateral margin of ego's body
  // at any of these poses ("" if none)
  std::string neroBlocker(
    const std::vector<geometry_msgs::msg::Pose> & body_poses, const AvoidancePlanningData & data,
    bool skip_targets) const;
  // NERO_SOA_ONCOMING_CORRIDOR: blocker of the planned pass where the body is over the line ("" if none / not before
  // the body leaves the lane)
  std::string neroCorridorBlocker(const AvoidancePlanningData & data) const;
  // blocker of the way back into the lane: the body at `shift` up to `start` m ahead, then back over `length` m
  std::string neroReturnBlocker(
    const AvoidancePlanningData & data, double shift, double start, double length) const;
  // NERO_SOA_ONCOMING_SIGHT_M: the oncoming lane ego must see clear before its body leaves the lane (nullopt: not
  // before a pass that leaves the lane)
  std::optional<double> neroPassSightNeeded(const AvoidancePlanningData & data) const;
  // the distance to the target the shift is for (the stop target, else the nearest target ahead)
  std::optional<double> neroPauseTargetDistance(const AvoidancePlanningData & data) const;
  // NERO_SOA_ONCOMING_PAUSE: start / keep / end the pause; true while paused
  bool neroOncomingPause(AvoidancePlanningData & data) const;
  // NERO_SOA_ONCOMING_COMMITTED: go through or stop now
  void neroOncomingCommitted(const AvoidancePlanningData & data) const;
  // NERO_SOA_EGO_ANCHOR (hopass): while a person drives (not AUTONOMOUS) and for a fresh module just after the switch, the
  // module's shift state is seeded with where the car really is (lateral offset from the reference path), so its plan
  // starts at the car and carries a person's half-done pass on (or brings the car back) instead of re-planning the whole
  // shift from the lane centre. Returns true when this cycle seeded the previous shift paths.
  bool neroEgoAnchorSeed();
  // ... and the path shifter: base offset = the seeded shift at ego, registered lines dropped (after fillFundamentalData)
  void neroEgoAnchorBase(const AvoidancePlanningData & data);
  // NERO_SOA_EGO_ANCHOR (hopass-4): once Autoware drives, a seeded offset with nothing registered returns (frozen in place)
  void neroAnchorReturn(AvoidancePlanningData & data);
  // NERO_SOA_EGO_ANCHOR: a quick return's length for a seeded instance (no steeper than the switch's slope)
  double neroAnchorReturnLength(const double shift, const double length) const;
  bool nero_anchor_on_{false};      // this instance's shift state comes from a seed (cleared by a reset)
  bool nero_anchor_now_{false};     // seeded this cycle
  double nero_anchor_lat_{0.0};     // the seeded lateral offset
  // the pause starts: the path holds `target_shift` (signed) from `ease_distance` ahead on (RC1 freezeShift)
  void neroFreezeShift(
    const AvoidancePlanningData & data, double target_shift, double ease_distance, double return_start = -1.0,
    double return_length = 0.0, double return_to = 0.0);
  // NERO_SOA_ONCOMING_COMMITTED: beside / past the targets with an oncoming car: return into the lane as soon as the
  // rear has cleared them, at the module's sharpest lateral jerk at ego's own speed (RC1's oncoming return)
  void neroOncomingReturn(AvoidancePlanningData & data);
  mutable bool nero_returning_{false};
  mutable bool nero_go_through_{false};  // NERO_SOA_ONCOMING_COMMITTED decided to go through this cycle
  void neroInsertPauseStop(ShiftedPath & shifted_path) const;
  mutable std::optional<NeroOncoming> nero_onc_;
  struct NeroHist
  {
    double x, y, last;
    std::deque<std::pair<double, double>> v;  // (time, speed)
    double since;                             // first time over the speed threshold (< 0: not)
    // this track id's own positions (time, x, y, speed toward ego along the path) for the position trigger
    std::deque<std::array<double, 4>> pos;
    bool latched{false};                      // judged an oncoming car (kept across ids by place)
  };
  mutable std::unordered_map<std::string, NeroHist> nero_onc_hist_;
  mutable bool nero_paused_{false};
  mutable bool nero_pause_start_{false};
  mutable double nero_pause_shift_{0.0};  // signed hold shift
  mutable double nero_pause_ease_{0.0};
  mutable double nero_pause_desired_{0.0};  // signed shift ego was heading for when the pause began
  mutable double nero_pause_clear_since_{-1.0};
  // ---- nero (soa-2, 2026-11-16, Area 2 B8): NERO_SOA_SIDE_LANE. The shift-side check sized by where the planned body
  // goes (A: x_out for cars behind / alongside when the plan leaves the lane; B: an in-lane plan judged without RSS's
  // longitudinal terms), and a pause at the in-lane limit once the move out has begun (C). Unset = the car.
  // which rss params the safety check uses for this object (A / B / stock); kind: 0 stock, 1 out (A), 2 in-lane (B)
  const utils::path_safety_checker::RSSparams & neroSideRss(
    const utils::path_safety_checker::ExtendedPredictedObject & object, bool plan_out, int & kind) const;
  // does the candidate path's body leave the lane (any point from ego beyond the in-lane limit at margin 0)
  bool neroPlanLeavesLane(const ShiftedPath & shifted_path, bool update = false) const;
  // C: start / keep / end the side pause; true while paused (shares nero_paused_ with overtake v6's pause)
  bool neroSidePause(AvoidancePlanningData & data) const;
  // C: the largest hard-margin shift of the targets ahead on `left`, max over t_hard s per target
  double neroSideNeedHard(const AvoidancePlanningData & data, bool left) const;
  mutable bool nero_side_unsafe_{false};   // this cycle's first unsafe object was checked with x_out (A)
  mutable std::string nero_side_who_;      // that object (debug)
  mutable bool nero_side_pause_{false};    // the current pause is a side pause (C)
  mutable bool nero_side_pass_{false};     // the hold keeps every target's hard margin: no stop
  mutable bool nero_pause_pass_{false};
  // NERO_SOA_BLOCKED_PASS: the shift that keeps every target's hard margin (+extra) on that side, if it fits within line + over
  std::optional<double> neroBlockedPassShift(const AvoidancePlanningData & data, const bool left, int * n_out) const;    // NERO_SOA_BLOCKED_PASS: the corridor pause holds a hard-margin shift and passes slowly
  // NERO_SOA_BLOCKED_PASS (izparked-3): the corridor blocker itself leaves no way past it inside the lane (body at most `over`
  // past the line on the pass side) with its hard margin + extra: "<why>" (the path is truly blocked), else nullopt
  std::optional<std::string> neroBlockerClosesLane(const AvoidancePlanningData & data, const bool left) const;
  // ... and the wait holds while a vehicle is still at that blocker's place (a waiting car that starts to pull out is not
  // gone yet): latched place, when it last closed the lane, and whether this cycle's blocker is the latch's
  void neroBlockedPassLatch(const AvoidancePlanningData & data) const;
  mutable std::optional<geometry_msgs::msg::Point> nero_bp_place_;
  mutable double nero_bp_place_t_{-1.0};
  mutable bool nero_bp_latched_{false};
  mutable double nero_bp_clear_since_{-1.0};
  // NERO_SOA_BLOCKED_PASS (izparked-3 05:2x): the stop before a blocker that closes the lane
  void neroInsertBlockerStop(ShiftedPath & shifted_path) const;
  bool neroObjClosesLane(
    const AvoidancePlanningData & data, const PredictedObject & o, const bool left,
    geometry_msgs::msg::Point * near_pt) const;
  geometry_msgs::msg::Point neroNearCorner(
    const geometry_msgs::msg::Pose & ref_pose, const autoware_utils::Polygon2d & poly) const;
  mutable std::optional<geometry_msgs::msg::Point> nero_bp_stop_pt_;
  mutable std::optional<geometry_msgs::msg::Point> nero_bp_stop_place_;
  mutable bool nero_bp_stop_left_{true};
  mutable double nero_bp_stop_clear_since_{-1.0};
  mutable std::optional<geometry_msgs::msg::Point> nero_side_stop_;  // the side pause's stop point (map)
  mutable double nero_side_clear_since_{-1.0};
  // NERO_SOA_SIDE_LANE: a yield for a car behind / alongside (the out-of-lane pass of this target is unsafe) latches a
  // stop before that target: kept through label / INSUFFICIENT_* flicker and stock's "overran avoidance dead line, do
  // nothing", until a line is approved while safe, or the target is passed / gone
  void neroSideWaitUpdate(const AvoidancePlanningData & data) const;
  bool neroInsertSideWait(const AvoidancePlanningData & data, ShiftedPath & shifted_path) const;
  // where a side stop goes: clamp(line > 0 ? line : nominal stop, hard-constraint stop, d_max); a firm stop at d_max if
  // only that fits; nullopt if not even that
  std::optional<double> neroSideStopDistance(double line, double d_max) const;
  mutable std::string nero_side_wait_id_;
  mutable double nero_side_wait_since_{-1.0};
  mutable double nero_side_wait_log_{-1.0};
  mutable double nero_side_noshift_since_{-1.0};  // NERO_SOA_SIDE_RELEASE: the latched target needs no shift since
  mutable bool nero_side_plan_out_{false};     // this cycle's candidate leaves the lane (isSafePath, reused by the gap timing)
  mutable bool nero_side_out_safe_{false};     // out-of-lane plans: own safe state / count (not shared with in-lane plans)
  mutable size_t nero_side_out_count_{0};
  mutable double nero_side_out_last_{-1.0};    // last cycle with an out-of-lane candidate
  mutable double nero_side_notgt_since_{-1.0};  // side pause: no target ahead since
  mutable double nero_side_inlane_since_{-1.0};  // side pause: the module's plan stays in the lane since
  mutable double nero_side_inlog_t_{-1.0e9};
  mutable std::vector<lanelet::Id> nero_side_poly_ids_;  // the current lanes' polygon, kept while the lane set is the same
  mutable lanelet::BasicPolygon2d nero_side_poly_;      // debug: last "in-lane plan kept" line (its stock re-check runs only then)
  mutable std::optional<utils::path_safety_checker::RSSparams> nero_rss_out_;  // A: lateral threshold x_out
  mutable std::optional<utils::path_safety_checker::RSSparams> nero_rss_in_;   // B: no longitudinal terms
  // ---- nero (2026-10-26, returnshift job, QUEUE OLS): NERO_SOA_LANE_BLOCKED. A standing vehicle in ego's own lane that
  // is not an avoidance target (traffic: the module does not pass it), with the planned path still out of the lane
  // where obstacle_stop will stop ego for it (or beside it): (id, distance from ego to its nearest point), or nullopt
  std::optional<std::pair<std::string, double>> neroLaneBlocker(const AvoidancePlanningData & data) const;
  mutable std::optional<std::pair<std::string, double>> nero_lane_block_;
  // ... once found, that vehicle is latched (its uuid bytes) while it stands in ego's lane ahead: the module's own stop
  // where obstacle_stop stops for it (a smooth approach; it never moves the stop nearer than obstacle_stop's)
  mutable std::string nero_lane_latch_;
  mutable std::optional<double> nero_lane_stop_;
  void neroUpdateLaneLatch(const AvoidancePlanningData & data) const;
  bool neroNeverPassed(
    const AvoidancePlanningData & data, const PredictedObject & o) const;
  mutable bool nero_stop_now_{false};
  mutable std::string nero_corridor_blocker_;  // NERO_SOA_ONCOMING_CORRIDOR: this cycle's blocker ("" = free)

  // ---- nero (2026-10-26, narrowweave job, QUEUE RSB): NERO_SOA_RETURN_CLEAR. Out of its lane, a planned line back
  // toward the lane that brings the body within obstacle_stop's lateral margin of a standing object which holding ego's
  // shift clears (a car parked facing ego in its lane, a stopped car the module waits and sees): the shift is held past
  // those objects and ego returns over a way back clear of every standing object, before the next stop line or
  // junction; when no such way fits, the module's own plan stays (the stops' business)
  void neroReturnClear(AvoidancePlanningData & data);
  mutable bool nero_rcl_holding_{false};
  // arc lengths from ego along the reference path of the stop lines (stop signs' ref lines, stop-line markings) and the
  // junction lanelets' starts on the route ahead
  std::vector<double> neroStopsAhead(const AvoidancePlanningData & data) const;
  // NERO_SOA_LANE_BLOCKED (narrowweave): a vehicle judged "not a parked object" is traffic only while it waits for
  // something: it, or the head of the row of standing vehicles it stands in (gaps <= the queue rule's), stands within the
  // stop-line rule's distance of a stop line / junction, or a vehicle ahead in that row moves; else it is a parked row
  bool neroWaiting(const AvoidancePlanningData & data, const ObjectData & od) const;
  // NERO_SOA_STOP_SIGN_FIRST (turnenv): hold the module "not ready" while the robot has a stop sign to stop at before the target
  bool neroStopSignHold(const AvoidancePlanningData & data) const;

  // ---- nero (2026-10-25, passstart job): an object ahead makes the pass unsafe in the last metres before the shift
  // starts (scene.cpp, NERO_SOA_ONCOMING_START_YIELD). The unsafe object ahead in this cycle's safety check, or "".
  std::string neroStartYieldObject(bool front, bool rear) const;
  // NERO_SOA_RETURN_AWAY: the new shift lines only return ego toward its lane centre, away from every unsafe object
  bool neroReturnAwayOnly(const AvoidancePlanningData & data) const;

  // ---- nero (2026-10-27, corridor job, QUEUE NWC): NERO_SOA_CORRIDOR_GIVEWAY. A vehicle ahead coming / standing
  // against ego in the free width of a narrow street (scene.cpp, namespace nero_cgw): ego keeps right and stops where
  // the car can pass it, holds until it has passed (or has stood still long enough to be a parked car).
  struct NeroCgwCar
  {
    std::string id;
    double s_near{0.0};    // its nearest point along the reference path from ego
    double lat_lo{0.0};    // its box's lateral extent from the reference path
    double lat_hi{0.0};
    double lo_pred{0.0};   // its lowest edge where it meets ego (a coming car pushed over by its own parked row)
    double v{0.0};         // toward ego (>= 0)
    double width{0.0};
  };
  // beside = also a car level with ego (while holding: released only once it is behind ego's rear)
  std::optional<NeroCgwCar> neroCgwFindCar(const AvoidancePlanningData & data, bool beside) const;
  bool neroCorridorGiveway(AvoidancePlanningData & data) const;
  std::string neroCrLingerBlocked(const AvoidancePlanningData & data, double shift) const;  // v7
  void neroInsertCgwStop(ShiftedPath & shifted_path) const;
  mutable bool nero_cgw_active_{false};
  mutable double nero_cgw_plan_t_{-1.0};      // the last (re-)plan
  mutable bool nero_cgw_pass_{false};        // a coming car clears ego's keep-right body: keep right, pass slowly
  mutable std::unordered_map<std::string, std::deque<std::array<double, 4>>> nero_cgw_hist_;  // UNKNOWN: t, x, y, v
  mutable bool nero_cgw_start_{false};       // install the keep-right line this cycle
  mutable double nero_cgw_shift_{0.0};       // keep-right shift (signed, from the reference path)
  mutable double nero_cgw_ease_{0.0};        // over this distance from ego
  mutable std::optional<geometry_msgs::msg::Pose> nero_cgw_stop_pose_;  // the wait place (base_link)
  mutable std::string nero_cgw_id_;
  mutable double nero_cgw_gone_since_{-1.0};
  mutable double nero_cgw_still_since_{-1.0};  // the car and ego both standing since
  mutable double nero_cgw_until_{-1.0};        // after a release for a parked car: no new give-way for it until then
  mutable std::string nero_cgw_released_id_;
  // passing: past the meeting a second line to this shift (standing objects there need ego further left), from
  // nero_cgw_on_start_ (arc length from ego when planned) over nero_cgw_on_len_; < -1e8: none
  mutable double nero_cgw_on_{-1e9};
  mutable double nero_cgw_on_start_{-1.0};
  mutable double nero_cgw_on_len_{0.0};
  mutable bool nero_cgw_back_{false};          // the car passed: going back to the lane centre before the hold ends
  mutable double nero_cgw_back_until_{-1.0};
  // standing objects on ego's right seen while holding (the module plans no line for them meanwhile): map-frame box
  // corners and obstacle_stop's lateral margin; one no longer published at the end is cleared by the way back
  struct NeroCgwSeen
  {
    std::vector<geometry_msgs::msg::Point> corners;
    double margin;
  };
  mutable std::unordered_map<std::string, NeroCgwSeen> nero_cgw_seen_;
  mutable double nero_cgw_seen_t_{-1.0};
  mutable std::optional<std::vector<geometry_msgs::msg::Point>> nero_cgw_back_past_;  // the way back holds until
                                                                                   // ego's rear is past this box
  void neroCgwRemember(const AvoidancePlanningData & data) const;
  // a box's s0, s1 (arc length from ego) and lo, hi (lateral) on the reference path, every corner on its centre's segment
  std::array<double, 4> neroCgwBox(
    const AvoidancePlanningData & data, const std::vector<geometry_msgs::msg::Point> & corners) const;
  // ---- nero (2026-10-29, twoway job, QUEUE CGWO): NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY. The give-way on an ordinary two-way
  // street (scene.cpp, namespace nero_tw): the pass speed follows the room the coming car leaves ego's keep-right body
  // (< 0: no cap), and only a real parked row pushes a coming car into ego's lane
  mutable double nero_tw_cap_{-1.0};
  mutable bool nero_tw_street_{false};  // the coming car has its own lane's room where it meets ego (not a corridor)
  mutable std::string nero_tw_plan_id_;  // the coming car of the last plan
  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED: passing a coming car on an open street (not cramped); the car whose late check stopped ego
  mutable bool nero_cr_open_{false};
  mutable std::string nero_cr_late_id_;
  mutable double nero_cr_stop_d_{-1.0};
  mutable std::string nero_cr_defer_id_;  // v4: an open-street meeting deferred until start_s before it
  mutable double nero_cr_defer_until_{-1.0};
  mutable double nero_cr_linger_until_{-1.0};  // v7: kept right after the last car until then
  mutable std::unordered_map<std::string, std::deque<std::pair<double, double>>> nero_cr_lo_hist_;  // v7: t, box lo
  mutable bool nero_cr_lingering_{false};  // v6: kept right after a car for the next one  // the late stop's distance (OPEN_STOP_DECEL), < 0: STOP_DECEL
  // standing UNKNOWNs of a solid height: when / where first seen standing still (t first, x, y, t last)
  mutable std::unordered_map<std::string, std::array<double, 4>> nero_tw_still_;
  void neroTwStillUpdate() const;
  // ego's planned shift s metres ahead (the previous cycle's shift path; nero_cgw_shift_ without one)
  double neroTwShiftAt(double s) const;
  bool neroTwRowObject(const autoware_perception_msgs::msg::PredictedObject & q) const;
  // NERO_SOA_CORRIDOR_GIVEWAY_DEBUG=1 (log only): one line per coming candidate and cycle
  void neroTwDebugCand(
    const AvoidancePlanningData & data, const autoware_perception_msgs::msg::PredictedObject & o,
    const std::string & id, double s_near, double lo, double hi, double v, double lane_left, double e_hi,
    bool beside) const;

  auto getTurnSignal(const ShiftedPath & spline_shift_path, const ShiftedPath & linear_shift_path)
    -> TurnSignalInfo;

  // post process

  /**
   * @brief extend backward length so that path shift inserts behind shift lines.
   * @param current output path.
   * @return extended path.
   */
  PathWithLaneId extendBackwardLength(const PathWithLaneId & original_path) const;

  /**
   * @brief reset registered shift lines.
   * @details reset only when the base offset is zero. Otherwise, sudden steering will be caused;
   */
  void removeRegisteredShiftLines(const uint8_t state)
  {
    constexpr double threshold = 0.1;
    if (std::abs(path_shifter_.getBaseOffset()) > threshold) {
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 3000, "base offset is not zero. can't reset registered shift lines.");
      return;
    }

    unlockNewModuleLaunch();

    for (const auto & left_shift : left_shift_array_) {
      if (rtc_interface_ptr_map_.at("left")->isRegistered(left_shift.uuid)) {
        rtc_interface_ptr_map_.at("left")->updateCooperateStatus(
          left_shift.uuid, true, state, std::numeric_limits<double>::lowest(),
          std::numeric_limits<double>::lowest(), clock_->now());
      }
    }

    for (const auto & right_shift : right_shift_array_) {
      if (rtc_interface_ptr_map_.at("right")->isRegistered(right_shift.uuid)) {
        rtc_interface_ptr_map_.at("right")->updateCooperateStatus(
          right_shift.uuid, true, state, std::numeric_limits<double>::lowest(),
          std::numeric_limits<double>::lowest(), clock_->now());
      }
    }

    if (!path_shifter_.getShiftLines().empty()) {
      left_shift_array_.clear();
      right_shift_array_.clear();
    }

    generator_.reset();
    path_shifter_.setShiftLines(ShiftLineArray{});
  }

  /**
   * @brief remove behind shift lines.
   * @param path shifter.
   */
  void postProcess() override
  {
    const size_t idx = planner_data_->findEgoIndex(path_shifter_.getReferencePath().points);
    path_shifter_.removeBehindShiftLineAndSetBaseOffset(idx);
  }

  struct RegisteredShiftLine
  {
    UUID uuid;
    Pose start_pose;
    Pose finish_pose;
    double relative_longitudinal{0.0};
  };

  using RegisteredShiftLineArray = std::vector<RegisteredShiftLine>;

  bool arrived_path_end_{false};

  bool safe_{true};

  std::set<std::string> ignore_signal_ids_;

  std::shared_ptr<AvoidanceHelper> helper_;

  std::shared_ptr<AvoidanceParameters> parameters_;

  // where things lie along the reference path, for this cycle (not in AvoidancePlanningData: other modules are built with that)
  std::shared_ptr<utils::static_obstacle_avoidance::LaneRuler> ruler_;

  // this cycle's avoidance targets that are so only for what they stand beside, as the list had them: still watched by the safety check
  mutable ObjectDataArray passed_along_;

  // the people the way goes round, until they are behind (getGoneRound): their numbers, and this cycle's objects
  mutable std::vector<UUID> gone_round_ids_;
  mutable ObjectDataArray gone_round_;

  // does this way keep the least room to those of them who stand? Asked in every cycle, by both safety checks
  bool keepsRoomToWhoStands(const ShiftedPath & way) const;

  utils::static_obstacle_avoidance::ShiftLineGenerator generator_;

  AvoidancePlanningData avoid_data_;

  PathShifter path_shifter_;

  // NERO_SOA_REPLAN_ANCHOR (shift_line_generator.hpp, scene.cpp neroAnchorResolve): how this cycle's fresh plan is joined to the
  // robot's state and what it replaces
  struct NeroAnchor
  {
    int mode{0};  // 0 none; 1 the registered line(s) in progress are kept; 2 from rest; 3 carrier to the plan; 4 carrier to a stop
    double base{0.0};  // the path shifter's base offset with the re-plan (modes 2-4)
    std::vector<UUID> keep_ids{};  // mode 1: the registered lines that stay
    double keep_until_lon{-1.0e9};  // mode 1: where the last of them ends [m from ego]
    size_t n_chord{0};  // the first lines made by the anchor
    double stamp_base{0.0};  // the registered plan the re-plan was joined to
    std::vector<UUID> stamp_ids{};
    std::vector<char> made{};  // per new line: 1 = made or changed by the re-plan (the comfort / drivable-bound checks judge these,
                               // as the stock module judges its new lines only), 0 = a registered line re-registered as it was
    bool comfortable{true};
  };
  mutable NeroAnchor nero_ra_;
  mutable double nero_ab_since_{-1.0};  // NERO_SOA_ANCHOR_BOUND (anchorfrag a5): the bound has refused the joined plan since
  mutable double nero_ab_last_{-1.0};   // ... and last at
  mutable bool nero_ab_prev_refused_{false};  // ... fillShiftLine refused the anchor's joined plan by the drivable bound (a8)
  mutable double nero_ab_frag_t_{-1.0};  // ... the last cycle NERO_SOA_FRAG put its stop in (a6: the rule acts only while it holds the robot)
  mutable UUID nero_ab_frag_id_{};  // ... its target (a9: the cut must pass it and keep its hard margin)
  void neroAnchorResolve(AvoidancePlanningData & data) const;
  bool neroAnchorApply(PathShifter & path_shifter, const AvoidLineArray & lines) const;
  void neroAnchorConfigure(PathShifter & path_shifter) const;
  void neroAnchorSetBase(PathShifter & path_shifter, const double base) const;

  RegisteredShiftLineArray left_shift_array_;

  RegisteredShiftLineArray right_shift_array_;

  UUID candidate_uuid_;

  ObjectDataArray clip_objects_;

  // TODO(Satoshi OTA) create detected object manager.
  ObjectDataArray registered_objects_;

  // TODO(Satoshi OTA) remove this variable.
  mutable ObjectDataArray ego_stopped_objects_;

  // TODO(Satoshi OTA) remove this variable.
  mutable ObjectDataArray stopped_objects_;

  mutable size_t safe_count_{0};

  mutable DebugData debug_data_;

  mutable std::shared_ptr<AvoidanceDebugMsgArray> debug_msg_ptr_;

  mutable std::vector<AvoidanceDebugMsg> debug_avoidance_initializer_for_shift_line_;

  mutable rclcpp::Time debug_avoidance_initializer_for_shift_line_time_;

  bool force_deactivated_{false};
  rclcpp::Time last_deactivation_triggered_time_;

  // ---- nero (2026-10-28, pathstep job, QUEUE SPS): NERO_SOA_PATH_FROM_EGO. A plan whose change at / right in front of
  // the robot it cannot follow (a freeze that drops the line ego is on and eases flat from ego, a re-based path when
  // lines pass) is blended into the output from the previous output (from the robot's real place when it is off that)
  // over a length the module's maximum lateral jerk allows at ego's speed, anchored on the map (scene.cpp, nero_pfe)
  void neroPathFromEgo(const AvoidancePlanningData & data, ShiftedPath & shifted_path);
  bool nero_pfe_active_{false};
  geometry_msgs::msg::Point nero_pfe_start_;  // where the blend starts (on the reference path)
  double nero_pfe_length_{0.0};
  std::vector<double> nero_pfe_fs_, nero_pfe_fv_;  // the profile it starts from: arc length from the start, shift
  PathShifter nero_pfe_shifter_;                    // the module's plan (lines, base offset) of the previous cycle
  bool nero_pfe_have_{false};
};

}  // namespace autoware::behavior_path_planner

#endif  // AUTOWARE__BEHAVIOR_PATH_STATIC_OBSTACLE_AVOIDANCE_MODULE__SCENE_HPP_
