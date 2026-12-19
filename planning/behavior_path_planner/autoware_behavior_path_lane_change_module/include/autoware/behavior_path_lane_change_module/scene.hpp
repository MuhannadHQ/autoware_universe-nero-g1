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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__SCENE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__SCENE_HPP_

#include "autoware/behavior_path_lane_change_module/base_class.hpp"
#include "autoware/behavior_path_lane_change_module/structs/data.hpp"

#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner::nero_kr
{
struct Fit;  // utils/nero_kr.hpp (KRUTURN ku4: the junction test of the lean + crossing)
}  // namespace autoware::behavior_path_planner::nero_kr

namespace autoware::behavior_path_planner
{
using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebug;
using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebugMap;
using autoware::behavior_path_planner::utils::path_safety_checker::ExtendedPredictedObject;
using autoware::behavior_path_planner::utils::path_safety_checker::
  PoseWithVelocityAndPolygonStamped;
using autoware::behavior_path_planner::utils::path_safety_checker::PoseWithVelocityStamped;
using autoware::behavior_path_planner::utils::path_safety_checker::PredictedPathWithPolygon;
using autoware::route_handler::Direction;
using autoware_internal_planning_msgs::msg::PathWithLaneId;
using geometry_msgs::msg::Point;
using geometry_msgs::msg::Pose;
using geometry_msgs::msg::Twist;
using lane_change::LanesPolygon;
using utils::path_safety_checker::ExtendedPredictedObjects;
using utils::path_safety_checker::RSSparams;

class NormalLaneChange : public LaneChangeBase
{
public:
  NormalLaneChange(
    const std::shared_ptr<LaneChangeParameters> & parameters, LaneChangeModuleType type,
    Direction direction);

  NormalLaneChange(const NormalLaneChange &) = delete;
  NormalLaneChange(NormalLaneChange &&) = delete;
  NormalLaneChange & operator=(const NormalLaneChange &) = delete;
  NormalLaneChange & operator=(NormalLaneChange &&) = delete;
  ~NormalLaneChange() override = default;

  void update_lanes(const bool is_approved) final;

  void update_transient_data(const bool is_approved) final;

  void update_filtered_objects() final;

  void updateLaneChangeStatus() override;

  std::pair<bool, bool> getSafePath(LaneChangePath & safe_path) const override;

  LaneChangePath getLaneChangePath() const override;

  BehaviorModuleOutput getTerminalLaneChangePath() const override;

  BehaviorModuleOutput generateOutput() override;

  void extendOutputDrivableArea(BehaviorModuleOutput & output) const override;

  void insert_stop_point(
    const lanelet::ConstLanelets & lanelets, PathWithLaneId & path,
    const bool is_waiting_approval = false) override;

  void insert_stop_point_on_current_lanes(
    PathWithLaneId & path, const bool is_waiting_approval = false);

  PathWithLaneId getReferencePath() const override;

  std::optional<PathWithLaneId> extendPath() override;

  void resetParameters() override;

  TurnSignalInfo updateOutputTurnSignal() const override;

  bool calcAbortPath() override;

  PathSafetyStatus isApprovedPathSafe() const override;

  bool nero_in_hold_mode() const;  // NERO hold (non-virtual: no layout change)

  // NERO_LC_YIELD_FRONT (session 4): the speed cap while waiting (< 0: none). Non-virtual: no layout change.
  double nero_yield_cap() const;

  // NERO_LC_FIX_10819 (routelc job): upstream #10819's blinker-time reset on a cycle with no valid path, kept out of
  // resetParameters() (also called on exit / success) so the car is unchanged with the switch unset. Non-virtual.
  void nero_reset_signal_time() const { set_signal_activation_time(true); }

  // NERO_LC_MULTI_STOP_OFFSET (routelc job): the waiting stop's offset before the terminal start. Non-virtual.
  double nero_stop_offset() const;
  bool nero_two_or_more_due() const;  // the distance buffer holds two or more changes (non-virtual)
  // NERO_LC_ABORT_ROOM=<margin m>,<stall s> (mainlane-6): A) a reason string when an abort should be refused (the NERO hold is
  // latched, something stands in the current lane within the abort's return length + margin, the hold can stop the robot on its
  // approved path with the footprint still in the current lanes); B) true when an abort has stalled (robot standing >= stall s,
  // abort not finished, footprint inside the current lanes) -> cancel. Both empty / false when the switch is unset (non-virtual).
  std::optional<std::string> nero_abort_room_refuse(bool decide = true);  // decide false: record positions only (every cycle)
  bool nero_abort_stalled();
  // NERO_LC_ABORT_RESUME=<safe s>,<min abort s>,<max offset m>[,<debug>] (mainpass, 12-14 #15): true when an abort of a NORMAL change
  // should end before its return is done because the change is approvable again (-> cancel, a new change). False when unset (non-virtual).
  bool nero_abort_resume();
  // NERO_LC_CANCEL_CLEAR (abortsoa v12c): true = refuse a prepare-phase cancel whose line squeezes a standing current-lane car
  bool nero_cancel_squeeze_refuse();
  // NERO_LC_ABORT_CLEAR=<gap m>[,<mode>] (abortsoa): at the approval, the path an abort would return to (the previous module's output)
  // must clear every parked vehicle beside it by <gap>, else the approval waits (safe_count reset). Non-virtual.
  void nero_abort_clear_check(int & safe_count);
  void nero_stuck_clear(lane_change::TargetObjects & objs) const;  // NERO_LC_STUCK_CLEAR (abortsoa v12)
  // NERO_LC_STUCK_CLEAR 3rd field (abortsoa v12b): log the stand-start candidates around the held standing cars (log only)
  void nero_stand_probe(
    const lane_change::TargetObjects & objs, const ExtendedPredictedObjects & held_objs, double gap_need) const;
  // NERO_LC_STAND_OUT (abortsoa v12b): held stuck on an approved change that squeezes a standing car, a stand-start change around it
  // replaces the approved path (called by the interface before the approved path's safety check; approved_safe = the last verdict)
  void nero_stand_out(bool approved_safe);
  std::optional<LaneChangePath> nero_stand_out_pick(
    const lane_change::TargetObjects & objs, const ExtendedPredictedObjects & standing, double gap_need, double max_head_deg,
    std::string & why) const;
  // NERO_LC_RUN_CLEAR (abortsoa v12d): while the change is approved and moving, an approved path that passes a standing car of the
  // current lanes closer than the trigger is bumped sideways toward the target lane (same change, same end; called by the interface
  // before the approved path's safety check; approved_safe = the last verdict). Non-virtual.
  void nero_run_clear(bool approved_safe);
  // NERO_LC_ABORT_CLEAR v6: the least footprint gap of the path an abort returns to from a standing object (len m from the robot)
  double nero_return_clearance(const ExtendedPredictedObject & o, double len) const;
  // NERO_LC_ABORT_CLEAR v7: the same on the path an abort decided now would drive (calcAbortPath's NERO_LC_ABORT_SMOOTH return);
  // d0 / L / firm = the return's start offset, length and limits
  double nero_abort_return_clearance(
    const ExtendedPredictedObject & o, double len, double & d0, double & L, bool & firm, bool force_firm = false,
    double v_plan = -1.0, double extra_lag = 0.0) const;
  bool nero_smooth_return_possible() const;  // NERO_LC_ABORT_SMOOTH: the smooth return keeps the body inside the current lanes
  bool nero_return_fits(double extra_lag, bool log, double * peak_out = nullptr) const;  // NERO_LC_ABORT_SMOOTH: the firm return after lag + extra_lag fits (peak_out: its peak offset, -1 = not judged)
  // NERO_LC_ABORT_CLOSER (mainlc-6): this cycle's closer (false = none, state cleared); a closer seen within 0.35 s; its firm
  // return clears it from its arrival on and no current-lane car is close behind. Non-virtual.
  bool nero_closer_update(bool unsafe);
  bool nero_closer_active() const;
  bool nero_closer_return_possible(bool log) const;
  bool nero_closer_past_terminal() const;  // mainlc-10: a closer near the change's terminal needing >= a_end (9th field)
  // NERO_LC_TURN_ANGLED_R / _L (lcmissed 2026-12-20, scene.cpp): the last change before a same-side turn may end angled.
  // apply: this cycle's credit to the last start (0 = none), from update_transient_data; acting: applied this cycle;
  // committed: approved while acting (no take-back after the prepare phase); corner_clear: the go gate. Non-virtual.
  double nero_turn_angled_apply(bool is_approved);
  bool nero_turn_angled_acting() const;
  bool nero_turn_angled_committed() const;
  bool nero_turn_angled_corner_clear() const;
  // NERO_LC_GIVEUP (scene.cpp): true while a held route change near the lane end is given up (ego carries on, re-route asked)
  bool nero_lc_giveup();
  // NERO_LC_PERSIST (lc-persist 2026-12-15): no give-up, the new route is asked for once the last start is passed. Non-virtual.
  void nero_lc_persist();
  // NERO_LC_LEAN_BOTH: the side room to the cars beside; where a change taken back ends. Non-virtual.
  // by: NERO_LC_LEAN_AHEAD, the seconds the way back may take for the car that sets the cap (0 = as the car); ahead: the held lean's
  // call (NERO_LC_LEAN_AHEAD judges a car moving out where it will be beside the robot)
  double nero_lean_side_cap(
    double room, double side, double horizon, std::string & id, double * by = nullptr, bool ahead = false) const;
  double nero_abort_lean_offset(const std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> & base) const;
  // lcturn 2026-11-29 C1 (src/nero_c1.cpp). Non-virtual: no layout change.
  // NERO_LC_SIGHT_BESIDE=1: NERO_LC_SIGHT's lanes cut to the target lanelets that begin at or behind ego (+ the lanes leading in).
  void nero_c1_sight_lanes(lanelet::ConstLanelets & tl) const;
  // NERO_LC_SLOW_CHANGE: the plan of a route change behind the standing vehicles of the target lane (evaluated once a cycle);
  // the waiting path's speed cap (false: none; v_w reached d_slow ahead braking at b, never more than b_max from ego's speed);
  // the give-up gate: 0 = the car, 1 = such a change still fits: no give-up, 2 = it no longer fits: the give-up at any speed.
  void nero_c1_update() const;
  bool nero_c1_slow_cap(double & v_w, double & d_slow, double & b, double & b_max) const;
  bool nero_persist_speed(double & to_last, double & v_floor, double & decel) const;  // NERO_LC_PERSIST (interface.cpp)
  bool nero_busy_lamp_off() const;  // NERO_LC_BUSY_CLEAR (lclate): no lamp while the early change waits for an avoidance shift ahead
  int nero_c1_giveup_gate() const;
  // NERO_LC_COMMIT_ROUTE=<walk>[,<recheck>] (lcearly 2026-11-24, scene.cpp): NERO_LC_COMMIT_ZONE decided from where ego's own
  // lane leaves the route (walked along the route from ego's lanelet), not from current_lanes.back(); recheck: a change still
  // waiting for approval is cancelled while the zone holds it. Non-virtual: no layout change.
  struct NeroCommitRouteParam
  {
    bool walk{false};
    bool recheck{false};
    bool free{false};
  };
  static const NeroCommitRouteParam & nero_commit_route_param();
  bool nero_commit_zone_holds(const char * where);
  bool nero_busy_shift_ahead(double lookahead, double & shift, double & shift_at, double & over, double & over_at) const;
  bool nero_busy_shift_toward() const;  // NERO_LC_BUSY_TOWARD (lcfinish-3)
  double nero_busy_own_hold() const;    // NERO_LC_BUSY_OWN (lczone): the last change holding its own lean waits for the base zone
  bool nero_commit_zone_recheck();
  // NERO_LC_GAP_AHEAD (mainlane-7): a candidate check dropped a passer coming from behind within the last 0.5 s (a gap is planned). Non-virtual.
  bool nero_gap_picked() const;
  // NERO_LC_LEAN_CARRY 2nd field = 1 (lc2check, LCLEANCONT-1201): this instance carried a held lean into its first cycles and holds it in
  // this cycle's path (set by update_transient_data every cycle)
  bool nero_lean_first_out() const;
  // NERO_LC_LEAN_FRESH (lcjerk 2026-12-20): called by the interface each cycle this instance's output is returned as the plan
  // (planWaitingApproval / a non-IDLE plan); unset = nothing stored. Non-virtual, no data members.
  void nero_lean_output_used() const;
  // NERO_LC_APPROVE_CHECK (lc2check, LC2CHECK-1201): isApprovedPathSafe() run on the path about to be approved (status_.lane_change_path
  // = the chosen candidate), its queue bookkeeping restored; true = unsafe, why = the first unsafe object (no data members: the
  // avoidance_by_lane_change module derives from this class)
  bool nero_approve_check_unsafe(std::string & why) const;
  // NERO_LC_APPROVE_CHECK preview (Fable research/fable_lc2check): true = a moving car behind in the target lane fails both the approved
  // form of R79's S_crit at the speed it can read within the next second and the abort RSS at the end of the change
  bool nero_approve_preview_refuses(const LaneChangePath & path, std::string & why) const;
  bool nero_lead_approve_refuses(std::string & why) const;  // NERO_LC_LEAD_APPROVE
  double nero_pace_cap(double & s_leave, double & s_lc, double & v_lat) const;  // NERO_LC_GAP_AHEAD_PACE: speed cap up to the leave (-1 none)
  // streamjoin job: the car's rolling wait acts for this direction; this change starts from the robot standing at its
  // waiting stop with two or more changes due (NERO_LC_MULTI_STAND_*). Non-virtual.
  bool nero_rolling_wait_dir() const;
  bool nero_stand_start() const;
  void nero_note_finished() const;      // this change finished (time per direction)
  bool nero_continues_change() const;   // a change in the same direction finished just before this one started
  // NERO_LC_MULTI_ROLL: the speed at which ego reaches its waiting stop when the passing target-lane cars are the change's
  // gap ahead of it (-1: none). Non-virtual.
  double nero_roll_arrival_cap(const double dist_to_stop) const;
  // streamjoin2: the time ego needs so that the passing target-lane cars are the change's front gap ahead of its nose at
  // a stop dist_to_stop ahead (0: none passing); and "this change waits for a gap in a passing stream" (latched per module
  // instance: unsafe while such cars pass). Non-virtual.
  double nero_passing_need(const double dist_to_stop) const;
  bool nero_gap_wait() const;
  std::string nero_passing_behind() const;  // streamjoin2: passing cars not yet past ego's nose (ids, "" = none)

  // NERO_LC_STOP_COMFORT (routelc job): a terminal stop never closer than v^2 / 2a ahead of the moving robot. Non-virtual.
  // latch (mainlc-11, NERO_LC_STOP_COMFORT 2nd field): the terminal stop it placed keeps its place on the map while it is used.
  // arc_reach (mainlc-13, 3rd field a_reach): the last change's latest stop place the overrun borrow still reaches (+inf = none).
  double nero_comfort_stop_arc(
    const double arc_length_to_stop, const PathWithLaneId & path, const double arc_length_hard_end,
    const bool latch = false, const double arc_reach = std::numeric_limits<double>::infinity()) const;

  // NERO_LC_KEEP_RIGHT_GATE="<min_end_m>,<lead_dv>,<lead_m>,<lead_t>" (trips job 2026-10-24): a change to the RIGHT that
  // the route does not need soon (ego's current lanes go on > min_end_m: a keep-right change of NERO_KEEP_RIGHT_LANES) is
  // not requested while (a) a car ahead in the target lane slower than ego's maximum by > lead_dv is within lead_m, or
  // (moving) would be reached within lead_t s (stay left and pass it), or (b) UN R79 5.6.4.7 / R157 5.2.6.7.2.2 do not hold: a car at the speed limit + 30 km/h at
  // the edge of the rear view (40 m; a car behind ego does not shorten it: side / top lidars) or any seen car behind in the target
  // lane closer than S_crit = dv 0.4 + dv^2 / 6 + v_e 1.0. Only blocks; unset = upstream. Non-virtual: no layout change.
  bool nero_keep_right_discretionary() const;
  bool nero_keep_right_gate_blocks() const;
  // keepright-3 (2026-12-08, KEEPRIGHT_DESIGN.md; NERO_LC_KEEP_RIGHT_GATE field 5 = 1): the rear view meter's gate verdict of this
  // cycle ("" = passes; cached per cycle), this keep-right change's drift state (utils/nero_kr.hpp), the approval hold (the crossing
  // waits until the drift was held <lean s> at the line) and the waiting change's cancel once a given-back drift is back. Non-virtual.
  bool nero_kr_instance() const;
  std::string nero_kr_gate_why() const;
  // KRVIEW-1210 (NERO_LC_KEEP_RIGHT_GATE 13th field): the gate's verdict for a lean that is out: "" while a rear view (meter) block is
  // younger than <view hold s> (lean_out false or the field unset: the verdict itself)
  std::string nero_kr_gate_why_lean(bool lean_out) const;
  bool nero_kr_hold_approval() const;
  bool nero_kr_cancel_ready() const;
  // KRUTURN-1209 (NERO_LC_KR_UTURN, utils/nero_kr.hpp): the window after a U-turn. nero_kru_tick: once per cycle, is the robot in a
  // U-turn lanelet / has it left one (opens the window); nero_kru_lamp_first: this keep-right change may be requested lamp first now;
  // nero_kru_waiting: a lamp-first request stands (lamp on, lane centre, the crossing on the gate); nero_kru_pending: the window is
  // open and its wait not spent (a lean is started only after the gate's steady time, also by the idle instance). Non-virtual.
  void nero_kru_tick() const;
  bool nero_kru_lamp_first() const;
  bool nero_kru_waiting() const;
  bool nero_kru_pending() const;
  // KRUTURN ku4 / ku5 (kruturn/DESIGN.md section 9). nero_kr_fit_on: the junction test acts for this keep-right change now
  // (NERO_LC_KEEP_RIGHT_GATE 12th field, or NERO_LC_KR_UTURN inside its window / while its wait stands); nero_kr_fit: can the lean
  // still become a crossing before the next regulatory element, with <margin s> of driving to spare (nero_kr::Fit; as_new: a lean
  // started now from where the robot is, whatever this instance's lean state says); nero_kr_reg_cancel_waits: the stock cancel of
  // a waiting change near a regulatory element waits (a lamp-first wait stands, or this change's lean is still out and
  // nero_kr_cancel_ready is giving it back). Non-virtual.
  bool nero_kr_fit_on() const;
  nero_kr::Fit nero_kr_fit(double margin_s, bool as_new) const;
  bool nero_kr_reg_cancel_waits() const;
  // NERO_LC_REG_HOLD (lcmust 2026-12-16): a waiting route change keeps its lamp and lean through a junction / crosswalk / traffic light
  // (the crossing waits for its end). nero_reg_hold: it acts for this change; nero_reg_hold_note: the change stands (every cycle, any state);
  // nero_reg_hold_request: a re-created instance, or one right after a U-turn, may be requested with the junction ahead. Non-virtual.
  bool nero_reg_hold() const;
  void nero_reg_hold_note(bool waiting) const;
  bool nero_reg_hold_request() const;
  // NERO_LC_LEAN_STAY (lcmust): an approved change found unsafe while the robot is still at its lean: nothing to return from. Non-virtual.
  bool nero_lean_stay() const;

  // NERO_LC_QUEUE (mainlane-19, LCQUEUE step 1, option A; scene.cpp): a change at the lane end beside a slow target-lane queue.
  // nero_queue_on: the switch is set (static); nero_queue_eval: the per-cycle evaluation (lead L, follower F, histories, phase) and
  // whether the queue mode is ACTIVE; nero_queue_path_check: the queue verdict of one path (nullopt = not active: the car's check);
  // the rest: the candidates' log, the approved path's hold, the output speed cap. Non-virtual / static: no layout change.
  static bool nero_queue_on();
  bool nero_queue_eval() const;
  std::optional<PathSafetyStatus> nero_queue_path_check(
    const LaneChangePath & path, const lane_change::TargetObjects & objects, const bool approved,
    CollisionCheckDebugMap & debug_data, double * s_stop_out = nullptr) const;
  void nero_queue_note_candidate() const;
  void nero_queue_flush_candidates() const;
  std::optional<PathSafetyStatus> nero_queue_hysteresis(const PathSafetyStatus & approved_path_safety_status);
  bool nero_queue_hold_latched() const;
  void nero_queue_cap_output(PathWithLaneId & path) const;
  // NERO_LC_QUEUE_PACE (mainlc-16, scene.cpp NeroQueuePaceCfg): the waiting output's speed cap beside a slow moving target-lane queue
  // (called by LaneChangeInterface::planWaitingApproval; returns at once with the switch unset). Non-virtual: no layout change.
  void nero_queue_pace_output(PathWithLaneId & path) const;

  PathSafetyStatus evaluateApprovedPathWithUnsafeHysteresis(
    PathSafetyStatus approved_path_safety_status) override;

  bool isRequiredStop(const bool is_trailing_object) override;

  bool hasFinishedLaneChange() const override;

  // NERO_LC_FIX_12280 (port of upstream #12280)
  bool hasMissedLaneChangePath() const override;

  bool isAbleToReturnCurrentLane() const override;

  bool is_near_terminal() const final;

  bool isEgoOnPreparePhase() const override;

  bool isAbleToStopSafely() const override;

  bool hasFinishedAbort() const override;

  bool isAbortState() const override;

  bool isLaneChangeRequired() override;

  bool isStoppedAtRedTrafficLight() const override;

  bool is_near_regulatory_element() const final;

  TurnSignalInfo get_current_turn_signal_info() const final;

protected:
  lanelet::ConstLanelets get_lane_change_lanes(const lanelet::ConstLanelets & current_lanes) const;

  TurnSignalInfo get_terminal_turn_signal_info() const final;

  lane_change::TargetObjects get_target_objects(
    const FilteredLanesObjects & filtered_objects,
    const lanelet::ConstLanelets & current_lanes) const;

  FilteredLanesObjects filter_objects() const;

  void filterOncomingObjects(PredictedObjects & objects) const;

  std::vector<LaneChangePhaseMetrics> get_prepare_metrics() const;
  double nero_lead_follow_cap(double path_velocity, double current_velocity) const;  // NERO_LC_LEAD_FOLLOW
  std::vector<LaneChangePhaseMetrics> get_lane_changing_metrics(
    const PathWithLaneId & prep_segment, const LaneChangePhaseMetrics & prep_metrics,
    const double shift_length, const double dist_to_reg_element,
    lane_change::MetricsDebug & debug_metrics) const;

  bool get_lane_change_paths(LaneChangePaths & candidate_paths) const;

  bool get_path_using_frenet(
    const std::vector<LaneChangePhaseMetrics> & prepare_metrics,
    const lane_change::TargetObjects & target_objects,
    const std::vector<std::vector<int64_t>> & sorted_lane_ids,
    LaneChangePaths & candidate_paths) const;

  bool get_path_using_path_shifter(
    const std::vector<LaneChangePhaseMetrics> & prepare_metrics,
    const lane_change::TargetObjects & target_objects,
    const std::vector<std::vector<int64_t>> & sorted_lane_ids,
    LaneChangePaths & candidate_paths) const;

  bool check_candidate_path_safety(
    const LaneChangePath & candidate_path, const lane_change::TargetObjects & target_objects) const;

  std::optional<PathWithLaneId> compute_terminal_lane_change_path() const;

  bool isValidPath(const PathWithLaneId & path) const override;

  PathSafetyStatus isLaneChangePathSafe(
    const LaneChangePath & lane_change_path,
    const std::vector<std::vector<PoseWithVelocityStamped>> & ego_predicted_paths,
    const lane_change::TargetObjects & collision_check_objects,
    const utils::path_safety_checker::RSSparams & rss_params,
    CollisionCheckDebugMap & debug_data,
    const bool is_approved = false,  // NERO_LC_FIX_11360: only read when the switch is set
    // NERO_LC_FIX_11360: the predictions the NERO_LC_R79_* block judges on (nullptr = ego_predicted_paths)
    const std::vector<std::vector<PoseWithVelocityStamped>> * r79_ego_predicted_paths = nullptr) const;

  bool is_colliding(
    const LaneChangePath & lane_change_path, const ExtendedPredictedObject & obj,
    const std::vector<PoseWithVelocityStamped> & ego_predicted_path,
    const RSSparams & selected_rss_param, const bool check_prepare_phase,
    CollisionCheckDebugMap & debug_data) const;

  double get_max_velocity_for_safety_check() const;

  bool is_ego_stuck() const;

  bool check_prepare_phase() const;

  void set_stop_pose(
    const double arc_length_to_stop_pose, PathWithLaneId & path, const std::string & reason = "");

  void updateStopTime();

  double getStopTime() const { return stop_time_; }

  const lanelet::ConstLanelets & get_target_lanes() const
  {
    return common_data_ptr_->lanes_ptr->target;
  }

  void update_dist_from_intersection();

  /**
   * @brief Check whether the ego vehicle is currently located in either the
   *        current lanes or the target lanes used for lane change planning.
   *        (NERO_LC_FIX_11599: port of upstream #11599)
   *
   * @return true   ego vehicle is on one of the current or target lanelets.
   */
  bool is_ego_in_current_or_target_lanes() const final;

  std::vector<PathPointWithLaneId> path_after_intersection_;
  double stop_time_{0.0};
};
}  // namespace autoware::behavior_path_planner
#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__SCENE_HPP_
