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

#include "autoware/behavior_path_lane_change_module/interface.hpp"
#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include <cstdio>
#include <chrono>
#include <array>

#include "autoware/behavior_path_lane_change_module/utils/markers.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/interface/scene_module_interface.hpp"
#include "autoware/behavior_path_planner_common/interface/scene_module_visitor.hpp"
#include "autoware/behavior_path_planner_common/marker_utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"

#include <autoware_utils/ros/marker_helper.hpp>
#include <autoware_utils/system/time_keeper.hpp>

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <memory>
#include <vector>
#include <string>
#include <unordered_map>
#include <utility>

namespace autoware::behavior_path_planner
{
using autoware_utils::append_marker_array;
using utils::lane_change::assignToCandidate;

LaneChangeInterface::LaneChangeInterface(
  const std::string & name, rclcpp::Node & node, std::shared_ptr<LaneChangeParameters> parameters,
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> & rtc_interface_ptr_map,
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>> &
    objects_of_interest_marker_interface_ptr_map,
  const std::shared_ptr<PlanningFactorInterface> & planning_factor_interface,
  std::unique_ptr<LaneChangeBase> && module_type)
: SceneModuleInterface{name, node, rtc_interface_ptr_map, objects_of_interest_marker_interface_ptr_map, planning_factor_interface},  // NOLINT
  parameters_{std::move(parameters)},
  module_type_{std::move(module_type)}
{
  module_type_->setTimeKeeper(getTimeKeeper());
  logger_ = utils::lane_change::getLogger(module_type_->getModuleTypeStr());
}

void LaneChangeInterface::processOnExit()
{
  // NERO_LC_DEBUG (log only, lcjerk 2026-12-19): every exit of an instance, with its state; one with no "[NERO_LC_EXIT] cancel" /
  // "success" line before it in the same cycle was deleted by the planner manager (12-17 18:56:44: a waiting change with its lean
  // ended on a same-uuid re-route and no line said which exit)
  if (std::getenv("NERO_LC_DEBUG") != nullptr) {
    RCLCPP_INFO(
      getLogger(), "[NERO_LC_EXIT] %s exits: status %d waiting %d abort %d (last failure check: %s)", name().c_str(),
      static_cast<int>(getCurrentStatus()), isWaitingApproval() ? 1 : 0, module_type_->isAbortState() ? 1 : 0,
      std::string(interface_debug_.failing_reason).c_str());
  }
  module_type_->resetParameters();
  debug_marker_.markers.clear();
  post_process_safety_status_ = {};
  resetPathCandidate();
}

bool LaneChangeInterface::isExecutionRequested() const
{
  if (getCurrentStatus() == ModuleStatus::RUNNING) {
    return true;
  }

  return module_type_->isLaneChangeRequired();
}

bool LaneChangeInterface::isExecutionReady() const
{
  return module_type_->isSafe() && !module_type_->isAbortState();
}

void LaneChangeInterface::updateData()
{
  autoware_utils::ScopedTimeTrack st(__func__, *getTimeKeeper());
  module_type_->setPreviousModuleOutput(getPreviousModuleOutput());
  module_type_->update_lanes(getCurrentStatus() == ModuleStatus::RUNNING);
  module_type_->update_filtered_objects();
  module_type_->update_transient_data(getCurrentStatus() == ModuleStatus::RUNNING);
  module_type_->updateSpecialData();

  if (isWaitingApproval() || module_type_->isAbortState()) {
    if (!nero_abl_idle_skip()) {
      module_type_->updateLaneChangeStatus();
    }
  }
  // NERO_LC_DEBUG (log only, lca job): the instance's state each 0.5 s (is the path search running at all?)
  {
    static std::unordered_map<std::string, double> last;
    const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    double & l = last[name()];
    if (std::getenv("NERO_LC_DEBUG") != nullptr && now - l > 0.5) {
      l = now;
      RCLCPP_INFO(
        getLogger(), "[NERO_LC_STATE] %s status %d waiting %d abort %d valid %d safe %d", name().c_str(),
        static_cast<int>(getCurrentStatus()), isWaitingApproval() ? 1 : 0, module_type_->isAbortState() ? 1 : 0,
        module_type_->isValidPath() ? 1 : 0, module_type_->isSafe() ? 1 : 0);
    }
  }

  module_type_->resetStopPose();
  updateDebugMarker();
}

// NERO_LC_ABL_IDLE_GUARD=1 (MRM job 2026-10-25): the idle avoidance_by_lane_change module is always "waiting approval"
// (its processOnEntry calls waitApproval, and the manager enters the idle instance every cycle), so updateData ran the
// full lane change path search (frenet candidates near the lane end) every cycle only for isExecutionRequested() =
// isLaneChangeRequired() && specialRequiredCheck() && isValidPath() to come out false on one of the first two terms.
// At the 10-25 12:43 lane end that search cost 90-130 ms per cycle on top of the lane change's own -> MRM. Skip it
// while one of those two terms is false (the request is the same: false); a registered module is not affected.
// Its safe-cycle count (NERO_LC_MIN_SAFE_CYCLES) then starts when it has a target. Unset = upstream.
bool LaneChangeInterface::nero_abl_idle_skip()
{
  static const bool on = [this] {
    const char * v = std::getenv("NERO_LC_ABL_IDLE_GUARD");
    const bool b = v != nullptr && std::atoi(v) > 0;
    if (b) {
      RCLCPP_INFO(getLogger(), "[NERO_LC_ABL_IDLE_GUARD] 1: no path search in the idle avoidance_by_lane_change");
    }
    return b;
  }();
  if (!on || name() != "avoidance_by_lane_change" || getCurrentStatus() != ModuleStatus::IDLE) {
    return false;
  }
  if (module_type_->isAbortState()) {
    return false;
  }
  return !module_type_->isLaneChangeRequired() || !module_type_->specialRequiredCheck();
}

void LaneChangeInterface::postProcess()
{
  if (getCurrentStatus() == ModuleStatus::RUNNING) {
    // NERO_LC_STAND_OUT (abortsoa v12b): held stuck behind a standing car the approved path squeezes, a stand-start change around it
    if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get()); nlc != nullptr) {
      nlc->nero_stand_out(post_process_safety_status_.is_safe);
      // NERO_LC_RUN_CLEAR (abortsoa v12d): an approved path that passes a standing current-lane car too closely is bumped sideways
      nlc->nero_run_clear(post_process_safety_status_.is_safe);
    }
    const auto safety_status = module_type_->isApprovedPathSafe();
    post_process_safety_status_ =
      module_type_->evaluateApprovedPathWithUnsafeHysteresis(safety_status);
  }
  updateDebugMarker();
}

BehaviorModuleOutput LaneChangeInterface::plan()
{
  autoware_utils::ScopedTimeTrack st(__func__, *getTimeKeeper());
  resetPathCandidate();
  resetPathReference();

  // plan() should be called only when the module is in the RUNNING state, but
  // due to planner manager implementation, it can be called in the IDLE state.
  // TODO(Azu, Quda): consider a proper fix.
  if (getCurrentStatus() == ModuleStatus::IDLE) {
    // NERO_LC_LEAN_CARRY=<s>,1 (see scene.cpp): a re-created instance that carried the held lean outputs it from its first cycle
    if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get());
        nlc != nullptr && nlc->nero_lean_first_out()) {
      static double last_log = -1.0e9;
      const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (now - last_log > 0.5) {
        last_log = now;
        RCLCPP_INFO(getLogger(), "[NERO_LC_LEAN_CARRY] first (IDLE) cycle of the re-created %s: its waiting output with the carried lean",
          name().c_str());
      }
      return planWaitingApproval();
    }
    auto output = getPreviousModuleOutput();
    path_reference_ = std::make_shared<PathWithLaneId>(output.reference_path);
    return output;
  }

  auto output = module_type_->generateOutput();
  path_reference_ = std::make_shared<PathWithLaneId>(output.reference_path);
  if (const auto * nlc_used = dynamic_cast<const NormalLaneChange *>(module_type_.get())) {
    nlc_used->nero_lean_output_used();  // NERO_LC_LEAN_FRESH (unset: nothing)
  }

  stop_pose_ = module_type_->getStopPose();

  const auto & lane_change_debug = module_type_->getDebugData();
  for (const auto & [uuid, data] : lane_change_debug.collision_check_objects_after_approval) {
    const auto color = data.is_safe ? ColorName::GREEN : ColorName::RED;
    setObjectsOfInterestData(data.current_obj_pose, data.obj_shape, color);
  }

  updateSteeringFactorPtr(output);
  if (module_type_->isAbortState()) {
    const auto candidate = planCandidate();
    path_candidate_ = std::make_shared<PathWithLaneId>(candidate.path_candidate);
    updateRTCStatus(
      std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), true,
      State::ABORTING);
  } else {
    const auto path =
      assignToCandidate(module_type_->getLaneChangePath(), module_type_->getEgoPosition());
    const auto is_registered = std::any_of(
      rtc_interface_ptr_map_.begin(), rtc_interface_ptr_map_.end(),
      [&](const auto & rtc) { return rtc.second->isRegistered(uuid_map_.at(rtc.first)); });

    if (!is_registered) {
      updateRTCStatus(
        path.start_distance_to_path_change, path.finish_distance_to_path_change, true,
        State::WAITING_FOR_EXECUTION);
    } else {
      const auto force_activated = std::any_of(
        rtc_interface_ptr_map_.begin(), rtc_interface_ptr_map_.end(),
        [&](const auto & rtc) { return rtc.second->isForceActivated(uuid_map_.at(rtc.first)); });
      updateRTCStatus(
        path.start_distance_to_path_change, path.finish_distance_to_path_change, !force_activated,
        State::RUNNING);
    }
  }

  set_longitudinal_planning_factor(output.path);

  return output;
}

namespace
{
double nero_env(const char * name, const double fallback)
{
  const char * v = std::getenv(name);
  return v != nullptr ? std::atof(v) : fallback;
}

// NERO: with NERO_LC_WAIT_DECEL=<m/s^2>, while a lane change waits for a gap the speed toward the
// waiting (stop) point is capped at sqrt(crawl^2 + 2 decel max(0, s - roll)): ego eases off early and
// gradually, rolls the last NERO_LC_WAIT_ROLL m (default 0) at NERO_LC_WAIT_CRAWL (default 0.8 m/s)
// signalling and hugging the line — time for drivers behind to let it in while it is still moving —
// and stops only at the stop point itself if no gap has come by then.
void nero_cap_waiting_velocity(
  PathWithLaneId & path, const PoseWithDetailOpt & stop, const Direction direction, const bool two_or_more,
  const geometry_msgs::msg::Point & ego_position, const double ego_velocity, const bool multi_roll_ok)
{
  static const int saudi_dir = static_cast<int>(nero_env("NERO_LC_SAUDI_DIR", 0.0));  // see scene.cpp
  // NERO_LC_MULTI_ROLL=1 (streamjoin job 2026-10-27): with two or more changes due the rolling wait acts in every
  // direction (NERO_LC_SAUDI_DIR keeps it to the left changes, the U-turn merge). The right changes otherwise braked to a
  // stand at their waiting stop and started both changes from it: 0.5 m/s2 launches, a stand at every stream car (10-26e
  // #28 / #29: the operator rolled in behind the stream; Ahmed 10-27 on the c28 sim: "the stops are too long it should be
  // smoother and without stops"). Unset = the car.
  // (streamjoin2: only while the change waits for a gap in a passing stream, or continues such a change: multi_roll_ok;
  // sim c56c: the rolling wait slowed a robot whose change was unsafe for a car cutting in from the other side, the
  // approval came 0.3 m/s slower and the approved change later ran on past the car merging in behind it, 0.38 m)
  static const bool multi_roll = nero_env("NERO_LC_MULTI_ROLL", 0.0) > 0.0;
  if (
    !(two_or_more && multi_roll && multi_roll_ok) &&
    ((saudi_dir == 1 && direction != Direction::LEFT) || (saudi_dir == 2 && direction != Direction::RIGHT))) {
    return;
  }
  static const double decel = nero_env("NERO_LC_WAIT_DECEL", 0.0);
  static const double crawl_single = nero_env("NERO_LC_WAIT_CRAWL", 0.8);
  // NERO_LC_MULTI_WAIT_CRAWL=<m/s> (routelc job 2026-10-26): with two or more changes due the rolling wait rolls at this
  // speed instead of NERO_LC_WAIT_CRAWL (1.2 m/s on the car, tuned for the single change before the U-turn: there the
  // crawl and the hug show the drivers behind ego wants in). At 93795 (two changes, 10-26e #6 "too slow", #37) the
  // operator kept 8-11 km/h beside the target lane and took the gaps. Single changes keep their crawl. Unset = the car.
  static const double crawl_multi = nero_env("NERO_LC_MULTI_WAIT_CRAWL", -1.0);
  const double crawl = (two_or_more && crawl_multi > 0.0) ? std::max(crawl_single, crawl_multi) : crawl_single;
  static const double roll = nero_env("NERO_LC_WAIT_ROLL", 0.0);
  if (decel <= 0.0 || !stop || path.points.size() < 2) {
    return;
  }
  const size_t stop_idx =
    autoware::motion_utils::findNearestIndex(path.points, stop->pose.position);
  // NERO_LC_WAIT_COMFORT=<m/s^2> (routelc job 2026-10-26): the cap never asks more than this deceleration from ego's
  // current speed. The cap is a profile back from the waiting stop, so a module that appears with ego already inside it
  // at speed stepped the path's speed at ego down: the second of two changes, the cycle the first one succeeded (the
  // crawl falls from the two-change 2.5 m/s to 1.2 m/s with the stop 10 m ahead) -> 2.6 -> 1.2 m/s at ego, the smoother
  // braked at -2.6 (sim o37; the car the same: -2.61, = the field's 10-26e #6 -2.50 with no factor). Unset = the car.
  static const double comfort = nero_env("NERO_LC_WAIT_COMFORT", -1.0);
  std::vector<double> v_comfort(path.points.size(), 0.0);
  if (comfort > 0.0) {
    const size_t ego_idx = autoware::motion_utils::findNearestIndex(path.points, ego_position);
    const double v0 = std::max(0.0, ego_velocity);
    double s_ego = 0.0;
    for (size_t i = 0; i < path.points.size(); ++i) {
      if (i > ego_idx) s_ego += autoware_utils::calc_distance2d(path.points.at(i - 1), path.points.at(i));
      v_comfort.at(i) = i <= ego_idx ? v0 : std::sqrt(std::max(0.0, v0 * v0 - 2.0 * comfort * s_ego));
    }
  }
  double s = 0.0;
  for (size_t i = stop_idx; i > 0; --i) {
    s += autoware_utils::calc_distance2d(path.points.at(i), path.points.at(i - 1));
    const double v = std::max(std::sqrt(crawl * crawl + 2.0 * decel * std::max(0.0, s - roll)), v_comfort.at(i - 1));
    auto & pv = path.points.at(i - 1).point.longitudinal_velocity_mps;
    pv = std::min(pv, static_cast<float>(v));
  }
}
// NERO_LC_YIELD_FRONT: see NormalLaneChange::nero_yield_cap() (scene.cpp), applied in planWaitingApproval below.
}  // namespace

BehaviorModuleOutput LaneChangeInterface::planWaitingApproval()
{
  BehaviorModuleOutput out = module_type_->getTerminalLaneChangePath();

  module_type_->insert_stop_point(module_type_->get_current_lanes(), out.path, true);
  const auto * nlc_wait = dynamic_cast<const NormalLaneChange *>(module_type_.get());
  if (nlc_wait != nullptr) nlc_wait->nero_lean_output_used();  // NERO_LC_LEAN_FRESH (unset: nothing)
  // NERO_LC_GAP_AHEAD_KEEP=1 (mainlane-7, Fable research/gapahead/DESIGN.md item 5 "keep rolling"): while a gap behind a passing car is
  // being planned (NormalLaneChange::nero_gap_picked), the waiting cap does not slow the robot toward its waiting stop: a slower robot
  // needs a longer gap from the next car (S_crit grows with dv) and launches late (K1103 y v3: 4.2 -> 2.9 m/s while B passed, the gap
  // behind B then refused for C). The waiting stop itself stays (its comfort stop). Unset = the car.
  static const bool nero_ga_keep = [] {
    const char * e = std::getenv("NERO_LC_GAP_AHEAD_KEEP");
    return e != nullptr && std::atoi(e) > 0;
  }();
  // NERO_LC_PERSIST: rolling on through the last start at >= the floor instead of NERO_LC_WAIT_*'s crawl to a stop there
  double np_last = 0.0, np_floor = 0.0, np_b = 0.0;
  const bool nero_persist_roll = nlc_wait != nullptr && nlc_wait->nero_persist_speed(np_last, np_floor, np_b);
  if (nero_persist_roll && out.path.points.size() >= 2) {
    const double v0 = std::max(0.0, module_type_->getEgoVelocity());
    const size_t ego_idx =
      autoware::motion_utils::findNearestIndex(out.path.points, module_type_->getEgoPose().position);
    double s_acc = 0.0;
    for (size_t i = ego_idx; i < out.path.points.size(); ++i) {
      if (i > ego_idx) s_acc += autoware_utils::calc_distance2d(out.path.points.at(i - 1), out.path.points.at(i));
      const double plan = std::sqrt(np_floor * np_floor + 2.0 * np_b * std::max(0.0, np_last - s_acc));
      const double lim = std::max(plan, std::sqrt(std::max(0.0, v0 * v0 - 2.0 * 1.0 * s_acc)));
      auto & pv = out.path.points.at(i).point.longitudinal_velocity_mps;
      pv = std::min(pv, static_cast<float>(lim));
    }
  }
  if (!nero_persist_roll && !(nero_ga_keep && nlc_wait != nullptr && nlc_wait->nero_gap_picked()))
  nero_cap_waiting_velocity(
    out.path, module_type_->getStopPose(), module_type_->getDirection(),
    // NERO_LC_MULTI_ROLL: also the change that continues a double change made from the waiting place (the second of two
    // right changes: it otherwise braked toward its own waiting stop while waiting for a target-lane follower, sim c28
    // 9.8 -> 5.2 km/h)
    nlc_wait != nullptr && (nlc_wait->nero_two_or_more_due() ||
                            (nero_env("NERO_LC_MULTI_ROLL", 0.0) > 0.0 && nlc_wait->nero_continues_change())),
    module_type_->getEgoPose().position,
    module_type_->getEgoVelocity(),
    nlc_wait != nullptr && (nlc_wait->nero_gap_wait() || nlc_wait->nero_continues_change()));
  // NERO_LC_MULTI_ROLL (streamjoin): time the arrival at the waiting stop behind the passing target-lane cars (see
  // NormalLaneChange::nero_roll_arrival_cap): the path from ego to the stop is capped at that average speed, never below
  // 1.0 m/s (then the robot crawls up and waits), never above the crawl / the path, ramped down at 0.8 m/s2
  static const bool nero_multi_roll = nero_env("NERO_LC_MULTI_ROLL", 0.0) > 0.0;
  if (!nero_persist_roll && nlc_wait != nullptr && nero_multi_roll && module_type_->getStopPose() && out.path.points.size() >= 2) {
    const auto & ego_pos = module_type_->getEgoPosition();
    const double d_stop = autoware::motion_utils::calcSignedArcLength(
      out.path.points, ego_pos, module_type_->getStopPose()->pose.position);
    const double arr = nlc_wait->nero_roll_arrival_cap(d_stop);
    if (arr >= 0.0) {
      const double cap = std::max(1.0, arr);
      constexpr double a_ease = 0.8;
      const double v0 = std::max(0.0, module_type_->getEgoVelocity());
      const size_t ego_idx = autoware::motion_utils::findNearestIndex(out.path.points, ego_pos);
      double s_acc = 0.0;
      for (size_t i = ego_idx; i < out.path.points.size(); ++i) {
        if (i > ego_idx) s_acc += autoware_utils::calc_distance2d(out.path.points.at(i - 1), out.path.points.at(i));
        const double lim = std::max(cap, std::sqrt(std::max(0.0, v0 * v0 - 2.0 * a_ease * s_acc)));
        auto & pv = out.path.points.at(i).point.longitudinal_velocity_mps;
        pv = std::min(pv, static_cast<float>(lim));
      }
      static double last_log = 0.0;
      const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (std::getenv("NERO_LC_DEBUG") != nullptr && now - last_log > 0.5) {
        last_log = now;
        RCLCPP_INFO(getLogger(), "[NERO_LC_ROLL] stop %.1f m ahead: arrive at %.2f m/s (cap %.2f)", d_stop, arr, cap);
      }
    }
  }
  if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get())) {
    const double cap = nlc->nero_yield_cap();
    if (cap >= 0.0 && out.path.points.size() >= 2) {
      // ramp down from ego's speed at a comfortable 0.8 m/s^2 along the path (a step cap tripped the control /
      // planning validators: "over-speeding against the target", "deceleration is too large" -> MRM)
      constexpr double a_ease = 0.8;
      const double v0 = std::max(0.0, module_type_->getEgoVelocity());
      const size_t ego_idx = autoware::motion_utils::findNearestIndex(
        out.path.points, module_type_->getEgoPose().position);
      double s_acc = 0.0;
      for (size_t i = ego_idx; i < out.path.points.size(); ++i) {
        if (i > ego_idx) s_acc += autoware_utils::calc_distance2d(out.path.points.at(i - 1), out.path.points.at(i));
        const double lim = std::max(cap, std::sqrt(std::max(0.0, v0 * v0 - 2.0 * a_ease * s_acc)));
        auto & pv = out.path.points.at(i).point.longitudinal_velocity_mps;
        pv = std::min(pv, static_cast<float>(lim));
      }
      static double last = 0.0;
      const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (now - last > 1.0) {
        last = now;
        RCLCPP_INFO(getLogger(), "[NERO_LC] easing off for a car in the target lane: cap %.1f m/s", cap);
      }
    }
  }
  // NERO_LC_SLOW_CHANGE (lcturn C1, src/nero_c1.cpp): slow toward the change behind the standing vehicles of the target lane:
  // v_w from d_slow ahead on, before it sqrt(v_w^2 + 2 b (d_slow - s)); never more than b_max from ego's speed. Not while a gap
  // behind a passing car is being planned (NERO_LC_GAP_AHEAD_KEEP). Unset = the car.
  if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get());
      nlc != nullptr && out.path.points.size() >= 2) {
    double v_w = 0.0, d_slow = 0.0, b = 0.0, b_max = 1.0;
    if (nlc->nero_c1_slow_cap(v_w, d_slow, b, b_max) && !nlc->nero_gap_picked()) {
      const double v0 = std::max(0.0, module_type_->getEgoVelocity());
      const size_t ego_idx = autoware::motion_utils::findNearestIndex(
        out.path.points, module_type_->getEgoPose().position);
      double s_acc = 0.0;
      for (size_t i = ego_idx; i < out.path.points.size(); ++i) {
        if (i > ego_idx) s_acc += autoware_utils::calc_distance2d(out.path.points.at(i - 1), out.path.points.at(i));
        const double plan = s_acc >= d_slow ? v_w : std::sqrt(v_w * v_w + 2.0 * b * (d_slow - s_acc));
        const double lim = std::max(plan, std::sqrt(std::max(0.0, v0 * v0 - 2.0 * b_max * s_acc)));
        auto & pv = out.path.points.at(i).point.longitudinal_velocity_mps;
        pv = std::min(pv, static_cast<float>(lim));
      }
    }
  }
  // NERO_LC_QUEUE_PACE (mainlc-16, scene.cpp NeroQueuePaceCfg): beside a slow moving target-lane queue the waiting change rides at the
  // queue's speed in a slot that fits / lets the cars of one that does not pass (a speed cap only, min with the caps above). Unset = the car.
  if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get()); nlc != nullptr) {
    nlc->nero_queue_pace_output(out.path);
  }
  out.turn_signal_info = module_type_->get_current_turn_signal_info();
  // NERO_LC_BUSY_CLEAR (lclate 2026-11-30): no lamp while a change asked early by the busy extension waits for static avoidance's shift ahead
  if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get()); nlc != nullptr && nlc->nero_busy_lamp_off()) {
    out.turn_signal_info = getPreviousModuleOutput().turn_signal_info;
  }

  const auto & lane_change_debug = module_type_->getDebugData();
  for (const auto & [uuid, data] : lane_change_debug.collision_check_objects) {
    const auto color = data.is_safe ? ColorName::GREEN : ColorName::RED;
    setObjectsOfInterestData(data.current_obj_pose, data.obj_shape, color);
  }

  path_reference_ = std::make_shared<PathWithLaneId>(out.reference_path);
  stop_pose_ = module_type_->getStopPose();

  if (!module_type_->isValidPath()) {
    path_candidate_ = std::make_shared<PathWithLaneId>();
    // NERO_LC_FIX_10819=1: port of upstream #10819: with no valid path the RTC status is set to "waiting, unsafe"
    // and the module's state is reset (incl. the blinker time). Before it, the status of the last valid path stayed
    // un-updated; its entry dropped out after a few seconds and every new module instance then went RUNNING and was
    // cancelled for "InvalidPath" at once, its stop behind ego (sim 1026-214449: the robot standing at the 93643
    // waiting stop drove off straight on toward the lane end, the field's 10-26 #37). Unset = the car.
    static const bool fix_10819 = [] {
      const char * v = std::getenv("NERO_LC_FIX_10819");
      return v != nullptr && std::atoi(v) > 0;
    }();
    if (fix_10819) {
      updateRTCStatus(
        std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), false,
        State::WAITING_FOR_EXECUTION);
      module_type_->resetParameters();
      if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get())) {
        nlc->nero_reset_signal_time();
      }
    }
    return out;
  }

  const auto candidate = planCandidate();
  path_candidate_ = std::make_shared<PathWithLaneId>(candidate.path_candidate);

  updateRTCStatus(
    candidate.start_distance_to_path_change, candidate.finish_distance_to_path_change,
    isExecutionReady(), State::WAITING_FOR_EXECUTION);
  is_abort_path_approved_ = false;

  set_longitudinal_planning_factor(out.path);

  return out;
}

CandidateOutput LaneChangeInterface::planCandidate() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *getTimeKeeper());
  const auto selected_path = module_type_->getLaneChangePath();

  if (selected_path.path.points.empty()) {
    return {};
  }

  CandidateOutput output = assignToCandidate(selected_path, module_type_->getEgoPosition());

  updateSteeringFactorPtr(output, selected_path);
  return output;
}

void LaneChangeInterface::updateModuleParams(const std::any & parameters)
{
  parameters_ = std::any_cast<std::shared_ptr<LaneChangeParameters>>(parameters);
}

void LaneChangeInterface::setData(const std::shared_ptr<const PlannerData> & data)
{
  planner_data_ = data;
  module_type_->setData(data);
}

bool LaneChangeInterface::canTransitSuccessState()
{
  auto log_debug_throttled = [&](std::string_view message) -> void {
    RCLCPP_DEBUG(getLogger(), "%s", message.data());
  };
  updateDebugMarker();

  if (module_type_->specialExpiredCheck() && isWaitingApproval()) {
    log_debug_throttled("Run specialExpiredCheck.");
    if (std::getenv("NERO_LC_DEBUG") != nullptr) {
      RCLCPP_INFO(getLogger(), "[NERO_LC_EXIT] %s success: special expired check while waiting", name().c_str());
    }
    return true;
  }

  // KRUTURN ku4 (run 1209-222837 30.34 s): a waiting lamp-first request has not finished a lane change. Stock's test reads the
  // chosen path's end, and a waiting change with no valid path (in the junction after the U-turn) has none: with the robot shifted
  // 1.4 m toward the target lane by static avoidance it read "finished" (RTC: "cannot transit from WAITING_FOR_EXECUTION to
  // SUCCEEDED"), the wait was reset and a second lamp-first request followed 3 s later (a blinking lamp). Unset: false, stock.
  const auto * nlc_kru_wait = dynamic_cast<const NormalLaneChange *>(module_type_.get());
  // NERO_LC_REG_HOLD: the same for any waiting change kept through a junction (no valid path there either)
  const bool nero_kru_wait =
    isWaitingApproval() && nlc_kru_wait != nullptr &&
    (nlc_kru_wait->nero_kru_waiting() || (nlc_kru_wait->nero_reg_hold() && nlc_kru_wait->is_near_regulatory_element()));

  // NERO_LC_ABORT_HOLDS=1 (dgx/lcmarks-3 2026-12-21, mac/app-2c's "ABORT_CLOSER -> success race"): an abort under way ends only by its
  // own finish (hasFinishedAbort -> canTransitFailureState "Aborted"), never by the change's "finished" test. Stock reads
  // hasFinishedLaneChange() here every cycle, also while aborting: an abort started near the end of the change (ABORT_CLOSER from
  // 3.06 m, its return swinging out to 3.16 m first) passes that test 0.5 s later, the module exits SUCCEEDED (RTC: "cannot transit
  // from ABORTING to SUCCEEDED"), and the robot stays in the target lane with the closer it turned back for coming on (DGX sim
  // stress3b1 farpassin_q on lcmarks2_I-GKD: success 29.36 s after the abort at 28.85, the car hit at 31.2; farpass_q2: success
  // 29.67 after 29.27, the car passed at 0.20 m). Unset = stock.
  static const bool nero_abort_holds = [this] {
    const char * e = std::getenv("NERO_LC_ABORT_HOLDS");
    const bool on = e != nullptr && std::atoi(e) > 0;
    if (on) {
      RCLCPP_INFO(
        getLogger(),
        "[NERO_LC_ABORT_HOLDS] on: an abort under way ends only when the robot has finished its return (the change's 'finished' test "
        "is not read while aborting)");
    }
    return on;
  }();
  if (nero_abort_holds && !nero_kru_wait && module_type_->isAbortState()) {
    static std::chrono::steady_clock::time_point last_log{};
    const auto now = std::chrono::steady_clock::now();
    if (now - last_log > std::chrono::seconds(1) && module_type_->hasFinishedLaneChange()) {
      last_log = now;
      RCLCPP_INFO(
        getLogger(), "[NERO_LC_ABORT_HOLDS] %s: the change reads finished while its abort is under way: the abort goes on (stock: SUCCEEDED here)",
        name().c_str());
    }
    return false;
  }

  if (!nero_kru_wait && module_type_->hasFinishedLaneChange()) {
    if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get())) {
      nlc->nero_note_finished();  // streamjoin: NERO_LC_SIGNALLED_PREPARE (the next change in this direction continues it)
    }
    module_type_->resetParameters();
    log_debug_throttled("Lane change process has completed.");
    if (std::getenv("NERO_LC_DEBUG") != nullptr) {
      RCLCPP_INFO(
        getLogger(), "[NERO_LC_EXIT] %s success: lane change finished (waiting %d)", name().c_str(), isWaitingApproval() ? 1 : 0);
    }
    return true;
  }

  log_debug_throttled("Lane changing process is ongoing");
  return false;
}

bool LaneChangeInterface::canTransitFailureState()
{
  const auto force_activated = std::any_of(
    rtc_interface_ptr_map_.begin(), rtc_interface_ptr_map_.end(),
    [&](const auto & rtc) { return rtc.second->isForceActivated(uuid_map_.at(rtc.first)); });

  if (force_activated) {
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 5000, "unsafe but force executed");
    return false;
  }

  const auto [state, reason] = check_transit_failure();

  // NERO_LC_DEBUG (log only, LCABORT-1208): which gate answered for an approved change whose unsafe verdict passed the hysteresis
  if (
    std::getenv("NERO_LC_DEBUG") != nullptr && getCurrentStatus() == ModuleStatus::RUNNING && !isWaitingApproval() &&
    !post_process_safety_status_.is_safe) {
    static double nero_fail_last = -1.0e9;
    const double nero_fail_now =
      std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (nero_fail_now - nero_fail_last > 0.3) {
      nero_fail_last = nero_fail_now;
      RCLCPP_INFO(
        getLogger(),
        "[NERO_LC_FAIL] %s unsafe (trailing %d): gate state %d reason %s | abort state %d prepare %d can return (stock, 1 s on) %d "
        "near terminal %d",
        name().c_str(), post_process_safety_status_.is_trailing_object ? 1 : 0, static_cast<int>(state),
        std::string(reason).c_str(), module_type_->isAbortState() ? 1 : 0, module_type_->isEgoOnPreparePhase() ? 1 : 0,
        module_type_->isAbleToReturnCurrentLane() ? 1 : 0, module_type_->is_near_terminal() ? 1 : 0);
    }
  }

  interface_debug_.failing_reason = reason;
  interface_debug_.lc_state = state;

  updateDebugMarker();

  if (state == LaneChangeStates::Cancel) {
    if (std::getenv("NERO_LC_DEBUG") != nullptr) {
      RCLCPP_INFO(
        getLogger(), "[NERO_LC_EXIT] %s cancel: %s (waiting %d)", name().c_str(), std::string(reason).c_str(),
        isWaitingApproval() ? 1 : 0);
    }
    updateRTCStatus(
      std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), true,
      State::FAILED);
    module_type_->toCancelState();
    return true;
  }

  if (state == LaneChangeStates::Abort) {
    module_type_->toAbortState();
    return false;
  }

  // Note: Ideally, if it is unsafe, but for some reason, we can't abort or cancel, then we should
  // stop. Note: This feature is not working properly for now.
  const auto [is_safe, unsafe_trailing_obj] = post_process_safety_status_;
  if (!is_safe && module_type_->isRequiredStop(unsafe_trailing_obj)) {
    module_type_->toStopState();
    return false;
  }

  module_type_->toNormalState();
  return false;
}

std::pair<LaneChangeStates, std::string_view> LaneChangeInterface::check_transit_failure()
{
  // NERO_LC_ABORT_ROOM: the current-lane objects' positions every cycle (gate A's standing test needs >= 1 s of them)
  if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get()); nlc != nullptr) {
    nlc->nero_abort_room_refuse(false);
  }
  // NERO_LC_REG_HOLD: also an approved change and one being taken back (the waiting one that follows stands near a junction too)
  if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get()); nlc != nullptr) {
    nlc->nero_reg_hold_note(isWaitingApproval());
  }

  if (module_type_->isAbortState()) {
    if (module_type_->hasFinishedAbort()) {
      return {LaneChangeStates::Cancel, "Aborted"};
    }
    // NERO_LC_ABORT_ROOM (gate B): an abort that cannot finish (stalled, footprint inside the current lanes) is cancelled
    if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get()); nlc != nullptr && nlc->nero_abort_stalled()) {
      return {LaneChangeStates::Cancel, "NeroAbortStalled"};
    }
    // NERO_LC_ABORT_RESUME (mainpass, 12-14 #15): the change is approvable again while the robot is still in its lane -> a new change
    if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get()); nlc != nullptr && nlc->nero_abort_resume()) {
      return {LaneChangeStates::Cancel, "NeroAbortResume"};
    }
    return {LaneChangeStates::Abort, "Aborting"};
  }

  // NERO_LC_FIX_11599=1: port of upstream #11599: cancel ("EgoOutOfLanes") when ego's closest route lanelet is in
  // neither the current nor the target lanes (re-engaged mid-change after a takeover, or lanes rebuilt elsewhere: the
  // path was distorted toward lanes ego is not in). Waiting or approved alike. Unset = the car.
  static const bool fix_11599 = [] {
    const char * v = std::getenv("NERO_LC_FIX_11599");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (fix_11599 && !module_type_->is_ego_in_current_or_target_lanes()) {
    return {LaneChangeStates::Cancel, "EgoOutOfLanes"};
  }

  // NERO_LC_FIX_12280=1: port of upstream #12280: cancel ("MissedLaneChangePath") when ego is laterally farther from
  // the lane change path than a speed-dependent threshold, or has passed its shift end by more than
  // threshold_longitudinal with no part of its footprint in the target lanes; the module is then re-planned. Off
  // (returns false at once) unless the switch set enable_path_miss_detection (LaneChangeModuleManager). Unset = the car.
  if (module_type_->hasMissedLaneChangePath()) {
    return {LaneChangeStates::Cancel, "MissedLaneChangePath"};
  }

  if (isWaitingApproval()) {
    if (module_type_->is_near_regulatory_element()) {
      // KRUTURN-1209 (NERO_LC_KR_UTURN): a lamp-first keep-right request after a U-turn waits through the junction with its lamp on
      // (the crossing is held there: NormalLaneChange::nero_kr_hold_approval; stock ends every candidate before the junction)
      // ku4: also while a keep-right change under the junction test still has its lean out (nero_kr_cancel_ready below gives it
      // back by its ramp first and cancels then: no drop of a held lean at once). Unset: false, the stock cancel.
      const auto * nlc_kru = dynamic_cast<const NormalLaneChange *>(module_type_.get());
      // NERO_LC_REG_HOLD: every waiting route change stands through the junction with its lamp and lean
      if (nlc_kru == nullptr || !(nlc_kru->nero_kr_reg_cancel_waits() || nlc_kru->nero_reg_hold())) {
        return {LaneChangeStates::Cancel, "CloseToRegElement"};
      }
    }
    // NERO_LC_GIVEUP: the held route change near the lane end is given up (ego carries on, the route is planned again)
    if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get()); nlc != nullptr && nlc->nero_lc_giveup()) {
      return {LaneChangeStates::Cancel, "NeroGiveUp"};
    }
    // NERO_LC_COMMIT_ROUTE recheck (lcearly 2026-11-24): a waiting change is never asked isExecutionRequested again (the
    // manager keeps an existing candidate): one the commit zone holds now (it slipped through, or the route changed) ends here
    if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get());
        nlc != nullptr && nlc->nero_commit_zone_recheck()) {
      return {LaneChangeStates::Cancel, "NeroCommitZone"};
    }
    // keepright-3: the waiting keep-right change whose rear view gate stopped passing ends once its drift is back at the centre
    if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get()); nlc != nullptr && nlc->nero_kr_cancel_ready()) {
      return {LaneChangeStates::Cancel, "NeroKeepRightView"};
    }
    return {LaneChangeStates::Normal, "WaitingForApproval"};
  }

  if (!module_type_->isValidPath()) {
    return {LaneChangeStates::Cancel, "InvalidPath"};
  }

  const auto is_preparing = module_type_->isEgoOnPreparePhase();
  const auto can_return_to_current = module_type_->isAbleToReturnCurrentLane();

  // regardless of safe and unsafe, we want to cancel lane change.
  if (is_preparing) {
    const auto force_deactivated = std::any_of(
      rtc_interface_ptr_map_.begin(), rtc_interface_ptr_map_.end(),
      [&](const auto & rtc) { return rtc.second->isForceDeactivated(uuid_map_.at(rtc.first)); });

    if (force_deactivated && can_return_to_current) {
      return {LaneChangeStates::Cancel, "ForceDeactivation"};
    }
  }

  // NERO_LC_QUEUE: while the queue hold is latched the robot stands on its path (in its lane or astride): no cancel (the prepare-
  // phase cancel made the approve / cancel loop), no abort; isRequiredStop stops it
  if (NormalLaneChange::nero_queue_on()) {
    if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get());
        nlc != nullptr && nlc->nero_queue_hold_latched()) {
      return {LaneChangeStates::Warning, "NeroQueueHold"};
    }
  }

  if (post_process_safety_status_.is_safe) {
    return {LaneChangeStates::Normal, "SafeToLaneChange"};
  }

  if (!module_type_->isCancelEnabled()) {
    return {LaneChangeStates::Warning, "CancelDisabled"};
  }

  // We also check if the ego can return to the current lane, as prepare segment might be out of the
  // lane, for example, during an evasive maneuver around a static object.
  if (is_preparing && can_return_to_current) {
    // NERO_LC_CANCEL_CLEAR (abortsoa v12c): no cancel onto the previous module's squeeze of a standing car (held, STAND_OUT after)
    if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get());
        nlc != nullptr && nlc->nero_cancel_squeeze_refuse()) {
      return {LaneChangeStates::Warning, "NeroCancelClear"};
    }
    if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get()); nlc != nullptr) {
      nlc->nero_lean_stay();  // NERO_LC_LEAN_STAY: the cancelled change's lean is carried on
    }
    return {LaneChangeStates::Cancel, "SafeToCancel"};
  }

  // NERO_LC_ABORT_CLOSER (mainlc-10): a closer's return is not held back by the change's terminal; it checks its own room (the current
  // lanes' end, calcAbortPath) and stops there (sim y12_flow 1208-181937: "TooNearTerminal" every cycle, the change went on, 6-cycle graze)
  // NERO_LC_TURN_ANGLED (lcmissed): an angled change before its turn is not taken back once the body moves into the lane
  if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get());
      nlc != nullptr && nlc->nero_turn_angled_committed()) {
    return {LaneChangeStates::Warning, "NeroTurnAngledCommitted"};
  }

  if (module_type_->is_near_terminal()) {
    const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get());
    if (nlc == nullptr || !nlc->nero_closer_past_terminal()) {
      return {LaneChangeStates::Warning, "TooNearTerminal"};
    }
  }

  if (!module_type_->isAbortEnabled()) {
    return {LaneChangeStates::Warning, "AbortDisabled"};
  }

  // To prevent the lane module from having to check rear objects in the current lane, we limit the
  // abort maneuver to cases where the ego vehicle is still in the current lane.
  if (!can_return_to_current) {
    // NERO_LC_ABORT_SMOOTH: the smooth return turns back at once (no 1 s ride on the change path): possible while its overshoot
    // keeps the footprint inside the current lanes
    // NERO_LC_ABORT_CLOSER: or, for a closer, the firm return clears it from its arrival on (body over the line allowed)
    const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get());
    if (nlc == nullptr || !(nlc->nero_smooth_return_possible() || nlc->nero_closer_return_possible(true))) {
      return {LaneChangeStates::Warning, "TooLateToAbort"};
    }
  }

  // NERO_LC_ABORT_ROOM (gate A): no abort into a current lane blocked within the abort's return length while the hold can stop
  // the robot on its approved path inside the current lanes (the hold stops it there; see NormalLaneChange::nero_abort_room_refuse)
  if (auto * nlc = dynamic_cast<NormalLaneChange *>(module_type_.get());
      nlc != nullptr && nlc->nero_abort_room_refuse()) {
    return {LaneChangeStates::Warning, "NeroAbortRoom"};
  }

  // NERO_LC_LEAN_STAY: the robot has not left its lean yet, so there is nothing to return from: it waits on at once
  if (const auto * nlc = dynamic_cast<const NormalLaneChange *>(module_type_.get()); nlc != nullptr && nlc->nero_lean_stay()) {
    return {LaneChangeStates::Cancel, "NeroLeanStay"};
  }

  const auto found_abort_path = module_type_->calcAbortPath();
  if (!found_abort_path) {
    return {LaneChangeStates::Warning, "AbortPathNotFound"};
  }

  return {LaneChangeStates::Abort, "SafeToAbort"};
}

void LaneChangeInterface::updateDebugMarker() const
{
  debug_marker_.markers.clear();
  if (!parameters_->publish_debug_marker) {
    return;
  }
  using marker_utils::lane_change_markers::createDebugMarkerArray;
  debug_marker_ = createDebugMarkerArray(
    interface_debug_, module_type_->getDebugData(), module_type_->getEgoPose());
}

MarkerArray LaneChangeInterface::getModuleVirtualWall()
{
  using marker_utils::lane_change_markers::createLaneChangingVirtualWallMarker;
  MarkerArray marker;

  if (!parameters_->publish_debug_marker) {
    return marker;
  }

  if (isWaitingApproval() || getCurrentStatus() != ModuleStatus::RUNNING) {
    return marker;
  }
  const auto & start_pose = module_type_->getLaneChangePath().info.lane_changing_start;
  const auto start_marker =
    createLaneChangingVirtualWallMarker(start_pose, name(), clock_->now(), "lane_change_start");

  const auto & end_pose = module_type_->getLaneChangePath().info.lane_changing_end;
  const auto end_marker =
    createLaneChangingVirtualWallMarker(end_pose, name(), clock_->now(), "lane_change_end");
  marker.markers.reserve(start_marker.markers.size() + end_marker.markers.size());
  append_marker_array(start_marker, &marker);
  append_marker_array(end_marker, &marker);
  return marker;
}

void LaneChangeInterface::updateSteeringFactorPtr(const BehaviorModuleOutput & output)
{
  autoware_utils::ScopedTimeTrack st(__func__, *getTimeKeeper());

  const auto current_position = module_type_->getEgoPosition();
  const auto status = module_type_->getLaneChangeStatus();
  const auto start_distance = autoware::motion_utils::calcSignedArcLength(
    output.path.points, current_position, status.lane_change_path.info.shift_line.start.position);
  const auto finish_distance = autoware::motion_utils::calcSignedArcLength(
    output.path.points, current_position, status.lane_change_path.info.shift_line.end.position);

  const auto planning_factor_direction = std::invoke([&]() {
    if (module_type_->getDirection() == Direction::LEFT) {
      return PlanningFactor::SHIFT_LEFT;
    }
    if (module_type_->getDirection() == Direction::RIGHT) {
      return PlanningFactor::SHIFT_RIGHT;
    }
    return PlanningFactor::UNKNOWN;
  });

  const auto & lane_change_debug = module_type_->getDebugData();
  // NERO_LC_FACTOR_AFTER=1 (lcmarks 2026-12-21, ADD1 "15 unexplained cancels"; bug B8 of causes/TABLE.md): an approved change's
  // safety check stores its objects in collision_check_objects_after_approval and clears collision_check_objects, so the planning
  // factor of an approved change never named the car that made it unsafe (the recorded factor said "unsafe []" at every cancel of
  // 12-20; the object showed only in the waiting cycles after). With the switch the factor of an approved change carries the
  // after-approval objects while collision_check_objects is empty. Output only: no decision reads the factor. Unset = the car.
  static const bool nero_factor_after = [] {
    const char * v = std::getenv("NERO_LC_FACTOR_AFTER");
    const bool on = v != nullptr && std::atoi(v) > 0;
    if (on) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_FACTOR_AFTER] on: an approved change's planning factor names the objects of its after-approval safety check");
    }
    return on;
  }();
  const auto & factor_objects =
    (nero_factor_after && lane_change_debug.collision_check_objects.empty())
      ? lane_change_debug.collision_check_objects_after_approval
      : lane_change_debug.collision_check_objects;
  planning_factor_interface_->add(
    start_distance, finish_distance, status.lane_change_path.info.shift_line.start,
    status.lane_change_path.info.shift_line.end, planning_factor_direction,
    utils::path_safety_checker::to_safety_factor_array(factor_objects));
}

void LaneChangeInterface::updateSteeringFactorPtr(
  const CandidateOutput & output, const LaneChangePath & selected_path) const
{
  const uint16_t planning_factor_direction = std::invoke([&output]() {
    if (output.lateral_shift > 0.0) {
      return PlanningFactor::SHIFT_LEFT;
    }
    return PlanningFactor::SHIFT_RIGHT;
  });

  const auto & lane_change_debug = module_type_->getDebugData();
  planning_factor_interface_->add(
    output.start_distance_to_path_change, output.finish_distance_to_path_change,
    selected_path.info.shift_line.start, selected_path.info.shift_line.end,
    planning_factor_direction,
    utils::path_safety_checker::to_safety_factor_array(lane_change_debug.collision_check_objects));
}
}  // namespace autoware::behavior_path_planner
