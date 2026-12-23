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
#include "autoware/behavior_path_lane_change_module/utils/markers.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/interface/scene_module_interface.hpp"
#include "autoware/behavior_path_planner_common/interface/scene_module_visitor.hpp"
#include "autoware/behavior_path_planner_common/marker_utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/marker_helper.hpp>
#include <autoware_utils/system/time_keeper.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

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
  if (auto * lane_change = normal_lane_change()) lane_change->set_attempt(attempt());
}

void LaneChangeInterface::processOnExit()
{
  // without a transition of its own the planner manager dropped it: a new route, another module
  if (
    has_decided_ && getCurrentStatus() != ModuleStatus::SUCCESS &&
    getCurrentStatus() != ModuleStatus::FAILURE) {
    module_type_->decision_trace().begin();
    module_type_->decision_trace().event("exit", "dropped by the planner manager");
    if (auto * lane_change = normal_lane_change()) lane_change->note_drop();
    publish_decision_trace("Dropped");
  }
  has_decided_ = false;
  if (const auto * lane_change = normal_lane_change()) lane_change->leave_plan();
  module_type_->resetParameters();
  debug_marker_.markers.clear();
  resetPathCandidate();
}

NormalLaneChange * LaneChangeInterface::normal_lane_change() const
{
  return dynamic_cast<NormalLaneChange *>(module_type_.get());
}

std::string LaneChangeInterface::attempt() const
{
  return uuid_map_.empty() ? "" : lane_change::trace::short_id(uuid_map_.begin()->second.uuid);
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
  // The manager's word to a change that waits behind an avoidance with a shift in hand.
  if (isWaitingApproval() && isOutputPathLocked()) {
    module_type_->decision_trace().event("hold", "the avoidance before it holds a shift");
    return false;
  }
  return module_type_->isSafe() && !module_type_->isAbortState();
}

void LaneChangeInterface::begin_decision_trace()
{
  auto & trace = module_type_->decision_trace();
  // An idle instance (no change wanted) records nothing. The others always do: the log lines and
  // the health output take their reasons from the record, also when nobody wants it published.
  trace.enable(getCurrentStatus() != ModuleStatus::IDLE);
  trace.begin();
}

void LaneChangeInterface::publish_decision_trace(const std::string_view transition)
{
  auto & trace = module_type_->decision_trace();
  if (!trace.on()) return;
  const auto start = std::chrono::steady_clock::now();
  module_type_->complete_decision_trace(isWaitingApproval());
  has_decided_ = true;
  if (!parameters_->enable_decision_trace || !parameters_->decision_trace_publisher) {
    trace.end();
    return;
  }
  auto & cycle = trace.cycle();
  const auto stamp = clock_->now();
  cycle.stamp = stamp.seconds();
  cycle.module = name();
  cycle.attempt = attempt();
  cycle.state =
    module_type_->isAbortState() ? "aborting" : (isWaitingApproval() ? "waiting" : "approved");
  cycle.gate = transition;
  cycle.last_cost_ms = decision_trace_cost_ms_;
  autoware_internal_debug_msgs::msg::StringStamped msg;
  msg.stamp = stamp;
  msg.data = lane_change::trace::to_json(cycle);
  parameters_->decision_trace_publisher->publish(msg);
  trace.end();
  decision_trace_cost_ms_ =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

void LaneChangeInterface::updateData()
{
  autoware_utils::ScopedTimeTrack st(__func__, *getTimeKeeper());
  begin_decision_trace();
  module_type_->setPreviousModuleOutput(getPreviousModuleOutput());
  module_type_->update_lanes(getCurrentStatus() == ModuleStatus::RUNNING);
  module_type_->update_filtered_objects();
  module_type_->update_transient_data(getCurrentStatus() == ModuleStatus::RUNNING);
  module_type_->observe_cars();
  module_type_->updateSpecialData();

  const auto * lane_change = normal_lane_change();
  if (isWaitingApproval() && lane_change != nullptr && lane_change->phase().is_ending()) {
    module_type_->resetParameters();  // no path, so it cannot be approved any more
  } else if (isWaitingApproval() && !is_idle_for_good()) {
    module_type_->updateLaneChangeStatus();
  }

  module_type_->resetStopPose();
  updateDebugMarker();
}

/// No change is wanted here, so no path is searched for one: it would not be asked for anyway.
bool LaneChangeInterface::is_idle_for_good() const
{
  if (getCurrentStatus() != ModuleStatus::IDLE) return false;
  const bool has_own_check =
    module_type_->getModuleType() == LaneChangeModuleType::AVOIDANCE_BY_LANE_CHANGE;
  return !module_type_->isLaneChangeRequired() ||
         (has_own_check && !module_type_->specialRequiredCheck());
}

void LaneChangeInterface::postProcess()
{
  auto * lane_change = normal_lane_change();
  if (
    lane_change != nullptr && getCurrentStatus() == ModuleStatus::RUNNING && !isWaitingApproval()) {
    lane_change->update_running_phase();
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
    const auto * lane_change = normal_lane_change();
    if (lane_change != nullptr && lane_change->goes_on_waiting()) return planWaitingApproval();
    auto output = getPreviousModuleOutput();
    path_reference_ = std::make_shared<PathWithLaneId>(output.reference_path);
    return output;
  }

  auto * lane_change = normal_lane_change();
  if (lane_change != nullptr) lane_change->begin_change();
  auto output = module_type_->generateOutput();
  if (lane_change != nullptr) lane_change->note_path(output.path);
  path_reference_ = std::make_shared<PathWithLaneId>(output.reference_path);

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

BehaviorModuleOutput LaneChangeInterface::planWaitingApproval()
{
  BehaviorModuleOutput out = module_type_->getTerminalLaneChangePath();

  auto * lane_change = normal_lane_change();
  if (lane_change == nullptr || !lane_change->phase().is_ending()) {
    module_type_->insert_stop_point(module_type_->get_current_lanes(), out.path, true);
    if (lane_change != nullptr) lane_change->plan_waiting_speed(out.path);
  }
  out.turn_signal_info = module_type_->get_current_turn_signal_info();

  const auto & lane_change_debug = module_type_->getDebugData();
  for (const auto & [uuid, data] : lane_change_debug.collision_check_objects) {
    const auto color = data.is_safe ? ColorName::GREEN : ColorName::RED;
    setObjectsOfInterestData(data.current_obj_pose, data.obj_shape, color);
  }

  path_reference_ = std::make_shared<PathWithLaneId>(out.reference_path);
  if (lane_change != nullptr) lane_change->note_path(out.path);
  stop_pose_ = module_type_->getStopPose();

  if (!module_type_->isValidPath()) {
    path_candidate_ = std::make_shared<PathWithLaneId>();
    // The status of the last valid path would stay: a new instance would go on it at once.
    updateRTCStatus(
      std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), false,
      State::WAITING_FOR_EXECUTION);
    module_type_->resetParameters();
    if (lane_change != nullptr) lane_change->reset_signal_time();
    return out;
  }

  const auto candidate = planCandidate();
  path_candidate_ = std::make_shared<PathWithLaneId>(candidate.path_candidate);

  updateRTCStatus(
    candidate.start_distance_to_path_change, candidate.finish_distance_to_path_change,
    isExecutionReady(), State::WAITING_FOR_EXECUTION);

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
  const bool finished = is_change_finished();
  if (finished) {
    if (const auto * lane_change = normal_lane_change()) lane_change->note_made();
    publish_decision_trace("Finished");
  }
  return finished;
}

bool LaneChangeInterface::canTransitFailureState()
{
  interface_debug_.failing_reason =
    "ForceActivated";  // is_change_failed names the reason unless the operator forces the change
  const bool failed = is_change_failed();
  const bool goes_back = !failed && module_type_->isAbortState();
  if (failed || (goes_back && !went_back_)) {
    const auto & gate = interface_debug_.failing_reason;
    const auto what = failed ? "cancel" : "abort";
    if (const auto * lane_change = normal_lane_change()) {
      lane_change->note_end(what, gate, isWaitingApproval());
    } else {
      module_type_->decision_trace().ends(what, gate, lane_change::trace::Reason{gate});
    }
  }
  went_back_ = goes_back;
  publish_decision_trace(interface_debug_.failing_reason);
  return failed;
}

bool LaneChangeInterface::is_change_finished()
{
  auto log_debug_throttled = [&](std::string_view message) -> void {
    RCLCPP_DEBUG(getLogger(), "%s", message.data());
  };
  updateDebugMarker();

  if (module_type_->specialExpiredCheck() && isWaitingApproval()) {
    log_debug_throttled("Run specialExpiredCheck.");
    return true;
  }

  // One that waits has not begun. It ends by its phase (check_transit_failure), or when somebody
  // else drives the robot into the lane it wants.
  const auto * lane_change = normal_lane_change();
  const bool is_made = std::invoke([&]() {
    if (lane_change == nullptr) return module_type_->hasFinishedLaneChange();
    if (isWaitingApproval()) return lane_change->was_driven_into_target_lane();
    return lane_change->phase().is_over() && !lane_change->phase().is_ending();
  });
  if (is_made) {
    module_type_->resetParameters();
    log_debug_throttled("Lane change process has completed.");
    return true;
  }

  log_debug_throttled("Lane changing process is ongoing");
  return false;
}

bool LaneChangeInterface::is_change_failed()
{
  const auto force_activated = std::any_of(
    rtc_interface_ptr_map_.begin(), rtc_interface_ptr_map_.end(),
    [&](const auto & rtc) { return rtc.second->isForceActivated(uuid_map_.at(rtc.first)); });

  if (force_activated) {
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 5000, "unsafe but force executed");
    return false;
  }

  const auto [state, reason] = check_transit_failure();

  interface_debug_.failing_reason = reason;
  interface_debug_.lc_state = state;

  updateDebugMarker();

  if (state == LaneChangeStates::Cancel) {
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

  module_type_->toNormalState();
  return false;
}

std::pair<LaneChangeStates, std::string_view> LaneChangeInterface::check_transit_failure()
{
  auto * lane_change = normal_lane_change();
  if (isWaitingApproval()) {
    if (lane_change == nullptr) {
      return module_type_->is_near_regulatory_element()
               ? std::pair{LaneChangeStates::Cancel, std::string_view{"CloseToRegElement"}}
               : std::pair{LaneChangeStates::Normal, std::string_view{"WaitingForApproval"}};
    }
    const auto why = lane_change->update_waiting_phase();
    if (lane_change->phase().is_over()) return {LaneChangeStates::Cancel, why};
    if (!lane_change->phase().is_ending()) return {LaneChangeStates::Normal, "WaitingForApproval"};
    // the gap may have come in this very cycle: it must not be approved any more
    updateRTCStatus(
      std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), false,
      State::WAITING_FOR_EXECUTION);
    return {LaneChangeStates::Normal, why};
  }

  if (!module_type_->isValidPath()) {
    return {LaneChangeStates::Cancel, "InvalidPath"};
  }
  if (lane_change == nullptr) return {LaneChangeStates::Normal, "SafeToLaneChange"};

  // regardless of safe and unsafe, we want to cancel lane change.
  if (module_type_->isEgoOnPreparePhase() && lane_change->is_in_own_lane()) {
    const auto force_deactivated = std::any_of(
      rtc_interface_ptr_map_.begin(), rtc_interface_ptr_map_.end(),
      [&](const auto & rtc) { return rtc.second->isForceDeactivated(uuid_map_.at(rtc.first)); });
    if (force_deactivated) return {LaneChangeStates::Cancel, "ForceDeactivation"};
  }

  const auto & phase = lane_change->phase();
  // the body is inside its own lane: the next instance waits on with the same plan
  if (!phase.is_running() || phase.is_over()) return {LaneChangeStates::Cancel, "BackInItsLane"};
  if (module_type_->isAbortState()) return {LaneChangeStates::Abort, "GoesBack"};
  if (phase.is_staying()) return {LaneChangeStates::Warning, "StaysAcross"};
  return {LaneChangeStates::Normal, "SafeToLaneChange"};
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
  // a running change is checked against its own list
  const auto & factor_objects = lane_change_debug.collision_check_objects.empty()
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
