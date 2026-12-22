// Copyright 2026 Nero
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

// What the change says about itself: one line in the log for every step (utils/change_log.hpp keeps
// them apart and counts them), and the rule that decided in this cycle for the decision trace and
// the health output. It only observes.

#include "autoware/behavior_path_lane_change_module/scene.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <string_view>

namespace autoware::behavior_path_planner
{
namespace
{
namespace decision = lane_change::decision;
using decision::Answer;
using lane_change::LogLevel;
using lane_change::LogLine;
using lane_change::Step;
using lane_change::trace::Reason;
using lane_change::trace::unknown;
using PhaseState = decision::State;

void write(const rclcpp::Logger & logger, const std::optional<LogLine> & line)
{
  if (!line) return;
  switch (line->level) {
    case LogLevel::info:
      RCLCPP_INFO(logger, "%s", line->text.c_str());
      break;
    case LogLevel::warn:
      RCLCPP_WARN(logger, "%s", line->text.c_str());
      break;
    case LogLevel::error:
      RCLCPP_ERROR(logger, "%s", line->text.c_str());
      break;
  }
}
}  // namespace

lane_change::Moment NormalLaneChange::moment() const
{
  lane_change::Moment now;
  if (planner_data_->self_odometry) now.time = data_time();
  now.direction = getDirection() == Direction::LEFT ? "left" : "right";
  now.attempt = attempt_;
  if (common_data_ptr_->is_data_available() && is_due_from_here()) {
    now.to_last_place = common_data_ptr_->transient_data.dist_to_terminal_start;
  }
  if (ego_place_) now.across = ego_lateral();
  return now;
}

void NormalLaneChange::tell(const Step step, const Reason & reason) const
{
  const auto line = memory_->change_log.tell(step, reason, moment());
  if (!line) return;
  decision_trace_.event(
    "told", std::string(to_string(step)) + ": " + reason.rule, reason.object, reason.value,
    reason.limit);
  write(logger_, line);
}

void NormalLaneChange::tell_missing_input() const
{
  std::optional<Reason> missing;
  if (!common_data_ptr_->is_data_available()) {
    missing.emplace("no route, no map or no odometry");
  } else if (!common_data_ptr_->is_lanes_available()) {
    missing.emplace("the lanes of the change are not known");
  } else if (!ego_place_) {
    missing.emplace("the place of the robot in the target lane is not known");
  }
  write(logger_, memory_->change_log.check_input(missing, moment()));
}

void NormalLaneChange::tell_wanted() const
{
  tell(
    Step::wanted,
    Reason{
      type_ == LaneChangeModuleType::NORMAL             ? "the route needs the lane beside"
      : type_ == LaneChangeModuleType::EXTERNAL_REQUEST ? "it is asked for from outside"
                                                        : "something is in the way in this lane"});
}

void NormalLaneChange::tell_approved() const
{
  if (!status_.is_safe) return tell(Step::approved, Reason{"it is forced from outside"});
  if (is_view_short()) {
    return tell(
      Step::approved, Reason{
                        "gradually: the lane stays hidden, view back [m]",
                        rear_view_->hidden_by.substr(0, 8), rear_view_->length, needed_view_});
  }
  const double safe_for = path_search_.asked && path_search_.safe_since
                            ? *path_search_.asked - *path_search_.safe_since
                            : unknown;
  tell(
    Step::approved, Reason{
                      "there is a gap, and a safe path for so long [s]", "", safe_for,
                      lane_change_parameters_->gap_decision.safe_time});
}

void NormalLaneChange::tell_staying(const bool stayed) const
{
  if (phase_.is_staying() == stayed) return;
  if (phase_.is_staying()) return tell(Step::stays, what_decides(false));
  // to go back, or to be made, are steps of their own
  if (phase_.state() == PhaseState::give_back || !phase_.is_running() || phase_.is_over()) return;
  const auto & held_by = memory_->change_log.decided_last();
  tell(Step::finishes, Reason{"the way is free again", held_by ? held_by->object : ""});
}

void NormalLaneChange::note_end(
  const std::string_view what, const std::string_view gate, const bool is_waiting) const
{
  const auto reason = end_reason(gate);
  decision_trace_.ends(what, gate, reason);
  tell(is_waiting ? Step::withdrawn : Step::taken_back, reason);
}

void NormalLaneChange::note_drop()
{
  constexpr double at_place = 0.05;  // [m]
  if (
    !phase_.is_running() && common_data_ptr_ && common_data_ptr_->is_data_available() &&
    common_data_ptr_->transient_data.dist_to_terminal_start <= at_place) {
    note_missed();
  }
  const bool is_new_route = planned_route_ && *planned_route_ != getRouteHeader().stamp;
  end_reason_.emplace(is_new_route ? "a new route came" : "another module has the plan");
  tell(Step::dropped, *end_reason_);
}

void NormalLaneChange::note_made() const
{
  memory_->approach.reset();
  if (!phase_.is_running()) {
    return tell(Step::withdrawn, Reason{"the robot needs no change any more"});
  }
  const double off_centre =
    std::abs(common_data_ptr_->transient_data.target_lanes_ego_arc.distance);
  const double tolerance = finish_tolerance().first;
  tell(
    Step::made, off_centre < tolerance
                  ? Reason{"it is at the centre of the target lane [m]", "", off_centre, tolerance}
                  : Reason{"it is in the target lane, at the end of the change"});
}

Reason NormalLaneChange::what_decides(const bool is_waiting) const
{
  if (end_reason_) return *end_reason_;
  if (!ego_place_) return Reason{"the place of the robot is not known"};
  if (!is_waiting) {
    if (across_.answer == Answer::yes) return Reason{"nothing is in the way"};
    return Reason{
      decision::to_string(across_.why), across_.car.substr(0, 8), across_.room,
      lane_change_parameters_->across.side_room};
  }
  const auto & events = decision_trace_.cycle().events;
  const auto hold = std::find_if(
    events.begin(), events.end(), [](const auto & event) { return event.what == "hold"; });
  if (hold != events.end()) return Reason{hold->why, hold->object, hold->value, hold->limit};
  // there is a gap, but no safe path into it: what the last one tried failed on
  const auto candidate = std::find_if(
    events.rbegin(), events.rend(), [](const auto & event) { return event.what == "candidate"; });
  if (!path_search_.safe_since && candidate != events.rend()) {
    return Reason{candidate->why, candidate->object, candidate->value, candidate->limit};
  }
  return Reason{"nothing holds it, the go is under way"};
}

void NormalLaneChange::note_decision(const Reason & decides) const
{
  planned_route_ = getRouteHeader().stamp;
  auto & cycle = decision_trace_.cycle();
  cycle.phase = decision::to_string(phase_.state());
  cycle.stays = phase_.is_staying() ? 1 : 0;
  if (phase_since_) cycle.phase_s = data_time() - *phase_since_;
  cycle.decides = decides;
  memory_->change_log.observe(decides, moment());
}
}  // namespace autoware::behavior_path_planner
