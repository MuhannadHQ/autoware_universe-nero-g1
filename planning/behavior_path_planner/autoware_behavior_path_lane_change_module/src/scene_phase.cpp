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

// Which state the change is in: decision/change_phase.hpp decides, this file asks the questions it
// needs an answer to. Before the line the gap decision and the path check answer, over the line
// decision/across.hpp. What a state draws is in scene_side_plan.cpp and scene_lean.cpp.

#include "autoware/behavior_path_lane_change_module/scene.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>

#include <boost/geometry/algorithms/disjoint.hpp>

#include <lanelet2_core/geometry/Polygon.h>

#include <algorithm>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
namespace decision = lane_change::decision;
using decision::Answer;
using lane_change::Step;
using PhaseState = decision::State;
}  // namespace

void NormalLaneChange::update_phase(const decision::PhaseInput & now)
{
  const auto before = phase_.state();
  const bool stayed = phase_.is_staying();
  phase_.update(now);
  if (!phase_since_) phase_since_ = now.time;
  if (before == phase_.state() && stayed == phase_.is_staying()) return;
  phase_since_ = now.time;
  decision_trace_.event(
    "state",
    !phase_.is_staying()      ? decision::to_string(phase_.state())
    : now.over_line >= 0.0    ? "stays across"
                              : "stays in its lane",
    across_.car.substr(0, 8), now.over_line, across_.room);
  tell_staying(stayed);
}

void NormalLaneChange::begin_change()
{
  if (phase_.is_running()) return;
  decision::PhaseInput now;
  now.time = data_time();
  now.is_approved = true;
  now.is_lane_hidden = is_view_short();
  now.over_line = body_over_line();
  update_phase(now);
  tell_approved();
  stop_place_.reset();
  memory_->side_plan.way_back.reset();
}

std::string_view NormalLaneChange::update_waiting_phase()
{
  const auto why = phase_.is_ending() ? "GivesItsLeanBack" : why_not_due(true);
  if (!phase_.is_ending() && !why.empty()) end_reason_.emplace(why);
  if (!phase_.is_ending()) why.empty() ? tell_wanted() : tell(Step::withdrawn, *end_reason_);
  decision::PhaseInput now;
  now.time = data_time();
  now.is_due = why.empty();
  now.over_line = body_over_line();
  now.has_lean = !ends_at_once();
  update_phase(now);
  return why;
}

void NormalLaneChange::update_running_phase()
{
  tell_missing_input();
  decision::PhaseInput now;
  now.time = data_time();
  now.is_approved = true;
  const auto why = why_not_due(false);
  now.is_due = may_lean() && why.empty();  // or nobody asks for it again
  now.over_line = body_over_line();
  now.has_lean = has_lean();
  const bool goes_back = phase_.state() == PhaseState::give_back;
  const auto held_for = across_;
  if (!goes_back) end_reason_ = answer_for_running(now);
  update_phase(now);
  if (phase_.is_staying() && now.answer == Answer::yes) across_ = held_for;  // the yes is too new
  if (goes_back || (phase_.state() != PhaseState::give_back && phase_.is_running())) return;

  // The way back begins. It ends the move outward first; the gentle one may carry the body over the
  // line on the way.
  const auto & p = lane_change_parameters_->cancel;
  const auto driven = last_plan_beside(lane_change::SidePlan::Beside::own_path, prev_module_output_.path);
  const double farther = decision::end_of_move(
                           driven, std::abs(common_data_ptr_->get_ego_speed()), p.gentle_return) -
                         driven.offset;
  memory_->side_plan.way_back = now.over_line + farther >= 0.0 ? p.firm_return : p.gentle_return;
}

std::optional<lane_change::trace::Reason> NormalLaneChange::answer_for_running(
  decision::PhaseInput & now)
{
  using lane_change::trace::Reason;
  const auto path_check = isApprovedPathSafe();
  const bool is_over_line = now.over_line >= 0.0;
  std::optional<Reason> no;  // a no and its reason are one thing
  const auto last = across_;
  across_ = {};
  way_back_closed_by_.reset();
  if (is_over_line) {
    way_back_closed_by_ = what_closes_way_back();
    across_ = ask_across();
    now.answer = across_.answer;
    now.is_danger = across_.is_danger;
    now.is_pressed = across_.answer == Answer::no;
    if (across_.answer == Answer::no) {
      const auto & p = lane_change_parameters_->across;
      const bool is_about_room = across_.is_about_room();
      no.emplace(
        decision::to_string(across_.why), across_.car.substr(0, 8),
        is_about_room ? across_.room : across_.brake,
        is_about_room ? p.side_room : p.follower_brake);
    }
  } else if (const auto verdict = decide_gap(decision::Phase::merging); !verdict.go) {
    now.is_danger = true;  // the gap decision has waited already
    now.is_pressed = verdict.reason != decision::Reason::ahead_brakes &&
                     verdict.reason != decision::Reason::ahead_close;
    across_.car = verdict.car;
    no.emplace(
      decision::to_string(verdict.reason), verdict.car.substr(0, 8), verdict.brake, verdict.limit);
  } else if (const auto stay = stay_for_passing(verdict.lets_by, last)) {
    across_ = *stay;
    now.answer = across_.answer;
    now.keeps_room = true;
  }
  if (!path_check.is_safe && !(is_over_line && path_check.goes_on_over_line)) {
    now.is_pressed = now.is_pressed || path_check.is_trailing_object;
    if (!no) no = path_check.reason ? path_check.reason : Reason{"the path check"};
  }
  if (!isCancelEnabled() || !isAbortEnabled()) {
    no.reset();
    now.answer = Answer::yes;
  }
  if (no) {
    now.answer = Answer::no;
    now.is_own_lane_free = !way_back_closed_by_;
    if (const auto & by = way_back_closed_by_) {
      decision_trace_.event("no way back", by->rule, by->object, by->value, by->limit);
    }
  }

  now.is_lane_hidden = is_view_short();
  now.is_bound_to_turn = is_committed_into_turn();
  now.is_lane_won = is_body_in_target_lane();
  // before the sideways move begins nothing of the road for another try is used up
  now.may_try_again = !is_near_terminal() || isEgoOnPreparePhase();
  now.is_settled = hasFinishedLaneChange();
  if (decision_trace_.on()) {
    decision_trace_.cycle().raw_safe = path_check.is_safe ? 1 : 0;
    decision_trace_.cycle().safe = now.answer == Answer::yes ? 1 : 0;
  }
  return no;
}

lane_change::trace::Reason NormalLaneChange::end_reason(const std::string_view gate) const
{
  return end_reason_ ? *end_reason_ : lane_change::trace::Reason{gate};
}

void NormalLaneChange::note_missed() const
{
  if (!common_data_ptr_ || !common_data_ptr_->is_lanes_available()) return;
  auto & approach = memory_->approach;
  if (!approach.is_missed_now()) return;
  decision_trace_.event(
    "missed", approach.text(), std::to_string(get_current_lanes().back().id()),
    common_data_ptr_->transient_data.dist_to_terminal_start, approach.seconds());
  tell(Step::missed, lane_change::trace::Reason{approach.text()});
}

bool NormalLaneChange::drives_itself() const
{
  using autoware_adapi_v1_msgs::msg::OperationModeState;
  const auto & mode = planner_data_->operation_mode;
  return mode && mode->mode == OperationModeState::AUTONOMOUS && mode->is_autoware_control_enabled;
}

bool NormalLaneChange::was_driven_into_target_lane() const
{
  if (drives_itself() || !common_data_ptr_->is_lanes_available()) return false;
  const auto position = lanelet::utils::conversion::toLaneletPoint(getEgoPosition());
  return !boost::geometry::disjoint(
    common_data_ptr_->lanes_polygon_ptr->target, lanelet::utils::to2D(position));
}

/// What holds the change in this cycle, and whether somebody takes over from it.
void NormalLaneChange::note_approach(const bool waiting) const
{
  const auto decides = what_decides(waiting);
  note_decision(decides);
  if (!common_data_ptr_->is_lanes_available()) return;
  auto & memory = *memory_;
  const double now = data_time();
  const std::string why = drives_itself() ? decides.rule : "somebody else drives";
  if (waiting) memory.approach.held(now, get_current_lanes().back().id(), why);

  constexpr double last_cycle = 0.5;  // [s]
  if (drives_itself()) {
    memory.drove_itself = now;
  } else if (memory.drove_itself && now - *memory.drove_itself < last_cycle) {
    memory.drove_itself.reset();
    const std::string state = waiting ? "it waited: " + memory.approach.text()
                                      : std::string("the change ran: ") +
                                          decision::to_string(phase_.state());
    decision_trace_.event(
      "takeover", state, "", common_data_ptr_->transient_data.dist_to_terminal_start,
      ego_place_ ? ego_lateral() : lane_change::trace::unknown);
    tell(Step::takeover, lane_change::trace::Reason{state});
  }
}

double NormalLaneChange::lateral_finishing(const double ahead) const
{
  if (is_beside(lane_change::SidePlan::Beside::lanes)) {
    return finishing_ramp().at(memory_->station + ahead).offset;
  }
  const auto point = autoware::motion_utils::calcLongitudinalOffsetPoint(
    status_.lane_change_path.path.points, getEgoPosition(), ahead);
  return point ? across(*point) : gap_lane_width_;
}

std::optional<decision::AcrossAnswer> NormalLaneChange::stay_for_passing(
  const std::vector<std::string> & lets_by, const decision::AcrossAnswer & last) const
{
  if (lets_by.empty() || !ego_place_) return {};
  const auto is_let_by = [&](const std::string & id) {
    return std::find(lets_by.begin(), lets_by.end(), id) != lets_by.end();
  };
  const auto & p = lane_change_parameters_->lean;
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const double half_width = 0.5 * vehicle.vehicle_width_m;
  const double here = ego_lateral();
  const double at_line = here + distance_to_own_line(getEgoPosition()) - half_width;
  const auto beside = objects_on_change_side();
  auto passing = beside;
  passing.erase(
    std::remove_if(
      passing.begin(), passing.end(), [&](const auto & side) { return !is_let_by(side.id); }),
    passing.end());
  const auto limit = decision::limit_lean(passing, at_line, p);
  const auto * car = memory_->gap_decision.filter().find(limit.car);
  if (car == nullptr) {  // out of sight for a moment: he is still there
    return last.answer == Answer::stay && is_let_by(last.car) ? std::optional{last} : std::nullopt;
  }

  const double speed = common_data_ptr_->get_ego_speed();
  constexpr double least_faster = 0.5;  // [m/s]
  const double until_past =
    (vehicle.max_longitudinal_offset_m + p.beside - car->x + car->length / 2.0) /
    std::max(car->speed - speed, least_faster);
  const double way = speed * std::clamp(until_past, 0.0, p.look_ahead);
  if (std::max(here, lateral_finishing(way)) <= limit.offset) return {};

  // Beside whoever is there, and inside its lane like a waiting robot. No farther back than its way
  // is without the change: that one leaves room to what stands on the other side.
  const auto own_way = autoware::motion_utils::calcLongitudinalOffsetPoint(
    prev_module_output_.path.points, getEgoPosition(), 0.0);
  const double farthest_back = std::min(own_way ? across(*own_way) : 0.0, here);
  const double farthest_out = std::min(
    decision::limit_lean(beside, at_line, p).offset,
    0.5 * gap_lane_width_ - half_width - p.inside_line);
  decision::AcrossAnswer answer;
  answer.answer = Answer::stay;
  answer.why = decision::AcrossWhy::passes;
  answer.car = limit.car;
  answer.place = std::max(farthest_back, farthest_out);
  answer.room = p.side_room + limit.offset - *answer.place;
  decision_trace_.event(
    "watch", decision::to_string(answer.why), answer.car.substr(0, 8), answer.room, *answer.place);
  return answer;
}

decision::AcrossAnswer NormalLaneChange::ask_across()
{
  const auto & path = status_.lane_change_path.path;
  const bool is_drawn_across = is_beside(lane_change::SidePlan::Beside::lanes);
  const auto finishing = finishing_ramp();  // once: it is asked for many places
  const auto & vehicle = common_data_ptr_->bpp_param_ptr->vehicle_info;
  decision::EgoAcross ego;
  ego.speed = common_data_ptr_->get_ego_speed();
  ego.lateral = ego_lateral();
  ego.half_width = 0.5 * vehicle.vehicle_width_m;
  ego.front = vehicle.max_longitudinal_offset_m;
  ego.rear = vehicle.rear_overhang_m;
  ego.acceleration = common_data_ptr_->get_current_accel();
  ego.is_in_target_lane = is_body_in_target_lane();
  ego.lateral_ahead = [&](const double ahead) {
    return is_drawn_across ? finishing.at(memory_->station + ahead).offset
                           : lateral_finishing(ahead);
  };
  ego.keeps = keeps_place(path);
  ego.evades_to = evades_to();
  ego.lateral_staying = [&](
                          const double place, const bool firmly, const double from,
                          const double to) {
    const auto staying = staying_ramp(place, firmly, path);
    double farthest = staying.at(memory_->station + from).offset;
    constexpr double step = 0.5;  // [m]
    for (double ahead = from + step; ahead < to; ahead += step) {
      farthest = std::max(farthest, staying.at(memory_->station + ahead).offset);
    }
    return std::max(farthest, staying.at(memory_->station + to).offset);
  };
  // Who stands and is passed with room on the approved path lets nobody in: the robot stays on that
  // path, and the path check asks about it.
  auto cars = memory_->gap_decision.filter().cars();
  if (!is_drawn_across) {
    for (const auto & id : standing_vehicles_passed_with_room()) cars.erase(id);
  }
  const auto answer = across_question_.ask(cars, ego, lane_change_parameters_->across);
  if (answer.answer != Answer::yes) {
    decision_trace_.event(
      answer.answer == Answer::no ? "take back" : "watch",
      answer.answer == Answer::no ? "a car beside or behind cannot stay clear" : "a car passes beside",
      answer.car.substr(0, 8), answer.answer == Answer::no ? answer.brake : answer.room,
      answer.place.value_or(lane_change::trace::unknown));
  }
  return answer;
}

std::optional<lane_change::trace::Reason> NormalLaneChange::what_closes_way_back() const
{
  using lane_change::trace::Reason;
  if (!ego_place_) return Reason{"the place of the robot is not known"};
  decision::Situation situation;
  situation.ego_speed = common_data_ptr_->get_ego_speed();
  situation.lane_width = gap_lane_width_;
  const auto verdict = memory_->gap_decision.may_return(situation);
  if (!verdict.go) {
    return Reason{
      decision::to_string(verdict.reason), verdict.car.substr(0, 8), verdict.brake, verdict.limit};
  }
  if (!fits_way_back()) return Reason{decision::to_string(decision::Reason::no_road)};
  if (const auto obstacle = obstacle_on_way_back()) {
    return Reason{decision::to_string(decision::Reason::lane_blocked), obstacle->substr(0, 8)};
  }
  return {};
}

bool NormalLaneChange::fits_way_back() const
{
  constexpr double before_end = 1.0;  // [m]
  const auto & p = *lane_change_parameters_;
  const double front = common_data_ptr_->bpp_param_ptr->vehicle_info.max_longitudinal_offset_m;
  const double to_lane_end = common_data_ptr_->transient_data.dist_to_terminal_end - front;
  const auto driven =
    last_plan_beside(lane_change::SidePlan::Beside::own_path, prev_module_output_.path);
  decision::SideRamp ramp;
  ramp.start(0.0, driven);
  ramp.aim(
    0.0, std::max(0.0, driven.offset - body_over_line() - p.lean.inside_line),
    std::abs(common_data_ptr_->get_ego_speed()), p.cancel.firm_return);
  // out of the target lane it owes its own one a stop again
  const double least = is_body_in_target_lane()
                         ? decision::gentle_stop_way(std::abs(common_data_ptr_->get_ego_speed()))
                         : 0.0;
  return std::max(ramp.end_station(), least) <= to_lane_end - before_end;
}

std::optional<std::string> NormalLaneChange::obstacle_on_way_back() const
{
  const double half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto id = autoware_utils::to_hex_string(object.object_id);
    if (is_judged_by_gap_decision(id)) continue;
    const auto obstacle = place_across(object);
    if (
      obstacle && memory_->gap_decision.blocks_return(
                    *obstacle, ego_lateral(), half_width, common_data_ptr_->get_ego_speed())) {
      return id;
    }
  }
  return {};
}

bool NormalLaneChange::isAbortState() const
{
  return phase_.is_running() && phase_.state() == PhaseState::give_back;
}
}  // namespace autoware::behavior_path_planner
