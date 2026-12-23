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
#include "autoware/behavior_path_lane_change_module/decision/gap_decision.hpp"

#include <algorithm>
#include <cmath>

namespace autoware::behavior_path_planner::lane_change::decision
{
namespace
{
constexpr double time_tolerance = 1e-3;

/// a car of the lane beyond, or of the ego's own lane, that will be in the target lane soon
bool is_moving_in(const FilteredCar & car, const double lane_width, const GapDecisionParameters & p)
{
  if (car.speed < 0.0) return false;  // it comes the other way, on its own road
  if (car.lateral >= lane_width) {
    const double moved = car.lateral_speed * p.moving_in_look_ahead;
    return car.lateral_speed <= -p.moving_in_speed &&
           car.lateral - car.width / 2.0 + moved <= 1.5 * lane_width - p.filter.enter_lane_overlap;
  }
  // a follower that swings a little in the ego's own lane is not on its way out of it
  const double moved = car.lateral_speed * std::min(1.0, p.moving_in_look_ahead);
  return car.lateral_speed >= p.moving_in_speed &&
         car.lateral + car.width / 2.0 + moved >= 0.5 * lane_width + p.filter.enter_lane_overlap;
}

/// A motorcycle behind on the line, or between the ego and the line, is hardly in the target lane,
/// but it comes past on the side the ego moves to.
bool passes_on_change_side(const FilteredCar & car, const Situation & situation)
{
  constexpr double near_line = 0.6;  // [m]
  const double line = 0.5 * situation.lane_width;
  const bool is_ego_in_lane = situation.ego_lateral > -line;
  return is_ego_in_lane && car.x < 0.0 && car.lateral < situation.lane_width &&
         car.lateral + car.width / 2.0 >= line - near_line &&
         car.lateral - car.width / 2.0 >= situation.ego_lateral + situation.ego_half_width;
}

/// the same car seen from the target lane: the ego lane is the lane to move into
FilteredCar seen_from_target_lane(
  FilteredCar car, const double lane_width, const CarFilterParameters & p)
{
  car.lateral = lane_width - car.lateral;
  car.lateral_speed = -car.lateral_speed;
  const double overlap = std::min(car.lateral + car.width / 2.0, 1.5 * lane_width) -
                         std::max(car.lateral - car.width / 2.0, 0.5 * lane_width);
  car.in_target_lane = overlap > p.enter_lane_overlap;
  return car;
}

/// The ego and a car on the lane after a while.
struct Meeting
{
  double ego_speed;   // [m/s]
  double car_speed;   // [m/s]
  double gap_behind;  // [m] between the bumpers, when the car is behind; negative when it is not
  double gap_ahead;   // [m] when it is ahead
};

Meeting meet(
  const FilteredCar & car, const Situation & situation, const double t,
  const GapDecisionParameters & p)
{
  const double v = situation.ego_speed;
  const double ego_speed =
    v < p.ego_max_speed ? std::min(p.ego_max_speed, v + p.ego_acceleration * t) : v;
  const double ego_x = (v + ego_speed) / 2.0 * t;
  // a car ahead gets no credit for speeding up
  const double a = car.x > 0.0 ? std::min(car.acceleration, 0.0) : car.acceleration;
  const double ta = std::min(t, p.prediction_acceleration_time);
  const double car_speed = car.speed < 0.0 ? car.speed : std::max(0.0, car.speed + a * ta);
  const double car_x = car.x + (car.speed + car_speed) / 2.0 * ta + car_speed * (t - ta);
  return {
    ego_speed, car_speed, ego_x - p.ego_rear - (car_x + car.length / 2.0),
    (car_x - car.length / 2.0) - (ego_x + p.ego_front)};
}

/// the brake that takes `speed_difference` away within `room`
double brake_within(const double room, const double speed_difference)
{
  if (speed_difference <= 0.0) return 0.0;
  if (room <= 0.0) return Demand::no_room;
  return speed_difference * speed_difference / (2.0 * room);
}

bool is_speeding_up_to_ego(
  const FilteredCar & car, const double ego_speed, const double min_gap,
  const GapDecisionParameters & p)
{
  if (car.x >= 0.0) return false;
  if (car.acceleration < p.speeding_up_acceleration || car.speed_gain < p.speeding_up_gain) {
    return false;
  }
  const double top_speed = car.speed + car.acceleration * p.speeding_up_duration;
  const double distance = -p.ego_rear - (car.x + car.length / 2.0);
  return top_speed > ego_speed + 1.0 &&
         distance - min_gap < (top_speed - ego_speed) * p.speeding_up_arrival_time;
}
}  // namespace

const char * to_string(const Reason reason)
{
  switch (reason) {
    case Reason::none:
      return "";
    case Reason::counting:
      return "safe, but not for long enough yet";
    case Reason::behind_brakes:
      return "a car behind would have to brake";
    case Reason::behind_close:
      return "a car behind is too close";
    case Reason::behind_speeds:
      return "a car behind is speeding up";
    case Reason::ahead_brakes:
      return "the robot would have to brake for a car ahead";
    case Reason::ahead_close:
      return "a car ahead is too close";
    case Reason::beside:
      return "a car is beside";
    case Reason::lane_blocked:
      return "something stands in the ego lane";
    case Reason::no_road:
      return "the way back does not end before the lane does";
    case Reason::short_view:
      return "the view back is too short";
  }
  return "";
}

double line_within_shift(const double shift_start, const double shift_end)
{
  constexpr double line_share = 0.35;  // the body touches the line after about a third of the move
  return std::max(0.0, shift_start + line_share * std::max(1.0, shift_end - shift_start));
}

double time_to_line(const Situation & situation, const GapDecisionParameters & p)
{
  const double distance = situation.to_line;
  const double v = std::max(situation.ego_speed, 0.5);
  const double a = p.ego_acceleration;
  const double seconds = v >= p.ego_max_speed || a <= 0.0
                           ? distance / v
                           : (-v + std::sqrt(v * v + 2.0 * a * distance)) / a;
  return std::min(seconds, p.max_time_to_line);
}

bool is_judged(const FilteredCar & car, const GapDecisionParameters & p)
{
  const bool is_behind = car.x + car.length / 2.0 < -p.ego_rear;
  const bool comes_the_wrong_way = car.in_target_lane && car.speed <= -p.min_car_speed;
  return is_behind || car.speed >= p.min_car_speed || comes_the_wrong_way;
}

bool has_no_room_to_pass(
  const FilteredCar & car, const Situation & situation, const GapDecisionParameters & p)
{
  const bool is_behind = car.x + car.length / 2.0 < -p.ego_rear;
  const double beside = situation.ego_half_width + car.width / 2.0 + p.pass_room;
  return is_behind && std::abs(car.lateral - situation.ego_lateral) < beside;
}

std::optional<double> time_until_past(
  const FilteredCar & car, const Situation & situation, const GapDecisionParameters & p)
{
  constexpr double step = 0.1;  // [s]
  for (double t = 0.0; t <= p.max_time_to_line; t += step) {
    if (meet(car, situation, t, p).gap_ahead >= p.continue_ahead.min_gap) return t;
  }
  return {};
}

Demand judge_car(
  const FilteredCar & car, const Situation & situation, const double seconds_to_line,
  const GapDecisionParameters & p)
{
  const double w = situation.lane_width;
  // a car that cannot pass will not be gone when the ego is at the line: it is judged as it is now
  const double t = has_no_room_to_pass(car, situation, p) ? 0.0 : seconds_to_line;
  if (!is_judged(car, p)) return {};
  const bool comes_there =
    car.in_target_lane || is_moving_in(car, w, p) || passes_on_change_side(car, situation);
  if (!comes_there) return {};
  if (situation.phase != Phase::waiting && is_far_and_new(car)) return {};

  // both at the moment the ego's body touches the line
  const double v = situation.ego_speed;
  const auto [ego_speed, car_speed, gap_behind, gap_ahead] = meet(car, situation, t, p);

  if (gap_behind > 0.0) {
    const auto & limits = situation.phase == Phase::waiting ? p.start_behind : p.continue_behind;
    const double closing = car_speed - ego_speed;
    const double kept = std::max(limits.min_gap, limits.time_gap * ego_speed);
    const double room = gap_behind - kept - std::max(closing, 0.0) * limits.reaction_time;
    const double brake = brake_within(room, closing);
    const double hard =
      brake_within(gap_behind - std::max(closing, 0.0) * limits.reaction_time, closing);
    // only a start asks this: a running change goes back for the brake a car needs, not for a guess
    if (situation.phase == Phase::waiting && is_speeding_up_to_ego(car, v, limits.min_gap, p)) {
      return {true, brake, limits.brake, Reason::behind_speeds};
    }
    // what it is expected to do is no reason to start in front of a car that is close and faster
    // now
    const double gap_now = -p.ego_rear - (car.x + car.length / 2.0);
    if (situation.phase == Phase::waiting && gap_now < limits.min_gap && car.speed > v) {
      return {true, Demand::no_room, limits.brake, Reason::behind_close};
    }
    if (closing <= 0.0) {
      const bool is_close = gap_behind < limits.min_gap;
      return {is_close, is_close ? Demand::no_room : 0.0, limits.brake, Reason::behind_close, 0.0};
    }
    return {brake > limits.brake, brake, limits.brake, Reason::behind_brakes, hard};
  }
  if (gap_ahead > 0.0) {
    const auto & limits = situation.phase == Phase::waiting ? p.start_ahead : p.continue_ahead;
    const double closing = ego_speed - car_speed;
    if (closing <= 0.0) {
      const bool is_close = gap_ahead < limits.min_gap;
      const bool is_past = car.x - car.length / 2.0 - p.ego_front >= p.continue_ahead.min_gap;
      const bool comes_past = !is_close && !is_past && car.lateral > situation.ego_lateral;
      return {is_close, is_close ? Demand::no_room : 0.0, limits.brake, Reason::ahead_close, 0.0,
              comes_past};
    }
    const double room = gap_ahead - limits.min_gap - limits.time_gap * std::max(0.0, car_speed);
    const double brake = brake_within(room, closing);
    const double hard = brake_within(gap_ahead, closing);
    return {brake > limits.brake, brake, limits.brake, Reason::ahead_brakes, hard};
  }
  return {true, Demand::no_room, 0.0, Reason::beside, Demand::no_room};
}

void GapDecision::reset()
{
  filter_.reset();
  safe_since_.reset();
  blocked_since_.reset();
  last_decided_.reset();
  taken_back_.reset();
  lets_by_.clear();
}

void GapDecision::observe(
  const double time, const double lane_width, const std::vector<ObservedCar> & cars,
  const double ego_speed)
{
  filter_.update(time, lane_width, cars, ego_speed);
}

Verdict GapDecision::decide(const Situation & situation)
{
  const auto & p = parameters_;
  const double now = situation.time;
  const bool is_waiting = situation.phase == Phase::waiting;
  if (last_decided_ && std::abs(now - *last_decided_) > p.max_pause) {
    safe_since_.reset();
    blocked_since_.reset();
  }
  last_decided_ = now;
  double seconds = time_to_line(situation, p);
  if (is_waiting) lets_by_.clear();
  // the body stays inside its lane until those it lets by are past
  double until_past = 0.0;
  for (const auto & id : lets_by_) {
    const auto * car = filter_.find(id);
    if (car == nullptr) continue;
    until_past = std::max(until_past, time_until_past(*car, situation, p).value_or(0.0));
  }
  seconds = situation.is_held ? until_past + seconds : std::max(until_past, seconds);
  Verdict verdict;
  bool is_blocked = false;
  double hardest = 0.0;  // [m/s2] of any car that blocks
  for (const auto & [id, car] : filter_.cars()) {
    const auto demand = judge_car(car, situation, seconds, p);
    if (demand.comes_past) verdict.lets_by.push_back(id);
    if (demand.blocks) hardest = std::max(hardest, demand.brake_to_touch);
    if (demand.blocks && (!is_blocked || demand.brake > verdict.brake)) {
      is_blocked = true;
      verdict.reason = demand.reason;
      verdict.car = id;
      verdict.brake = demand.brake;
      verdict.limit = demand.limit;
    }
  }
  if (!is_waiting) lets_by_ = verdict.lets_by;
  const bool is_view_short =
    situation.clear_view && situation.needed_view && *situation.clear_view < *situation.needed_view;
  if (!is_blocked && is_waiting && is_view_short) {
    is_blocked = !situation.may_feel_out;
    verdict.is_gradual = situation.may_feel_out;
    verdict.reason = Reason::short_view;
  }

  if (!is_blocked) {
    blocked_since_.reset();
    safe_since_ = safe_since_.value_or(now);
    verdict.safe_for = now - *safe_since_;
    const bool is_retry = taken_back_ && now - *taken_back_ < p.retry_within;
    const double wait = is_retry ? p.retry_time : p.safe_time;
    verdict.go = !is_waiting || verdict.safe_for >= wait - time_tolerance;
    if (!verdict.go) {
      verdict.reason = Reason::counting;
    } else if (is_waiting) {
      taken_back_.reset();
    }
    return verdict;
  }

  safe_since_.reset();
  blocked_since_ = blocked_since_.value_or(now);
  verdict.blocked_for = now - *blocked_since_;
  if (!is_waiting) {
    verdict.go = hardest <= p.hard_brake && verdict.blocked_for < p.unsafe_time - time_tolerance;
    if (!verdict.go) taken_back_ = now;
  }
  return verdict;
}

bool GapDecision::blocks_return(
  const Obstacle & obstacle, const double ego_lateral, const double ego_half_width,
  const double ego_speed) const
{
  const auto & p = parameters_;
  constexpr double side_room = 0.3;       // [m]
  constexpr double gentle_brake = 1.0;    // [m/s2] the ego can stop behind something farther ahead
  constexpr double standstill_gap = 2.0;  // [m]
  constexpr double return_time = 3.0;     // [s] the way back takes about so long
  const double stop = ego_speed * ego_speed / (2.0 * gentle_brake) + standstill_gap;
  // what comes from behind, a bicycle say, is beside the ego before it is back
  const double catches_up = std::max(0.0, obstacle.speed - ego_speed) * return_time;
  const bool is_along = obstacle.x + obstacle.half_length + catches_up > -p.ego_rear &&
                        obstacle.x - obstacle.half_length < p.ego_front + stop;
  const double reach = ego_half_width + side_room + obstacle.half_width;
  // from the lane's centre, where the return ends, to where the ego is now
  return is_along && obstacle.lateral > -reach &&
         obstacle.lateral < std::max(0.0, ego_lateral) + reach;
}

Verdict GapDecision::may_return(const Situation & situation) const
{
  const auto & p = parameters_;
  Verdict verdict;
  auto back = situation;
  back.phase = Phase::merging;
  verdict.go = true;
  for (const auto & [id, car] : filter_.cars()) {
    const auto seen = seen_from_target_lane(car, situation.lane_width, p.filter);
    const auto demand = judge_car(seen, back, 0.0, p);  // the body is still partly in that lane
    if (demand.blocks && (verdict.go || demand.brake > verdict.brake)) {
      verdict.go = false;
      verdict.reason = demand.reason;
      verdict.car = id;
      verdict.brake = demand.brake;
      verdict.limit = demand.limit;
    }
  }
  return verdict;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
