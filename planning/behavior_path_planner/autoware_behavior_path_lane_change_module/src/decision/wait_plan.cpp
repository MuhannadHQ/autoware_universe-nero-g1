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
#include "autoware/behavior_path_lane_change_module/decision/wait_plan.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autoware::behavior_path_planner::lane_change::decision
{
namespace
{
constexpr double max_pause = 0.5;      // [s] not asked for longer: another wait
constexpr double stand_speed = 0.2;    // [m/s]
constexpr double at_last_place = 6.0;  // [m] the wait there stands closer than this

/// a stand at a red light or in a queue on the way there is not the wait for the car that passes
bool is_at_last_place(const WaitSituation & situation)
{
  return situation.to_last_place < at_last_place;
}

/// the car after `seconds`, its place still counted from where the ego is now
FilteredCar later(
  FilteredCar car, const double seconds, const double lane_width, const GapDecisionParameters & gap)
{
  const double ta = std::min(seconds, gap.prediction_acceleration_time);
  const double speed = std::max(0.0, car.speed + car.acceleration * ta);
  car.x += (car.speed + speed) / 2.0 * ta + speed * (seconds - ta);
  car.speed = speed;
  if (seconds > ta) car.acceleration = 0.0;
  car.lateral += car.lateral_speed * std::min(seconds, gap.moving_in_look_ahead);
  if (seconds >= gap.moving_in_look_ahead) car.lateral_speed = 0.0;
  const double overlap = std::min(car.lateral + car.width / 2.0, 1.5 * lane_width) -
                         std::max(car.lateral - car.width / 2.0, 0.5 * lane_width);
  car.in_target_lane = overlap > gap.filter.enter_lane_overlap;
  car.speed_gain = 0.0;  // nobody is taken to speed up later
  car.known_for += seconds;
  return car;
}

/// A go that was taken back has used the reserve: from there on it waits as close to the last place as
/// a stop can be placed. On it, it would count as passed.
WaitSituation at_place_that_is_left(WaitSituation situation)
{
  constexpr double off_its_place = 0.5;  // [m] a stop may be
  const bool has_used_reserve = situation.to_last_place < -off_its_place;
  const bool is_passed = situation.to_last_place + situation.reserve <= 0.0;
  if (situation.goes_on && has_used_reserve && !is_passed) {
    situation.to_last_place += situation.reserve - off_its_place;
  }
  return situation;
}
}  // namespace

const char * to_string(const Waiting waiting)
{
  switch (waiting) {
    case Waiting::for_go:
      return "the gap is here: keeps its speed";
    case Waiting::for_gap:
      return "timed to go in behind a car";
    case Waiting::for_any:
      return "no gap in sight: slower step by step";
    case Waiting::passing_on:
      return "no gap in sight: passes the last place";
  }
  return "";
}

struct WaitPlanner::Moment
{
  double time;
  struct Car
  {
    const std::string * id;
    FilteredCar car;
  };
  std::vector<Car> cars;
  double lead_x;  // [m] rear end of the car ahead in the ego lane
};

struct WaitPlanner::Way
{
  double speed;   // [m/s] the waiting speed
  double gap_in;  // [s]
  double loss;    // [s] until the body is on the line, less what the way driven by then is worth
  const std::string * behind;
};

void WaitPlanner::reset()
{
  speed_.reset();
  last_time_.reset();
  stood_ = 0.0;
  waits_for_gap_ = false;
}

void WaitPlanner::note_stand(const WaitSituation & situation)
{
  const double step = last_time_ ? situation.time - *last_time_ : 0.0;
  if (step < 0.0 || step > max_pause) reset();
  last_time_ = situation.time;
  const bool is_there = waits_for_gap_ && is_at_last_place(situation);
  if (is_there && step > 0.0 && step <= max_pause && situation.ego_speed < stand_speed) {
    stood_ += step;
  }
}

std::vector<WaitPlanner::Moment> WaitPlanner::look_ahead(
  const WaitSituation & situation, const std::map<std::string, FilteredCar> & cars,
  const GapDecisionParameters & gap) const
{
  const auto count = static_cast<std::size_t>(parameters_.horizon / parameters_.step) + 1;
  std::vector<Moment> moments(count);
  for (std::size_t i = 0; i < count; ++i) {
    auto & moment = moments[i];
    moment.time = static_cast<double>(i) * parameters_.step;
    moment.lead_x = std::numeric_limits<double>::max();
    moment.cars.reserve(cars.size());
    for (const auto & [id, car] : cars) {
      const auto moved = i == 0 ? car : later(car, moment.time, situation.lane_width, gap);
      if (std::abs(car.lateral) < situation.lane_width / 2.0 && car.x > 0.0) {
        moment.lead_x = std::min(moment.lead_x, moved.x - moved.length / 2.0);
      }
      moment.cars.push_back({&id, moved});
    }
  }
  return moments;
}

std::optional<WaitPlanner::Way> WaitPlanner::try_speed(
  const double speed, const WaitSituation & situation, const std::vector<Moment> & moments,
  const GapDecisionParameters & gap) const
{
  const auto & p = parameters_;
  Situation at;
  at.phase = Phase::waiting;
  at.lane_width = situation.lane_width;
  at.ego_lateral = situation.ego_lateral;
  at.ego_half_width = situation.ego_half_width;
  double x = 0.0;
  double v = situation.ego_speed;
  const std::string * blocker = nullptr;  // of the moment before
  for (std::size_t i = 0; i < moments.size(); ++i) {
    const auto & moment = moments[i];
    if (i > 0) {
      const double aim = std::clamp(speed, v - p.brake * p.step, v + p.acceleration * p.step);
      const double to_last = std::max(0.0, situation.to_last_place - x);
      const double lead = std::max(x, moment.lead_x - gap.ego_front - p.lead_distance);
      const double before = v;
      v = std::min(aim, std::sqrt(2.0 * p.brake * to_last));
      double next = x + (before + v) / 2.0 * p.step;
      if (next > lead) {
        next = lead;
        v = (next - x) / p.step;
      }
      x = next;
    }
    at.ego_speed = v;
    at.to_line =
      std::max(p.min_to_line, situation.to_line + p.to_line_time * (v - situation.ego_speed));
    // until the body is on the line the ego cannot overtake the car ahead in its own lane
    const auto on_line = static_cast<std::size_t>(decision::time_to_line(at, gap) / p.step);
    const auto & then = moments[std::min(i + on_line, moments.size() - 1)];
    const double room = then.lead_x - gap.ego_front - p.lead_distance - x;
    auto limits = gap;
    limits.ego_max_speed =
      std::clamp(room / std::max(then.time - moment.time, p.step), 0.0, gap.ego_max_speed);
    at.ego_speed = std::min(v, limits.ego_max_speed);
    const double seconds = decision::time_to_line(at, limits);
    const std::string * blocks = nullptr;
    for (const auto & [id, car] : moment.cars) {
      auto seen = car;
      seen.x -= x;
      if (judge_car(seen, at, seconds, limits).blocks) {
        blocks = id;
        break;
      }
    }
    if (blocks == nullptr) {
      const double loss = moment.time + seconds - x / std::max(situation.free_speed, 1.0);
      return Way{speed, moment.time, loss, blocker};
    }
    blocker = blocks;
  }
  return {};
}

double WaitPlanner::slowest(
  const WaitSituation & situation, const std::map<std::string, FilteredCar> & cars,
  const GapDecisionParameters & gap) const
{
  constexpr double near = 30.0;  // [m] a car ahead sets the speed of the lane
  const auto & p = parameters_;
  const double free = std::max(situation.free_speed, p.min_speed);
  double usual = std::min(free, gap.ego_max_speed);
  for (const auto & [id, car] : cars) {
    const bool is_ahead = car.x > 0.0 && car.x < near;
    if (is_ahead && std::abs(car.lateral) < situation.lane_width / 2.0) {
      usual = std::min(usual, car.speed);
    }
  }
  // Who gets slower for a car behind asks it to pass, and it may not have the room for that.
  return std::clamp(std::min(usual, situation.to_last_place / p.run_out_time), p.min_speed, free);
}

WaitPlan WaitPlanner::plan(
  const WaitSituation & now, const std::map<std::string, FilteredCar> & cars,
  const GapDecisionParameters & gap)
{
  const auto & p = parameters_;
  const auto situation = at_place_that_is_left(now);
  note_stand(situation);
  const auto moments = look_ahead(situation, cars, gap);
  const double free = std::max(situation.free_speed, p.min_speed);
  const double slow = slowest(situation, cars, gap);

  std::optional<Way> best;
  const auto consider = [&](const double speed) {
    const auto way = try_speed(speed, situation, moments, gap);
    if (way && (!best || way->loss < best->loss)) best = way;
  };
  for (double speed = free; speed > slow; speed -= p.speed_step) {
    consider(speed);
    if (best && best->gap_in <= 0.0) break;  // nothing is sooner than now
  }
  if (!best || best->gap_in > 0.0) consider(slow);
  const auto kept =
    speed_ ? try_speed(std::clamp(*speed_, slow, free), situation, moments, gap) : std::nullopt;
  if (kept && best && kept->loss < best->loss + p.another_gap) best = kept;

  WaitPlan plan;
  plan.to_stop = situation.to_last_place;
  plan.stops = !situation.goes_on;
  const bool is_here = best && best->gap_in <= 0.0;
  if (situation.goes_on) {
    constexpr double spare = 1.0;  // [s], [m] once decided it is not given up for a little
    const double v = situation.ego_speed;
    const double to_stop = v * v / (2.0 * p.firmest_brake);
    const double more = waits_for_gap_ ? spare : 0.0;
    // Once it has stopped for a gap, a forecast does not end the stand: rolling off beside the car
    // that is to pass, it would keep the gap from opening.
    const bool has_stopped = waits_for_gap_ && is_at_last_place(situation) && v < p.min_speed;
    const bool comes_soon = best && best->gap_in <= p.passer_time + more;
    waits_for_gap_ = (comes_soon || has_stopped) && stood_ < p.max_stand &&
                     to_stop <= situation.to_last_place + more;
    if (!waits_for_gap_ && !is_here) best.reset();
    plan.stops = waits_for_gap_;
  }
  if (is_here) {
    speed_.reset();
    plan.waiting = Waiting::for_go;
    plan.speed = free;
    return plan;
  }
  if (best) {
    speed_ = best->speed;
    plan.waiting = Waiting::for_gap;
    plan.speed = best->speed;
    plan.gap_in = best->gap_in;
    if (best->behind != nullptr) plan.gap_behind = *best->behind;
    return plan;
  }
  speed_.reset();
  const double left = std::max(0.0, situation.to_last_place);
  if (!plan.stops) {
    plan.waiting = Waiting::passing_on;
    plan.speed = std::min(free, std::sqrt(p.pass_speed * p.pass_speed + 2.0 * p.pass_brake * left));
    return plan;
  }
  plan.waiting = Waiting::for_any;
  plan.speed = std::clamp(left / p.run_out_time, p.min_speed, free);
  return plan;
}

double WaitPlanner::speed_at(
  const double distance, const WaitPlan & plan, const WaitSituation & situation) const
{
  const auto & p = parameters_;
  const double v = std::max(0.0, situation.ego_speed);
  const auto braked = [&](const double brake) {
    return std::sqrt(std::max(0.0, v * v - 2.0 * brake * distance));
  };
  const double rolling = std::max(plan.speed, braked(p.brake));
  if (!plan.stops) return rolling;
  const double left = std::max(0.0, plan.to_stop - distance);
  return std::min(rolling, std::max(std::sqrt(2.0 * p.brake * left), braked(p.firmest_brake)));
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
