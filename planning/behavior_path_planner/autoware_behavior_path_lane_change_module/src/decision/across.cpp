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

#include "autoware/behavior_path_lane_change_module/decision/across.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <set>
#include <utility>

namespace autoware::behavior_path_planner::lane_change::decision
{
namespace
{
constexpr double step = 0.25;  // [s]
constexpr double none = 99.0;  // [m/s2] no brake helps

struct Motion
{
  double way{0.0};    // [m]
  double speed{0.0};  // [m/s]
};

/// `seconds` from now; a brake ends at a standstill
Motion moved_on(
  const double speed, const double acceleration, const double acceleration_time,
  const double seconds)
{
  double t = std::min(seconds, acceleration_time);
  if (acceleration * speed < 0.0) t = std::min(t, -speed / acceleration);
  const double then = speed + acceleration * t;
  return {(speed + then) / 2.0 * t + then * (seconds - t), then};
}

/// The time in which a car is beside the robot, and the room between the bodies then.
struct Pass
{
  double begin{0.0};         // [s]
  double end{0.0};           // [s]
  double near_side{0.0};     // [m] across the lanes, its nearest place
  double room_finish{0.0};   // [m] when the robot finishes
};

std::optional<Pass> find_pass(
  const FilteredCar & car, const EgoAcross & ego, const AcrossParameters & p)
{
  constexpr double farthest = std::numeric_limits<double>::max();
  std::optional<Pass> pass;
  for (double t = 0.0; t <= p.horizon; t += step) {
    const auto it = moved_on(car.speed, car.acceleration, p.acceleration_time, t);
    const auto robot = moved_on(ego.speed, ego.acceleration, p.acceleration_time, t);
    const double x = car.x + it.way - robot.way;
    const bool is_beside = x + car.length / 2.0 >= -ego.rear - p.margin &&
                           x - car.length / 2.0 <= ego.front + p.margin;
    if (!is_beside) continue;
    const double lateral = car.lateral + car.lateral_speed * std::min(t, p.side_move_time);
    const double near_side = lateral - car.width / 2.0;
    const double finishing = std::max(ego.lateral, ego.lateral_ahead(robot.way));
    if (!pass) pass = Pass{t, t, farthest, farthest};
    pass->end = t;
    pass->near_side = std::min(pass->near_side, near_side);
    pass->room_finish = std::min(pass->room_finish, near_side - finishing - ego.half_width);
  }
  return pass;
}

/// Where the robot stays while a car passes, and the room between the two then.
struct Stay
{
  double place{0.0};  // [m] across the lanes
  double room{0.0};   // [m]
  bool is_evading{false};
};

/// For a passing car's room the robot goes back, but not out of a lane it has won. Out of that one
/// only when the car would have too little room to pass, no farther than that takes, and when the way
/// is free. For a car that lets it in it does not go back at all.
Stay find_stay(
  const Pass & pass, const bool lets_in, const EgoAcross & ego, const AcrossParameters & p)
{
  const auto way = [&](const double seconds) {
    return moved_on(ego.speed, ego.acceleration, p.acceleration_time, seconds).way;
  };
  const auto stay_at = [&](const double place, const bool firmly) {
    const double farthest = ego.lateral_staying(place, firmly, way(pass.begin), way(pass.end));
    return Stay{place, pass.near_side - ego.half_width - farthest, firmly};
  };
  const auto place_for = [&](const double room) {
    return pass.near_side - room - ego.half_width;
  };
  if (lets_in) return stay_at(std::max(place_for(p.least_room), ego.lateral), false);
  const auto keeps = stay_at(std::max(place_for(p.side_room), ego.keeps), false);
  if (keeps.room >= p.least_room || !ego.evades_to) return keeps;
  const double needed = std::max(place_for(p.least_room), *ego.evades_to);
  const auto evades = stay_at(std::min(keeps.place, needed), true);
  return evades.room > keeps.room ? evades : keeps;
}

/// [m/s2] of somebody `gap` [m] behind who comes closer at `closing` [m/s]
double brake_to_follow(
  const double gap, const double closing, const double reaction_time, const double kept)
{
  if (gap <= 0.0) return none;
  if (closing <= 0.0) return 0.0;
  const double room = gap - kept - closing * reaction_time;
  return room > 0.0 ? closing * closing / (2.0 * room) : none;
}
}  // namespace

bool can_follow_gently(
  const double gap, const double speed, const double ego_speed, const AcrossParameters & p)
{
  return brake_to_follow(gap, speed - ego_speed, p.follower_reaction_time, p.follower_gap) <=
         p.gentle_brake;
}

std::optional<double> speed_to_finish_before(
  const double to_next_change, const double way_to_finish, const double speed)
{
  constexpr double spare = 1.0;  // [m]
  constexpr double least = 1.5;  // [m/s]
  const double room = to_next_change - spare;
  if (room <= 0.0 || way_to_finish <= to_next_change) return {};
  return std::max(least, speed * room / way_to_finish);
}

const char * to_string(const AcrossWhy why)
{
  switch (why) {
    case AcrossWhy::passes:
      return "a car passes beside";
    case AcrossWhy::lets_in:
      return "a car beside lets the robot in";
    case AcrossWhy::passes_closely:
      return "a car would pass too closely";
    case AcrossWhy::presses_in:
      return "a car beside presses in";
    case AcrossWhy::cannot_brake:
      return "a car behind cannot brake in time";
    case AcrossWhy::comes_toward:
      return "a car comes toward the robot";
    case AcrossWhy::none:
      return "";
  }
  return "";
}

AcrossAnswer judge_across(
  const FilteredCar & car, const EgoAcross & ego, const bool is_waited_for,
  const AcrossParameters & p)
{
  const bool is_standing = std::abs(car.speed) < p.standing;
  // The report alone is not enough: the direction of a car that was just found may be the wrong way
  // round. Its places have to say it too, at least half as fast, once they can say anything.
  const bool is_denied = car.place_speed && *car.place_speed > car.speed / 2.0;
  const bool comes_toward = car.speed <= -p.standing && !is_denied;
  const bool is_ahead = car.x - car.length / 2.0 > ego.front + (is_standing ? 0.0 : p.margin);
  if (is_ahead && !comes_toward) return {};  // the change goes on behind it
  // the other direction of the road, on the side the robot leaves
  if (comes_toward && car.lateral + car.width / 2.0 < ego.lateral - ego.half_width) return {};
  if (is_far_and_new(car)) return {};
  // On the side the robot leaves, and it stays there: to finish only makes more room for it. In the
  // target lane that is one that swings around the robot, its body clear of the robot's.
  const double side = std::max(car.lateral, car.lateral + car.lateral_speed * p.side_move_time);
  const double clear = car.in_target_lane ? car.width / 2.0 + ego.half_width : 0.0;
  if (side + clear < ego.lateral) return {};

  const bool is_behind = car.x + car.length / 2.0 < -ego.rear;
  const double room_now = car.lateral - car.width / 2.0 - ego.lateral - ego.half_width;
  // The change is made but for a few centimetres: who drives behind the robot follows it.
  if (ego.is_in_target_lane && is_behind && room_now < 0.0) return {};
  const double gap_behind = -ego.rear - (car.x + car.length / 2.0);
  const double closing = car.speed - ego.speed;
  const double brake =
    comes_toward ? none
                 : brake_to_follow(gap_behind, closing, p.follower_reaction_time, p.follower_gap);
  if (brake <= (is_waited_for ? p.gentle_brake / 2.0 : p.gentle_brake)) return {};

  auto pass = find_pass(car, ego, p);
  bool lets_in = pass && pass->begin <= 0.0 && is_standing;
  if (!pass && is_waited_for && car.acceleration < 0.0) {
    auto lets_go = car;  // of the brake: only that keeps it from passing
    lets_go.acceleration = 0.0;
    pass = find_pass(lets_go, ego, p);
    lets_in = pass.has_value();
  }
  const double wanted = lets_in ? p.least_room : p.side_room;
  if (!pass || pass->room_finish >= wanted) return {};

  AcrossAnswer answer;
  const auto stay = find_stay(*pass, lets_in, ego, p);
  answer.brake = brake;
  answer.room = stay.room;
  // A new car is judged by where it will be. One the robot waits for already is judged by where it
  // is: it is on its way past, and to go back right before that helps nobody.
  const double enough = is_behind ? 0.0 : p.pressing;
  const bool may_stay =
    is_waited_for ? room_now >= enough : answer.room >= (lets_in ? p.least_room : p.enough_room);
  const bool can_pass = !is_waited_for && answer.room >= p.least_room;
  if (!may_stay && !can_pass && brake <= p.follower_brake) return {};  // it follows
  answer.place = stay.place;
  answer.is_evading = stay.is_evading;
  if (may_stay) {
    answer.answer = Answer::stay;
    answer.why = lets_in ? AcrossWhy::lets_in : AcrossWhy::passes;
    return answer;
  }
  const double to_avoid_touch =
    comes_toward ? none : brake_to_follow(gap_behind, closing, p.follower_reaction_time, 0.0);
  answer.answer = Answer::no;
  answer.is_danger = to_avoid_touch > p.hard_brake;
  answer.why = comes_toward ? AcrossWhy::comes_toward
               : can_pass   ? AcrossWhy::passes_closely
               : is_behind  ? AcrossWhy::cannot_brake
                            : AcrossWhy::presses_in;
  return answer;
}

AcrossAnswer Across::ask(
  const std::map<std::string, FilteredCar> & cars, const EgoAcross & ego,
  const AcrossParameters & p)
{
  AcrossAnswer worst;
  std::optional<double> tightest;  // [m] the place that leaves every one of them its room
  bool is_evading = false;
  std::set<std::string> waits_for;
  bool is_danger = false;
  for (const auto & [id, car] : cars) {
    const bool is_past = car.x - car.length / 2.0 > ego.front + p.margin;
    const bool is_waited_for = waits_for_.count(id) > 0 && !is_past;
    auto answer = judge_across(car, ego, is_waited_for, p);
    answer.car = id;
    if (is_waited_for || answer.answer == Answer::stay) waits_for.insert(id);
    is_danger = is_danger || answer.is_danger;
    is_evading = is_evading || answer.is_evading;
    if (answer.place) tightest = std::min(*answer.place, tightest.value_or(*answer.place));
    if (answer.answer == Answer::yes || worst.answer > answer.answer) continue;
    // a no counts more than a stay; then the hardest brake, or the tightest place
    const bool is_worse = answer.answer > worst.answer ||
                          (answer.answer == Answer::no ? answer.brake > worst.brake
                                                       : *answer.place < *worst.place);
    if (is_worse) worst = answer;
  }
  worst.is_danger = is_danger;
  worst.is_evading = is_evading;
  worst.place = tightest;
  waits_for_ = std::move(waits_for);
  return worst;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
