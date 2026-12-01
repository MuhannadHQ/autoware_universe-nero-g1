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

// lcturn 2026-11-29, C1 (capture 29 Nov 17:56 #14 "since its close shoulfd left direct"; design memo /work/ahmed/lcturn/FABLE_C1.md).
// Two switches of behavior_path_planner lane_change, both unset = the car:
//
// NERO_LC_SIGHT_BESIDE=1
//   NERO_LC_SIGHT samples "the target lane behind ego" on EVERY target lanelet (the target lanes run forward_path_length, 300 m,
//   along the route) by ego-frame x alone. Where the route folds back (two right turns: S1's goal street 1024899 runs antiparallel
//   133 m to the right of 2097468; a U-turn: the lane after it runs antiparallel beside ego) those far lanelets have points at
//   ego-frame x in [-60, 0] on the change side: they were sampled as "the lane behind", any object >= 0.9 m tall beside ego hid
//   them ("view behind 0.2 m, hidden by f49a0a00": a kerb object BEYOND the target lane; the perpendicular parked cars the same)
//   and a car driving on them counted as "a seen target-lane car behind: covered". With the switch the trace and the "covered"
//   test use only the target lanelets that begin at or behind ego, and of the lanes leading into the target lane only those
//   whose end is within the trace's reach along the lanes (60 m behind ego's rear + 2 m): a parallel street that joins the
//   target lane through two turns (S1: 5139, 66 m to the right, 178-286 m of way behind ego) is not "the lane behind" either.
//
// NERO_LC_SLOW_CHANGE=<v_min m/s>[,<b m/s2>,<b_max m/s2>,<slack s>,<extra m>,<ratio>,<pass margin m>]
//   A route change (due before the end of ego's lane) whose target lane holds STANDING vehicles. The car drives past them at the
//   lane's speed, the change cannot fit behind the last of them at that speed, and NERO_LC_GIVEUP re-routes (S1: 344 m -> 1187 m).
//   With the switch the module plans the change behind the last standing object that blocks the target lane:
//   - objects: target_lane_leading.stopped (>= NERO_LC_STOPPED_MIN_INTRUSION into the lane, before the lane end). A CAR / TRUCK /
//     BUS / TRAILER that leaves >= vehicle width + 2 x <pass margin> of the target lane free on ego's side is "kerb-parked" (static
//     avoidance passes it inside the lane): the change may END behind it (a comfortable stop room, 1.0 m/s2 + 1.5 m, kept); every
//     other standing object is a blocker: the change's sideways motion starts after its far end (+ rear overhang + 0.8 m);
//   - for a speed v the shortest change of the module is modelled (min prepare duration, the sharpest lateral acceleration, the
//     module's max longitudinal acceleration); v is feasible if that change ends before the lane end (- finish buffer) / before the
//     first kerb-parked car, with <slack> s to spare for the approval (0.3 s once the window is open), and the robot can slow to v
//     at <= <b_max> before the latest start. The highest feasible v from the lane's speed down to <v_min> is the plan;
//   - while a plan exists and the re-route a give-up would cause is expensive (estimated on the routing graph: >= <extra> m longer,
//     >= <ratio> x the way left, or it comes back into ego's road for the same change): the waiting path is capped so the robot is
//     at v where the window opens (braking as late as <b> allows, never more than <b_max>), and NERO_LC_GIVEUP is held;
//   - when no plan is left (the window ran out, or no change fits behind the standing vehicles at any speed >= <v_min>): the
//     give-up as the car (at any speed if the slow change had been engaged on this lane).
//   Nothing in the module's safety checks changes: the change is approved by the same checks as on the car.
//   Defaults: b 0.6, b_max 1.0, slack 3.0, extra 150, ratio 1.5, pass margin 0.3.

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"

#include <autoware/motion_utils/trajectory/path_shift.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <boost/geometry.hpp>

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
using SteadyClock = std::chrono::steady_clock;

bool c1_sight_beside_on()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_LC_SIGHT_BESIDE");
    const bool v = e != nullptr && std::atoi(e) > 0;
    if (v) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_SIGHT_BESIDE] on: NERO_LC_SIGHT traces only the target lanelets that begin at or behind ego and the lanes leading "
        "into the target lane within 60 m of way behind ego");
    }
    return v;
  }();
  return on;
}

struct C1Param
{
  double v_min{-1.0};
  double b{0.6};
  double b_max{1.0};
  double slack_s{3.0};
  double extra_m{150.0};
  double ratio{1.5};
  double pass_margin{0.3};
};
const C1Param & c1_param()
{
  static const C1Param p = [] {
    C1Param r;
    if (const char * e = std::getenv("NERO_LC_SLOW_CHANGE"); e != nullptr && *e != '\0') {
      std::sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf,%lf", &r.v_min, &r.b, &r.b_max, &r.slack_s, &r.extra_m, &r.ratio, &r.pass_margin);
      r.b = std::clamp(r.b, 0.1, 1.0);
      r.b_max = std::clamp(r.b_max, r.b, 1.0);  // never more than a comfortable 1.0 m/s2
      r.slack_s = std::max(0.5, r.slack_s);
      r.pass_margin = std::max(0.0, r.pass_margin);
      if (r.v_min > 0.0) {
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_SLOW_CHANGE] on: a route change behind standing vehicles in the target lane is planned from %.1f m/s up "
          "(brake %.1f, at most %.1f m/s2; slack %.1f s); the give-up is held while such a change fits and the re-route is "
          "expensive (>= %.0f m longer, >= %.1f x, or back into the same road); kerb-parked = leaves vehicle width + 2 x %.2f m",
          r.v_min, r.b, r.b_max, r.slack_s, r.extra_m, r.ratio, r.pass_margin);
      }
    }
    return r;
  }();
  return p;
}

struct C1State
{
  // identity: the lane the change is due on, the route
  lanelet::Id lane{lanelet::InvalId};
  int32_t sec{0};
  uint32_t nanosec{0};
  // this cycle's cache key
  const void * owner{nullptr};
  double c_x{0.0}, c_y{0.0}, c_stamp{-1.0};
  SteadyClock::time_point t_eval{};
  // sticky per lane / route
  double fb_u{std::numeric_limits<double>::infinity()};  // the last blocker's far end, metres before the lane end
  bool seen{false};                                      // a standing target-lane object was seen on this lane
  bool weighed{false};
  bool expensive{false};
  bool loops{false};
  double len_now{0.0}, len_re{0.0};
  bool engaged_ever{false};
  bool open{false};                    // the window behind the last blocker is open (a change started now turns in past it)
  SteadyClock::time_point t_open{};    // since when
  double v_open{0.0};                  // the plan's speed in the open window: never raised again
  // this cycle
  bool applicable{false};
  bool feasible{false};
  bool engaged{false};
  double v_w{0.0}, v_lim{0.0}, d_slow{0.0}, b_use{0.0};
  SteadyClock::time_point last_log{};
  int last_kind{-1};
};
C1State & c1_state(const Direction d)
{
  static std::array<C1State, 2> s;
  return s[d == Direction::LEFT ? 0 : 1];
}

// the way from `from` to the goal on the routing graph [m]: lanelets entered by a lane change are not counted twice
double c1_path_length(
  const lanelet::routing::RoutingGraphPtr & g, const lanelet::routing::LaneletPath & sp)
{
  double len = 0.0;
  for (size_t i = 0; i < sp.size(); ++i) {
    if (i + 1 < sp.size()) {
      const auto rel = g->routingRelation(sp[i], sp[i + 1]);
      if (rel && *rel != lanelet::routing::RelationType::Successor) continue;  // a change to the next: the next one counts
    }
    len += lanelet::utils::getLaneletLength2d(sp[i]);
  }
  return len;
}
}  // namespace

void NormalLaneChange::nero_c1_sight_lanes(lanelet::ConstLanelets & tl) const
{
  if (!c1_sight_beside_on() || !common_data_ptr_ || !common_data_ptr_->is_lanes_available()) {
    return;
  }
  const auto & target = common_data_ptr_->lanes_ptr->target;
  if (target.empty()) {
    return;
  }
  // ego's place along the target lanes (the closest target lanelet is the one beside ego); lanelets that begin more than 2 m
  // ahead of ego's base link hold no point of "the target lane behind ego"
  const double s_ego =
    lanelet::utils::getArcCoordinates(target, common_data_ptr_->get_ego_pose()).length;
  lanelet::ConstLanelets out;
  double s0 = 0.0;
  for (const auto & l : target) {
    if (!out.empty() && s0 > s_ego + 2.0) break;
    out.push_back(l);
    s0 += lanelet::utils::getLaneletLength2d(l);
  }
  const size_t dropped = target.size() - out.size();
  // the lanes leading in: only as far back as the trace reaches ALONG THE LANES (60 m behind ego's rear, + 2 m). A lanelet whose
  // end lies farther back than that on the way into the target lane holds no point of "the target lane behind ego", however
  // near it lies in ego's frame (S1 T2, run 1129-210021: 5139, a street 66 m to the right that reaches 2097468 through two
  // right turns, was sampled at ego-frame (-0.6, -66.0), 237 m of way behind ego, and "hidden" by the kerb objects beside
  // the robot). Each sequence runs from its farthest lanelet to the one that ends where the target lanes begin.
  const double reach = 60.0 + common_data_ptr_->bpp_param_ptr->vehicle_info.rear_overhang_m + 2.0 - s_ego;
  size_t lead_all = 0;
  size_t lead_kept = 0;
  for (const auto & seq : common_data_ptr_->lanes_ptr->preceding_target) {
    lead_all += seq.size();
    double back = 0.0;  // the way from the target lanes' start back to this lanelet's end
    for (auto it = seq.rbegin(); it != seq.rend() && back <= reach; ++it) {
      ++lead_kept;
      if (std::none_of(out.begin(), out.end(), [&](const auto & l) { return l.id() == it->id(); })) out.push_back(*it);
      back += lanelet::utils::getLaneletLength2d(*it);
    }
  }
  if (dropped > 0 || lead_kept < lead_all) {
    static SteadyClock::time_point last{};
    const auto now = SteadyClock::now();
    if (now - last > std::chrono::seconds(5)) {
      last = now;
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_SIGHT_BESIDE] %s: %zu of %zu target lanelets ahead of ego and %zu of %zu lanelets leading in (their end > %.0f m "
        "of way behind the target lanes' start) left out of the view trace; it keeps %zu lanelets",
        direction_ == Direction::LEFT ? "L" : "R", dropped, target.size(), lead_all - lead_kept, lead_all, std::max(0.0, reach),
        out.size());
    }
  }
  tl = std::move(out);
}

void NormalLaneChange::nero_c1_update() const
{
  const auto & p = c1_param();
  if (p.v_min <= 0.0 || direction_ == Direction::NONE) {
    return;
  }
  auto & st = c1_state(direction_);
  const auto now = SteadyClock::now();
  if (
    type_ != LaneChangeModuleType::NORMAL || !common_data_ptr_ || !common_data_ptr_->is_data_available() ||
    !common_data_ptr_->is_lanes_available() || !planner_data_ || !planner_data_->dynamic_object ||
    common_data_ptr_->lanes_ptr->current.empty() || common_data_ptr_->lanes_ptr->target.empty()) {
    if (type_ == LaneChangeModuleType::NORMAL) {
      st.applicable = false;
      st.feasible = false;
      st.engaged = false;
      st.owner = nullptr;
    }
    return;
  }
  const auto & ego = common_data_ptr_->get_ego_pose();
  const double obj_stamp = rclcpp::Time(planner_data_->dynamic_object->header.stamp).seconds();
  if (
    st.owner == this && st.c_x == ego.position.x && st.c_y == ego.position.y && st.c_stamp == obj_stamp &&
    now - st.t_eval < std::chrono::milliseconds(500)) {
    return;  // this cycle's evaluation (the waiting path's cap and the give-up ask in the same cycle)
  }
  const bool prev_engaged = st.engaged && st.owner != nullptr;
  const double prev_v_w = st.v_w;
  st.owner = this;
  st.c_x = ego.position.x;
  st.c_y = ego.position.y;
  st.c_stamp = obj_stamp;
  st.t_eval = now;
  st.applicable = false;
  st.feasible = false;
  st.engaged = false;

  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  const auto & cur = current_lanes.back();
  const auto & rh = common_data_ptr_->route_handler_ptr;
  const auto stamp = getRouteHeader().stamp;
  if (st.lane != cur.id() || st.sec != stamp.sec || st.nanosec != stamp.nanosec) {
    C1State fresh;
    fresh.lane = cur.id();
    fresh.sec = stamp.sec;
    fresh.nanosec = stamp.nanosec;
    fresh.owner = st.owner;
    fresh.c_x = st.c_x;
    fresh.c_y = st.c_y;
    fresh.c_stamp = st.c_stamp;
    fresh.t_eval = st.t_eval;
    st = fresh;
  }
  // a single route change due before the end of ego's lanes (as NERO_LC_GIVEUP / NERO_LC_GIVEUP_DUE)
  lanelet::ConstLanelet next_in_route;
  const bool leaves_route = !rh->isInGoalRouteSection(cur) && !rh->getNextLaneletWithinRoute(cur, &next_in_route);
  if (
    !leaves_route || rh->getLateralIntervalsToPreferredLane(cur, direction_).empty() || nero_two_or_more_due() ||
    nero_keep_right_discretionary()) {
    return;
  }
  const auto & path = common_data_ptr_->current_lanes_path.points;
  if (path.size() < 2) {
    return;
  }
  const auto & td = common_data_ptr_->transient_data;
  const auto & bp = *common_data_ptr_->bpp_param_ptr;
  const auto & tp = lane_change_parameters_->trajectory;
  const double E = td.dist_to_terminal_end;  // ego's base link to the end of its lanes
  if (!(E > 0.0) || E > 1e6) {
    return;
  }

  // the standing objects in the target lane ahead, before the lane end: [rear, front] ahead of ego's base link
  struct Obj
  {
    double rear, front;
    bool passable;
    std::string id;
  };
  std::vector<Obj> objs;
  const double need_free = bp.vehicle_width + 2.0 * p.pass_margin;
  for (const auto & o : filtered_objects_.target_lane_leading.stopped) {
    Obj q{std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(), false, ""};
    // the object's extent along ego's lanes: its centre's arc length (dist_from_ego, measured once by filter_objects on this
    // path) + its corners projected on the path's direction there (one nearest-point search per object, no arc length per corner)
    {
      const size_t idx = autoware::motion_utils::findNearestIndex(path, o.initial_pose.position);
      const size_t i0 = idx + 1 < path.size() ? idx : idx - 1;
      const auto & pa = path.at(i0).point.pose.position;
      const auto & pb = path.at(i0 + 1).point.pose.position;
      const double seg = std::hypot(pb.x - pa.x, pb.y - pa.y);
      if (seg < 1e-6) continue;
      const double ux = (pb.x - pa.x) / seg, uy = (pb.y - pa.y) / seg;
      for (const auto & v : o.initial_polygon.outer()) {
        const double s = o.dist_from_ego + (v.x() - o.initial_pose.position.x) * ux + (v.y() - o.initial_pose.position.y) * uy;
        q.rear = std::min(q.rear, s);
        q.front = std::max(q.front, s);
      }
    }
    if (!(q.rear < E) || q.front < q.rear) continue;
    q.id = autoware_utils::to_hex_string(o.uuid).substr(0, 8);
    // kerb-parked: a four-wheeler wholly outside ego's lanes that leaves the robot's width + margins free on ego's side
    const auto label = o.classification.label;
    using autoware_perception_msgs::msg::ObjectClassification;
    const bool four_wheeler = label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
                              label == ObjectClassification::BUS || label == ObjectClassification::TRAILER;
    lanelet::ConstLanelet tll;
    if (
      p.pass_margin > 0.0 && four_wheeler &&
      boost::geometry::disjoint(o.initial_polygon, common_data_ptr_->lanes_polygon_ptr->current) &&
      lanelet::utils::query::getClosestLanelet(target_lanes, o.initial_pose, &tll)) {
      const auto bound = direction_ == Direction::RIGHT ? tll.leftBound2d() : tll.rightBound2d();
      const auto bls = bound.basicLineString();
      double free = std::numeric_limits<double>::infinity();
      for (const auto & v : o.initial_polygon.outer()) {
        free = std::min(free, static_cast<double>(boost::geometry::distance(lanelet::BasicPoint2d(v.x(), v.y()), bls)));
      }
      q.passable = free >= need_free;
    }
    objs.push_back(q);
  }
  std::sort(objs.begin(), objs.end(), [](const Obj & a, const Obj & b) { return a.rear < b.rear; });
  double fb_now = -std::numeric_limits<double>::infinity();
  std::string fb_id;
  for (const auto & q : objs) {
    if (!q.passable && q.front > fb_now) {
      fb_now = q.front;
      fb_id = q.id;
    }
  }
  if (!objs.empty()) st.seen = true;
  if (std::isfinite(fb_now)) st.fb_u = std::min(st.fb_u, E - fb_now);
  if (!st.seen) {
    return;  // no standing vehicle in the target lane: the car
  }
  st.applicable = true;

  // the module's shortest change from speed v: prepare [m], lane changing [m], the speed at its end
  const double v0 = std::max(0.0, getEgoVelocity());
  const double v_lc_min = tp.min_lane_changing_velocity;
  const double v_lim = std::max({v0, v_lc_min, std::min(td.current_path_velocity, bp.max_vel)});
  const double t_p = std::max(0.5, tp.min_prepare_duration);
  const double a_lc = std::clamp(tp.max_longitudinal_acc, 0.0, 1.0);
  const double shift = std::max(0.5, std::abs(td.target_lanes_ego_arc.distance));
  const auto model = [&](const double v, double & prep, double & L, double & v_end) {
    const double v_p = std::clamp(v + a_lc * t_p, v_lc_min, v_lim);
    const double lat_acc = tp.lat_acc_map.find(v_p).second;
    const double T = autoware::motion_utils::calc_shift_time_from_jerk(shift, tp.lateral_jerk, lat_acc);
    v_end = std::min(v_p + a_lc * T, v_lim);
    prep = 0.5 * (v + v_p) * t_p;
    L = 0.5 * (v_p + v_end) * T;
  };
  constexpr double clear = 0.8;      // past a blocker's far end (NERO_LC_PASSED_CLEAR on the car)
  constexpr double b_stop = 1.0;     // the comfortable stop behind a kerb-parked car after the change
  constexpr double stop_gap = 1.5;
  const double finish_buf = lane_change_parameters_->lane_change_finish_judge_buffer;
  // the plan for a blocker far end fb (ahead of ego; -inf: none) and the first kerb-parked rear after it
  struct Plan
  {
    bool ok{false};
    bool open{false};
    double v{0.0}, e_min{0.0}, e_max{0.0}, prep{0.0}, L{0.0};
    double need_at_vmin{0.0}, room_at_vmin{0.0};
  };
  const auto plan_for = [&](const double fb, const double r_pass) {
    Plan best;
    for (double v = v_lim;; v -= 0.25) {
      const bool last = v <= p.v_min + 1e-6;
      if (last) v = std::min(p.v_min, v_lim);
      double prep = 0.0, L = 0.0, v_end = 0.0;
      model(v, prep, L, v_end);
      const double e_ego = prep + L;                                              // the change started now
      const double e_blk = std::isfinite(fb) ? fb + bp.base_link2rear + clear + L : -1e9;  // sideways only past the blocker
      const double e_min = std::max(e_ego, e_blk);
      double e_max = E - finish_buf;
      if (std::isfinite(r_pass)) {
        e_max = std::min(e_max, r_pass - bp.base_link2front - (v_end * v_end / (2.0 * b_stop) + stop_gap));
      }
      const double slack = (e_ego >= e_blk ? 0.3 : p.slack_s) * v;  // the window is open: only the approval's last cycles
      const double d_latest = std::max(0.0, e_max - L - prep);
      const double v_hi = std::max(v0, v);
      const bool reach = (v_hi * v_hi - v * v) / (2.0 * p.b_max) <= d_latest + 1e-6;
      if (e_max - e_min >= slack && reach) {
        best.ok = true;
        best.open = e_ego >= e_blk;
        best.v = v;
        best.e_min = e_min;
        best.e_max = e_max;
        best.prep = prep;
        best.L = L;
        return best;
      }
      if (last) {
        best.need_at_vmin = (e_min - (std::isfinite(fb) ? fb : 0.0)) + slack;
        best.room_at_vmin = e_max - (std::isfinite(fb) ? fb : 0.0);
        return best;
      }
    }
  };
  double fb = std::isfinite(st.fb_u) ? E - st.fb_u : -std::numeric_limits<double>::infinity();
  Plan plan;
  std::string pass_id;
  double r_pass = std::numeric_limits<double>::infinity();
  for (int guard = 0; guard < 8; ++guard) {
    r_pass = std::numeric_limits<double>::infinity();
    pass_id.clear();
    for (const auto & q : objs) {
      if (!q.passable) continue;
      if (std::isfinite(fb) && q.rear < fb) {  // reaches back beside / before the blocker: part of the blocked stretch
        if (q.front > fb) {
          fb = q.front;
          fb_id = q.id;
        }
        continue;
      }
      if (q.rear < r_pass) {
        r_pass = q.rear;
        pass_id = q.id;
      }
    }
    plan = plan_for(fb, r_pass);
    if (plan.ok || !std::isfinite(r_pass)) break;
    // no change fits behind this kerb-parked car: the change comes after it (it is passed in ego's lane as a blocker is)
    for (const auto & q : objs) {
      if (q.passable && q.rear == r_pass) {
        fb = std::max(std::isfinite(fb) ? fb : q.front, q.front);
        fb_id = q.id;
      }
    }
  }

  // the re-route a give-up would cause, weighed once per lane and route on the routing graph
  if (!st.weighed) {
    st.weighed = true;
    st.expensive = false;
    lanelet::ConstLanelet goal_ll;
    const auto g = rh->getRoutingGraphPtr();
    lanelet::ConstLanelet t0;
    if (g && rh->getGoalLanelet(&goal_ll) && lanelet::utils::query::getClosestLanelet(target_lanes, ego, &t0)) {
      const double goal_rest = lanelet::utils::getLaneletLength2d(goal_ll) -
                               lanelet::utils::getArcCoordinates({goal_ll}, rh->getGoalPose()).length;
      const auto sp_now = g->shortestPath(t0, goal_ll, 0);
      if (sp_now) {
        st.len_now = c1_path_length(g, *sp_now) - lanelet::utils::getArcCoordinates({t0}, ego).length - goal_rest;
        lanelet::ConstLanelets nb{cur};
        for (const auto & l : g->besides(cur)) nb.push_back(l);
        for (const auto & l : g->adjacentLefts(cur)) nb.push_back(l);
        for (const auto & l : g->adjacentRights(cur)) nb.push_back(l);
        double best_len = std::numeric_limits<double>::infinity();
        bool best_loops = false;
        for (const auto & n : rh->getNextLanelets(cur)) {
          const auto sp = g->shortestPath(n, goal_ll, 0);
          if (!sp) continue;
          const double len = E + c1_path_length(g, *sp) - goal_rest;
          if (len < best_len) {
            best_len = len;
            best_loops = std::any_of(sp->begin(), sp->end(), [&](const auto & l) {
              return std::any_of(nb.begin(), nb.end(), [&](const auto & b) { return b.id() == l.id(); });
            });
          }
        }
        st.len_re = best_len;
        st.loops = best_loops;
        st.expensive = !std::isfinite(best_len) || best_loops || best_len - st.len_now >= p.extra_m ||
                       best_len >= p.ratio * std::max(1.0, st.len_now);
      }
    }
  }

  st.feasible = plan.ok;
  st.v_lim = v_lim;
  // engaged (the cap, the give-up held) only for a blocker: while it is still to be passed, and for <slack> s after the window
  // behind it opened (the approval's time). A change still held after that is held by something else (moving cars, the view):
  // the car's give-up decides, as it does where no blocker stood (a stream in the target lane is never waited for here).
  const bool has_blocker = std::isfinite(st.fb_u);
  if (plan.ok && plan.open && has_blocker) {
    if (!st.open) {
      st.t_open = now;
      st.v_open = prev_engaged ? std::min(prev_v_w, plan.v) : plan.v;
    }
    st.open = true;
  } else {
    st.open = false;  // no plan, or a blocker (a new one) is still to be passed
  }
  const bool window_timed_out =
    st.open && std::chrono::duration<double>(now - st.t_open).count() > p.slack_s;
  st.engaged = plan.ok && st.expensive && has_blocker && !window_timed_out;
  if (plan.ok) {
    // in the open window the speed is not raised again (a faster robot needs a longer change: the window would be used up)
    if (st.open) st.v_open = std::min(st.v_open, plan.v);
    st.v_w = st.open ? st.v_open : plan.v;
    st.d_slow = std::max(0.0, plan.e_min - plan.L - plan.prep);  // where the earliest change starts
    const double b_need = (v0 * v0 - st.v_w * st.v_w) / (2.0 * std::max(st.d_slow, 0.1));
    st.b_use = std::clamp(b_need, p.b, p.b_max);
    if (st.engaged) st.engaged_ever = true;
  }

  // log: once a second, and at once when the verdict changes
  const int kind = !plan.ok ? 0 : (!st.engaged ? 1 : (st.v_w < v_lim - 0.2 ? 3 : 2));
  if (kind != st.last_kind || (kind != 1 && now - st.last_log > std::chrono::seconds(1))) {
    st.last_kind = kind;
    st.last_log = now;
    char objs_s[160];
    std::snprintf(
      objs_s, sizeof(objs_s), "%zu standing ahead; last blocker %s ends %.1f m ahead (%.1f m before the lane end); kerb-parked %s rear %.1f m",
      objs.size(), fb_id.empty() ? "-" : fb_id.c_str(), std::isfinite(fb) ? fb : 0.0, std::isfinite(fb) ? E - fb : E,
      pass_id.empty() ? "-" : pass_id.c_str(), std::isfinite(r_pass) ? r_pass : 0.0);
    char route_s[120];
    std::snprintf(
      route_s, sizeof(route_s), "re-route est %.0f m vs %.0f m now%s: %s", st.len_re, st.len_now,
      st.loops ? ", back into this road" : "", st.expensive ? "expensive" : "cheap");
    const char * dir = direction_ == Direction::LEFT ? "L" : "R";
    if (kind == 0) {
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_SLOW_CHANGE] %s into %ld: no change fits behind the standing vehicles (lane ends in %.1f m; %s; room %.1f m < "
        "need %.1f m at %.1f m/s) | %s | %s",
        dir, target_lanes.front().id(), E, objs_s, plan.room_at_vmin, plan.need_at_vmin, p.v_min, route_s,
        st.engaged_ever ? "the slow change is over: give-up as the car, at any speed" : "the car's give-up");
    } else {
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_SLOW_CHANGE] %s into %ld: change at %.2f m/s (lane speed %.2f, now %.2f) ending %.1f..%.1f m ahead (lane ends in "
        "%.1f m; %s) | %s | %s",
        dir, target_lanes.front().id(), st.v_w, v_lim, v0, plan.e_min, plan.e_max, E, objs_s, route_s,
        kind == 1 ? (!st.expensive ? "not engaged: the re-route is cheap (the car's give-up)"
                                   : (!has_blocker ? "not engaged: no blocker, only kerb-parked (the car)"
                                                   : "the window has been open longer than the slack: the car's give-up"))
                  : (kind == 3 ? "ENGAGED: slowing for it, give-up held" : "ENGAGED: fits at the lane's speed, give-up held"));
    }
  }
}

bool NormalLaneChange::nero_c1_slow_cap(double & v_w, double & d_slow, double & b, double & b_max) const
{
  const auto & p = c1_param();
  if (p.v_min <= 0.0 || direction_ == Direction::NONE || type_ != LaneChangeModuleType::NORMAL) {
    return false;
  }
  nero_c1_update();
  const auto & st = c1_state(direction_);
  if (st.owner != this || !st.applicable || !st.engaged || status_.is_safe) {
    return false;
  }
  if (st.v_w >= st.v_lim - 0.2) {
    return false;  // fits at the lane's speed
  }
  v_w = st.v_w;
  d_slow = st.d_slow;
  b = st.b_use;
  b_max = p.b_max;
  return true;
}

int NormalLaneChange::nero_c1_giveup_gate() const
{
  const auto & p = c1_param();
  if (p.v_min <= 0.0 || direction_ == Direction::NONE || type_ != LaneChangeModuleType::NORMAL) {
    return 0;
  }
  nero_c1_update();
  const auto & st = c1_state(direction_);
  if (st.owner != this) {
    return 0;
  }
  if (st.applicable && st.engaged) {
    return 1;  // a change behind the standing vehicles still fits: no give-up
  }
  return st.engaged_ever ? 2 : 0;  // the slow change is over: the give-up at any speed / the car
}
}  // namespace autoware::behavior_path_planner
