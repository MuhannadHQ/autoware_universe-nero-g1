// Copyright 2020 Tier IV, Inc.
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

/*
 * Copyright 2015-2019 Autoware Foundation. All rights reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "autoware/freespace_planner/freespace_planner_node.hpp"

#include "autoware/freespace_planner/ends_with_pull_in.hpp"
#include "autoware/freespace_planner/people.hpp"
#include "autoware/freespace_planner/utils.hpp"
#include "autoware/freespace_planning_algorithms/abstract_algorithm.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/geometry/pose_deviation.hpp>
#include <autoware_utils/math/normalization.hpp>  // NERO_FREESPACE_ONE_MOVE
#include <autoware_utils/math/unit_conversion.hpp>  // NERO_FREESPACE_ONE_MOVE
#include <autoware_utils/system/stop_watch.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>  // NERO_FREESPACE_EXIT
#include <autoware_lanelet2_extension/utility/query.hpp>               // NERO_FREESPACE_EXIT
#include <autoware_lanelet2_extension/utility/utilities.hpp>           // NERO_FREESPACE_EXIT
#include <boost/geometry/algorithms/within.hpp>                        // NERO_FREESPACE_EXIT
#include <lanelet2_core/geometry/Lanelet.h>                            // NERO_FREESPACE_EXIT
#include <lanelet2_core/geometry/LaneletMap.h>                         // NERO_FREESPACE_EXIT
#include <lanelet2_core/geometry/Polygon.h>                            // NERO_FREESPACE_EXIT

#include <tf2/utils.h>

#include <algorithm>
#include <array>
#include <chrono>  // NERO_FREESPACE_SEARCH_HOLD
#include <cmath>
#include <cstdio>  // NERO_FREESPACE_ONE_MOVE
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::freespace_planner
{
namespace
{
// NERO_FREESPACE_STRAIGHT_IN=<m> (nero, 2026-10-24): drive the last metres into the goal straight
// along the goal's heading. The controller stops 0.2-0.3 m short of a stop point (pid smooth stop
// from 0.5 m) and A* may reach the goal on a curve or an S (its goal tolerance is +-3 deg / +-0.25
// m); in the parking sims that left the vehicle 5-21 deg crooked in the spot. With the switch, A*
// plans to the pose d m out of the spot (in front of it for a back-in, behind it for a nose-in: the
// side the upstream plan arrives from) for d = <m>, 0.75 <m>, 0.5 <m>, 0.33 <m> (a short street
// leaves room only for a short straight piece), and a straight piece on the goal's axis is appended
// (collision-checked). The first d whose plan keeps the final direction and has no more direction
// changes than the upstream plan is used; if none, the upstream plan. Unset = upstream.
double nero_straight_in_m()
{
  const char * v = std::getenv("NERO_FREESPACE_STRAIGHT_IN");
  return v ? std::max(0.0, std::atof(v)) : 0.0;
}

// NERO_FREESPACE_STRAIGHT_IN=<m>,<over m> (izpark-14 2026-12-17): the straight piece is planned <over> m past the goal
// along its axis when that stretch is free too (the same rule as NERO_FREESPACE_ONE_MOVE's 7th value): the controller
// stops 0.2-0.36 m short of a segment's end, so a piece ending ON the goal parked 0.28-0.32 m short (sim n1_block5 x3:
// every park that went round a block, A* + this piece). No 2nd field = the piece ends on the goal (as before).
double nero_straight_in_over_m()
{
  static const double over = [] {
    const char * v = std::getenv("NERO_FREESPACE_STRAIGHT_IN");
    const char * c = v ? std::strchr(v, ',') : nullptr;
    return c ? std::clamp(std::atof(c + 1), 0.0, 0.5) : 0.0;
  }();
  return over;
}

size_t nero_direction_changes(const autoware::freespace_planning_algorithms::PlannerWaypoints & w)
{
  size_t n = 0;
  for (size_t i = 1; i < w.waypoints.size(); ++i) {
    n += w.waypoints.at(i).is_back != w.waypoints.at(i - 1).is_back;
  }
  return n;
}

// NERO_FREESPACE_STRAIGHT_IN_STOP=1 (nero, 2026-10-24, with NERO_FREESPACE_STRAIGHT_IN): end the
// segment before the straight piece just inside it, so the vehicle stops where the straight piece
// begins and then drives a partial trajectory that is only straight. The MPC computes the
// feed-forward curvature over +-1.5 m (curvature_smoothing_num_ref_steer 15 at 0.1 m), longer than
// the straight piece: on one segment it kept steering through the whole straight piece and the
// vehicle stopped 2.4-5.7 deg off the spot's heading (parking sims at the real place, 2026-10-24,
// lateral diagnostic). On a straight-only segment the feed-forward is zero. Unset = one segment.
bool nero_straight_in_stop()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_FREESPACE_STRAIGHT_IN_STOP");
    return v && std::atoi(v) == 1;
  }();
  return on;
}

// NERO_FREESPACE_STRAIGHT_FWD_MIN_M=<m> (nero, pull-out 2026-10-24, with NERO_FREESPACE_STRAIGHT_IN_STOP): a
// forward straight segment starts early enough to be at least <m> long. The MPC treats a standing vehicle with a
// zero target speed within 1 m ahead as stopped and then never reports the steering converged, and the PID waits
// for that before it departs: a forward straight segment of <= 1 m never started (pull-out sim at the real place:
// 0.92 m, the robot stood 1.2 m short of the step-out pose for good; upstream main has the same MPC check). A
// reversing segment is not affected (the MPC takes the minimum of its negative speeds). Unset = the cut 2 points
// into the straight piece in both directions.
double nero_straight_fwd_min_m()
{
  static const double m = [] {
    const char * v = std::getenv("NERO_FREESPACE_STRAIGHT_FWD_MIN_M");
    return v ? std::max(0.0, std::atof(v)) : 0.0;
  }();
  return m;
}

// where the straight piece's own segment begins: 2 points into it, earlier for a short forward one (above)
size_t nero_straight_cut(const autoware_planning_msgs::msg::Trajectory & traj, const size_t straight_from)
{
  size_t cut = straight_from + 2;
  if (nero_straight_fwd_min_m() <= 0.0 || cut >= traj.points.size()) return cut;
  if (traj.points.at(straight_from).longitudinal_velocity_mps <= 0.0) return cut;
  while (cut > 1 && autoware::motion_utils::calcSignedArcLength(traj.points, cut, traj.points.size() - 1) <
                      nero_straight_fwd_min_m()) {
    --cut;
  }
  return cut;
}

// NERO_FREESPACE_STRAIGHT_IN_WAIT_S=<s> (nero, 2026-10-24, with NERO_FREESPACE_STRAIGHT_IN): when
// the straight approach is only blocked (a pose before the goal or the straight piece is occupied,
// e.g. by a person still walking off) and not impossible, wait and re-plan up to <s> seconds
// instead of taking the A* plan without the straight piece (after a wait for a person the vehicle
// ended 4-12 deg crooked, parking sims 2026-10-24). Unset = no wait.
double nero_straight_in_wait_s()
{
  const char * v = std::getenv("NERO_FREESPACE_STRAIGHT_IN_WAIT_S");
  return v ? std::clamp(std::atof(v), 0.0, 60.0) : 0.0;
}

// NERO_FREESPACE_REPARK_DEG=<deg> (nero, 2026-10-24; upstream autoware_universe #11170's
// re-parking idea): when the vehicle has finished but stands more than <deg> off the heading of the
// pose it planned to, plan once more from there: to the pose before the goal in any direction, then
// the straight piece (NERO_FREESPACE_STRAIGHT_IN) into the goal. One attempt. Unset = upstream.
double nero_repark_deg()
{
  const char * v = std::getenv("NERO_FREESPACE_REPARK_DEG");
  return v ? std::clamp(std::atof(v), 0.0, 45.0) : 0.0;
}

// NERO_FREESPACE_PREDICTED_HOLD_S=<s> (nero, 2026-10-24): in Parking only things already on the
// path stop the vehicle (costmap). Before it starts a partial trajectory (standing), the vehicle
// now also waits while a moving road user (>= 0.5 m/s, any class) on its predicted path within <s>
// seconds (footprint + 0.3 m, as costmap_generator expands objects) would overlap the partial
// trajectory's footprints (+ half of vehicle_shape_margin_m) and the vehicle's current footprint is
// clear of it: it never starts a move into an approaching car's or person's way; when it is already
// in the way, it goes on (moving out). Once moving it finishes the segment; the costmap check still
// stops it for anything on the path. Parking sims 2026-10-24: the nose swung into lane 42942 in
// front of an oncoming car, whose driver had to stop. Unset = upstream (no subscription).
double nero_predicted_hold_s()
{
  const char * v = std::getenv("NERO_FREESPACE_PREDICTED_HOLD_S");
  return v ? std::clamp(std::atof(v), 0.0, 10.0) : 0.0;
}

// NERO_FREESPACE_PREDICTED_HOLD_S=<s>,<m/s> (izpark-14 2026-12-17): for road users slower than <m/s> (people, slow
// cyclists) the hold also looks through the following segments in the SAME gear (NERO_FREESPACE_ONE_MOVE's split: the final
// straight into the spot is its own segment after the arc), not only the current one. Before, a person about to cross behind
// the spot was judged only once the final straight began (sim c14_south_pt35: "holding ... 1.8 m away ... within 0.0 s", the
// robot still reversing at 0.65 m/s, 1.14 m at 0.24 m/s). Faster road users keep the current segment: with them in the
// look-ahead the robot waited in the arc for cars that would pass its nose during the final straight (pt30: 8.8 s for a car
// 54 m away, 31 s instead of 20). Only earlier holds, never fewer. No 2nd field = the current segment for all (as before).
double nero_predicted_hold_ahead_mps()
{
  static const double s = [] {
    const char * v = std::getenv("NERO_FREESPACE_PREDICTED_HOLD_S");
    const char * c = v ? std::strchr(v, ',') : nullptr;
    return c ? std::clamp(std::atof(c + 1), 0.0, 10.0) : 0.0;
  }();
  return s;
}

// NERO_FREESPACE_PREDICTED_HOLD_MOVING=1 (nero, pull-out 2026-10-24, with NERO_FREESPACE_PREDICTED_HOLD_S): the hold
// also while moving: the vehicle stops before its footprint enters a moving road user's way (not in it yet) and waits
// as when standing; once in that way it goes on. Pulling out of the parking spot the view up the lane opens only
// after the move started (a parked car beside the spot): a car on the lane first seen 29 m away at 3.4 s, the robot
// went on into its way (sim: a never-slowing driver hit it at 9.2 s). Unset = the check only before a segment.
bool nero_predicted_hold_moving()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_FREESPACE_PREDICTED_HOLD_MOVING");
    return v && std::atoi(v) == 1;
  }();
  return on;
}

// NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S=<s> (izpark-8 2026-12-13, with NERO_FREESPACE_PREDICTED_HOLD_S): a hold for a
// road user ends only after <s> seconds in a row with no road user holding the vehicle. Without it the hold flickered
// (n2 12-13: holding / clear 8 times in 13 s as a car came up the far lane at 8 m/s, 35 -> 0 m: the robot crept on in
// 0.3-0.5 m pulses, its nose sweeping into that car's lane; n3: the swing started, stopped, started, stopped). Only
// ever holds longer. Unset = released the cycle the check clears.
double nero_predicted_hold_release_s()
{
  static const double s = [] {
    const char * v = std::getenv("NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S");
    return v ? std::clamp(std::atof(v), 0.0, 5.0) : 0.0;
  }();
  return s;
}

// NERO_FREESPACE_FINISH_SHORT=<m> (izpark-8 2026-12-13, with NERO_FREESPACE_MIN_SEGMENT): a hold stopped the vehicle in
// its LAST move, a straight reverse into the goal, with the rest too short for the controller to start (< 0.6 m) while
// the vehicle is still more than <m> short of the goal: the straight runs on behind its end (its swept area free on
// the costmap) to 0.75 m from the vehicle, once, so the controller starts it and stops at the goal (the plan already
// ends 0.25 m past the goal for its short stop). n2 12-13: held 0.6 m before the end for a car passing the nose, then
// "too short to start" -> planned again -> PARKED_BOX accepted 0.33 m short. Unset = planned again from there.
double nero_finish_short_m()
{
  static const double m = [] {
    const char * v = std::getenv("NERO_FREESPACE_FINISH_SHORT");
    return v ? std::clamp(std::atof(v), 0.0, 1.0) : 0.0;
  }();
  return m;
}

using NeroQuad = std::array<std::array<double, 2>, 4>;

NeroQuad nero_quad(
  const geometry_msgs::msg::Pose & p, const double front, const double rear, const double half_w)
{
  const double yaw = tf2::getYaw(p.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  NeroQuad q;
  const double corners[4][2] = {{front, half_w}, {-rear, half_w}, {-rear, -half_w}, {front, -half_w}};
  for (int i = 0; i < 4; ++i) {
    q[i] = {
      p.position.x + c * corners[i][0] - s * corners[i][1],
      p.position.y + s * corners[i][0] + c * corners[i][1]};
  }
  return q;
}

bool nero_overlap(const NeroQuad & a, const NeroQuad & b)
{
  for (const NeroQuad * q : {&a, &b}) {
    for (int i = 0; i < 4; ++i) {
      const auto & p0 = (*q)[i];
      const auto & p1 = (*q)[(i + 1) % 4];
      const double nx = p1[1] - p0[1];
      const double ny = p0[0] - p1[0];
      double a_min = 1e18, a_max = -1e18, b_min = 1e18, b_max = -1e18;
      for (int k = 0; k < 4; ++k) {
        const double pa = a[k][0] * nx + a[k][1] * ny;
        const double pb = b[k][0] * nx + b[k][1] * ny;
        a_min = std::min(a_min, pa);
        a_max = std::max(a_max, pa);
        b_min = std::min(b_min, pb);
        b_max = std::max(b_max, pb);
      }
      if (a_max < b_min || b_max < a_min) return false;
    }
  }
  return true;
}

bool nero_inside(const NeroQuad & q, const double x, const double y)
{
  bool pos = false;
  bool neg = false;
  for (int i = 0; i < 4; ++i) {
    const auto & a = q[i];
    const auto & b = q[(i + 1) % 4];
    const double cross = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]);
    pos = pos || cross > 0.0;
    neg = neg || cross < 0.0;
  }
  return !(pos && neg);
}

// how deep the vehicle at p is in a road user's way: its footprint's sample points (9 x 5) inside any of the quads
int nero_depth(
  const geometry_msgs::msg::Pose & p, const double front, const double rear, const double half_w,
  const std::vector<NeroQuad> & way)
{
  const double yaw = tf2::getYaw(p.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  int n = 0;
  for (int i = 0; i < 9; ++i) {
    const double u = -rear + (front + rear) * i / 8.0;
    for (int j = 0; j < 5; ++j) {
      const double v = -half_w + 2.0 * half_w * j / 4.0;
      const double x = p.position.x + c * u - s * v;
      const double y = p.position.y + s * u + c * v;
      n += std::any_of(way.begin(), way.end(), [&](const NeroQuad & q) { return nero_inside(q, x, y); });
    }
  }
  return n;
}

// NERO_FREESPACE_HALF_CELL=1 (nero, 2026-10-24): A* takes cell i of its map as centred at i * res
// (pose2index rounds, index2pose = i * res), an OccupancyGrid cell i spans [i * res, (i + 1) * res)
// from the origin. So A* saw every occupied cell half a cell (0.15 m) towards -x and -y: backing
// towards -x its footprint with margin was accepted 0.075 m inside an occupied cell, driving
// forwards towards +x it stopped 0.175 m short of one (tools/plan_check.py, 2026-10-24). With the
// switch, A* gets the grid with its origin moved half a cell along the grid's axes, so its rounding
// picks the cell a point lies in. Unset = upstream.
bool nero_half_cell()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_FREESPACE_HALF_CELL");
    return v && std::atoi(v) == 1;
  }();
  return on;
}

nav_msgs::msg::OccupancyGrid nero_half_cell_grid(const nav_msgs::msg::OccupancyGrid & grid)
{
  auto out = grid;
  const double h = grid.info.resolution / 2.0;
  const double yaw = tf2::getYaw(grid.info.origin.orientation);
  out.info.origin.position.x += h * std::cos(yaw) - h * std::sin(yaw);
  out.info.origin.position.y += h * std::sin(yaw) + h * std::cos(yaw);
  return out;
}

// NERO_FREESPACE_SEARCH_HOLD=<s> (nero, izpark-11 2026-12-14): a parking search (A* up to time_limit, then the straight-in
// tries up to their 0.4 s budget) runs inside the planner's 10 Hz timer, and nothing goes out on the trajectory topic until
// it returns. On the car 12-14 14:45:53-14:46:11 each failed HA* search took its whole 500 ms: ~0.5 s with no trajectory
// every 1-2 s -> topic_state_monitor_scenario_planning_trajectory rate WARN -> 3 MRM emergency stops while standing. With
// the switch a second timer in its own callback group (the parking container is multi-threaded) publishes the STOP
// trajectory of the moment the search began (the pose the robot holds, or with NERO_FREESPACE_ROLL_IN the stop ahead) every
// 0.1 s once a search has run <s> s, until it returns. A stop is all it ever sends. Unset = upstream (silent during a search).
double nero_search_hold_s()
{
  static const double s = [] {
    const char * v = std::getenv("NERO_FREESPACE_SEARCH_HOLD");
    if (!v || !*v) return 0.0;
    const double x = std::atof(v);
    return (x > 0.0 && x <= 1.0) ? x : 0.0;
  }();
  return s;
}
// NERO_FREESPACE_KEEP_PLAN=<s> (izpark-13, Ahmed 12-16: "keep the plan, keep checking"): something on the remaining path
// stops the robot at once as upstream does, but the plan is KEPT and checked again every cycle: clear again = it goes on
// with it; still blocked after <s> s standing = a search for another way from where it stands, the kept plan staying until
// one is found, again every <s> s, never giving up. Upstream drops the plan at the first blocked cycle (reset()) and plans
// anew only once stopped (car 12-14 18:55 N, 12-15 14:33 N, 12-15 15:08 S, 12-16 12:38 N: one blocked frame - a dust
// puff, a stray point - threw the swing away). Unset / 0 = upstream.
double nero_keep_plan_s()
{
  static const double s = [] {
    const char * v = std::getenv("NERO_FREESPACE_KEEP_PLAN");
    if (!v || !*v) return 0.0;
    const double x = std::atof(v);
    return (x > 0.0 && x <= 30.0) ? x : 0.0;
  }();
  return s;
}
// NERO_FREESPACE_SEARCH_HOLD_TEST=<n> (research only, izpark-11): the first <n> searches are forced to fail after waiting
// time_limit (a failing HA* search on the car), with or without the hold, so it can be tested in the planning sim. Never
// on the car.
int nero_search_hold_test_n()
{
  static const int n = [] {
    const char * v = std::getenv("NERO_FREESPACE_SEARCH_HOLD_TEST");
    return (v && *v) ? std::max(0, std::atoi(v)) : 0;
  }();
  return n;
}

// NERO_FREESPACE_GOAL_SLIDE_M=<m> (nero, 2026-10-24): when the goal itself is blocked (A* would
// throw "Invalid start or goal pose" and the vehicle would stand on the lane, retrying), plan to
// the deepest free pose on the goal's axis, moved in 5 cm steps up to <m> towards the side the
// vehicle is on (for a parking spot: out of the spot, towards the street). Things behind a spot
// (bins, a step, a parked bicycle) then leave the vehicle parked as deep as the planner's margin
// allows instead of not parking. The route goal (arrival check, 1 m) stays as it is. Unset = upstream.
double nero_goal_slide_m()
{
  const char * v = std::getenv("NERO_FREESPACE_GOAL_SLIDE_M");
  return v ? std::clamp(std::atof(v), 0.0, 1.0) : 0.0;
}

// NERO_FREESPACE_MIN_SEGMENT=<fwd>,<rev>[,<extra>,<penalty>] (nero, parkfix 2026-10-25): A* (its library reads the
// same switch) plans no first segment the controller cannot start. Here, before a partial trajectory starts from
// standstill: one too short to start from where the vehicle stands (it stops 0.2-0.4 m before a reversing point) -
// forward < 1.2 m (mpc_lateral_controller's stopped state looks 1 m ahead), reversing < 0.6 m (the PID's and the
// velocity smoother's 0.5 m) - is not published: the last one ends the parking when the vehicle is parked
// (NERO_FREESPACE_PARKED_BOX), any other is planned again from here (then with a straight move it can start first,
// NERO_FREESPACE_STALL_S's lead-in). Car 2026-10-25: 0.50 m and 1.0 m forward moves, 18 s and 23 s standing. Replaces
// NERO_FREESPACE_STRAIGHT_FWD_MIN_M's 3 re-plans (A* is deterministic: the same plan 3 times). Unset = upstream.
bool nero_min_segment_on()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_FREESPACE_MIN_SEGMENT");
    return v && *v;
  }();
  return on;
}
constexpr double kNeroStartFwdM = 1.2;
constexpr double kNeroStartRevM = 0.6;

// NERO_FREESPACE_STALL_S=<s> (nero, parkfix 2026-10-25): in Parking, standing (autonomous, the controller commanding
// 0 m/s) for <s> seconds while the planner publishes a partial trajectory that says move always recovers: parked
// (NERO_FREESPACE_PARKED_BOX) = done; else plan again from here, starting with a straight move the vehicle can start
// (forward >= 1.5 m or reversing >= 1.0 m, its swept area and end pose free). Holds for traffic, a blocked plan, the
// operator's stop or a downstream stop (AEB, gate) never count: the planner then publishes a stop, or the controller
// commands motion. Car 2026-10-25: both stalls ended only when a passing road user forced a re-plan. Unset = upstream.
double nero_stall_s()
{
  static const double s = [] {
    const char * v = std::getenv("NERO_FREESPACE_STALL_S");
    return v ? std::clamp(std::atof(v), 0.0, 60.0) : 0.0;
  }();
  return s;
}

// NERO_FREESPACE_PARKED_BOX=<front_m>,<side_m>,<deg> (nero, parkfix 2026-10-25): the vehicle counts as parked when its
// footprint reaches at most <front_m> further out (or deeper) than at the planned end pose, no corner is more than
// <side_m> to either side of the planned axis, and it stands within <deg> of the planned heading. NERO_FREESPACE_REPARK_DEG
// then parks once more only outside this box (car 2026-10-25: 0.34 m short, 0.20 m to the side, 9.4 deg - "this
// position is good enough" - re-parked at 3 deg and stood 23 s). Unset = NERO_FREESPACE_REPARK_DEG's degrees alone.
struct NeroBox
{
  bool on = false;
  double front = 0.6;
  double side = 0.9;
  double deg = 15.0;
};

const NeroBox & nero_parked_box()
{
  static const NeroBox b = [] {
    NeroBox r;
    const char * v = std::getenv("NERO_FREESPACE_PARKED_BOX");
    if (!v || !*v) return r;
    double a[3] = {r.front, r.side, r.deg};
    if (std::sscanf(v, "%lf,%lf,%lf", &a[0], &a[1], &a[2]) < 3) return r;
    r.on = true;
    r.front = std::max(0.0, a[0]);
    r.side = std::max(0.0, a[1]);
    r.deg = std::clamp(a[2], 0.0, 90.0);
    return r;
  }();
  return b;
}

// NERO_FREESPACE_START_ESCAPE=1 (nero, parkfix 2026-10-25): a start pose whose footprint + vehicle_shape_margin_m
// touches an occupied cell (A* "Invalid start or goal pose" every 0.1 s) begins with a straight move away from it the
// vehicle can start: forward >= 1.5 m or reversing >= 1.0 m whose swept area is free (the real footprint, and the
// margin ahead of it) and whose end pose is free with the margin; A* plans on from there. Car 2026-10-25 12:23: parked by
// hand 0.43 m deeper than the spot, its rear 0.28 m from the step / wall behind; it never left. Unset = upstream.
// NERO_FREESPACE_START_ESCAPE=1,<s> (pull-out e2e 2026-10-25): only once the start has been inside the margin <s>
// seconds in a row; a shorter block is waited out as upstream does ("Invalid start or goal pose", plan again next
// cycle). The e2e home run with the field's perception replayed: a blob made the end of the forward swing invalid for
// ~0.2 s; escaping at once reversed 1.0 m straight and the park ended 10 deg crooked after 3 gear changes. Plain 1 = 0 s.
bool nero_start_escape()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_FREESPACE_START_ESCAPE");
    return v && std::atoi(v) == 1;
  }();
  return on;
}

double nero_start_escape_hold_s()
{
  static const double s = [] {
    const char * v = std::getenv("NERO_FREESPACE_START_ESCAPE");
    const char * c = v ? std::strchr(v, ',') : nullptr;
    return c ? std::max(0.0, std::atof(c + 1)) : 0.0;
  }();
  return s;
}

// NERO_FREESPACE_ONE_MOVE=<R min m>,<R max m>,<final straight m>[,<km/h>] (nero, izpark 2026-11-29, Ahmed: "it should
// behave like a human meaning keep right coming up to the parking spot then just reverse into it first try"; "alfalah
// parking was slow and dumb"): before A*, the move a driver makes: ONE move without a gear change = an optional straight
// along the vehicle's heading, ONE circular arc (radius in [R min, R max], the largest that fits, so it starts turning
// at once), then a straight of at least <final straight> along the goal's axis into the goal (reversing into a spot
// from the stop past it, or forward out of it onto a lane). Each candidate radius is checked against the costmap with
// the planner's own footprint + margin (hasObstacleOnTrajectory); none fits = A* as before. <km/h> = the speed of that
// move (unset / 0 = waypoints_velocity). Car (A*, 2 km/h) 2025-10-25: forward swing first, 0.5 m stubs, 41 s, 3 gear
// changes; the classic park-assist shape (arc + straight, Vorobieva 2015; Apollo's vertical-parking last straight).
// Unset = upstream.
// 5th value <lead m>: prefer a radius that leaves this much straight BEFORE the arc (the MPC's curvature window is cut
// short at a trajectory's start: starting on the arc over-rotates); 0 / unset = turn at once (largest radius).
struct NeroOneMove
{
  bool on = false;
  double r_min = 1.7, r_max = 3.0, l_min = 1.2, kmh = 0.0, lead = 0.0;
  double over = 0.0;  // 7th value: plan the move this far past the goal along its axis (the controller stops 0.2-0.36 m
                      // short of a segment's end: sim 2026-11-29), only when that end is free too
  bool split = false;  // 6th value 1: the final straight is its own segment (a pause at the arc's end, same gear): the
                       // MPC weighs heading by v^2 and keeps the arc's curvature 1.5 m into a straight that follows it,
                       // so a straight driven on from the arc ends 9-12 deg crooked; alone it ends ~1 deg (parking 10-24)
};
const NeroOneMove & nero_one_move()
{
  static const NeroOneMove p = [] {
    NeroOneMove q;
    const char * v = std::getenv("NERO_FREESPACE_ONE_MOVE");
    if (!v || !*v) return q;
    double a[7] = {0, 0, 0, 0, 0, 0, 0};
    const int n = std::sscanf(v, "%lf,%lf,%lf,%lf,%lf,%lf,%lf", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &a[6]);
    if (n < 3 || a[0] < 1.0 || a[1] < a[0] || a[2] < 0.3 || a[3] < 0.0 || a[3] > 10.0) return q;
    q.on = true;
    q.r_min = a[0];
    q.r_max = a[1];
    q.l_min = a[2];
    q.kmh = n >= 4 ? a[3] : 0.0;
    q.lead = n >= 5 ? std::max(0.0, a[4]) : 0.0;
    q.split = n >= 6 && a[5] > 0.5;
    q.over = n >= 7 ? std::clamp(a[6], 0.0, 0.5) : 0.0;
    return q;
  }();
  return p;
}

// NERO_FREESPACE_ONE_MOVE_CREEP=<km/h>,<side m>,<len m> (nero, izpark 2026-11-29, Ahmed: "ONE forward move out, no 1 km/h
// crawl unless something is actually there"): a FORWARD one move out of a spot creeps its first <len> metres at <km/h>
// only when the costmap has an obstacle within <side> metres beside the vehicle where it stands (a car parked next to the
// spot hides the street from its lidars until the nose is out); with nothing beside it, it drives out at the move's speed.
// Replaces the bridge's unconditional NERO_PULLOUT_LEG1_ZONE creep (DECISIONS PULLOUT a). Unset = no creep here.
// Asked every cycle over those metres (neroCreepOut), not once for the plan: a person who stood beside it then and has gone is not
// there any more (2026-12-24, 23 Dec 19:17 in the simulator: 9 s for the first 2.5 m, for a person 7 m away).
struct NeroCreep
{
  bool on = false;
  double kmh = 1.0, side = 1.2, len = 2.5;
};
const NeroCreep & nero_one_move_creep()
{
  static const NeroCreep p = [] {
    NeroCreep q;
    const char * v = std::getenv("NERO_FREESPACE_ONE_MOVE_CREEP");
    if (!v || !*v) return q;
    double a[3] = {1.0, 1.2, 2.5};
    const int n = std::sscanf(v, "%lf,%lf,%lf", &a[0], &a[1], &a[2]);
    if (n < 3 || a[0] < 0.3 || a[0] > 5.0 || a[1] < 0.2 || a[1] > 3.0 || a[2] < 0.5 || a[2] > 6.0) return q;
    q.on = true;
    q.kmh = a[0];
    q.side = a[1];
    q.len = a[2];
    return q;
  }();
  return p;
}

// NERO_FREESPACE_EXIT=<offset_m>[,<min_out_m>[,<margin_m>[,<search_m>]]] (nero, izpark-4 2026-12-13; Ahmed: the
// pull-out "was slow and dumb"): ONE route out of the spot. A route that starts in a parking lot (in a registered spot,
// or on no lanelet) and ends outside every lot is driven by this planner only to the route's first lane: its goal is
// the pose on that lane's centre line <offset_m> along the route from where the robot's forward axis crosses it (the
// bridge's pullout.stepout_pose: the same pose its two-leg pull-out used as leg 1's goal), swung up to <min_out_m> -
// <axis crossing> further out across the lane when the crossing is that close (the vehicle + <margin_m> kept inside the
// lanelet), looked for <search_m> along the axis. Lane driving takes over on the lane (NERO_SCSEL_EXIT_ROLL: while
// rolling), so the bridge sends the destination at once, no leg swap. Needs /map/vector_map. Unset = upstream (the
// planner plans to the route's goal).
// Out of a registered spot the move does not end beside the lane's middle (2026-12-24, sim 1224-181055: it ended 1.15 m
// beside it, lane driving's plan was on the middle, the selector refused it, the robot stood 3.1 s and then steered
// -0.31 rad to close the 1.16 m): from where the move turns along the lane it comes back onto the middle
// (neroExitReturn) and runs on there for the selector's window, all in one piece. No room for that = the move as
// described above.
struct NeroExit
{
  bool on = false;
  double offset = 8.0, min_out = 0.0, margin = 0.2, search = 20.0;
};
const NeroExit & nero_exit()
{
  static const NeroExit p = [] {
    NeroExit q;
    const char * v = std::getenv("NERO_FREESPACE_EXIT");
    if (!v || !*v || std::string(v) == "0") return q;
    double a[4] = {8.0, 0.0, 0.2, 20.0};
    const int n = std::sscanf(v, "%lf,%lf,%lf,%lf", &a[0], &a[1], &a[2], &a[3]);
    if (n < 1 || a[0] < 1.0 || a[0] > 15.0 || a[1] < 0.0 || a[1] > 8.0 || a[2] < 0.0 || a[2] > 1.0 || a[3] < 3.0 ||
        a[3] > 40.0) {
      return q;
    }
    q.on = true;
    q.offset = a[0];
    q.min_out = a[1];
    q.margin = a[2];
    q.search = a[3];
    return q;
  }();
  return p;
}

// The way back onto the lane's middle, in metres along the lane per metre beside the middle. The offset falls along a
// quintic (no step in heading or curvature at either end), which is steepest at 1.875 / this: 15 degrees to the lane,
// and curves at most 5.77 / (this^2 x offset): 0.10 1/m for 1.15 m, against 0.27 1/m on the arc out of the spot. Each
// metre of it is a second at this planner's speed on a lane with traffic, so no longer than that.
constexpr double kNeroExitReturnMPerM = 7.0;
// [m] Closer to the middle than this, the move ends on it (NERO_FREESPACE_EXIT swings out from the same 0.05 m on).
constexpr double kNeroExitOnMiddleM = 0.05;
// [m/s] on the way back and on the middle: the vehicle is in the lane by then and drives along it. As fast as it can still stop from
// within the selector's window before the move's end (4.5 m at 0.6 m/s2: 2.3 m/s). 2026-12-24: 9 s of the way out were 1 m/s in the lane.
constexpr double kNeroExitInLaneMps = 2.0;
// [deg] The move runs along the lane where the way back begins (neroOneMove's own "aligned").
constexpr double kNeroExitAlongLaneDeg = 3.0;
// [m] The way back follows the route's centre line averaged over this length. A lanelet's centre line is made from its
// two edges' points in turn and has corners: at Izdihar home (lanelet 2185221, right after the spot's lane) it turns
// 5 degrees left and right from one 1.2 m piece to the next. Two pieces long takes that out and leaves the lane's bends.
constexpr double kNeroExitLineAverageM = 2.4;
// [m] ... from the spot on: the way out ends 20 m along the lane
constexpr double kNeroExitLineAheadM = 60.0;

// [m] The scenario selector takes the robot over for lane driving within this distance of the parking move's end: the
// first value of its NERO_SCSEL_EXIT_ROLL. The way out runs that far on the lane's middle, so the robot is on the
// middle when that window opens and no sooner than needed. 0 = no take-over on the roll.
double nero_exit_takeover_m()
{
  static const double m = [] {
    const char * v = std::getenv("NERO_SCSEL_EXIT_ROLL");
    double end_m = 0.0;
    if (v) std::sscanf(v, "%lf", &end_m);
    return std::max(0.0, end_m);
  }();
  return m;
}

// NERO_FREESPACE_ROLL_IN=<v_max>[,<a_pred>] (nero, izpark-4 2026-12-13): the first plan after the Parking scenario took
// over (NERO_SCSEL_PARK_ROLL: during the robot's last centimetres to the lane-driving stop) is made at once while the
// robot still rolls forward at <= <v_max> m/s, from where it will stop (v^2 / (2 <a_pred>) ahead), instead of after
// 1.0 s of standstill (th_stopped_time_sec): the wheels turn and the controller takes the new plan before the stop.
// Every later plan waits for a stop as upstream. Unset = upstream.
struct NeroRollIn
{
  bool on = false;
  double v_max = 0.45, a = 0.3;
};
const NeroRollIn & nero_roll_in()
{
  static const NeroRollIn p = [] {
    NeroRollIn q;
    const char * v = std::getenv("NERO_FREESPACE_ROLL_IN");
    if (!v || !*v || std::string(v) == "0") return q;
    double a[2] = {0.45, 0.3};
    const int n = std::sscanf(v, "%lf,%lf", &a[0], &a[1]);
    if (n < 1 || a[0] <= 0.0 || a[0] > 1.0 || a[1] < 0.1 || a[1] > 2.0) return q;
    q.on = true;
    q.v_max = a[0];
    q.a = a[1];
    return q;
  }();
  return p;
}

constexpr double kExitClearS = 2.0;           // [s] a car must have left a place that long before the vehicle can be there
constexpr double kExitCarBrakesMps2 = 3.0;    // [m/s2] a car that has just driven past can stop like that
constexpr double kExitRollBackM = 3.5;        // [m] and back up that far: into a parking space it has just passed
constexpr double kExitStandingCarS = 10.0;    // [s] one that has stood that long stays there: the vehicle comes out behind it
constexpr double kExitCarMovesMps = 1.0;      // [m/s] a parked car's track says up to 0.6
constexpr double kExitAlongDeg = 5.0;         // [deg] the vehicle's way runs along the car's
constexpr double kFollowerSameWayDeg = 30.0;  // [deg] the way back onto the lane's middle runs at up to 15 degrees to the lane
// in a car, truck, bus or trailer whose box is known
bool nero_in_a_car(const autoware_perception_msgs::msg::PredictedObject & object)
{
  using autoware_perception_msgs::msg::ObjectClassification;
  const auto label = std::max_element(
    object.classification.begin(), object.classification.end(),
    [](const auto & a, const auto & b) { return a.probability < b.probability; });
  return object.shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX && label != object.classification.end() &&
         (label->label == ObjectClassification::CAR || label->label == ObjectClassification::TRUCK ||
          label->label == ObjectClassification::BUS || label->label == ObjectClassification::TRAILER);
}

// NERO_PARK_SWING=<R m>,<end straight m>,<gap s>,<km/h> (nero, izpark-6 2026-12-13; Ahmed ~17:00: "coming from north to
// south it should go into the opposite a little past the parking spot then back up into it"; behavior_path_planner reads
// the same line and stops lane driving BEFORE such a spot, at the swing's start): a park into a registered spot whose
// own lane runs AGAINST the robot (the robot came on the far lane) is ONE plan = a forward swing across into the spot's
// lane to P (NERO_BPP_PARK_PAST's stop past the spot on that lane, mirrored: heading the robot's way) + the one reverse
// into the spot (NERO_FREESPACE_ONE_MOVE). One gear change; the reverse never crosses a lane of traffic. The swing = an S
// (an arc toward the spot's side, a straight if needed, an arc back, Dubins CSC) of radius <R> (down to ONE_MOVE's R min
// when the robot stopped past the planned start) and <end straight> into P, driven at <km/h>. The crossing's gap rule:
// before the swing starts the robot waits while any moving road user's predicted path crosses ANY footprint of the swing
// or of the reverse within <gap s> (a car in the far lane must be gone or far enough that the robot is back in the spot
// first: it never cuts in front of one); once the swing runs, NERO_FREESPACE_PREDICTED_HOLD_S / _MOVING as for every move.
// Needs NERO_FREESPACE_ONE_MOVE, NERO_BPP_PARK_PAST and /map/vector_map. Unset = izpark_1213.
// 5th field <lead m> (izpark-12 2026-12-14): the lead of P past the spot for the swing alone (NERO_BPP_PARK_PAST's 4th value
// keeps moving the stop past the spot on the spot's own lane, from the south); absent = NERO_BPP_PARK_PAST's lead (as before).
// behavior_path_planner reads the same field for the swing's start.
struct NeroSwing
{
  bool on = false;
  double r = 4.0, end = 1.0, gap = 12.0, kmh = 5.4, lead = -1.0;  // lead < 0: NERO_BPP_PARK_PAST's
};
const NeroSwing & nero_swing()
{
  static const NeroSwing p = [] {
    NeroSwing q;
    const char * v = std::getenv("NERO_PARK_SWING");
    if (!v || !*v || std::string(v) == "0") return q;
    double a[5] = {4.0, 1.0, 12.0, 5.4, -1.0};
    const int n = std::sscanf(v, "%lf,%lf,%lf,%lf,%lf", &a[0], &a[1], &a[2], &a[3], &a[4]);
    if (n < 1 || a[0] < 2.0 || a[0] > 10.0 || a[1] < 0.0 || a[1] > 5.0 || a[2] < 0.0 || a[2] > 15.0 || a[3] < 1.0 ||
        a[3] > 10.0 || (n >= 5 && (a[4] < 0.0 || a[4] > 5.0))) {
      return q;
    }
    q.on = true;
    q.r = a[0];
    q.end = a[1];
    q.gap = a[2];
    q.kmh = a[3];
    q.lead = n >= 5 ? a[4] : -1.0;
    return q;
  }();
  return p;
}
// NERO_BPP_PARK_PAST=<R>,<straight>,<side>,<lead> as behavior_path_planner reads it (the stop past a spot on its lane)
struct NeroParkPastF
{
  bool on = false;
  double r = 0.0, straight = 2.0, side = 0.8, lead = 0.0;
};
const NeroParkPastF & nero_park_past_f()
{
  static const NeroParkPastF p = [] {
    NeroParkPastF q;
    const char * v = std::getenv("NERO_BPP_PARK_PAST");
    if (!v || !*v) return q;
    double a[4] = {0.0, 2.0, 0.8, 0.0};
    const int n = std::sscanf(v, "%lf,%lf,%lf,%lf", &a[0], &a[1], &a[2], &a[3]);
    if (n < 1 || a[0] < 0.5 || a[0] > 10.0 || a[1] < 0.0 || a[1] > 5.0 || a[2] < 0.0 || a[2] > 2.0 || a[3] < 0.0 ||
        a[3] > 5.0) {
      return q;
    }
    q.on = true;
    q.r = a[0];
    q.straight = a[1];
    q.side = a[2];
    q.lead = a[3];
    return q;
  }();
  return p;
}
// NERO_PARK_SHORT_REVERSE=<m> (nero, izpark-15 2026-12-17): something in the spot (NERO_FREESPACE_GOAL_SLIDE_M moved the
// goal out of it) = still the one move, into what is free: its final straight may be as short as <m>. The pose 0.4 m out
// left no room for the usual 1.0 m straight, and A* backed 4 m down the street, pulled out nose first and reversed in
// (3 moves, 38 s) to end at the same place (sim of the car's 12-16 21:14 object; Ahmed "it should just reverse!!!").
// Unset = as before.
double nero_short_reverse_m()
{
  static const double v = [] {
    const char * e = std::getenv("NERO_PARK_SHORT_REVERSE");
    return e ? std::clamp(std::atof(e), 0.0, 1.0) : 0.0;
  }();
  return v;
}

// NERO_PARK_PASS=<side m>,<wait s>[,<km/h>] (nero, izpark-15 2026-12-17; Ahmed, capture 17:09:00: "it shouldnt even pull it
// should just go forward then reverse into the spot without going left"): the robot stands in the spot's OWN lane, short of
// the stop past the spot, and the Parking scenario has it already (set down there by Remote, a route sent from beside the
// spot, a lane-driving stop too short for the one reverse): no single move fits, and A* swung 1.8 m left across the street
// and stood there with its nose in the traffic. Now ONE plan = forward along its lane to the stop past the spot
// (NERO_BPP_PARK_PAST's) + the one reverse (NERO_FREESPACE_ONE_MOVE). It keeps its own place across the lane when the
// reverse fits from there, else it moves over only as far as the reverse needs; never more than <side> further into the
// street than the larger of its own place and that stop. Something standing on that path: the robot waits up to <wait>
// for it to clear before A* may look for another way. Tried after NERO_PARK_SWING (the opposite lane) and the one move.
// Needs NERO_FREESPACE_ONE_MOVE, NERO_BPP_PARK_PAST and /map/vector_map. Unset = as before (A*).
struct NeroPass
{
  bool on = false;
  double side = 0.5, wait = 4.0, kmh = 3.6;
};
const NeroPass & nero_pass()
{
  static const NeroPass p = [] {
    NeroPass q;
    const char * v = std::getenv("NERO_PARK_PASS");
    if (!v || !*v || std::string(v) == "0") return q;
    double a[3] = {0.5, 4.0, 3.6};
    const int n = std::sscanf(v, "%lf,%lf,%lf", &a[0], &a[1], &a[2]);
    if (n < 1 || a[0] < 0.0 || a[0] > 1.5 || a[1] < 0.0 || a[1] > 30.0 || a[2] < 1.0 || a[2] > 10.0) return q;
    q.on = true;
    q.side = a[0];
    q.wait = a[1];
    q.kmh = a[2];
    return q;
  }();
  return p;
}
// NERO_PARK_HAZARD=<on_m> (nero, izpark-6 2026-12-13; Ahmed: "i want the flashing indicators both of them at al times while
// parking"): behavior_path_planner turns the hazard lights on <on_m> before lane driving's stop for a registered spot;
// this planner keeps them on in the Parking scenario on a route into a registered spot (the swing, the reverse, any wait)
// until it is parked (is_completed), then off; on a route out of a spot it publishes nothing (lane driving's planner
// signals the pull-out). Published on the vehicle_cmd_gate's auto input /planning/hazard_lights_cmd (behavior_path_planner
// publishes there only in lane driving, so never at the same time); the MRM's emergency hazard is the gate's own input.
// Unset = no publisher (upstream).
bool nero_park_hazard_on()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_PARK_HAZARD");
    return v && *v && std::atof(v) > 0.0;
  }();
  return on;
}

// Dubins CSC: a turn to `first_left`'s side, a straight, a turn to `second_left`'s side, both with radius R, from
// (x0, y0, h0) to (x1, y1, h1): poses every `step` m (travel headings); false when there is none (an S whose circles overlap)
bool nero_dubins_csc(
  const double x0, const double y0, const double h0, const double x1, const double y1, const double h1,
  const double R, const bool first_left, const bool second_left, const double step,
  std::vector<std::array<double, 3>> & out, double & arc1, double & mid, double & arc2)
{
  const double s1 = first_left ? 1.0 : -1.0;  // +1: counter-clockwise
  const double s2 = second_left ? 1.0 : -1.0;
  const bool s_shape = first_left != second_left;
  const double c0x = x0 - s1 * R * std::sin(h0), c0y = y0 + s1 * R * std::cos(h0);
  const double c1x = x1 - s2 * R * std::sin(h1), c1y = y1 + s2 * R * std::cos(h1);
  const double vx = c1x - c0x, vy = c1y - c0y;
  const double D = std::hypot(vx, vy);
  if (s_shape && D < 2.0 * R) return false;
  const double L = s_shape ? std::sqrt(D * D - 4.0 * R * R) : D;
  // an S: the inner tangent, V = L u(psi) + 2R s1 (sin psi, -cos psi); the same way round twice: the outer one, V = L u(psi)
  const double psi = std::atan2(vy, vx) + (s_shape ? s1 * std::atan2(2.0 * R, L) : 0.0);
  const auto wrap = [](double a) {
    while (a < 0.0) a += 2.0 * M_PI;
    while (a >= 2.0 * M_PI) a -= 2.0 * M_PI;
    return a;
  };
  arc1 = wrap(s1 * (psi - h0));
  arc2 = wrap(s2 * (h1 - psi));
  if (arc1 > 2.0 * M_PI - 1e-6) arc1 = 0.0;
  if (arc2 > 2.0 * M_PI - 1e-6) arc2 = 0.0;
  mid = L;
  out.clear();
  const int n1 = std::max(1, static_cast<int>(std::ceil(R * arc1 / step)));
  for (int i = 0; i <= n1; ++i) {
    const double a = h0 + s1 * arc1 * i / n1;
    out.push_back({c0x + s1 * R * std::sin(a), c0y - s1 * R * std::cos(a), a});
  }
  const double px = out.back()[0], py = out.back()[1];
  const int nm = static_cast<int>(std::floor(L / step));
  for (int i = 1; i <= nm; ++i) {
    out.push_back({px + i * step * std::cos(psi), py + i * step * std::sin(psi), psi});
  }
  // on a circle that turns with s a point at heading a is c + s R (sin a, -cos a)
  const int n2 = std::max(1, static_cast<int>(std::ceil(R * arc2 / step)));
  for (int i = 1; i <= n2; ++i) {
    const double a = psi + s2 * arc2 * i / n2;
    out.push_back({c1x + s2 * R * std::sin(a), c1y - s2 * R * std::cos(a), a});
  }
  return true;
}

// NERO_PARK_SWING: ... with the second turn the other way (an S)
bool nero_dubins_s(
  const double x0, const double y0, const double h0, const double x1, const double y1, const double h1,
  const double R, const bool first_left, const double step, std::vector<std::array<double, 3>> & out,
  double & arc1, double & mid, double & arc2)
{
  return nero_dubins_csc(x0, y0, h0, x1, y1, h1, R, first_left, !first_left, step, out, arc1, mid, arc2);
}

// a ray from (x, y) along the unit vector (ux, uy) and a polyline: the nearest crossing at 0 <= t <= max_t -> t and the
// arc length s of the crossing along the polyline
bool nero_ray_cross(
  const lanelet::ConstLineString2d & ls, const double x, const double y, const double ux, const double uy,
  const double max_t, double & t_out, double & s_out)
{
  bool found = false;
  double s_acc = 0.0;
  t_out = max_t;
  for (size_t i = 0; i + 1 < ls.size(); ++i) {
    const double ax = ls[i].x(), ay = ls[i].y();
    const double ex = ls[i + 1].x() - ax, ey = ls[i + 1].y() - ay;
    const double seg = std::hypot(ex, ey);
    const double den = ux * ey - uy * ex;
    if (std::abs(den) > 1e-9 && seg > 1e-9) {
      const double wx = ax - x, wy = ay - y;
      const double t = (wx * ey - wy * ex) / den;
      const double w = (wx * uy - wy * ux) / den;
      if (t >= 0.0 && t <= t_out && w >= 0.0 && w <= 1.0) {
        t_out = t;
        s_out = s_acc + w * seg;
        found = true;
      }
    }
    s_acc += seg;
  }
  return found;
}

double nero_polyline_length(const lanelet::ConstLineString2d & ls)
{
  double s = 0.0;
  for (size_t i = 0; i + 1 < ls.size(); ++i) s += std::hypot(ls[i + 1].x() - ls[i].x(), ls[i + 1].y() - ls[i].y());
  return s;
}

// the point and heading at arc length s along a polyline (clamped to its ends)
void nero_polyline_at(const lanelet::ConstLineString2d & ls, double s, double & x, double & y, double & yaw)
{
  x = ls.front().x();
  y = ls.front().y();
  yaw = ls.size() > 1 ? std::atan2(ls[1].y() - ls[0].y(), ls[1].x() - ls[0].x()) : 0.0;
  for (size_t i = 0; i + 1 < ls.size(); ++i) {
    const double ex = ls[i + 1].x() - ls[i].x(), ey = ls[i + 1].y() - ls[i].y();
    const double seg = std::hypot(ex, ey);
    if (seg < 1e-9) continue;
    yaw = std::atan2(ey, ex);
    if (s <= seg || i + 2 == ls.size()) {
      const double w = std::clamp(s / seg, 0.0, 1.0);
      x = ls[i].x() + w * ex;
      y = ls[i].y() + w * ey;
      return;
    }
    s -= seg;
  }
}

// the same along the route's centre line (neroExitReturn): the point at arc length s, clamped to its ends
std::array<double, 2> nero_line_at(const std::vector<std::array<double, 2>> & line, double s)
{
  for (size_t i = 0; i + 1 < line.size(); ++i) {
    const double ex = line[i + 1][0] - line[i][0], ey = line[i + 1][1] - line[i][1];
    const double seg = std::hypot(ex, ey);
    if (seg < 1e-9) continue;
    if (s <= seg || i + 2 == line.size()) {
      const double w = std::clamp(s / seg, 0.0, 1.0);
      return {line[i][0] + w * ex, line[i][1] + w * ey};
    }
    s -= seg;
  }
  return line.front();
}

// its direction at s, over a metre
double nero_line_yaw(const std::vector<std::array<double, 2>> & line, const double s)
{
  const auto a = nero_line_at(line, std::max(0.0, s - 0.5));
  const auto b = nero_line_at(line, std::max(0.0, s - 0.5) + 1.0);
  return std::atan2(b[1] - a[1], b[0] - a[0]);
}

// the line every half metre, each point the average of the line over `window` around it
std::vector<std::array<double, 2>> nero_line_averaged(
  const std::vector<std::array<double, 2>> & line, const double window)
{
  double length = 0.0;
  for (size_t i = 0; i + 1 < line.size(); ++i) {
    length += std::hypot(line[i + 1][0] - line[i][0], line[i + 1][1] - line[i][1]);
  }
  constexpr int parts = 8;
  std::vector<std::array<double, 2>> out;
  for (double s = 0.0; s < length + 0.5; s += 0.5) {
    std::array<double, 2> mean{0.0, 0.0};
    for (int k = 0; k <= parts; ++k) {
      // (past an end the line runs straight on, so that its ends stay where they are)
      const double at = std::min(s, length) + window * (static_cast<double>(k) / parts - 0.5);
      auto p = nero_line_at(line, std::clamp(at, 0.0, length));
      const double over = at < 0.0 ? at : std::max(0.0, at - length);
      if (over != 0.0) {
        const double yaw = nero_line_yaw(line, at < 0.0 ? 0.5 : length - 0.5);
        p[0] += over * std::cos(yaw);
        p[1] += over * std::sin(yaw);
      }
      const double weight = (k == 0 || k == parts) ? 0.5 : 1.0;
      mean[0] += weight * p[0] / parts;
      mean[1] += weight * p[1] / parts;
    }
    out.push_back(mean);
  }
  return out;
}

// the part of the line from arc length s0 to s1
std::vector<std::array<double, 2>> nero_line_between(
  const std::vector<std::array<double, 2>> & line, const double s0, const double s1)
{
  std::vector<std::array<double, 2>> out;
  double s = 0.0;
  for (size_t i = 0; i < line.size(); ++i) {
    if (i > 0) s += std::hypot(line[i][0] - line[i - 1][0], line[i][1] - line[i - 1][1]);
    if (out.empty() && s > s0 && i > 0) out.push_back(nero_line_at(line, std::max(0.0, s0)));
    if (s >= s1) {
      out.push_back(nero_line_at(line, s1));
      break;
    }
    if (s > s0) out.push_back(line[i]);
  }
  return out;
}

// one more pose of a move; one that lies on the last is left out
void nero_add_pose(
  std::vector<geometry_msgs::msg::Pose> & poses, const double x, const double y, const double z, const double yaw)
{
  if (!poses.empty() && std::hypot(x - poses.back().position.x, y - poses.back().position.y) < 0.05) return;
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.position.z = z;
  p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  poses.push_back(p);
}

void nero_add_waypoints(
  autoware::freespace_planning_algorithms::PlannerWaypoints & out, const std::vector<geometry_msgs::msg::Pose> & poses,
  const bool is_back)
{
  for (const auto & p : poses) {
    autoware::freespace_planning_algorithms::PlannerWaypoint wp;
    wp.pose.header = out.header;
    wp.pose.pose = p;
    wp.is_back = is_back;
    out.waypoints.push_back(wp);
  }
}

// the nearest point of the line to (x, y): its arc length s and how far (x, y) lies to its left
void nero_line_project(
  const std::vector<std::array<double, 2>> & line, const double x, const double y, double & s_out, double & left_out)
{
  double best = std::numeric_limits<double>::max();
  double s_acc = 0.0;
  for (size_t i = 0; i + 1 < line.size(); ++i) {
    const double ex = line[i + 1][0] - line[i][0], ey = line[i + 1][1] - line[i][1];
    const double seg = std::hypot(ex, ey);
    if (seg < 1e-9) continue;
    const double w = std::clamp(((x - line[i][0]) * ex + (y - line[i][1]) * ey) / (seg * seg), 0.0, 1.0);
    const double dx = x - (line[i][0] + w * ex), dy = y - (line[i][1] + w * ey);
    if (std::hypot(dx, dy) < best) {
      best = std::hypot(dx, dy);
      s_out = s_acc + w * seg;
      left_out = (ex * dy - ey * dx) / seg;
    }
    s_acc += seg;
  }
}
}  // namespace

FreespacePlannerNode::FreespacePlannerNode(const rclcpp::NodeOptions & node_options)
: Node("freespace_planner", node_options)
{
  using std::placeholders::_1;

  // NodeParam
  {
    auto & p = node_param_;
    p.planning_algorithm = declare_parameter<std::string>("planning_algorithm");
    p.waypoints_velocity = declare_parameter<double>("waypoints_velocity");
    p.update_rate = declare_parameter<double>("update_rate");
    p.th_arrived_distance_m = declare_parameter<double>("th_arrived_distance_m");
    p.th_stopped_time_sec = declare_parameter<double>("th_stopped_time_sec");
    p.th_stopped_velocity_mps = declare_parameter<double>("th_stopped_velocity_mps");
    p.th_course_out_distance_m = declare_parameter<double>("th_course_out_distance_m");
    p.th_obstacle_time_sec = declare_parameter<double>("th_obstacle_time_sec");
    p.vehicle_shape_margin_m = declare_parameter<double>("vehicle_shape_margin_m");
    p.replan_when_obstacle_found = declare_parameter<bool>("replan_when_obstacle_found");
    p.replan_when_course_out = declare_parameter<bool>("replan_when_course_out");
  }

  // set vehicle_info
  {
    const auto vehicle_info =
      autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo();
    vehicle_shape_.length = vehicle_info.vehicle_length_m;
    vehicle_shape_.width = vehicle_info.vehicle_width_m;
    vehicle_shape_.base_length = vehicle_info.wheel_base_m;
    vehicle_shape_.max_steering = vehicle_info.max_steer_angle_rad;
    vehicle_shape_.base2back = vehicle_info.rear_overhang_m;
  }

  // Planning
  initializePlanningAlgorithm();

  // Subscribers
  if (nero_predicted_hold_s() > 0.0) {
    nero_objects_sub_ = create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
      "/perception/object_recognition/objects", rclcpp::QoS{1},
      [this](const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr msg) { neroOnObjects(msg); });
  }
  if (nero_stall_s() > 0.0 || nero_exit().on) {
    nero_op_sub_ = create_subscription<autoware_adapi_v1_msgs::msg::OperationModeState>(
      "/system/operation_mode/state", rclcpp::QoS{1}.transient_local(),
      [this](const autoware_adapi_v1_msgs::msg::OperationModeState::ConstSharedPtr msg) { nero_op_ = msg; });
    nero_cmd_sub_ = create_subscription<autoware_control_msgs::msg::Control>(
      "/control/trajectory_follower/control_cmd", rclcpp::QoS{1},
      [this](const autoware_control_msgs::msg::Control::ConstSharedPtr msg) { nero_cmd_ = msg; });
  }
  route_sub_ = create_subscription<LaneletRoute>(
    "~/input/route", rclcpp::QoS{1}.transient_local(),
    std::bind(&FreespacePlannerNode::onRoute, this, _1));
  {
    // the lanes: a pull-in needs them (NERO_FREESPACE_EXIT: to find the route's first lane from the spot; NERO_PARK_SWING: the spot's
    // lane; NERO_PARK_HAZARD: the registered spots)
    nero_map_sub_ = create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
      "/map/vector_map", rclcpp::QoS{1}.transient_local(),
      [this](const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg) {
        auto map = std::make_shared<lanelet::LaneletMap>();
        lanelet::utils::conversion::fromBinMsg(*msg, map);
        nero_spots_.clear();
        for (const auto & ls : lanelet::utils::query::getAllParkingSpaces(map)) {
          if (!ls.hasAttribute("nero_spot")) continue;
          lanelet::ConstPolygon3d poly;
          if (!lanelet::utils::lineStringWithWidthToPolygon(ls, &poly)) continue;
          nero_spots_.push_back(lanelet::utils::to2D(poly).basicPolygon());
        }
        nero_map_ = map;
        nero_goal_lane_.reset();
        RCLCPP_INFO(
          get_logger(), "[NERO_FREESPACE_EXIT] lanelet map received (%zu registered spots)", nero_spots_.size());
        if (nero_exit().on && route_ && !nero_exit_active_ && !neroPullsIn()) {
          neroApplyExit();
          if (nero_exit_active_) reset();
        }
      });
    if (nero_exit().on) {
      RCLCPP_INFO(
        get_logger(), "[NERO_FREESPACE_EXIT] on: %.1f m along the route's first lane, swing to %.2f m, margin %.2f m, "
        "search %.0f m", nero_exit().offset, nero_exit().min_out, nero_exit().margin, nero_exit().search);
    }
  }
  if (nero_pass().on) {
    RCLCPP_INFO(
      get_logger(), "[NERO_PARK_PASS] on: in the spot's own lane short of the stop past it = forward along the lane "
      "(%.1f km/h, at most %.1f m further into the street) + the one reverse; blocked = wait %.0f s before A*%s",
      nero_pass().kmh, nero_pass().side, nero_pass().wait,
      nero_park_past_f().on && nero_one_move().on ? "" : " (OFF: needs NERO_BPP_PARK_PAST and NERO_FREESPACE_ONE_MOVE)");
  }
  if (nero_swing().on) {
    RCLCPP_INFO(
      get_logger(), "[NERO_PARK_SWING] on: a spot across the opposite lane = a forward swing (R %.1f m, %.1f m straight "
      "into the stop past it, %.1f km/h) + the one reverse; the swing starts when no road user crosses either within "
      "%.1f s%s", nero_swing().r, nero_swing().end, nero_swing().kmh, nero_swing().gap,
      nero_park_past_f().on && nero_one_move().on ? "" : " (OFF: needs NERO_BPP_PARK_PAST and NERO_FREESPACE_ONE_MOVE)");
  }
  if (nero_park_hazard_on()) {
    // NERO_PARK_HAZARD: the vehicle_cmd_gate's auto input (behavior_path_planner publishes there in lane driving only)
    nero_hazard_pub_ =
      create_publisher<autoware_vehicle_msgs::msg::HazardLightsCommand>("/planning/hazard_lights_cmd", rclcpp::QoS{1});
    RCLCPP_INFO(
      get_logger(), "[NERO_PARK_HAZARD] on: hazard lights while parking into a registered spot, off once parked");
  }
  if (nero_roll_in().on) {
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_ROLL_IN] on: the first plan in Parking at <= %.2f m/s rolling forward, from "
      "v^2/(2 x %.2f) ahead", nero_roll_in().v_max, nero_roll_in().a);
  }

  // Publishers
  {
    rclcpp::QoS qos{1};
    qos.transient_local();  // latch
    trajectory_pub_ = create_publisher<Trajectory>("~/output/trajectory", qos);
    debug_pose_array_pub_ = create_publisher<PoseArray>("~/debug/pose_array", qos);
    debug_partial_pose_array_pub_ = create_publisher<PoseArray>("~/debug/partial_pose_array", qos);
    completed_pub_ = create_publisher<std_msgs::msg::String>("~/output/completed", qos);
    nero_pull_in_factor_ =
      std::make_unique<autoware::planning_factor_interface::PlanningFactorInterface>(this, "pull_in");
    processing_time_pub_ = create_publisher<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "~/debug/processing_time_ms", 1);
  }

  // TF
  {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  // Timer
  {
    const auto period_ns = rclcpp::Rate(node_param_.update_rate).period();
    timer_ = rclcpp::create_timer(
      this, get_clock(), period_ns, std::bind(&FreespacePlannerNode::onTimer, this));
  }
  // NERO_FREESPACE_SEARCH_HOLD: the stop trajectory goes on out while a search blocks the timer above
  if (nero_keep_plan_s() > 0.0) {
    RCLCPP_INFO(
      get_logger(),
      "[NERO_FREESPACE_KEEP_PLAN] on: something on the path stops the robot and the plan is kept; clear again = on with it; "
      "blocked %.1f s = a search from where it stands, the plan kept until one is found",
      nero_keep_plan_s());
  }
  if (nero_search_hold_s() > 0.0) {
    nero_hold_cbg_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    nero_hold_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.1), std::bind(&FreespacePlannerNode::neroHoldTick, this),
      nero_hold_cbg_);
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_SEARCH_HOLD] on: a search running > %.2f s -> the stop trajectory every 0.1 s until it "
      "returns", nero_search_hold_s());
  }
  if (nero_search_hold_test_n() > 0) {
    RCLCPP_WARN(
      get_logger(), "[NERO_FREESPACE_SEARCH_HOLD_TEST] RESEARCH: the first %d searches are forced to fail after time_limit",
      nero_search_hold_test_n());
  }

  logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);
}

PlannerCommonParam FreespacePlannerNode::getPlannerCommonParam()
{
  PlannerCommonParam p;

  // search configs
  p.time_limit = declare_parameter<double>("time_limit");

  p.theta_size = declare_parameter<int>("theta_size");
  p.angle_goal_range = declare_parameter<double>("angle_goal_range");
  p.curve_weight = declare_parameter<double>("curve_weight");
  p.reverse_weight = declare_parameter<double>("reverse_weight");
  p.direction_change_weight = declare_parameter<double>("direction_change_weight");
  p.lateral_goal_range = declare_parameter<double>("lateral_goal_range");
  p.longitudinal_goal_range = declare_parameter<double>("longitudinal_goal_range");
  p.max_turning_ratio = declare_parameter<double>("max_turning_ratio");
  p.turning_steps = declare_parameter<int>("turning_steps");

  // costmap configs
  p.obstacle_threshold = declare_parameter<int>("obstacle_threshold");

  return p;
}

bool FreespacePlannerNode::isPlanRequired()
{
  if (trajectory_.points.empty()) {
    return true;
  }

  // NERO_FREESPACE_PREDICTED_HOLD_MOVING: no re-plan while holding (standing) for a moving road user crossing the
  // path: the plan is still valid when it has passed (sim: a re-plan from the held pose, 2 gear changes, +13 s)
  if (
    node_param_.replan_when_obstacle_found && !(nero_predicted_hold_moving() && nero_holding_) &&
    checkCurrentTrajectoryCollision()) {
    RCLCPP_DEBUG(get_logger(), "Found obstacle");
    return true;
  }

  if (node_param_.replan_when_course_out) {
    const bool is_course_out = utils::calc_distance_2d(trajectory_, current_pose_.pose) >
                               node_param_.th_course_out_distance_m;
    if (is_course_out) {
      RCLCPP_INFO(get_logger(), "Course out");
      return true;
    }
  }

  return false;
}

// The earliest the vehicle can be at each point of partial_trajectory_ from `nearest` on: [s] from now. At the one move's speed at least:
// a creep (NERO_FREESPACE_ONE_MOVE_CREEP) can end at any moment
std::vector<double> FreespacePlannerNode::neroEarliestAt(const size_t nearest) const
{
  const auto & points = partial_trajectory_.points;
  const double slowest = (nero_one_move().kmh > 0.0 ? nero_one_move().kmh : node_param_.waypoints_velocity) / 3.6;
  std::vector<double> times{0.0};
  for (size_t i = nearest; i + 1 < points.size(); ++i) {
    const double v = std::max(slowest, std::abs(static_cast<double>(points.at(i).longitudinal_velocity_mps)));
    times.push_back(times.back() + autoware_utils::calc_distance2d(points.at(i), points.at(i + 1)) / v);
  }
  return times;
}

bool FreespacePlannerNode::checkCurrentTrajectoryCollision()
{
  // NERO_FREESPACE_MIN_SEGMENT: no partial trajectory (a plan of one point) is no collision; findNearestIndex() would
  // throw out of the timer and the parking container dies (sim 2026-10-25 182513 -> MRM)
  if (nero_min_segment_on() && partial_trajectory_.points.empty()) return false;

  algo_->setMap(nero_half_cell() ? nero_half_cell_grid(*occupancy_grid_) : *occupancy_grid_);

  const size_t nearest_index_partial = autoware::motion_utils::findNearestIndex(
    partial_trajectory_.points, current_pose_.pose.position);
  size_t end_index_partial = partial_trajectory_.points.size() - 1;
  if (nero_exit_active_ && nero_predicted_hold_s() > 0.0) {
    // The way out of a spot is one piece of 20 m, and all of it was free when it was planned. What is on it now counts once the vehicle
    // would be there in the time it needs to stop: 3.3 s from kNeroExitInLaneMps at 0.6 m/s2, and a few cycles. Until then it may have
    // gone: a car that has driven past is on the way until it has left all 20 m. (Who moves is judged in neroPredictedHold.)
    constexpr double stop_s = 4.0;  // [s]
    const auto times = neroEarliestAt(nearest_index_partial);
    const auto later = std::upper_bound(times.begin(), times.end(), stop_s);
    end_index_partial = nearest_index_partial + static_cast<size_t>(later - times.begin()) - 1;
  }
  const auto forward_trajectory = utils::get_partial_trajectory(
    partial_trajectory_, nearest_index_partial, end_index_partial, get_clock());

  bool is_obs_found = false;
  const size_t lead_end = nero_lead_end_ < 0 ? 0 : static_cast<size_t>(nero_lead_end_);
  if (nero_lead_end_ >= 0 && prev_target_index_ + nearest_index_partial <= lead_end) {
    // NERO_FREESPACE_START_ESCAPE / NERO_FREESPACE_STALL_S: the straight move first is checked as it was planned (what
    // it moves away from never counts, anything new on its way does); the rest of this partial trajectory as usual
    const auto & e = trajectory_.points.at(lead_end).pose;
    const double yaw = tf2::getYaw(current_pose_.pose.orientation);
    const double left = std::abs(
      (e.position.x - current_pose_.pose.position.x) * std::cos(yaw) +
      (e.position.y - current_pose_.pose.position.y) * std::sin(yaw));
    is_obs_found = !neroStraightFree(current_pose_.pose, nero_lead_back_, left);
    PoseArray rest;
    rest.header = forward_trajectory.header;
    for (size_t k = lead_end + 1; k <= prev_target_index_ + end_index_partial; ++k) {
      rest.poses.push_back(trajectory_.points.at(k).pose);
    }
    if (!is_obs_found && !rest.poses.empty()) is_obs_found = algo_->hasObstacleOnTrajectory(rest);
  } else {
    is_obs_found = algo_->hasObstacleOnTrajectory(utils::trajectory_to_pose_array(forward_trajectory));
  }

  is_obs_found = is_obs_found || realBodyMeetsObstacle();

  if (!is_obs_found) {
    obs_found_time_ = {};
    return false;
  }

  if (!obs_found_time_) obs_found_time_ = get_clock()->now();

  return (get_clock()->now() - obs_found_time_.get()).seconds() > node_param_.th_obstacle_time_sec;
}

// The plan is free with vehicle_shape_margin_m / 2 on every side of the vehicle, but the vehicle is not exactly on it: after a change of
// direction up to 0.3 m beside it were measured, more than that margin. So the vehicle's own body is looked at too: as it stands beside
// the plan now it is carried along it for as far as it needs to stop, and half of the plan's margin has to stay free around it.
// What it covers already (a person who has stepped close, a return on its own body) cannot be avoided any more and does not count. A side
// on which something was nearer than that margin already when this piece of the plan began (a parked neighbour, the wall it leaves) must
// only not get any nearer than it was then: measured once for the piece, or it would creep up to it cycle by cycle.
bool FreespacePlannerNode::realBodyMeetsObstacle()
{
  constexpr double reaction = 0.5;      // [s] from a new map to the brake
  constexpr double deceleration = 0.6;  // [m/s2] of the stop when something is on the path, measured on the vehicle
  constexpr double jitter = 0.03;       // [m] nearer by less than this is the noise of position and cells
  constexpr double step = 0.1;          // [m] a cell: the points of a searched plan are 0.5 m apart

  const auto & points = partial_trajectory_.points;
  if (!occupancy_grid_ || points.size() < 2) return false;
  const size_t nearest = autoware::motion_utils::findNearestIndex(points, current_pose_.pose.position);
  const double speed = std::max(
    odom_ ? std::abs(odom_->twist.twist.linear.x) : 0.0,
    std::abs(static_cast<double>(points.at(nearest).longitudinal_velocity_mps)));
  const double stop = speed * reaction + speed * speed / (2.0 * deceleration);

  // the plan from beside the vehicle to where it can stand
  std::vector<double> length{0.0};
  for (size_t i = 1; i < points.size(); ++i) {
    length.push_back(length.back() + autoware_utils::calc_distance2d(points.at(i - 1), points.at(i)));
  }
  const auto plan_at = [&points, &length](const double s) {
    const size_t i = std::clamp<size_t>(
      std::upper_bound(length.begin(), length.end(), s) - length.begin(), 1, points.size() - 1);
    const double piece = length.at(i) - length.at(i - 1);
    return autoware_utils::calc_interpolated_pose(
      points.at(i - 1).pose, points.at(i).pose, piece > 1e-6 ? (s - length.at(i - 1)) / piece : 1.0, false);
  };
  double begin = length.at(nearest);
  for (double s = std::max(0.0, begin - 0.5); s <= std::min(length.back(), length.at(nearest) + 0.5); s += 0.02) {
    const auto & here = current_pose_.pose;
    if (autoware_utils::calc_distance2d(plan_at(s), here) < autoware_utils::calc_distance2d(plan_at(begin), here)) begin = s;
  }
  const double end = std::min(length.back(), begin + stop);

  // the body's middle and heading now and at the plan's points up to there
  struct Body
  {
    double x, y, c, s;
  };
  const double front = vehicle_shape_.length - vehicle_shape_.base2back;
  const double middle = 0.5 * (front - vehicle_shape_.base2back);
  const auto body_at = [middle](const geometry_msgs::msg::Pose & pose) {
    const double yaw = tf2::getYaw(pose.orientation);
    return Body{
      pose.position.x + middle * std::cos(yaw), pose.position.y + middle * std::sin(yaw), std::cos(yaw), std::sin(yaw)};
  };
  const auto beside_plan = autoware_utils::inverse_transform_pose(current_pose_.pose, plan_at(begin));
  const auto now = body_at(current_pose_.pose);
  std::vector<Body> way;
  for (double s = begin; s < end + step; s += step) {
    way.push_back(body_at(autoware_utils::transform_pose(beside_plan, plan_at(std::min(s, end)))));
  }

  // how far a place is from the body, and on which side of it: what is beside its line of travel is passed, what is on it is met
  enum Side : size_t { LEFT, RIGHT, FRONT, REAR };
  const double half_length = 0.5 * vehicle_shape_.length;
  const double half_width = 0.5 * vehicle_shape_.width;
  const auto look = [half_length, half_width](const Body & at_pose, const std::array<double, 2> & at) {
    const double u = at_pose.c * (at[0] - at_pose.x) + at_pose.s * (at[1] - at_pose.y);
    const double v = -at_pose.s * (at[0] - at_pose.x) + at_pose.c * (at[1] - at_pose.y);
    const double distance = std::hypot(std::max(0.0, std::abs(u) - half_length), std::max(0.0, std::abs(v) - half_width));
    const Side side = std::abs(v) > half_width ? (v > 0.0 ? LEFT : RIGHT) : (u > 0.0 ? FRONT : REAR);
    return std::make_pair(distance, side);
  };

  // the occupied cells it could reach, without those under the body now
  const auto & info = occupancy_grid_->info;
  const double room = 0.25 * node_param_.vehicle_shape_margin_m + 0.5 * info.resolution;  // to a cell's middle
  const double reach = stop + std::hypot(half_length, half_width) + room;
  const double grid_yaw = tf2::getYaw(info.origin.orientation);
  const double gc = std::cos(grid_yaw);
  const double gs = std::sin(grid_yaw);
  const double dx = now.x - info.origin.position.x;
  const double dy = now.y - info.origin.position.y;
  const auto first = [&](const double at) { return std::max(0, static_cast<int>((at - reach) / info.resolution)); };
  const auto last = [&](const double at, const unsigned size) {
    return std::min(static_cast<int>(size) - 1, static_cast<int>((at + reach) / info.resolution));
  };
  const double column = gc * dx + gs * dy;
  const double row = -gs * dx + gc * dy;
  const int threshold = static_cast<int>(get_parameter("obstacle_threshold").as_int());
  std::vector<std::array<double, 2>> taken;  // their middles
  std::array<double, 4> keep{room, room, room, room};
  for (int j = first(row); j <= last(row, info.height); ++j) {
    for (int i = first(column); i <= last(column, info.width); ++i) {
      const int8_t cost = occupancy_grid_->data[j * info.width + i];
      if (cost >= 0 && cost < threshold) continue;
      const double lx = (i + 0.5) * info.resolution;
      const double ly = (j + 0.5) * info.resolution;
      const std::array<double, 2> at{
        info.origin.position.x + gc * lx - gs * ly, info.origin.position.y + gs * lx + gc * ly};
      const auto [distance, side] = look(now, at);
      if (distance <= 0.0) continue;
      keep[side] = std::min(keep[side], distance - jitter);
      taken.push_back(at);
    }
  }

  // what each side had when this piece of the plan began
  const auto & plan_stamp = trajectory_.header.stamp;
  if (!piece_room_ || piece_room_->plan != rclcpp::Time(plan_stamp).nanoseconds() || piece_room_->from != prev_target_index_) {
    piece_room_ = PieceRoom{rclcpp::Time(plan_stamp).nanoseconds(), prev_target_index_, keep};
  }

  return std::any_of(way.begin(), way.end(), [&](const Body & body) {
    return std::any_of(taken.begin(), taken.end(), [&](const auto & at) {
      const auto [distance, side] = look(body, at);
      return distance <= 0.0 || distance < piece_room_->keep[side];
    });
  });
}

void FreespacePlannerNode::updateTargetIndex()
{
  no_way_on_ = false;
  // NERO_FREESPACE_ONE_MOVE split: the straight after the arc (the same gear) takes over while the vehicle still rolls
  // slowly into the arc's end, as a driver unwinds the wheel on the move: no standstill (upstream waits th_stopped_time
  // standing, then the steering turns back at standstill, then the chassis breaks away: 3.2 s in the sim)
  if (
    nero_one_move_plan_ && nero_one_move().split && target_index_ + 1 < trajectory_.points.size() && odom_ &&
    (trajectory_.points.at(target_index_).longitudinal_velocity_mps < 0.0) ==
      (trajectory_.points.back().longitudinal_velocity_mps < 0.0) &&
    autoware_utils::calc_distance2d(trajectory_.points.at(target_index_).pose, current_pose_.pose) < 0.35 &&
    std::abs(odom_->twist.twist.linear.x) < 0.45) {
    prev_target_index_ = target_index_;
    target_index_ = utils::get_next_target_index(trajectory_.points.size(), reversing_indices_, target_index_);
    RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_ONE_MOVE] rolling on into the straight (%.2f m/s)",
                odom_->twist.twist.linear.x);
    return;
  }
  // NERO_PARK_SWING: the reverse takes over while the robot still rolls into the swing's end (as NERO_FREESPACE_ROLL_IN
  // does at lane driving's stop): its path goes out at 0 m/s until the robot stands, so the wheels turn to it on the move
  // (n1 12-13: the standstill switch stood 3.0 s: 1.0 s stopped, then the wheels from -0.16 to +0.35 rad at standstill)
  if (
    nero_swing_plan_ && target_index_ == nero_swing_fwd_end_ && target_index_ + 1 < trajectory_.points.size() &&
    odom_ && odom_->twist.twist.linear.x > -0.01 && odom_->twist.twist.linear.x < 0.45 &&
    autoware_utils::calc_distance2d(trajectory_.points.at(target_index_).pose, current_pose_.pose) < 0.35) {
    prev_target_index_ = target_index_;
    target_index_ = utils::get_next_target_index(trajectory_.points.size(), reversing_indices_, target_index_);
    nero_roll_in_hold_ = true;
    RCLCPP_INFO(
      get_logger(), "[NERO_PARK_SWING] the reverse takes over while the robot rolls into the swing's end (%.2f m/s)",
      odom_->twist.twist.linear.x);
    return;
  }
  if (!utils::is_stopped(odom_buffer_, node_param_.th_stopped_velocity_mps)) {
    return;
  }

  const auto is_near_target = utils::is_near_target(
    trajectory_.points.at(target_index_).pose, current_pose_.pose,
    node_param_.th_arrived_distance_m);

  if (!is_near_target) return;

  const auto new_target_index =
    utils::get_next_target_index(trajectory_.points.size(), reversing_indices_, target_index_);

  if (new_target_index == target_index_) {
    if (nero_repark_deg() > 0.0 && nero_straight_in_m() > 0.0 && nero_reparks_ < 1) {
      const auto & end_pose = trajectory_.points.back().pose;
      const double dyaw = std::abs(autoware_utils::normalize_radian(
        tf2::getYaw(end_pose.orientation) - tf2::getYaw(current_pose_.pose.orientation)));
      // NERO_FREESPACE_PARKED_BOX: once more only when the footprint is outside the box, not for degrees alone
      std::string box_why;
      const bool parked = nero_parked_box().on && neroParkedEnough(current_pose_.pose, end_pose, box_why);
      if (nero_parked_box().on) {
        RCLCPP_INFO(
          get_logger(), "[NERO_FREESPACE_PARKED_BOX] finished %.1f deg off the planned heading: %s: %s",
          dyaw * 180.0 / M_PI, box_why.c_str(), parked ? "parked" : "parking once more");
      }
      if (nero_parked_box().on ? !parked : dyaw > nero_repark_deg() * M_PI / 180.0) {
        ++nero_reparks_;
        nero_repark_back_ = trajectory_.points.back().longitudinal_velocity_mps < 0.0;
        RCLCPP_INFO(
          get_logger(), "[NERO_FREESPACE_REPARK_DEG] %.1f deg off the planned heading: parking once more",
          dyaw * 180.0 / M_PI);
        // A search that finds nothing clears the plan (reset()); the finished one is what staying needs: onTimer() cuts
        // its piece out of it right after this, and the stop trajectory of a finished parking is made from that piece
        // (car 12-22 16:15: point 94 of an empty plan, parking_container aborted, every trip refused until a restart)
        const auto finished = trajectory_;
        const auto finished_partial = partial_trajectory_;
        const auto finished_reversing = reversing_indices_;
        const auto finished_prev = prev_target_index_;
        const auto finished_target = target_index_;
        const auto finished_swing_end = nero_exit_swing_end_;
        nero_repark_now_ = true;
        neroPlanWithHold();  // NERO_FREESPACE_SEARCH_HOLD
        nero_repark_now_ = false;
        if (trajectory_.points.size() > 1) return;
        trajectory_ = finished;
        partial_trajectory_ = finished_partial;
        reversing_indices_ = finished_reversing;
        prev_target_index_ = finished_prev;
        target_index_ = finished_target;
        nero_exit_swing_end_ = finished_swing_end;
        RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_REPARK_DEG] no plan: staying");
      }
    }
    // Finished publishing all partial trajectories
    is_completed_ = true;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "Freespace planning completed");
  } else if (changesDirectionAt(target_index_) && !(nero_one_move_plan_ || nero_swing_plan_ || nero_pass_plan_)) {
    planOnFromTurningPoint();
  } else {
    // Switch to next partial trajectory
    prev_target_index_ = target_index_;
    target_index_ = new_target_index;
  }
}

// (a piece can also end where the plan goes on in the same direction: at the straight into the goal)
bool FreespacePlannerNode::changesDirectionAt(const size_t index) const
{
  const auto & points = trajectory_.points;
  return index > 0 && index + 1 < points.size() &&
         (points.at(index - 1).longitudinal_velocity_mps < 0.0) != (points.at(index + 1).longitudinal_velocity_mps < 0.0);
}

// At a change of direction the vehicle stands up to 0.3 m short of the turning point, and beside it. The search's next piece begins at
// the turning point: what was planned round something would be driven from a place nobody looked at. So the way on is planned from where
// the vehicle stands. As long as there is none it stays standing and looks again; the old way is not driven instead.
// (The moves that are built and not searched - the one move, the swing, the pass - lead into each other as they were built.)
void FreespacePlannerNode::planOnFromTurningPoint()
{
  constexpr double again_after = 1.0;  // [s] a search that finds nothing takes up to its time limit
  no_way_on_ = true;
  if (turning_point_tries_ > 0 && get_clock()->now().seconds() - turning_point_tried_at_ < again_after) return;

  const int tries = turning_point_tries_ + 1;
  const auto kept = currentPlan();
  trajectory_.points.clear();
  at_turning_point_ = true;
  nero_lead_in_now_ = tries > 1;  // where the search's own first piece does not fit a straight move may
  neroPlanWithHold();
  at_turning_point_ = false;
  nero_lead_in_now_ = false;  // asked of this search alone, also when it ended before it began
  if (trajectory_.points.size() > 1) {
    no_way_on_ = false;
    turning_point_tries_ = 0;
    RCLCPP_INFO(get_logger(), "change of direction: the way on is planned from where the vehicle stands");
    return;
  }
  takeBack(kept);
  no_way_on_ = true;
  turning_point_tries_ = tries;
  turning_point_tried_at_ = get_clock()->now().seconds();
  RCLCPP_INFO(
    get_logger(), "change of direction: no way on from where the vehicle stands (try %d): staying, again in %.0f s", tries,
    again_after);
}

// How many points of the partial trajectory from `nearest` on are the swing out of the spot: up to where the one move is split from its
// straight, and never past the pose beside the middle, where every way out ended before it went on along the lane.
size_t FreespacePlannerNode::neroExitSwingAhead(const size_t nearest) const
{
  // (nero_exit_swing_end_ counts in the whole trajectory, the partial one starts at prev_target_index_)
  const size_t end = nero_exit_swing_end_ > prev_target_index_ ? nero_exit_swing_end_ - prev_target_index_ : 0;
  const auto & points = partial_trajectory_.points;
  size_t i = nearest;
  while (i < std::min(end, points.size()) &&
         !(nero_exit_via_ && autoware_utils::calc_longitudinal_deviation(*nero_exit_via_, points.at(i).pose.position) > 0.0)) {
    ++i;
  }
  return i - nearest;
}

bool FreespacePlannerNode::neroPredictedHold()
{
  const auto release = [this]() {
    // NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S: clear for <s> in a row before going on
    if (
      nero_holding_ && nero_predicted_hold_release_s() > 0.0 &&
      get_clock()->now().seconds() - nero_hold_last_t_ < nero_predicted_hold_release_s()) {
      return true;
    }
    if (nero_holding_) {
      RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_PREDICTED_HOLD_S] clear: going on");
    }
    nero_holding_ = false;
    nero_hold_swing_ = false;
    return false;
  };
  if (!nero_objects_ || partial_trajectory_.points.size() < 2) return release();
  // only before a partial trajectory starts (standing); once moving the vehicle finishes it
  // (NERO_FREESPACE_PREDICTED_HOLD_MOVING: also while moving)
  // (NERO_PARK_SWING: the swing's start is judged rolling too, below)
  const bool nero_rolling_skip =
    !nero_predicted_hold_moving() && !utils::is_stopped(odom_buffer_, node_param_.th_stopped_velocity_mps);
  if (nero_rolling_skip && !(nero_swing_plan_ && !nero_pass_plan_ && prev_target_index_ == 0)) {
    return release();
  }
  if (nero_objects_->header.frame_id != partial_trajectory_.header.frame_id) return release();

  double horizon = nero_predicted_hold_s();
  const double m = node_param_.vehicle_shape_margin_m / 2.0;
  const double front = vehicle_shape_.length - vehicle_shape_.base2back + m;
  const double rear = vehicle_shape_.base2back + m;
  const double half_w = vehicle_shape_.width / 2.0 + m;
  const auto now_fp = nero_quad(current_pose_.pose, front, rear, half_w);
  std::vector<NeroQuad> path_fp;
  const size_t nearest =
    autoware::motion_utils::findNearestIndex(partial_trajectory_.points, current_pose_.pose.position);
  for (size_t i = nearest; i < partial_trajectory_.points.size(); ++i) {
    path_fp.push_back(nero_quad(partial_trajectory_.points.at(i).pose, front, rear, half_w));
  }
  // On the way out of a spot (one piece of 20 m), along the lane a road user counts where it is on the way when the vehicle can be there:
  // not where it has been and gone <margin> s before that. A car that drives on ahead is let go once it is past; one that comes towards
  // the vehicle counts all along the way, however far it is.
  // The swing out of the spot is judged whole, as the first move was before the way out became one piece: whoever is on it in the seconds
  // looked ahead counts, so a car that has driven past is waited for until it has left the swing. (Reviewer's program, 2400 runs with a
  // second car seen late: started 0.7 s sooner, by the time rule alone, 20 contacts and 79 drivers braking over 4 m/s2; judged whole 2
  // and 23, the same runs as with the first move of its own.)
  const auto path_t = neroEarliestAt(nearest);
  const size_t swing_ahead = neroExitSwingAhead(nearest);
  const auto comes_towards = [&](const size_t i, const double user_way) {  // where they meet, not where the vehicle points now
    return nero_exit_active_ && i < path_t.size() &&
           std::cos(tf2::getYaw(partial_trajectory_.points.at(nearest + i).pose.orientation) - user_way) < 0.0;
  };
  // Before the vehicle has left the spot: a car in the lane ahead that has just stopped, or would stand if it braked now, has not left. Is
  // there room for the vehicle behind it, also when it backs up? If not, the vehicle waits in the spot and not in the lane. The way counts
  // up to where it runs along the car's. A parked car has not driven past: it does not count, nor one that points across the lane.
  const bool in_spot =
    nero_exit_active_ && neroInRegisteredSpot(current_pose_.pose.position.x, current_pose_.pose.position.y);
  const auto no_room_behind = [&](const autoware_perception_msgs::msg::PredictedObject & car, const double v, const double drift) {
    auto stands = car.kinematics.initial_pose_with_covariance.pose;
    const double way = tf2::getYaw(stands.orientation) + drift;
    stands.position.x += v * v / (2.0 * kExitCarBrakesMps2) * std::cos(way);
    stands.position.y += v * v / (2.0 * kExitCarBrakesMps2) * std::sin(way);
    stands.orientation = autoware_utils::create_quaternion_from_yaw(way);
    const double lane = tf2::getYaw(partial_trajectory_.points.back().pose.orientation);
    if (std::cos(way - lane) < std::cos(autoware_utils::deg2rad(kFollowerSameWayDeg))) return false;
    const double half_length = 0.5 * car.shape.dimensions.x;
    const auto body = nero_quad(stands, half_length, half_length + kExitRollBackM, 0.5 * car.shape.dimensions.y);
    for (size_t i = 0; i < path_fp.size(); ++i) {
      if (nero_overlap(body, path_fp.at(i))) return true;
      const double off = tf2::getYaw(partial_trajectory_.points.at(nearest + i).pose.orientation) - way;
      if (std::cos(off) > std::cos(autoware_utils::deg2rad(kExitAlongDeg))) break;
    }
    return false;
  };
  const auto meets = [&](const size_t i, const double t, const double user_way, const double margin) {
    return !nero_exit_active_ || i < swing_ahead || i >= path_t.size() || t >= path_t.at(i) - margin ||
           comes_towards(i, user_way);
  };
  // NERO_PARK_SWING: at the swing's start (< 0.5 m into it, standing or still rolling in from lane driving: with
  // NERO_SCSEL_PARK_ROLL + NERO_FREESPACE_ROLL_IN the robot can roll straight into the swing), the crossing is judged
  // whole: every footprint of the swing AND of the reverse after it, against <gap s> of each road user's predicted path
  // (it never starts across the far lane in front of a car that would reach it before the robot is back in the spot)
  bool swing_gap = false;
  if (
    nero_swing_plan_ && !nero_pass_plan_ && prev_target_index_ == 0 && target_index_ == nero_swing_fwd_end_ &&
    (std::abs(autoware::motion_utils::calcSignedArcLength(partial_trajectory_.points, 0, nearest)) < 0.5 ||
     (nero_holding_ && nero_hold_swing_))) {
    // (izpark-8: once the gap rule holds, it judges the swing whole until it clears, also when the robot rolled on past
    // 0.5 m while stopping for it; n3 12-13: the rule lapsed at 0.5 m, the 8 s check let it go on, then stopped it)
    swing_gap = true;
    horizon = std::max(horizon, nero_swing().gap);
    for (size_t i = partial_trajectory_.points.size(); i < trajectory_.points.size(); ++i) {
      path_fp.push_back(nero_quad(trajectory_.points.at(i).pose, front, rear, half_w));
    }
  }
  if (nero_rolling_skip && !swing_gap) return release();
  // NERO_FREESPACE_PREDICTED_HOLD_S 2nd field: for slow road users, the following segments in the same gear too
  std::vector<NeroQuad> path_fp_ahead = path_fp;
  if (!swing_gap && nero_predicted_hold_ahead_mps() > 0.0 && !partial_trajectory_.points.empty()) {
    const bool back = partial_trajectory_.points.front().longitudinal_velocity_mps < 0.0;
    for (size_t i = target_index_ + 1; i < trajectory_.points.size(); ++i) {
      const double vi = trajectory_.points.at(i).longitudinal_velocity_mps;
      if (vi != 0.0 && (vi < 0.0) != back) break;
      path_fp_ahead.push_back(nero_quad(trajectory_.points.at(i).pose, front, rear, half_w));
    }
  }

  for (const auto & o : nero_objects_->objects) {
    const auto & k = o.kinematics;
    const double v = std::hypot(
      k.initial_twist_with_covariance.twist.linear.x, k.initial_twist_with_covariance.twist.linear.y);
    const double drift = v < 0.5 ? 0.0 : std::atan2(
                                           k.initial_twist_with_covariance.twist.linear.y,
                                           k.initial_twist_with_covariance.twist.linear.x);
    const auto moved = nero_car_moved_at_.find(o.object_id.uuid);
    const bool drives_or_did =
      v >= 0.5 || (moved != nero_car_moved_at_.end() && get_clock()->now().seconds() - moved->second < kExitStandingCarS);
    const bool no_room =
      in_spot && drives_or_did && nero_in_a_car(o) && std::cos(drift) > 0.0 && no_room_behind(o, v, drift);
    if (v < 0.5 && !no_room) continue;  // standing / creeping: the costmap check handles it
    const double ol = o.shape.dimensions.x / 2.0 + 0.3;
    const double ow = o.shape.dimensions.y / 2.0 + 0.3;
    std::vector<std::pair<double, geometry_msgs::msg::Pose>> poses{
      {0.0, k.initial_pose_with_covariance.pose}};
    const autoware_perception_msgs::msg::PredictedPath * best = nullptr;
    for (const auto & p : k.predicted_paths) {
      if (!best || p.confidence > best->confidence) best = &p;
    }
    if (best) {
      const double dt = rclcpp::Duration(best->time_step).seconds();
      for (size_t i = 0; i < best->path.size() && dt > 0.0 && i * dt <= horizon; ++i) {
        poses.emplace_back(i * dt, best->path.at(i));
      }
    }
    bool in_path = false;
    bool in_now = false;
    double t_hit = 0.0;
    std::vector<NeroQuad> way;
    // (people and two-wheelers do not keep to a lane nor to a prediction, and a car may have none: everywhere the vehicle can be in the
    // seconds it looks ahead)
    const double margin = nero_in_a_car(o) && best && best->path.size() > 1 ? kExitClearS : horizon;
    bool towards = false;
    for (const auto & [t, pose] : poses) {
      const auto oq = nero_quad(pose, ol, ol, ow);
      way.push_back(oq);
      if (nero_overlap(oq, now_fp)) in_now = true;
      if (!in_path) {
        const auto & fps = v < nero_predicted_hold_ahead_mps() ? path_fp_ahead : path_fp;
        const double user_way = tf2::getYaw(pose.orientation) + drift;
        for (size_t i = 0; i < fps.size(); ++i) {
          if (nero_overlap(oq, fps.at(i)) && meets(i, t, user_way, margin)) {
            towards = towards || comes_towards(i, user_way);
            in_path = true;
            t_hit = t;
            break;
          }
        }
      }
    }
    // NERO_FREESPACE_PREDICTED_HOLD_MOVING: already in its way, the vehicle goes on only when that does not take it
    // deeper in (along its lane in front of a car behind: the same depth); nosing further into the way of a car it saw
    // late, it stops (sim, cars parked on both sides: a car first seen 16 m away, the robot went on 0.4 m deeper)
    bool deeper = false;
    if (in_path && in_now && nero_predicted_hold_moving()) {
      double ahead = 0.0;
      size_t k = nearest;
      while (k + 1 < partial_trajectory_.points.size() && ahead < 0.5) {
        ahead += autoware_utils::calc_distance2d(
          partial_trajectory_.points.at(k).pose, partial_trajectory_.points.at(k + 1).pose);
        ++k;
      }
      const int d_now = nero_depth(current_pose_.pose, front, rear, half_w, way);
      const int d_next = nero_depth(partial_trajectory_.points.at(k).pose, front, rear, half_w, way);
      deeper = d_next > d_now;
      // nor while it is beside or in front of the vehicle: its body (now) on the next 2 m of the path
      double s_ahead = 0.0;
      for (size_t i = nearest; i < partial_trajectory_.points.size() && s_ahead <= 2.0 && !deeper; ++i) {
        if (i > nearest) {
          s_ahead += autoware_utils::calc_distance2d(
            partial_trajectory_.points.at(i - 1).pose, partial_trajectory_.points.at(i).pose);
        }
        deeper = nero_overlap(way.front(), path_fp.at(i - nearest));
      }
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "[NERO_FREESPACE_PREDICTED_HOLD_MOVING] in the way of a road user (%.1f m/s): depth %d now, %d %.1f m on "
        "(%zu -> %zu of %zu): %s",
        v, d_now, d_next, ahead, nearest, k, partial_trajectory_.points.size(), deeper ? "holding" : "going on");
    }
    const bool in_its_way = in_path && (!in_now || deeper || towards);
    if (no_room || in_its_way) {
      if (!nero_holding_ && !in_its_way) {
        RCLCPP_INFO(
          get_logger(), "[NERO_FREESPACE_PREDICTED_HOLD_S] holding: no room yet behind the car ahead (%.1f m/s, %.1f m away)", v,
          autoware_utils::calc_distance2d(k.initial_pose_with_covariance.pose, current_pose_.pose));
      } else if (!nero_holding_) {
        RCLCPP_INFO(
          get_logger(),
          "[NERO_FREESPACE_PREDICTED_HOLD_S] holding: a road user (label %d, %.1f m/s, %.1f m away) "
          "crosses the next move within %.1f s%s",
          o.classification.empty() ? -1 : static_cast<int>(o.classification.front().label), v,
          autoware_utils::calc_distance2d(k.initial_pose_with_covariance.pose, current_pose_.pose),
          t_hit, swing_gap ? " [NERO_PARK_SWING] (the swing + the reverse, waiting for a gap)" : "");
      }
      nero_holding_ = true;
      // (the room behind a car that drives away only grows: going on needs no NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S)
      if (in_its_way) nero_hold_last_t_ = get_clock()->now().seconds();
      if (swing_gap) nero_hold_swing_ = true;
      return true;
    }
  }
  return release();
}

// NERO_FREESPACE_FINISH_SHORT: true = trajectory_ now runs on straight behind its end (target_index_ moved to it)
bool FreespacePlannerNode::neroFinishShort(const double len)
{
  if (trajectory_.points.size() < 2 || target_index_ + 1 < trajectory_.points.size()) return false;
  const auto & end = trajectory_.points.back();
  if (end.longitudinal_velocity_mps > 0.0) return false;
  const double eyaw = tf2::getYaw(end.pose.orientation);
  // a straight: the rest of the move within 3 deg of its end heading
  const size_t i0 =
    autoware::motion_utils::findNearestIndex(partial_trajectory_.points, current_pose_.pose.position);
  for (size_t i = i0; i < partial_trajectory_.points.size(); ++i) {
    const double d = autoware_utils::normalize_radian(
      tf2::getYaw(partial_trajectory_.points.at(i).pose.orientation) - eyaw);
    if (std::abs(d) > 3.0 * M_PI / 180.0) return false;
  }
  // still short of the goal (it lies behind the vehicle along the reverse)
  const double c = std::cos(eyaw);
  const double sn = std::sin(eyaw);
  const auto & g = goal_pose_.pose.position;
  const auto & p = current_pose_.pose.position;
  const double short_m = -((g.x - p.x) * c + (g.y - p.y) * sn);
  if (short_m <= nero_finish_short_m()) return false;
  const double need = kNeroStartRevM + 0.15 - len;
  if (need <= 0.0) return false;
  double v = 0.0;
  for (const auto & q : trajectory_.points) v = std::min(v, static_cast<double>(q.longitudinal_velocity_mps));
  if (v >= 0.0) return false;
  Trajectory run_on;
  run_on.header = trajectory_.header;
  const int n = static_cast<int>(std::ceil(need / 0.1));
  for (int k = 1; k <= n; ++k) {
    auto q = end;
    const double d = std::min(need, 0.1 * k);
    q.pose.position.x -= d * c;
    q.pose.position.y -= d * sn;
    run_on.points.push_back(q);
  }
  if (algo_->hasObstacleOnTrajectory(utils::trajectory_to_pose_array(run_on))) {
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_FINISH_SHORT] %.2f m short of the goal, the run-on behind it is not free: planning again",
      short_m);
    return false;
  }
  trajectory_.points.back().longitudinal_velocity_mps = v;
  for (size_t k = 0; k < run_on.points.size(); ++k) {
    run_on.points.at(k).longitudinal_velocity_mps = (k + 1 == run_on.points.size()) ? 0.0 : v;
    trajectory_.points.push_back(run_on.points.at(k));
  }
  target_index_ = trajectory_.points.size() - 1;
  nero_finish_extended_ = true;
  RCLCPP_INFO(
    get_logger(),
    "[NERO_FREESPACE_FINISH_SHORT] stopped %.2f m short of the goal with %.2f m of the last straight left (too short to "
    "start): it runs on %.2f m behind its end (free), once",
    short_m, len, need);
  return true;
}

bool FreespacePlannerNode::neroParkedEnough(
  const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Pose & ref, std::string & why)
{
  const auto & b = nero_parked_box();
  const double front = vehicle_shape_.length - vehicle_shape_.base2back;
  const double rear = vehicle_shape_.base2back;
  const double half_w = vehicle_shape_.width / 2.0;
  const double ryaw = tf2::getYaw(ref.orientation);
  const double dyaw = autoware_utils::normalize_radian(tf2::getYaw(pose.orientation) - ryaw);
  // the real footprint's corners in the planned end pose's frame (u along its heading, v to its left)
  const auto q = nero_quad(pose, front, rear, half_w);
  double u_max = -1e9, u_min = 1e9, v_abs = 0.0;
  for (const auto & c : q) {
    const double dx = c[0] - ref.position.x;
    const double dy = c[1] - ref.position.y;
    const double u = std::cos(ryaw) * dx + std::sin(ryaw) * dy;
    const double v = -std::sin(ryaw) * dx + std::cos(ryaw) * dy;
    u_max = std::max(u_max, u);
    u_min = std::min(u_min, u);
    v_abs = std::max(v_abs, std::abs(v));
  }
  const double out = u_max - front;    // > 0: reaches further out than planned
  const double deep = -rear - u_min;   // > 0: deeper than planned
  char buf[200];
  std::snprintf(
    buf, sizeof(buf), "footprint %.2f m out / %.2f m deep of the planned one, corners within %.2f m of its axis, %.1f deg",
    out, deep, v_abs, std::abs(dyaw) * 180.0 / M_PI);
  why = buf;
  return out <= b.front && deep <= b.front && v_abs <= b.side && std::abs(dyaw) <= b.deg * M_PI / 180.0;
}

bool FreespacePlannerNode::neroStraightFree(
  const geometry_msgs::msg::Pose & start, const bool back, const double len)
{
  if (!occupancy_grid_) return false;
  const auto & g = *occupancy_grid_;
  const double res = g.info.resolution;
  const int threshold = static_cast<int>(get_parameter("obstacle_threshold").as_int());
  const double m = node_param_.vehicle_shape_margin_m / 2.0;
  const double front = vehicle_shape_.length - vehicle_shape_.base2back;
  const double rear = vehicle_shape_.base2back;
  const double half_w = vehicle_shape_.width / 2.0;
  const double yaw = tf2::getYaw(start.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double gyaw = tf2::getYaw(g.info.origin.orientation);
  const double gc = std::cos(gyaw);
  const double gs = std::sin(gyaw);
  // the area the move adds to the footprint (forward: ahead of the front; reversing: behind the rear), for the real
  // footprint (cell centres inside) and its margin (cells reaching into it); what the start already stands next to
  // (the wall the vehicle moves away from) is left behind and never counts
  const double r0 = back ? -rear - len : front;
  const double r1 = back ? -rear : front + len;
  const double m0 = back ? -rear - len - m : front;
  const double m1 = back ? -rear : front + len + m;
  for (unsigned j = 0; j < g.info.height; ++j) {
    for (unsigned i = 0; i < g.info.width; ++i) {
      const int8_t val = g.data[j * g.info.width + i];
      if (val >= 0 && val < threshold) continue;
      const double lx = (i + 0.5) * res;
      const double ly = (j + 0.5) * res;
      const double x = g.info.origin.position.x + gc * lx - gs * ly - start.position.x;
      const double y = g.info.origin.position.y + gs * lx + gc * ly - start.position.y;
      const double u = c * x + s * y;
      const double v = -s * x + c * y;
      if (u >= r0 && u <= r1 && std::abs(v) <= half_w) return false;
      const double h = res / 2.0;
      if (u >= m0 - h && u <= m1 + h && std::abs(v) <= half_w + m + h) return false;
    }
  }
  return true;
}

bool FreespacePlannerNode::neroLeadIn(
  const geometry_msgs::msg::Pose & start, const bool start_blocked,
  std::vector<autoware::freespace_planning_algorithms::PlannerWaypoint> & lead, std::string & why)
{
  lead.clear();
  if (!occupancy_grid_) return false;
  const double yaw = tf2::getYaw(start.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  // forward >= 1.5 m / reversing >= 1.0 m first (MPC 1 m / PID 0.5 m from standstill), longer ones after
  const std::array<std::pair<bool, double>, 6> cands{
    {{false, 1.5}, {true, 1.0}, {false, 2.0}, {true, 1.5}, {false, 2.5}, {true, 2.0}}};
  for (const auto & [back, len] : cands) {
    if (!neroStraightFree(start, back, len)) {
      why += std::string(back ? "rev " : "fwd ") + std::to_string(len).substr(0, 3) + " m blocked; ";
      continue;
    }
    geometry_msgs::msg::Pose end = start;
    const double d = back ? -len : len;
    end.position.x += c * d;
    end.position.y += s * d;
    geometry_msgs::msg::PoseArray a;
    a.poses.push_back(end);
    if (algo_->hasObstacleOnTrajectory(a)) {
      why += std::string(back ? "rev " : "fwd ") + std::to_string(len).substr(0, 3) + " m ends inside the margin; ";
      continue;
    }
    const int n = static_cast<int>(std::ceil(len / 0.25));
    for (int k = 0; k <= n; ++k) {
      autoware::freespace_planning_algorithms::PlannerWaypoint wp;
      wp.pose.header.frame_id = occupancy_grid_->header.frame_id;
      wp.pose.pose = start;
      wp.pose.pose.position.x += c * d * k / n;
      wp.pose.pose.position.y += s * d * k / n;
      wp.is_back = back;
      lead.push_back(wp);
    }
    why = std::string(back ? "reversing " : "forward ") + std::to_string(len).substr(0, 3) + " m straight" +
          (start_blocked ? " away from it" : "");
    return true;
  }
  return false;
}

bool FreespacePlannerNode::neroStallGuard()
{
  const double now = get_clock()->now().seconds();
  // only consecutive cycles of a published moving partial trajectory count (a hold in between restarts the clock)
  const bool gap = nero_stall_last_t_ < 0.0 || now - nero_stall_last_t_ > 0.5;
  nero_stall_last_t_ = now;
  const bool autonomous =
    nero_op_ && nero_op_->mode == autoware_adapi_v1_msgs::msg::OperationModeState::AUTONOMOUS &&
    nero_op_->is_autoware_control_enabled;
  // the controller itself commands 0 m/s (its STOPPED state): a downstream stop (AEB, the gate) leaves it commanding
  // motion and never counts
  const bool cmd_zero = nero_cmd_ && std::abs(nero_cmd_->longitudinal.velocity) < 1e-3;
  const bool stopped = utils::is_stopped(odom_buffer_, node_param_.th_stopped_velocity_mps);
  const bool standing = autonomous && cmd_zero && stopped;
  if (gap || !standing) {
    nero_stall_since_ = standing ? now : -1.0;
    return false;
  }
  if (nero_stall_since_ < 0.0) nero_stall_since_ = now;
  if (now - nero_stall_since_ < nero_stall_s()) return false;
  const double stood = now - nero_stall_since_;
  nero_stall_since_ = -1.0;
  ++nero_stall_recoveries_;
  const size_t i0 =
    autoware::motion_utils::findNearestIndex(partial_trajectory_.points, current_pose_.pose.position);
  const double len = std::abs(autoware::motion_utils::calcSignedArcLength(
    partial_trajectory_.points, i0, partial_trajectory_.points.size() - 1));
  std::string why;
  if (nero_parked_box().on && neroParkedEnough(current_pose_.pose, trajectory_.points.back().pose, why)) {
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_STALL_S] standing %.1f s with a plan that says move (%.2f m left); %s: parked",
      stood, len, why.c_str());
    is_completed_ = true;
    return true;
  }
  RCLCPP_INFO(
    get_logger(),
    "[NERO_FREESPACE_STALL_S] standing %.1f s with a plan that says move (%.2f m left): planning again from here, a "
    "straight move first (%d)",
    stood, len, nero_stall_recoveries_);
  reset();
  reset_in_progress_ = true;
  nero_lead_in_now_ = true;
  return true;
}

void FreespacePlannerNode::neroOnObjects(const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr msg)
{
  nero_objects_ = msg;
  const double now_s = get_clock()->now().seconds();
  for (const auto & object : msg->objects) {
    const auto & twist = object.kinematics.initial_twist_with_covariance.twist;
    if (std::hypot(twist.linear.x, twist.linear.y) >= kExitCarMovesMps) nero_car_moved_at_[object.object_id.uuid] = now_s;
  }
  for (auto it = nero_car_moved_at_.begin(); it != nero_car_moved_at_.end();) {
    it = now_s - it->second > kExitStandingCarS ? nero_car_moved_at_.erase(it) : std::next(it);
  }
}

void FreespacePlannerNode::onRoute(const LaneletRoute::ConstSharedPtr msg)
{
  route_ = msg;
  task_.clear();

  goal_pose_.header = msg->header;
  goal_pose_.pose = msg->goal_pose;

  nero_goal_lane_.reset();
  nero_pull_in_ = pull_in::State();

  is_new_parking_cycle_ = true;
  nero_reparks_ = 0;
  nero_short_replans_ = 0;
  nero_straight_wait_since_ = -1.0;
  nero_stall_since_ = -1.0;
  nero_stall_recoveries_ = 0;
  nero_unstartable_replans_ = 0;
  nero_lead_in_now_ = false;
  nero_one_move_wait_since_ = -1.0;

  // NERO_FREESPACE_EXIT: a route out of the spot to a destination on the road: the goal here is its first lane
  nero_exit_active_ = false;
  if (nero_exit().on) neroApplyExit();

  reset();
}

// NERO_FREESPACE_EXIT: set goal_pose_ to the exit pose when the route (and the map) say this is a route out of a spot
void FreespacePlannerNode::neroApplyExit()
{
  nero_exit_line_.clear();
  nero_exit_via_.reset();
  if (!route_ || !nero_map_) return;
  geometry_msgs::msg::Pose exit_pose;
  std::string why;
  if (neroExitGoal(*route_, exit_pose, why)) {
    goal_pose_.pose = exit_pose;
    nero_exit_active_ = true;
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_EXIT] a route out of the spot: %s; lane driving takes over there", why.c_str());
  } else if (!why.empty()) {
    RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_EXIT] %s: the route's goal as upstream", why.c_str());
  }
}

// The robot pulls in at the end of the route: the way out of the spot it began in is over. Its goal and its rules (neroPredictedHold,
// checkCurrentTrajectoryCollision: only what the robot meets within the time it needs to stop) are not those of a pull-in.
void FreespacePlannerNode::neroEndExit()
{
  if (!nero_exit_active_) return;
  nero_exit_active_ = false;
  nero_exit_line_.clear();
  nero_exit_via_.reset();
  goal_pose_.pose = route_->goal_pose;
}

bool FreespacePlannerNode::neroExitGoal(
  const LaneletRoute & route, geometry_msgs::msg::Pose & out, std::string & why)
{
  const auto & ex = nero_exit();
  why.clear();
  if (!nero_map_ || route.segments.empty()) return false;
  const auto & st = route.start_pose;
  const lanelet::BasicPoint2d sp(st.position.x, st.position.y);
  const lanelet::BasicPoint2d gp(route.goal_pose.position.x, route.goal_pose.position.y);
  bool start_in_lot = false;
  bool goal_in_lot = false;
  for (const auto & lot : lanelet::utils::query::getAllParkingLots(nero_map_)) {
    const auto poly = lanelet::utils::to2D(lot).basicPolygon();
    start_in_lot = start_in_lot || boost::geometry::within(sp, poly);
    goal_in_lot = goal_in_lot || boost::geometry::within(gp, poly);
  }
  if (!start_in_lot || goal_in_lot) return false;  // not a route out of a parking lot: nothing to say
  // in a registered spot (NERO_PARK_SPOT_OFFLANE's nero_spot) or on no lanelet: a robot parked off the lanes
  bool in_spot = false;
  for (const auto & ls : lanelet::utils::query::getAllParkingSpaces(nero_map_)) {
    if (!ls.hasAttribute("nero_spot")) continue;
    lanelet::ConstPolygon3d poly;
    if (!lanelet::utils::lineStringWithWidthToPolygon(ls, &poly)) continue;
    if (boost::geometry::within(sp, lanelet::utils::to2D(poly).basicPolygon())) {
      in_spot = true;
      break;
    }
  }
  if (!in_spot && !lanelet::geometry::findWithin2d(nero_map_->laneletLayer, sp, 0.0).empty()) {
    why = "the route starts on a lanelet in the parking lot, not in a spot";
    return false;
  }
  const auto first_id = route.segments.front().preferred_primitive.id;
  if (!nero_map_->laneletLayer.exists(first_id)) {
    why = "the route's first lanelet " + std::to_string(first_id) + " is not in the map";
    return false;
  }
  const lanelet::ConstLanelet first = nero_map_->laneletLayer.get(first_id);
  const double syaw = tf2::getYaw(st.orientation);
  const double ux = std::cos(syaw), uy = std::sin(syaw);
  double t = 0.0, s = 0.0;
  if (!nero_ray_cross(lanelet::utils::to2D(first.centerline()), sp.x(), sp.y(), ux, uy, ex.search, t, s)) {
    char b[160];
    std::snprintf(
      b, sizeof(b), "the robot's forward axis does not cross the route's first lanelet %ld within %.0f m", first_id,
      ex.search);
    why = b;
    return false;
  }
  // along the route from the crossing
  size_t k = 0;
  lanelet::ConstLanelet cur = first;
  double s_at = s + ex.offset;
  while (true) {
    const double len = nero_polyline_length(lanelet::utils::to2D(cur.centerline()));
    if (s_at <= len) break;
    if (k + 1 >= route.segments.size() ||
        !nero_map_->laneletLayer.exists(route.segments.at(k + 1).preferred_primitive.id)) {
      s_at = len;
      break;
    }
    s_at -= len;
    ++k;
    cur = nero_map_->laneletLayer.get(route.segments.at(k).preferred_primitive.id);
  }
  double gx = 0.0, gy = 0.0, gyaw = 0.0;
  nero_polyline_at(lanelet::utils::to2D(cur.centerline()), s_at, gx, gy, gyaw);
  // swing out across the lane when the lane's centre line is close to the spot
  double got = 0.0;
  const double want = ex.min_out > 0.0 ? ex.min_out - t : 0.0;
  if (want > 0.05) {
    double nx = -std::sin(gyaw), ny = std::cos(gyaw);
    if (nx * ux + ny * uy < 0.0) {
      nx = -nx;
      ny = -ny;
    }
    const double front = vehicle_shape_.length - vehicle_shape_.base2back;
    const double rear = vehicle_shape_.base2back;
    const double hw = 0.5 * vehicle_shape_.width + ex.margin;
    const double c = std::cos(gyaw), sn = std::sin(gyaw);
    for (double d = want; d > 0.05; d -= 0.1) {
      const double bx = gx + nx * d, by = gy + ny * d;
      bool inside = true;
      for (const double lon : {front, -rear}) {
        for (const double lat : {hw, -hw}) {
          const lanelet::BasicPoint2d q(bx + c * lon - sn * lat, by + sn * lon + c * lat);
          inside = inside && lanelet::geometry::inside(cur, q);
        }
      }
      if (inside) {
        got = d;
        break;
      }
    }
    gx += nx * got;
    gy += ny * got;
  }
  out.position.x = gx;
  out.position.y = gy;
  out.position.z = st.position.z;
  out.orientation = autoware_utils::create_quaternion_from_yaw(gyaw);
  if (in_spot) {
    // for the way back onto the middle (neroExitReturn): the route's centre line as far as its lanelets follow one
    // another (a lane change in the route ends it), and the route's goal along it
    lanelet::ConstLanelet prev = first;
    for (size_t i = 0; i < route.segments.size(); ++i) {
      const auto id = route.segments.at(i).preferred_primitive.id;
      if (!nero_map_->laneletLayer.exists(id)) break;
      const lanelet::ConstLanelet ll = nero_map_->laneletLayer.get(id);
      if (i > 0 && !lanelet::geometry::follows(prev, ll)) break;
      for (const auto & p : lanelet::utils::to2D(ll.centerline())) {
        if (
          nero_exit_line_.empty() ||
          std::hypot(p.x() - nero_exit_line_.back()[0], p.y() - nero_exit_line_.back()[1]) > 1e-3) {
          nero_exit_line_.push_back({p.x(), p.y()});
        }
      }
      prev = ll;
    }
    double goal_left = 0.0;
    nero_line_project(nero_exit_line_, gp.x(), gp.y(), nero_exit_goal_s_, goal_left);
    // (only what the way out can use: averaging a line of kilometres takes seconds)
    double spot_s = 0.0, spot_left = 0.0, line_s = 0.0;
    nero_line_project(nero_exit_line_, st.position.x, st.position.y, spot_s, spot_left);
    for (size_t i = 1; i < nero_exit_line_.size(); ++i) {
      line_s += std::hypot(
        nero_exit_line_[i][0] - nero_exit_line_[i - 1][0], nero_exit_line_[i][1] - nero_exit_line_[i - 1][1]);
      if (line_s > spot_s + kNeroExitLineAheadM) nero_exit_line_.resize(i + 1);
    }
    nero_exit_line_ = nero_line_averaged(nero_exit_line_, kNeroExitLineAverageM);
  }
  char b[360];
  std::snprintf(
    b, sizeof(b),
    "leaving %s onto lanelet %ld (the robot's axis crosses its centre line %.2f m ahead); the parking planner's goal = "
    "(%.2f, %.2f, %.1f deg) on lanelet %ld, %.1f m along the route, swung %.2f m out (wanted %.2f)",
    in_spot ? "the registered spot" : "the parking lot", first_id, t, gx, gy, gyaw * 180.0 / M_PI, cur.id(),
    ex.offset, got, std::max(0.0, want));
  why = b;
  return true;
}

// The way out of a registered spot does not end beside the lane's middle. `om` is the one move to the pose
// NERO_FREESPACE_EXIT swung out past the middle (so that the arc out of the spot is wide). From where that move turns
// along the lane, its straight is replaced by the way back onto the middle (the offset falls along a quintic over
// kNeroExitReturnMPerM metres per metre of it, along the route's centre line) and a straight on the middle as long as
// the selector's window. One piece: no pause where the arc ends. The end is this route's goal from here on (planned
// again past the arc, the pose beside the middle lies behind the robot).
// false = `om` as it was: nothing to come back from (why empty), or no room (why says what).
bool FreespacePlannerNode::neroExitReturn(
  autoware::freespace_planning_algorithms::PlannerWaypoints & om, std::string & why)
{
  why.clear();
  if (!nero_exit_active_ || nero_exit_line_.size() < 2 || om.waypoints.size() < 2 || om.waypoints.front().is_back) {
    return false;
  }
  char b[320];
  // where the move turns along the lane: the start of its final straight (all of it, when it is a straight)
  const size_t from = nero_one_move_straight_from_ > 0 ? nero_one_move_straight_from_ - 1 : 0;
  const auto & p0 = om.waypoints.at(from).pose.pose;
  double s0 = 0.0, beside = 0.0;
  nero_line_project(nero_exit_line_, p0.position.x, p0.position.y, s0, beside);
  if (std::abs(beside) < kNeroExitOnMiddleM) return false;
  if (occupancy_grid_->header.frame_id != goal_pose_.header.frame_id) {
    why = "the costmap is in frame " + occupancy_grid_->header.frame_id + ", the route in " + goal_pose_.header.frame_id;
    return false;
  }
  const double off_lane = autoware_utils::rad2deg(
    autoware_utils::normalize_radian(tf2::getYaw(p0.orientation) - nero_line_yaw(nero_exit_line_, s0)));
  if (std::abs(off_lane) > kNeroExitAlongLaneDeg) {
    std::snprintf(b, sizeof(b), "the move turns %.1f deg off the lane where it should run along it", off_lane);
    why = b;
    return false;
  }
  const double back_m = kNeroExitReturnMPerM * std::abs(beside);
  const double on_middle_m = std::max(nero_exit_takeover_m(), nero_one_move().l_min);
  if (s0 + back_m + on_middle_m > nero_exit_goal_s_) {
    std::snprintf(
      b, sizeof(b), "the way back onto the middle ends %.1f m along the route's lanes, they or the goal end at %.1f m",
      s0 + back_m + on_middle_m, nero_exit_goal_s_);
    why = b;
    return false;
  }
  constexpr double step = 0.1;  // [m] as neroOneMove's
  const int n = static_cast<int>(std::ceil((back_m + on_middle_m) / step));
  geometry_msgs::msg::PoseArray back;
  for (int i = 1; i <= n; ++i) {
    const double s = (back_m + on_middle_m) * i / n;
    const double x = std::min(s / back_m, 1.0);
    const double left = beside * (1.0 - x * x * x * (10.0 - 15.0 * x + 6.0 * x * x));
    const double slope = -beside * 30.0 * x * x * (1.0 - x) * (1.0 - x) / back_m;
    const auto c = nero_line_at(nero_exit_line_, s0 + s);
    const double yaw = nero_line_yaw(nero_exit_line_, s0 + s);
    geometry_msgs::msg::Pose p;
    p.position.x = c[0] - std::sin(yaw) * left;
    p.position.y = c[1] + std::cos(yaw) * left;
    p.position.z = p0.position.z;
    p.orientation = autoware_utils::create_quaternion_from_yaw(yaw + std::atan(slope));
    back.poses.push_back(p);
  }
  if (algo_->hasObstacleOnTrajectory(back)) {
    std::snprintf(
      b, sizeof(b), "something stands on the way back onto the middle (%.1f m) or on the %.1f m after it", back_m,
      on_middle_m);
    why = b;
    return false;
  }
  auto wp = om.waypoints.at(from);
  om.waypoints.resize(from + 1);
  for (const auto & p : back.poses) {
    wp.pose.pose = p;
    om.waypoints.push_back(wp);
  }
  nero_one_move_straight_from_ = 0;  // one piece
  nero_exit_return_from_ = from + 1;
  if (!nero_exit_via_) nero_exit_via_ = goal_pose_.pose;
  goal_pose_.pose = back.poses.back();
  std::snprintf(
    b, sizeof(b),
    "then back onto the lane's middle from %.2f m beside it: %.1f m, at most %.0f deg to the lane, and %.1f m on the "
    "middle, in one piece; lane driving takes over there",
    std::abs(beside), back_m, autoware_utils::rad2deg(std::atan(1.875 / kNeroExitReturnMPerM)), on_middle_m);
  why = b;
  return true;
}

void FreespacePlannerNode::neroExitInLaneSpeed()
{
  for (size_t i = nero_exit_return_from_; i < trajectory_.points.size(); ++i) {
    trajectory_.points.at(i).longitudinal_velocity_mps = kNeroExitInLaneMps;
  }
}

// The way back onto the middle did not fit when the move was planned: a car was driving there. The move that ends beside the middle is
// driven, and the way back is added as soon as it fits, up to where it begins. The way until there stays as it is, point by point: no
// new plan for a vehicle that rolls. What stands there for good keeps the move as it is.
void FreespacePlannerNode::neroExitAddReturn()
{
  if (!nero_exit_short_ || prev_target_index_ != 0) return;
  if (
    autoware::motion_utils::findNearestIndex(trajectory_.points, current_pose_.pose.position) >= nero_exit_short_from_) {
    nero_exit_short_.reset();
    return;
  }
  algo_->setMap(nero_half_cell() ? nero_half_cell_grid(*occupancy_grid_) : *occupancy_grid_);
  auto way = *nero_exit_short_;
  nero_one_move_straight_from_ = nero_exit_short_from_;
  std::string why;
  if (!neroExitReturn(way, why)) return;
  const double kmh = nero_one_move().kmh > 0.0 ? nero_one_move().kmh : node_param_.waypoints_velocity;
  trajectory_ = utils::create_trajectory(current_pose_, way, kmh);
  neroExitInLaneSpeed();
  reversing_indices_ = utils::get_reversing_indices(trajectory_);
  target_index_ = utils::get_next_target_index(trajectory_.points.size(), reversing_indices_, prev_target_index_);
  nero_exit_short_.reset();
  RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_EXIT] the way is free now: %s", why.c_str());
}

void FreespacePlannerNode::onOdometry(const Odometry::ConstSharedPtr msg)
{
  odom_ = msg;
  ground_seen_.vehicle_at(*msg);

  odom_buffer_.push_back(msg);

  // Delete old data in buffer
  while (true) {
    const auto time_diff =
      rclcpp::Time(msg->header.stamp) - rclcpp::Time(odom_buffer_.front()->header.stamp);

    if (time_diff.seconds() < node_param_.th_stopped_time_sec) {
      break;
    }

    odom_buffer_.pop_front();
  }
}

void FreespacePlannerNode::updateData()
{
  occupancy_grid_ = occupancy_grid_sub_.take_data();

  {
    auto msgs = odom_sub_.take_data();
    for (const auto & msg : msgs) {
      onOdometry(msg);
    }
  }

  const auto ground = seen_ground_sub_.take_data();
  // The route's own goal, not goal_pose_: on a route out of a spot that is the end of the way out (neroApplyExit), on another street than the
  // customer. (An old one can still lie there.)
  // It is kept over every new route: the ground does not move with the trip, and what lies straight before its bumper the vehicle cannot
  // see again from its stop. It ends when the vehicle leaves the place or its position jumps (GroundSeen).
  if (
    ground && route_ && neroAlongGoalLane(route_->goal_pose) &&
    (get_clock()->now() - ground->header.stamp).seconds() < 1.0) {
    ground_seen_.add(*ground);
  }
  if (odom_) ground_seen_.add_body(odom_->pose.pose, vehicle_shape_);
}

bool FreespacePlannerNode::isDataReady()
{
  bool is_ready = true;

  if (!route_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for route data.");
    is_ready = false;
  }

  if (!occupancy_grid_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for occupancy grid.");
    is_ready = false;
  }

  if (!odom_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for odometry.");
    is_ready = false;
  }

  return is_ready;
}

void FreespacePlannerNode::onTimer()
{
  cycle();

  // in every cycle, whatever way it ended: whoever starts late or has missed one hears it 0.1 s later
  std_msgs::msg::String completed;
  if (is_completed_) completed.data = task_;
  completed_pub_->publish(completed);
}

// The vehicle begins another parking move, or the same one of another route: from nothing. (Not the ground it has seen: that belongs to
// the place.)
void FreespacePlannerNode::beginTask(const std::string & task)
{
  task_ = task;
  if (neroPullsIn()) neroEndExit();
  nero_pull_in_ = pull_in::State();  // it can have been here before and been driven away by hand: all places are asked again
  reset();
}

void FreespacePlannerNode::cycle()
{
  autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch;

  updateData();  // also before the scenario begins: the ground of a place is seen on the way to it

  scenario_ = scenario_sub_.take_data();
  if (!utils::is_active(scenario_)) {
    reset();
    task_.clear();
    nero_first_plan_ = true;  // NERO_FREESPACE_ROLL_IN: the next activation's first plan
    nero_roll_in_hold_ = false;
    return;
  }

  if (!isDataReady()) {
    return;
  }

  const auto order = parking_task::ordered(*scenario_);
  if (!order.empty() && order != parking_task::pull_in(*route_) && order != parking_task::spot(*route_)) {
    // The selector speaks about another route: it, or this node, has the new one a cycle earlier. No order about this one: stop until
    // there is (silence would be an emergency stop after 1 s).
    current_pose_.pose = odom_->pose.pose;
    current_pose_.header = odom_->header;
    trajectory_pub_->publish(utils::create_stop_trajectory(current_pose_, get_clock()));
    return;
  }
  if (order != task_) beginTask(order);

  neroPublishHazard();  // NERO_PARK_HAZARD
  neroPublishPullIn(get_clock()->now().seconds());

  if (is_completed_) {
    partial_trajectory_.header = odom_->header;
    const auto stop_trajectory = utils::create_stop_trajectory(partial_trajectory_);
    trajectory_pub_->publish(stop_trajectory);
    return;
  }

  // Get current pose
  current_pose_.pose = odom_->pose.pose;
  current_pose_.header = odom_->header;

  if (current_pose_.header.frame_id == "") {
    return;
  }

  // NERO_FREESPACE_KEEP_PLAN: blocked = stop, plan kept (published here); otherwise the upstream flow below
  if (nero_keep_plan_s() > 0.0 && neroKeepPlan()) {
    return;
  }

  // Must stop before replanning any new trajectory
  const bool is_reset_required = !reset_in_progress_ && isPlanRequired();
  if (is_reset_required) {
    // Stop before planning new trajectory, except in a new parking cycle as the vehicle already
    // stops.
    if (!is_new_parking_cycle_) {
      const auto stop_trajectory = partial_trajectory_.points.empty()
                                     ? utils::create_stop_trajectory(current_pose_, get_clock())
                                     : utils::create_stop_trajectory(partial_trajectory_);
      trajectory_pub_->publish(stop_trajectory);
      debug_pose_array_pub_->publish(utils::trajectory_to_pose_array(stop_trajectory));
      debug_partial_pose_array_pub_->publish(utils::trajectory_to_pose_array(stop_trajectory));
    }

    reset();

    reset_in_progress_ = true;
  }

  if (reset_in_progress_) {
    const auto is_ego_stopped =
      utils::is_stopped(odom_buffer_, node_param_.th_stopped_velocity_mps);
    // NERO_FREESPACE_ROLL_IN: the activation's first plan while still rolling forward slowly, from the stop ahead
    const double v_now = odom_->twist.twist.linear.x;
    const bool roll_in = !is_ego_stopped && nero_roll_in().on && nero_first_plan_ && v_now >= 0.0 &&
                         v_now <= nero_roll_in().v_max;
    if (is_ego_stopped || roll_in) {
      if (roll_in) {
        const double d = v_now * v_now / (2.0 * nero_roll_in().a);
        const double yaw = tf2::getYaw(current_pose_.pose.orientation);
        current_pose_.pose.position.x += d * std::cos(yaw);
        current_pose_.pose.position.y += d * std::sin(yaw);
        RCLCPP_INFO(
          get_logger(),
          "[NERO_FREESPACE_ROLL_IN] planning now at %.2f m/s, from where the robot stops (%.2f m ahead)", v_now, d);
      }
      nero_first_plan_ = false;
      nero_roll_in_hold_ = roll_in;
      // Plan new trajectory (NERO_FREESPACE_SEARCH_HOLD: with the stop trajectory going out meanwhile)
      neroPlanWithHold();
      reset_in_progress_ = false;
      // NERO_PARK_SWING: the swing goes the way the robot rolls: it rolls on into it with no stop at lane driving's stop
      // (the 0 m/s hold is for a first move in reverse); the swing's gap rule can still stop it there
      if (nero_roll_in_hold_ && nero_swing_plan_) {
        nero_roll_in_hold_ = false;
        RCLCPP_INFO(
          get_logger(), "[NERO_PARK_SWING] rolling on into the swing from lane driving's stop (%.2f m/s)", v_now);
      }
      if (is_completed_) {  // NERO_FREESPACE_PARKED_BOX: already parked at the goal
        trajectory_pub_->publish(utils::create_stop_trajectory(partial_trajectory_));
        return;
      }
    } else {
      // Will keep current stop trajectory
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Waiting for the vehicle to stop before generating a new trajectory.");
    }
  }

  // StopTrajectory
  if (trajectory_.points.size() <= 1) {
    // NERO: no plan yet (waiting to stop, replanning, A* failed, new parking cycle).
    // Hold in place instead of going silent: a silent output trips
    // topic_state_monitor (timeout 1 s) and the MRM emergency stop.
    const auto hold = utils::create_stop_trajectory(current_pose_, get_clock());
    trajectory_pub_->publish(hold);
    debug_partial_pose_array_pub_->publish(utils::trajectory_to_pose_array(hold));
    is_new_parking_cycle_ = false;
    return;
  }

  // Update partial trajectory
  neroExitAddReturn();
  updateTargetIndex();
  partial_trajectory_ =
    utils::get_partial_trajectory(trajectory_, prev_target_index_, target_index_, get_clock());
  neroCreepOut(get_clock()->now().seconds());
  if (nero_pull_in_.place && nero_objects_) {  // pulling in: slowly where it is nearer to somebody than the aim
    people::slow_down(partial_trajectory_.points, people::find(*nero_objects_), vehicle_shape_);
  }
  if (no_way_on_) {
    const auto stop = utils::create_stop_trajectory(partial_trajectory_);
    trajectory_pub_->publish(stop);
    debug_pose_array_pub_->publish(utils::trajectory_to_pose_array(trajectory_));
    debug_partial_pose_array_pub_->publish(utils::trajectory_to_pose_array(stop));
    is_new_parking_cycle_ = false;
    return;
  }

  // NERO_FREESPACE_STRAIGHT_FWD_MIN_M: a segment (not the last) the vehicle cannot start from standstill - forward
  // shorter than the MPC/PID need, reversing under the velocity smoother's 0.5 m engage distance - is planned again
  // from where the vehicle stands (sim: a 0.5 m reverse after a re-plan round a passing car: the robot stood for
  // good), at most 3 times per goal
  const bool nero_stopped = utils::is_stopped(odom_buffer_, node_param_.th_stopped_velocity_mps);
  if (!nero_stopped) {
    nero_unstartable_replans_ = 0;
    nero_stall_recoveries_ = 0;
  }
  if (
    !nero_min_segment_on() && nero_straight_fwd_min_m() > 0.0 && nero_short_replans_ < 3 &&
    target_index_ + 1 < trajectory_.points.size() && partial_trajectory_.points.size() > 1 && nero_stopped) {
    const size_t i0 =
      autoware::motion_utils::findNearestIndex(partial_trajectory_.points, current_pose_.pose.position);
    const double len = std::abs(autoware::motion_utils::calcSignedArcLength(
      partial_trajectory_.points, i0, partial_trajectory_.points.size() - 1));
    const bool fwd = partial_trajectory_.points.front().longitudinal_velocity_mps > 0.0;
    if (len < (fwd ? nero_straight_fwd_min_m() : 0.6)) {
      ++nero_short_replans_;
      RCLCPP_INFO(
        get_logger(),
        "[NERO_FREESPACE_STRAIGHT_FWD_MIN_M] the next %s segment is %.2f m from here, too short to start: "
        "planning again from here (%d/3)",
        fwd ? "forward" : "reversing", len, nero_short_replans_);
      trajectory_pub_->publish(utils::create_stop_trajectory(partial_trajectory_));
      reset();
      reset_in_progress_ = true;
      return;
    }
  }

  // NERO_FREESPACE_MIN_SEGMENT: never publish a move the vehicle cannot start from where it stands (not once the
  // planner has finished: updateTargetIndex() just completed it)
  if (nero_min_segment_on() && !is_completed_ && nero_stopped && partial_trajectory_.points.size() > 1) {
    const size_t i0 =
      autoware::motion_utils::findNearestIndex(partial_trajectory_.points, current_pose_.pose.position);
    const double len = std::abs(autoware::motion_utils::calcSignedArcLength(
      partial_trajectory_.points, i0, partial_trajectory_.points.size() - 1));
    const bool fwd = partial_trajectory_.points.front().longitudinal_velocity_mps > 0.0;
    if (len < (fwd ? kNeroStartFwdM : kNeroStartRevM)) {
      const bool last = target_index_ + 1 >= trajectory_.points.size();
      std::string why;
      // NERO_FREESPACE_FINISH_SHORT: the last straight reverse, stopped short of the goal: run it on behind its end
      // (before PARKED_BOX: the plan ends 0.25 m past the goal, so the box measured from its end accepts ~0.35 m short)
      const bool nero_finish =
        last && !fwd && nero_finish_short_m() > 0.0 && !nero_finish_extended_ && neroFinishShort(len);
      if (nero_finish) {
        partial_trajectory_ =
          utils::get_partial_trajectory(trajectory_, prev_target_index_, target_index_, get_clock());
      } else if (
        last && nero_parked_box().on && neroParkedEnough(current_pose_.pose, trajectory_.points.back().pose, why)) {
        RCLCPP_INFO(
          get_logger(), "[NERO_FREESPACE_MIN_SEGMENT] the last %s segment is %.2f m from here, too short to start; %s: parked",
          fwd ? "forward" : "reversing", len, why.c_str());
        is_completed_ = true;
        trajectory_pub_->publish(utils::create_stop_trajectory(partial_trajectory_));
        return;
      }
      if (!nero_finish) {
        ++nero_unstartable_replans_;
        // the 1st time a plain re-plan (A*'s first segment can be started), then with a straight move first
        nero_lead_in_now_ = nero_unstartable_replans_ > 1;
        RCLCPP_INFO(
          get_logger(),
          "[NERO_FREESPACE_MIN_SEGMENT] the next %s segment is %.2f m from here, too short to start: planning again from "
          "here%s (%d)",
          fwd ? "forward" : "reversing", len, nero_lead_in_now_ ? ", a straight move first" : "",
          nero_unstartable_replans_);
        trajectory_pub_->publish(utils::create_stop_trajectory(partial_trajectory_));
        reset();
        reset_in_progress_ = true;
        return;
      }
    }
  }

  if (neroAwaitOneMove(get_clock()->now().seconds())) {
    const auto stop = utils::create_stop_trajectory(partial_trajectory_);
    trajectory_pub_->publish(stop);
    debug_pose_array_pub_->publish(utils::trajectory_to_pose_array(trajectory_));
    debug_partial_pose_array_pub_->publish(utils::trajectory_to_pose_array(stop));
    is_new_parking_cycle_ = false;
    return;
  }

  if (nero_predicted_hold_s() > 0.0 && neroPredictedHold()) {
    const auto hold = utils::create_stop_trajectory(partial_trajectory_);
    trajectory_pub_->publish(hold);
    debug_pose_array_pub_->publish(utils::trajectory_to_pose_array(trajectory_));
    debug_partial_pose_array_pub_->publish(utils::trajectory_to_pose_array(hold));
    is_new_parking_cycle_ = false;
    return;
  }

  // NERO_FREESPACE_STALL_S: standing too long with this plan -> recovered (done or planning again): stop for now
  if (nero_stall_s() > 0.0 && !is_completed_ && neroStallGuard()) {
    trajectory_pub_->publish(utils::create_stop_trajectory(partial_trajectory_));
    return;
  }

  // Publish messages
  // NERO_FREESPACE_ONE_MOVE: the controller takes curvature from points 1.5 m either side, cut short at a trajectory's
  // ends, so a move that starts on its arc pre-steers and one that ends 1-2 m after it keeps turning to the end (sim:
  // 9-12 deg crooked in the spot). The published copy of a one-move segment runs 1.5 m on before its start and (the
  // last segment) 2 m on past the goal at 0 m/s, straight along the end poses (upstream's MPC
  // extend_trajectory_for_end_yaw_control, but only here); the planner's own trajectory and its checks are unchanged.
  static const bool nero_ext = [] {
    const char * v = std::getenv("NERO_FREESPACE_ONE_MOVE_EXT");  // research only (planning_validator relative angle)
    return v && std::atoi(v) == 1;
  }();
  auto out = (nero_ext && nero_one_move_plan_ && partial_trajectory_.points.size() > 1)
               ? neroExtendForMpc(partial_trajectory_, target_index_ + 1 >= trajectory_.points.size())
               : partial_trajectory_;
  // NERO_PARK_SWING: the swing's published copy runs on 2 m straight past its end at 0 m/s, so the controller unwinds the
  // wheel into the end straight (n1 12-13: cut short at its end it kept turning, 11 deg past the planned heading)
  if (
    !nero_ext && nero_swing_plan_ && prev_target_index_ == 0 && target_index_ == nero_swing_fwd_end_ &&
    partial_trajectory_.points.size() > 1) {
    // NERO_PARK_PASS: 4.2 m. velocity_smoother samples 1 m densely, then one step of 4 m, and drops the stop point when
    // that step leaves the trajectory: a 1.8 m move with 2 m run-on got its stop at 1.0 m, where the MPC reads
    // "stopped state" and the robot never starts (sim 12-17: 7 s, then the stall guard's A*)
    out = neroExtendForMpc(partial_trajectory_, true, nero_pass_plan_ ? 42 : 20);
  }
  // NERO_FREESPACE_ROLL_IN: a plan made while the robot still rolls goes out at 0 m/s until it stands. Upstream plans only
  // at a standstill; given a reverse target while rolling forward, the longitudinal controller leaves STOPPING for the
  // far stop point at once and the gear flips on the move (sim 12-13: REVERSE at +0.09 m/s). The path is out already,
  // so the wheels turn to it while the robot rolls to its stop.
  if (nero_roll_in_hold_) {
    const double v = odom_->twist.twist.linear.x;
    if (std::abs(v) > node_param_.th_stopped_velocity_mps) {
      for (auto & pt : out.points) {
        pt.longitudinal_velocity_mps = 0.0;
        pt.acceleration_mps2 = 0.0;
      }
    } else {
      nero_roll_in_hold_ = false;
      RCLCPP_INFO(
        get_logger(), "[NERO_FREESPACE_ROLL_IN] standing (%.3f m/s): the plan's speeds go out", v);
    }
  }
  trajectory_pub_->publish(out);
  debug_pose_array_pub_->publish(utils::trajectory_to_pose_array(trajectory_));
  debug_partial_pose_array_pub_->publish(utils::trajectory_to_pose_array(partial_trajectory_));

  is_new_parking_cycle_ = false;

  // Publish ProcessingTime
  autoware_internal_debug_msgs::msg::Float64Stamped processing_time_msg;
  processing_time_msg.stamp = get_clock()->now();
  processing_time_msg.data = stop_watch.toc();
  processing_time_pub_->publish(processing_time_msg);
}

// The way out of a spot is planned the moment the route arrives. If something is in the way just then - a person in front, a stray lidar
// return - the one move is refused and a makeshift is planned: A* with its gear changes, or a straight move away from what blocks the
// start and A* from there. It used to be kept to the end, although the vehicle stood on for seconds and what was in the way had long
// gone: 2026-12-23 19:17 it backed half a metre further into the spot first, 20:47 it wound its way out.
// So no makeshift is final while the vehicle stands in the spot: every cycle the one move is tried again, and taken when it fits. That
// one is final. Before the vehicle may drive the makeshift does not start; from then on it waits wait_s for the one move, once per route.
// What is still in the way after that does not lock the vehicle in: the makeshift starts, with the checks it always had.
// A plan that begins with a straight move because the vehicle did not start with the one before (NERO_FREESPACE_STALL_S, _MIN_SEGMENT) is
// no makeshift for something in the way: it is driven, or the vehicle stands there with the same one move for ever.
bool FreespacePlannerNode::neroAwaitOneMove(const double now_s)
{
  constexpr double wait_s = 10.0;  // [s] a person who stands in front has seen by then that the vehicle wants to go
  if (
    !nero_one_move().on || !nero_exit_active_ || nero_one_move_plan_ || nero_lead_unstartable_ || is_completed_ || trajectory_.points.size() <= 1 ||
    !utils::is_stopped(odom_buffer_, node_param_.th_stopped_velocity_mps) ||
    !neroInRegisteredSpot(current_pose_.pose.position.x, current_pose_.pose.position.y)) {
    return false;
  }

  algo_->setMap(nero_half_cell() ? nero_half_cell_grid(*occupancy_grid_) : *occupancy_grid_);
  const auto & frame = occupancy_grid_->header.frame_id;
  autoware::freespace_planning_algorithms::PlannerWaypoints way;
  std::string why;
  // (to where it turns along the lane, as planTrajectory() does once the way back onto the lane's middle has moved the goal)
  const auto & goal = nero_exit_via_ ? *nero_exit_via_ : goal_pose_.pose;
  if (neroOneMove(
        utils::transform_pose(current_pose_.pose, getTransform(frame, current_pose_.header.frame_id)),
        utils::transform_pose(goal, getTransform(frame, goal_pose_.header.frame_id)), way, why)) {
    RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_ONE_MOVE] standing in the spot and the one move fits now: planning again");
    reset();
    reset_in_progress_ = true;
    return true;
  }
  const bool may_drive = !nero_op_ || (nero_op_->mode == autoware_adapi_v1_msgs::msg::OperationModeState::AUTONOMOUS &&
                                       nero_op_->is_autoware_control_enabled);
  if (!may_drive) return true;
  if (nero_one_move_wait_since_ < 0.0) nero_one_move_wait_since_ = now_s;
  return now_s - nero_one_move_wait_since_ < wait_s;
}

// NERO_FREESPACE_ONE_MOVE: straight + arc + straight from `start` to `goal` in one direction of travel (see the switch)
bool FreespacePlannerNode::neroOneMove(
  const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal,
  autoware::freespace_planning_algorithms::PlannerWaypoints & out, std::string & why, const bool back_only)
{
  nero_one_move_straight_from_ = 0;
  const auto & prm = nero_one_move();  // l_min below = the final straight tried
  const double ys = tf2::getYaw(start.orientation);
  const double yg = tf2::getYaw(goal.orientation);
  constexpr double step = 0.1;
  // the final straight: <final straight> first; a shorter one (1.0 m) only when that does not fit; planned <over> past
  // the goal first, exactly to it when that is blocked
  std::vector<double> straights{prm.l_min, std::min(prm.l_min, 1.0)};
  if (nero_goal_slid_ && nero_short_reverse_m() > 0.0) {  // NERO_PARK_SHORT_REVERSE: the longest that fits
    for (double l = 0.85; l > nero_short_reverse_m(); l -= 0.15) straights.push_back(l);
    straights.push_back(nero_short_reverse_m());
  }
  for (const double over : {prm.over, 0.0}) {
  for (const double l_min : straights) {
  for (const bool back : {true, false}) {
    if (back_only && !back) continue;  // NERO_PARK_SWING: the reverse after the swing
    const double d = back ? -1.0 : 1.0;
    geometry_msgs::msg::Pose goal_o = goal;
    goal_o.position.x += d * over * std::cos(yg);
    goal_o.position.y += d * over * std::sin(yg);
    const double wx = goal_o.position.x - start.position.x;
    const double wy = goal_o.position.y - start.position.y;
    // directions of travel at the start and at the goal
    const double msx = d * std::cos(ys), msy = d * std::sin(ys);
    const double mgx = d * std::cos(yg), mgy = d * std::sin(yg);
    const double phi = autoware_utils::normalize_radian(std::atan2(mgy, mgx) - std::atan2(msy, msx));
    const std::string dir = back ? "reversing" : "forward";
    std::vector<geometry_msgs::msg::Pose> poses;
    double r_used = 0.0, s1_used = 0.0, s2_used = 0.0;
    const auto pose_at = [&](double x, double y, double travel_yaw) {
      geometry_msgs::msg::Pose p;
      p.position.x = x;
      p.position.y = y;
      p.position.z = goal.position.z;
      p.orientation = autoware_utils::create_quaternion_from_yaw(back ? travel_yaw + M_PI : travel_yaw);
      return p;
    };
    if (std::abs(phi) < autoware_utils::deg2rad(3.0)) {
      // (nearly) aligned: a straight move if the goal lies on the start's axis, ahead in this direction
      const double along = wx * msx + wy * msy;
      const double lat = -wx * msy + wy * msx;
      if (along < l_min || std::abs(lat) > 0.1) {
        why += dir + ": aligned but not on the axis ahead; ";
        continue;
      }
      const int n = std::max(1, static_cast<int>(std::ceil(along / step)));
      for (int i = 0; i <= n; ++i) {
        const double f = along * i / n;
        poses.push_back(pose_at(start.position.x + f * msx, start.position.y + f * msy, std::atan2(msy, msx)));
      }
      poses.back() = goal_o;
      s2_used = along;
    } else {
      // where the start's line of travel meets the goal's: S + a m_s = G - b m_g
      const double det = msx * mgy - msy * mgx;  // = sin(phi)
      const double a = (wx * mgy - wy * mgx) / det;
      const double b = (msx * wy - msy * wx) / det;
      const double tan_half = std::tan(std::abs(phi) / 2.0);
      if (a <= 0.0 || b <= l_min) {
        why += dir + ": the lines meet behind (a " + std::to_string(a).substr(0, 5) + " b " +
               std::to_string(b).substr(0, 5) + "); ";
        continue;
      }
      // with a lead straight when it fits (R stays >= R min), else turning at once
      double r_hi = std::min(a - prm.lead, b - l_min) / tan_half;
      if (r_hi < prm.r_min) r_hi = std::min(a, b - l_min) / tan_half;
      if (r_hi < prm.r_min) {
        why += dir + ": needs R " + std::to_string(r_hi).substr(0, 4) + " m < " + std::to_string(prm.r_min).substr(0, 4) +
               "; ";
        continue;
      }
      const double r0 = std::min(r_hi, prm.r_max);
      const int n_r = r0 - prm.r_min > 0.05 ? 5 : 1;
      bool found = false;
      for (int k = 0; k < n_r && !found; ++k) {
        const double R = n_r == 1 ? r0 : r0 - (r0 - prm.r_min) * k / (n_r - 1);
        const double t = R * tan_half;
        const double s1 = a - t;
        const double s2 = b - t;
        // the over-travel only for a short final straight: on a long one the controller stops on the goal (sim: 5.5 m
        // straight 0.28 m too deep with it, 1.7 m straight 0.2-0.36 m short without it)
        if (over > 0.0 && s2 - over >= 3.0) {
          why += dir + ": long straight, no over-travel; ";
          break;
        }
        std::vector<geometry_msgs::msg::Pose> cand;
        const double a0 = std::atan2(msy, msx);
        const int n1 = static_cast<int>(std::floor(s1 / step));
        for (int i = 0; i <= n1; ++i) {
          cand.push_back(pose_at(start.position.x + i * step * msx, start.position.y + i * step * msy, a0));
        }
        const double t1x = start.position.x + s1 * msx, t1y = start.position.y + s1 * msy;
        const double sg = phi > 0.0 ? 1.0 : -1.0;  // turn left (+) / right (-) in the direction of travel
        const double cx = t1x - sg * R * std::sin(a0), cy = t1y + sg * R * std::cos(a0);
        const int na = std::max(2, static_cast<int>(std::ceil(R * std::abs(phi) / step)));
        // no zero-length step where the first straight ends on the arc's start (planning_validator: relative angle)
        const bool skip0 =
          !cand.empty() && std::hypot(cand.back().position.x - t1x, cand.back().position.y - t1y) < 0.05;
        for (int i = skip0 ? 1 : 0; i <= na; ++i) {
          const double al = a0 + phi * i / na;
          cand.push_back(pose_at(cx + sg * R * std::sin(al), cy - sg * R * std::cos(al), al));
        }
        const double ag = std::atan2(mgy, mgx);
        const double t2x = goal_o.position.x - s2 * mgx, t2y = goal_o.position.y - s2 * mgy;
        const int n2 = std::max(1, static_cast<int>(std::ceil(s2 / step)));
        for (int i = 1; i <= n2; ++i) {
          const double f = s2 * i / n2;
          cand.push_back(pose_at(t2x + f * mgx, t2y + f * mgy, ag));
        }
        cand.back() = goal_o;
        geometry_msgs::msg::PoseArray pa;
        pa.poses = cand;
        if (algo_->hasObstacleOnTrajectory(pa)) {
          why += dir + " R " + std::to_string(R).substr(0, 4) + ": blocked; ";
          continue;
        }
        nero_one_move_straight_from_ = cand.size() - n2;  // the first point of the final straight
        poses = cand;
        r_used = R;
        s1_used = s1;
        s2_used = s2;
        found = true;
      }
      if (!found) continue;
    }
    if (poses.size() < 2) continue;
    if (std::abs(phi) < autoware_utils::deg2rad(3.0)) {
      geometry_msgs::msg::PoseArray pa;
      pa.poses = poses;
      if (algo_->hasObstacleOnTrajectory(pa)) {
        why += dir + " straight: blocked; ";
        continue;
      }
    }
    out.waypoints.clear();
    out.header.frame_id = occupancy_grid_->header.frame_id;
    out.header.stamp = get_clock()->now();
    for (const auto & p : poses) {
      autoware::freespace_planning_algorithms::PlannerWaypoint wp;
      wp.pose.header = out.header;
      wp.pose.pose = p;
      wp.is_back = back;
      out.waypoints.push_back(wp);
    }
    char buf[240];
    std::snprintf(
      buf, sizeof(buf),
      "one %s move: %.2f m straight, arc R %.2f m over %.0f deg, %.2f m straight into the goal (planned %.2f m past it)",
      dir.c_str(), s1_used, r_used, std::abs(autoware_utils::rad2deg(phi)), s2_used, over);
    why = buf;
    return true;
  }
  }
  }
  return false;
}

// ONE_MOVE's final straight as its own segment? Not with a goal moved out of a blocked spot (NERO_PARK_SHORT_REVERSE): its
// short straight is too short to start again from the stop before it (0.44 m: planned again, A* pulled out 1.7 m)
bool FreespacePlannerNode::neroOwnStraight() const
{
  return nero_one_move().split && !(nero_goal_slid_ && nero_short_reverse_m() > 0.0);
}

// the point of trajectory_ where the one move is split from its straight, which begins at straight_from (0 = none); 0 = not split
size_t FreespacePlannerNode::neroOneMoveSplit(const size_t straight_from) const
{
  if (!neroOwnStraight() || straight_from == 0) return 0;
  const size_t cut = nero_straight_cut(trajectory_, straight_from);
  return cut + 5 < trajectory_.points.size() && cut > 5 ? cut : 0;
}

// NERO_PARK_SWING: see the switch. start / goal in the costmap frame (= map, checked)
bool FreespacePlannerNode::neroSwing(
  const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal,
  autoware::freespace_planning_algorithms::PlannerWaypoints & out, std::string & why)
{
  why.clear();
  const auto & sw = nero_swing();
  const auto & pp = nero_park_past_f();
  if (!sw.on || !pp.on || !nero_map_ || !occupancy_grid_) return false;
  if (occupancy_grid_->header.frame_id != "map") {
    why = "the costmap is in frame " + occupancy_grid_->header.frame_id + ", not map";
    return false;
  }
  const double gx = goal.position.x, gy = goal.position.y;
  if (!neroInRegisteredSpot(gx, gy)) return false;  // only a park into a registered spot
  const double yg = tf2::getYaw(goal.orientation);
  // the spot's own lane: the road lanelet whose centre line the spot's axis (from its nose) crosses first
  lanelet::ConstLanelet lane;
  double best_t = 1e9, best_s = 0.0;
  for (const auto & ll :
       lanelet::geometry::findWithin2d(nero_map_->laneletLayer, lanelet::BasicPoint2d(gx, gy), 20.0)) {
    const lanelet::ConstLanelet l = ll.second;
    if (l.attributeOr(lanelet::AttributeName::Subtype, "") != std::string("road")) continue;
    double t = 0.0, s = 0.0;
    if (nero_ray_cross(lanelet::utils::to2D(l.centerline()), gx, gy, std::cos(yg), std::sin(yg), 20.0, t, s) &&
        t < best_t) {
      best_t = t;
      best_s = s;
      lane = l;
    }
  }
  if (best_t > 1e8) {
    why = "the spot's axis crosses no road lanelet within 20 m";
    return false;
  }
  const auto cl = lanelet::utils::to2D(lane.centerline());
  double ix = 0.0, iy = 0.0, lyaw = 0.0;
  nero_polyline_at(cl, best_s, ix, iy, lyaw);
  const double sx = start.position.x, sy = start.position.y, ys = tf2::getYaw(start.orientation);
  if (std::cos(ys - lyaw) > -0.3) return false;  // the robot goes the spot lane's way: the stop past the spot (izpark_1213)
  // P = NERO_BPP_PARK_PAST's stop past the spot on that lane, for a robot travelling against it
  const double travel = autoware_utils::normalize_radian(lyaw + M_PI);
  const double turn = std::abs(autoware_utils::normalize_radian(yg - travel));
  if (turn < 0.35 || turn > 2.8) {
    why = "the spot is " + std::to_string(static_cast<int>(turn * 180.0 / M_PI)) + " deg to its lane";
    return false;
  }
  const double t = pp.r * std::tan(turn / 2.0);
  const double dx = std::cos(travel), dy = std::sin(travel);
  const double fx = std::cos(yg), fy = std::sin(yg);
  const double nlx = -dy, nly = dx;
  const double spot_left = (gx - ix) * nlx + (gy - iy) * nly;
  const double ax = spot_left > 0.0 ? -nlx : nlx, ay = spot_left > 0.0 ? -nly : nly;
  const double off = std::clamp(pp.straight - (best_t - t), 0.0, pp.side);
  const double cross_df = dx * fy - dy * fx;
  const double lam = std::abs(cross_df) > 1e-3 ? off * (fx * ay - fy * ax) / cross_df : 0.0;
  const double past = lam + t + (nero_swing().lead >= 0.0 ? nero_swing().lead : pp.lead);  // NERO_PARK_SWING 5th field
  if (best_s - past < 0.3) {
    why = "lanelet " + std::to_string(lane.id()) + " ends before the swing's stop past the spot";
    return false;
  }
  double qx = 0.0, qy = 0.0, qyaw = 0.0;
  nero_polyline_at(cl, best_s - past, qx, qy, qyaw);
  geometry_msgs::msg::Pose P;
  P.position.x = qx + off * ax;
  P.position.y = qy + off * ay;
  P.position.z = goal.position.z;
  const double pyaw = autoware_utils::normalize_radian(qyaw + M_PI);
  P.orientation = autoware_utils::create_quaternion_from_yaw(pyaw);
  const double ahead = (P.position.x - sx) * std::cos(ys) + (P.position.y - sy) * std::sin(ys);
  if (ahead < 2.0) {
    char b[160];
    std::snprintf(b, sizeof(b), "the stop past the spot in lanelet %ld is %.2f m ahead (< 2.0)", lane.id(), ahead);
    why = b;
    return false;
  }
  // the reverse from P into the spot first (independent of the swing)
  autoware::freespace_planning_algorithms::PlannerWaypoints rev;
  std::string why_rev;
  if (!neroOneMove(P, goal, rev, why_rev, true)) {
    why = "no one reverse from the stop past the spot: " + why_rev;
    return false;
  }
  const size_t rev_straight_from = nero_one_move_straight_from_;
  // the swing: first toward the spot's side, an S of radius R (down to ONE_MOVE's R min) to <end> before P
  const bool first_left = (gx - sx) * -std::sin(ys) + (gy - sy) * std::cos(ys) > 0.0;
  const double p1x = P.position.x - sw.end * std::cos(pyaw), p1y = P.position.y - sw.end * std::sin(pyaw);
  const double r_min = std::max(2.0, std::min(sw.r, nero_one_move().r_min));
  std::vector<std::array<double, 3>> pts;
  std::vector<geometry_msgs::msg::Pose> fwd;
  double r_used = 0.0, a1 = 0.0, mid = 0.0, a2 = 0.0;
  std::string tried;
  for (int k = 0; k < 5 && fwd.empty(); ++k) {
    const double R = sw.r - (sw.r - r_min) * k / 4.0;
    if (k > 0 && sw.r - r_min < 0.05) break;
    double b1 = 0.0, bm = 0.0, b2 = 0.0;
    if (!nero_dubins_s(sx, sy, ys, p1x, p1y, pyaw, R, first_left, 0.1, pts, b1, bm, b2)) {
      tried += "R " + std::to_string(R).substr(0, 4) + ": too close; ";
      continue;
    }
    if (b1 > 2.6 || b2 > 2.6) {
      tried += "R " + std::to_string(R).substr(0, 4) + ": a loop; ";
      continue;
    }
    std::vector<geometry_msgs::msg::Pose> cand;
    for (const auto & p : pts) {
      geometry_msgs::msg::Pose q;
      q.position.x = p[0];
      q.position.y = p[1];
      q.position.z = goal.position.z;
      q.orientation = autoware_utils::create_quaternion_from_yaw(p[2]);
      cand.push_back(q);
    }
    const int ne = std::max(1, static_cast<int>(std::ceil(sw.end / 0.1)));
    for (int i = 1; i <= ne; ++i) {
      geometry_msgs::msg::Pose q = P;
      const double f = sw.end * (1.0 - static_cast<double>(i) / ne);
      q.position.x = P.position.x - f * std::cos(pyaw);
      q.position.y = P.position.y - f * std::sin(pyaw);
      if (std::hypot(q.position.x - cand.back().position.x, q.position.y - cand.back().position.y) < 0.05) continue;
      cand.push_back(q);
    }
    cand.back() = P;
    geometry_msgs::msg::PoseArray pa;
    pa.poses = cand;
    if (algo_->hasObstacleOnTrajectory(pa)) {
      tried += "R " + std::to_string(R).substr(0, 4) + ": blocked; ";
      continue;
    }
    fwd = cand;
    r_used = R;
    a1 = b1;
    mid = bm;
    a2 = b2;
  }
  if (fwd.empty()) {
    why = "no swing to the stop past the spot: " + tried;
    return false;
  }
  out.waypoints.clear();
  out.header.frame_id = occupancy_grid_->header.frame_id;
  out.header.stamp = get_clock()->now();
  for (const auto & p : fwd) {
    autoware::freespace_planning_algorithms::PlannerWaypoint wp;
    wp.pose.header = out.header;
    wp.pose.pose = p;
    wp.is_back = false;
    out.waypoints.push_back(wp);
  }
  nero_swing_fwd_end_ = out.waypoints.size() - 1;
  for (size_t i = 1; i < rev.waypoints.size(); ++i) {  // its first point is P, the swing's last
    auto wp = rev.waypoints.at(i);
    wp.pose.header = out.header;
    out.waypoints.push_back(wp);
  }
  nero_one_move_straight_from_ = rev_straight_from > 0 ? nero_swing_fwd_end_ + rev_straight_from : 0;
  char b[420];
  std::snprintf(
    b, sizeof(b),
    "the spot's lane %ld runs against the robot: ONE park = a forward swing into it (%s first, R %.2f m: arc %.0f deg, "
    "%.2f m straight, arc %.0f deg, %.2f m straight) to (%.2f, %.2f, %.1f deg) %.2f m past the spot's axis, then %s",
    lane.id(), first_left ? "left" : "right", r_used, a1 * 180.0 / M_PI, mid, a2 * 180.0 / M_PI, sw.end, P.position.x,
    P.position.y, pyaw * 180.0 / M_PI, past, why_rev.c_str());
  why = b;
  return true;
}

std::optional<FreespacePlannerNode::ForwardTo> FreespacePlannerNode::neroForwardTo(
  const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & P, const double straight_end,
  const std::function<double(double, double)> & across, const double most, const std::string & at, std::string & tried,
  const std::function<bool(const std::vector<geometry_msgs::msg::Pose> &, const std::string &)> & free) const
{
  const double sx = start.position.x, sy = start.position.y, ys = tf2::getYaw(start.orientation);
  const double qyaw = tf2::getYaw(P.orientation);
  const double p1x = P.position.x - straight_end * std::cos(qyaw);
  const double p1y = P.position.y - straight_end * std::sin(qyaw);
  for (const double R : {8.0, 6.0, 4.5, 3.0}) {
    // the gentlest two turns: the other way round (an S) beside its line, the same way round where the lane bends; a robot
    // already lined up gets (nearly) a straight line
    std::vector<std::array<double, 3>> pk;
    double turned = 1e9;
    for (const auto & [first_left, second_left] :
         std::initializer_list<std::pair<bool, bool>>{{true, false}, {false, true}, {true, true}, {false, false}}) {
      double b1 = 0.0, bm = 0.0, b2 = 0.0;
      std::vector<std::array<double, 3>> c;
      if (!nero_dubins_csc(sx, sy, ys, p1x, p1y, qyaw, R, first_left, second_left, 0.1, c, b1, bm, b2)) continue;
      if (b1 > 0.8 || b2 > 0.8 || b1 + b2 >= turned) continue;  // not a loop, not a swing
      turned = b1 + b2;
      pk = c;
    }
    if (pk.empty()) continue;
    ForwardTo f{{}, R, -1e9};
    for (const auto & p : pk) {
      nero_add_pose(f.poses, p[0], p[1], P.position.z, p[2]);
      f.widest = std::max(f.widest, across(p[0], p[1]));
    }
    if (f.widest > most) {
      tried += at + "R " + std::to_string(R).substr(0, 3) + " swings out; ";
      continue;
    }
    const int ne = static_cast<int>(std::ceil(straight_end / 0.1));
    for (int i = 1; i <= ne; ++i) {
      const double d = straight_end * (1.0 - static_cast<double>(i) / ne);
      nero_add_pose(f.poses, P.position.x - d * std::cos(qyaw), P.position.y - d * std::sin(qyaw), P.position.z, qyaw);
    }
    f.poses.back() = P;
    if (free(f.poses, at + "R " + std::to_string(R).substr(0, 3) + " ahead ")) return f;
  }
  return std::nullopt;
}

const std::vector<std::array<double, 2>> & FreespacePlannerNode::neroGoalLane()
{
  if (nero_goal_lane_) return *nero_goal_lane_;
  auto & line = nero_goal_lane_.emplace();
  if (!route_ || !nero_map_ || route_->segments.empty()) return line;
  const auto lane_of = [&](const size_t i) -> std::optional<lanelet::ConstLanelet> {
    const auto id = route_->segments.at(i).preferred_primitive.id;
    if (!nero_map_->laneletLayer.exists(id)) return std::nullopt;
    return nero_map_->laneletLayer.get(id);
  };
  const auto length = [](const lanelet::ConstLanelet & l) {
    return nero_polyline_length(lanelet::utils::to2D(l.centerline()));
  };
  const auto last = lane_of(route_->segments.size() - 1);
  if (!last) return line;
  constexpr double reach = 30.0;  // [m] of lane before and after the goal: more than the way past a place and back needs
  std::deque<lanelet::ConstLanelet> lanes{*last};
  double behind = 0.0;
  for (size_t i = route_->segments.size() - 1; i > 0 && behind < reach; --i) {
    const auto before = lane_of(i - 1);
    if (!before || !lanelet::geometry::follows(*before, lanes.front())) break;
    lanes.push_front(*before);
    behind += length(*before);
  }
  for (double ahead = 0.0; ahead < reach;) {
    const auto end = lanelet::utils::to2D(lanes.back().centerline()).back().basicPoint();
    std::vector<lanelet::ConstLanelet> next;
    for (const auto & near : lanelet::geometry::findWithin2d(nero_map_->laneletLayer, end, 0.5)) {
      const lanelet::ConstLanelet l = near.second;
      if (l.attributeOr(lanelet::AttributeName::Subtype, "") != std::string("road")) continue;
      if (!l.hasAttribute("turn_direction") && lanelet::geometry::follows(lanes.back(), l)) next.push_back(l);
    }
    if (next.size() != 1) break;
    lanes.push_back(next.front());
    ahead += length(next.front());
  }
  for (const auto & l : lanes) {
    for (const auto & p : lanelet::utils::to2D(l.centerline())) {
      if (line.empty() || std::hypot(p.x() - line.back()[0], p.y() - line.back()[1]) > 1e-3) {
        line.push_back({p.x(), p.y()});
      }
    }
  }
  if (line.size() < 2) {
    line.clear();
    return line;
  }
  // (averaging a line of kilometres takes seconds)
  double goal_s = 0.0, goal_left = 0.0;
  nero_line_project(line, route_->goal_pose.position.x, route_->goal_pose.position.y, goal_s, goal_left);
  line = nero_line_averaged(nero_line_between(line, goal_s - reach, goal_s + reach), kNeroExitLineAverageM);
  return line;
}

bool FreespacePlannerNode::neroAlongGoalLane(const geometry_msgs::msg::Pose & place)
{
  constexpr double beside = 5.0;  // [m] from the lane's middle; what lies further away lies beside another lane
  constexpr double along = 0.35;  // [rad] a place that points further away from the lane's direction lies across it
  const auto & line = neroGoalLane();
  if (line.size() < 2) return false;
  double s = 0.0, left = 0.0;
  nero_line_project(line, place.position.x, place.position.y, s, left);
  const double turn = autoware_utils::normalize_radian(tf2::getYaw(place.orientation) - nero_line_yaw(line, s));
  return std::abs(left) < beside && std::abs(turn) < along;
}

// A place beside the lane and the way into it are chosen with a cell more room than the way is watched with
// (checkCurrentTrajectoryCollision): free also with the robot one cell to any side. The map knows an edge no better than a cell, and what
// just fits is blocked as soon as the next map has the edge one cell nearer. Autoware's goal planner too looks at the way it has chosen
// with less than the margin it chose it with (decision_state.cpp).
// Where the robot stands it has not chosen: a way that begins there (`from_here`) has the margin of the watch until it has moved off what
// it stands beside, and a cell more from there on.
bool FreespacePlannerNode::neroRoomToChoose(const std::vector<geometry_msgs::msg::Pose> & way, const bool from_here) const
{
  const double cell = occupancy_grid_->info.resolution;
  const auto free = [this, cell](geometry_msgs::msg::Pose pose, const int i, const int j) {
    pose.position.x += i * cell;
    pose.position.y += j * cell;
    geometry_msgs::msg::PoseArray there;
    there.poses.push_back(pose);
    return !algo_->hasObstacleOnTrajectory(there);
  };
  const auto a_cell_more = [&free](const geometry_msgs::msg::Pose & pose) {
    for (const int i : {-1, 0, 1}) {
      for (const int j : {-1, 0, 1}) {
        if ((i != 0 || j != 0) && !free(pose, i, j)) return false;
      }
    }
    return true;
  };
  bool leaving = from_here;
  for (const auto & pose : way) {
    if (!free(pose, 0, 0)) return false;
    if (a_cell_more(pose)) {
      leaving = false;
    } else if (!leaving) {
      return false;
    }
  }
  return !leaving;
}

// Parallel parking: the shape is Autoware's geometric_parallel_parking (behavior_path_planner_common) and the circle arcs of Vorobieva
// et al. 2015: two arcs, here with a straight between them, and the start they need computed from how far the place lies to the side.
bool FreespacePlannerNode::neroPassAlong(
  const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal,
  autoware::freespace_planning_algorithms::PlannerWaypoints & out, std::string & why, bool & blocked)
{
  constexpr double step = 0.1;           // [m]
  constexpr double most_turn = 1.3;      // [rad] an arc of an S; more is a loop
  constexpr double most_back = 10.0;     // [m] every S to 3.2 m beside is shorter, a third of them to 5 m beside
  constexpr double least_ahead = 1.81;   // [m] the controllers start a move of 1.8 m (as for a spot across the lane)
  constexpr double straight_end = 0.6;   // [m] the wheels stand straight at the gear change (as for a spot across the lane)
  constexpr double swings_out = 0.35;    // [m] of its own line at most (as for a spot across the lane)
  const auto & one = nero_one_move();
  const std::vector<double> radii{one.r_max, 0.5 * (one.r_max + one.r_min), one.r_min};
  const std::vector<double> ends{1.0, 0.5};           // [m] straight into the place
  const std::vector<double> betweens{1.0, 0.5, 0.0};  // [m] straight between the arcs
  const double yg = tf2::getYaw(goal.orientation);

  if (!neroRoomToChoose({goal}, false)) {
    blocked = true;
    why = "blocked: something in the place";
    return false;
  }

  // backwards from `from`: `lead` straight, the S, `end` straight into the place
  std::string tried;
  const auto reverse = [&](const geometry_msgs::msg::Pose & from, const double lead, const double end, const double R) {
    std::vector<geometry_msgs::msg::Pose> poses;
    const double yf = tf2::getYaw(from.orientation);
    std::vector<std::array<double, 3>> s_curve;
    double turned = 1e9, straight = 0.0;
    for (const bool first_left : {true, false}) {
      double a1 = 0.0, mid = 0.0, a2 = 0.0;
      std::vector<std::array<double, 3>> c;
      if (!nero_dubins_s(
            from.position.x - lead * std::cos(yf), from.position.y - lead * std::sin(yf), yf + M_PI,
            goal.position.x + end * std::cos(yg), goal.position.y + end * std::sin(yg), yg + M_PI, R, first_left, step, c, a1,
            mid, a2)) {
        continue;
      }
      if (a1 > most_turn || a2 > most_turn || a1 + a2 >= turned) continue;
      turned = a1 + a2;
      straight = mid;
      s_curve = c;
    }
    if (s_curve.empty() || lead + end + straight + R * turned > most_back) return poses;
    for (double d = 0.0; d < lead; d += step) {
      nero_add_pose(poses, from.position.x - d * std::cos(yf), from.position.y - d * std::sin(yf), goal.position.z, yf);
    }
    for (const auto & p : s_curve) nero_add_pose(poses, p[0], p[1], goal.position.z, p[2] - M_PI);
    const int n = static_cast<int>(std::ceil(end / step));
    for (int i = 1; i <= n; ++i) {
      const double d = end * (1.0 - static_cast<double>(i) / n);
      nero_add_pose(poses, goal.position.x + d * std::cos(yg), goal.position.y + d * std::sin(yg), goal.position.z, yg);
    }
    poses.back() = goal;
    return poses;
  };
  // off its own line, ahead or back: only over ground a lidar has seen on the way here
  const auto free = [&](const std::vector<geometry_msgs::msg::Pose> & poses, const std::string & what, const bool from_here) {
    const bool obstacle = !neroRoomToChoose(poses, from_here);
    if (!obstacle && ground_seen_.under(poses, vehicle_shape_)) return true;
    blocked = true;
    if (!obstacle) nero_way_over_unseen_ = true;
    tried += what + (obstacle ? "blocked; " : "over ground no lidar has seen; ");
    return false;
  };
  const auto label = [](const double R, const double end) {
    return "R " + std::to_string(R).substr(0, 3) + "/" + std::to_string(end).substr(0, 3) + ": ";
  };
  const auto begin = [&]() {
    out.waypoints.clear();
    out.header.frame_id = occupancy_grid_->header.frame_id;
    out.header.stamp = get_clock()->now();
    nero_swing_fwd_end_ = 0;
    nero_one_move_straight_from_ = 0;  // the reverse stays one piece: it is looked at to its end before it begins
  };

  // past the place already, or stopped on the way into it: only the reverse
  for (const double end : ends) {
    for (const double R : radii) {
      const auto back = reverse(start, 0.0, end, R);
      if (back.empty() || !free(back, label(R, end) + "reverse ", true)) continue;
      begin();
      nero_add_waypoints(out, back, true);
      blocked = false;
      char b[200];
      std::snprintf(
        b, sizeof(b), "a place along the lane, from where the robot stands: one reverse (R %.1f m, %.1f m straight at its end)",
        R, end);
      why = b;
      return true;
    }
  }

  const auto & line = neroGoalLane();
  double s0 = 0.0, own = 0.0, sg = 0.0, there = 0.0;
  nero_line_project(line, start.position.x, start.position.y, s0, own);
  nero_line_project(line, goal.position.x, goal.position.y, sg, there);
  const double side = std::abs(own - there);
  const double street = own > there ? 1.0 : -1.0;  // the side of the lane away from the place: left (+), right (-)
  if (
    std::cos(tf2::getYaw(start.orientation) - nero_line_yaw(line, s0)) < std::cos(autoware_utils::deg2rad(35.0)) ||
    side < vehicle_shape_.width) {
    why = (blocked ? "blocked: " : "the robot does not stand in a line beside the place: ") + tried;
    return false;
  }
  double line_end = 0.0;
  for (size_t i = 0; i + 1 < line.size(); ++i) line_end += std::hypot(line[i + 1][0] - line[i][0], line[i + 1][1] - line[i][1]);
  const double front = vehicle_shape_.length - vehicle_shape_.base2back;
  for (const double end : ends) {
    for (const double R : radii) {
      for (const double between : betweens) {
        // the turn p of both arcs that moves the robot `side` across: 2 R (1 - cos p) + between sin p
        const auto moves = [&](const double p) { return 2.0 * R * (1.0 - std::cos(p)) + between * std::sin(p); };
        if (moves(most_turn) < side) continue;
        double lo = 0.0, hi = most_turn;
        for (int i = 0; i < 40; ++i) (moves(0.5 * (lo + hi)) < side ? lo : hi) = 0.5 * (lo + hi);
        const double past = sg + end + 2.0 * R * std::sin(lo) + between * std::cos(lo);
        const double lead = std::max(0.0, s0 + least_ahead - past);
        const auto at = label(R, end);
        if (past + lead + front > line_end) {
          tried += at + "the lane ends before the stop past it; ";
          continue;
        }
        const auto p = nero_line_at(line, past + lead);
        const double yaw = nero_line_yaw(line, past + lead);
        geometry_msgs::msg::Pose P;
        P.position.x = p[0] - own * std::sin(yaw);
        P.position.y = p[1] + own * std::cos(yaw);
        P.position.z = goal.position.z;
        P.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
        const auto back = reverse(P, lead, end, R);
        if (back.empty() || !free(back, at + "reverse ", false)) continue;
        // how far to the street the way ahead gets, measured from the piece of the lane beside it: from all 60 m of the line,
        // for each point of each way, it is most of the time a look at all places takes
        const auto beside_it = nero_line_between(line, s0 - 1.0, past + lead + 1.0);
        const auto across = [&](const double x, const double y) {
          double s = 0.0, left = 0.0;
          nero_line_project(beside_it, x, y, s, left);
          return street * left;
        };
        const auto free_from_here = [&free](const std::vector<geometry_msgs::msg::Pose> & poses, const std::string & what) {
          return free(poses, what, true);
        };
        const auto fwd = neroForwardTo(start, P, straight_end, across, street * own + swings_out, at, tried, free_from_here);
        if (!fwd) continue;
        begin();
        nero_add_waypoints(out, fwd->poses, false);
        nero_swing_fwd_end_ = out.waypoints.size() - 1;
        nero_add_waypoints(out, {back.begin() + 1, back.end()}, true);
        blocked = false;
        char b[300];
        std::snprintf(
          b, sizeof(b),
          "a place along the lane, %.2f m beside the robot's line: %.2f m forward to (%.2f, %.2f), then one reverse (R %.1f m, "
          "%.1f m straight at its begin, %.1f m between the arcs, %.1f m at its end)",
          side, past + lead - s0, P.position.x, P.position.y, R, lead, between, end);
        why = b;
        return true;
      }
    }
  }
  why = (blocked ? "blocked: " : "does not fit: ") + tried;
  return false;
}

// NERO_PARK_PASS: see the switch. start / goal in the costmap frame (= map, checked). blocked: a plan fits but something
// stands on it
bool FreespacePlannerNode::neroPass(
  const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal,
  autoware::freespace_planning_algorithms::PlannerWaypoints & out, std::string & why, bool & blocked)
{
  why.clear();
  blocked = false;
  nero_way_over_unseen_ = false;
  const auto & pp = nero_park_past_f();
  if (!nero_pass().on || !pp.on || !nero_map_ || !occupancy_grid_) return false;
  if (occupancy_grid_->header.frame_id != "map") {
    why = "the costmap is in frame " + occupancy_grid_->header.frame_id + ", not map";
    return false;
  }
  const double gx = goal.position.x, gy = goal.position.y, yg = tf2::getYaw(goal.orientation);
  const bool beside_lane = neroAlongGoalLane(goal);
  if (!beside_lane && !neroInRegisteredSpot(gx, gy)) return false;  // only a park into a place along the lane or a registered spot
  const double sx = start.position.x, sy = start.position.y, ys = tf2::getYaw(start.orientation);
  if (neroInRegisteredSpot(sx, sy)) return false;  // already in it
  if (beside_lane) return neroPassAlong(start, goal, out, why, blocked);
  // the spot's own lane: the road lanelet whose centre line the spot's axis (from its nose) crosses first
  lanelet::ConstLanelet lane;
  double best_t = 1e9, best_s = 0.0;
  for (const auto & ll :
       lanelet::geometry::findWithin2d(nero_map_->laneletLayer, lanelet::BasicPoint2d(gx, gy), 20.0)) {
    const lanelet::ConstLanelet l = ll.second;
    if (l.attributeOr(lanelet::AttributeName::Subtype, "") != std::string("road")) continue;
    double t = 0.0, s = 0.0;
    if (nero_ray_cross(lanelet::utils::to2D(l.centerline()), gx, gy, std::cos(yg), std::sin(yg), 20.0, t, s) &&
        t < best_t) {
      best_t = t;
      best_s = s;
      lane = l;
    }
  }
  if (best_t > 1e8) {
    why = "the spot's axis crosses no road lanelet within 20 m";
    return false;
  }
  const auto cl = lanelet::utils::to2D(lane.centerline());
  double ix = 0.0, iy = 0.0, lyaw = 0.0;
  nero_polyline_at(cl, best_s, ix, iy, lyaw);
  if (std::cos(ys - lyaw) < std::cos(autoware_utils::deg2rad(35.0))) {
    why = "the robot does not stand along the spot's lane";
    return false;
  }
  const double turn = std::abs(autoware_utils::normalize_radian(yg - lyaw));
  if (turn < 0.35 || turn > 2.8) {
    why = "the spot is " + std::to_string(static_cast<int>(turn * 180.0 / M_PI)) + " deg to its lane";
    return false;
  }
  // P = NERO_BPP_PARK_PAST's stop past the spot (behavior_path_planner's formula)
  const double t = pp.r * std::tan(turn / 2.0);
  const double dx = std::cos(lyaw), dy = std::sin(lyaw);
  const double fx = std::cos(yg), fy = std::sin(yg);
  const double nlx = -dy, nly = dx;
  const double spot_left = (gx - ix) * nlx + (gy - iy) * nly;
  const double ax = spot_left > 0.0 ? -nlx : nlx, ay = spot_left > 0.0 ? -nly : nly;  // away from the spot = the street
  const double off = std::clamp(pp.straight - (best_t - t), 0.0, pp.side);
  const double cross_df = dx * fy - dy * fx;
  const double lam = std::abs(cross_df) > 1e-3 ? off * (fx * ay - fy * ax) / cross_df : 0.0;
  // the swing's lead (0), not lane driving's 1.0 m: both moves are ONE plan here, so a stop a little short costs nothing,
  // and a car that stops behind the robot (4 m in the sim) stays clear of the reverse
  const double past = lam + t + (nero_swing().lead >= 0.0 ? nero_swing().lead : pp.lead);
  const double cl_len = nero_polyline_length(cl);
  if (best_s + past > cl_len - 0.3) {
    why = "lanelet " + std::to_string(lane.id()) + " ends before the stop past the spot";
    return false;
  }
  double qx = 0.0, qy = 0.0, qyaw = 0.0;
  nero_polyline_at(cl, best_s + past, qx, qy, qyaw);
  // across the lane at that stop, + = into the street: where the robot's own place in its lane leads, and the stop's
  double rs = 0.0, rt = 0.0, rx = 0.0, ry = 0.0, ryaw = 0.0;
  {
    double best = 1e9;
    for (double s = 0.0; s <= cl_len; s += 0.1) {
      double x = 0.0, y = 0.0, a = 0.0;
      nero_polyline_at(cl, s, x, y, a);
      const double d = std::hypot(sx - x, sy - y);
      if (d < best) {
        best = d;
        rs = s;
        rx = x;
        ry = y;
        ryaw = a;
      }
    }
    const double sgn = spot_left > 0.0 ? -1.0 : 1.0;  // the street is left (+) / right (-) of the lane direction
    rt = sgn * (-(sx - rx) * std::sin(ryaw) + (sy - ry) * std::cos(ryaw));
    if (best > 4.0 || rs > best_s + past + 0.5) {
      why = best > 4.0 ? "the robot is " + std::to_string(best).substr(0, 4) + " m from the spot's lane"
                       : "the robot is past the stop past the spot";
      return false;
    }
  }
  const double most = std::max(rt, off) + nero_pass().side;
  std::vector<double> places{rt};
  const int n_to = static_cast<int>(std::ceil(std::abs(off - rt) / 0.2));
  for (int k = 1; k <= n_to; ++k) places.push_back(rt + (off - rt) * k / n_to);
  for (double o = std::max(rt, off) + 0.25; o <= most + 1e-6; o += 0.25) places.push_back(o);
  const double straight_end = 0.6;  // the last metres along the lane: the wheels stand straight at the gear change
  std::string tried;
  for (const double o : places) {
    for (const double along : {0.0, 0.4, 0.8, 1.2, 1.6, -0.3}) {
      if (best_s + past + along > cl_len - 0.3) continue;
      nero_polyline_at(cl, best_s + past + along, qx, qy, qyaw);
      const double sgn = spot_left > 0.0 ? -1.0 : 1.0;
      geometry_msgs::msg::Pose P;
      P.position.x = qx - sgn * o * std::sin(qyaw);
      P.position.y = qy + sgn * o * std::cos(qyaw);
      P.position.z = goal.position.z;
      P.orientation = autoware_utils::create_quaternion_from_yaw(qyaw);
      const double ahead = (P.position.x - sx) * std::cos(qyaw) + (P.position.y - sy) * std::sin(qyaw);
      const std::string at = std::to_string(o).substr(0, 5) + "/" + std::to_string(along).substr(0, 4) + ": ";
      if (ahead < 1.8) {
        // the controllers start a move of more than 1.0 m (the MPC's stopped state looks 1 m ahead); the rest is for the
        // pose sliding while the robot stands
        tried += at + "too short; ";
        continue;
      }
      autoware::freespace_planning_algorithms::PlannerWaypoints rev;
      std::string why_rev;
      if (!neroOneMove(P, goal, rev, why_rev, true)) {
        if (why_rev.find("blocked") != std::string::npos) blocked = true;
        tried += at + (why_rev.find("blocked") != std::string::npos ? "reverse blocked; " : "no reverse; ");
        continue;
      }
      const size_t rev_straight_from = nero_one_move_straight_from_;
      // across the lane against the line through the robot's own place (the lane's bend counts for nobody)
      const auto across = [&](const double x, const double y) {
        double cx = 0.0, cy = 0.0, ca = 0.0;
        const double s_p =
          std::clamp(rs + (x - rx) * std::cos(ryaw) + (y - ry) * std::sin(ryaw), 0.0, cl_len);
        nero_polyline_at(cl, s_p, cx, cy, ca);
        return sgn * (-(x - cx) * std::sin(ca) + (y - cy) * std::cos(ca));
      };
      const auto free = [&](const std::vector<geometry_msgs::msg::Pose> & poses, const std::string & what) {
        geometry_msgs::msg::PoseArray pa;
        pa.poses = poses;
        if (!algo_->hasObstacleOnTrajectory(pa)) return true;
        blocked = true;
        tried += what + "blocked; ";
        return false;
      };
      const auto fwd = neroForwardTo(start, P, straight_end, across, std::max(rt, o) + 0.35, at, tried, free);
      if (!fwd) continue;
      out.waypoints.clear();
      out.header.frame_id = occupancy_grid_->header.frame_id;
      out.header.stamp = get_clock()->now();
      nero_add_waypoints(out, fwd->poses, false);
      nero_swing_fwd_end_ = out.waypoints.size() - 1;
      for (size_t i = 1; i < rev.waypoints.size(); ++i) {  // its first point is P, the forward move's last
        auto wp = rev.waypoints.at(i);
        wp.pose.header = out.header;
        out.waypoints.push_back(wp);
      }
      nero_one_move_straight_from_ = rev_straight_from > 0 ? nero_swing_fwd_end_ + rev_straight_from : 0;
      blocked = false;
      char b[420];
      std::snprintf(
        b, sizeof(b),
        "in the spot's lane %ld: %.2f m forward along it (R %.1f m, %.2f m across the lane, at most %.2f m further into "
        "the street) to (%.2f, %.2f), then %s",
        lane.id(), ahead, fwd->radius, o - rt, std::max(0.0, fwd->widest - rt), P.position.x, P.position.y, why_rev.c_str());
      why = b;
      return true;
    }
  }
  why = (blocked ? "blocked: " : "does not fit: ") + tried;
  return false;
}

// NERO_PARK_SWING / NERO_PARK_HAZARD: (x, y) inside a registered parking spot (a parking_space tagged nero_spot)
bool FreespacePlannerNode::neroInRegisteredSpot(const double x, const double y) const
{
  const lanelet::BasicPoint2d p(x, y);
  for (const auto & poly : nero_spots_) {
    if (boost::geometry::within(p, poly)) return true;
  }
  return false;
}

// NERO_PARK_HAZARD: see the switch (called every cycle while the Parking scenario is active)
void FreespacePlannerNode::neroPublishHazard()
{
  if (!nero_hazard_pub_ || !route_) return;
  const auto & g = route_->goal_pose.position;
  if (!neroInRegisteredSpot(g.x, g.y)) {
    nero_hazard_state_ = 0;
    return;
  }
  autoware_vehicle_msgs::msg::HazardLightsCommand m;
  m.stamp = get_clock()->now();
  m.command = is_completed_ ? autoware_vehicle_msgs::msg::HazardLightsCommand::DISABLE
                            : autoware_vehicle_msgs::msg::HazardLightsCommand::ENABLE;
  nero_hazard_pub_->publish(m);
  const int st = is_completed_ ? 2 : 1;
  if (st != nero_hazard_state_) {
    nero_hazard_state_ = st;
    RCLCPP_INFO(
      get_logger(), "[NERO_PARK_HAZARD] %s", st == 1 ? "parking into the spot: hazard lights on"
                                                      : "parked: hazard lights off");
  }
}

// NERO_FREESPACE_ONE_MOVE_CREEP: occupied cells (not unknown) beside the vehicle where it stands, from its rear to 0.5 m
// ahead of its nose, from its side out to <side> metres: a parked neighbour that hides the street
int FreespacePlannerNode::neroViewBlockers(const geometry_msgs::msg::Pose & start, const double side) const
{
  if (!occupancy_grid_) return 0;
  const auto & g = *occupancy_grid_;
  const double res = g.info.resolution;
  const int threshold = static_cast<int>(get_parameter("obstacle_threshold").as_int());
  const double front = vehicle_shape_.length - vehicle_shape_.base2back;
  const double rear = vehicle_shape_.base2back;
  const double half_w = vehicle_shape_.width / 2.0;
  const double yaw = tf2::getYaw(start.orientation);
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double gyaw = tf2::getYaw(g.info.origin.orientation);
  const double gc = std::cos(gyaw), gs = std::sin(gyaw);
  int n = 0;
  for (unsigned j = 0; j < g.info.height; ++j) {
    for (unsigned i = 0; i < g.info.width; ++i) {
      const int8_t val = g.data[j * g.info.width + i];
      if (val < threshold) continue;  // free or unknown
      const double lx = (i + 0.5) * res, ly = (j + 0.5) * res;
      const double x = g.info.origin.position.x + gc * lx - gs * ly - start.position.x;
      const double y = g.info.origin.position.y + gs * lx + gc * ly - start.position.y;
      const double u = c * x + s * y;
      const double v = std::abs(-s * x + c * y);
      if (u >= -rear && u <= front + 0.5 && v > half_w + 0.1 && v <= half_w + side) ++n;
    }
  }
  return n;
}

// NERO_FREESPACE_ONE_MOVE_CREEP: see the switch. The creep ends once nothing has been beside the start for as long as a hold for a road
// user takes to end (NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S): a flickering lidar return does not make the vehicle speed up and slow down
void FreespacePlannerNode::neroCreepOut(const double now_s)
{
  if (!nero_creep_from_ || prev_target_index_ != 0 || partial_trajectory_.points.size() < 2) return;
  const auto & cr = nero_one_move_creep();
  auto & points = partial_trajectory_.points;
  const size_t nearest = autoware::motion_utils::findNearestIndex(points, current_pose_.pose.position);
  if (autoware::motion_utils::calcSignedArcLength(points, 0, nearest) > cr.len) {
    nero_creep_from_.reset();
    return;
  }
  const int blockers = neroViewBlockers(*nero_creep_from_, cr.side);
  if (blockers > 0) nero_creep_seen_ = now_s;
  const bool creep = now_s - nero_creep_seen_ <= nero_predicted_hold_release_s();
  if (creep) {
    double along = 0.0;
    for (size_t i = 0; i < points.size() && along <= cr.len; ++i) {
      points.at(i).longitudinal_velocity_mps =
        std::min(points.at(i).longitudinal_velocity_mps, static_cast<float>(cr.kmh / 3.6));
      if (i + 1 < points.size()) along += autoware_utils::calc_distance2d(points.at(i), points.at(i + 1));
    }
  }
  if (creep != nero_creeping_) {
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_ONE_MOVE_CREEP] %d occupied cells within %.1f m beside where the vehicle stood: %s",
      blockers, cr.side, creep ? "creeping out" : "at the move's speed");
  }
  nero_creeping_ = creep;
}

// NERO_FREESPACE_SEARCH_HOLD: see the switch
void FreespacePlannerNode::neroPlanWithHold()
{
  if (nero_search_hold_s() <= 0.0 && nero_search_hold_test_n() <= 0) {
    planTrajectory();
    return;
  }
  {
    std::lock_guard<std::mutex> lk(nero_hold_mtx_);
    nero_hold_traj_ = utils::create_stop_trajectory(current_pose_, get_clock());
  }
  const auto t0 = std::chrono::steady_clock::now();
  nero_hold_count_ = 0;
  nero_search_t0_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(t0.time_since_epoch()).count();
  nero_searching_ = true;
  if (nero_search_forced_ < nero_search_hold_test_n()) {
    // research: a search that fails after its whole time limit (the car's HA* 12-14)
    ++nero_search_forced_;
    rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int64_t>(get_parameter("time_limit").as_double())));
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_SEARCH_HOLD_TEST] search %d/%d forced to fail after %.0f ms (research)",
      nero_search_forced_, nero_search_hold_test_n(), get_parameter("time_limit").as_double());
    reset();
  } else {
    planTrajectory();
  }
  {
    std::lock_guard<std::mutex> lk(nero_hold_mtx_);  // no repeated stop goes out after this point
    nero_searching_ = false;
  }
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (nero_hold_count_ > 0) {
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_SEARCH_HOLD] the search took %.2f s: the stop trajectory went out %d times meanwhile",
      took, nero_hold_count_.load());
  }
}

void FreespacePlannerNode::neroHoldTick()
{
  if (!nero_searching_) return;
  const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now().time_since_epoch()).count();
  if (now - nero_search_t0_ns_ < static_cast<int64_t>(nero_search_hold_s() * 1e9)) return;
  if (now - nero_hold_last_ns_ < 80000000) return;  // at most every 0.08 s
  std::lock_guard<std::mutex> lk(nero_hold_mtx_);
  if (!nero_searching_ || nero_hold_traj_.points.empty()) return;  // the search returned: its own output goes out
  Trajectory hold = nero_hold_traj_;
  hold.header.stamp = get_clock()->now();
  trajectory_pub_->publish(hold);
  nero_hold_last_ns_ = now;
  ++nero_hold_count_;
}

FreespacePlannerNode::Plan FreespacePlannerNode::currentPlan() const
{
  return {
    trajectory_,        partial_trajectory_, reversing_indices_,  prev_target_index_, target_index_,
    nero_one_move_plan_, nero_swing_plan_,    nero_pass_plan_,     nero_lead_end_,     nero_lead_back_,
    nero_swing_fwd_end_, nero_creep_from_,    nero_creeping_,      nero_exit_short_,   nero_lead_unstartable_,
    piece_room_,        turning_point_tries_, turning_point_tried_at_, nero_exit_swing_end_};
}

void FreespacePlannerNode::takeBack(const Plan & plan)
{
  trajectory_ = plan.trajectory;
  partial_trajectory_ = plan.partial_trajectory;
  reversing_indices_ = plan.reversing_indices;
  prev_target_index_ = plan.prev_target_index;
  target_index_ = plan.target_index;
  nero_one_move_plan_ = plan.one_move;
  nero_swing_plan_ = plan.swing;
  nero_pass_plan_ = plan.pass;
  nero_lead_end_ = plan.lead_end;
  nero_lead_back_ = plan.lead_back;
  nero_swing_fwd_end_ = plan.swing_fwd_end;
  nero_creep_from_ = plan.creep_from;
  nero_creeping_ = plan.creeping;
  nero_exit_short_ = plan.exit_short;
  nero_lead_unstartable_ = plan.lead_unstartable;
  piece_room_ = plan.piece_room;
  turning_point_tries_ = plan.turning_point_tries;
  turning_point_tried_at_ = plan.turning_point_tried_at;
  nero_exit_swing_end_ = plan.exit_swing_end;
  is_completed_ = false;
}

bool FreespacePlannerNode::neroKeepPlan()
{
  if (
    reset_in_progress_ || is_completed_ || trajectory_.points.size() <= 1 || partial_trajectory_.points.empty() ||
    !node_param_.replan_when_obstacle_found || (nero_predicted_hold_moving() && nero_holding_)) {
    nero_blocked_since_ = -1.0;
    return false;
  }
  const double now = get_clock()->now().seconds();
  if (!checkCurrentTrajectoryCollision()) {
    if (nero_blocked_since_ >= 0.0) {
      RCLCPP_INFO(
        get_logger(), "[NERO_FREESPACE_KEEP_PLAN] the path is clear again after %.1f s: going on with the plan",
        now - nero_blocked_since_);
      nero_blocked_since_ = -1.0;
      nero_pull_in_.next = 0;
      nero_pull_in_.again.reset();
    }
    return false;
  }
  // blocked: the same stop upstream sends, at once; the plan stays. Stamped now: partial_trajectory_ keeps the stamp of
  // the last clear cycle, and the scenario selector drops a parking trajectory older than th_max_message_delay (1 s) ->
  // standing blocked > 1 s was an emergency stop (izpark-14, run 1217-005417 ghost_s: MRM x2)
  auto stop_trajectory = utils::create_stop_trajectory(partial_trajectory_);
  stop_trajectory.header.stamp = get_clock()->now();
  trajectory_pub_->publish(stop_trajectory);
  debug_pose_array_pub_->publish(utils::trajectory_to_pose_array(trajectory_));
  debug_partial_pose_array_pub_->publish(utils::trajectory_to_pose_array(stop_trajectory));
  is_new_parking_cycle_ = false;
  if (nero_blocked_since_ < 0.0) {
    nero_blocked_since_ = now;
    nero_keep_tries_ = 0;
    nero_keep_try_t_ = -1e9;
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_KEEP_PLAN] something on the path: stopping; the plan is kept and checked every cycle");
  }
  const bool stopped = utils::is_stopped(odom_buffer_, node_param_.th_stopped_velocity_mps);
  const bool looking = nero_pull_in_.next > 0;  // neroPullIn: at the places beside the lane, some in each cycle
  if (!stopped || (!looking && (now - nero_blocked_since_ < nero_keep_plan_s() || now - nero_keep_try_t_ < nero_keep_plan_s()))) {
    return true;
  }
  // still blocked, standing: look for another way from here; the kept plan stays until one is found
  nero_keep_try_t_ = now;
  nero_keep_tries_ += !looking;
  const auto kept = currentPlan();
  neroPlanWithHold();
  if (trajectory_.points.size() > 1) {
    partial_trajectory_ =
      utils::get_partial_trajectory(trajectory_, prev_target_index_, target_index_, get_clock());
    RCLCPP_INFO(
      get_logger(), "[NERO_FREESPACE_KEEP_PLAN] blocked %.1f s: another way from here found (try %d): taking it",
      now - nero_blocked_since_, nero_keep_tries_);
    nero_blocked_since_ = -1.0;
    return true;
  }
  takeBack(kept);
  if (nero_pull_in_.next > 0) return true;  // not looked at all of them yet
  RCLCPP_INFO(
    get_logger(),
    "[NERO_FREESPACE_KEEP_PLAN] blocked %.1f s: no other way from here yet (try %d): the plan is kept, again in %.1f s",
    now - nero_blocked_since_, nero_keep_tries_, nero_keep_plan_s());
  return true;
}

void FreespacePlannerNode::neroStay()
{
  trajectory_ = utils::create_stop_trajectory(current_pose_, get_clock());
  partial_trajectory_ = trajectory_;
  reversing_indices_.clear();
  prev_target_index_ = 0;
  target_index_ = trajectory_.points.size() - 1;
  is_completed_ = true;
}

// whether this parking move is the pull-in, the scenario selector says
bool FreespacePlannerNode::neroPullsIn() const
{
  return route_ && task_ == parking_task::pull_in(*route_);
}

bool FreespacePlannerNode::neroStillInItsLine(const geometry_msgs::msg::Pose & pose)
{
  constexpr double off = 0.3;                            // [m] as far as it can stand beside a plan along the lane
  const double turned = autoware_utils::deg2rad(5.0);    // [rad]
  if (!nero_pull_in_.stop) return true;
  const auto & line = neroGoalLane();
  double s = 0.0, left = 0.0, s_stop = 0.0, left_stop = 0.0;
  nero_line_project(line, pose.position.x, pose.position.y, s, left);
  nero_line_project(line, nero_pull_in_.stop->position.x, nero_pull_in_.stop->position.y, s_stop, left_stop);
  return std::abs(left - left_stop) < off &&
         std::abs(autoware_utils::normalize_radian(tf2::getYaw(pose.orientation) - nero_line_yaw(line, s))) < turned;
}

// The place, once taken, stays the place: Autoware's goal planner decides once too (decision_state.cpp). A short blockage is
// neroKeepPlan's: the same way goes on. A longer one: a new way into the same place from where the robot stands, then another place. In its
// line in the lane that happens once: from there it could go back and forth between two. Half-way in, all places are asked for as long as
// it is blocked, as Autoware's goal planner does when it is stuck, or it stands across the lane for good (T-2119_slow, 2026-12-30).
void FreespacePlannerNode::neroPullIn(const geometry_msgs::msg::Pose & start, const double now_s)
{
  constexpr double again_after = 0.5;  // [s] between two looks while there is no plan
  constexpr double give_up = 20.0;     // [s] without a way, still in the lane: it stays there
  const double wait = nero_pass().wait;  // [s] for what is in the way to go, as with a spot across the lane
  auto & p = nero_pull_in_;
  nero_lead_in_now_ = false;  // (a straight move first helps the search's plans)
  if (nero_repark_now_) {     // it stands in its place
    reset();
    return;
  }
  std::string why;
  if (p.place && neroParkedEnough(start, *p.place, why)) {
    RCLCPP_INFO(get_logger(), "[pull_in] in its place (%s): done", why.c_str());
    neroStay();
    return;
  }

  if (!p.stop) {
    // the same route once more, and it stands beside the lane already: at least as far as the nearest place, less what it stops beside it
    constexpr double beside = pull_in::least_right - 0.2;  // [m]
    const double along = autoware_utils::deg2rad(15.0);  // [rad] as a place counts as reached (NERO_FREESPACE_PARKED_BOX)
    const auto & line = neroGoalLane();
    double s = 0.0, left = 0.0, s_goal = 0.0, left_goal = 0.0;
    nero_line_project(line, start.position.x, start.position.y, s, left);
    nero_line_project(line, route_->goal_pose.position.x, route_->goal_pose.position.y, s_goal, left_goal);
    const double turned = autoware_utils::normalize_radian(tf2::getYaw(start.orientation) - nero_line_yaw(line, s));
    if (left_goal - left > beside && std::abs(turned) < along) {
      RCLCPP_INFO(get_logger(), "[pull_in] it stands %.1f m beside the lane already: done", left_goal - left);
      neroStay();
      return;
    }
  }

  // blocked with a plan (neroKeepPlan asks), or without one
  const bool has_plan = nero_blocked_since_ >= 0.0;
  if (has_plan) {
    p.since = -1.0;
  } else {
    if (p.next == 0 && now_s - p.tried_at < again_after && p.since >= 0.0) {
      reset();
      return;
    }
    if (p.since < 0.0) p.since = now_s;
  }
  p.tried_at = now_s;
  const double waited = now_s - (has_plan ? nero_blocked_since_ : p.since);

  autoware::freespace_planning_algorithms::PlannerWaypoints way;
  bool blocked = false;
  const auto take = [&](const std::string & what) {
    RCLCPP_INFO(get_logger(), "[pull_in] %s: %s", what.c_str(), why.c_str());
    neroTakePass(way);
    p.next = 0;
    p.closer.reset();
    p.again.reset();
    p.since = -1.0;
    p.reason.clear();
  };
  if (p.place) {
    if (neroPass(start, *p.place, way, why, blocked)) {
      take("into its place");
      return;
    }
    p.reason = why;
  }

  const bool first = !p.place;
  // (out of its line, from 35 deg on, one reverse from where it stands is all neroPassAlong has: further in, never back and forth)
  if (first || (waited >= wait && (!p.changed || !neroStillInItsLine(start)))) {
    if (!p.stop) p.stop = start;
    const auto & line = neroGoalLane();
    double s_goal = 0.0, left_goal = 0.0, s_stop = 0.0, left_stop = 0.0;
    nero_line_project(line, route_->goal_pose.position.x, route_->goal_pose.position.y, s_goal, left_goal);
    nero_line_project(line, p.stop->position.x, p.stop->position.y, s_stop, left_stop);
    // At a stop with many free places and no way into them, all of them take several cycles, and no path goes out meanwhile (T-2052: one
    // every 0.3 s, the robot still rolling). So a look has half of each cycle and goes on in the next one with the place it came to.
    const auto begun = std::chrono::steady_clock::now();
    const std::chrono::duration<double> share(0.5 / node_param_.update_rate);
    const auto places = pull_in::offsets();
    const auto from_the_first = [&]() {
      p.next = 0;
      p.so_far = pull_in::Refused();
      p.closer.reset();
    };
    bool in_this_cycle = p.next == 0;  // all of the look so far
    if (in_this_cycle) from_the_first();
    auto & refused = p.so_far;
    // What stood in a nearer place when it was asked, cycles ago, can have gone since (T-2069: the car ahead drove off), and ground can have
    // been seen. So a place is taken only when the nearer ones have been refused in this cycle, or once more since it was found. A look that
    // begins again ends no further along the list than the one before, or takes what it finds: it cannot go on for ever.
    const auto nearer_ones_still_refused = [&]() {
      if (in_this_cycle || (p.again && p.next >= *p.again)) return true;
      p.again = p.next;
      from_the_first();
      in_this_cycle = true;
      return false;
    };
    const auto persons = nero_objects_ ? people::find(*nero_objects_) : std::vector<people::Person>();
    const auto place_at = [&](const pull_in::Offset & o) {
      const auto m = nero_line_at(line, s_goal + o.along);
      const double yaw = nero_line_yaw(line, s_goal + o.along);
      geometry_msgs::msg::Pose place = start;
      place.position.x = m[0] - (left_stop - o.right) * std::sin(yaw);
      place.position.y = m[1] + (left_stop - o.right) * std::cos(yaw);
      place.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
      return place;
    };
    const auto go_into = [&](const pull_in::Offset & o) {
      p.changed = !first;
      p.place = place_at(o);
      p.refused = refused;
      char b[120];
      std::snprintf(
        b, sizeof(b), "%s %.1f m to the right, %.1f m along the lane", first ? "a place" : "another place", o.right, o.along);
      take(b + std::string(", before it ") + pull_in::to_text(refused));
    };
    // As near to the goal one place with the aim to everybody is better than one further right without it. None: the furthest right that the
    // map leaves (it keeps the hard distance), slowly past them.
    const auto go_closer = [&]() {
      const auto o = *p.closer;
      p.closer.reset();
      if (!neroPass(start, place_at(o), way, why, blocked)) return false;
      go_into(o);
      return true;
    };
    const auto can_be_taken = [&](const pull_in::Offset & o) {
      if (s_goal + o.along < 0.0) return false;  // before the lane this route came on
      const auto place = place_at(o);
      if (!neroRoomToChoose({place}, false)) {
        ++refused.taken;
        return false;
      }
      const bool before_a_person = std::any_of(persons.begin(), persons.end(), [&](const auto & person) {
        return people::stands_before(person, place, o.right, vehicle_shape_);
      });
      const bool before_a_car =
        nero_objects_ && std::any_of(nero_objects_->objects.begin(), nero_objects_->objects.end(), [&](const auto & object) {
          return pull_in::a_car_waits(
            object, nero_car_moved_at_.count(object.object_id.uuid) > 0, place, o.right, vehicle_shape_);
        });
      if (before_a_person || before_a_car) {
        ++refused.waits;
        return false;
      }
      if (!neroPass(start, place, way, why, blocked)) {
        ++(nero_way_over_unseen_ ? refused.not_seen : blocked ? refused.blocked : refused.no_way);
        return false;
      }
      if (std::any_of(way.waypoints.begin(), way.waypoints.end(), [&](const auto & w) {
            return people::gap(w.pose.pose, persons, vehicle_shape_) < people::aim;
          })) {
        if (!p.closer) p.closer = o;
        return false;
      }
      return true;
    };
    while (true) {
      const bool all_asked = p.next == places.size();
      if (p.closer && (all_asked || std::abs(places[p.next].along) > std::abs(p.closer->along) + 1e-6)) {
        if (!nearer_ones_still_refused()) continue;
        if (go_closer()) return;
      }
      if (all_asked) break;
      if (can_be_taken(places[p.next])) {
        if (!nearer_ones_still_refused()) continue;
        go_into(places[p.next]);
        return;
      }
      ++p.next;
      if (std::chrono::steady_clock::now() - begun > share) {
        reset();
        return;
      }
    }
    p.again.reset();
    p.next = 0;
    if (first) {
      p.reason = refused.blocked + refused.not_seen + refused.no_way > 0 ? "no free way into a place beside the lane"
                 : refused.waits > 0                                    ? "somebody waits at every free place beside the lane"
                                                                        : "no free place beside the lane";
    }
    if (const auto text = pull_in::to_text(refused); !p.looked || text != pull_in::to_text(p.refused)) {
      RCLCPP_INFO(get_logger(), "[pull_in] no way into %s: %s", first ? "a place" : "another place", text.c_str());
    }
    p.looked = true;
    p.refused = refused;
  }

  if (waited >= (first ? wait : give_up) && neroStillInItsLine(start)) {
    RCLCPP_INFO(get_logger(), "[pull_in] %s since %.0f s: it stays in the lane", p.reason.c_str(), waited);
    neroStay();
    return;
  }
  reset();
}

void FreespacePlannerNode::neroPublishPullIn(const double now_s)
{
  const auto & p = nero_pull_in_;
  if (!nero_pull_in_factor_ || !p.stop) return;
  const double since = nero_blocked_since_ >= 0.0 ? nero_blocked_since_ : p.since;
  if (!is_completed_ && since >= 0.0) {
    char b[80];
    std::snprintf(
      b, sizeof(b), "%s, for %.0f s: ", neroStillInItsLine(current_pose_.pose) ? "in the lane" : "half-way into its place",
      now_s - since);
    const std::string detail = b + (p.reason.empty() ? std::string("something on its way") : p.reason.substr(0, 200));
    nero_pull_in_factor_->add(
      0.0, current_pose_.pose, autoware::planning_factor_interface::PlanningFactor::STOP,
      autoware::planning_factor_interface::SafetyFactorArray{}, true, 0.0, 0.0, detail);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "[pull_in] stands %s", detail.c_str());
  }
  nero_pull_in_factor_->publish();
}

void FreespacePlannerNode::neroTakePass(const autoware::freespace_planning_algorithms::PlannerWaypoints & way)
{
  const bool forward_first = !way.waypoints.front().is_back;
  nero_one_move_plan_ = true;
  nero_swing_plan_ = forward_first;  // driven like the swing: the reverse takes over on the roll, the wheels unwind at its end
  nero_pass_plan_ = forward_first;   // ... without the swing's gap rule (it crosses no other lane)
  nero_pass_wait_since_ = -1.0;
  nero_swing_waiting_ = false;
  nero_straight_wait_since_ = -1.0;
  nero_lead_end_ = -1;
  const double kmh = nero_one_move().kmh > 0.0 ? nero_one_move().kmh : node_param_.waypoints_velocity;
  trajectory_ = utils::create_trajectory(current_pose_, way, kmh);
  for (size_t i = 0; forward_first && i <= nero_swing_fwd_end_ && i < trajectory_.points.size(); ++i) {
    trajectory_.points.at(i).longitudinal_velocity_mps = nero_pass().kmh / 3.6;
  }
  reversing_indices_ = utils::get_reversing_indices(trajectory_);
  if (neroOwnStraight() && nero_one_move_straight_from_ > nero_swing_fwd_end_ + 1) {
    const size_t cut = nero_straight_cut(trajectory_, nero_one_move_straight_from_);
    if (cut + 5 < trajectory_.points.size() && cut > nero_swing_fwd_end_ + 5) {
      reversing_indices_.push_back(cut);
      std::sort(reversing_indices_.begin(), reversing_indices_.end());
    }
  }
  prev_target_index_ = 0;
  target_index_ = utils::get_next_target_index(
    trajectory_.points.size(), reversing_indices_, prev_target_index_);
}

void FreespacePlannerNode::planTrajectory()
{
  if (occupancy_grid_ == nullptr) {
    return;
  }
  // of the last plan
  nero_creep_from_.reset();
  nero_exit_short_.reset();
  nero_exit_swing_end_ = std::numeric_limits<size_t>::max();  // (set with the one move, below)
  nero_lead_unstartable_ = false;
  turning_point_tries_ = 0;  // a new plan comes to its turning points for the first time (a kept one gets its own back)

  if (nero_predicted_hold_moving() && get_clock()->now().seconds() - nero_failed_search_t_ < 1.0) {
    // NERO_FREESPACE_PREDICTED_HOLD_MOVING: a full A* search that found nothing used its whole time limit inside this
    // timer; the next one waits 1 s so the hold keeps being published (sim: after a hold for a person standing on the
    // path, 9 failing searches back to back dropped the trajectory rate -> emergency stop)
    reset();
    return;
  }

  if (nero_straight_wait_since_ >= 0.0) {
    // NERO_FREESPACE_STRAIGHT_IN_WAIT_S: while waiting for a blocked straight approach, re-plan
    // every 0.5 s (a full A* search each cycle would keep a CPU core busy)
    const double now = get_clock()->now().seconds();
    if (now - nero_straight_wait_try_ < 0.5) {
      reset();
      return;
    }
    nero_straight_wait_try_ = now;
  }

  // Provide robot shape and map for the planner
  algo_->setMap(nero_half_cell() ? nero_half_cell_grid(*occupancy_grid_) : *occupancy_grid_);

  // Calculate poses in costmap frame
  const auto current_pose_in_costmap_frame = utils::transform_pose(
    current_pose_.pose,
    getTransform(occupancy_grid_->header.frame_id, current_pose_.header.frame_id));

  if (neroPullsIn()) {  // never what comes below: there the vehicle that stands at its stop in the lane is parked at the goal
    if (!nero_map_ || occupancy_grid_->header.frame_id != "map") {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "[pull_in] waiting for the lanes and a parking map in the frame map");
      reset();
    } else if (neroGoalLane().size() < 2) {
      RCLCPP_WARN(get_logger(), "[pull_in] no lane at the goal: it stays where it is");
      neroStay();
    } else {
      neroPullIn(current_pose_in_costmap_frame, get_clock()->now().seconds());
    }
    return;
  }

  auto goal_pose_in_costmap_frame = utils::transform_pose(
    goal_pose_.pose, getTransform(occupancy_grid_->header.frame_id, goal_pose_.header.frame_id));

  nero_goal_slid_ = false;  // NERO_PARK_SHORT_REVERSE
  if (const double slide = nero_goal_slide_m(); slide > 0.0) {
    const auto blocked = [this](const geometry_msgs::msg::Pose & p) {
      geometry_msgs::msg::PoseArray a;
      a.poses.push_back(p);
      return algo_->hasObstacleOnTrajectory(a);
    };
    if (blocked(goal_pose_in_costmap_frame)) {
      const auto & g = goal_pose_in_costmap_frame;
      const double yaw = tf2::getYaw(g.orientation);
      const double ux = std::cos(yaw);
      const double uy = std::sin(yaw);
      const auto & c = current_pose_in_costmap_frame.position;
      const double sgn =
        (c.x - g.position.x) * ux + (c.y - g.position.y) * uy >= 0.0 ? 1.0 : -1.0;
      bool found = false;
      for (int k = 1; k * 0.05 <= slide + 1e-6 && !found; ++k) {
        auto p = g;
        p.position.x += sgn * k * 0.05 * ux;
        p.position.y += sgn * k * 0.05 * uy;
        if (!blocked(p)) {
          RCLCPP_INFO(
            get_logger(),
            "[NERO_FREESPACE_GOAL_SLIDE_M] goal blocked: planning to the pose %.2f m out of it",
            k * 0.05);
          goal_pose_in_costmap_frame = p;
          nero_goal_slid_ = true;
          found = true;
        }
      }
      if (!found) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "[NERO_FREESPACE_GOAL_SLIDE_M] goal blocked up to %.2f m out of it", slide);
      }
    }
  }

  // NERO_FREESPACE_PARKED_BOX: a vehicle already standing parked at the goal (a route sent again at home) is done
  // (not in the middle of a move that goes on to the goal)
  if (nero_parked_box().on && !nero_repark_now_ && !at_turning_point_) {
    std::string why;
    if (neroParkedEnough(current_pose_.pose, goal_pose_.pose, why)) {
      RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_PARKED_BOX] already parked at the goal (%s): done", why.c_str());
      neroStay();
      return;
    }
  }

  // NERO_FREESPACE_START_ESCAPE (a start inside the margin) / NERO_FREESPACE_STALL_S, NERO_FREESPACE_MIN_SEGMENT (stood
  // with a plan that says move): begin with a straight move the vehicle can start; A* plans on from its end
  std::vector<autoware::freespace_planning_algorithms::PlannerWaypoint> nero_lead;
  auto plan_start = current_pose_in_costmap_frame;
  {
    bool start_blocked = false;
    if (nero_start_escape()) {
      geometry_msgs::msg::PoseArray a;
      a.poses.push_back(current_pose_in_costmap_frame);
      start_blocked = algo_->hasObstacleOnTrajectory(a);
      const double now_s = get_clock()->now().seconds();
      if (!start_blocked) {
        nero_start_blocked_since_ = -1.0;
      } else {
        if (nero_start_blocked_since_ < 0.0) nero_start_blocked_since_ = now_s;
        const double held = now_s - nero_start_blocked_since_;
        if (held < nero_start_escape_hold_s()) {
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "[NERO_FREESPACE_START_ESCAPE] the start is inside the margin since %.1f s: waiting %.1f s before "
            "escaping",
            held, nero_start_escape_hold_s());
          start_blocked = false;  // A* below says "Invalid start or goal pose" as upstream; planned again next cycle
        }
      }
    }
    if (start_blocked || nero_lead_in_now_) {
      std::string why;
      if (neroLeadIn(current_pose_in_costmap_frame, start_blocked, nero_lead, why)) {
        plan_start = nero_lead.back().pose.pose;
        RCLCPP_INFO(
          get_logger(), "[%s] %s: %s, then A* from there",
          start_blocked ? "NERO_FREESPACE_START_ESCAPE" : "NERO_FREESPACE_STALL_S",
          start_blocked ? "the start is inside the margin" : "planning again", why.c_str());
      } else {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000, "[%s] no straight move it can start from here: %s",
          start_blocked ? "NERO_FREESPACE_START_ESCAPE" : "NERO_FREESPACE_STALL_S", why.c_str());
      }
    }
    nero_lead_unstartable_ = nero_lead_in_now_;
    nero_lead_in_now_ = false;
  }

  // NERO_PARK_SWING: a spot across the opposite lane: the forward swing into it + the one reverse, as one plan
  nero_swing_plan_ = false;
  nero_pass_plan_ = false;
  nero_finish_extended_ = false;  // NERO_FREESPACE_FINISH_SHORT: once per plan
  if (nero_swing().on && nero_one_move().on && nero_lead.empty() && !nero_repark_now_) {
    autoware::freespace_planning_algorithms::PlannerWaypoints om;
    std::string why;
    if (neroSwing(plan_start, goal_pose_in_costmap_frame, om, why)) {
      RCLCPP_INFO(get_logger(), "[NERO_PARK_SWING] %s", why.c_str());
      nero_one_move_plan_ = true;
      nero_swing_plan_ = true;
      nero_swing_waiting_ = false;
      nero_straight_wait_since_ = -1.0;
      nero_lead_end_ = -1;
      const double kmh = nero_one_move().kmh > 0.0 ? nero_one_move().kmh : node_param_.waypoints_velocity;
      trajectory_ = utils::create_trajectory(current_pose_, om, kmh);
      for (size_t i = 0; i <= nero_swing_fwd_end_ && i < trajectory_.points.size(); ++i) {
        trajectory_.points.at(i).longitudinal_velocity_mps = nero_swing().kmh / 3.6;
      }
      reversing_indices_ = utils::get_reversing_indices(trajectory_);
      if (neroOwnStraight() && nero_one_move_straight_from_ > nero_swing_fwd_end_ + 1) {
        const size_t cut = nero_straight_cut(trajectory_, nero_one_move_straight_from_);
        if (cut + 5 < trajectory_.points.size() && cut > nero_swing_fwd_end_ + 5) {
          reversing_indices_.push_back(cut);
          std::sort(reversing_indices_.begin(), reversing_indices_.end());
          RCLCPP_INFO(
            get_logger(), "[NERO_FREESPACE_ONE_MOVE] the straight into the goal as its own segment: %.2f m",
            autoware_utils::calc_distance2d(trajectory_.points.at(cut), trajectory_.points.back()));
        }
      }
      prev_target_index_ = 0;
      target_index_ = utils::get_next_target_index(
        trajectory_.points.size(), reversing_indices_, prev_target_index_);
      return;
    }
    if (!why.empty()) {
      RCLCPP_INFO(get_logger(), "[NERO_PARK_SWING] no swing: %s", why.c_str());
    }
  }

  // NERO_FREESPACE_ONE_MOVE: the one move a driver makes, before A* (not after a straight escape / lead-in, not for the
  // re-park's straight piece)
  if (nero_one_move().on && nero_lead.empty() && !nero_repark_now_) {
    autoware::freespace_planning_algorithms::PlannerWaypoints om;
    std::string why;
    // NERO_FREESPACE_EXIT: the way out of a spot = the move to the pose beside the lane's middle + the way back onto it
    // (neroExitReturn). Once that was planned the goal is its end; the pose beside the middle still comes first as
    // long as one move reaches it (planned again before or on the arc), past it the move goes straight on to that end.
    const bool to_the_end = nero_exit_active_ && nero_exit_via_;
    bool one_move = neroOneMove(plan_start, to_the_end ? *nero_exit_via_ : goal_pose_in_costmap_frame, om, why);
    size_t straight_from = nero_one_move_straight_from_;  // (the way back replaces its final straight, from the same point)
    bool returns = false;
    if (one_move && nero_exit_active_) {
      std::string back;
      returns = neroExitReturn(om, back);
      if (returns) {
        why += ", " + back;
      } else if (!back.empty()) {
        RCLCPP_INFO(
          get_logger(), "[NERO_FREESPACE_EXIT] no way back onto the lane's middle (%s): the move ends beside it",
          back.c_str());
        nero_exit_short_ = om;
        nero_exit_short_from_ = nero_one_move_straight_from_;
      }
    } else if (to_the_end) {
      one_move = neroOneMove(plan_start, goal_pose_in_costmap_frame, om, why);
      straight_from = nero_one_move_straight_from_;
    }
    if (one_move) {
      RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_ONE_MOVE] %s", why.c_str());
      nero_one_move_plan_ = true;
      nero_straight_wait_since_ = -1.0;
      nero_lead_end_ = -1;
      const double kmh = nero_one_move().kmh > 0.0 ? nero_one_move().kmh : node_param_.waypoints_velocity;
      trajectory_ = utils::create_trajectory(current_pose_, om, kmh);
      if (returns) neroExitInLaneSpeed();
      if (nero_one_move_creep().on && !om.waypoints.empty() && !om.waypoints.front().is_back) {
        nero_creep_from_ = plan_start;
        nero_creep_seen_ = -1e9;
      }
      reversing_indices_ = utils::get_reversing_indices(trajectory_);
      if (const size_t cut = neroOneMoveSplit(straight_from); cut > 0) {
        nero_exit_swing_end_ = cut + 1;
        if (!returns) {  // (with the way back the move goes on in one piece)
          reversing_indices_.push_back(cut);
          RCLCPP_INFO(
            get_logger(), "[NERO_FREESPACE_ONE_MOVE] the straight into the goal as its own segment: %.2f m",
            autoware_utils::calc_distance2d(trajectory_.points.at(cut), trajectory_.points.back()));
        }
      }
      prev_target_index_ = 0;
      target_index_ = utils::get_next_target_index(
        trajectory_.points.size(), reversing_indices_, prev_target_index_);
      return;
    }
    RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_ONE_MOVE] no one move fits (%s): A*", why.c_str());
  }

  // NERO_PARK_PASS: in the spot's own lane, short of the stop past it: forward along the lane + the one reverse
  if (nero_pass().on && nero_one_move().on && nero_lead.empty() && !nero_repark_now_) {
    autoware::freespace_planning_algorithms::PlannerWaypoints om;
    std::string why;
    bool blocked = false;
    if (neroPass(plan_start, goal_pose_in_costmap_frame, om, why, blocked)) {
      RCLCPP_INFO(get_logger(), "[NERO_PARK_PASS] %s", why.c_str());
      neroTakePass(om);
      return;
    }
    if (!why.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "[NERO_PARK_PASS] no: %s", why.substr(0, 400).c_str());
    }
    const double now = get_clock()->now().seconds();
    if (!blocked) {
      nero_pass_wait_since_ = -1.0;
    } else if (nero_pass().wait > 0.0) {
      // (a wait older than 3 x <wait> belongs to an earlier stop)
      if (nero_pass_wait_since_ < 0.0 || now - nero_pass_wait_since_ > 3.0 * nero_pass().wait + 5.0) {
        nero_pass_wait_since_ = now;
      }
      if (now - nero_pass_wait_since_ < nero_pass().wait) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "[NERO_PARK_PASS] something stands on the way past the spot: waiting (%.1f of %.1f s) before A*",
          now - nero_pass_wait_since_, nero_pass().wait);
        reset();
        return;
      }
    }
  }

  nero_one_move_plan_ = false;
  // execute planning
  const rclcpp::Time start = get_clock()->now();
  std::string error_msg;
  bool result = false;
  if (nero_repark_now_) {
    // NERO_FREESPACE_REPARK_DEG: only the pose before the goal + the straight piece (below); A* to
    // the goal itself fails when the vehicle already stands on it a few degrees off
    result = true;
  } else {
    try {
      result = algo_->makePlan(plan_start, goal_pose_in_costmap_frame);
    } catch (const std::exception & e) {
      error_msg = e.what();
    }
  }
  const rclcpp::Time end = get_clock()->now();
  if (!result && !nero_repark_now_ && (end - start).seconds() > 0.1) {
    nero_failed_search_t_ = end.seconds();
  }

  RCLCPP_DEBUG(get_logger(), "Freespace planning: %f [s]", (end - start).seconds());

  if (result) {
    RCLCPP_DEBUG(get_logger(), "Found goal!");
    autoware::freespace_planning_algorithms::PlannerWaypoints waypoints;
    if (!nero_repark_now_) waypoints = algo_->getWaypoints();
    size_t straight_from = 0;  // index of the first point of the straight piece (0 = none)
    if (const double d = nero_straight_in_m();
        d > 0.0 && (nero_repark_now_ || waypoints.waypoints.size() > 1)) {
      const bool back = nero_repark_now_ ? nero_repark_back_ : waypoints.waypoints.back().is_back;
      const auto & goal = goal_pose_in_costmap_frame;
      const double yaw = tf2::getYaw(goal.orientation);
      const double ux = std::cos(yaw);
      const double uy = std::sin(yaw);
      const double sgn = back ? 1.0 : -1.0;  // the side of the goal the vehicle comes from
      std::string why;
      bool only_blocked = true;  // every failure was an occupied pose (not geometry)
      // NERO_FREESPACE_STRAIGHT_FWD_MIN_M: a forward straight piece long enough to start even after the vehicle
      // stopped 0.2-0.3 m early at the end of a reverse before it (the MPC/PID deadlock, see there)
      const double fwd_min = back ? 0.0 : nero_straight_fwd_min_m();
      const double dd = fwd_min > 0.0 ? std::max(d, fwd_min + 0.35) : d;
      for (const double f : {1.0, 0.75, 0.5, 0.33}) {
        // a time budget for the extra A* calls: the timer must publish at least every second
        // (topic_state_monitor on the trajectory: 1 s -> MRM). Over budget = try again later.
        if ((get_clock()->now() - start).seconds() > 0.4) {
          why += "time budget (0.4 s) used up; ";
          break;
        }
        if (fwd_min > 0.0 && f * dd < fwd_min + 0.35) continue;
        if (nero_straight_in_stop() && f * dd < 0.8) {
          // with its own segment the straight piece must be long enough to cut (0.3 m) and still
          // drive straight; shorter ones keep the +-1.5 m curvature feed-forward: skip, then wait
          // (blocked) or the plan without it and NERO_FREESPACE_REPARK_DEG
          continue;
        }
        auto pre = goal;
        pre.position.x += sgn * f * dd * ux;
        pre.position.y += sgn * f * dd * uy;
        bool pre_found = false;
        std::string astar_err;
        try {
          // A* throws when the pose is blocked or unreachable: that is "no plan" here, never an
          // exception out of the timer (it would stop the planner)
          pre_found = algo_->makePlan(plan_start, pre);
        } catch (const std::exception & e) {
          pre_found = false;
          astar_err = e.what();
        }
        const std::string dtxt = std::to_string(f * dd).substr(0, 4) + " m: ";
        if (!pre_found) {
          why += dtxt + "no plan to the pose before the goal (" + astar_err + "); ";
          only_blocked = only_blocked && astar_err.find("Invalid") != std::string::npos;
        } else {
          auto w2 = algo_->getWaypoints();
          if (w2.waypoints.empty()) {
            why += dtxt + "empty plan; ";
            only_blocked = false;
          } else if (!nero_repark_now_ && w2.waypoints.back().is_back != back) {
            why += dtxt + "it arrives in the other direction; ";
            only_blocked = false;
          } else if (
            !nero_repark_now_ && nero_direction_changes(w2) > nero_direction_changes(waypoints)) {
            only_blocked = false;
            why += dtxt + "more direction changes (" + std::to_string(nero_direction_changes(w2)) +
                   " vs " + std::to_string(nero_direction_changes(waypoints)) + "); ";
          } else {
            // the straight piece on the goal's axis, from where that plan ends (along the axis) to
            // the goal
            const auto & last = w2.waypoints.back().pose.pose.position;
            const double s0 = std::max(
              0.3, sgn * ((last.x - goal.position.x) * ux + (last.y - goal.position.y) * uy));
            const int n = std::max(1, static_cast<int>(std::ceil(s0 / 0.1)));
            geometry_msgs::msg::PoseArray straight;
            straight.header = w2.header;
            for (int i = n - 1; i >= 0; --i) {
              auto p = goal;
              p.position.x += sgn * s0 * i / n * ux;
              p.position.y += sgn * s0 * i / n * uy;
              straight.poses.push_back(p);
            }
            // NERO_FREESPACE_STRAIGHT_IN 2nd field: on past the goal for the controller's short stop, only when free
            double over_used = 0.0;
            if (const double over = nero_straight_in_over_m(); over > 0.0) {
              auto longer = straight;
              const int m = std::max(1, static_cast<int>(std::ceil(over / 0.1)));
              for (int k = 1; k <= m; ++k) {
                auto p = goal;
                p.position.x -= sgn * over * k / m * ux;
                p.position.y -= sgn * over * k / m * uy;
                longer.poses.push_back(p);
              }
              if (!algo_->hasObstacleOnTrajectory(longer)) {
                straight = longer;
                over_used = over;
              }
            }
            if (algo_->hasObstacleOnTrajectory(straight)) {
              why += dtxt + "the straight piece is blocked; ";
            } else {
              straight_from = w2.waypoints.size();
              nero_straight_wait_since_ = -1.0;
              for (const auto & p : straight.poses) {
                autoware::freespace_planning_algorithms::PlannerWaypoint wp;
                wp.pose.header = w2.header;
                wp.pose.pose = p;
                wp.is_back = back;
                w2.waypoints.push_back(wp);
              }
              RCLCPP_INFO(
                get_logger(), "[NERO_FREESPACE_STRAIGHT_IN] last %.2f m %s straight into the goal (planned %.2f m past it)",
                s0, back ? "reversing" : "forward", over_used);
              waypoints = w2;
              why.clear();
              break;
            }
          }
        }
      }
      if (!why.empty() && only_blocked && nero_straight_in_wait_s() > 0.0 && !nero_repark_now_) {
        const double now = get_clock()->now().seconds();
        if (nero_straight_wait_since_ < 0.0) {
          nero_straight_wait_since_ = now;
          nero_straight_wait_try_ = now;
        }
        if (now - nero_straight_wait_since_ < nero_straight_in_wait_s()) {
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "[NERO_FREESPACE_STRAIGHT_IN_WAIT_S] the straight approach is blocked: waiting (%.1f s)",
            now - nero_straight_wait_since_);
          reset();
          return;
        }
      }
      if (nero_repark_now_ && straight_from == 0) {
        RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_REPARK_DEG] no plan: %s", why.c_str());
        reset();
        return;
      }
      if (!why.empty()) {
        nero_straight_wait_since_ = -1.0;
        RCLCPP_INFO(
          get_logger(), "[NERO_FREESPACE_STRAIGHT_IN] upstream plan kept: %s", why.c_str());
      }
    }
    if (!nero_lead.empty() && !waypoints.waypoints.empty()) {
      // the straight move first: its last point is A*'s start (dropped), a reversing point when A* starts the other way
      waypoints.waypoints.erase(waypoints.waypoints.begin());
      waypoints.waypoints.insert(waypoints.waypoints.begin(), nero_lead.begin(), nero_lead.end());
      if (straight_from > 0) straight_from += nero_lead.size() - 1;
    }
    nero_lead_end_ = nero_lead.empty() ? -1 : static_cast<int>(nero_lead.size()) - 1;
    nero_lead_back_ = !nero_lead.empty() && nero_lead.front().is_back;
    trajectory_ =
      utils::create_trajectory(current_pose_, waypoints, node_param_.waypoints_velocity);
    if (nero_min_segment_on() && trajectory_.points.size() <= 1) {
      // NERO_FREESPACE_MIN_SEGMENT: A*'s plan is its start alone: the vehicle already stands at the goal (within
      // A*'s goal ranges); done (upstream holds with an empty partial trajectory and the next collision check throws)
      RCLCPP_INFO(get_logger(), "[NERO_FREESPACE_MIN_SEGMENT] already at the goal (A* plans no move): done");
      trajectory_ = utils::create_stop_trajectory(current_pose_, get_clock());
      partial_trajectory_ = trajectory_;
      reversing_indices_.clear();
      prev_target_index_ = 0;
      target_index_ = trajectory_.points.size() - 1;
      nero_lead_end_ = -1;
      is_completed_ = true;
      return;
    }
    reversing_indices_ = utils::get_reversing_indices(trajectory_);
    // NERO_FREESPACE_STRAIGHT_IN_STOP=1: the straight piece as its own partial trajectory, cut 0.3 m
    // into it (the vehicle stops 0.2-0.3 m short of a segment end, i.e. where the straight begins).
    const bool straight_own_segment =
      straight_from > 0 && std::find(
                             reversing_indices_.begin(), reversing_indices_.end(),
                             straight_from - 1) != reversing_indices_.end();
    if (const size_t cut = nero_straight_cut(trajectory_, straight_from);
        nero_straight_in_stop() && straight_from > 0 && !straight_own_segment &&
        cut + 5 < trajectory_.points.size() &&
        (reversing_indices_.empty() || cut > reversing_indices_.back())) {
      reversing_indices_.push_back(cut);
      RCLCPP_INFO(
        get_logger(), "[NERO_FREESPACE_STRAIGHT_IN_STOP] stop where the straight piece begins, then %.2f m straight",
        autoware_utils::calc_distance2d(trajectory_.points.at(cut), trajectory_.points.back()));
    }
    prev_target_index_ = 0;
    target_index_ = utils::get_next_target_index(
      trajectory_.points.size(), reversing_indices_, prev_target_index_);
  } else {
    RCLCPP_INFO(get_logger(), "Can't find goal: %s", error_msg.c_str());
    reset();
  }
}

// NERO_FREESPACE_ONE_MOVE: the published copy with straight run-on before the start and past the goal (see onTimer)
Trajectory FreespacePlannerNode::neroExtendForMpc(
  const Trajectory & in, const bool last_segment, const int run_on_dm) const
{
  Trajectory out = in;
  static const bool pre_on = [] {
    const char * v = std::getenv("NERO_FREESPACE_ONE_MOVE_PRE");  // research: the run-on before the start (default off)
    return v && std::atoi(v) == 1;
  }();
  const auto & p0 = in.points.front();
  const double v0 = p0.longitudinal_velocity_mps;
  const double y0 = tf2::getYaw(p0.pose.orientation);
  const double d0 = v0 < 0.0 ? -1.0 : 1.0;  // direction of travel along the heading
  std::vector<autoware_planning_msgs::msg::TrajectoryPoint> pre;
  for (int k = 15; k >= 1; --k) {
    auto q = p0;
    q.pose.position.x -= d0 * 0.1 * k * std::cos(y0);
    q.pose.position.y -= d0 * 0.1 * k * std::sin(y0);
    pre.push_back(q);
  }
  if (pre_on) out.points.insert(out.points.begin(), pre.begin(), pre.end());
  if (last_segment) {
    auto & pe = out.points.back();
    const double ve = pe.longitudinal_velocity_mps;
    const double de = ve < 0.0 ? -1.0 : 1.0;
    const double ye = tf2::getYaw(pe.pose.orientation);
    pe.longitudinal_velocity_mps = 0.0;
    const auto end = pe;
    for (int k = 1; k <= run_on_dm; ++k) {
      auto q = end;
      q.pose.position.x += de * 0.1 * k * std::cos(ye);
      q.pose.position.y += de * 0.1 * k * std::sin(ye);
      q.longitudinal_velocity_mps = 0.0;
      out.points.push_back(q);
    }
  }
  return out;
}

void FreespacePlannerNode::reset()
{
  no_way_on_ = false;
  turning_point_tries_ = 0;
  piece_room_.reset();
  nero_one_move_plan_ = false;
  nero_swing_plan_ = false;  // NERO_PARK_SWING
  nero_pass_plan_ = false;   // NERO_PARK_PASS
  nero_lead_end_ = -1;
  nero_creep_from_.reset();
  nero_creeping_ = false;
  nero_exit_short_.reset();
  nero_exit_swing_end_ = std::numeric_limits<size_t>::max();
  trajectory_ = Trajectory();
  partial_trajectory_ = Trajectory();
  is_completed_ = false;
  obs_found_time_ = {};
}

TransformStamped FreespacePlannerNode::getTransform(
  const std::string & from, const std::string & to)
{
  TransformStamped tf;
  try {
    tf =
      tf_buffer_->lookupTransform(from, to, rclcpp::Time(0), rclcpp::Duration::from_seconds(1.0));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(get_logger(), "%s", ex.what());
  }
  return tf;
}

void FreespacePlannerNode::initializePlanningAlgorithm()
{
  // Extend robot shape
  autoware::freespace_planning_algorithms::VehicleShape extended_vehicle_shape = vehicle_shape_;
  const double margin = node_param_.vehicle_shape_margin_m;
  extended_vehicle_shape.length += margin;
  extended_vehicle_shape.width += margin;
  extended_vehicle_shape.base2back += margin / 2;
  extended_vehicle_shape.setMinMaxDimension();

  const auto planner_common_param = getPlannerCommonParam();

  const auto algo_name = node_param_.planning_algorithm;

  // initialize specified algorithm
  if (algo_name == "astar") {
    algo_ = std::make_unique<AstarSearch>(planner_common_param, extended_vehicle_shape, *this);
  } else if (algo_name == "rrtstar") {
    algo_ = std::make_unique<RRTStar>(planner_common_param, extended_vehicle_shape, *this);
  } else {
    throw std::runtime_error("No such algorithm named " + algo_name + " exists.");
  }
  RCLCPP_INFO_STREAM(get_logger(), "initialize planning algorithm: " << algo_name);
}
}  // namespace autoware::freespace_planner

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::freespace_planner::FreespacePlannerNode)
