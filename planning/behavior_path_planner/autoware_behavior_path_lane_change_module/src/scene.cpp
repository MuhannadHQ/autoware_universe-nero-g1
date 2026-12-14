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

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"  // NERO_BPP_PROJ_FAST
#include <geometry_msgs/msg/pose_array.hpp>  // NERO_LC_GIVEUP
#include <cstdio>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <array>
#include <deque>

#include <chrono>
#include <cstdlib>
#include <map>  // NERO_LC_WAIT_FAST
#include <unordered_map>
#include <unordered_set>  // NERO_LC_COMMIT_ROUTE

#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"
#include "autoware/behavior_path_lane_change_module/utils/path.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/traffic_light_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <autoware/interpolation/linear_interpolation.hpp>
#include <autoware/motion_utils/trajectory/path_shift.hpp>
#include <autoware/motion_utils/trajectory/interpolation.hpp>  // NERO_LC_APPROVED_PRED_FIX: calcInterpolatedPose
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_frenet_planner/frenet_planner.hpp>
#include <autoware_frenet_planner/structures.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>  // NERO_LC_COMMIT_ROUTE
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/math/unit_conversion.hpp>
#include <autoware_utils/math/normalization.hpp>  // NERO_LC_ABORT_SMOOTH
#include <autoware_utils/geometry/geometry.hpp>  // NERO_LC_ABORT_SMOOTH
#include <autoware_utils/system/stop_watch.hpp>
#include <autoware_utils/system/time_keeper.hpp>
#include "autoware/behavior_path_lane_change_module/utils/nero_wait_fast.hpp"  // NERO_LC_WAIT_FAST (lcwaitcost)
#include "autoware/behavior_path_lane_change_module/utils/nero_tail_lazy.hpp"  // NERO_LC_TAIL_LAZY (lcjitter)
#include "autoware/behavior_path_lane_change_module/utils/nero_coll_fast.hpp"  // NERO_LC_COLL_FAST (lcwaitcost3)
#include "autoware/behavior_path_lane_change_module/utils/nero_kr.hpp"  // keepright-3: the rear view meter
#include "autoware/behavior_path_planner_common/marker_utils/colors.hpp"  // NERO_LC_TAIL_LAZY: the markers' candidate count
#include <cstring>  // NERO_LC_WAIT_FAST: memcmp
#include <type_traits>  // NERO_LC_WAIT_FAST
#include <range/v3/action/insert.hpp>
#include <range/v3/algorithm.hpp>
#include <range/v3/numeric/accumulate.hpp>
#include <range/v3/view.hpp>

#include <boost/geometry/algorithms/buffer.hpp>
#include <boost/geometry/algorithms/covered_by.hpp>  // NERO_LC_QUEUE
#include <boost/uuid/uuid_io.hpp>
#include <tf2/utils.h>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/LineString.h>

#include <lanelet2_core/geometry/Point.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_core/primitives/LineString.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <memory>
#include <typeinfo>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{
// NERO_LC_BUSY_CLEAR (lclate 2026-11-30): per lane change instance, where ego was against the commit zone without its busy extension
// at the last nero_commit_zone_holds call (the request in the idle instance, the recheck in the waiting one)
struct NeroBusyPart
{
  double to_end{0.0};
  double base_zone{0.0};
  std::chrono::steady_clock::time_point when{};
  int n_due{0};  // NERO_LC_BUSY_TOWARD: lane changes still due from ego's lane (the commit zone's route walk)
};
std::unordered_map<const void *, NeroBusyPart> & nero_busy_part()
{
  static std::unordered_map<const void *, NeroBusyPart> m;
  return m;
}
// NERO_LC_BUSY_OWN=<on>[,<lean s>] (lczone 2026-12-02, QUEUE LCZONEDROP-1201; sim S5 1201-111439 38.71-52.63 s, 112245, 230706): the held
// lean (NERO_LC_WAIT_STEADY / the inch) is written into prev_module_output_.path itself, so NERO_LC_BUSY_CLEAR's shift reader read the
// robot's OWN 0.87-0.95 m lean as "the previous module's path is shifted +0.87 m: an avoidance shift": (1) the lamp went off while the
// lean was held (turn 0 for 13.8 s, the lean 0.89 m), (2) every ACCEPT of the waiting change was held until 3 m inside the base zone,
// (3) when the busy extension ended (NERO_LC_BUSY_HOLD: 10 s free) at 136 m the commit zone's recheck cancelled the waiting change and
// nothing was asked again until 130 m: the held lean dropped in one cycle (bp 0.89 m step, a factor-less -2.8..-3.15 in 5 of 14 drops).
// With the switch: (1) BUSY_CLEAR / BUSY_TOWARD read the previous module's path as it came (the robot's own lean taken out, only while
// the lean is taken or for 2 s after it is given back; with no lean taken they read as before): a real
// static-avoidance shift still holds and turns the lamp off, the own lean does not (the lamp stays on while the lean is held); (2) the
// hold lcfinish-3 kept for the LAST change on purpose (BUSY_TOWARD's <min_due>: the second change released at 172-197 m crossed into the
// far-left lane where a standing field outline made obstacle_stop brake -3.4 to a stand, 1201-103834 / 104318) is kept as its own rule:
// a change BUSY_TOWARD does not release, holding its own lean (> 0.3 m within BUSY_CLEAR's look-ahead) in the busy extension's early part,
// waits for the base zone (the same approvals as before, now with the lamp on); (3) a waiting change that held its lean within <lean s>
// (default 0.5), or is still giving it back (the robot > 0.2 m toward the target lane while NERO_LC_WAIT_STEADY returns it), keeps the
// busy extension when the target lane has been free for NERO_LC_BUSY_HOLD's time: it is not withdrawn (the lamp
// and the lean already told the lane), it goes on its own checks once inside the base zone. Free lanes (never busy on the approach) are
// untouched (LCEARLY). 0 / unset = the base.
// 3rd field <follower dv m/s> (lczone 2026-12-02; sim S5 1202-104126 53.4 s / 112119 53.7 s: the held lean released at the base zone,
// the change was approved at once while 053506, the robot's own follower in the middle lane 30 m behind closing at 4 m/s, pulled out
// into the far-left lane to pass 1 s later -> the approved path's check aborted, 0.88 -> 1.14-1.18 m and back; READY approved from the
// lane centre at the same moment and was not aborted): at the release of that hold (within <follower s>, default 3, of the last cycle it
// held this change) and while the robot still holds its own lean (> 0.3 m), NERO_LC_YIELD_SEEN also judges the robot's own follower (a
// car in ego's lanes behind it, upstream left out of the target-lane check) when it closes by >= <follower dv>: no approval until it
// shows a yield (slows) or commits (pulls out: then it is a target-lane car and the change's own checks wait for it to pass), at most
// <follower s>. Only ever holds a change. 0 / absent = off. (Without the time bound, z4 1202-114503: any held lean, 4d6006 closing and
// speeding up behind for 9 s without pulling out held every ACCEPT from 61.4 s to the give-up 54 m before the stop: a stand beside the
// queue.)
// 5th field <yield release m> (lczone 2026-12-02, Ahmed: "test with indecisive drivers ... the robot should know when to commit"; sim
// scenarios/lczone/stress3.yaml stopgo 1202-141845 / 141857: the driver behind yielded hard to the lamp, NERO_LC_R79_YIELD latched him
// ("e3e706 holds for the robot", 21.14 s, gap 17.1 m) while (2) held the change for the base zone (lane end 144 m > 130 m); the change
// was approved at the base zone 23.0-23.2 s, he gave up waiting 0.8 s later and went, abort 25.2 s 0.3 m short of the line, he passed,
// crossed behind him 48 s. READY approved at 20.9 s, inside the extension, and was over before he went): with the lane end within
// <yield release m>, a target-lane car behind latched by NERO_LC_R79_YIELD as holding for the robot (measured: gap not shrinking, slowed,
// not speeding up per NERO_LC_REAR_ACCEL) releases (2): the change goes on its own checks while the yield is offered. Further out (2)
// holds as before (lcfinish-3's far-left outline case was released at 172-197 m). 0 / absent = off.
struct NeroBusyOwn
{
  bool on{false};
  double lean_s{0.5};
  double follower_dv{0.0};
  double follower_s{3.0};
  double yield_release_m{0.0};
};
const NeroBusyOwn & nero_busy_own()
{
  static const NeroBusyOwn p = [] {
    NeroBusyOwn r;
    if (const char * e = std::getenv("NERO_LC_BUSY_OWN")) {
      int on = 0;
      double s = 0.5, fdv = 0.0, fs = 3.0, yr = 0.0;
      const int n = std::sscanf(e, "%d,%lf,%lf,%lf,%lf", &on, &s, &fdv, &fs, &yr);
      r.on = n >= 1 && on > 0;
      if (n >= 2) r.lean_s = std::max(0.0, s);
      if (n >= 3) r.follower_dv = std::max(0.0, fdv);
      if (n >= 4) r.follower_s = std::max(0.0, fs);
      if (n >= 5) r.yield_release_m = std::max(0.0, yr);
      if (r.on) {
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_BUSY_OWN] on: the busy-clear reader leaves the robot's own lean out; the last change holding its lean waits for the "
          "base zone with the lamp on; a waiting change that held its lean within %.1f s is not withdrawn when the busy extension ends; "
          "own follower closing >= %.1f m/s judged by NERO_LC_YIELD_SEEN for %.1f s after the own-lean hold (0 = off); a measured "
          "yielder releases the own-lean hold within %.0f m of the lane end (0 = off)",
          r.lean_s, r.follower_dv, r.follower_s, r.yield_release_m);
      }
    }
    return r;
  }();
  return p;
}
// NERO_LC_BUSY_OWN, per lane change instance, written by update_transient_data in this cycle (erased there first): the previous module's
// path poses as they came (before the module's own lean was written into them) and the largest own lean within BUSY_CLEAR's look-ahead
struct NeroRawPrev
{
  std::vector<geometry_msgs::msg::Pose> poses;
  double own_max{0.0};
};
std::unordered_map<const void *, NeroRawPrev> & nero_raw_prev()
{
  static std::unordered_map<const void *, NeroRawPrev> m;
  return m;
}
// NERO_LC_BUSY_OWN 3rd / 4th field: per lane change instance, the last cycle its own-lean hold held it
std::unordered_map<const void *, std::chrono::steady_clock::time_point> & nero_own_hold_last()
{
  static std::unordered_map<const void *, std::chrono::steady_clock::time_point> m;
  return m;
}
// NERO_LC_BUSY_OWN 5th field: per lane change instance, the last cycle a measured yielder released its own-lean hold. NERO_LC_BUSY_SEARCH's
// search skip (3 of 4 cycles UNSAFE while the own lean is held) stops for it too, or the safe count (NERO_LC_MIN_SAFE_CYCLES) cannot
// run before the base zone (sim stress3 stopgo 1202-150653: released 21.0 s, approved 23.0 s, he went 23.9 s -> abort)
std::unordered_map<const void *, std::chrono::steady_clock::time_point> & nero_own_release_last()
{
  static std::unordered_map<const void *, std::chrono::steady_clock::time_point> m;
  return m;
}
bool nero_own_released_now(const void * self)
{
  const auto it = nero_own_release_last().find(self);
  return it != nero_own_release_last().end() && std::chrono::steady_clock::now() - it->second < std::chrono::milliseconds(600);
}
// NERO_LC_BUSY_SEARCH=<rotate>,<share> (lclate-2 2026-11-30, QUEUE LCLATE-1129: the planner cost of the busy extension's early change).
// Only in the busy extension's early part (ego farther from the lane end than the commit zone without the extension: the change was asked
// early because the target lane is busy, and the robot has room). Measured (S5 long no831e, research timers): there every cycle ran the
// same 20-candidate path-shifter search as near the lane end, at twice the cost per candidate, for ~5x as many cycles.
//   <rotate> = 1: after a search that found no safe candidate, each cycle searches ONE prepare duration in turn (the others keep their
//     UNSAFE verdict for that cycle); a safe find there -> the full search every cycle again (the approval still needs its
//     NERO_LC_MIN_SAFE_CYCLES of safe cycles). It can only hold "unsafe" longer (by at most the number of prepare durations - 1 cycles),
//     never hold "safe": every safe verdict comes from a search on this cycle's objects.
//   <share> = 1: the lazy candidates of one prepare segment take one target-lane reference end (s_start + the segment's longest
//     lane-changing length + forward_path_length) instead of one each, so they share one centerline and one tail canon (near the lane end
//     the lane end already clamps them alike). Each candidate's points up to its cut are the same (the same map points, Akima reads 3 knots
//     around); its target-lane tail ~300 m out runs on by at most the lane-changing length difference: the footprint-vs-target-bound test
//     sees those extra knots too (only ever stricter).
//   <every> = N >= 2 (with <rotate>): while rotating (the last search found no safe candidate), the search runs only every N-th cycle;
//     the cycles between keep the last search's result as it was (UNSAFE, its forced candidate, its debug data). Every prepare duration
//     is then tried within N x (number of durations) cycles; a safe find still switches back to the full search every cycle.
//   <hold> = 1: while a hold that restarts the safe-cycle count applies (NERO_LC_BUSY_CLEAR's shift ahead; or, after a search that found
//     a safe path, any of NERO_LC_YIELD_SEEN / NERO_LC_SIGHT / NERO_LC_MULTI_ROLL / the abort settle that set the count to 0: see
//     updateLaneChangeStatus), the search runs only every 4th cycle; the cycles between keep the last result and report it as UNSAFE to the
//     approval (count 0, never a held SAFE), while the holds' own state (NERO_LC_YIELD_SEEN's history, NERO_LC_SIGHT) is updated as after
//     the last search. An approval can come at most 3 cycles later after such a hold releases; nothing else changes.
// 0 / unset = the base.
struct NeroBusySearch
{
  bool rotate{false};
  bool share{false};
  int every{1};
  bool hold{false};
};
const NeroBusySearch & nero_busy_search()
{
  static const NeroBusySearch p = [] {
    NeroBusySearch r;
    int a = 0, b = 0, c = 1, d = 0;
    if (const char * e = std::getenv("NERO_LC_BUSY_SEARCH")) std::sscanf(e, "%d,%d,%d,%d", &a, &b, &c, &d);
    r.rotate = a > 0;
    r.share = b > 0;
    r.every = r.rotate ? std::clamp(c, 1, 5) : 1;
    r.hold = d > 0;
    if (r.rotate || r.share || r.hold) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_BUSY_SEARCH] rotate %d share %d every %d hold %d: in the busy extension's early part only", r.rotate ? 1 : 0,
        r.share ? 1 : 0, r.every, r.hold ? 1 : 0);
    }
    return r;
  }();
  return p;
}
struct NeroBusyRot
{
  bool last_safe{true};  // the last search of this instance found a safe candidate (a new approach starts with a full search)
  std::chrono::steady_clock::time_point when{};
  size_t next{0};
  uint64_t rot{0}, full{0}, held{0};
  bool last_valid{false};  // <every>: the last search's "valid path" result, kept on the cycles between searches
  int since{0};            // <every>: cycles since the last search
  int hold_skip{0};        // <hold>: cycles skipped since the last search under a hold
  uint64_t hold_skipped{0};
  bool held_reset{false};  // <hold>: the last searched cycle found a safe path and a hold restarted the safe count (c.n == 0)
  bool skipped_now{false};  // <hold>: this cycle's search was skipped (read by updateLaneChangeStatus)
};
std::unordered_map<const void *, NeroBusyRot> & nero_busy_rot()
{
  static std::unordered_map<const void *, NeroBusyRot> m;
  return m;
}
// NERO_LC_BUSY_CLEAR first field <m>: the lookahead for an avoidance shift ahead (0 = off)
double nero_busy_clear_m()
{
  static const double m = [] {
    double a = 0.0, b = 0.0;
    if (const char * e = std::getenv("NERO_LC_BUSY_CLEAR")) std::sscanf(e, "%lf,%lf", &a, &b);
    return std::max(0.0, a);
  }();
  return m;
}
// NERO_LC_BUSY_CLEAR=<m>,<s>: the busy extension's early part (ego farther from the lane end than the zone without it). <s> > 0: there a
// closing car behind is judged inside <s> s of its speed (NERO_LC_YIELD_SEEN's window, NERO_LC_WAIT_STEADY's lean start) instead of 3 s:
// the request is released early BECAUSE a car came into the target lane, so that car must pass or show a yield first (lclate stress
// "speed-up" 1130-062740: approved with f3fast 30 m behind at 6.0 m/s, it sped up to 11 m/s -> abort, peak 0.94 m). 0 / absent = off.
// NERO_LC_BUSY_SEARCH: ego in the busy extension's early part (refreshed by the request / recheck calls within 0.5 s)
bool nero_busy_early(const void * self)
{
  const auto it = nero_busy_part().find(self);
  return it != nero_busy_part().end() &&
         std::chrono::steady_clock::now() - it->second.when <= std::chrono::milliseconds(500) &&
         it->second.to_end > it->second.base_zone;
}
double nero_busy_window_s(const void * self)
{
  static const double win = [] {
    double m = 0.0, s = 0.0;
    if (const char * e = std::getenv("NERO_LC_BUSY_CLEAR")) std::sscanf(e, "%lf,%lf", &m, &s);
    return std::max(0.0, s);
  }();
  if (win <= 0.0) return 0.0;
  const auto it = nero_busy_part().find(self);
  if (it == nero_busy_part().end() || std::chrono::steady_clock::now() - it->second.when > std::chrono::milliseconds(500)) {
    return 0.0;
  }
  // latched for the rest of an approach that was in the early part (stricter, never looser, inside the base zone): at the boundary the
  // window would drop to 3 s and a closing car between the two windows would let the lean start, then take it back (lclate stress
  // speed-up 1130-065702: lean 0.41 m at 133 m, given back 2 s later). A new approach (to_end grows by > 30 m) starts unlatched.
  static std::unordered_map<const void *, double> latched;  // instance -> to_end when last seen latched
  const double te = it->second.to_end;
  const bool early = te > it->second.base_zone + 3.0;
  auto lt = latched.find(self);
  if (lt != latched.end() && te > lt->second + 30.0) {
    latched.erase(lt);
    lt = latched.end();
  }
  if (early || lt != latched.end()) {
    latched[self] = te;
    return win;
  }
  return 0.0;
}
// NERO_LC_DEBUG=1: once-per-second diagnostics of the candidate search (why no lane change path)
bool nero_lc_debug_tick(const char * key)
{
  static const bool on = std::getenv("NERO_LC_DEBUG") != nullptr;
  if (!on) return false;
  static std::unordered_map<std::string, std::chrono::steady_clock::time_point> last;
  const auto now = std::chrono::steady_clock::now();
  auto & l = last[key];
  if (now - l < std::chrono::milliseconds(1000)) return false;
  l = now;
  return true;
}

// NERO_LC_DEBUG=1: the same with its own period (streamjoin: per-candidate lines from a stand)
bool nero_lc_debug_every(const std::string & key, const int period_ms)
{
  static const bool on = std::getenv("NERO_LC_DEBUG") != nullptr;
  if (!on) return false;
  static std::unordered_map<std::string, std::chrono::steady_clock::time_point> last;
  const auto now = std::chrono::steady_clock::now();
  auto & l = last[key];
  if (now - l < std::chrono::milliseconds(period_ms)) return false;
  l = now;
  return true;
}

namespace
{
// NERO_LC_GAP_AHEAD_PACE=<v_min m/s>,<t_max s>,<ease m/s2> (mainlane-9 2026-11-12, LCSTAND; Ahmed 11-11 ~20:2x "plan it before the car is beside so
// you are ready to execute when the car is beside you"). An approved change behind a passer X (a car the candidate check left out of the RSS
// because it passes ahead of the gap) is re-checked every cycle with the robot's earliest leave; a robot that launches faster than that model
// (kstand2 r_h7 1112-042739: approved from the stand with X's rear 7.6 m ahead at the leave vs 4.0 needed, 1.7 s later 5.3 / short) put X
// back into the strict RSS -> hold -> a 14 s stand while X1 and the rest went by. With the switch, while the footprint is still in its lane
// and the planned passer X is steady (the GAP_AHEAD tests: four-wheeler, measured speed, not braking, off the line), the robot is PACED:
// its speed up to the lane-leave point is capped so it reaches that point no earlier than X's rear has its margin (s_leave / T), eased at
// <ease>; X stays out of the RSS only while that is feasible (cap >= v_min, T <= t_max, the robot can slow to the cap before the leave).
// Every other car stays in the check (R79 for the car behind X at the robot's own predicted leave). Unset = the car.
struct NeroPace
{
  double t{-1e9};        // clock time of the last paced verdict
  double v_cap{-1.0};    // m/s (the uniform cap that reaches the leave at T)
  double s_leave{0.0};   // arc length from ego to the lane-leave point on the approved path
  double s_lc{0.0};      // v2: arc length from ego to the lane-changing start (0 = already sideways)
  double v1{-1.0}, v2{-1.0};  // v2: slow on the straight part (v1), cross the sideways part at v2
  std::string who;
};
std::unordered_map<const void *, NeroPace> & nero_pace_map()
{
  static std::unordered_map<const void *, NeroPace> m;
  return m;
}
std::unordered_map<const void *, std::unordered_map<std::string, double>> & nero_planned_passers()
{
  static std::unordered_map<const void *, std::unordered_map<std::string, double>> m;  // instance -> passer id -> last time planned
  return m;
}
const std::array<double, 4> & nero_pace_params()
{
  static const std::array<double, 4> p = [] {
    std::array<double, 4> q{-1.0, 8.0, 0.8, -1.0};  // 4th field (v2) <v_lat m/s>: the sideways part at >= this (-1 = one uniform cap)
    if (const char * e = std::getenv("NERO_LC_GAP_AHEAD_PACE")) std::sscanf(e, "%lf,%lf,%lf,%lf", &q[0], &q[1], &q[2], &q[3]);
    if (std::getenv("NERO_LC_GAP_AHEAD") == nullptr) q[0] = -1.0;
    return q;
  }();
  return p;
}
}  // namespace

// NERO_LC_DEBUG (log only, lca job 2026-10-28): what became of every candidate of one search (path shifter or frenet),
// printed once per 0.5 s per module and direction: the 10-27 #6 phase-A question (why no change into a gap) had no
// record on the car. Counts: prepare samples used / failed, lane-changing samples, candidates rejected while built,
// unsafe, safety check thrown; the first message / unsafe object of each kind.
struct NeroSearchCount
{
  int prep{0};
  int prep_fail{0};
  int lc{0};
  int no_lc{0};
  int skip{0};
  int rej{0};
  int unsafe{0};
  int thrown{0};
  std::string rej_msg{"-"};
  std::string unsafe_msg{"-"};
  std::string thrown_msg{"-"};
};

std::string nero_first_unsafe(
  const autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebugMap & objs)
{
  for (const auto & [uuid, d] : objs) {
    if (d.is_safe) continue;
    char b[200];
    std::snprintf(
      b, sizeof(b), "%s %s front %d rss %.1f min_lon %.1f gap %.1f",
      boost::uuids::to_string(uuid).substr(0, 6).c_str(), d.unsafe_reason.c_str(), d.is_front ? 1 : 0,
      d.rss_longitudinal, d.inter_vehicle_distance,
      autoware_utils::calc_distance2d(d.expected_ego_pose, d.expected_obj_pose));
    return b;
  }
  return "?";
}

// NERO_LC_APPROVED_PRED_FIX=1 (mainlane-8 2026-11-12): the re-check of an APPROVED FRENET path predicts the robot with the candidate's
// frozen clock (utils::lane_change::convert_to_predicted_path for a TrajectoryGroup, upstream main the same: the prepare samples again from
// the robot for the whole prepare time, clamped at the prepare end, then the ORIGINAL lane-changing poses with their planned times; the
// launch cap NERO_LC_PRED_LAUNCH_ACC then re-places the poses from that first pose). Once the robot is in its lateral phase the prediction
// starts behind it and runs late: every check of the approved path (the RSS, R79's and NERO_LC_GAP_AHEAD's leave) saw the robot 1-3 m /
// ~1.3 s behind where it is; an approved change turned 'unsafe' for the car behind with nothing changed and the NERO hold stopped the
// robot with its corner 0.88 m over the line (sim kstand2 1112-023718: leave estimated 3.6 / 2.5 / 2.3 / 2.0 s at 37.5 / 38.5 / 39.5 /
// 40.4 s, the corner crossed at 41.1). With the switch, for that re-check only: the prediction is generated along the approved path from
// the robot (t 0, its speed) at the plan's speeds capped by v0 + a t (NERO_LC_PRED_LAUNCH_ACC, default 0.33) to 2 s past the lane-
// changing end; is_colliding's stopped-object window uses the prepare time left; GAP_AHEAD keeps the cars in the check when the leave is
// not found; R79 keeps its +dv x 1 s of closing for a release below 0.5 m/s (the stop goes ~0.8 s before the robot moves). Candidates
// and shift paths unchanged; unset = the car.
bool nero_approved_pred_fix()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_LC_APPROVED_PRED_FIX");
    return e != nullptr && std::atoi(e) > 0;
  }();
  return on;
}
// NERO_LC_STAND_PASSER=<v_max m/s> (lcstream 2026-11-27, QUEUE LCWAIT-1126; 26 Nov 16:09:00.67 U-turn exit 2097203 -> 2097204, takeover
// 16:09:03.4). From a near stand at the lane-change wait point a change was approved with a target-lane car closing from behind at 6.2 m/s
// (sim ls_wait 1127-005644: c6fd 34 m back); the approved path's check (NERO_LC_APPROVED_PRED_FIX's prediction rebuilt from the robot)
// called it unsafe in the next cycle -> NERO hold (stop on the merge path), then NERO_LC_GAP_AHEAD_PACE crept the robot toward the line
// while the car passed 1.3-1.9 m from its body (field: creep 0.4 m/s, stop 0.9 m ahead, cancel 16:09:03.17). First wrong stage: the
// CANDIDATE was judged on the frozen-clock frenet prediction (lane-leave 9 s out from a crawl, the car 'passes first'), the approved path
// on the rebuilt one (leave ~5 s): two predictions of one manoeuvre, one approves, the other holds. With the switch, while the robot is
// slower than <v_max>: (1) a FRENET candidate is judged on the same rebuilt prediction as the approved path (the RSS, R79 and the
// GAP_AHEAD leave), so a change the approved check would hold at once is not approved; (2) NERO_LC_GAP_AHEAD does not take a car as the
// passer the gap opens behind while its front is still behind the robot's rear (it stays in the R79 / RSS checks): from a stand the
// change is approved once that car is beside or ahead, so the robot never creeps toward the line while a closing car comes up beside it.
// Nothing is loosened: both parts only refuse. Needs NERO_LC_APPROVED_PRED_FIX for (1). Unset / <= 0 = the car.
double nero_stand_passer_v()
{
  static const double v = [] {
    const char * e = std::getenv("NERO_LC_STAND_PASSER");
    return e != nullptr ? std::atof(e) : -1.0;
  }();
  return v;
}
double nero_pred_launch_acc()
{
  static const double a = [] {
    const char * e = std::getenv("NERO_LC_PRED_LAUNCH_ACC");
    return e != nullptr ? std::max(0.05, std::atof(e)) : 0.33;
  }();
  return a;
}
// thread-local: the prepare time still ahead in the rebuilt prediction while isApprovedPathSafe checks it (is_colliding's
// stopped-object window: the ORIGINAL prepare duration counted from now is wrong once the robot is sideways); < 0 = none
thread_local double nero_prep_override = -1.0;
// v2 (Fable review research/preroll/REVIEW.md 1b / 1c): the prediction is generated ALONG THE APPROVED PATH from the robot's arc, timed in
// closed form (v = min(plan speed, v0 + a t), integrated at 0.05 s), emitted every `resolution` s, until 2 s past the lane-changing end
// (and at least as long as the stock prediction): v1 re-timed the already-capped frozen poses and at a near-stand ended before the
// lane-leave pose -> no leave -> 'no conflict' -> SAFE with a car 31 m behind at 8 m/s (1112-031110: five hold releases).
// Returns the prepare time left (0 once past the lane-changing start), -1 if nothing was rebuilt.
double nero_rebuild_approved_prediction(
  std::vector<autoware::behavior_path_planner::utils::path_safety_checker::PoseWithVelocityStamped> & pp,
  const autoware::behavior_path_planner::LaneChangePath & lcp, const geometry_msgs::msg::Pose & ego, const double v0_in,
  const double resolution)
{
  const auto & pts = lcp.path.points;
  if (pts.size() < 2 || resolution <= 0.0) return -1.0;
  // copy-free projections (nero_mu, NERO_BPP_PROJ_FAST) and a cumulative-arc table for the plan speed: no path copy per sample
  std::vector<double> cum(pts.size(), 0.0);
  for (size_t i = 1; i < pts.size(); ++i) cum[i] = cum[i - 1] + autoware_utils::calc_distance2d(pts[i - 1], pts[i]);
  const double s_ego = nero_mu::calcSignedArcLength(pts, size_t{0}, ego.position);
  const double s_end = cum.back();
  const double s_lcs = nero_mu::calcSignedArcLength(pts, size_t{0}, lcp.info.lane_changing_start.position);
  const double s_lce = nero_mu::calcSignedArcLength(pts, size_t{0}, lcp.info.lane_changing_end.position);
  const double t_min = pp.empty() ? 0.0 : static_cast<double>(pp.back().time);
  const double a = nero_pred_launch_acc();
  const auto v_plan = [&](const double s_q) {  // the speed of the segment's end point (as the stock path's segment speed)
    const size_t k = static_cast<size_t>(std::distance(cum.begin(), std::upper_bound(cum.begin(), cum.end(), s_q)));
    return std::max(0.0, static_cast<double>(pts.at(std::min(k, pts.size() - 1)).point.longitudinal_velocity_mps));
  };
  if (pp.empty()) return -1.0;
  auto proto = pp.front();
  std::vector<autoware::behavior_path_planner::utils::path_safety_checker::PoseWithVelocityStamped> out;
  proto.time = 0.0;
  proto.pose = ego;
  proto.velocity = static_cast<float>(std::max(0.0, v0_in));
  out.push_back(proto);
  double s = std::max(0.0, s_ego), v = std::max(0.0, v0_in), t = 0.0, next = resolution, t_prep = s >= s_lcs ? 0.0 : -1.0, t_lce = -1.0;
  constexpr double dt = 0.05;
  double vp = v_plan(s), s_vp = s;
  while (s < s_end - 0.01 && t < 20.0) {
    if (s - s_vp > 0.5) { vp = v_plan(s); s_vp = s; }
    v = std::min(vp > 0.05 ? vp : 0.0, v + a * dt);
    if (v <= 1e-3 && vp <= 0.05) break;  // the plan stops here: so does the prediction
    s += v * dt;
    t += dt;
    if (t_prep < 0.0 && s >= s_lcs) t_prep = t;
    if (t_lce < 0.0 && s >= s_lce) t_lce = t;
    if (t + 1e-6 >= next) {
      auto q = proto;
      q.time = t;
      q.pose = autoware::motion_utils::calcInterpolatedPose(pts, s);
      q.velocity = static_cast<float>(v);
      out.push_back(q);
      next += resolution;
    }
    if (t_lce >= 0.0 && t >= t_lce + 2.0 && t >= t_min) break;
  }
  pp = std::move(out);
  return std::max(0.0, t_prep < 0.0 ? t : t_prep);
}


// streamjoin (2026-10-27): per module instance, "this change starts from the robot standing at its waiting stop with two
// or more changes due" (set while waiting, kept from the approval on until the instance ends). Kept outside the class so
// its layout (inherited by avoidance_by_lane_change) is unchanged.
std::unordered_map<const void *, bool> & nero_stand_start_map()
{
  static std::unordered_map<const void *, bool> m;
  return m;
}

// streamjoin (NERO_LC_SIGNALLED_PREPARE): when a change finished, per direction; per module instance whether it continues
// such a change
struct NeroFinish
{
  std::chrono::steady_clock::time_point t{};
  const void * by{nullptr};
};
std::unordered_map<int, NeroFinish> & nero_finish_times()
{
  static std::unordered_map<int, NeroFinish> m;
  return m;
}
bool nero_signalled_prepare()
{
  static const bool v = [] {
    const char * e = std::getenv("NERO_LC_SIGNALLED_PREPARE");
    return e != nullptr && std::atoi(e) > 0;
  }();
  return v;
}

// NERO_LC_CONT_SHORT_PREPARE=<s> (streamjoin2): the continuing change's prepare duration; < 0 = unset
double nero_cont_short_prepare()
{
  static const double v = [] {
    const char * e = std::getenv("NERO_LC_CONT_SHORT_PREPARE");
    return e != nullptr ? std::atof(e) : -1.0;
  }();
  return v;
}

// consecutive safe cycles per module instance (NERO_LC_MIN_SAFE_CYCLES; namespace scope so the stop placement can read it)
struct SafeCount
{
  int n{0};
  std::chrono::steady_clock::time_point last{};
};
std::unordered_map<const void *, SafeCount> & nero_safe_counts()
{
  static std::unordered_map<const void *, SafeCount> m;
  return m;
}
// NERO_LC_GIVEUP_COUNTING: per module instance, the last cycle where a found safe path was held only by NERO_LC_ROLL's passing hold
// (a real target-lane car clearing ego's nose; the gap behind it is the safe path)
std::unordered_map<const void *, std::chrono::steady_clock::time_point> & nero_passing_only_last()
{
  static std::unordered_map<const void *, std::chrono::steady_clock::time_point> m;
  return m;
}

struct NeroUnsafeSeen
{
  bool seen{false};
  std::chrono::steady_clock::time_point last{};
};
std::unordered_map<const void *, NeroUnsafeSeen> & nero_unsafe_seen_map()
{
  static std::unordered_map<const void *, NeroUnsafeSeen> m;
  return m;
}

// NERO_LC_SIGHT=<v_min km/h>,<add km/h>,<t_B s>,<b m/s2>,<t_G s>,<cap m>[,<lean 0|1>[,<stand release s>]] (izlanechange 2026-11-23, Ahmed 23 Nov:
// "it should lean until it exposes the blind spot ... try to expose a lane before lane changes"). A lane change is not approved
// while the part of the target lane behind ego that ego's lidars can see is shorter than what a hidden car at v_h would need:
// L_req = dv * t_B + dv^2 / (2 b) + v_e * t_G, dv = v_h - v_e, v_h = max(v_min, the target lane's speed limit + add)
// (UN R157 5.2.6.7 / R79 5.6.4.7: an unseen vehicle assumed at the edge of the sensed area; capped at <cap> m = what the lidars
// can see at all). The view is traced from the top lidar (0.43, 0) and the side lidar on the change side (0.65, +-0.13) to the
// target lane's centre and near edge every metre back to 60 m; an object (>= 0.9 m tall) outside the target lane whose box
// crosses the ray hides that place (22 Nov 14:24:59: car 6b7f first listed 9 m behind at 10.3 m/s as the robot crossed the
// line; the robot's own follower 8 m behind shaded the target lane from ~12 m back). A seen car in the target lane ends the
// trace as "covered" (the safety check judges it, a hidden car behind it must pass it first). While the view is short the
// waiting change leans (NERO_LC_INCH hug: body 0.25 m inside the line, ramped over the next metres, never over the line)
// and is held; a robot that cannot expose the lane keeps waiting in its lane. <stand release s> (default 0 = never): once the
// robot has stood (< 0.3 m/s) that long with the change held by sight alone, the hold is released and the module's own safety
// check decides (a car straddling the line right behind the robot - the escort of 22 Nov - hides the lane for good; sim fol2:
// a 30 s stand at the lane end). Unset = the car.
struct NeroSight
{
  double v_min{-1.0};
  double add{10.0};
  double t_b{1.4};
  double b{3.0};
  double t_g{1.0};
  double cap{50.0};
  int lean{1};
  double stand_release{0.0};
};
const NeroSight & nero_sight_param()
{
  static const NeroSight p = [] {
    NeroSight r;
    if (const char * e = std::getenv("NERO_LC_SIGHT")) {
      std::sscanf(
        e, "%lf,%lf,%lf,%lf,%lf,%lf,%d,%lf", &r.v_min, &r.add, &r.t_b, &r.b, &r.t_g, &r.cap, &r.lean, &r.stand_release);
    }
    return r;
  }();
  return p;
}
struct NeroSightState
{
  bool lacking{false};
  double view{0.0};
  double need{0.0};
  std::string blocker;
  std::chrono::steady_clock::time_point last{};
  std::optional<std::chrono::steady_clock::time_point> stand_since{};
  double v_h{0.0};
  std::optional<std::chrono::steady_clock::time_point> ok_since{};  // view long enough since
  std::chrono::steady_clock::time_point lack_last{};                // last cycle with the view short
  bool blocker_own{false};  // NERO_LC_SIGHT_PEEK: the blocker is ego's own follower (centre in ego's current lanes, behind ego)
  double own_behind{-1.0};  // NERO_LC_SIGHT_PEEK_ROOM: metres from base_link back to the nearest own follower's centre (< 0: none)
  std::string own_id;
};
// NERO_LC_SIGHT_PEEK=<inside m> (mainlc-27 S5B, 2026-12-09): NERO_LC_WAIT_STEADY=2 takes no lean while the view behind is short (sim c07
// hid3 1130-001309: a lean taken at the hug level with a hidden car 31 m back, which passed 0.55 m from the leaning robot), so a robot
// whose own follower hides the target lane never opens the view: the real-traffic home trip's change 1 before Hussain U-turn 2123447
// stood 28-29 s at the terminal with the middle lane empty (`view behind 29.7 m < need 50.0 m, hidden by` the chase car 6.8 m back in
// line), and once standing there is no room left to lean (twin s5d c_stand + WAIT_STEADY=0, mlc77 1209-114729: `hug to 0.93 m (ego at
// 0.00 m)` for 110 s at the waiting stop). With the switch, while the view is short and the object that ends it is ego's OWN follower
// (centre inside ego's current lanes, behind ego), the held lean may be taken as a PEEK: to the level that keeps the body <inside> m
// inside the line (never more than the hug level), under the held lean's own guards (nothing beside / in the blind spot, no car
// closing behind without a yield, which also gives it back smoothly). By the lidar geometry (top lidar at the robot's centre line, the
// follower 1.74 m wide in line 6.8 m back) a lean of ~0.6 m opens the middle lane 50-60 m back. The approval still needs the full
// sight need (no assumed speed is relaxed: the Fable review of NERO_LC_SIGHT_QUEUE, mainlc-26). Once the view is long enough the lean
// goes to the hug level as before. Unset = the car.
// NERO_LC_LEAN_ANCHOR=1 (lcperfect-8 2026-12-13, RC-REARVIEW): NERO_LC_WAIT_STEADY=2's held lean (and NERO_LC_SIGHT_PEEK's peek) is
// drawn every cycle as a smoothstep from ego's own lateral place over max(8 m, 1.5 x the distance / tan(NERO_LC_WAIT_STEADY_DEG)) AHEAD
// OF EGO: re-anchored at the robot each cycle, the ramp's flat start sits under the robot for ever, so the path ahead barely leaves the
// robot's line and the lean creeps toward its level far flatter than the 3 deg it is meant to take. Sim (lcperfect, the car's line):
// trip_home_grid 1213-170417 peek taken at 3.1 m/s, `peek held at 0.80 m (ego at 0.00-0.01 m)` for 3.7 s until the stand; at 5.6 m/s
// 0.47 of 0.80 m after 5 s (28 m); g17 1213-194516 lean 0.99 m taken at 2 m/s, ego 0.04-0.07 m 2 s later. A peek that never happens
// keeps the view behind the robot's own follower short (24.8 m < 50 m) and the change held until the give-up. With the switch the
// outward lean is ONE ramp anchored where it was taken (from ego's place then to the level, over that length at that steepness), so
// the robot follows a real 3 deg S onto the lean level; a new level (peek -> hug) starts a new anchored ramp from where ego is; when
// the robot lags the ramp by more than 0.3 m (a stand) the anchor moves up to the robot (no step in the path). The give-back (the
// lean released) is the old gentle re-anchored return, unchanged. Unset = the car.
bool nero_lean_anchor()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_LC_LEAN_ANCHOR");
    const bool b = e != nullptr && std::atoi(e) > 0;
    if (b) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_LEAN_ANCHOR] on: the held lean / peek is one ramp anchored where it was taken (not re-drawn from the robot each "
        "cycle)");
    }
    return b;
  }();
  return on;
}
// NERO_LC_SIGHT_PEEK_ROOM=<room m>[,<deg>] (lcperfect-8 2026-12-13, RC-REARVIEW; needs NERO_LC_LEAN_ANCHOR + NERO_LC_SIGHT_PEEK): the
// peek past ego's own follower needs metres to happen (the robot only moves sideways while it rolls), but a robot whose lean was
// blocked by passing cars (closing / beside) rolls on to its waiting stop and stands there with no room left: the peek ordered at the
// stand never happens (g17 1213-194516: lean given back at 137.6 s for a passing platoon, stand 143.2 s centred, `peek lean taken to
// 0.84 m` at 148.8 s, ego at 0.02 m until the give-up; the target lane was empty within 60 m from ~149 s to ~157 s, and a 0.84 m peek
// puts the side lidar outside the follower's edge). With the switch, while the view behind is short and ended by ego's own follower
// (within the last 10 s) and the lean is neither taken nor there, the waiting stop is kept <room> m earlier (only when the robot can
// still stop there at 0.8 m/s2); once the lean is taken the stop goes back and the robot creeps the room with the lean, a slow robot
// (< 1.5 m/s) taking it at up to <deg> (default 8) deg instead of NERO_LC_WAIT_STEADY_DEG so the lean fits the room. Once released (or
// with no room left to keep) it is not kept again by the same change. The approval still needs the full sight need. Unset = the car.
struct NeroPeekRoomParam
{
  double room{-1.0};
  double deg{8.0};
};
const NeroPeekRoomParam & nero_peek_room_param()
{
  static const NeroPeekRoomParam p = [] {
    NeroPeekRoomParam r;
    if (const char * e = std::getenv("NERO_LC_SIGHT_PEEK_ROOM")) {
      std::sscanf(e, "%lf,%lf", &r.room, &r.deg);
      r.deg = std::clamp(r.deg, 1.0, 15.0);
      if (r.room > 0.0) {
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_SIGHT_PEEK_ROOM] on: while the own follower hides the target lane and the lean cannot be taken, the waiting stop "
          "is kept %.1f m earlier; a slow lean takes up to %.1f deg",
          r.room, r.deg);
      }
    }
    return r;
  }();
  return p;
}
struct NeroPeekRoom
{
  bool want{false};     // the room is kept now
  bool entered{false};  // released (or none left to keep): not kept again by this change
  std::chrono::steady_clock::time_point last{};
  std::chrono::steady_clock::time_point short_last{};  // the view was short with ego's own follower ending it
};
std::unordered_map<const void *, NeroPeekRoom> & nero_peek_room_map()
{
  static std::unordered_map<const void *, NeroPeekRoom> m;
  return m;
}
bool nero_sight_peek_behind()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_LC_SIGHT_PEEK_BEHIND");
    const bool b = e != nullptr && std::atoi(e) > 0;
    if (b) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_SIGHT_PEEK_BEHIND] on: a follower in line behind ego on the route lanelets before its current lanes is its own "
        "follower for NERO_LC_SIGHT_PEEK");
    }
    return b;
  }();
  return on;
}
double nero_held_lean_deg()
{
  static const double d = [] {
    const char * e = std::getenv("NERO_LC_WAIT_STEADY_DEG");
    const double x = (e != nullptr && *e != '\0') ? std::atof(e) : 3.0;
    return std::clamp(x, 0.5, 10.0);
  }();
  return d;
}

double nero_sight_peek_inside()
{
  static const double v = [] {
    const char * e = std::getenv("NERO_LC_SIGHT_PEEK");
    const double x = (e != nullptr && *e != '\0') ? std::atof(e) : -1.0;
    if (x > 0.0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_SIGHT_PEEK] on: behind its own follower the held lean may peek with the body %.2f m inside the line (full sight "
        "need for approval)", x);
    }
    return x;
  }();
  return v;
}
// NERO_LC_SIGHT_PROBE=<v_ret m/s>,<t_lat s>,<margin m>,<max_over m> (izlanechange 2026-11-23, Ahmed 12:14 "try to change the lane
// in a way that guarantees the lane is free and its not blind ... it could be a more gradual change"): while the view is short the
// lean may take the body over the line by e = v_ret * (view / (v_h - v_e) - t_lat) - margin (at most max_over): the robot can get
// its body back inside its own lane before a car at v_h coming from the edge of what it sees reaches it; every step over moves the
// side lidar past the follower and opens more of the lane (22 Nov geometry: follower 8 m back, 0.4 m over the line: view 19 m at
// the hug, 22 m with the body at the line, 34 m 0.3 m over, all of it 0.5 m over). A follower in ego's own lane (centre inside
// the current lanes) is not target-lane traffic for the lean (it follows; it does not pass). Seen target-lane cars keep the
// hug's own pull-back. Needs NERO_LC_SIGHT (lean field 1). Unset = the hug only.
// Return rule revised 12:3x (research/probe/PROBE_DESIGN.md: fail-safe / invariably-safe planning, Pek & Althoff; UN R157
// 5.2.6.6.3): the body may be e over the line only if it is back inside before a car at v_h from the edge of the seen area could
// reach it AND clear: e <= a_y / 6 x T^2 - 0.1, T = (view - 0.78) / (v_h - v_e) - t_lat - t_clear (a lateral move of e with peak
// lateral acceleration a_y takes sqrt(6 e / a_y)); capped at max_over (0.3 m: a car still passes inside its own lane, W - car - 2 x
// 0.5). The pull-back from a probe is ramped over v_e x sqrt(6 (e + 0.1) / a_y) (~7 m at 20 km/h) instead of the hug's 4 m.
// Fields: <a_y m/s2>,<t_lat s>,<t_clear s>,<max_over m>.
struct NeroProbe
{
  double a_y{-1.0};
  double t_lat{1.0};
  double t_clear{1.0};
  double max_over{0.3};
};
const NeroProbe & nero_probe_param()
{
  static const NeroProbe p = [] {
    NeroProbe r;
    if (const char * e = std::getenv("NERO_LC_SIGHT_PROBE")) {
      std::sscanf(e, "%lf,%lf,%lf,%lf", &r.a_y, &r.t_lat, &r.t_clear, &r.max_over);
    }
    return r;
  }();
  return p;
}
std::unordered_map<const void *, NeroSightState> & nero_sight_state()
{
  static std::unordered_map<const void *, NeroSightState> m;
  return m;
}

// streamjoin2: per module instance, "this change waits for a gap in a passing stream" (NERO_LC_MULTI_STAND_OFFSET /
// NERO_LC_MULTI_ROLL act only then)
struct NeroGapWait
{
  bool seen{false};
  std::chrono::steady_clock::time_point last{};
};
std::unordered_map<const void *, NeroGapWait> & nero_gap_wait_map()
{
  static std::unordered_map<const void *, NeroGapWait> m;
  return m;
}

struct NeroContinuation
{
  bool continues{false};
  std::chrono::steady_clock::time_point last{};
};
std::unordered_map<const void *, NeroContinuation> & nero_continuation_map()
{
  static std::unordered_map<const void *, NeroContinuation> m;
  return m;
}

// NERO_LC_MULTI_STAND_PREPARE=1: the prepare-phase RSS of upstream #11307 (autoware_universe, merged 2025-09-05; launch
// #1631 defaults): front / rear deceleration -1.0 / -1.0, rear reaction 1.0 s + margin 0.8 s, lateral 0.5 m, longitudinal
// 1.0 m, no velocity-delta headway, along the path.
autoware::behavior_path_planner::utils::path_safety_checker::RSSparams nero_prepare_rss()
{
  autoware::behavior_path_planner::utils::path_safety_checker::RSSparams p;
  p.extended_polygon_policy = "along_path";
  p.rear_vehicle_reaction_time = 1.0;
  p.rear_vehicle_safety_time_margin = 0.8;
  p.lateral_distance_max_threshold = 0.5;
  p.longitudinal_distance_min_threshold = 1.0;
  p.longitudinal_velocity_delta_time = 0.0;
  p.front_vehicle_deceleration = -1.0;
  p.rear_vehicle_deceleration = -1.0;
  return p;
}
}  // namespace

namespace autoware::behavior_path_planner
{
using nero_mu::calcSignedArcLength;  // NERO_BPP_PROJ_FAST (nero_mu.hpp)
using utils::lane_change::create_lanes_polygon;
namespace calculation = utils::lane_change::calculation;
using utils::path_safety_checker::filter::velocity_filter;

// NERO_LC_TAIL_LAZY (utils/nero_tail_lazy.hpp; /work/ahmed/lcjitter/research/fable/TAIL.md): what the path-shifter search and
// the candidate's safety check share
namespace
{
namespace nero_tl = utils::lane_change::nero_tail_lazy;
// the candidate the safety check runs on now, when it was built the lazy way (the target-bound check asks)
struct NeroTailCtx
{
  const LaneChangePath * cand{nullptr};
  const nero_tl::Info * info{nullptr};
};
NeroTailCtx & nero_tail_ctx()
{
  static thread_local NeroTailCtx c;
  return c;
}
struct NeroTailCtxScope
{
  NeroTailCtx prev;
  NeroTailCtxScope(const LaneChangePath * cand, const nero_tl::Info * info) : prev(nero_tail_ctx())
  {
    nero_tail_ctx() = NeroTailCtx{cand, info};
  }
  ~NeroTailCtxScope() { nero_tail_ctx() = prev; }
};
const nero_tl::Info * nero_tail_info_of(const LaneChangePath & cand)
{
  const auto & c = nero_tail_ctx();
  return (c.cand == &cand && c.info != nullptr && c.info->canon) ? c.info : nullptr;
}
// check mode: ONE clock reading for the base run and the lazy run of a candidate (the rules that keep per-object histories
// by clock time would otherwise read two: research/lcwaitcost2b/FINDINGS.md). Not frozen = the clock, as before.
struct NeroTailClock
{
  bool frozen{false};
  double now{0.0};
};
NeroTailClock & nero_tail_clock()
{
  static thread_local NeroTailClock c;
  return c;
}
template <class Clock>
double nero_tail_now(Clock & clock)
{
  const auto & f = nero_tail_clock();
  return f.frozen ? f.now : clock.now().seconds();
}
// defined after the rules they read
double nero_tail_queue_v();
std::shared_ptr<void> nero_tail_queue_snapshot(const void * self);
void nero_tail_queue_restore(const void * self, const std::shared_ptr<void> & snapshot);
const char * nero_tail_cert(
  const LaneChangePath & cand, const nero_tl::Info & ti, const lane_change::CommonDataPtr & cd, const bool stand_start);
bool nero_tail_same_debug(const CollisionCheckDebugMap & a, const CollisionCheckDebugMap & b, std::string & why);
void nero_tail_count_cert(const char * why);
double nero_tail_pred_len(
  const lane_change::CommonDataPtr & cd, const double prepare_acc, const double prepare_time, const double v_prepare,
  const double lane_changing_acc, const double lane_changing_time);
}  // namespace

// NERO_LC_GIVEUP (izlanechange-2 2026-11-23): the planner node's publisher of the carry-on request (made once by the
// lane change manager when the switch is set; read by the mission planner, visible to the bridge)
rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr & nero_lc_giveup_pub()
{
  static rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr p;
  return p;
}

namespace
{
// NERO_LC_GIVEUP=<margin m>[,<wait s>] (izlanechange-2 2026-11-23, Ahmed 23 Nov 12:14 "no standing is dangerous ... so it
// doesnt change blind"): a route lane change that is still held (no safe gap, or the target lane not seen far enough:
// NERO_LC_SIGHT) when ego is within max(30 m, 10 s x v) + <margin> of the end of its lane is given up instead of waiting
// at the lane end: the module is no longer requested (no waiting stop), ego keeps its lane and speed, and the mission
// planner is asked to carry the route on through the lane after ego's lane (straight on) and plan from there to the same
// goal (the distance is the mission planner's own re-route safety length, so the new route is accepted while moving).
// Only where ego's lane has a lane after it; a lane that truly ends (no successor in the map) keeps the module's wait.
// No new route within <wait> s (default 3) -> the change waits as before (never a stand caused by the give-up itself).
// Unset = the car.
struct NeroGiveupParam
{
  double margin{-1.0};
  double wait{3.0};
};
const NeroGiveupParam & nero_giveup_param()
{
  static const NeroGiveupParam p = [] {
    NeroGiveupParam q;
    if (const char * e = std::getenv("NERO_LC_GIVEUP")) {
      std::sscanf(e, "%lf,%lf", &q.margin, &q.wait);
    }
    return q;
  }();
  return p;
}
struct NeroGiveupState
{
  lanelet::Id lane{lanelet::InvalId};
  int32_t sec{0};
  uint32_t nanosec{0};
  bool refused{false};  // no new route in time: the change waits as before for this lane and route
  // the smooth give-up: within the return distance before the give-up point the waiting path brings a lean back to the lane centre
  lanelet::Id ret_lane{lanelet::InvalId};
  int32_t ret_sec{0};
  uint32_t ret_nanosec{0};
  double ret_len{15.0};
  std::chrono::steady_clock::time_point since{};
  std::chrono::steady_clock::time_point last_pub{};
  geometry_msgs::msg::PoseArray msg;
};
NeroGiveupState & nero_giveup_state()
{
  static NeroGiveupState s;
  return s;
}

// NERO_LC_GIVEUP_DEBUG=1 (lcnosafe 2026-12-03, QUEUE LCNOSAFE-1203; log only): every give-up check prints its inputs and its
// decision ("[NERO_LC_GIVEUP_DBG] ..."), at most once per 100 ms per lane change instance, so a give-up that did not act can be
// read cycle by cycle (29 Nov 17:40:47-58, 2097124: no give-up, a stand at the waiting stop). Unset = no line.
bool nero_giveup_debug_on()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_LC_GIVEUP_DEBUG");
    return e != nullptr && std::atoi(e) > 0;
  }();
  return on;
}
bool nero_giveup_debug_every(const void * self)
{
  if (!nero_giveup_debug_on()) return false;
  static std::unordered_map<const void *, std::chrono::steady_clock::time_point> last;
  const auto now = std::chrono::steady_clock::now();
  auto & l = last[self];
  if (now - l < std::chrono::milliseconds(100)) return false;
  l = now;
  return true;
}

// streamjoin job (NERO_LC_MULTI_STAND_PREPARE): the predicted time at which ego reaches the candidate's lane-changing
// start (the end of its prepare segment) along the given ego prediction; 0 once ego is past it
double nero_time_to_lc_start(
  const LaneChangePath & path, const std::vector<PoseWithVelocityStamped> & ego_predicted_path,
  const geometry_msgs::msg::Point & ego_position)
{
  if (path.path.points.size() < 2 || ego_predicted_path.size() < 2) {
    return 0.0;
  }
  const double s_start =
    calcSignedArcLength(path.path.points, ego_position, path.info.lane_changing_start.position);
  if (s_start <= 0.0) {
    return 0.0;
  }
  double cum = 0.0;
  for (size_t i = 1; i < ego_predicted_path.size(); ++i) {
    cum += autoware_utils::calc_distance2d(ego_predicted_path.at(i - 1).pose, ego_predicted_path.at(i).pose);
    if (cum >= s_start - 1e-3) {
      return ego_predicted_path.at(i).time;
    }
  }
  return ego_predicted_path.back().time;
}
}  // namespace

NormalLaneChange::NormalLaneChange(
  const std::shared_ptr<LaneChangeParameters> & parameters, LaneChangeModuleType type,
  Direction direction)
: LaneChangeBase(parameters, type, direction)
{
  stop_watch_.tic(getModuleTypeStr());
  stop_watch_.tic("stop_time");
}

void NormalLaneChange::update_lanes(const bool is_approved)
{
  if (is_approved) {
    return;
  }

  const auto current_lanes =
    utils::getCurrentLanesFromPath(prev_module_output_.path, planner_data_);

  if (current_lanes.empty()) {
    return;
  }

  const auto target_lanes = get_lane_change_lanes(current_lanes);
  if (target_lanes.empty()) {
    return;
  }

  lanelet::ConstLanelet current_lane;
  if (!common_data_ptr_->route_handler_ptr->getClosestLaneletWithinRoute(
        common_data_ptr_->get_ego_pose(), &current_lane)) {
    return;
  }

  common_data_ptr_->lanes_ptr->ego_lane = current_lane;
  const auto is_same_lanes_with_prev_iteration =
    utils::lane_change::is_same_lane_with_prev_iteration(
      common_data_ptr_, current_lanes, target_lanes);

  if (is_same_lanes_with_prev_iteration) {
    return;
  }

  common_data_ptr_->lanes_ptr->current = current_lanes;
  common_data_ptr_->lanes_ptr->target = target_lanes;

  const auto & route_handler_ptr = common_data_ptr_->route_handler_ptr;
  common_data_ptr_->current_lanes_path =
    route_handler_ptr->getCenterLinePath(current_lanes, 0.0, std::numeric_limits<double>::max());

  common_data_ptr_->target_lanes_path =
    route_handler_ptr->getCenterLinePath(target_lanes, 0.0, std::numeric_limits<double>::max());

  common_data_ptr_->lanes_ptr->target_neighbor = utils::lane_change::get_target_neighbor_lanes(
    *route_handler_ptr, current_lanes, common_data_ptr_->lc_type);

  common_data_ptr_->current_lanes_path =
    route_handler_ptr->getCenterLinePath(current_lanes, 0.0, std::numeric_limits<double>::max());
  common_data_ptr_->lanes_ptr->current_lane_in_goal_section =
    route_handler_ptr->isInGoalRouteSection(current_lanes.back());
  common_data_ptr_->lanes_ptr->target_lane_in_goal_section =
    route_handler_ptr->isInGoalRouteSection(target_lanes.back());

  common_data_ptr_->lanes_ptr->preceding_target =
    utils::lane_change::get_preceding_lanes(common_data_ptr_);

  lane_change_debug_.current_lanes = common_data_ptr_->lanes_ptr->current;
  lane_change_debug_.target_lanes = common_data_ptr_->lanes_ptr->target;

  lane_change_debug_.target_backward_lanes.clear();
  ranges::for_each(
    common_data_ptr_->lanes_ptr->preceding_target,
    [&](const lanelet::ConstLanelets & preceding_lanes) {
      ranges::insert(
        lane_change_debug_.target_backward_lanes, lane_change_debug_.target_backward_lanes.end(),
        preceding_lanes);
    });

  *common_data_ptr_->lanes_polygon_ptr = create_lanes_polygon(common_data_ptr_);
}

namespace
{
// NERO_LC_LEAN_CARRY: the last cycle a waiting change's lean was held and not returned by a give-up, per direction (0 = L, 1 = R)
std::chrono::steady_clock::time_point & nero_lean_held_last(const int dir)
{
  static std::chrono::steady_clock::time_point t[2]{};
  return t[dir & 1];
}
// NERO_LC_BUSY_OWN (3): the last cycle a waiting change's lean was out, held OR still being given back (the robot > 0.2 m toward the
// target lane off the previous module's path), per direction; NERO_LC_LEAN_CARRY keeps reading nero_lean_held_last alone
std::chrono::steady_clock::time_point & nero_lean_out_last(const int dir)
{
  static std::chrono::steady_clock::time_point t[2]{};
  return t[dir & 1];
}
// NERO_LC_LEAN_CARRY 2nd field 2 (lczone): the last cycle a change of this direction waited (held lean or not), per direction
std::chrono::steady_clock::time_point & nero_wait_last(const int dir)
{
  static std::chrono::steady_clock::time_point t[2]{};
  return t[dir & 1];
}
// NERO_LC_LEAN_CARRY 2nd field: per instance, whether this cycle's path holds a lean that was carried into it at its creation (written
// by update_transient_data every cycle, so a recycled address never reads an old answer)
std::unordered_map<const void *, bool> & nero_lean_first_map()
{
  static std::unordered_map<const void *, bool> m;
  return m;
}
// NERO_LC_TERMINAL_OVERRUN's borrow (mainlc-20): per instance, the metres this cycle's borrow moved dist_to_terminal_start forward
// (0 when none; written by update_transient_data every cycle). NERO_LC_STOP_COMFORT's reach (3rd / 4th field) is the place the borrow
// still REACHES from the true terminal start, so it takes this back out (see insert_stop_point_on_current_lanes).
std::unordered_map<const void *, double> & nero_overrun_borrow()
{
  static std::unordered_map<const void *, double> m;
  return m;
}
// NERO_LC_APPROVE_CHECK: set while nero_approve_check_unsafe() runs isApprovedPathSafe() on a path not yet approved (its log line and
// debug markers are the approved path's own: kept out of that call), and the first unsafe object it found
// NERO_LC_R79_YIELD's per-car history (the R79 block in isLaneChangePathSafe; moved here unchanged by lc2check so that
// NERO_LC_APPROVE_CHECK's preview reads the same samples)
struct NeroR79Hist
{
  std::deque<std::array<double, 3>> h;  // time, speed, gap behind the robot's rear
  bool held{false};
  double restart{-1e9};  // when it came (back) into the list at a crawl: it stood (standing cars are not in `trailing`)
};
std::unordered_map<std::string, NeroR79Hist> & nero_r79_hist()
{
  static std::unordered_map<std::string, NeroR79Hist> m;
  return m;
}
bool & nero_preapprove_flag()
{
  static thread_local bool f = false;
  return f;
}
std::string & nero_preapprove_why()
{
  static thread_local std::string w;
  return w;
}
// NERO_LC_SHORT_WINDOW_VMIN=<v m/s> (mainlc-48, 2026-12-11, MAINLC group D = field P64 12-03 14:57:41): see update_transient_data.
double nero_short_window_vmin()
{
  static const double v = [] {
    const char * e = std::getenv("NERO_LC_SHORT_WINDOW_VMIN");
    return e != nullptr ? std::atof(e) : -1.0;
  }();
  return v;
}
struct NeroSlowWindow
{
  bool on{false};
  int dir{0};
  double end_x{0.0};
  double end_y{0.0};
  double log_t{0.0};
  double last_t{-1.0e9};  // steady time it was last applied: a latch not applied for 5 s has expired (see below)
};
// one latch per direction for all module instances (a scene module is created per change: the 2nd change of the window is a new one)
NeroSlowWindow & nero_slow_window(const int dir)
{
  static NeroSlowWindow w[2];
  return w[dir > 0 ? 1 : 0];
}
// the slow copy per stock parameter object (one per lane change manager), and back
std::unordered_map<const void *, std::shared_ptr<LaneChangeParameters>> & nero_slow_of_stock()
{
  static std::unordered_map<const void *, std::shared_ptr<LaneChangeParameters>> m;
  return m;
}
std::unordered_map<const void *, std::shared_ptr<LaneChangeParameters>> & nero_stock_of_slow()
{
  static std::unordered_map<const void *, std::shared_ptr<LaneChangeParameters>> m;
  return m;
}
}  // namespace

void NormalLaneChange::update_transient_data(const bool is_approved)
{
  nero_lean_first_map()[this] = false;  // NERO_LC_LEAN_CARRY 2nd field: set again below when this cycle carries the lean
  nero_overrun_borrow()[this] = 0.0;    // NERO_LC_TERMINAL_OVERRUN: set again below when this cycle borrows
  if (
    !common_data_ptr_ || !common_data_ptr_->is_data_available() ||
    !common_data_ptr_->is_lanes_available()) {
    return;
  }

  // NERO_LC_SHORT_WINDOW_VMIN=<v m/s> (mainlc-48, 2026-12-11, MAINLC group D = field P64 12-03 14:57:41, Ahmed took over at the
  // turn-in). Right turn in 2128072 -> Hussain W, whose right / middle lanes dead-end 27.5 m on: two left changes are due in a
  // 24.7 m window (target lane start -> end of ego's lanes), then U-turn 2123447 from the left lane only (Ahmed 12-09). At the
  // stock min_lane_changing_velocity (2.0 m/s) one change is 9.4 m (4.7 s: lateral jerk 1.0 / accel 1.0 for 3.2 m) + the 2 m
  // finish judge, so the two need >= 23 m; NERO_LC_SHORT_WINDOW's shortest buffer is 25.0 m: the terminal start lay 0.17 m before
  // the target lane began, every prepare length was skipped, 0 candidates, the robot stood at the turn exit for good (sim mlc128
  // 1210-234656). Trimming buffers cannot fix it: what is left (< 2 m) is less than one step of the 2.0 m path grid that the
  // prepare segment's end snaps to (mlc129: finish judge 1.5 = need 24.0, still 0 candidates). A change's duration is set by the
  // lateral jerk / accel, its LENGTH by the speed: with <v> (1.4: 6.6 m per change, the same 4.7 s, curvature ~0.42 1/m) the two
  // need ~19 m. So where two or more changes are due in a window that cannot hold them at the stock speed (the same test as
  // NERO_LC_GIVEUP_NOFIT, SHORT_WINDOW's buffer included) but can at <v>, this module plans with min_lane_changing_velocity = <v>
  // (lengths, terminal, waiting stop, candidates, the give-up's fit test). Latched per direction while ego's lanes end within 5 m
  // of the window's end (the 2nd change runs in a new module instance from the next lane), or while this change is approved.
  // Every other parameter and every safety check is unchanged. Unset = the car.
  if (nero_short_window_vmin() > 0.0) {
    const auto stock_it = nero_stock_of_slow().find(lane_change_parameters_.get());
    const bool was_slow = stock_it != nero_stock_of_slow().end();
    const std::shared_ptr<LaneChangeParameters> stock = was_slow ? stock_it->second : lane_change_parameters_;
    lane_change_parameters_ = stock;
    common_data_ptr_->lc_param_ptr = stock;
    const double v_slow = nero_short_window_vmin();
    const int dir = direction_ == Direction::LEFT ? 1 : -1;
    auto & latch = nero_slow_window(dir);
    const auto & cur = get_current_lanes();
    bool want = false;
    if (
      common_data_ptr_->lc_type == LaneChangeModuleType::NORMAL && !cur.empty() &&
      !common_data_ptr_->lanes_ptr->target.empty() && v_slow < stock->trajectory.min_lane_changing_velocity &&
      cur.back().centerline2d().size() >= 2) {
      const auto end = cur.back().centerline2d().back();
      const double d_end = std::hypot(end.x() - latch.end_x, end.y() - latch.end_y);
      double window = 0.0;
      double need = 0.0;
      size_t n = 0;
      std::string why;
      // expiry: after the window (the U-turn) this direction's module has no lanes and returns before this block, so the latch
      // is not released there; a later visit (e.g. two left changes along Hussain W toward the same U-turn, a long window, the
      // middle lane ending at the latched point) must not inherit it
      const double now_s = rclcpp::Clock(RCL_STEADY_TIME).now().seconds();
      if (latch.on && now_s - latch.last_t > 5.0) {
        latch.on = false;
        RCLCPP_INFO(
          logger_, "[NERO_LC_SHORT_WINDOW_VMIN] %s latch expired (not applied for %.0f s): stock min lane changing velocity again",
          dir > 0 ? "L" : "R", now_s - latch.last_t);
      }
      if (latch.on && (d_end < 5.0 || (is_approved && was_slow))) {
        want = true;
        why = is_approved && d_end >= 5.0 ? "approved under it" : "latched";
      } else if (calculation::nero_changes_cannot_fit(common_data_ptr_, cur, window, need, n)) {
        auto & slow = nero_slow_of_stock()[stock.get()];
        if (!slow) {
          slow = std::make_shared<LaneChangeParameters>(*stock);
          nero_stock_of_slow()[slow.get()] = stock;
        }
        *slow = *stock;
        slow->trajectory.min_lane_changing_velocity = v_slow;
        common_data_ptr_->lc_param_ptr = slow;
        double w2 = 0.0;
        double need2 = 0.0;
        size_t n2 = 0;
        const bool cannot2 = calculation::nero_changes_cannot_fit(common_data_ptr_, cur, w2, need2, n2);
        common_data_ptr_->lc_param_ptr = stock;
        if (!cannot2) {
          want = true;
          char b[200];
          std::snprintf(
            b, sizeof(b), "%zu changes in a %.1f m window: need %.1f m at %.1f m/s, %.1f m at %.1f m/s", n, window, need,
            stock->trajectory.min_lane_changing_velocity, need2, v_slow);
          why = b;
        }
      }
      if (want) {
        latch.on = true;
        latch.last_t = now_s;
        latch.dir = dir;
        latch.end_x = end.x();
        latch.end_y = end.y();
        const double now = rclcpp::Clock(RCL_STEADY_TIME).now().seconds();
        if (now - latch.log_t > 1.0) {
          latch.log_t = now;
          RCLCPP_INFO(
            logger_, "[NERO_LC_SHORT_WINDOW_VMIN] %s lane %ld (end %.1f m off the window's): min lane changing velocity %.1f "
            "-> %.1f m/s (%s)", dir > 0 ? "L" : "R", cur.back().id(), d_end, stock->trajectory.min_lane_changing_velocity,
            v_slow, why.c_str());
        }
      } else if (latch.on && d_end >= 5.0) {
        latch.on = false;
        RCLCPP_INFO(
          logger_, "[NERO_LC_SHORT_WINDOW_VMIN] %s lane %ld ends %.1f m off the window's end: stock min lane changing velocity again",
          dir > 0 ? "L" : "R", cur.back().id(), d_end);
      }
    }
    if (want) {
      auto & slow = nero_slow_of_stock()[stock.get()];
      if (!slow) {
        slow = std::make_shared<LaneChangeParameters>(*stock);
        nero_stock_of_slow()[slow.get()] = stock;
      }
      *slow = *stock;  // live parameter updates land in the stock object
      slow->trajectory.min_lane_changing_velocity = v_slow;
      lane_change_parameters_ = slow;
      common_data_ptr_->lc_param_ptr = slow;
    }
  }

  auto & transient_data = common_data_ptr_->transient_data;

  const auto & p = *common_data_ptr_->bpp_param_ptr;
  const auto nearest_seg_idx =
    nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
      prev_module_output_.path.points, common_data_ptr_->get_ego_pose(),
      p.ego_nearest_dist_threshold, p.ego_nearest_yaw_threshold);
  transient_data.current_path_velocity =
    prev_module_output_.path.points.at(nearest_seg_idx).point.longitudinal_velocity_mps;
  transient_data.current_path_seg_idx = nearest_seg_idx;

  const auto active_signal_duration = std::invoke([&]() {
    const double own =
      signal_activation_time_ ? (clock_.now() - signal_activation_time_.value()).seconds() : 0.0;
    // NERO_LC_SIGNALLED_PREPARE (see get_prepare_metrics): the blinker has been on through the wait at the waiting place,
    // or since the change this one continues (same direction): upstream's blinker-time rule counts that time
    return nero_signalled_prepare() && (nero_stand_start() || nero_continues_change())
             ? std::max(own, lane_change_parameters_->trajectory.max_prepare_duration)
             : own;
  });
  transient_data.lane_change_prepare_duration =
    is_approved ? status_.lane_change_path.info.duration.prepare
                : calculation::calc_actual_prepare_duration(
                    common_data_ptr_, common_data_ptr_->get_ego_speed(), active_signal_duration);
  // NERO_LC_CONT_SHORT_PREPARE=<s> (streamjoin2, see get_prepare_metrics): the change continuing a change made from the
  // waiting place prepares this long (the blinker has been on since the first change)
  if (!is_approved && nero_cont_short_prepare() >= 0.0 && nero_continues_change() && !nero_stand_start()) {
    transient_data.lane_change_prepare_duration =
      std::min(transient_data.lane_change_prepare_duration, nero_cont_short_prepare());
  }

  std::tie(transient_data.lane_changing_length, transient_data.current_dist_buffer) =
    calculation::calc_lc_length_and_dist_buffer(common_data_ptr_, get_current_lanes());

  transient_data.next_dist_buffer.min =
    transient_data.current_dist_buffer.min - transient_data.lane_changing_length.min -
    common_data_ptr_->lc_param_ptr->lane_change_finish_judge_buffer;

  transient_data.dist_to_terminal_end = calculation::calc_dist_from_pose_to_terminal_end(
    common_data_ptr_, common_data_ptr_->lanes_ptr->current, common_data_ptr_->get_ego_pose());
  transient_data.dist_to_terminal_start =
    transient_data.dist_to_terminal_end - transient_data.current_dist_buffer.min;

  // NERO_LC_TERMINAL_OVERRUN=<m>[,<v>] (mainlane 2026-11-11): a robot that stands / crawls (< v, default 1.5 m/s) up to <m> past the
  // change's terminal start borrows that much (+0.5 m) from the end-of-lane buffer for this cycle, so its terminal start lies just
  // ahead of it and candidates exist again (the next change's buffer and the last change's 10 m end-of-lane buffer shrink by it;
  // only while at least 5 m of the next buffer is left). Upstream: past the terminal start the prepare window is negative and no
  // candidate can exist for the rest of the wait: 11-08 17:26 the robot stopped 1.4 m past the first of two left changes'
  // terminal start at 93795 (its waiting stop 2 m before it + the chassis' stop overrun) and waited ~50 s with "cands 0" (logsim
  // l2d_1726; l3g_1726: a prepare-window-only patch left the lane-changing phase without room). Unset = the car.
  // 3rd field <last 1> (mainlc-11, 2026-12-08, Ahmed: "notice it gav up on the uturn sfter the cancel of lane change"): the LAST
  // change before the route's lane end (no next change: next buffer 0, e.g. into the U-turn lane) borrows too, from its own lane
  // change finish judge buffer (lane_change_finish_judge_buffer, 2 m: the change then ends at most at the current lanes' end, the
  // U-turn's mouth), so a robot that stands just past that terminal start (after NERO_LC_ABORT_CLOSER's return, held there by
  // NERO_LC_STOP_COMFORT's latch) has candidates again; before, the >= 5 m next-buffer test refused it and the robot stood at the
  // lanes' end with the target lane free (y2_60f la12 1208-185458, 22 s to the scene's end). Unset field = the car.
  // 4th field <v_last m/s> (mainlc-13, 2026-12-08): the speed gate of that last-change borrow (unset = the 2nd field). The latched stop
  // lies ~0.5 m past the terminal start, so the robot can reach the terminal start still at ~1 m/s: with the 0.3 m/s gate the module had
  // no candidate for 0.55 s, dropped its request (new RTC request, lctiming LAMP_ONLY; lamp itself held) while braking to the latched
  // stop 10 m before the lanes' end (y2_60f la13 repeat 1208-202641). 1.5 = the 1st version's "stands / crawls" default.
  // 5th field <m_stand m> (mainlc-22 la21, 2026-12-09; needs the 3rd field): a robot that STANDS (< the 2nd field) past the last
  // change's terminal start by more than the finish judge buffer - 0.5 m (1.5 m) borrows the whole finish buffer while at least
  // <m_stand> of it is left ahead of the robot (the change's start then lies that much ahead instead of 0.5 m; its end is the
  // lanes' end, as it already is for a robot 1.5 m past). Why: y2_60f_d65 la20 1209-060915: the closer return's stop came 4.0 m
  // ahead at 2.37 m/s, the robot stood 1.51 m past the terminal start (0.31 m past its stop): 1.51 + 0.5 > 2.0 = no borrow, no
  // candidate, the module's stop 11.5 m behind = not placed, the robot rolled on to the lanes' end and stood there 22 s with the
  // left lane free (Ahmed's U-turn remark); 9.6 m of change still fitted with 0.49 m to spare. Unset field = la20 exactly.
  {
    struct NeroOverrun
    {
      double m{-1.0};
      double v{1.5};
      bool last{false};
      double v_last{-1.0};
      double m_stand{-1.0};
    };
    static const NeroOverrun overrun = [] {
      NeroOverrun o;
      int last = 0;
      if (const char * e = std::getenv("NERO_LC_TERMINAL_OVERRUN")) {
        std::sscanf(e, "%lf,%lf,%d,%lf,%lf", &o.m, &o.v, &last, &o.v_last, &o.m_stand);
      }
      o.last = last > 0;
      if (o.v_last <= 0.0) {
        o.v_last = o.v;
      }
      if (o.last && o.m_stand > 0.0 && o.m_stand < 0.5) {
        std::fprintf(
          stderr, "[NERO_LC_OVERRUN] on: a robot standing (< %.2f m/s) past the last change's terminal start borrows the whole "
          "finish judge buffer while >= %.2f m of it is left ahead (unset: only while 0.5 m is left)\n", o.v, o.m_stand);
      } else {
        o.m_stand = -1.0;
      }
      return o;
    }();
    const double past = -transient_data.dist_to_terminal_start;
    const double ego_v = std::abs(common_data_ptr_->get_ego_speed());
    const bool last_change = overrun.last && transient_data.next_dist_buffer.min < 1e-3;
    const double fin_buffer = common_data_ptr_->lc_param_ptr->lane_change_finish_judge_buffer;
    // la21 (5th field m_stand): what is left of the finish buffer ahead of a standing robot, when that is less than 0.5 m
    const bool stand_rest = overrun.m_stand > 0.0 && last_change && ego_v < overrun.v && past + 0.5 > fin_buffer &&
                            past + overrun.m_stand <= fin_buffer;
    const double borrow = stand_rest ? fin_buffer : past + 0.5;
    const bool in_reach = overrun.m > 0.0 && !is_approved && past >= 0.0 && past < overrun.m;
    const bool standing = in_reach && ego_v < (last_change ? std::max(overrun.v, overrun.v_last) : overrun.v);
    const bool from_next = ego_v < overrun.v && transient_data.next_dist_buffer.min - borrow >= 5.0;
    const bool from_finish =
      last_change && ego_v < overrun.v_last &&
      borrow <= common_data_ptr_->lc_param_ptr->lane_change_finish_judge_buffer;
    if (standing && (from_next || from_finish)) {
      transient_data.current_dist_buffer.min -= borrow;
      if (from_next) {
        transient_data.next_dist_buffer.min -= borrow;
      }
      transient_data.dist_to_terminal_start += borrow;
      nero_overrun_borrow()[this] = borrow;
      if (nero_lc_debug_every("terminal_overrun", 1000)) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_OVERRUN] %.2f m past the terminal start at %.2f m/s: %.2f m borrowed from the %s (next %.1f)",
          past, common_data_ptr_->get_ego_speed(), borrow,
          from_next ? "end buffer" : "last change's finish buffer (no next change)", transient_data.next_dist_buffer.min);
      }
    } else if (standing && overrun.last && nero_lc_debug_every("terminal_overrun_no", 2000)) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_OVERRUN] %.2f m past the terminal start at %.2f m/s: no borrow (next %.1f, finish buffer %.1f)", past,
        common_data_ptr_->get_ego_speed(), transient_data.next_dist_buffer.min,
        common_data_ptr_->lc_param_ptr->lane_change_finish_judge_buffer);
    }
  }

  transient_data.dist_to_target_end = calculation::calc_dist_from_pose_to_terminal_end(
    common_data_ptr_, common_data_ptr_->lanes_ptr->target, common_data_ptr_->get_ego_pose());

  transient_data.max_prepare_length = calculation::calc_maximum_prepare_length(common_data_ptr_);

  transient_data.target_lane_length =
    lanelet::utils::getLaneletLength2d(common_data_ptr_->lanes_ptr->target);

  transient_data.current_lanes_ego_arc = lanelet::utils::getArcCoordinates(
    common_data_ptr_->lanes_ptr->current, common_data_ptr_->get_ego_pose());

  transient_data.target_lanes_ego_arc = lanelet::utils::getArcCoordinates(
    common_data_ptr_->lanes_ptr->target, common_data_ptr_->get_ego_pose());

  transient_data.is_ego_near_current_terminal_start =
    transient_data.dist_to_terminal_start < transient_data.max_prepare_length;

  transient_data.current_footprint = utils::lane_change::get_ego_footprint(
    common_data_ptr_->get_ego_pose(), common_data_ptr_->bpp_param_ptr->vehicle_info);

  // NERO_LC_FIX_11342: port of upstream #11342 (unset: not computed)
  if (utils::lane_change::nero_lc_fix_11342()) {
    transient_data.ego_to_terminal_end_proximity =
      utils::lane_change::calc_polygon_dist_range_from_terminal_end(
        common_data_ptr_->current_lanes_path, transient_data.current_footprint);
  }

  const auto & ego_lane = common_data_ptr_->lanes_ptr->ego_lane;
  const auto & route_handler_ptr = common_data_ptr_->route_handler_ptr;
  transient_data.in_intersection = utils::lane_change::is_within_intersection(
    route_handler_ptr, ego_lane, transient_data.current_footprint);
  transient_data.in_turn_direction_lane =
    utils::lane_change::is_within_turn_direction_lanes(ego_lane, transient_data.current_footprint);

  update_dist_from_intersection();

  // streamjoin job (NERO_LC_MULTI_STAND_PREPARE): while waiting, "standing at the waiting stop with two or more changes
  // due" (below the stuck-detection speed 0.5 m/s); from the approval on the flag is kept (the robot then rolls through
  // the prepare phase it was approved with) until the module instance ends
  // With NERO_LC_MULTI_ROLL the robot rolls into its waiting place at the two-change crawl (NERO_LC_MULTI_WAIT_CRAWL)
  // instead of standing: the flag also covers that crawl.
  {
    static const double roll_v = [] {
      const char * r = std::getenv("NERO_LC_MULTI_ROLL");
      const char * c = std::getenv("NERO_LC_MULTI_WAIT_CRAWL");
      return (r != nullptr && std::atoi(r) > 0 && c != nullptr) ? std::atof(c) + 0.3 : 0.0;
    }();
    auto & stand = nero_stand_start_map()[this];
    // streamjoin2 (NERO_LC_MULTI_STAND_OFFSET / NERO_LC_MULTI_ROLL): the change waits for a gap in a passing stream =
    // unsafe (valid path) while target-lane cars faster than the crawl pass ego before its stand stop (the arrival cap's
    // own test, nero_passing_need), latched for the module instance. Sim c56c: unsafe for a car cutting in from the other
    // side, no stream: the stand stop 8 m earlier and the rolling wait slowed the approach, the change was approved 0.3 m/s
    // slower and later ran on past the car merging in behind it (511f24 0.38 m; the car / ma7 0.92 m).
    {
      static const double stand_offset = [] {
        const char * v = std::getenv("NERO_LC_MULTI_STAND_OFFSET");
        return v != nullptr ? std::atof(v) : 0.0;
      }();
      auto & gw = nero_gap_wait_map()[this];
      const auto now_g = std::chrono::steady_clock::now();
      if (now_g - gw.last > std::chrono::milliseconds(500)) {
        gw.seen = false;  // a new instance / a pause
      }
      gw.last = now_g;
      if (
        !is_approved && !gw.seen && !status_.is_safe && status_.is_valid_path && nero_two_or_more_due() &&
        !nero_rolling_wait_dir() &&
        nero_passing_need(std::max(0.0, transient_data.dist_to_terminal_start - stand_offset)) > 0.0) {
        gw.seen = true;
        if (nero_lc_debug_every("gap_wait", 500)) {
          RCLCPP_INFO(logger_, "[NERO_LC_GAP_WAIT] the change waits for a gap in a passing stream (%.1f m to the stand stop)",
            transient_data.dist_to_terminal_start - stand_offset);
        }
      }
    }
    if (!is_approved) {
      // only in a direction without the car's own rolling wait (on the car: the right changes; the left changes keep the
      // car's Saudi wait, hug and checks)
      // and only near the waiting stop (the rolling zone NERO_LC_WAIT_ROLL + 5 m): a robot slowed far before it (sim c56c:
      // braking for a car cutting in 35 m before the stop) is not at its waiting place
      static const double near_stop = [] {
        const char * w = std::getenv("NERO_LC_WAIT_ROLL");
        return (w != nullptr ? std::atof(w) : 0.0) + 5.0;
      }();
      const double to_stop = transient_data.dist_to_terminal_start - nero_stop_offset();
      // ... and only while it waits for a gap: the change has been unsafe near the stop since this instance started
      // (sim c56 / c56c: a change that was safe all along, the robot slow after braking for a car cutting in, is not a
      // gap wait; with the flag it was carried through at 15 km/h past the car merging in behind it, 0.32-0.37 m)
      auto & unsafe_seen = nero_unsafe_seen_map()[this];
      const auto now_u = std::chrono::steady_clock::now();
      if (now_u - unsafe_seen.last > std::chrono::milliseconds(500)) {
        unsafe_seen.seen = false;  // a new instance / a pause
      }
      unsafe_seen.last = now_u;
      const bool near = nero_two_or_more_due() && !nero_rolling_wait_dir() && to_stop <= near_stop;
      if (near && !status_.is_safe && status_.is_valid_path) {
        unsafe_seen.seen = true;
      }
      stand = near && unsafe_seen.seen &&
              std::abs(common_data_ptr_->get_ego_speed()) < std::max(lane_change_parameters_->th_stop_velocity, roll_v);
    }
    // NERO_LC_SIGNALLED_PREPARE: a module instance waiting within 2 s after a change in the same direction finished
    // continues it (the blinker stayed on)
    // (the next change's instance can already exist while the previous one finishes: latched while not approved)
    auto & cont = nero_continuation_map()[this];
    const auto now = std::chrono::steady_clock::now();
    if (now - cont.last > std::chrono::milliseconds(500)) {
      cont.continues = false;  // a new instance / a pause
    }
    cont.last = now;
    if (!cont.continues) {
      const auto & fin = nero_finish_times();
      const auto it = fin.find(static_cast<int>(direction_));
      cont.continues = it != fin.end() && it->second.by != this &&
                       now - it->second.t < std::chrono::milliseconds(2000);
      if (cont.continues && nero_lc_debug_every("continues", 500)) {
        RCLCPP_INFO(logger_, "[NERO_LC_SIGNALLED_PREPARE] this change continues the last one (approved %d)", is_approved);
      }
    }
  }

  updateStopTime();
  transient_data.is_ego_stuck = is_ego_stuck();

  // NERO: inching by lateral shift (NERO_LC_INCH_SHIFT=<m over the line>). While the lane change waits for
  // a gap, the lane path this module works from is shifted toward the target lane with a smooth ramp
  // (NERO_LC_INCH_RAMP, default 12 m) that ends at the waiting stop point, until ego's side is <m> over the
  // line — how drivers here show they want in. The waiting path, the stop point and every lane change
  // candidate are then built from the inched path, so ego neither swerves in nor S-curves out. The offset
  // only grows while every moving car behind in the target lane could still stop comfortably before ego
  // (NERO_LC_INCH_REACT 1.0 s + v^2 / 2 NERO_LC_INCH_DECEL 2.0 + 2 m) and nobody is alongside; otherwise
  // it holds where ego already is (never pulls back right while waiting).
  {
    static const double inch_over = [] {
      const char * v = std::getenv("NERO_LC_INCH_SHIFT");
      return v != nullptr ? std::atof(v) : -1.0;
    }();
    static const double inch_ramp = [] {
      const char * v = std::getenv("NERO_LC_INCH_RAMP");
      return v != nullptr ? std::max(3.0, std::atof(v)) : 12.0;
    }();
    static const double inch_react = [] {
      const char * v = std::getenv("NERO_LC_INCH_REACT");
      return v != nullptr ? std::atof(v) : 1.0;
    }();
    static const double inch_decel = [] {
      const char * v = std::getenv("NERO_LC_INCH_DECEL");
      return v != nullptr ? std::max(0.5, std::atof(v)) : 2.0;
    }();
    static std::unordered_map<const NormalLaneChange *, double> inch_cmd_held;
    auto & path = prev_module_output_.path;
    if (nero_busy_own().on) nero_raw_prev().erase(this);  // NERO_LC_BUSY_OWN: written again below when this cycle writes a lean
    // NERO_LC_SAUDI_DIR (session 4): 0 = both directions (session 3), 1 = left lane changes only, 2 = right only. The
    // hug / nose-in is how a driver here shows he must get left before the U-turn; for the keep-right change into a
    // 20-30 km/h right lane it only made the cars in that lane brake (kr_field:1, a car needed 15 m/s^2).
    static const int saudi_dir = [] {
      const char * v = std::getenv("NERO_LC_SAUDI_DIR");
      return v != nullptr ? std::atoi(v) : 0;
    }();
    const bool saudi_dir_ok = saudi_dir == 0 || (saudi_dir == 1 && direction_ == Direction::LEFT) ||
                              (saudi_dir == 2 && direction_ == Direction::RIGHT);
    // NERO_LC_WAIT_STEADY=1 (lcturn 2026-11-29, Ahmed 29 Nov ~19:50 on captures #16 "big issie fix" / #18 "fix priority!!!!": "no the
    // issue was the swerving while wanting to change lanes it loiked scare and unstable"): while a change is wanted but not approved
    // the robot holds its lane: no inching at all (no hug toward the line, no NERO_LC_SIGHT lean, no nose-in), the turn lamp alone
    // says it wants in. 29 Nov 17:58:12-16 (#16): 0.8 m lean toward the left lane and back (left_m 1.5 -> 0.7 -> 1.2) while the chase
    // car hid the lane; 18:01:53-57 (#18): from a stand, the sight lean hugged to 1.03 m toward 2096894 (heading 7 deg left) while cars
    // passed at 13-15 m/s; sim S4 on the car's stack: heading +8.5 deg, 0.62 m out, approve, abort, back. Once approved the change is
    // the module's one crossing (unchanged), an abort only for a hazard (NERO_LC_ABORT_SMOOTH, unchanged). The sight gate, every gap
    // check, the waiting stop and the give-up are untouched: a lane that is not seen is still not changed into. Unset = the car.
    // NERO_LC_WAIT_STEADY=2 (lcturn step 2, Ahmed 29 Nov 21:5x: "it should be perfect meaning like holding the lean and only going when
    // the car behind shows a yield"): the HELD lean. While a change is wanted and not approved the robot eases once to the hug level (body
    // NERO_LC_INCH_SIGNAL_GAP inside the line, never the nose-in), at most <NERO_LC_WAIT_STEADY_DEG, default 3> deg steep from where it is,
    // and HOLDS it: no INCH_CLEAR pull-back, no sight-lean re-ramp, no in-and-out, until the change is approved (the module's one crossing
    // starts from the lean), given up (NERO_LC_GIVEUP stage A's gentle return) or no longer wanted. The lean is only STARTED with nothing
    // in the target lane beside ego or in its blind spot (an object whose extent overlaps ego's rear - 8 m .. ego's nose + 8 m) and with the
    // target lane behind seen far enough (NERO_LC_SIGHT not short); otherwise the robot keeps the lane centre (as =1) and starts the lean
    // when that clears. The crossing itself is still decided only by the module's checks (+ NERO_LC_YIELD_SEEN when set). Unset = the car.
    static const int wait_steady = [] {
      const char * e = std::getenv("NERO_LC_WAIT_STEADY");
      const int m = e != nullptr ? std::atoi(e) : 0;
      if (m == 1) {
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_WAIT_STEADY] on: a wanted change that is not approved keeps the lane centre (no hug / sight lean / nose-in)");
      } else if (m == 2) {
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_WAIT_STEADY] 2: a wanted change leans once to the hug level and holds it (started only with nothing beside / in the "
          "blind spot and the lane behind seen)");
      }
      return m;
    }();
    // keepright-3 (NERO_LC_KEEP_RIGHT_GATE field 5 = 1, KEEPRIGHT_DESIGN "move sideways slowly in two parts"): a keep-right change
    // drifts to the line (body NERO_LC_INCH_SIGNAL_GAP inside it) with the lamp on before it crosses, as NERO_LC_WAIT_STEADY=2's held
    // lean, also when NERO_LC_SAUDI_DIR keeps right changes from inching; the lean is taken only while the rear view gate passes this
    // cycle, and given back (lamp off, then the change cancelled) the cycle it does not. Never the nose-in.
    const bool kr_lean = wait_steady == 2 && inch_over >= 0.0 && !is_approved && nero_kr_instance();
    if (
      inch_over >= 0.0 && (saudi_dir_ok || kr_lean) && !is_approved && path.points.size() >= 2 &&
      direction_ != Direction::NONE && wait_steady != 1) {
      const auto & ego_pose = common_data_ptr_->get_ego_pose();
      const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
      const double sgn = (direction_ == Direction::LEFT) ? 1.0 : -1.0;
      const size_t ego_idx = autoware::motion_utils::findNearestIndex(path.points, ego_pose.position);
      const double s_stop = transient_data.dist_to_terminal_start - nero_stop_offset();
      // lateral room from the lane path to the line at the stop point
      const auto & cur_lanes = common_data_ptr_->lanes_ptr->current;
      const size_t stop_idx = std::invoke([&]() -> size_t {
        double acc = 0.0;
        for (size_t i = ego_idx + 1; i < path.points.size(); ++i) {
          acc += autoware_utils::calc_distance2d(path.points.at(i - 1), path.points.at(i));
          if (acc >= s_stop) return i;
        }
        return path.points.size() - 1;
      });
      const auto & sp = path.points.at(stop_idx).point.pose.position;
      double room = std::numeric_limits<double>::max();
      for (const auto & lane : cur_lanes) {
        const auto bound = (direction_ == Direction::LEFT) ? lane.leftBound2d() : lane.rightBound2d();
        room = std::min(room, static_cast<double>(lanelet::geometry::distance2d(
                                bound, lanelet::BasicPoint2d(sp.x, sp.y))));
      }
      // level 1, always while waiting: left side at the line (inside ego's own lane) — "I am coming over"
      // level 2, only while it is safe to: side inch_over over the line ("nosed in")
      static const double inch_signal_gap = [] {
        const char * v = std::getenv("NERO_LC_INCH_SIGNAL_GAP");  // body this far inside the line when hugging
        return v != nullptr ? std::atof(v) : 0.25;                // (the front corner leads while drifting)
      }();
      const double signal = std::max(0.0, room - 0.5 * vi.vehicle_width_m - inch_signal_gap);
      const double full = std::max(0.0, room - 0.5 * vi.vehicle_width_m + inch_over);
      // is it OK to (further) intrude now?
      // NERO_LC_INCH_BACK_DECEL (default 4.5): nosed in, but a moving car behind would now need more than this to
      // stop short of ego's nose (it is not going to let ego in), or a moving car is alongside -> give the room
      // back: pull back to the hug level over NERO_LC_INCH_BACK_LEN (default 4 m) — on 2.85 m lanes a car passing
      // at its lane centre would otherwise clear the nosed-in ego by ~0.2 m
      static const double inch_back_decel = [] {
        const char * v = std::getenv("NERO_LC_INCH_BACK_DECEL");
        return v != nullptr ? std::max(0.5, std::atof(v)) : 4.5;
      }();
      static const double inch_back_len = [] {
        const char * v = std::getenv("NERO_LC_INCH_BACK_LEN");
        return v != nullptr ? std::max(1.0, std::atof(v)) : 4.0;
      }();
      bool inch_safe = true;
      bool inch_threat = false;
      const auto & tgt_lanes = common_data_ptr_->lanes_ptr->target;
      const double s_ego_t = lanelet::utils::getArcCoordinates(tgt_lanes, ego_pose).length;
      for (const auto & obj : filtered_objects_.target_lane_trailing) {
        const double v = std::max(0.0, obj.initial_twist.linear.x);
        if (v < 0.5) continue;
        const double s_obj = lanelet::utils::getArcCoordinates(tgt_lanes, obj.initial_pose).length;
        const double gap = s_ego_t - vi.rear_overhang_m - (s_obj + 0.5 * obj.shape.dimensions.x);
        if (gap < v * inch_react + v * v / (2.0 * inch_decel) + 2.0) {
          inch_safe = false;
        }
        // ego's nose is ~max_longitudinal_offset ahead of its rear: the car must stop short of the nose's side
        if (gap + vi.max_longitudinal_offset_m < v * inch_react + v * v / (2.0 * inch_back_decel) + 1.0) {
          inch_threat = true;
        }
      }
      for (const auto & obj : filtered_objects_.target_lane_leading.moving) {
        const double s_obj = lanelet::utils::getArcCoordinates(tgt_lanes, obj.initial_pose).length;
        if (s_obj - 0.5 * obj.shape.dimensions.x < s_ego_t + vi.max_longitudinal_offset_m + 1.0) {
          inch_safe = false;  // alongside
          inch_threat = true;
          break;
        }
      }
      const double ego_lat =
        std::max(0.0, sgn * nero_mu::calcLateralOffset(path.points, ego_pose.position));
      double & held = inch_cmd_held[this];
      static std::unordered_map<const NormalLaneChange *, bool> inch_pulling_back;
      bool & pulling = inch_pulling_back[this];
      double cmd = signal;
      if (inch_safe) {
        cmd = full;
        pulling = false;
      } else if ((held > signal + 0.02 || pulling) && inch_threat && ego_lat > signal + 0.05) {
        cmd = signal;  // nosed in and a car behind will not stop / one is alongside: back to the hug level
        pulling = true;
      } else if (held > signal) {
        cmd = std::max(signal, std::min(held, ego_lat + 0.02));  // nosed in already: hold (no flicker)
        pulling = pulling && ego_lat > signal + 0.05;
      } else {
        pulling = false;
      }
      // NERO_LC_INCH_CLEAR=<m> (routelc job 2026-10-26): while a moving car is in the target lane within 40 m behind
      // ego (or alongside / just ahead), the hug keeps ego's side <m> inside the line (pulling back if it is over).
      // The hug and nose-in assume the driver behind stops for them; drivers who do not (and the crazy ones) pass the
      // hugging robot close: the car's own hug level gave 0.84-0.90 m (sim o37), and 0.55 m inside still 0.56-0.81 m to
      // stream cars driving near the line (sim c02, 10-26 #2, at 93795's end); the package uses 1.0 (ego about centred
      // while such a car is near). With the target lane empty the car's hug and nose-in are unchanged. Unset = the car.
      static const double inch_clear = [] {
        const char * v = std::getenv("NERO_LC_INCH_CLEAR");
        return v != nullptr ? std::atof(v) : -1.0;
      }();
      if (inch_clear >= 0.0) {
        bool traffic = false;
        const bool probe_on = nero_probe_param().a_y > 0.0 && nero_sight_param().v_min > 0.0;
        // NERO_LC_SIGHT_LEAN_FOLLOWER=1 (parkrow job 2026-11-26, QUEUE LCREFUSE-1126): the NERO_LC_SIGHT lean could not happen
        // behind the one car it is meant for. A follower in ego's own lane whose box reaches the line (26 Nov 15:45: cecf0200
        // 0.4-0.9 m left, ~0.15 m over; sim 1126-182041: 0.7 m left) is listed as a moving car in the target lane, so
        // NERO_LC_INCH_CLEAR kept the hug at room - half width - 1.0 = 0.17 m: "[NERO_LC_SIGHT] lean: ... hug to 0.17 m", view
        // 21-23 m < need 31.3 m at 5.6 m/s for the whole approach, 29 s stand. The probe already says it (NERO_LC_SIGHT_PROBE,
        // not on the car): a car whose centre is inside ego's own lanes follows, it does not pass. With the switch, WHILE the
        // sight gate reports the view short (and for 5 s after), such a car is not INCH_CLEAR traffic, so the lean reaches the hug level (body
        // NERO_LC_INCH_SIGNAL_GAP inside the line, never over it). The moment its centre leaves ego's lanes (it pulls out to
        // pass) or any other moving car is in the target lane, INCH_CLEAR caps and pulls back as before. The sight gate and
        // the module's safety check are not touched: they still hold the change until the lane is seen and free. Unset = the car.
        static const bool lean_follower_on = [] {
          const char * e = std::getenv("NERO_LC_SIGHT_LEAN_FOLLOWER");
          const bool on = e != nullptr && std::atoi(e) > 0;
          if (on) {
            RCLCPP_INFO(
              rclcpp::get_logger("lane_change"),
              "[NERO_LC_SIGHT_LEAN_FOLLOWER] on: while the view behind is short, a follower centred in ego's own lane does not cap "
              "the lean (NERO_LC_INCH_CLEAR)");
          }
          return on;
        }();
        bool own_follower_exempt = probe_on;
        if (lean_follower_on && !own_follower_exempt) {
          const auto & sp0 = nero_sight_param();
          const auto it0 = nero_sight_state().find(this);
          // also through the gate's own 1.2 s release hold after the view opened (the same 5 s window the gate uses): capping
          // again the cycle the view opens would pull the robot back and close it before the change can be approved
          const auto now0 = std::chrono::steady_clock::now();
          own_follower_exempt =
            sp0.v_min > 0.0 && sp0.lean > 0 && it0 != nero_sight_state().end() &&
            (it0->second.lacking || now0 - it0->second.lack_last < std::chrono::seconds(5)) &&
            now0 - it0->second.last < std::chrono::milliseconds(500);
        }
        bool follower_exempted = false;
        // NERO_LC_INCH_FAR_LANE=1 (lcperfect-13, uq03 base 1214-030312 / -030619 / -030004 = the 1212 m stall): a car on the FAR side of the
        // target lane (body clear of the target lanes and the lanes leading in, its centre beyond the target lanes' centre away from
        // the robot) with no predicted path into the target lanes at NERO_LC_TRAILING_LIKELY's confidence is listed as target-lane
        // traffic only through lane_expansion (1.0 m); it cannot pass close to a robot leaning inside its own lane, so it does not cap
        // the lean. In the base the L-lane cars (lf23 / lf24, 4 m/s, 3.1-3.3 m left of M's centre) kept the hug at 0.18 m (room 1.59)
        // for the 30 s stand at the waiting stop: NERO_LC_SIGHT view 26.3 m < need 50 m past the follower queued 10 m behind in ego's
        // lane, with M empty behind for ~15 s and the change ACCEPTED. Own-lane followers and target-lane cars cap as before; the
        // sight gate and the safety check are not touched. Unset (or NERO_LC_TRAILING_LIKELY unset) = the car.
        static const bool far_lane_on = [] {
          const char * e = std::getenv("NERO_LC_INCH_FAR_LANE");
          const bool on = e != nullptr && std::atoi(e) > 0;
          if (on) {
            RCLCPP_INFO(
              rclcpp::get_logger("lane_change"),
              "[NERO_LC_INCH_FAR_LANE] on: a car beyond the target lane (body clear of it, no likely path into it) does not cap the lean");
          }
          return on;
        }();
        static const double far_c = [] {
          const char * v = std::getenv("NERO_LC_TRAILING_LIKELY");
          return v != nullptr ? std::atof(v) : -1.0;
        }();
        const int far_dir = direction_ == Direction::LEFT ? 1 : -1;
        const auto far_side = [&](const auto & obj) {
          if (!far_lane_on || far_c <= 0.0 || !common_data_ptr_->lanes_polygon_ptr) return false;
          const auto & lp = *common_data_ptr_->lanes_polygon_ptr;
          if (lp.target.empty() || !boost::geometry::disjoint(obj.initial_polygon, lp.target)) return false;
          for (const auto & poly : lp.preceding_target) {
            if (!boost::geometry::disjoint(obj.initial_polygon, poly)) return false;
          }
          if (far_dir * lanelet::utils::getArcCoordinates(tgt_lanes, obj.initial_pose).distance <= 0.0) return false;
          for (const auto & pp : obj.predicted_paths) {
            if (pp.confidence < far_c) continue;
            autoware_utils::LineString2d ls;
            ls.reserve(pp.path.size());
            for (const auto & pt : pp.path) ls.push_back(autoware_utils::from_msg(pt.pose.position).to_2d());
            if (!boost::geometry::disjoint(ls, lp.target)) return false;
          }
          return true;
        };
        int far_left_out = 0;
        for (const auto & obj : filtered_objects_.target_lane_trailing) {
          if (std::max(0.0, obj.initial_twist.linear.x) < 0.5) continue;
          if (far_side(obj)) {
            ++far_left_out;
            continue;
          }
          if (own_follower_exempt && std::any_of(cur_lanes.begin(), cur_lanes.end(), [&](const auto & ll) {
                return lanelet::utils::isInLanelet(obj.initial_pose, ll);
              })) {
            follower_exempted = true;
            continue;  // NERO_LC_SIGHT_PROBE: ego's own follower (centre in ego's lane) does not pass; it is no reason to stay centred
          }
          const double s_obj = lanelet::utils::getArcCoordinates(tgt_lanes, obj.initial_pose).length;
          if (s_ego_t - (s_obj + 0.5 * obj.shape.dimensions.x) < 40.0) traffic = true;
        }
        for (const auto & obj : filtered_objects_.target_lane_leading.moving) {
          const double s_obj = lanelet::utils::getArcCoordinates(tgt_lanes, obj.initial_pose).length;
          if (s_obj - 0.5 * obj.shape.dimensions.x < s_ego_t + vi.max_longitudinal_offset_m + 5.0) {
            if (far_side(obj)) {
              ++far_left_out;
              continue;
            }
            traffic = true;
          }
        }
        if (far_left_out > 0 && nero_lc_debug_every("inch_far_lane", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_INCH_FAR_LANE] %d car(s) beyond the target lane left out of the lean cap (traffic %d)", far_left_out,
            traffic ? 1 : 0);
        }
        const double cap = std::max(0.0, room - 0.5 * vi.vehicle_width_m - inch_clear);
        if (traffic && cmd > cap) {
          cmd = cap;
          if (ego_lat > cap + 0.05) pulling = true;
        }
        // NERO_LC_SIGHT_LEAN_FOLLOWER: beside its own follower the robot goes to the hug level at most (never the nose-in over the line)
        if (follower_exempted && !probe_on && cmd > signal) cmd = signal;
      }
      // NERO_LC_SIGHT lean (see nero_sight_param): while the target lane behind is not seen far enough, hug now (ramped over
      // the next max(8 m, 2 s) instead of toward the far waiting stop) and never further than the hug level (body
      // NERO_LC_INCH_SIGNAL_GAP inside the line): the lean opens the view past the robot's own follower
      bool sight_lean = false;
      {
        const auto & sp = nero_sight_param();
        const auto it = nero_sight_state().find(this);
        if (
          sp.v_min > 0.0 && sp.lean > 0 && it != nero_sight_state().end() && it->second.lacking &&
          std::chrono::steady_clock::now() - it->second.last < std::chrono::milliseconds(500)) {
          sight_lean = true;
          cmd = std::min(cmd, signal);
          double over = -1.0;
          const auto & pp = nero_probe_param();
          if (pp.a_y > 0.0) {
            // seen target-lane cars (not ego's own follower): a moving one behind that could not stop comfortably before ego, or
            // one alongside / just ahead -> no probe (the hug's own pull-back handles it)
            bool probe_safe = true;
            const auto in_cur = [&](const auto & obj) {
              return std::any_of(cur_lanes.begin(), cur_lanes.end(), [&](const auto & ll) {
                return lanelet::utils::isInLanelet(obj.initial_pose, ll);
              });
            };
            for (const auto & obj : filtered_objects_.target_lane_trailing) {
              const double v = std::max(0.0, obj.initial_twist.linear.x);
              if (v < 0.5 || in_cur(obj)) continue;
              const double s_obj = lanelet::utils::getArcCoordinates(tgt_lanes, obj.initial_pose).length;
              const double gap = s_ego_t - vi.rear_overhang_m - (s_obj + 0.5 * obj.shape.dimensions.x);
              if (gap < v * inch_react + v * v / (2.0 * inch_decel) + 2.0) probe_safe = false;
            }
            for (const auto & obj : filtered_objects_.target_lane_leading.moving) {
              const double s_obj = lanelet::utils::getArcCoordinates(tgt_lanes, obj.initial_pose).length;
              if (s_obj - 0.5 * obj.shape.dimensions.x < s_ego_t + vi.max_longitudinal_offset_m + 1.0) probe_safe = false;
            }
            const double v_e = std::max(0.0, getEgoVelocity());
            const double T =
              (it->second.view - 0.78) / std::max(it->second.v_h - v_e, 0.5) - pp.t_lat - pp.t_clear;
            over = T > 0.0 ? std::min(pp.max_over, pp.a_y / 6.0 * T * T - 0.1) : -1.0;
            if (probe_safe && over > 0.0) {
              cmd = std::max(signal, room - 0.5 * vi.vehicle_width_m + over);
            }
            if (!probe_safe) over = -2.0;
          }
          if (nero_lc_debug_every("sight_lean", 500)) {
            RCLCPP_INFO(
              logger_, "[NERO_LC_SIGHT] lean: view %.1f m < need %.1f m, %s to %.2f m (ego at %.2f m, room %.2f%s)%s%s",
              it->second.view, it->second.need, over > 0.0 ? "probe" : "hug", cmd, ego_lat, room,
              over > 0.0 ? ", body over the line" : (over < -1.5 ? ", a seen car: no probe" : ""),
              it->second.blocker.empty() ? "" : ", hidden by ", it->second.blocker.c_str());
          }
        }
      }
      // NERO_LC_WAIT_STEADY=2: the held lean overrides the hug / INCH_CLEAR / sight-lean command above
      bool held_lean = false;
      bool held_taken = false;  // the lean is held now (not given back / not yet taken)
      // NERO_LC_LEAN_ANCHOR: the outward ramp as anchored (arc from ego to its start along the path, <= 0; its length; from / to)
      bool anc_on = false;
      double anc_s0 = 0.0, anc_len = 8.0, anc_lat0 = 0.0, anc_cmd = 0.0;
      double held_gap = inch_signal_gap;  // NERO_LC_SIGHT_PEEK: the body's margin inside the line while peeking
      if (wait_steady == 2) {
        struct HeldLean
        {
          bool taken{false};
          bool peek{false};     // NERO_LC_SIGHT_PEEK: taken while the view was short (own follower)
          bool carried{false};  // NERO_LC_LEAN_CARRY: taken over from the previous instance at creation
          bool rewait{false};   // NERO_LC_LEAN_CARRY <s>,2: created within <s> s of a wait of the same direction (lean or not)
          std::chrono::steady_clock::time_point last{};
          std::chrono::steady_clock::time_point release_until{};
          bool anc{false};  // NERO_LC_LEAN_ANCHOR: the ramp's start (map point), ego's lateral place there, its level and length
          double anc_x{0.0}, anc_y{0.0}, anc_lat0{0.0}, anc_cmd{0.0}, anc_len{8.0};
        };
        static std::unordered_map<const NormalLaneChange *, HeldLean> held_leans;
        auto & hl = held_leans[this];
        const auto now_h = std::chrono::steady_clock::now();
        // NERO_LC_LEAN_CARRY=<s> (lcfinish-2 2026-12-01, QUEUE LCLATE-1129; sim S5 1130-234516 64.75-65.98 s): planner_manager re-creates a
        // waiting lane change whenever another module is approved (stock clearCandidateModules(), here static avoidance approving a 0.10 m
        // shift 48 m ahead); the new instance had no held lean and, its sight state not yet built, read the lane behind as unseen ->
        // `lane centre kept` -> the reference path stepped 0.72 m back to the centre in one cycle -> a short trajectory -> planned -2.65,
        // acc -2.6 (a hard row and an out-and-back). With the switch a lean held by the previous instance of the same direction within the
        // last <s> s is continued by the new one (the world did not change, only the module's bookkeeping); the give-back rule below
        // (a car closing behind without a yield within ~3 s) still releases it. Unset = the car.
        static const double lean_carry_s = [] {
          const char * e = std::getenv("NERO_LC_LEAN_CARRY");
          return e != nullptr ? std::atof(e) : -1.0;
        }();
        // NERO_LC_LEAN_CARRY=<s>,1 (lc2check 2026-12-01, QUEUE LCLEANCONT-1201; sim S5 1201-222652 58.70 s, research log NERO_BPP_DEBUG_PM):
        // the re-created instance carried the lean (`inch ... cmd 0.95 ... ego_lat 0.82`) but its FIRST run returned the previous module's
        // path: a new module is still IDLE then and LaneChangeInterface::plan() returns getPreviousModuleOutput() for IDLE (upstream's
        // "plan() ... can be called in the IDLE state. TODO"), 0.82 m from the leaning robot for one cycle -> the trajectory jumps and back
        // -> a factor-less brake. With the 2nd field = 1 that first IDLE cycle returns the instance's waiting output (the carried lean),
        // as the next cycle does. Unset / 0 = lcfinish-2's carry alone.
        static const bool lean_carry_first = [] {
          const char * e = std::getenv("NERO_LC_LEAN_CARRY");
          double a = -1.0;
          int f = 0;
          if (e != nullptr) std::sscanf(e, "%lf,%d", &a, &f);
          return a > 0.0 && (f == 1 || f == 2);
        }();
        // NERO_LC_LEAN_CARRY=<s>,2 (lczone 2026-12-02, LCLEANCONT-1201's known limit; sim S5 1201-225410 112.13 s, 225839): with
        // NERO_BPP_LEAN_CHAIN the waiting change also stays a candidate on static avoidance's waiting output when it holds NO lean (the robot
        // 0.13-0.24 m off the lane centre near the U-turn queue, its waiting path starting where the robot is); when static avoidance stops
        // requesting, the change is re-created and its first IDLE cycle returned the previous module's path (the lane centre): a one-cycle
        // 0.13-0.23 m step. Limiting the chain to a held lean would not remove it (stock returns static avoidance's lane-centre output in the
        // displacing cycle and the next). With 2 the first IDLE cycle of an instance re-created within <s> s of the last wait of the same
        // direction returns its waiting output too, lean or not (as field 1 does for a carried lean). 1 = lc2check's carried lean only.
        static const bool lean_carry_wait = [] {
          const char * e = std::getenv("NERO_LC_LEAN_CARRY");
          double a = -1.0;
          int f = 0;
          if (e != nullptr) std::sscanf(e, "%lf,%d", &a, &f);
          return a > 0.0 && f == 2;
        }();
        auto & lean_first = nero_lean_first_map()[this];
        lean_first = false;
        const int dir_i = direction_ == Direction::LEFT ? 0 : 1;
        const auto held_dir_last = nero_lean_held_last(dir_i);
        const auto wait_dir_last = nero_wait_last(dir_i);
        bool hl_new = false;  // KRUTURN-1209 (ku3)
        if (now_h - hl.last > std::chrono::milliseconds(500)) {  // a new wait (module re-created / paused)
          hl = HeldLean{};
          hl_new = true;
          // NERO_LC_LEAN_CARRY <s>,2: a re-creation of a wait of the same direction (lean or not)
          hl.rewait = lean_carry_wait && wait_dir_last.time_since_epoch().count() != 0 &&
                      now_h - wait_dir_last < std::chrono::duration<double>(lean_carry_s);
          if (
            lean_carry_s > 0.0 && held_dir_last.time_since_epoch().count() != 0 &&
            now_h - held_dir_last < std::chrono::duration<double>(lean_carry_s)) {
            hl.taken = true;
            hl.carried = true;
            // NERO_LC_SIGHT_PEEK: a carried lean starts at the peek level; the cycle the new instance sees the lane it goes to the hug
            // level (a carried peek must not step 0.15 m deeper while the view is still short)
            hl.peek = nero_sight_peek_inside() > 0.0;
            RCLCPP_INFO(
              logger_, "[NERO_LC_LEAN_CARRY] %s held lean carried into the re-created lane change (held %.2f s ago)%s",
              direction_ == Direction::LEFT ? "L" : "R",
              std::chrono::duration<double>(now_h - held_dir_last).count(),
              lean_carry_first ? "; its first (IDLE) cycle outputs it too" : "");
          }
        }
        hl.last = now_h;
        nero_wait_last(dir_i) = now_h;  // NERO_LC_LEAN_CARRY <s>,2
        // the lane behind must be SEEN now: a fresh, not-lacking sight verdict (sim c07 hid3 1130-003248: the lean was taken between two
        // short-view cycles, the stale / missing state read as "seen")
        const auto its = nero_sight_state().find(this);
        const bool sight_on = nero_sight_param().v_min > 0.0;
        const bool view_short =
          sight_on && (its == nero_sight_state().end() || its->second.lacking ||
                       now_h - its->second.last > std::chrono::milliseconds(300) || now_h - its->second.lack_last < std::chrono::seconds(2));
        // KRUTURN ku5 (NERO_LC_KR_UTURN 6th field <far>, kruturn/DESIGN.md section 9; run 1209-222528 33.19 s): a lanelet arc
        // coordinate clamps at the start of the target lanes, and after a junction those start at the junction's end, a few metres
        // behind the robot: every listed car farther back read as standing at that start (a 40 km/h car 52 m behind, at the map's
        // edge two lanes over, read 8 m behind: "closing ... within 3 s of ego", the lean of 31.29 s given back). In the window a
        // car at that start is placed where the module's own distance along the robot's lanes has it. Unset / <far> 0: the arc
        // coordinate as it is.
        const bool kru_far = kr_lean && nero_kr::kru_param().on && nero_kr::kru_param().far && (nero_kru_waiting() || nero_kru_pending());
        const auto arc_tgt = [&](const auto & obj) {
          double so = lanelet::utils::getArcCoordinates(tgt_lanes, obj.initial_pose).length;
          if (kru_far && so < 0.5) {
            const double so_far = s_ego_t + obj.dist_from_ego;
            static auto last_log = std::chrono::steady_clock::time_point{};
            if (so_far < so - 5.0 && now_h - last_log > std::chrono::seconds(1)) {
              last_log = now_h;
              RCLCPP_INFO(
                logger_,
                "[NERO_LC_KR_UTURN] far: %s is %.1f m behind the robot along its lanes, behind the start of the target lanes (%.1f m "
                "behind the robot, where the arc coordinate has it): the held lean's beside / closing rules take %.1f m",
                autoware_utils::to_hex_string(obj.uuid).substr(0, 8).c_str(), -obj.dist_from_ego, s_ego_t - so, -obj.dist_from_ego);
            }
            so = std::min(so, so_far);
          }
          return so;
        };
        std::string beside_id;
        const double near_rear = s_ego_t - vi.rear_overhang_m - 8.0;
        // ahead too: a car up to 8 m ahead of the nose is (or soon is) beside a leaning robot (sim stress alongside 1129-231430: a slow
        // passer 1.5 m ahead of the nose when the lean started, then 1.03 m from the leaning robot)
        const double near_front = s_ego_t + vi.max_longitudinal_offset_m + 8.0;
        const auto check_beside = [&](const auto & objs) {
          for (const auto & obj : objs) {
            const double so = arc_tgt(obj);
            if (so + 0.5 * obj.shape.dimensions.x > near_rear && so - 0.5 * obj.shape.dimensions.x < near_front) {
              beside_id = autoware_utils::to_hex_string(obj.uuid).substr(0, 8);
              return;
            }
          }
        };
        check_beside(filtered_objects_.target_lane_trailing);
        if (beside_id.empty()) check_beside(filtered_objects_.target_lane_leading.moving);
        if (beside_id.empty()) check_beside(filtered_objects_.target_lane_leading.stopped);
        // a car behind in the target lane that is still closing on ego (not yielding): inside its priority window (speed x 3 s + 5 m) the
        // lean is not started; within ~3 s of reaching ego (gap < closing speed x 3 s + 2 m) a held lean is given up smoothly (a real
        // hazard: sim c07 hid3 1130-001309, the lean taken with the hidden car 31 m back closing at 4.7 m/s, which then passed 0.55 m
        // from the leaning robot; the car's build: 1.32 m); not re-taken for 2 s
        std::string closing_id;
        bool closing_near = false;
        const bool hl_taken_in = hl.taken;  // KRUTURN-1209 (ku3): the lean as this cycle found it
        for (const auto & obj : filtered_objects_.target_lane_trailing) {
          const double v = std::max(0.0, obj.initial_twist.linear.x);
          if (v < 1.0) continue;
          if (std::any_of(cur_lanes.begin(), cur_lanes.end(), [&](const auto & ll) {
                return lanelet::utils::isInLanelet(obj.initial_pose, ll);
              })) {
            continue;  // ego's own follower
          }
          const double v_rel = v - std::max(0.0, common_data_ptr_->get_ego_speed());
          if (v_rel < 0.3) continue;  // not closing: yielding or slower
          const double so = arc_tgt(obj);
          const double gap = s_ego_t - vi.rear_overhang_m - (so + 0.5 * obj.shape.dimensions.x);
          // NERO_LC_BUSY_CLEAR 2nd field: in the busy extension's early part the window is <s> s (nero_busy_window_s)
          if (gap < v * std::max(3.0, nero_busy_window_s(this)) + 5.0) closing_id = autoware_utils::to_hex_string(obj.uuid).substr(0, 8);
          if (gap < v_rel * 3.0 + 2.0) closing_near = true;
        }
        if (hl.taken && closing_near) {
          hl.taken = false;
          hl.release_until = now_h + std::chrono::seconds(2);
          RCLCPP_INFO(
            logger_, "[NERO_LC_WAIT_STEADY] %s lean given back smoothly: %s closing without a yield, within 3 s of ego",
            direction_ == Direction::LEFT ? "L" : "R", closing_id.c_str());
        }
        if (!hl.taken && now_h < hl.release_until) closing_id = closing_id.empty() ? "(just released)" : closing_id;
        // keepright-3: the keep-right drift follows the rear view gate cycle by cycle (a block latches the give-back until the
        // waiting change is cancelled: nero_kr_cancel_ready)
        bool kr_block = false;
        bool kru_wait = false;  // KRUTURN-1209: a lamp-first wait (lamp on, the lean after the gate's steady time)
        bool kru_junction = false;  // ku4: the lean waits for the junction ahead (log)
        if (kr_lean) {
          auto & ks = nero_kr::state(this);
          if (now_h - ks.last > std::chrono::milliseconds(500)) {
            ks = nero_kr::State{};  // a new wait
            ks.taken_since = now_h;
          }
          ks.kr = true;
          // this cycle's verdict refuses / releases the lean; the latch (returning) is set by nero_kr_cancel_ready, which only a
          // requested (candidate) instance is asked (this block also runs for the idle instance the manager keeps)
          // KRVIEW-1210 (13th field): a lean that is out is not given back for a rear view (meter) block younger than <view hold s>
          const auto gw = nero_kr_gate_why_lean(hl.taken);
          kr_block = ks.returning || !gw.empty();
          // KRUTURN-1209 (R3): in a lamp-first wait the lean is STARTED only after the full gate passed <steady s> (no junction
          // before the lean and the crossing, no slower car coming up; after a given-back lean also the request margin): the request
          // itself did not wait for that. A taken lean is kept / given back by this cycle's verdict as before; the lamp stays on.
          // ku2: the same for the whole open window (nero_kru_pending), so the idle instance the manager keeps cannot hold a lean
          // "taken" on a bare pass (ku1: it did, and the lamp-first request then leaned in its first cycle, junction or not).
          const bool kru_stand = nero_kru_waiting();
          kru_wait = kru_stand || nero_kru_pending();
          // ku3: a re-created instance that goes on with a standing wait outputs its waiting path (the lamp) from its first (IDLE)
          // cycle, as NERO_LC_LEAN_CARRY <s>,2 does for any re-created wait (needs NERO_LC_LEAN_CARRY's 2nd field >= 1: the car)
          if (kru_stand && hl_new) hl.rewait = true;
          if (kru_wait && !hl.taken) {
            const auto & ki = nero_kr::kru_inst(this);
            const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
            const double now_o = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
            // ku3: after a given-back lean of this wait (the gate's or the closing car's) the next one needs the gate passing
            // <lean s> without a break, or the request margin now (ku1 / ku2: the margin only, set by the gate's give-back alone:
            // with a 34 m view at 5.6 m/s, 32.0 < 30.6 + 2, one passing car ended the change for this U-turn)
            const auto & kpa = nero_kr::param();
            const bool again = nero_kr::kru().gave_back && ks.view < ks.need + kpa.req_margin;
            // ku5: no wait stands and the next request comes with the lean (Kru::late): not before that request's own time (the idle
            // instance the manager keeps logged "lean taken" 2 s before the request and its lamp)
            const bool late_idle = !kru_stand && nero_kr::kru().late;
            const double steady_need = (again || late_idle) ? std::max(kpa.steady_s, kpa.lean_s) : kpa.steady_s;
            if (!(ki.last == now_o && ki.pass_since >= 0.0 && now_o - ki.pass_since >= steady_need)) kr_block = true;
            // ku4: and no junction before the lean and the crossing, this cycle (keepright-4's reg_soon; the junction test below)
            if (ks.reg_soon_d >= 0.0) kr_block = true;
          }
          // the wait's given-back lean (ku3) is the gate's or the closing car's, not the junction's / the wait's end (below)
          if (kru_stand && hl_taken_in && (kr_block || !hl.taken)) nero_kr::kru().gave_back = true;
          // ku4 (kruturn/DESIGN.md section 9; run 1209-221526: the 2nd lean taken 47 m before a junction, no candidate from 26 m,
          // held on, dropped at once at 15.9 m: path jump 0.82 m, command -2.28): the junction test. A lean is started only while
          // lean + crossing + <fit s> still fit before the next regulatory element (ks.fit_ok, this cycle's, nero_kr_gate_why), and
          // a held lean is given back by its ramp the first cycle the rest of the lean + the shortest change the search can build
          // + 0.5 s no longer fit. Unset (12th gate field 0, NERO_LC_KR_UTURN off): fit_on false.
          const bool fit_on = nero_kr_fit_on();
          std::string fit_why;
          if (fit_on && !kr_block && hl.taken) {
            const double keep_s = std::min(0.5, nero_kr::kru_param().fit_s);
            const auto fit = nero_kr_fit(keep_s, false);
            if (!fit.ok) {
              char fb[200];
              std::snprintf(
                fb, sizeof(fb),
                "no crossing can be built before the junction %.1f m ahead any more (lean %.1f + crossing %.1f + %.1f s = %.1f m)",
                fit.to_reg, fit.lean, fit.cross, keep_s, fit.need);
              fit_why = fb;
              kr_block = true;
            }
          } else if (fit_on && !kr_block && !hl.taken && !ks.fit_ok) {
            kr_block = true;  // no lean that cannot become a crossing before the junction (ks.fit_ok: this cycle's, nero_kr_gate_why)
            kru_junction = true;
          }
          // kept while that lean is out (nero_kr_cancel_ready latches it: a returning drift). ku5: not past the robot's return to
          // the lane centre (ku4 kept it until the next lean, also in the idle instance the manager keeps, whose lean the robot
          // never drove: its later request was cancelled for it at once). Never set when the junction test is off.
          if (!fit_why.empty()) {
            ks.fit_why = fit_why;
          } else if (!ks.fit_why.empty() && ego_lat < 0.1) {
            ks.fit_why.clear();
          }
          // ku4: a wait that is ending (nero_kr_cancel_ready latched why) gives its lean back by the ramp, the lamp stays on
          const bool kru_end = kru_stand && !nero_kr::kru().end_why.empty();
          if (kru_end) kr_block = true;
          // ku2: a lean is not carried into a junction. A standing lamp-first request is not cancelled near a regulatory element
          // (interface.cpp), so its held lean is given back there (the held lean's own ramp, the lamp stays on); it does not count
          // as the wait's given-back lean (that is the gate's). ku4: the junction test gives it back earlier; this stays behind it.
          const bool kru_reg = kru_stand && hl.taken && !kr_block && is_near_regulatory_element();
          if (kru_reg) kr_block = true;
          if (kr_block && hl.taken) {
            hl.taken = false;
            hl.carried = false;
            RCLCPP_INFO(
              logger_, "[NERO_LC_KEEP_RIGHT_GATE] R drift given back: %s; robot %.2f m toward the line",
              !gw.empty() ? gw.c_str()
                          : (!fit_why.empty()
                               ? fit_why.c_str()
                               : (kru_end ? ("KR_UTURN: the wait ends (" + nero_kr::kru().end_why + ")").c_str()
                                          : (kru_reg ? "KR_UTURN: a junction / crosswalk / traffic light within the prepare length"
                                                     : "the change is being cancelled"))),
              ego_lat);
          }
        }
        // NERO_LC_SIGHT_PEEK: the view is short NOW and what ends it is ego's own follower (a fresh verdict)
        const double peek_inside = nero_sight_peek_inside();
        const bool peek_ok = peek_inside > 0.0 && sight_on && its != nero_sight_state().end() && its->second.lacking &&
                             its->second.blocker_own && now_h - its->second.last <= std::chrono::milliseconds(300);
        const double peek_level = std::min(signal, std::max(0.0, room - 0.5 * vi.vehicle_width_m - peek_inside));
        if (
          !hl.taken && !kr_block && (!view_short || peek_ok) && beside_id.empty() && closing_id.empty() &&
          !nero_busy_lamp_off()) {
          hl.taken = true;
          hl.peek = view_short;
          if (hl.peek) {
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_SIGHT_PEEK] %s peek lean taken to %.2f m (body %.2f m inside the line): view %.1f m < need %.1f m, hidden by "
              "ego's own follower %s",
              direction_ == Direction::LEFT ? "L" : "R", peek_level, room - 0.5 * vi.vehicle_width_m - peek_level,
              its->second.view, its->second.need, its->second.blocker.c_str());
          } else {
            RCLCPP_INFO(
              logger_, "[NERO_LC_WAIT_STEADY] %s lean taken to %.2f m (body %.2f m inside the line), held until the crossing",
              direction_ == Direction::LEFT ? "L" : "R", signal, room - 0.5 * vi.vehicle_width_m - signal);
          }
        }
        if (hl.taken && hl.peek && !view_short) {
          hl.peek = false;  // the lane behind is seen: the held lean goes to the hug level
          RCLCPP_INFO(
            logger_, "[NERO_LC_SIGHT_PEEK] %s the lane behind is seen (view %.1f m): the lean goes to the hug level %.2f m",
            direction_ == Direction::LEFT ? "L" : "R", its != nero_sight_state().end() ? its->second.view : -1.0, signal);
        }
        if (!hl.taken) hl.peek = false;
        if (hl.taken && hl.peek && nero_lc_debug_every("sight_peek", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_SIGHT_PEEK] %s peek held at %.2f m (ego at %.2f m): view %.1f m < need %.1f m%s%s",
            direction_ == Direction::LEFT ? "L" : "R", peek_level, ego_lat,
            its != nero_sight_state().end() ? its->second.view : -1.0, its != nero_sight_state().end() ? its->second.need : -1.0,
            its != nero_sight_state().end() && !its->second.blocker.empty() ? ", hidden by " : "",
            its != nero_sight_state().end() ? its->second.blocker.c_str() : "");
        }
        if (kr_lean) {
          auto & ks = nero_kr::state(this);
          if (hl.taken && !ks.taken) ks.taken_since = now_h;
          if (hl.taken && !ks.fit_why.empty()) ks.fit_why.clear();  // ku4 (never set when the junction test is off)
          ks.taken = hl.taken;
          ks.ego_lat = ego_lat;
          ks.signal = signal;
          ks.last = now_h;
        }
        if (!hl.taken && nero_lc_debug_every("held_lean_wait", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_WAIT_STEADY] %s lane centre kept: %s", direction_ == Direction::LEFT ? "L" : "R",
            kr_block ? (kru_junction ? "the lean + the crossing do not fit before the junction ahead"
                                     : kru_wait ? "KR_UTURN lamp first: the lean waits for the gate" : "the keep-right drift is given back")
                     : view_short ? "the lane behind is not seen far enough"
                       : (!beside_id.empty() ? ("a car beside / in the blind spot: " + beside_id).c_str()
                                             : ("a car closing behind without a yield: " + closing_id).c_str()));
        }
        cmd = hl.taken ? (hl.peek ? peek_level : signal) : 0.0;
        // NERO_LC_LEAN_ANCHOR: one outward ramp anchored where the lean (or its new level) was taken
        if (nero_lean_anchor() && hl.taken && cmd > ego_lat + 0.02) {
          const auto ramp_len = [&](const double from) {
            // NERO_LC_SIGHT_PEEK_ROOM: a slow robot takes its lean at up to <deg> so it fits the kept room
            const bool slow_pr = nero_peek_room_param().room > 0.0 && std::abs(common_data_ptr_->get_ego_speed()) < 1.5;
            const double deg = slow_pr ? std::max(nero_held_lean_deg(), nero_peek_room_param().deg) : nero_held_lean_deg();
            return std::max(slow_pr ? 3.0 : 8.0, 1.5 * std::abs(cmd - from) / std::tan(deg * M_PI / 180.0));
          };
          const auto profile = [&](const double s, const double lat0, const double c, const double len) {
            const double x = std::clamp(s / len, 0.0, 1.0);
            return lat0 + (c - lat0) * x * x * (3.0 - 2.0 * x);
          };
          const char * why = nullptr;
          double s_ego_in = 0.0;  // ego's arc from the anchor along the path
          if (!hl.anc) {
            why = "taken";
          } else if (std::abs(cmd - hl.anc_cmd) > 0.05) {
            why = "new level";
          } else {
            geometry_msgs::msg::Point ap;
            ap.x = hl.anc_x;
            ap.y = hl.anc_y;
            s_ego_in = -autoware::motion_utils::calcSignedArcLength(path.points, ego_pose.position, ap);
            if (s_ego_in < -0.5 || s_ego_in > hl.anc_len + 50.0) {
              why = "off the path";
            } else if (profile(s_ego_in, hl.anc_lat0, hl.anc_cmd, hl.anc_len) - ego_lat > 0.3) {
              why = "robot behind the ramp";
            }
          }
          if (why != nullptr) {
            hl.anc = true;
            hl.anc_x = ego_pose.position.x;
            hl.anc_y = ego_pose.position.y;
            hl.anc_lat0 = ego_lat;
            hl.anc_cmd = cmd;
            hl.anc_len = ramp_len(ego_lat);
            s_ego_in = 0.0;
            if (nero_lc_debug_every(std::string("lean_anchor_") + why, 1000)) {
              RCLCPP_INFO(
                logger_, "[NERO_LC_LEAN_ANCHOR] %s ramp anchored (%s): %.2f -> %.2f m over %.1f m (%.1f deg), v %.2f m/s",
                direction_ == Direction::LEFT ? "L" : "R", why, ego_lat, cmd, hl.anc_len, nero_held_lean_deg(),
                std::abs(common_data_ptr_->get_ego_speed()));
            }
          }
          anc_on = true;
          anc_s0 = -s_ego_in;
          anc_len = hl.anc_len;
          anc_lat0 = hl.anc_lat0;
          anc_cmd = hl.anc_cmd;
          if (nero_lc_debug_every("lean_anchor", 1000)) {
            RCLCPP_INFO(
              logger_, "[NERO_LC_LEAN_ANCHOR] %s on the ramp %.1f of %.1f m: path at the robot %.2f m, ego at %.2f m -> %.2f m",
              direction_ == Direction::LEFT ? "L" : "R", s_ego_in, anc_len, profile(s_ego_in, anc_lat0, anc_cmd, anc_len), ego_lat,
              anc_cmd);
          }
        } else if (nero_lean_anchor() && hl.anc && (!hl.taken || cmd <= ego_lat + 0.02)) {
          hl.anc = false;  // given back, or the lean is there: the anchor ends
        }
        // NERO_LC_SIGHT_PEEK_ROOM: keep the room the peek needs before the waiting stop while ego's own follower is close behind
        // and the lean is not there yet. The view only turns short once the follower has closed up behind a slowing robot, i.e. at
        // its stop (g17 1213-194516: first short at 141.1 s, v 0.4 m/s, stop 0.5 m ahead), so the trigger is the follower itself.
        if (
          nero_peek_room_param().room > 0.0 && nero_lean_anchor() && peek_inside > 0.0 && sight_on && std::isfinite(s_stop) &&
          std::abs(s_stop) < 1.0e6) {  // a change with a waiting stop ahead (none = -DBL_MAX)
          auto & pr = nero_peek_room_map()[this];
          if (pr.last.time_since_epoch().count() != 0 && now_h - pr.last > std::chrono::seconds(1)) pr = NeroPeekRoom{};  // a new wait
          const double rm = nero_peek_room_param().room;
          const double v_now = std::abs(common_data_ptr_->get_ego_speed());
          const bool fresh = its != nero_sight_state().end() && now_h - its->second.last <= std::chrono::milliseconds(300);
          const double own_d = fresh ? its->second.own_behind : -1.0;
          if (own_d > 0.0 && own_d < (pr.want ? 35.0 : 30.0)) pr.short_last = now_h;  // an own follower within 30 m (kept to 35 m)
          const bool own_recent = pr.short_last.time_since_epoch().count() != 0 && now_h - pr.short_last < std::chrono::seconds(2);
          const bool lean_there = ego_lat >= peek_level - 0.15;
          // the robot stands at the kept stop with the lean (or peek) taken: release, it creeps the room with the lean
          const bool at_kept = pr.want && hl.taken && v_now < 0.3 && s_stop - rm < 1.5;
          const bool want = own_recent && !lean_there && !at_kept && !pr.entered;
          if (want && !pr.want) {
            if (s_stop - rm > 0.5 * v_now * v_now / 0.8 + 0.5) {
              pr.want = true;
              RCLCPP_INFO(
                logger_,
                "[NERO_LC_SIGHT_PEEK_ROOM] %s the waiting stop is kept %.1f m earlier (%.1f m ahead -> %.1f m) for the peek: own "
                "follower %s %.1f m behind, the lean not there (ego at %.2f of %.2f m, %s)",
                direction_ == Direction::LEFT ? "L" : "R", rm, s_stop, s_stop - rm,
                its != nero_sight_state().end() ? its->second.own_id.c_str() : "?", own_d, ego_lat, peek_level,
                hl.taken ? "taken" : (!beside_id.empty() ? ("a car beside " + beside_id).c_str()
                                                         : (!closing_id.empty() ? ("a car closing " + closing_id).c_str() : "not taken")));
            } else {
              pr.entered = true;
              RCLCPP_INFO(
                logger_, "[NERO_LC_SIGHT_PEEK_ROOM] %s no room left to keep: waiting stop %.1f m ahead at %.2f m/s (own follower %.1f m)",
                direction_ == Direction::LEFT ? "L" : "R", s_stop, v_now, own_d);
            }
          } else if (!want && pr.want) {
            pr.want = false;
            pr.entered = at_kept;  // after the creep it is not kept again by this wait; otherwise it may come back
            if (at_kept && nero_lean_anchor()) hl.anc = false;  // the creep re-anchors the ramp at the slow angle from here
            RCLCPP_INFO(
              logger_, "[NERO_LC_SIGHT_PEEK_ROOM] %s released (%s): the waiting stop goes back to %.1f m ahead",
              direction_ == Direction::LEFT ? "L" : "R",
              at_kept ? (hl.peek ? "standing at the kept stop, the peek is taken" : "standing at the kept stop, the lean is taken")
                      : (lean_there ? "the lean is there" : "no own follower within 35 m"),
              s_stop);
          }
          pr.last = now_h;
        }
        if (hl.taken && hl.peek) held_gap = std::max(inch_signal_gap, peek_inside);
        pulling = false;
        sight_lean = false;
        held_lean = true;
        held_taken = hl.taken;
        lean_first = lean_carry_first && ((hl.carried && hl.taken) || hl.rewait);
      }
      held = cmd;
      // NERO_LC_INCH_BACK_STAND=<v m/s> (mainlane-20 2026-11-16, Fable research/b3/FABLE_YAWLOCK.md): a STANDING robot cannot drive the pull-back;
      // the return bend from its lateral place to the hug level (inch_back_len ahead of it) then stays in front of it, every frenet candidate's
      // prepare segment is cut from it and its joint with the lane-changing part fails the stock 10 deg yaw test: 15 Nov B3 replayed on the
      // ready set (sim 1116-131858) stood 0.37 m out after a cancel mid-move and rejected 27 of 27 candidates for 23 s ("Excessive yaw
      // difference 10.20"), o04 1111-100459 the same (11.73). Below <v> while pulling back the inched path keeps the robot's lateral place
      // (no ramp); held / pulling / cmd are unchanged, so the pull-back resumes the moment the robot rolls. Unset = the car.
      static const double inch_back_stand = [] {
        const char * v = std::getenv("NERO_LC_INCH_BACK_STAND");
        const double x = (v != nullptr && *v != '\0') ? std::atof(v) : -1.0;
        if (x > 0.0) {
          RCLCPP_INFO(
            rclcpp::get_logger("lane_change"),
            "[NERO_LC_INCH_BACK_STAND] on: below %.2f m/s a pull-back keeps the robot's lateral place (no return bend in front of a "
            "standing robot)", x);
        }
        return x;
      }();
      const bool back_stand =
        pulling && inch_back_stand > 0.0 && std::abs(common_data_ptr_->get_ego_speed()) < inch_back_stand;
      double s_a = std::max(0.0, s_stop - inch_ramp);
      double s_b = std::max(s_a + 0.5 * inch_ramp, s_stop);
      if (pulling) {
        s_a = 0.0;
        s_b = inch_back_len;
        if (nero_probe_param().a_y > 0.0 && ego_lat > signal + 0.05) {
          // NERO_LC_SIGHT_PROBE: back from over the line at <= a_y lateral (v_e x sqrt(6 (e + 0.1) / a_y))
          const double e_back = ego_lat - signal;
          s_b = std::max(
            inch_back_len, std::abs(common_data_ptr_->get_ego_speed()) * std::sqrt(6.0 * (e_back + 0.1) / nero_probe_param().a_y));
        }
      } else if (held_lean) {
        // NERO_LC_WAIT_STEADY=2: from where the robot is to the held lean, the smoothstep's peak slope (1.5 x mean) at most <deg>
        static const double held_deg = [] {
          const char * e = std::getenv("NERO_LC_WAIT_STEADY_DEG");
          const double d = (e != nullptr && *e != '\0') ? std::atof(e) : 3.0;
          return std::clamp(d, 0.5, 10.0);
        }();
        s_a = 0.0;
        s_b = std::max(8.0, 1.5 * std::abs(cmd - ego_lat) / std::tan(held_deg * M_PI / 180.0));
      } else if (sight_lean) {
        s_a = 0.0;
        s_b = std::max(8.0, 2.0 * std::abs(common_data_ptr_->get_ego_speed()));
      }
      // NERO_LC_GIVEUP stage A: the held change near its give-up point brings the lean back to the lane centre (smooth give-up)
      {
        const auto & gsr = nero_giveup_state();
        const auto st = getRouteHeader().stamp;
        if (
          nero_giveup_param().margin >= 0.0 && !cur_lanes.empty() && gsr.ret_lane == cur_lanes.back().id() &&
          gsr.ret_sec == st.sec && gsr.ret_nanosec == st.nanosec && !back_stand) {
          held_lean = false;  // NERO_LC_WAIT_STEADY=2: the give-up's return is not held
          cmd = 0.0;
          held = 0.0;
          s_a = 0.0;
          s_b = gsr.ret_len;
        }
      }
      // NERO_LC_LEAN_CARRY: remember the held lean (not a give-up's return) for a re-created instance of the same direction
      if (held_lean && held_taken) nero_lean_held_last(direction_ == Direction::LEFT ? 0 : 1) = std::chrono::steady_clock::now();
      // NERO_LC_BUSY_OWN (3): a lean being given back (NERO_LC_WAIT_STEADY "lean given back smoothly": the ramp to the centre takes
      // ~4 s) is still out; the busy extension is kept until it is back within 0.2 m (sim S5 z11 1202-205119: given back at 49.33 s
      // for e64d06 closing without a yield, 0.4 s later the commit zone's recheck cancelled the waiting change: a 0.87 m drop, -3.1)
      if (nero_busy_own().on && held_lean && (held_taken || ego_lat > 0.2)) {
        nero_lean_out_last(direction_ == Direction::LEFT ? 0 : 1) = std::chrono::steady_clock::now();
      }
      // NERO_LC_WAIT_STEADY=2: the held lean keeps the body NERO_LC_INCH_SIGNAL_GAP inside the line at EVERY point (the reference path may
      // already be shifted toward the target lane by an earlier module: sim S5b 1129-225658, static_obstacle_avoidance's 0.90 m shift for
      // parked fragments + the 0.92 m lean = 1.6 m, the body over the line), measured from that point to the target-side bound
      std::vector<lanelet::BasicLineString2d> held_bounds;
      if (held_lean) {
        for (const auto & lane : cur_lanes) {
          held_bounds.push_back(
            lanelet::utils::to2D((direction_ == Direction::LEFT) ? lane.leftBound() : lane.rightBound()).basicLineString());
        }
      }
      double held_room_ego = room;
      const auto held_cap = [&](const geometry_msgs::msg::Point & q) {
        double r = std::numeric_limits<double>::max();
        for (const auto & b : held_bounds) {
          r = std::min(r, static_cast<double>(boost::geometry::distance(lanelet::BasicPoint2d(q.x, q.y), b)));
        }
        return std::max(0.0, r - 0.5 * vi.vehicle_width_m - held_gap);
      };
      if (held_lean && ego_idx < path.points.size()) {
        held_room_ego = held_cap(path.points.at(ego_idx).point.pose.position) + 0.5 * vi.vehicle_width_m + held_gap;
      }
      NeroRawPrev * own_raw = nullptr;  // NERO_LC_BUSY_OWN: the path as it came, and the own lean ahead
      // only while this change holds a TAKEN lean, or gave one back < 2 s ago: with no lean taken ("lane centre kept") the module writes
      // just the robot's own place (ego_lat, e.g. static avoidance's shift it is driving), which BUSY_CLEAR / BUSY_TOWARD have always read
      // as part of the previous module's path (sim S5 first change at the right-lane outline ?72944,41533: READY read +0.71-0.89 m, the
      // reader without this limit +0.33-0.39 m; the first change then stood there to the end 4 of 24 vs READY 0 of 6 the same hour)
      const bool own_lean_now =
        held_lean && (held_taken || std::chrono::steady_clock::now() - nero_lean_held_last(direction_ == Direction::LEFT ? 0 : 1) <
                                      std::chrono::seconds(2));
      if (nero_busy_own().on && own_lean_now) {
        own_raw = &nero_raw_prev()[this];
        own_raw->poses.clear();
        own_raw->poses.reserve(path.points.size());
        for (const auto & pp : path.points) own_raw->poses.push_back(pp.point.pose);
        own_raw->own_max = 0.0;
      }
      double arc = 0.0;
      for (size_t i = 0; i < path.points.size(); ++i) {
        if (i > ego_idx) {
          arc += autoware_utils::calc_distance2d(path.points.at(i - 1), path.points.at(i));
        }
        double off = ego_lat;
        if (!back_stand && i > ego_idx && arc > s_a) {
          const double x = std::clamp((arc - s_a) / (s_b - s_a), 0.0, 1.0);
          off = ego_lat + (cmd - ego_lat) * x * x * (3.0 - 2.0 * x);
        }
        if (anc_on && held_lean && held_taken && !back_stand && i > ego_idx) {
          // NERO_LC_LEAN_ANCHOR: the anchored ramp (never behind ego's own place: the robot ahead of the ramp keeps its offset)
          const double x = std::clamp((arc - anc_s0) / anc_len, 0.0, 1.0);
          off = std::max(std::min(ego_lat, anc_cmd), anc_lat0 + (anc_cmd - anc_lat0) * x * x * (3.0 - 2.0 * x));
        }
        if (held_lean && i >= ego_idx) {
          // keep the body at the line's margin (the cap), and while the lean is held never plan the robot back below where it already is
          // (up to the lean level): an earlier module's shift toward the target lane (static_obstacle_avoidance passing a parked object,
          // field 29 Nov 19:37:36 `7963 ... need 1.02`) is followed by the held lean, not by a return (sim S5b 1130-000922: 1.14 -> 0.56 -> 0.92)
          const double cap_i = held_cap(path.points.at(i).point.pose.position);
          const double room_i = cap_i + 0.5 * vi.vehicle_width_m + held_gap;
          const double ref_shift_i = room - room_i;                     // the reference path's own shift toward the target here
          const double ego_total = ego_lat + (room - held_room_ego);    // ego's offset from its lane's line-relative centre
          if (held_taken) {
            const double keep_i = std::min(std::max(0.0, ego_total), cmd) - ref_shift_i;
            off = std::max(off, keep_i);
          }
          off = std::min(off, std::max(cap_i, std::min(off, ego_lat)));
        }
        if (own_raw != nullptr && i > ego_idx && arc <= nero_busy_clear_m()) own_raw->own_max = std::max(own_raw->own_max, off);
        auto & pose = path.points.at(i).point.pose;
        const double yaw = tf2::getYaw(pose.orientation);
        pose.position.x += -std::sin(yaw) * off * sgn;
        pose.position.y += std::cos(yaw) * off * sgn;
      }
      autoware::motion_utils::insertOrientation(path.points, true);
      if (nero_lc_debug_tick("inch")) {
        RCLCPP_INFO(
          logger_, "[NERO_LC] inch safe %d threat %d back %d cmd %.2f full %.2f ego_lat %.2f s_stop %.1f room %.2f%s",
          inch_safe, inch_threat, pulling, cmd, full, ego_lat, s_stop, room, back_stand ? " stand 1" : "");
      }
    } else if (is_approved) {
      inch_cmd_held.erase(this);
    }
  }

  RCLCPP_DEBUG(
    logger_, "lane_changing_length - min: %.4f, max: %.4f", transient_data.lane_changing_length.min,
    transient_data.lane_changing_length.max);
  RCLCPP_DEBUG(
    logger_, "current_dist_buffer - min: %.4f, max: %.4f", transient_data.current_dist_buffer.min,
    transient_data.current_dist_buffer.max);
  RCLCPP_DEBUG(
    logger_, "next_dist_buffer - min: %.4f, max: %.4f", transient_data.next_dist_buffer.min,
    transient_data.next_dist_buffer.max);
  RCLCPP_DEBUG(logger_, "dist_to_terminal_start: %.4f", transient_data.dist_to_terminal_start);
  RCLCPP_DEBUG(logger_, "dist_to_terminal_end: %.4f", transient_data.dist_to_terminal_end);
  RCLCPP_DEBUG(logger_, "max_prepare_length: %.4f", transient_data.max_prepare_length);
  RCLCPP_DEBUG(
    logger_, "is_ego_near_current_terminal_start: %s",
    (transient_data.is_ego_near_current_terminal_start ? "true" : "false"));
}

// NERO_LC_LEAD_BRAKE=<a_brake m/s2>[,<dv_min m/s>[,<a_max m/s2>]] (lcfinish-2 2026-11-30, QUEUE LCLEADBRAKE-1130). The safety check
// predicts every target-lane car at its current speed along its predicted path. Behind a car braking to stand at the tail of a standing
// queue that approves a change into a gap the braking then closes (sim left a4k 1130-175555 37-39 s: approved slowing behind k1
// (8d7231) under NERO_LC_LEAD_FOLLOW, `approved path unsafe (abort rss) 8d7231 rss 3.8 gap 7.7`, abort from 0.17 m, peak 0.85 m: an
// out-and-back). With the switch a target-lane vehicle AHEAD of the robot whose measured speed fell by >= dv_min (default 0.8 m/s) over
// the last >= 0.8 s at >= a_brake m/s2 is predicted braking at its measured rate (at most a_max, default 3.0) to a stand on its own
// predicted path, and standing there after (the prediction's points re-placed along the same path; time stamps unchanged). Every
// candidate and the approved path are then judged against where it will stand; NERO_LC_LEAD_FOLLOW plans behind it as a standing car at
// its stop point. Only target-lane leaders; their predicted positions only ever move back toward the robot (never away). Log
// `[NERO_LC_LEAD_BRAKE]` (NERO_LC_DEBUG, once a second per car). Unset = the car.
namespace
{
struct NeroLeadBrakeCfg
{
  bool on{false};
  double a_brake{1.0};
  double dv_min{0.8};
  double a_max{3.0};
};
const NeroLeadBrakeCfg & nero_lead_brake_cfg()
{
  static const NeroLeadBrakeCfg c = [] {
    NeroLeadBrakeCfg r;
    if (const char * e = std::getenv("NERO_LC_LEAD_BRAKE")) {
      double f[3] = {r.a_brake, r.dv_min, r.a_max};
      const int n = std::sscanf(e, "%lf,%lf,%lf", &f[0], &f[1], &f[2]);
      if (n >= 1 && f[0] > 0.0) {
        r.on = true;
        r.a_brake = f[0];
        if (n >= 2 && f[1] >= 0.0) r.dv_min = f[1];
        if (n >= 3 && f[2] >= r.a_brake) r.a_max = f[2];
      }
    }
    return r;
  }();
  return c;
}
struct NeroLeadBrakeHist
{
  std::deque<std::array<double, 2>> h;  // steady clock time, measured speed
  bool braking{false};
  double stop_from_ego{-1.0};  // its predicted stand, as dist_from_ego (valid while braking)
  double a{0.0};
};
std::unordered_map<std::string, NeroLeadBrakeHist> & nero_lead_brake_hist()
{
  static std::unordered_map<std::string, NeroLeadBrakeHist> m;
  return m;
}
// NERO_LC_LEAD_FOLLOW's view: the predicted stand of a braking target-lane leader (-1 = not braking / switch unset)
}  // namespace
bool nero_lead_queue_on();  // NERO_LC_LEAD_QUEUE (defined below)
namespace
{
double nero_lead_brake_stop_from_ego(const std::string & uid)
{
  if (!nero_lead_brake_cfg().on && !nero_lead_queue_on()) return -1.0;
  const auto & m = nero_lead_brake_hist();
  const auto it = m.find(uid);
  return (it != m.end() && it->second.braking) ? it->second.stop_from_ego : -1.0;
}
// a target-lane car's predicted paths re-placed as braking from now at a_use to a stand on the same path and standing there after
// (time stamps unchanged; positions only ever move back toward the robot). NERO_LC_LEAD_BRAKE (measured braking) and NERO_LC_LEAD_APPROVE
// (a braking that is still possible) share it.
template <class Obj>
void nero_brake_replace(Obj & o, const double v, const double a_use)
{
  const double t_stop = v / a_use;
  const double s_stop = 0.5 * v * v / a_use;
  for (auto & pp : o.predicted_paths) {
    auto & path = pp.path;
    if (path.size() < 2) continue;
    std::vector<double> S(path.size(), 0.0);
    for (size_t i = 1; i < path.size(); ++i) {
      S[i] = S[i - 1] + std::hypot(
                          path[i].pose.position.x - path[i - 1].pose.position.x,
                          path[i].pose.position.y - path[i - 1].pose.position.y);
    }
    const auto orig = path;
    size_t k = 0;
    for (size_t i = 0; i < path.size(); ++i) {
      const double t = std::min(std::max(0.0, orig[i].time), t_stop);
      const double s = std::min(v * t - 0.5 * a_use * t * t, s_stop);
      while (k + 1 < S.size() && S[k + 1] < s) ++k;
      Pose p = orig[k].pose;
      if (k + 1 < S.size()) {
        const double len = S[k + 1] - S[k];
        const double r = len > 1e-6 ? std::clamp((s - S[k]) / len, 0.0, 1.0) : 0.0;
        p.position.x += r * (orig[k + 1].pose.position.x - orig[k].pose.position.x);
        p.position.y += r * (orig[k + 1].pose.position.y - orig[k].pose.position.y);
        p.position.z += r * (orig[k + 1].pose.position.z - orig[k].pose.position.z);
        if (r > 0.5) p.orientation = orig[k + 1].pose.orientation;
      }
      path[i].pose = p;
      path[i].velocity = std::max(0.0, v - a_use * orig[i].time);
      path[i].poly = autoware_utils::to_polygon2d(p, o.shape);
    }
  }
}
// NERO_LC_LEAD_APPROVE=<a m/s2>[,<v_min m/s>] (lczone 2026-12-02, QUEUE LCLEADBRAKE-1130). Under NERO_LC_LEAD_FOLLOW the candidates are
// capped to a slow target-lane leader's speed, so the change is approved close behind it; when the leader then brakes, the approved
// path's own check aborts (lc2check S5b 1201-231138: approved 10.03, `[NERO_LC_LEAD_BRAKE] a56706 ... braking 1.13 m/s2`, `approved path
// unsafe (strict)` 10.93, abort 11.04, peak 0.93 m; 5 out-and-backs in 5 LEAD draws). NERO_LC_APPROVE_CHECK cannot see a braking that
// starts after the approval. With this switch (and NERO_LC_APPROVE_CHECK >= 1) the path about to be approved must also pass the approved-
// path check with every moving target-lane vehicle ahead (>= v_min, default 1.0 m/s; not already predicted braking by NERO_LC_LEAD_BRAKE /
// NERO_LC_LEAD_QUEUE) predicted braking from now at <a> to a stand: unsafe -> the approval waits ([NERO_LC_APPROVE_CHECK] ... leader may
// brake). The approved path's own check is unchanged. Unset = the car.
// Result (lczone lz_4a 1202-113049 .. 113410, with LEAD_FOLLOW=11.5 + LEAD_BRAKE=1.0 + LEAD_QUEUE=2.0, s5b_a584p x3 + S5b x3): it held
// approvals (`leader may brake`, 7-14 cycles a draw) but 3 out-and-backs in 6 draws stayed (113410: ed6e06 braked 3.3 m/s2, harder than
// <a>; 113114: ed6e06 began braking 0.3 s after the approval with no leader predicted then; 113049: 548c06, a car behind) and S5b's a584
// replay contact came back once -> LCLEADBRAKE-1130's bar not met: OFF, the LEAD rules stay OFF.
struct NeroLeadApproveCfg
{
  bool on{false};
  double a{1.0};
  double v_min{1.0};
};
const NeroLeadApproveCfg & nero_lead_approve_cfg()
{
  static const NeroLeadApproveCfg c = [] {
    NeroLeadApproveCfg r;
    if (const char * e = std::getenv("NERO_LC_LEAD_APPROVE")) {
      double f[2] = {r.a, r.v_min};
      const int n = std::sscanf(e, "%lf,%lf", &f[0], &f[1]);
      if (n >= 1 && f[0] > 0.0) {
        r.on = true;
        r.a = f[0];
        if (n >= 2 && f[1] >= 0.0) r.v_min = f[1];
      }
    }
    return r;
  }();
  return c;
}
void nero_lead_brake_apply(ExtendedPredictedObjects & objs, const rclcpp::Logger & logger)
{
  const auto & c = nero_lead_brake_cfg();
  if (!c.on) return;
  const double now =
    std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  auto & hist = nero_lead_brake_hist();
  if (hist.size() > 200) {  // forget cars not seen for 5 s
    for (auto it = hist.begin(); it != hist.end();) {
      it = (it->second.h.empty() || now - it->second.h.back()[0] > 5.0) ? hist.erase(it) : std::next(it);
    }
  }
  for (auto & o : objs) {
    const std::string uid = autoware_utils::to_hex_string(o.uuid);
    const double v = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    auto & h = hist[uid];
    if (!h.h.empty() && (now - h.h.back()[0] > 0.5 || now < h.h.back()[0])) h.h.clear();  // a hole: start again
    if (h.h.empty() || now - h.h.back()[0] >= 0.09) h.h.push_back({now, v});
    while (h.h.size() > 1 && now - h.h.front()[0] > 1.6) h.h.pop_front();
    h.braking = false;
    h.stop_from_ego = -1.0;
    const std::array<double, 2> * old = nullptr;  // the newest sample at least 0.8 s old
    for (const auto & s : h.h) {
      if (now - s[0] >= 0.8) old = &s;
    }
    if (old == nullptr || o.dist_from_ego <= 0.0 || v < 0.3) continue;
    const double dv = (*old)[1] - v;
    const double a = dv / std::max(1e-3, now - (*old)[0]);
    h.a = a;
    if (dv < c.dv_min || a < c.a_brake) continue;
    const double a_use = std::min(a, c.a_max);
    const double t_stop = v / a_use;
    const double s_stop = 0.5 * v * v / a_use;
    nero_brake_replace(o, v, a_use);
    h.braking = true;
    h.stop_from_ego = o.dist_from_ego + s_stop;
    if (nero_lc_debug_every("lead_brake_" + uid, 1000)) {
      RCLCPP_INFO(
        logger,
        "[NERO_LC_LEAD_BRAKE] %s %.1f m ahead in the target lane at %.2f m/s braking %.2f m/s2 (-%.2f m/s in %.2f s): predicted to "
        "stand %.1f m on (%.1f m from ego) in %.1f s",
        uid.substr(0, 6).c_str(), o.dist_from_ego, v, a, dv, now - (*old)[0], s_stop, h.stop_from_ego, t_stop);
    }
  }
}

// NERO_LC_LEAD_QUEUE=<gap m>[,<t_h s>[,<lat m>[,<a_max m/s2>]]] (lcfinish-3 2026-12-01, QUEUE LCLEADBRAKE-1130; sim left r_a4k 1201-000803:
// the change was approved behind k1 (8d7231, 8 m/s) BEFORE k1 began braking for the standing U-turn queue's tail d9b8a7 and aborted
// 0.78 m out-and-back once it did; NERO_LC_LEAD_BRAKE needs >= 0.8 s of measured braking). The tail is visible before the onset is: with
// the switch a moving target-lane vehicle AHEAD of the robot with a standing target-lane four-wheeler ahead of it on its own line (centres
// within <lat> m (default 1.0) across both headings) whose rear is within its speed x <t_h> s (default 5.0) + 10 m of its front is
// predicted braking (v^2 / 2d, at most <a_max>, default 3.0) to stand <gap> m (default 2.0) behind that car, and standing there after; its
// predicted paths are re-placed as NERO_LC_LEAD_BRAKE does (only ever closer to the robot), and NERO_LC_LEAD_FOLLOW plans behind it as
// standing at that place. A car NERO_LC_LEAD_BRAKE already measures braking keeps that prediction. Log `[NERO_LC_LEAD_QUEUE]`
// (NERO_LC_DEBUG, once a second per car). Unset = the car.
struct NeroLeadQueueCfg
{
  bool on{false};
  double gap{2.0};
  double t_h{5.0};
  double lat{1.0};
  double a_max{3.0};
};
const NeroLeadQueueCfg & nero_lead_queue_cfg()
{
  static const NeroLeadQueueCfg c = [] {
    NeroLeadQueueCfg r;
    if (const char * e = std::getenv("NERO_LC_LEAD_QUEUE")) {
      double f[4] = {r.gap, r.t_h, r.lat, r.a_max};
      const int n = std::sscanf(e, "%lf,%lf,%lf,%lf", &f[0], &f[1], &f[2], &f[3]);
      if (n >= 1 && f[0] > 0.0) {
        r.on = true;
        r.gap = f[0];
        if (n >= 2 && f[1] > 0.0) r.t_h = f[1];
        if (n >= 3 && f[2] > 0.0) r.lat = f[2];
        if (n >= 4 && f[3] > 0.0) r.a_max = f[3];
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_LEAD_QUEUE] on: a target-lane car ahead with a standing car on its line within its speed x %.1f s + 10 m is predicted "
          "to stand %.1f m behind it (<= %.1f m/s2)",
          r.t_h, r.gap, r.a_max);
      }
    }
    return r;
  }();
  return c;
}
}  // namespace
bool nero_lead_queue_on() { return nero_lead_queue_cfg().on; }
namespace
{
void nero_lead_queue_apply(
  ExtendedPredictedObjects & moving, const ExtendedPredictedObjects & stopped, const rclcpp::Logger & logger)
{
  const auto & c = nero_lead_queue_cfg();
  if (!c.on || stopped.empty()) return;
  using L = autoware_perception_msgs::msg::ObjectClassification;
  const auto four = [](const ExtendedPredictedObject & o) {
    const auto lb = o.classification.label;
    return lb == L::CAR || lb == L::TRUCK || lb == L::BUS || lb == L::TRAILER;
  };
  auto & hist = nero_lead_brake_hist();
  if (hist.size() > 400) hist.clear();  // (NERO_LC_LEAD_BRAKE unset: nothing else forgets cars)
  const bool measured_on = nero_lead_brake_cfg().on;
  for (auto & o : moving) {
    const std::string uid = autoware_utils::to_hex_string(o.uuid);
    const double v = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    auto & h0 = hist[uid];
    if (!measured_on) {  // this cycle's verdict only (NERO_LC_LEAD_BRAKE resets its own each cycle)
      h0.braking = false;
      h0.stop_from_ego = -1.0;
    }
    if (o.dist_from_ego <= 0.0 || v < 0.5 || !four(o)) continue;
    if (measured_on && h0.braking) continue;  // NERO_LC_LEAD_BRAKE measured it braking this cycle
    const double yaw = tf2::getYaw(o.initial_pose.orientation);
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const double front = 0.5 * o.shape.dimensions.x;
    const double reach = v * c.t_h + 10.0;
    const ExtendedPredictedObject * tail = nullptr;
    double free_d = 1e9;
    for (const auto & q : stopped) {
      if (!four(q)) continue;
      const double dx = q.initial_pose.position.x - o.initial_pose.position.x;
      const double dy = q.initial_pose.position.y - o.initial_pose.position.y;
      const double lon = dx * cy + dy * sy;
      const double yaw_q = tf2::getYaw(q.initial_pose.orientation);
      if (std::abs(-dx * sy + dy * cy) > c.lat || std::abs(-dx * std::sin(yaw_q) + dy * std::cos(yaw_q)) > c.lat) continue;
      const double d = lon - front - 0.5 * q.shape.dimensions.x;  // its front to the standing car's rear
      if (d < 0.0 || d > reach || d >= free_d) continue;
      free_d = d;
      tail = &q;
    }
    if (tail == nullptr) continue;
    const double s_stop = std::max(0.0, free_d - c.gap);
    const double a_use = s_stop > 0.05 ? std::min(c.a_max, std::max(0.3, v * v / (2.0 * s_stop))) : c.a_max;
    const double t_stop = v / a_use;
    const double s_end = std::min(s_stop, 0.5 * v * v / a_use);
    for (auto & pp : o.predicted_paths) {
      auto & path = pp.path;
      if (path.size() < 2) continue;
      std::vector<double> S(path.size(), 0.0);
      for (size_t i = 1; i < path.size(); ++i) {
        S[i] = S[i - 1] + std::hypot(
                            path[i].pose.position.x - path[i - 1].pose.position.x,
                            path[i].pose.position.y - path[i - 1].pose.position.y);
      }
      const auto orig = path;
      size_t k = 0;
      for (size_t i = 0; i < path.size(); ++i) {
        const double t = std::min(std::max(0.0, static_cast<double>(orig[i].time)), t_stop);
        const double s_t = std::min(std::min(v * t - 0.5 * a_use * t * t, s_end), S[i]);  // never further than its own prediction
        while (k + 1 < S.size() && S[k + 1] < s_t) ++k;
        Pose p = orig[k].pose;
        if (k + 1 < S.size()) {
          const double len = S[k + 1] - S[k];
          const double r = len > 1e-6 ? std::clamp((s_t - S[k]) / len, 0.0, 1.0) : 0.0;
          p.position.x += r * (orig[k + 1].pose.position.x - orig[k].pose.position.x);
          p.position.y += r * (orig[k + 1].pose.position.y - orig[k].pose.position.y);
          p.position.z += r * (orig[k + 1].pose.position.z - orig[k].pose.position.z);
          if (r > 0.5) p.orientation = orig[k + 1].pose.orientation;
        }
        path[i].pose = p;
        path[i].velocity = std::max(0.0, v - a_use * std::max(0.0, static_cast<double>(orig[i].time)));
        path[i].poly = autoware_utils::to_polygon2d(p, o.shape);
      }
    }
    auto & h = hist[uid];
    h.braking = true;
    h.a = a_use;
    h.stop_from_ego = o.dist_from_ego + s_end;
    if (nero_lc_debug_every("lead_queue_" + uid, 1000)) {
      RCLCPP_INFO(
        logger,
        "[NERO_LC_LEAD_QUEUE] %s %.1f m ahead in the target lane at %.2f m/s: %s stands %.1f m ahead of its front on its line -> predicted "
        "to stand %.1f m on (%.1f m from ego) braking %.2f m/s2",
        uid.substr(0, 6).c_str(), o.dist_from_ego, v, autoware_utils::to_hex_string(tail->uuid).substr(0, 6).c_str(), free_d, s_end,
        h.stop_from_ego, a_use);
    }
  }
}

// NERO_LC_REAR_ACCEL=<a_th m/s2>[,<dv_min m/s>[,<a_max m/s2>[,<t_acc s>[,<v_max m/s>]]]] (lcfinish-3 2026-12-01, QUEUE LCLATE-1129 #8; sim S5
// 1130-234659 / 1201-002156 / 1201-002221, the three misses of lcfinish2_1201). The safety check, NERO_LC_R79's S_crit test and
// NERO_LC_YIELD_SEEN judged a target-lane car BEHIND the robot at its current speed until it had >= 1 s of history: d31706, first
// published 30 m behind at 2.7 m/s and speeding up at 2.2 m/s2 (to 9 m/s), was slower than the robot when the busy-lane early change was
// approved 0.3-0.5 s after it appeared (R79: "pass S_crit ... RSS skipped"; in 002156 R79_YIELD even read its first sample's 5.6 m/s ->
// 4.4 as "holds for the robot"); the change aborted 2 s later (an out-and-back). With the switch a target-lane vehicle behind the robot
// (not in the robot's own lanes) whose measured speed rises at >= a_th m/s2 (least squares over its last 1.0 s, >= 0.3 s and 3 samples,
// its first 0.2 s skipped: a new track's speed is still converging; the field row of d31706 itself reads 4.77 then 9.12 m/s) by >= dv_min
// (default 0.5 m/s) is (1) predicted speeding up at its measured rate (at most a_max, default 2.5) for t_acc s (default 3.0) up to v_max
// (default 13.9 m/s = 50 km/h) along its own predicted path (extended straight past its end), so the RSS judges where it will be;
// (2) never let out of the RSS by NERO_LC_R79's S_crit test; (3) never a NERO_LC_R79_YIELD holder; (4) judged by NERO_LC_YIELD_SEEN on
// the speed it reaches. The flag holds 1.0 s after the last rising reading. Only cars behind, only ever predicted closer to the robot.
// Log `[NERO_LC_REAR_ACCEL]` (NERO_LC_DEBUG, once a second per car). Unset = the car.
struct NeroRearAccelCfg
{
  bool on{false};
  double a_th{0.8};
  double dv_min{0.5};
  double a_max{2.5};
  double t_acc{3.0};
  double v_max{13.9};
  double young_s{0.5};  // 6th field: a car behind seen for less than this holds the approval (0 = off)
};
const NeroRearAccelCfg & nero_rear_accel_cfg()
{
  static const NeroRearAccelCfg c = [] {
    NeroRearAccelCfg r;
    if (const char * e = std::getenv("NERO_LC_REAR_ACCEL")) {
      double f[6] = {r.a_th, r.dv_min, r.a_max, r.t_acc, r.v_max, r.young_s};
      const int n = std::sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf", &f[0], &f[1], &f[2], &f[3], &f[4], &f[5]);
      if (n >= 1 && f[0] > 0.0) {
        r.on = true;
        r.a_th = f[0];
        if (n >= 2 && f[1] >= 0.0) r.dv_min = f[1];
        if (n >= 3 && f[2] >= r.a_th) r.a_max = f[2];
        if (n >= 4 && f[3] > 0.0) r.t_acc = f[3];
        if (n >= 5 && f[4] > 0.0) r.v_max = f[4];
        if (n >= 6 && f[5] >= 0.0) r.young_s = f[5];
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_REAR_ACCEL] on: a target-lane car behind speeding up >= %.2f m/s2 (+%.2f m/s) is predicted speeding up (<= %.1f m/s2, "
          "%.1f s, <= %.1f m/s); R79 and the yield tests do not let it out",
          r.a_th, r.dv_min, r.a_max, r.t_acc, r.v_max);
      }
    }
    return r;
  }();
  return c;
}
struct NeroRearAccelHist
{
  std::deque<std::array<double, 2>> h;  // steady clock time, measured speed
  double first{0.0};                    // when this history (re)started
  double a{0.0};                        // the measured rise while flagged
  double flagged_until{-1.0};
};
std::unordered_map<std::string, NeroRearAccelHist> & nero_rear_accel_hist()
{
  static std::unordered_map<std::string, NeroRearAccelHist> m;
  return m;
}
double nero_rear_accel_now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

// NERO_LC_REAR_ACCEL 6th field: how long this car's speed history has run (s); -1 = unknown / switch unset
double nero_rear_accel_age(const std::string & uid)
{
  if (!nero_rear_accel_cfg().on) return -1.0;
  const auto & m = nero_rear_accel_hist();
  const auto it = m.find(uid);
  if (it == m.end() || it->second.h.empty()) return -1.0;
  return nero_rear_accel_now_s() - it->second.first;
}
// the measured rise (m/s2) of a target-lane car behind that NERO_LC_REAR_ACCEL flags as speeding up; 0 = not flagged / switch unset
double nero_rear_accel_of(const std::string & uid)
{
  if (!nero_rear_accel_cfg().on) return 0.0;
  const auto & m = nero_rear_accel_hist();
  const auto it = m.find(uid);
  if (it == m.end()) return 0.0;
  return nero_rear_accel_now_s() <= it->second.flagged_until ? std::max(it->second.a, 1e-3) : 0.0;
}
// NERO_LC_APPROVE_CHECK 4th field: a car's rise since its lowest speed of the last 1.0 s in NERO_LC_REAR_ACCEL's own history (sampled
// every cycle in update_filtered_objects). R79's history is sampled only on cycles R79 judges the car (not while S_crit lets it out, nor
// on NERO_LC_BUSY_SEARCH's skipped cycles): sim stress3 hover 1202-152620, its low 4.49 m/s at 23.9 s was missing there, so the change was
// approved at 24.61 s with the car up 1.0 m/s in 0.7 s, and REAR_ACCEL aborted it 0.1 s later. false = no history / switch unset.
bool nero_rear_accel_rise(const std::string & uid, const double v_now, double & dv, double & dt)
{
  dv = 0.0;
  dt = 0.0;
  if (!nero_rear_accel_cfg().on) return false;
  const auto & m = nero_rear_accel_hist();
  const auto it = m.find(uid);
  if (it == m.end() || it->second.h.empty()) return false;
  const double now = nero_rear_accel_now_s();
  double v_lo = v_now, t_lo = now;
  for (const auto & e : it->second.h) {
    if (now - e[0] <= 1.0 + 1e-3 && e[1] < v_lo) {
      v_lo = e[1];
      t_lo = e[0];
    }
  }
  dv = v_now - v_lo;
  dt = now - t_lo;
  return true;
}
// NERO_LC_APPROVE_CHECK 5th field <uptick m/s> (lczone 2026-12-02, Ahmed: "the robot should know when to commit"; sim stress3 waver1
// 1202-153647 / hover 1202-154005): the approval landed 0.0-0.25 s after the driver behind turned his slowing back up (waver1: decided
// 20.94 s, his low 6.33 m/s at 20.74 s, +0.42 m/s; hover: at his low), before the turn-up reads >= 0.5 m/s at >= 0.8 m/s2 (the 4th
// field / NERO_LC_REAR_ACCEL), and the approved check aborted it 0.4-0.9 s later. With the field a moving car behind, within 40 m, that
// slowed >= 1.0 m/s within the last 3 s and is now >= <uptick> above its low of the last 1.0 s, that low 0.1-0.5 s old, holds the
// approval: wait and see (0.4 s at most per low), then the 4th field judges a real turn-up and a car that holds its speed is let go.
// Field price (29 Nov 19:36:30-19:38:05 10 Hz cut, research/item3/uptick_scan.py): 5 car-cycles of 1,334 held that the preview passed.
// Its own speed history (every cycle, update_filtered_objects; 3.2 s). Only ever holds. Unset / 0 = nothing.
double nero_approve_uptick_cfg()
{
  static const double u = [] {
    double a = 0.0, b = 0.0, c = 0.0, d = 0.0, e5 = 0.0;
    const char * e = std::getenv("NERO_LC_APPROVE_CHECK");
    if (e != nullptr && std::sscanf(e, "%lf,%lf,%lf,%lf,%lf", &a, &b, &c, &d, &e5) == 5 && a > 0.0) return std::max(0.0, e5);
    return 0.0;
  }();
  return u;
}
std::unordered_map<std::string, std::deque<std::array<double, 2>>> & nero_uptick_hist()
{
  static std::unordered_map<std::string, std::deque<std::array<double, 2>>> m;
  return m;
}
void nero_uptick_update(const ExtendedPredictedObjects & objs)
{
  if (nero_approve_uptick_cfg() <= 0.0) return;
  const double now = nero_rear_accel_now_s();
  auto & m = nero_uptick_hist();
  if (m.size() > 200) {  // forget cars not seen for 5 s
    for (auto it = m.begin(); it != m.end();) {
      it = (it->second.empty() || now - it->second.back()[0] > 5.0) ? m.erase(it) : std::next(it);
    }
  }
  for (const auto & o : objs) {
    auto & h = m[autoware_utils::to_hex_string(o.uuid)];
    const double v = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    if (!h.empty() && (now - h.back()[0] > 0.5 || now < h.back()[0])) h.clear();  // a hole: start again
    if (h.empty() || now - h.back()[0] >= 0.09) h.push_back({now, v});
    while (h.size() > 1 && now - h.front()[0] > 3.2) h.pop_front();
  }
}
// true = the car is just turning up from a low after slowing (see nero_approve_uptick_cfg); dv = now - its 1-s low, age = that low's age,
// slowed = its 3-s peak - that low
bool nero_uptick_of(const std::string & uid, const double v_now, double & dv, double & age, double & slowed)
{
  dv = age = slowed = 0.0;
  const double u = nero_approve_uptick_cfg();
  if (u <= 0.0) return false;
  const auto & m = nero_uptick_hist();
  const auto it = m.find(uid);
  if (it == m.end() || it->second.size() < 3) return false;
  const double now = nero_rear_accel_now_s();
  double v_lo = v_now, t_lo = now, v_pk = v_now;
  for (const auto & e : it->second) {
    if (now - e[0] <= 3.0 + 1e-3) v_pk = std::max(v_pk, e[1]);
    if (now - e[0] <= 1.0 + 1e-3 && e[1] < v_lo) {
      v_lo = e[1];
      t_lo = e[0];
    }
  }
  dv = v_now - v_lo;
  age = now - t_lo;
  slowed = v_pk - v_lo;
  return slowed >= 1.0 && age >= 0.1 && age <= 0.5 && dv >= u;
}

namespace
{
void nero_rear_accel_apply(
  ExtendedPredictedObjects & objs, const lanelet::ConstLanelets & current_lanes, const rclcpp::Logger & logger)
{
  const auto & c = nero_rear_accel_cfg();
  if (!c.on) return;
  const double now = nero_rear_accel_now_s();
  auto & hist = nero_rear_accel_hist();
  if (hist.size() > 200) {  // forget cars not seen for 5 s
    for (auto it = hist.begin(); it != hist.end();) {
      it = (it->second.h.empty() || now - it->second.h.back()[0] > 5.0) ? hist.erase(it) : std::next(it);
    }
  }
  constexpr double win = 1.0, t_min = 0.3, skip = 0.2, latch = 1.0;
  for (auto & o : objs) {
    const std::string uid = autoware_utils::to_hex_string(o.uuid);
    const double v = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    auto & h = hist[uid];
    if (!h.h.empty() && (now - h.h.back()[0] > 0.5 || now < h.h.back()[0])) h.h.clear();  // a hole: start again
    if (h.h.empty()) h.first = now;
    if (h.h.empty() || now - h.h.back()[0] >= 0.09) h.h.push_back({now, v});
    while (h.h.size() > 1 && now - h.h.front()[0] > win + 0.2) h.h.pop_front();
    if (o.dist_from_ego >= 0.0) continue;  // behind the robot only
    if (std::any_of(current_lanes.begin(), current_lanes.end(), [&](const auto & ll) {
          return lanelet::utils::isInLanelet(o.initial_pose, ll);
        })) {
      continue;  // the robot's own follower
    }
    // least squares over the samples of the last <win> s, the history's first <skip> s left out
    double n = 0.0, st = 0.0, sv = 0.0, stt = 0.0, stv = 0.0, t0 = 1e18, t1 = -1e18;
    for (const auto & s : h.h) {
      if (now - s[0] > win + 1e-6 || s[0] - h.first < skip - 1e-6) continue;
      const double t = s[0] - now;
      n += 1.0;
      st += t;
      sv += s[1];
      stt += t * t;
      stv += t * s[1];
      t0 = std::min(t0, s[0]);
      t1 = std::max(t1, s[0]);
    }
    bool rising = false;
    double a = 0.0;
    if (n >= 3.0 && t1 - t0 >= t_min) {
      const double den = n * stt - st * st;
      if (den > 1e-9) {
        a = (n * stv - st * sv) / den;
        rising = a >= c.a_th && a * (t1 - t0) >= c.dv_min;
      }
    }
    if (rising) {
      h.a = a;
      h.flagged_until = now + latch;
    }
    if (now > h.flagged_until) continue;
    const double a_use = std::min(std::max(h.a, c.a_th), c.a_max);
    const double v_cap = std::max(v, std::min(v + a_use * c.t_acc, c.v_max));
    const double t_cap = (v_cap - v) / a_use;
    const auto s_of = [&](const double t) {
      const double ta = std::min(t, t_cap);
      return v * ta + 0.5 * a_use * ta * ta + v_cap * std::max(0.0, t - t_cap);
    };
    for (auto & pp : o.predicted_paths) {
      auto & path = pp.path;
      if (path.size() < 2) continue;
      std::vector<double> S(path.size(), 0.0);
      for (size_t i = 1; i < path.size(); ++i) {
        S[i] = S[i - 1] + std::hypot(
                            path[i].pose.position.x - path[i - 1].pose.position.x,
                            path[i].pose.position.y - path[i - 1].pose.position.y);
      }
      const auto orig = path;
      size_t k = 0;
      for (size_t i = 0; i < path.size(); ++i) {
        const double t = std::max(0.0, static_cast<double>(orig[i].time));
        const double s = std::max(s_of(t), S[i]);  // never behind the path's own (constant-speed) place
        while (k + 2 < S.size() && S[k + 1] < s) ++k;
        Pose p = orig[k].pose;
        const double len = S[k + 1] - S[k];
        const double r = len > 1e-6 ? std::max(0.0, (s - S[k]) / len) : 0.0;  // past the path's end: straight on
        p.position.x += r * (orig[k + 1].pose.position.x - orig[k].pose.position.x);
        p.position.y += r * (orig[k + 1].pose.position.y - orig[k].pose.position.y);
        p.position.z += std::min(r, 1.0) * (orig[k + 1].pose.position.z - orig[k].pose.position.z);
        if (r > 0.5) p.orientation = orig[k + 1].pose.orientation;
        path[i].pose = p;
        path[i].velocity = std::min(v_cap, v + a_use * t);
        path[i].poly = autoware_utils::to_polygon2d(p, o.shape);
      }
    }
    if (nero_lc_debug_every("rear_accel_" + uid, 1000)) {
      RCLCPP_INFO(
        logger,
        "[NERO_LC_REAR_ACCEL] %s %.1f m behind in the target lane at %.2f m/s speeding up %.2f m/s2 (%s): predicted to reach %.1f m/s in "
        "%.1f s",
        uid.substr(0, 6).c_str(), -o.dist_from_ego, v, h.a, rising ? "measured now" : "held", v_cap, t_cap);
    }
  }
}
}  // namespace

void NormalLaneChange::update_filtered_objects()
{
  filtered_objects_ = filter_objects();
  nero_lead_brake_apply(filtered_objects_.target_lane_leading.moving, logger_);  // NERO_LC_LEAD_BRAKE (unset: nothing)
  nero_lead_queue_apply(  // NERO_LC_LEAD_QUEUE (unset: nothing)
    filtered_objects_.target_lane_leading.moving, filtered_objects_.target_lane_leading.stopped, logger_);
  // NERO_LC_REAR_ACCEL (unset: nothing)
  if (nero_rear_accel_cfg().on && common_data_ptr_ && common_data_ptr_->is_lanes_available()) {
    nero_rear_accel_apply(filtered_objects_.target_lane_trailing, get_current_lanes(), logger_);
  }
  nero_uptick_update(filtered_objects_.target_lane_trailing);  // NERO_LC_APPROVE_CHECK 5th field (unset: nothing)
}

// NERO_LC_ABORT_SMOOTH=<a_lat max m/s2>,<j_lat max m/s3>,<t min s>,<t max s>,<settle s> (izlanechange-3, 2026-11-23; Ahmed
// 13:42 "the cancelling of the lane change is janky make things smoother"; research/cancel/CANCEL_EVENTS.md C1). The stock abort
// path rides the lane change path for cancel.delta_time (1.0 s) and lays its return shift ON TOP of it over cancel.duration (5 s):
// the robot keeps moving toward the lane just judged unsafe (22 Nov 16:29:58: decided 0.03-0.18 m out, went to 1.04 m, back at
// the centre 6.5 s later, lamp on the whole time) and the abort keeps the lane change path's speeds. Here the abort path is the
// previous module's path (the lane the robot returns to, at its own speeds: no dip for the cancel) with one quintic offset from
// the robot's own lateral offset and heading on it back to 0 (offset, slope, curvature 0 at the end): the shortest time in
// [t min, t max] (0.25 s steps) whose peak lateral acceleration (v^2 d'') and jerk (v^3 d''') stay within the limits (t max if
// none). An abort decided 0.15 m out moving out at 0.5 m/s at 20 km/h peaks at ~0.47 m and is centred after ~3.5 s (stock
// 1.04 m, 6.5 s); one decided deeper returns sooner than the stock (no 1 s continuation). <settle s>: after an abort has
// finished no lane change is approved for that long (22 Nov 16:30:05: re-approved 1 s after the abort ended). Unset = the car.
namespace
{
struct NeroAbortSmooth
{
  bool on{false};
  double a_max{0.8};
  double j_max{2.0};
  double t_min{2.5};
  double t_max{6.0};
  double settle_s{2.0};
  double a_firm{1.5};  // 6th / 7th field: the limits of a return made where the car's abort is 'too late' (a safety return)
  double j_firm{4.0};
  double t_lag{0.7};    // 8th: the robot keeps following its current path this long before a new path takes (path optimizer + control)
  double ret_tol{0.2};  // 9th: a safety return may bring the body edge this far over the lane line at its peak
  int pnr_now{0};       // 10th (izlanechange-4): 1 = an approved change judged unsafe is acted on at once (no unsafe hysteresis)
                        // when waiting out the hysteresis would carry the robot past the point where its return still fits
};
const NeroAbortSmooth & nero_abort_smooth()
{
  static const NeroAbortSmooth s = [] {
    NeroAbortSmooth r;
    if (const char * v = std::getenv("NERO_LC_ABORT_SMOOTH"); v && *v && std::string(v) != "0") {
      r.on = true;
      double a = r.a_max, j = r.j_max, t0 = r.t_min, t1 = r.t_max, st = r.settle_s, af = r.a_firm, jf = r.j_firm, tl = r.t_lag,
             rt = r.ret_tol;
      int pn = r.pnr_now;
      std::sscanf(v, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%d", &a, &j, &t0, &t1, &st, &af, &jf, &tl, &rt, &pn);
      r.pnr_now = pn;
      r.t_lag = std::clamp(tl, 0.0, 2.0);
      r.ret_tol = std::clamp(rt, 0.0, 0.5);
      r.a_firm = std::max(0.1, af);
      r.j_firm = std::max(0.1, jf);
      r.a_max = std::max(0.1, a);
      r.j_max = std::max(0.1, j);
      r.t_min = std::max(1.0, t0);
      r.t_max = std::max(r.t_min, t1);
      r.settle_s = std::max(0.0, st);
    }
    return r;
  }();
  return s;
}
double & nero_abort_end_s()
{
  static double t = -1.0;
  return t;
}
double nero_steady_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
// NERO_LC_ABORT_CLOSER=<a_need m/s2>,<clear m>,<a_lat m/s2>,<j_lat m/s3>,<react s>[,<rear gap m>,<rear react s>] (mainlc-6, 2026-12-08,
// QUEUE LCABORT-1208; root cause by the Fable helper, mainlc lcabort/FINDINGS.md). Sim k3_fast70 (1208-154440, READY + m1): a right
// change at 5.56 m/s, a 70 km/h car placed 26.6 m behind in the target lane with the body already 0.17 m over the line. The approved-
// path check called it unsafe from the first cycle (39.78 s) to the contact (41.82 s), but (1) the unsafe hysteresis (5 cycles) held
// the verdict to ~40.28 s (0.45 m over) and (2) the abort gate refused silently: the stock abort needs the body in its lane 1 s along
// the change path and NERO_LC_ABORT_SMOOTH's return needs it in its lane now ("TooLateToAbort", unlogged) -> the change went on into
// the car. A firm return decided at once would have cleared it (model: side gap 0.54 m with the car braking 4 m/s2); after the
// hysteresis no return could. With the switch, a CLOSER = a target-lane trailing object judged unsafe this cycle that would need
// >= <a_need> m/s2 to stay behind the robot (dv^2 / (2 max(gap - dv * react, 0.5)); a yielder in a slow queue, dv <= ~1 m/s, never is):
//   - its unsafe verdict skips the hysteresis, and the abort may start with the body over the line, when the firm return (limits at
//     least <a_lat> / <j_lat>, from where the robot will be after NERO_LC_ABORT_SMOOTH's lag) keeps the body's edge (corner included)
//     >= <clear> m from the closer's inner side from the closer's constant-speed arrival at the robot's rear on (a closer that brakes
//     arrives later, the robot further back in its lane);
//   - never when a car of the current lanes is behind the robot within <rear gap> + <rear react> x its closing speed (upstream limits
//     the abort to an in-lane robot because the current lane's rear cars are not checked: they are checked here) or when
//     NERO_LC_ABORT_SMOOTH is off (the return modelled is its return);
//   - the abort's return then uses those limits. No speed is changed (the return keeps the previous module's speeds): no brake is
//     later or weaker. Unset = the car.
// 8th field <a_ret_max m/s2> (mainlc-8, 2026-12-08; 0 / absent = off): when the firm return does NOT clear the closer by <clear> under its
// constant-speed arrival, the abort still goes when the return asks less of the closer than the change does: the brake the closer needs
// (after <react>) to reach the robot's rear only once the returning body is back <clear> from its inner side for good is <= a_ret_max and
// below its a_need (the brake the change asks: stay behind the robot in its lane). Sim k3_fast70 repeat (1208-165952): the robot was
// heading out more steeply (slope 0.084 vs 0.061) when the 70 km/h car appeared, the return cleared it by 0.09 m (< 0.10) -> refused ->
// the change went on and the car (a_need 6.1 m/s2, it brakes 4) hit it; the return would have asked ~0.4 m/s2 of it.
// (A cap above the closer's real brake only keeps the robot going on into a car that must brake even harder: the line uses 6.0.)
// 9th field <a_end m/s2> (mainlc-10, 2026-12-08; 0 / absent = off = the stock terminal tests bind): near the change's terminal (the stock
// abort tests find no room before its terminal start; the gate's TooNearTerminal) a closer is still aborted for when it needs >= a_end
// to stay behind: the closer's own firm return, its room checked against the current lanes' END, its stop there. An abort there
// strands the robot at the lane end (sim y2_40nb la10 1208-183328: back in the middle lane 13 m before its end, every new change
// candidate "footprint exceeds target lane boundary" into the U-turn, stood to the scene's end), so it is kept for a closer no normal
// brake avoids; below a_end the change goes on as on the car (a 40 km/h car 20 m back needing 3.0 m/s2 brakes for it).
// 10th field <a_stop m/s2> (mainlc-21 la20, 2026-12-09; 0 / absent = off = qp4): the room that near-terminal return needs before the
// current lanes' end is its length + the robot's own stop after it (v^2 / (2 a_stop) + the front overhang + 0.5 m), never more than the
// stock rule's fixed end-of-lane buffer (10 m). Why: y2_60f_d65 la19b 1209-052938 (the closer seen 0.65 m over the line, ~2 m further
// along than in the runs before): at 41.73 s the return (12.3 m, the same as in the qp4 run 1209-053148 where it cleared the car by
// 0.82 m) was refused 8 cycles for "no room before the current lanes' end, 20.9 m" (12.3 + 10.0 = 22.3), the change went on asking the
// 60 km/h car 4.9 -> 6.0 m/s2, it brakes 4: contact 45.2 s. From 3.05 m/s the stop after the return needs 4.7 m at 1.0 m/s2; 8.6 m
// were there. Also with this field (or NERO_LC_STOP_COMFORT's 5th): such a return and its stop stay the output while the change has
// no candidate (the robot passed the change's terminal start on its return): the car's code drops the abort path there for the
// previous module's path with no stop (1209-053148 46.02 s).
struct NeroAbortCloser
{
  bool on{false};
  double a_need{2.5};
  double clear{0.1};
  double a_lat{2.0};
  double j_lat{6.0};
  double react{0.5};
  double rear_gap{5.0};
  double rear_react{1.0};
  double a_ret_max{0.0};
  double a_end{0.0};
  double a_stop{0.0};
};
const NeroAbortCloser & nero_abort_closer()
{
  static const NeroAbortCloser c = [] {
    NeroAbortCloser r;
    const char * v = std::getenv("NERO_LC_ABORT_CLOSER");
    if (v == nullptr || *v == '\0' || std::string(v) == "0") return r;
    const int n = std::sscanf(
      v, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &r.a_need, &r.clear, &r.a_lat, &r.j_lat, &r.react, &r.rear_gap, &r.rear_react,
      &r.a_ret_max, &r.a_end, &r.a_stop);
    if (n < 1) return r;
    r.on = true;
    r.a_need = std::max(0.5, r.a_need);
    r.clear = std::clamp(r.clear, 0.0, 1.0);
    r.a_lat = std::clamp(r.a_lat, 0.5, 3.0);
    r.j_lat = std::clamp(r.j_lat, 1.0, 10.0);
    r.react = std::clamp(r.react, 0.0, 2.0);
    r.rear_gap = std::max(0.0, r.rear_gap);
    r.rear_react = std::max(0.0, r.rear_react);
    r.a_ret_max = std::clamp(r.a_ret_max, 0.0, 10.0);  // mainlc-8: was 4.0 (x_d30_nb 1208-171214: a_ret 3.18 refused at 3.0 vs a_need 5.4)
    r.a_end = std::clamp(r.a_end, 0.0, 20.0);
    r.a_stop = r.a_end > 0.0 ? std::clamp(r.a_stop, 0.0, 3.0) : 0.0;  // la20: only with the near-terminal return
    std::fprintf(
      stderr, "[NERO_LC_ABORT_CLOSER] on: an unsafe target-lane car behind that needs >= %.2f m/s2 to stay behind (react %.2f s) is "
      "acted on at once; the firm return (a_lat %.2f, jerk %.2f) may start over the line when it clears that car by >= %.2f m from its "
      "arrival on; refused for a current-lane car behind within %.1f m + %.1f s x closing speed\n", r.a_need, r.react, r.a_lat, r.j_lat,
      r.clear, r.rear_gap, r.rear_react);
    if (r.a_ret_max > 0.0) {
      std::fprintf(
        stderr, "[NERO_LC_ABORT_CLOSER] short return: below that clearance the abort still goes when the return asks the closer for "
        "<= %.2f m/s2 and less than the change asks of it\n", r.a_ret_max);
    }
    if (r.a_end > 0.0) {
      std::fprintf(
        stderr, "[NERO_LC_ABORT_CLOSER] near the change's terminal: a closer that needs >= %.2f m/s2 is still aborted for (its own return, "
        "stop at the current lanes' end)\n", r.a_end);
    }
    if (r.a_stop > 0.0) {
      std::fprintf(
        stderr, "[NERO_LC_ABORT_CLOSER] near the change's terminal: that return's room before the current lanes' end is its length + "
        "the robot's stop at %.2f m/s2 + the front overhang + 0.5 m (at most the stock end-of-lane buffer); the return and its stop "
        "stay the output while the change has no candidate\n", r.a_stop);
    }
    return r;
  }();
  return c;
}
struct NeroCloserState
{
  double at{-1.0e9};  // nero_steady_s() of the last update that found a closer
  std::string id;
  double gap{0.0}, dv{0.0}, a_need{0.0}, strip{0.0}, t_arr{0.0}, v_ego{0.0};
  autoware_utils::Polygon2d poly;
  double clr{0.0};       // the last return test: the least clearance from the arrival on (m)
  std::string refused;   // the last return test: why not ("" = fits)
  const void * bypass_path{nullptr};  // mainlc-10: the abort path built past the stock abort tests (its stop = the lanes' end)
  std::string id0;     // mainlc-10: the closer of the first verdict and its a_need then (a_end is judged on it)
  double a_need0{0.0};
};
std::unordered_map<const void *, NeroCloserState> & nero_closer_states()
{
  static std::unordered_map<const void *, NeroCloserState> m;
  return m;
}
// quintic offset in x = s / L: d(0) = d0, d'(0) = slope0 * L, d''(0) = 0, d(1) = d'(1) = d''(1) = 0
std::array<double, 6> nero_quintic(const double d0, const double slope0, const double L)
{
  const double c0 = d0, c1 = slope0 * L;
  const double A = -(c0 + c1), B = -c1;
  return {c0, c1, 0.0, 10.0 * A - 4.0 * B, -15.0 * A + 7.0 * B, 6.0 * A - 3.0 * B};
}
struct NeroSmoothPlan
{
  double T{0.0}, L{0.0}, a_pk{0.0}, j_pk{0.0}, peak{0.0};
  std::array<double, 6> c{};
};
// the shortest T in [t min, t max] (0.25 s steps) within the lateral acceleration / jerk limits (t max if none); peak = the
// largest offset (signed, the one farthest from 0) along the return
NeroSmoothPlan nero_smooth_plan(
  const double d0, const double slope0, const double v, const bool firm = false, const double a_ovr = -1.0,
  const double j_ovr = -1.0)
{
  const auto & sm = nero_abort_smooth();
  // a_ovr / j_ovr > 0 (NERO_LC_ABORT_CLOSER): at least these limits (never gentler than the firm ones)
  const double a_lim = std::max(firm ? std::max(sm.a_max, sm.a_firm) : sm.a_max, a_ovr);
  const double j_lim = std::max(firm ? std::max(sm.j_max, sm.j_firm) : sm.j_max, j_ovr);
  const double t_lo = firm ? std::min(sm.t_min, 1.5) : sm.t_min;
  NeroSmoothPlan r;
  r.T = sm.t_max;
  for (double t = t_lo; t <= sm.t_max + 1e-6; t += 0.25) {
    const double L = std::max(v * t, 3.0);
    const auto c = nero_quintic(d0, slope0, L);
    double a = 0.0, j = 0.0;
    for (int k = 0; k <= 40; ++k) {
      const double x = k / 40.0;
      const double d2 = (6.0 * c[3] * x + 12.0 * c[4] * x * x + 20.0 * c[5] * x * x * x) / (L * L);
      const double d3 = (6.0 * c[3] + 24.0 * c[4] * x + 60.0 * c[5] * x * x) / (L * L * L);
      a = std::max(a, v * v * std::abs(d2));
      j = std::max(j, v * v * v * std::abs(d3));
    }
    r.T = t, r.a_pk = a, r.j_pk = j;
    if (a <= a_lim && j <= j_lim) break;
  }
  r.L = std::max(v * r.T, 3.0);
  r.c = nero_quintic(d0, slope0, r.L);
  r.peak = d0;
  for (int k = 0; k <= 80; ++k) {
    const double x = k / 80.0;
    const auto & c = r.c;
    const double off = c[0] + x * (c[1] + x * (c[2] + x * (c[3] + x * (c[4] + x * c[5]))));
    if (std::abs(off) > std::abs(r.peak)) r.peak = off;
  }
  return r;
}
// izlanechange-3 20:0x: the lag-aware return. Sim abort2c (1123-1950xx): decided at 0.66 m / 8.3 deg, the robot kept moving out ~0.7 s
// (path optimizer + controller) to 1.64 m and then swung back at 17 deg: the plan from the robot's own state cannot take at once.
// So the return is planned from where the robot will be t_lag ahead ALONG ITS CURRENT PATH (a cubic Hermite bridge from its own
// offset / slope to that state), then the quintic back. d/slope relative to the base (previous module) path; r = arc from ego.
struct NeroReturnProfile
{
  double s_lag{0.0}, d0{0.0}, s0{0.0}, d1{0.0}, s1{0.0}, peak{0.0}, total{0.0};
  NeroSmoothPlan q;
  void at(const double r, double & off, double & slope) const
  {
    if (r < 0.0) {
      off = d0 + s0 * r, slope = s0;
    } else if (r < s_lag && s_lag > 1e-3) {
      const double x = r / s_lag, x2 = x * x, x3 = x2 * x;
      off = (2 * x3 - 3 * x2 + 1) * d0 + (x3 - 2 * x2 + x) * s_lag * s0 + (-2 * x3 + 3 * x2) * d1 + (x3 - x2) * s_lag * s1;
      slope = ((6 * x2 - 6 * x) * d0 + (3 * x2 - 4 * x + 1) * s_lag * s0 + (-6 * x2 + 6 * x) * d1 + (3 * x2 - 2 * x) * s_lag * s1) / s_lag;
    } else if (r <= total) {
      const double x = (r - s_lag) / q.L;
      const auto & c = q.c;
      off = c[0] + x * (c[1] + x * (c[2] + x * (c[3] + x * (c[4] + x * c[5]))));
      slope = (c[1] + x * (2.0 * c[2] + x * (3.0 * c[3] + x * (4.0 * c[4] + x * 5.0 * c[5])))) / q.L;
    } else {
      off = 0.0, slope = 0.0;
    }
  }
};
NeroReturnProfile nero_return_profile(
  const std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> & base,
  const std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> & cur, const geometry_msgs::msg::Pose & ego,
  const double v, const bool firm, const double extra_lag = 0.0, const double a_ovr = -1.0, const double j_ovr = -1.0)
{
  const auto & sm = nero_abort_smooth();
  NeroReturnProfile r;
  const auto rel = [&base](const geometry_msgs::msg::Pose & p, double & d, double & sl) {
    const size_t seg = autoware::motion_utils::findNearestSegmentIndex(base, p.position);
    const auto & a = base.at(seg).point.pose.position;
    const auto & b = base.at(seg + 1).point.pose.position;
    d = autoware::motion_utils::calcLateralOffset(base, p.position, seg);
    const double he = autoware_utils::normalize_radian(tf2::getYaw(p.orientation) - std::atan2(b.y - a.y, b.x - a.x));
    sl = std::tan(std::clamp(he, -0.35, 0.35));
  };
  rel(ego, r.d0, r.s0);
  r.d1 = r.d0, r.s1 = r.s0;
  r.s_lag = v * (sm.t_lag + extra_lag);
  if (r.s_lag > 0.3 && cur.size() >= 2) {
    size_t i = autoware::motion_utils::findNearestSegmentIndex(cur, ego.position) + 1;
    double acc = autoware_utils::calc_distance2d(ego.position, cur.at(std::min(i, cur.size() - 1)).point.pose.position);
    while (i + 1 < cur.size() && acc < r.s_lag) {
      acc += autoware_utils::calc_distance2d(cur.at(i), cur.at(i + 1));
      ++i;
    }
    if (acc >= 0.5 * r.s_lag) {
      r.s_lag = acc;
      rel(cur.at(std::min(i, cur.size() - 1)).point.pose, r.d1, r.s1);
    } else {
      r.s_lag = 0.0;
    }
  } else {
    r.s_lag = 0.0;
  }
  r.q = nero_smooth_plan(r.d1, r.s1, v, firm, a_ovr, j_ovr);
  r.total = r.s_lag + r.q.L;
  r.peak = r.d0;
  for (int k = 0; k <= 120; ++k) {
    double off = 0.0, sl = 0.0;
    r.at(r.total * k / 120.0, off, sl);
    if (std::abs(off) > std::abs(r.peak)) r.peak = off;
  }
  return r;
}

// lclate-2 2026-11-30 (QUEUE LCABORTSOA-1130, Fable research/fable_abort/DESIGN.md): NERO_BPP_ABORT_KEEP_SOA=<mask>[,<tol m>], bit 4
// "abort re-base" (bits 1 / 2 are in planner_manager.cpp; tol default 0.30). The abort path is built ONCE, at the abort's start, from
// a copy of the previous module's output (calcAbortPath) and the aborting change is the last approved module: for the abort's
// length (3.2 s / 16.7 m in sim 1130-050914) nothing the module before it decides reaches the trajectory. Static avoidance asked for
// a stop from 32.9 s (its move out unsafe for a car behind); the robot drove on at 5.0 m/s to 35.3 s.
// With the bit, while the change aborts on a NERO_LC_ABORT_SMOOTH return:
//   - every cycle the abort path is built again as the CURRENT previous output + the same return profile (its offset as a function
//     of the arc from the abort's start, followed from cycle to cycle by the robot's own advance), so the previous module's path
//     and speeds of this cycle are the ones driven;
//   - the new path replaces the kept one only when the robot's lateral offset from it differs by <= tol from its offset from the
//     kept one (the previous output jumped sideways at the robot, e.g. static avoidance left the stack: the kept path stays, as the
//     car), and only when the return's end is on it;
//   - always (re-based, kept, or the stock abort path): the output's speed from the robot on is min(abort path, current previous
//     output at the same arc from the robot). Only ever slower than the car: a stop or slow-down of the module before reaches the
//     robot; nothing is raised (the lane change's own insert_stop_point follows as before).
// The abort's end (hasFinishedAbort) is the same place: the return's end on the re-based path. Unset / bit clear = the car.
struct NeroAbortRebaseCfg
{
  bool on{false};
  double tol{0.30};
};
const NeroAbortRebaseCfg & nero_abort_rebase_cfg()
{
  static const NeroAbortRebaseCfg cfg = [] {
    NeroAbortRebaseCfg c;
    const char * e = std::getenv("NERO_BPP_ABORT_KEEP_SOA");
    if (e == nullptr || *e == '\0') return c;
    int mask = 0;
    double tol = c.tol;
    const int n = std::sscanf(e, "%d,%lf", &mask, &tol);
    if (n < 1 || mask <= 0 || (mask & 4) == 0) return c;
    c.on = true;
    if (n >= 2 && tol > 0.0 && tol <= 1.0) c.tol = tol;
    std::fprintf(
      stderr, "[NERO_BPP_ABORT_KEEP_SOA] on (lane_change): the abort path is re-based on the previous module's output every cycle "
      "(jump tol %.2f m) and takes its speeds\n", c.tol);
    return c;
  }();
  return cfg;
}
struct NeroAbortRebase
{
  bool valid{false};
  NeroReturnProfile prof;
  geometry_msgs::msg::Point ref;  // the robot's position at the last cycle (at the abort's start first)
  double r_ref{0.0};              // the profile's arc there
  double v_cap{-1.0};             // NERO_LC_ABORT_CLEAR v10: the speed cap over the return (< 0: none)
  double last_log{-1.0e9};
  int rebuilt{0};
  int kept{0};
};
std::unordered_map<const void *, NeroAbortRebase> & nero_abort_rebase_states()
{
  static std::unordered_map<const void *, NeroAbortRebase> m;
  return m;
}
// the robot's signed lateral offset from a path / its speed at the robot: one call each per path and cycle while a change aborts
// (plain functions, not lambdas: nero_lint). nero_mu = the motion_utils calls without their copy of the whole path under
// NERO_BPP_PROJ_FAST=1, themselves otherwise: the same numbers (nero_mu.hpp)
double nero_abort_lat_at(
  const std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> & points, const geometry_msgs::msg::Point & at)
{
  const size_t seg = nero_mu::findNearestSegmentIndex(points, at);
  return nero_mu::calcLateralOffset(points, at, seg);
}
double nero_abort_v_at(const PathWithLaneId & path, const geometry_msgs::msg::Point & at)
{
  if (path.points.empty()) return 0.0;
  const size_t idx = autoware::motion_utils::findNearestIndex(path.points, at);
  return static_cast<double>(path.points.at(idx).point.longitudinal_velocity_mps);
}
// the abort path again on the current previous output; false (why) = the kept path stays
bool nero_abort_rebase_build(
  const PathWithLaneId & prev, const geometry_msgs::msg::Pose & ego, const double tol, NeroAbortRebase & st,
  LaneChangePath & abort, std::string & why, double & r_ego, double & jump)
{
  r_ego = st.r_ref;
  jump = 0.0;
  if (!st.valid) {
    why = "no smooth return to re-base";
    return false;
  }
  if (prev.points.size() < 2) {
    why = "previous path too short";
    return false;
  }
  const auto base = utils::resamplePathWithSpline(prev, 0.5);
  const auto & pts = base.points;
  if (pts.size() < 3) {
    why = "previous path too short";
    return false;
  }
  const double s_ref = nero_mu::calcSignedArcLength(pts, size_t{0}, st.ref);
  const double s_ego = nero_mu::calcSignedArcLength(pts, size_t{0}, ego.position);
  if (!std::isfinite(s_ref) || !std::isfinite(s_ego) || std::abs(s_ego - s_ref) > 10.0) {
    st.valid = false;  // the previous output is another road now: the kept path to the abort's end
    why = "the robot's advance on the previous path cannot be followed";
    return false;
  }
  const double r_ref = st.r_ref;
  r_ego = r_ref + (s_ego - s_ref);
  st.ref = ego.position;
  st.r_ref = r_ego;

  const auto yaw_at = [&pts](const size_t i) {
    const size_t k = i + 1 < pts.size() ? i : i - 1;
    const auto & p = pts.at(k).point.pose.position;
    const auto & q = pts.at(k + 1).point.pose.position;
    return std::atan2(q.y - p.y, q.x - p.x);
  };
  const double L = st.prof.total;
  PathWithLaneId out;
  out.header = base.header;
  out.left_bound = base.left_bound;
  out.right_bound = base.right_bound;
  std::vector<double> shifts;
  std::optional<size_t> start_idx, end_idx;
  double s = 0.0, r_end = 0.0;
  for (size_t i = 0; i < pts.size(); ++i) {
    if (i > 0) s += autoware_utils::calc_distance2d(pts.at(i - 1), pts.at(i));
    const double r = r_ref + (s - s_ref);
    if (s < s_ego - 6.0) continue;  // as calcAbortPath: 6 m behind the robot
    double off = 0.0, slope = 0.0;
    st.prof.at(r, off, slope);
    auto p = pts.at(i);
    const double yaw = yaw_at(i);
    p.point.pose.position.x -= std::sin(yaw) * off;
    p.point.pose.position.y += std::cos(yaw) * off;
    p.point.pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw + std::atan(slope));
    if (!start_idx && r >= 0.0) start_idx = out.points.size();
    if (!end_idx && r >= L) {
      end_idx = out.points.size();
      r_end = r;
    }
    if (st.v_cap > 0.0 && r <= L) {  // NERO_LC_ABORT_CLEAR v10
      p.point.longitudinal_velocity_mps = std::min(p.point.longitudinal_velocity_mps, static_cast<float>(st.v_cap));
    }
    out.points.push_back(p);
    shifts.push_back(off);
  }
  // the return is over once the robot's own arc passed its length, not only at the next 0.5 m point behind which a robot that stands
  // (sim 1130-113102: "15.9 m of the 15.8 m return done", the abort never ended) would wait for ever
  if (end_idx && start_idx && r_ego >= L && r_end > r_ego && *end_idx >= 1 && *end_idx - 1 > *start_idx) {
    end_idx = *end_idx - 1;
  }
  if (!start_idx || !end_idx || *end_idx <= *start_idx || out.points.size() < 2 || abort.path.points.size() < 2) {
    why = "the return's end is not on the previous path";
    return false;
  }
  jump = std::abs(nero_abort_lat_at(out.points, ego.position) - nero_abort_lat_at(abort.path.points, ego.position));
  if (!(jump <= tol)) {
    why = "the previous output moved sideways at the robot";
    return false;
  }
  ShiftLine sl;
  sl.start = out.points.at(*start_idx).point.pose;
  sl.end = out.points.at(*end_idx).point.pose;
  sl.start_shift_length = st.prof.d0;
  sl.end_shift_length = 0.0;
  sl.start_idx = *start_idx;
  sl.end_idx = *end_idx;
  abort.path = out;
  abort.shifted_path.path = out;
  abort.shifted_path.shift_length = shifts;
  abort.info.shift_line = sl;
  return true;
}
// path's speed from the robot on = min(its own, src's at the same arc from the robot); returns the distance to the first standstill
// point ahead on path after it (-1: none)
double nero_abort_carry_speed(const PathWithLaneId & src_path, const geometry_msgs::msg::Pose & ego, PathWithLaneId & path)
{
  const auto & src = src_path.points;
  auto & dst = path.points;
  if (src.size() < 2 || dst.size() < 2) return -1.0;
  const size_t i0 = autoware::motion_utils::findNearestIndex(dst, ego.position);
  size_t j = autoware::motion_utils::findNearestIndex(src, ego.position);
  double s_src = 0.0, s_dst = 0.0, stop_at = -1.0;
  for (size_t i = i0; i < dst.size(); ++i) {
    if (i > i0) s_dst += autoware_utils::calc_distance2d(dst.at(i - 1), dst.at(i));
    while (j + 1 < src.size()) {
      const double d = autoware_utils::calc_distance2d(src.at(j), src.at(j + 1));
      if (s_src + d > s_dst) break;
      s_src += d;
      ++j;
    }
    if (j + 1 >= src.size() && s_dst > s_src + 1.0) break;  // src ends here: nothing to carry beyond it
    float v = src.at(j).point.longitudinal_velocity_mps;
    if (j + 1 < src.size()) v = std::min(v, src.at(j + 1).point.longitudinal_velocity_mps);
    auto & pv = dst.at(i).point.longitudinal_velocity_mps;
    pv = std::min(pv, v);
    if (stop_at < 0.0 && pv < 1.0e-3) stop_at = s_dst;
  }
  return stop_at;
}
}  // namespace

// NERO_LC_YIELD_LIKELY=<c> (mainlc-42, QUEUE MAINLC-H6): see updateLaneChangeStatus. The trailing car set of the approval holds that
// read the raw target_lane_trailing list (NERO_LC_YIELD_SEEN, NERO_LC_REAR_ACCEL's young-car hold, NERO_LC_ROLL's passing hold) is cut
// to the safety check's set under NERO_LC_TRAILING_LIKELY. Unset / 0 = the car.
double nero_yield_likely_c()
{
  static const double c = [] {
    const char * e = std::getenv("NERO_LC_YIELD_LIKELY");
    const double v = e != nullptr ? std::atof(e) : 0.0;
    if (v > 0.0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_YIELD_LIKELY] on: NERO_LC_YIELD_SEEN / the young-car hold / the passing hold judge a trailing car only when its "
        "body is in the target lanes (or the lanes leading in) or a predicted path of confidence >= %.2f enters them",
        v);
    }
    return v;
  }();
  return c;
}
// true = the safety check's NERO_LC_TRAILING_LIKELY set leaves this car out: body outside the target lanes and the lanes leading into
// them, and no predicted path of confidence >= <c> enters the target lanes (c_in = its most confident path that does)
bool nero_trailing_unlikely(const LanesPolygon & lp, const ExtendedPredictedObject & o, double & c_in)
{
  c_in = 0.0;
  const double c = nero_yield_likely_c();
  if (c <= 0.0 || lp.target.empty()) return false;
  if (!boost::geometry::disjoint(o.initial_polygon, lp.target)) return false;
  for (const auto & poly : lp.preceding_target) {
    if (!boost::geometry::disjoint(o.initial_polygon, poly)) return false;
  }
  for (const auto & pp : o.predicted_paths) {
    if (pp.confidence <= c_in) continue;
    autoware_utils::LineString2d ls;
    ls.reserve(pp.path.size());
    for (const auto & pt : pp.path) ls.push_back(autoware_utils::from_msg(pt.pose.position).to_2d());
    if (!boost::geometry::disjoint(ls, lp.target)) c_in = pp.confidence;
  }
  return c_in < c;
}

void NormalLaneChange::updateLaneChangeStatus()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto [found_valid_path, found_safe_path] = getSafePath(status_.lane_change_path);
  // NERO_LC_BUSY_SEARCH <hold>: on a cycle whose search was skipped after a safe-but-held search, the holds below keep their own state
  // as after that search (nero_safe_or_held); the approval count still sees found_safe_path (false)
  bool nero_bs_skipped = false;
  bool nero_safe_or_held = found_safe_path;
  if (nero_busy_search().hold) {
    const auto it = nero_busy_rot().find(this);
    if (it != nero_busy_rot().end() && it->second.skipped_now) {
      nero_bs_skipped = true;
      nero_safe_or_held = found_safe_path || it->second.last_safe;
    }
  }
  if (nero_queue_on()) {
    nero_queue_flush_candidates();  // NERO_LC_QUEUE: one candidate line per cycle
  }

  // Update status
  status_.is_valid_path = found_valid_path;
  // NERO: approve a lane change only after the path has been judged safe in N consecutive cycles,
  // so one optimistic cycle (a predicted-path flicker, an object missing for a cycle) cannot start
  // it. N from NERO_LC_MIN_SAFE_CYCLES (default 1 = upstream behaviour).
  static const int min_safe_cycles = [] {
    const char * v = std::getenv("NERO_LC_MIN_SAFE_CYCLES");
    return v ? std::max(1, std::atoi(v)) : 1;
  }();
  // kept outside the class so its layout (inherited by avoidance_by_lane_change) is unchanged
  // (a gap of > 0.5 s means a new module instance / a pause: start counting again)
  auto & c = nero_safe_counts()[this];
  const auto now = std::chrono::steady_clock::now();
  if (now - c.last > std::chrono::milliseconds(500)) {
    c.n = 0;
  }
  c.last = now;
  // NERO_LC_MULTI_ROLL (streamjoin2, 2026-10-27): while the change waits for a gap in a passing stream (nero_gap_wait),
  // the arrival cap slows ego so that the passing target-lane cars get ahead of it; a change is then not approved while
  // one of those cars clearly passing (>= 1.5 m/s faster than ego / the crawl, within 40 m behind, past the nose within
  // 8 s) is not yet past ego's nose - ego goes behind them, as the cap timed it. Sim c28 slow_alongside: the cap slowed the robot to 7 km/h for d9d99b coming up the merging road,
  // the change was then approved in front of it (its predicted path not yet in the target lane) and the slowed robot
  // crossed 1.3-2.1 m ahead of it (hw 0.3-0.4 s; the car without the cap 9.8 m). Only ever holds a change. Unset = the car.
  bool nero_hold_for_passing = false;
  {
    static const bool multi_roll = [] {
      const char * v = std::getenv("NERO_LC_MULTI_ROLL");
      return v != nullptr && std::atoi(v) > 0;
    }();
    if (multi_roll && found_safe_path && nero_gap_wait()) {
      const std::string who = nero_passing_behind();
      nero_hold_for_passing = !who.empty();
      if (nero_hold_for_passing && nero_lc_debug_every("roll_hold", 500)) {
        RCLCPP_INFO(logger_, "[NERO_LC_ROLL] safe path held: %s passing, not yet past ego's nose", who.c_str());
      }
    }
  }
  // NERO_LC_GAP_AHEAD_PREP 3rd field <commit s> (mainlane-7, Fable research/gapahead/DESIGN.md sec. 2.4): decide early, commit late. The
  // safe cycles are counted on the candidates while the passing car comes (shortest prepare first), but the change is approved only
  // once the shortest safe candidate's prepare is <= <commit s>: until then nothing is irreversible, the robot stays in the waiting
  // state and every cycle re-times the change from the cars' actual motion; it commits as the passing car comes beside.
  // 4th field = 1 (mainlane-8): wait to commit only while a gap behind a passer is being planned (nero_gap_picked) and the robot moves
  // (> 0.5 m/s): standing, the prepare never shrinks, and with no passer there is nothing to time: kstand2 1112-033252 stood 30 s at a clear
  // target lane 'safe in 2.0 s of prepare (> commit 1.5 s): waiting to commit (safe cycles 108)'. Default 0 = the package.
  bool nero_commit_wait = false;
  {
    static const std::array<double, 2> commit = [] {
      double a = -1.0, b = 0.5, c3 = -1.0, d4 = 0.0;
      if (const char * e = std::getenv("NERO_LC_GAP_AHEAD_PREP")) std::sscanf(e, "%lf,%lf,%lf,%lf", &a, &b, &c3, &d4);
      return std::array<double, 2>{a >= 0.0 ? c3 : -1.0, d4};
    }();
    const bool commit_applies = commit[1] < 0.5 || (nero_gap_picked() && getEgoVelocity() > 0.5);
    if (commit[0] > 0.0 && commit_applies && found_safe_path && status_.lane_change_path.info.duration.prepare > commit[0] + 1e-3) {
      nero_commit_wait = true;
      if (nero_lc_debug_every("commit_wait", 500)) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_GAP_AHEAD] safe in %.1f s of prepare (> commit %.1f s): waiting to commit (safe cycles %d)",
          status_.lane_change_path.info.duration.prepare, commit[0], c.n + 1);
      }
    }
  }
  // NERO_LC_SIGHT (see nero_sight_param): the target lane behind ego must be seen far enough before a change is approved
  bool nero_sight_hold = false;
  {
    const auto & sp = nero_sight_param();
    auto & ss = nero_sight_state()[this];
    const auto now_s = std::chrono::steady_clock::now();
    if (now_s - ss.last > std::chrono::milliseconds(500)) {
      ss = NeroSightState{};
    }
    ss.last = now_s;
    if (
      sp.v_min > 0.0 && direction_ != Direction::NONE && planner_data_ && planner_data_->dynamic_object &&
      common_data_ptr_ && common_data_ptr_->is_data_available() && common_data_ptr_->is_lanes_available() &&
      !common_data_ptr_->lanes_ptr->target.empty()) {
      const auto & ego = common_data_ptr_->get_ego_pose();
      const double eyaw = tf2::getYaw(ego.orientation);
      const double ec = std::cos(eyaw), es = std::sin(eyaw);
      const double side = direction_ == Direction::LEFT ? 1.0 : -1.0;
      const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
      const auto to_ego = [&](const double x, const double y) {
        const double dx = x - ego.position.x, dy = y - ego.position.y;
        return std::make_pair(ec * dx + es * dy, -es * dx + ec * dy);
      };
      // the target lane and the target lanes before it (behind ego)
      lanelet::ConstLanelets tl = common_data_ptr_->lanes_ptr->target;
      for (const auto & seq : common_data_ptr_->lanes_ptr->preceding_target) {
        tl.insert(tl.end(), seq.begin(), seq.end());
      }
      nero_c1_sight_lanes(tl);  // NERO_LC_SIGHT_BESIDE=1 (lcturn C1, src/nero_c1.cpp): only the lanelets beside / behind ego
      const auto in_target = [&](const geometry_msgs::msg::Pose & p) {
        return std::any_of(tl.begin(), tl.end(), [&](const auto & ll) { return lanelet::utils::isInLanelet(p, ll); });
      };
      // the hidden car's speed: the target lane's limit (+ add), at least v_min
      double limit_kmh = common_data_ptr_->lanes_ptr->target.front().attributeOr("speed_limit", 50.0);
      const double v_h = std::max(sp.v_min, limit_kmh + sp.add) / 3.6;
      const double v_e = std::max(0.0, getEgoVelocity());
      const double dv = std::max(0.0, v_h - v_e);
      const double need = std::min(sp.cap, dv * sp.t_b + dv * dv / (2.0 * sp.b) + v_e * sp.t_g);
      // occluders: >= 0.9 m tall, not in the target lane, behind ego's front, within 65 m; seen cars in the target lane
      // behind ego end the trace as covered
      struct Occ
      {
        autoware_utils::Polygon2d poly;
        std::string id;
        double cx, cy, r;
        bool own{false};  // NERO_LC_SIGHT_PEEK: ego's own follower
      };
      std::vector<Occ> occ;
      const auto & sight_cur = common_data_ptr_->lanes_ptr->current;
      lanelet::ConstLanelets sight_behind;  // NERO_LC_SIGHT_PEEK_BEHIND: route lanelets up to two before the current lanes
      if (nero_sight_peek_inside() > 0.0 && nero_sight_peek_behind() && !sight_cur.empty()) {
        lanelet::ConstLanelets lvl{sight_cur.front()};
        for (int k = 0; k < 2; ++k) {
          lanelet::ConstLanelets nxt;
          for (const auto & ll : lvl) {
            lanelet::ConstLanelets prevs;
            if (common_data_ptr_->route_handler_ptr->getPreviousLaneletsWithinRoute(ll, &prevs)) {
              for (const auto & pl : prevs) {
                if (std::none_of(sight_cur.begin(), sight_cur.end(), [&](const auto & c) { return c.id() == pl.id(); })) {
                  sight_behind.push_back(pl);
                  nxt.push_back(pl);
                }
              }
            }
          }
          lvl = nxt;
        }
      }
      double covered_from = -1e9;  // ego-frame x of the nearest seen target-lane car behind ego (its front)
      ss.own_behind = -1.0;
      ss.own_id.clear();
      for (const auto & o : planner_data_->dynamic_object->objects) {
        const auto & op = o.kinematics.initial_pose_with_covariance.pose;
        const auto [ox, oy] = to_ego(op.position.x, op.position.y);
        if (ox > 2.0 || std::hypot(ox, oy) > 65.0) continue;
        if (in_target(op)) {
          covered_from = std::max(covered_from, ox + 0.5 * o.shape.dimensions.x);
          continue;
        }
        if (o.shape.dimensions.z < 0.9) continue;
        bool own_f = nero_sight_peek_inside() > 0.0 && ox < 0.0 &&
                     std::any_of(sight_cur.begin(), sight_cur.end(), [&](const auto & ll) {
                       return lanelet::utils::isInLanelet(op, ll);
                     });
        // NERO_LC_SIGHT_PEEK_BEHIND=1 (lcperfect-8 2026-12-13, RC-REARVIEW): ego's current lanes begin at (about) ego's own lanelet, so
        // a follower in line behind ego on the route lanelet before it was not "own" and NERO_LC_SIGHT_PEEK never acted for it (sim
        // g01 1213-163032 270-298 s: wl002 11.3 m straight behind at 5.6 m/s, `R view behind 30.3-31.3 m < need 31.4 m ... safe path
        // held` 8 s with `lane centre kept: the lane behind is not seen far enough`, then the give-up; the nine 1213-195442: the
        // follower still in U-turn 2129653 behind the robot). With the switch the route lanelets up to two before the current lanes
        // count too (the follower within 30 m behind). Unset = the car.
        if (!own_f && nero_sight_peek_inside() > 0.0 && nero_sight_peek_behind() && ox < 0.0 && ox > -30.0) {
          for (const auto & ll : sight_behind) {
            if (lanelet::utils::isInLanelet(op, ll)) {
              own_f = true;
              break;
            }
          }
        }
        occ.push_back(
          {autoware_utils::to_polygon2d(op, o.shape), autoware_utils::to_hex_string(o.object_id).substr(0, 8), op.position.x,
           op.position.y, 0.5 * std::hypot(o.shape.dimensions.x, o.shape.dimensions.y), own_f});
        if (own_f && (ss.own_behind < 0.0 || -ox < ss.own_behind)) {
          ss.own_behind = -ox;
          ss.own_id = occ.back().id;
        }
      }
      // lidars in base_link: top (0.43, 0) and the change side's (0.65, +-0.13)
      std::array<std::pair<double, double>, 2> lidars{
        {{0.43, 0.0}, {0.65, direction_ == Direction::LEFT ? 0.135 : -0.12}}};
      std::array<autoware_utils::Point2d, 2> S;
      for (size_t i = 0; i < 2; ++i) {
        S[i] = autoware_utils::Point2d(
          ego.position.x + ec * lidars[i].first - es * lidars[i].second,
          ego.position.y + es * lidars[i].first + ec * lidars[i].second);
      }
      // sample the target lanes' centre lines every metre behind ego's rear (60 m), nearest first
      struct Smp
      {
        double ex;
        autoware_utils::Point2d c, n;
      };
      std::vector<Smp> smp;
      for (const auto & ll : tl) {
        const auto cl = ll.centerline2d();
        for (size_t i = 1; i < cl.size(); ++i) {
          const double ax = cl[i - 1].x(), ay = cl[i - 1].y(), bx = cl[i].x(), by = cl[i].y();
          const double L = std::hypot(bx - ax, by - ay);
          if (L < 1e-3) continue;
          const double ux = (bx - ax) / L, uy = (by - ay) / L;
          for (double t = 0.0; t < L; t += 1.0) {
            const double px = ax + ux * t, py = ay + uy * t;
            const auto [ex, ey] = to_ego(px, py);
            if (ex > -vi.rear_overhang_m || ex < -60.0 - vi.rear_overhang_m || side * ey < 0.5) continue;
            // the near edge: 0.6 m from the centre toward ego
            double nx = -uy, ny = ux;
            if ((ego.position.x - px) * nx + (ego.position.y - py) * ny < 0.0) {
              nx = -nx;
              ny = -ny;
            }
            smp.push_back({ex, autoware_utils::Point2d(px, py), autoware_utils::Point2d(px + 0.6 * nx, py + 0.6 * ny)});
          }
        }
      }
      std::sort(smp.begin(), smp.end(), [](const auto & a, const auto & b) { return a.ex > b.ex; });
      double view = 60.0;
      std::string blocker;
      bool blocker_own = false;
      for (const auto & q : smp) {
        if (q.ex < covered_from) break;  // behind a seen target-lane car: covered
        bool seen = false;
        std::string by;
        bool by_own = false;
        for (size_t si = 0; si < S.size(); ++si) {
          const auto & s = S[si];
          // the side Airy never sees its 4 lowest channels: beyond ~30 m back the target lane is the top lidar's alone
          // (lidarinsert beams_report; research/probe/PROBE_DESIGN.md)
          if (si == 1 && -q.ex > 30.0) continue;
          for (const auto & P : {q.n, q.c}) {
            autoware_utils::LineString2d ray;
            ray.push_back(s);
            ray.push_back(P);
            bool blocked = false;
            const double rx = P.x() - s.x(), ry = P.y() - s.y();
            const double rl2 = std::max(rx * rx + ry * ry, 1e-6);
            for (const auto & oc : occ) {
              // quick reject: the occluder's circle must reach the ray
              const double tq = std::clamp(((oc.cx - s.x()) * rx + (oc.cy - s.y()) * ry) / rl2, 0.0, 1.0);
              if (std::hypot(s.x() + tq * rx - oc.cx, s.y() + tq * ry - oc.cy) > oc.r) continue;
              if (boost::geometry::intersects(ray, oc.poly)) {
                blocked = true;
                by = oc.id;
                by_own = oc.own;
                break;
              }
            }
            if (!blocked) {
              seen = true;
              break;
            }
          }
          if (seen) break;
        }
        if (!seen) {
          view = std::max(0.0, -q.ex - vi.rear_overhang_m);
          blocker = by;
          blocker_own = by_own;
          break;
        }
      }
      ss.view = view;
      ss.need = need;
      ss.v_h = v_h;
      ss.blocker = blocker;
      ss.blocker_own = blocker_own;
      ss.lacking = view < need;
      nero_sight_hold = ss.lacking;
      // release hysteresis: after a short view the lane must stay seen 1.2 s before a change is approved. A car first seen this
      // cycle covers the lane behind it at once (view 60 m) but has no track history yet: lcg5 hid3_v083 approved in that cycle,
      // the approved path read unsafe 0.5 s later and the module braked to 0.5 m/s at -3 m/s2 while the car passed (janky).
      if (ss.lacking) {
        ss.lack_last = now_s;
        ss.ok_since.reset();
      } else {
        if (!ss.ok_since) ss.ok_since = now_s;
        if (
          now_s - ss.lack_last < std::chrono::seconds(5) &&
          now_s - *ss.ok_since < std::chrono::milliseconds(1200)) {
          nero_sight_hold = true;
          if (nero_lc_debug_every("sight_rel_h", 300)) {
            RCLCPP_INFO(logger_, "[NERO_LC_SIGHT] lane seen again: held %.1f s more (release hysteresis)",
              1.2 - std::chrono::duration<double>(now_s - *ss.ok_since).count());
          }
        }
      }
      // <stand release s>: standing with only the sight hold in the way for that long -> the module's own check decides
      if (ss.lacking && nero_safe_or_held && v_e < 0.3) {
        if (!ss.stand_since) ss.stand_since = now_s;
      } else {
        ss.stand_since.reset();
      }
      if (
        sp.stand_release > 0.0 && ss.stand_since &&
        std::chrono::duration<double>(now_s - *ss.stand_since).count() > sp.stand_release) {
        nero_sight_hold = false;
        if (nero_lc_debug_every("sight_rel", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_SIGHT] released after %.0f s standing: view %.1f m < need %.1f m%s%s", sp.stand_release, view,
            need, blocker.empty() ? "" : ", hidden by ", blocker.c_str());
        }
      }
      if (nero_lc_debug_every("sight", 500) || (ss.lacking && nero_safe_or_held && nero_lc_debug_every("sight_h", 250))) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_SIGHT] %s view behind %.1f m %s need %.1f m (v_e %.1f, hidden car %.1f m/s)%s%s%s",
          direction_ == Direction::LEFT ? "L" : "R", view, ss.lacking ? "<" : ">=", need, v_e, v_h,
          blocker.empty() ? "" : ", hidden by ", blocker.c_str(),
          ss.lacking && nero_safe_or_held ? ": safe path held" : "");
      }
    }
  }
  // NERO_LC_ABORT_SMOOTH 5th field: no approval within <settle s> of an abort's end
  bool nero_abort_settle = false;
  {
    const auto & sm = nero_abort_smooth();
    const double t_end = nero_abort_end_s();
    if (sm.on && sm.settle_s > 0.0 && t_end > 0.0 && nero_steady_s() - t_end < sm.settle_s) {
      nero_abort_settle = true;
      if (found_safe_path && nero_lc_debug_every("abort_settle", 500)) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_ABORT_SMOOTH] safe path held: an abort ended %.1f s ago (settle %.1f s)",
          nero_steady_s() - t_end, sm.settle_s);
      }
    }
  }
  // NERO_LC_YIELD_SEEN=<window s>,<decel m/s2>,<history s>,<margin m> (lcturn step 2, Ahmed 29 Nov 21:5x: "only going when the car behind
  // shows a yield"): a change is not approved while a moving car in the target lane behind ego (not ego's own follower) is closing on ego
  // (>= 0.3 m/s faster) inside its priority window (gap < its speed x <window> + <margin>) and has NOT shown a yield over the last
  // <history> s: it slowed by >= <decel> m/s2 on average (a car that slowed below ego + 0.3 m/s is no longer closing). A car outside its window = a clear gap (the
  // module's own checks decide as before); a car not closing is no reason to wait. Only ever holds a change (never approves one the module
  // rejects). Unset = the car. 5th field <accel m/s2> (lcturn sim S5b 1130-011754: a queued car 20 m behind at 0.6 m/s accelerated to
  // 9.3 m/s right after the approval -> abort, peak 1.17 m): a car speeding up by >= <accel> over <history> s is judged on the speed it
  // reaches in <window> s (its rise capped at 3 m/s2) and never counts as yielding; 0 / absent = off.
  // NERO_LC_YIELD_LIKELY=<c> (mainlc-42, QUEUE MAINLC-H6; sim h6yrnc 1210-191936 25.31 s): upstream puts a moving car into
  // target_lane_trailing when ANY of its predicted paths touches the target lanes; map_based_prediction gives a car going straight in
  // the lane BEYOND the target lane a change toward it at low confidence (35cb in the right lane: 0.029, its 10 lane-keeping / turning
  // paths 0.097 each). NERO_LC_TRAILING_LIKELY already leaves such a car out of the change's safety check (unsafe 0), but
  // NERO_LC_YIELD_SEEN and NERO_LC_REAR_ACCEL's young-car hold read the raw list: 35cb, two lanes over, was 'a closing target-lane car,
  // gap 1.3 m' and held the only safe gap (behind d5e1) until the change gave up 0.8 s later (Ahmed merged there in the field). With
  // <c> > 0 those holds (and NERO_LC_ROLL's passing hold, h3) judge the same set as the safety check: a trailing car counts when its body is in the target lanes or the
  // lanes leading into them, or one of its predicted paths of confidence >= <c> enters the target lanes (a car really pulling over gets
  // its change at ~0.77, and its body is in the target lane after ~0.5-0.75 m sideways). Only ever releases these two holds; the
  // module's own checks still decide. Unset / 0 = the car.
  const auto nero_yield_unlikely = [&](const ExtendedPredictedObject & o) -> bool {
    if (nero_yield_likely_c() <= 0.0 || !common_data_ptr_ || !common_data_ptr_->lanes_polygon_ptr) return false;
    double c_in = 0.0;
    if (!nero_trailing_unlikely(*common_data_ptr_->lanes_polygon_ptr, o, c_in)) return false;
    if (nero_lc_debug_every("yield_likely", 1000)) {
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_YIELD_LIKELY] %s left out of the yield / young-car holds: body outside the target lanes, its paths into them at "
        "confidence %.3f < %.2f (= the safety check's set)",
        autoware_utils::to_hex_string(o.uuid).substr(0, 8).c_str(), c_in, nero_yield_likely_c());
    }
    return true;
  };
  bool nero_yield_hold = false;
  {
    struct NeroYieldSeen
    {
      double window{-1.0};
      double decel{0.5};
      double hist{1.0};
      double margin{5.0};
      double accel{0.0};
    };
    static const NeroYieldSeen ys = [] {
      NeroYieldSeen q;
      if (const char * e = std::getenv("NERO_LC_YIELD_SEEN")) {
        std::sscanf(e, "%lf,%lf,%lf,%lf,%lf", &q.window, &q.decel, &q.hist, &q.margin, &q.accel);
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_YIELD_SEEN] on: no approval while a closing car behind in the target lane within its speed x %.1f s + %.0f m has not "
          "slowed >= %.1f m/s2 or opened its gap over %.1f s; a car speeding up >= %.1f m/s2 is judged on its speed in %.1f s (0 = off)",
          q.window, q.margin, q.decel, q.hist, q.accel, q.window);
      }
      return q;
    }();
    if (
      ys.window > 0.0 && nero_safe_or_held && common_data_ptr_ && common_data_ptr_->is_data_available() &&
      common_data_ptr_->is_lanes_available() && !get_target_lanes().empty()) {
      struct Sample
      {
        double t, v, gap;
      };
      static std::unordered_map<const NormalLaneChange *, std::unordered_map<std::string, std::deque<Sample>>> hist_map;
      auto & hm = hist_map[this];
      const double t_now = nero_steady_s();
      const auto & tl = get_target_lanes();
      const auto & cl = get_current_lanes();
      const auto & vi2 = common_data_ptr_->bpp_param_ptr->vehicle_info;
      const double s_ego = lanelet::utils::getArcCoordinates(tl, common_data_ptr_->get_ego_pose()).length;
      const double v_ego = std::max(0.0, getEgoVelocity());
      std::string who;
      double who_gap = 0.0, who_dv = 0.0, who_a = 0.0;
      bool who_follower = false;
      // NERO_LC_BUSY_OWN 3rd field: while the robot holds its own lean, its own follower closing fast is judged here too
      const bool own_follower = [&] {
        if (!nero_busy_own().on || nero_busy_own().follower_dv <= 0.0 || direction_ != Direction::LEFT) return false;
        const auto hl = nero_own_hold_last().find(this);
        if (
          hl == nero_own_hold_last().end() ||
          std::chrono::duration<double>(std::chrono::steady_clock::now() - hl->second).count() > nero_busy_own().follower_s) {
          return false;  // only at the release of this change's own-lean hold
        }
        const auto rit = nero_raw_prev().find(this);
        return rit != nero_raw_prev().end() && rit->second.own_max > 0.3;
      }();
      for (const auto & obj : filtered_objects_.target_lane_trailing) {
        const double v = std::max(0.0, obj.initial_twist.linear.x);
        if (v < 1.0 && ys.accel <= 0.0) continue;
        if (nero_yield_unlikely(obj)) continue;  // NERO_LC_YIELD_LIKELY (unset: nothing)
        bool follower = false;
        if (std::any_of(cl.begin(), cl.end(), [&](const auto & ll) { return lanelet::utils::isInLanelet(obj.initial_pose, ll); })) {
          if (!own_follower) continue;  // ego's own follower
          follower = true;
        }
        const std::string id = autoware_utils::to_hex_string(obj.uuid).substr(0, 8);
        const double so = lanelet::utils::getArcCoordinates(tl, obj.initial_pose).length;
        double gap = s_ego - vi2.rear_overhang_m - (so + 0.5 * obj.shape.dimensions.x);
        {
          // a car behind the target lanes' start projects onto their first point: its arc gap reads "beside" (sim S5b 1130-013042:
          // 547206 at 13.4 m/s 40 m behind was skipped and the change approved -> abort). Then the gap along ego's heading is used.
          const auto & ep = common_data_ptr_->get_ego_pose();
          const auto & q = ep.orientation;
          const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          const double along = (obj.initial_pose.position.x - ep.position.x) * std::cos(yaw) +
                               (obj.initial_pose.position.y - ep.position.y) * std::sin(yaw);
          const double gap_xy = -along - vi2.rear_overhang_m - 0.5 * obj.shape.dimensions.x;
          if (gap < -1.0 && gap_xy > 0.0) gap = gap_xy;
        }
        auto & dq = hm[id];
        dq.push_back({t_now, v, gap});
        while (!dq.empty() && t_now - dq.front().t > 3.0 * ys.hist) dq.pop_front();
        // the sample about <hist> s ago
        const Sample * old = nullptr;
        for (const auto & q : dq) {
          if (t_now - q.t >= ys.hist) old = &q;
        }
        double a = 0.0;  // slowing (> 0) / speeding up (< 0) over <hist> s
        if (old != nullptr) a = (old->v - v) / std::max(t_now - old->t, 1e-3);
        bool speeding = ys.accel > 0.0 && old != nullptr && -a >= ys.accel;
        if (const double ra = nero_rear_accel_of(autoware_utils::to_hex_string(obj.uuid)); ra > 0.0 && !speeding) {
          speeding = true;  // NERO_LC_REAR_ACCEL: measured speeding up on a shorter history; judged on the speed it reaches
          a = -ra;
        }
        const double v_j = speeding ? v + std::min(-a, 3.0) * ys.window : v;  // the speed it is judged on
        const double win = std::max(ys.window, nero_busy_window_s(this));  // NERO_LC_BUSY_CLEAR 2nd field (busy part)
        if (v_j < 1.0) continue;
        const double dv = v_j - v_ego;
        if (gap < -1.0 || gap > v_j * win + ys.margin || dv < 0.3) continue;  // beside / far / not closing
        if (follower && dv < nero_busy_own().follower_dv) continue;  // NERO_LC_BUSY_OWN: a follower keeping pace stays behind
        // a yield = the car's own slowing. Not "its gap grew": a car closing now cannot have opened its gap by yielding, and on a curve
        // the gap grows by geometry alone (sim ls_uturn 1130-021622: b2d10a closing at 7.2 m/s on the U-turn exit read as yielding, the
        // right change was approved in front of it, it passed 0.31 m away).
        bool yielded = false;
        if (old != nullptr && !speeding) {
          yielded = a >= ys.decel;
        }
        if (!yielded) {
          if (who.empty() || gap < who_gap) {
            who = id;
            who_gap = gap;
            who_dv = dv;
            who_a = a;
            who_follower = follower;
          }
        }
      }
      // forget cars not seen for a while
      for (auto it = hm.begin(); it != hm.end();) {
        if (it->second.empty() || t_now - it->second.back().t > 5.0) {
          it = hm.erase(it);
        } else {
          ++it;
        }
      }
      if (!who.empty()) {
        nero_yield_hold = true;
        if (nero_lc_debug_every("yield_seen", 500)) {
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_YIELD_SEEN] safe path held: %s closing at %.1f m/s, gap %.1f m inside its window, no yield seen (slowing %.2f m/s2)%s",
            who.c_str(), who_dv, who_gap, who_a,
            who_follower ? " [NERO_LC_BUSY_OWN] the robot's own follower, the robot holds its lean: it may pull out to pass" : "");
        }
      }
    }
  }
  // NERO_LC_BUSY_CLEAR=<m> (lclate 2026-11-30, QUEUE LCLATE-1129; Fable research/fable_s5brake/REPORT.md): a LEFT change requested early
  // by the commit zone's busy-lane extension (NERO_LC_COMMIT_ZONE 3rd field: ego farther from the lane end than D0 + D1 x changes) is
  // not approved while the previous module's path (static avoidance) puts the body over the target-side lane line anywhere within
  // <m> ahead. An approved change that aborts there masks static avoidance with its frozen abort path; static avoidance's own "the
  // plan leaves the lane" verdict (a car behind in the target lane) then puts it back to waiting approval, its stop lands on the robot
  // and it is deleted with the failed change: obstacle_stop braked at -3.4 m/s2 half across the line (sim S5 1130-050914 35.4-37.4 s,
  // static avoidance shifting 1.60 m round 5823). Inside the base zone the change is the car's. Unset / 0 = the car.
  // NERO_LC_REAR_ACCEL 6th field <young_s> (lcfinish-3 2026-12-01; sim S5 l2 1201-103359 / 104234: approved 0.3-0.5 s after d31706 was
  // first published 30 m behind, before its speeding up could be measured -> abort at 21.3 s, 0.14 -> 0.82 m): a moving target-lane car
  // behind the robot (not in its lanes, <= 60 m) whose speed history is younger than <young_s> holds the approval (the safe count
  // restarts); its motion is judged once measured. Only holds, never approves.
  bool nero_young_hold = false;
  if (const auto & rc = nero_rear_accel_cfg(); rc.on && rc.young_s > 0.0 && found_safe_path && common_data_ptr_ &&
                                                common_data_ptr_->is_lanes_available()) {
    const auto & cl = get_current_lanes();
    for (const auto & obj : filtered_objects_.target_lane_trailing) {
      const double v = std::hypot(obj.initial_twist.linear.x, obj.initial_twist.linear.y);
      if (v < 1.0 || obj.dist_from_ego >= 0.0 || obj.dist_from_ego < -60.0) continue;
      if (nero_yield_unlikely(obj)) continue;  // NERO_LC_YIELD_LIKELY (unset: nothing)
      if (std::any_of(cl.begin(), cl.end(), [&](const auto & ll) { return lanelet::utils::isInLanelet(obj.initial_pose, ll); })) {
        continue;
      }
      const std::string uid = autoware_utils::to_hex_string(obj.uuid);
      const double age = nero_rear_accel_age(uid);
      if (age >= 0.0 && age < rc.young_s) {
        nero_young_hold = true;
        if (nero_lc_debug_every("rear_young", 500)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_REAR_ACCEL] safe path held: %s first seen %.2f s ago %.1f m behind at %.1f m/s (motion not measured yet)",
            uid.substr(0, 6).c_str(), age, -obj.dist_from_ego, v);
        }
        break;
      }
    }
  }
  bool nero_busy_clear_hold = false;
  {
    static const double busy_clear_m = [] {
      const char * e = std::getenv("NERO_LC_BUSY_CLEAR");
      return e != nullptr ? std::max(0.0, std::atof(e)) : 0.0;
    }();
    const auto bp = nero_busy_part().find(this);
    if (
      busy_clear_m > 0.0 && found_safe_path && type_ == LaneChangeModuleType::NORMAL && direction_ == Direction::LEFT &&
      bp != nero_busy_part().end() &&
      std::chrono::steady_clock::now() - bp->second.when < std::chrono::milliseconds(500) &&
      bp->second.to_end > bp->second.base_zone + 3.0 && common_data_ptr_ && common_data_ptr_->is_data_available() &&
      common_data_ptr_->is_lanes_available() && !common_data_ptr_->lanes_ptr->current.empty()) {
      double over = 0.0, at = 0.0, shift = 0.0, shift_at = 0.0;
      nero_busy_shift_ahead(busy_clear_m, shift, shift_at, over, at);
      const bool toward = (over > 0.05 || std::abs(shift) > 0.3) && nero_busy_shift_toward();  // NERO_LC_BUSY_TOWARD
      if (toward) {
        static double tl = 0.0;
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (now - tl > 1.0) {
          tl = now;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_BUSY_TOWARD] safe path not held: the previous module's path is shifted %+.2f m %.1f m ahead toward the target "
            "lane (body %.2f m over the left line at %.1f m), none away: the change's own checks decide (found safe %d)",
            shift, shift_at, std::max(0.0, over), at, found_safe_path ? 1 : 0);
        }
      }
      const double own_lean = nero_busy_own_hold();  // NERO_LC_BUSY_OWN: the last change holding its own lean
      // NERO_LC_BUSY_OWN 5th field: a measured yielder behind in the target lane releases the own-lean hold near the base zone
      std::string own_yielder;
      if (
        own_lean > 0.0 && nero_busy_own().yield_release_m > 0.0 && bp->second.to_end <= nero_busy_own().yield_release_m &&
        !((over > 0.05 || std::abs(shift) > 0.3) && !toward)) {
        const double now_y = nero_tail_now(clock_);
        for (const auto & o : filtered_objects_.target_lane_trailing) {
          const std::string uid = autoware_utils::to_hex_string(o.uuid);  // = nero_cf_hex (R79's history key)
          const auto it = nero_r79_hist().find(uid);
          if (
            it != nero_r79_hist().end() && it->second.held && !it->second.h.empty() && now_y - it->second.h.back()[0] < 0.3 &&
            nero_rear_accel_of(uid) <= 0.0) {
            own_yielder = uid.substr(0, 6);
            break;
          }
        }
        if (!own_yielder.empty()) {
          nero_own_release_last()[this] = std::chrono::steady_clock::now();
          static double yl = 0.0;
          const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
          if (now - yl > 1.0) {
            yl = now;
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_BUSY_OWN] own-lean hold released: %s holds for the robot (NERO_LC_R79_YIELD), lane end in %.0f m <= %.0f m: the "
              "change goes on its own checks (found safe %d)",
              own_yielder.c_str(), bp->second.to_end, nero_busy_own().yield_release_m, found_safe_path ? 1 : 0);
          }
        }
      }
      if (own_lean > 0.0 && own_yielder.empty() && !((over > 0.05 || std::abs(shift) > 0.3) && !toward)) {
        nero_busy_clear_hold = true;
        nero_own_hold_last()[this] = std::chrono::steady_clock::now();  // NERO_LC_BUSY_OWN 3rd / 4th field
        static double ol = 0.0;
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (now - ol > 1.0) {
          ol = now;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_BUSY_OWN] safe path held: lane end in %.0f m > base zone %.0f m (busy extension), the last change holds its own "
            "lean (%.2f m ahead; the previous module's path %+.2f m) and waits for the base zone, lamp on",
            bp->second.to_end, bp->second.base_zone, own_lean, shift);
        }
      }
      if ((over > 0.05 || std::abs(shift) > 0.3) && !toward) {
        nero_busy_clear_hold = true;
        static double bl = 0.0;
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (now - bl > 1.0) {
          bl = now;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_BUSY_CLEAR] safe path held: lane end in %.0f m > base zone %.0f m (busy extension) and the previous module's "
            "path is shifted %+.2f m off the lane centre %.1f m ahead (body %.2f m over the left line at %.1f m): an avoidance shift",
            bp->second.to_end, bp->second.base_zone, shift, shift_at, std::max(0.0, over), at);
        }
      }
    }
  }
  c.n = (found_safe_path && !nero_hold_for_passing && !nero_sight_hold && !nero_abort_settle && !nero_yield_hold && !nero_young_hold &&
         !nero_busy_clear_hold)
          ? c.n + 1
          : 0;
  if (
    found_safe_path && nero_hold_for_passing && !nero_sight_hold && !nero_abort_settle && !nero_yield_hold && !nero_young_hold &&
    !nero_busy_clear_hold && !nero_commit_wait) {
    nero_passing_only_last()[this] = now;  // NERO_LC_GIVEUP_COUNTING (read only with the switch)
  }
  if (nero_busy_search().hold && !nero_bs_skipped) {
    // NERO_LC_BUSY_SEARCH <hold>: a searched cycle that found a safe path but whose count a hold restarted
    nero_busy_rot()[this].held_reset = found_safe_path && c.n == 0;
  }
  status_.is_safe = found_safe_path && !nero_hold_for_passing && !nero_commit_wait && !nero_sight_hold && !nero_young_hold &&
                    !nero_abort_settle && !nero_yield_hold && !nero_busy_clear_hold && c.n >= min_safe_cycles;
  // keepright-3: a keep-right change crosses only from the drift held <lean s> at the line, with the rear view gate passing now
  if (status_.is_safe && nero_kr_hold_approval()) {
    status_.is_safe = false;
  }
  // NERO_LC_APPROVE_CHECK=<mode> (lc2check 2026-12-01, QUEUE LC2CHECK-1201; sim S5 1201-103035 65.26 / 66.05 s): the change was approved
  // on the candidate check (`[NERO_LC_SHIFTER] L ACCEPT`, 4d6006 26 m behind at 8.0 m/s let out of the RSS by NERO_LC_R79's S_crit) and the
  // approved path's own check called it unsafe 0.8 s later (`approved path unsafe (abort rss ...): 4d6006 ... rss 6.9 min_lon 8.2 gap
  // 9.9`) -> abort, an out-and-back (~1 in 4 S5 runs, every stack). The two checks are the same function with different inputs (the ego
  // prediction, the RSS set, R79's choosing margin). With the switch the path about to be approved must also pass the check it will be
  // held to once approved: isApprovedPathSafe() on it, this cycle's data; unsafe -> the approval waits (the lean is held, the search goes
  // on). The approved path's check itself is unchanged. 1 = act, 2 = log only (the verdict next to each approval). Unset = the car.
  {
    static const int approve_check = [] {
      const char * e = std::getenv("NERO_LC_APPROVE_CHECK");
      return e != nullptr ? std::atoi(e) : 0;
    }();
    if (approve_check > 0 && status_.is_safe && status_.is_valid_path) {
      std::string why;
      bool unsafe = nero_approve_check_unsafe(why);
      if (!unsafe && nero_approve_preview_refuses(status_.lane_change_path, why)) {
        unsafe = true;
        why = "preview " + why;
      }
      if (!unsafe && nero_lead_approve_refuses(why)) {  // NERO_LC_LEAD_APPROVE (unset: nothing)
        unsafe = true;
      }
      if (unsafe && approve_check == 1) {
        status_.is_safe = false;
        c.n = 0;
      }
      if (unsafe ? nero_lc_debug_every("approve_check_u", 300) : (approve_check == 2 && nero_lc_debug_every("approve_check_s", 300))) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_APPROVE_CHECK] %s %s: the approved-path check on the chosen path (prepare %.1f s, v %.2f): %s%s",
          direction_ == Direction::LEFT ? "L" : "R",
          unsafe ? (approve_check == 1 ? "safe path held" : "would hold (log only)") : "passes",
          status_.lane_change_path.info.duration.prepare, getEgoVelocity(), unsafe ? "UNSAFE " : "safe", unsafe ? why.c_str() : "");
      }
    }
  }
  // NERO_LC_PATH_CLEAR=<gap m>[,<mode>] (lchold 2026-12-03, QUEUE LCHOLD5823-1203; sim S5 1203-194802 35.11 s): the waiting left change
  // was approved 19 m before car 5823, which stood in the robot's own lane (static avoidance passing it in lane at its hard margin), and
  // in the same cycle obstacle_stop put its stop on 5823 (STOP@10.95 m): the approved path's footprint did not clear the standing car.
  // The robot slowed on its frozen path, a car behind then made the path unsafe, NERO_LC_ABORT_ROOM refused the abort (5823 inside the
  // return length) and NERO_BPP_ABORT_KEEP_SOA held it: a stand until the target lane's stream ended (lczone 174131 / 212633 / 214515 the
  // same). No lane_change check looks at a standing object in the CURRENT lane against the path (upstream neither). With the switch the
  // path about to be approved must keep at least <gap> m between the robot's footprint and every standing object that touches the
  // current lanes, from the robot to the end of its lane changing: closer -> the approval waits (the lean is held, the search goes on;
  // static avoidance keeps its in-lane pass, the change comes once the path clears). The approved path is not touched (no new cancel or
  // abort). 1 = act (default), 2 = log only (the gap next to each approval). Unset = the car.
  {
    struct PathClear
    {
      double gap{-1.0};
      int mode{1};
    };
    static const PathClear path_clear = [] {
      PathClear p;
      if (const char * e = std::getenv("NERO_LC_PATH_CLEAR"); e != nullptr) {
        p.gap = std::atof(e);
        if (const char * c = std::strchr(e, ','); c != nullptr) p.mode = std::atoi(c + 1);
      }
      return p;
    }();
    if (path_clear.gap > 0.0 && status_.is_safe && status_.is_valid_path && status_.lane_change_path.path.points.size() >= 2) {
      using utils::path_safety_checker::filter::velocity_filter;
      const auto & lanes_polygon = *common_data_ptr_->lanes_polygon_ptr;
      const auto stopped_th = common_data_ptr_->lc_param_ptr->safety.th_stopped_object_velocity;
      std::vector<const ExtendedPredictedObject *> standing;
      const auto consider = [&](const auto & objs) {
        for (const auto & o : objs) {
          if (o.dist_from_ego + 0.5 * o.shape.dimensions.x < -2.0 || o.dist_from_ego - 0.5 * o.shape.dimensions.x > 60.0) continue;
          if (!velocity_filter(o.initial_twist, -std::numeric_limits<double>::epsilon(), stopped_th)) continue;
          if (boost::geometry::disjoint(o.initial_polygon, lanes_polygon.current)) continue;
          standing.push_back(&o);
        }
      };
      consider(filtered_objects_.current_lane);
      consider(filtered_objects_.others);
      if (!standing.empty()) {
        const auto & pts = status_.lane_change_path.path.points;
        const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
        const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
        const auto & lc_end = status_.lane_change_path.info.lane_changing_end.position;
        double s = 0.0;
        double min_d = std::numeric_limits<double>::max();
        double min_s = 0.0;
        const ExtendedPredictedObject * min_o = nullptr;
        for (size_t i = i0; i < pts.size(); ++i) {
          if (i > i0) s += autoware_utils::calc_distance2d(pts.at(i - 1), pts.at(i));
          const auto fp = utils::lane_change::get_ego_footprint(pts.at(i).point.pose, vi);
          for (const auto * o : standing) {
            const double d = boost::geometry::distance(fp, o->initial_polygon);
            if (d < min_d) {
              min_d = d;
              min_s = s;
              min_o = o;
            }
          }
          if (autoware_utils::calc_distance2d(pts.at(i).point.pose.position, lc_end) < 1.0) break;
        }
        const bool hold = min_o != nullptr && min_d < path_clear.gap;
        if (hold && path_clear.mode == 1) {
          status_.is_safe = false;
          c.n = 0;
        }
        static std::chrono::steady_clock::time_point last_log{};
        const auto now = std::chrono::steady_clock::now();
        if (min_o != nullptr && now - last_log > std::chrono::milliseconds(hold ? 300 : 1000)) {
          last_log = now;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_PATH_CLEAR] %s %s: the path to approve passes standing %s (%.1f m ahead) at %.2f m, %.1f m along (%s %.2f m; "
            "prepare %.1f s, v %.2f, %zu standing)",
            direction_ == Direction::LEFT ? "L" : "R",
            hold ? (path_clear.mode == 1 ? "safe path held" : "would hold (log only)") : "passes",
            autoware_utils::to_hex_string(min_o->uuid).substr(0, 6).c_str(), min_o->dist_from_ego, min_d, min_s,
            hold ? "<" : ">=", path_clear.gap, status_.lane_change_path.info.duration.prepare, getEgoVelocity(),
            standing.size());
        }
      }
    }
  }
  nero_abort_clear_check(c.n);  // NERO_LC_ABORT_CLEAR (unset: nothing)
  status_.lane_change_path.path.header = getRouteHeader();
}

// NERO_LC_ABORT_CLEAR=<gap m>[,<mode>[,<v_min m/s>[,<v_parked m/s>[,<close m>]]]] (abortsoa 2026-12-04 / 12-07, QUEUE ABORTINTO5823-1203; sim S5 no831e3c, 5 of ~40
// READY draws of 12-03 + forced e50 / e51 / e53 of 12-07): the waiting left change is approved 34-46 m before parked car 5823 while static
// avoidance still drives its REGISTERED line (made for car 901c; 225802: approval cycle 29.48, static avoidance's first plan for 5823 at
// 29.86 with `targets 1` = 901c only, 5823 first seen 27.96, obstacle_stop on 5823 for that path from 27.99). The approval locks static
// avoidance on that line, which passes 5823 at ~0.45 m centre-to-box (a ~0.05 m body gap; 5823's hard need is 0.71). A fast car behind
// (the field's 2d25, 16 m/s) makes the approved path unsafe 0.5-3.5 s later; the abort (NERO_LC_ABORT_SMOOTH, re-based on the previous
// output by NERO_BPP_ABORT_KEEP_SOA bit 4, as upstream's abort returns to the previous module's path) brings the robot back onto that
// line: obstacle_stop on 5823 (225802: STOP@8.4 m at 5.0 m/s, -3.8 m/s2, then a 13 s stand). Upstream's abort has no object check and no
// lane_change check looks at the path an abort returns to.
// With the switch, while the robot drives at >= <v_min> (default 2.0 m/s; slower, an abort onto such a line is a gentle obstacle_stop and
// a lane end is never held), the path about to be approved by a NORMAL lane change (not avoidance_by_lane_change: its previous output
// runs through the car it passes) is approved only when the path an abort of it would return to (this cycle's previous module output,
// the module's own written lean taken out) keeps at least <gap> m between the robot's footprint (walked every 0.5 m: static avoidance's
// output is resampled every 4 m) and every PARKED vehicle (CAR / TRUCK / BUS / TRAILER / MOTORCYCLE / UNKNOWN, |v| <=
// max(safety.th_stopped_object_velocity, <v_parked>) (default 1.0 m/s, the stock threshold: the car's 0.3 left out a parked car whose
// first field-track rows carried 0.27-0.43 m/s of tracker jitter, the approval came 0.8 s after it appeared; sim 1207-170520), touching
// the current lanes, isParkedObject by the delay parameters = beside the lane centre, not a
// queue in it) from the robot to the end of the change's lane changing + the stock abort return length (max(v, min_lc_v) x
// (cancel.delta_time + cancel.duration)), at most 80 m: closer -> the approval waits (the lean and the lamp held, the search goes on;
// static avoidance, not locked, plans and registers its in-lane pass; the change comes once the path it would return to clears the car,
// or after it, as in the field). The approved path, its checks, the abort and obstacle_stop are untouched.
// v5 (5th field <close>, default 1.0 m; only with NERO_LC_ABORT_ROOM set, which refuses an abort with a standing car inside its
// return): a parked car that path passes closer than <close> and whose rear lies within the abort's return + NERO_LC_ABORT_ROOM's margin
// + 2 s of travel holds the approval too (forced e53 1207-172323).
// v4: a car that held an approval keeps holding it until the robot has passed it (its front behind base_link; released early when it
// moves or is not seen for 1 s): beside it NERO_LC_ABORT_ROOM refuses every abort, and an approval given there can stand the robot on the
// approved path next to it (forced e51 1207-171958).
// v6 (6th field <pass> m > 0, abortsoa 2026-12-07; S5 1207-175014 / 175414 / 181633): v4 and v5 held every approval inside the
// refusal reach of a closely passed parked car (S5: 5823 from ~35-45 m out), and the target lane's stream then took the change after
// it past U-turn 2123447's #8 place (old runner 5/8 against READY 2/3 the same day). v6 removes the refusal instead: NERO_LC_ABORT_ROOM
// gate A lets the abort go where the path it returns to (NERO_BPP_ABORT_KEEP_SOA bit 4: the previous output) passes the standing car
// by >= <pass> (static avoidance's registered in-lane pass; the field's), and v4 / v5 are off; the gap test above stays (it holds the
// approval while that path does NOT clear the car: the first wrong stage).
// 1 = act (default), 2 = log only (the gap next to each approval). Unset / <= 0 = the car.
namespace
{
struct NeroAbortClearCfg
{
  double gap{-1.0};
  int mode{1};
  double v_min{2.0};
  double v_parked{1.0};
  double close{1.0};
  double room{-1.0};  // NERO_LC_ABORT_ROOM's margin (< 0: unset, no close-pass hold)
  double pass{-1.0};  // v6 (6th field): gate A lets an abort return onto a previous output that clears the car by >= pass; v4 / v5 off
  double creep{1.0};  // 8th field (v10): the firm return's planning speed + the abort's speed cap over it (m/s)
  int real{0};  // 7th field (v7): 1 = gate A's exemption measures the abort's own return path (calcAbortPath's profile); 2 (v8):
                //   and where the gentle return passes closer than <pass>, the firm one that does (calcAbortPath then makes it);
                //   3 (v9): always the firm return beside a standing car (measured and made); 4 (v10): that firm return planned at
                //   <creep> m/s and the abort's speed capped at it over the return, when the robot moves <= creep + 1 m/s
};
const NeroAbortClearCfg & nero_abort_clear_cfg()
{
  static const NeroAbortClearCfg cfg = [] {
    NeroAbortClearCfg k;
    if (const char * e = std::getenv("NERO_LC_ABORT_CLEAR"); e != nullptr && *e != '\0') {
      k.gap = std::atof(e);
      if (const char * c1 = std::strchr(e, ','); c1 != nullptr) {
        k.mode = std::atoi(c1 + 1);
        if (const char * c2 = std::strchr(c1 + 1, ','); c2 != nullptr) {
          k.v_min = std::atof(c2 + 1);
          if (const char * c3 = std::strchr(c2 + 1, ','); c3 != nullptr) {
            k.v_parked = std::atof(c3 + 1);
            if (const char * c4 = std::strchr(c3 + 1, ','); c4 != nullptr) {
              k.close = std::atof(c4 + 1);
              if (const char * c5 = std::strchr(c4 + 1, ','); c5 != nullptr) {
                k.pass = std::atof(c5 + 1);
                if (const char * c6 = std::strchr(c5 + 1, ','); c6 != nullptr) {
                  k.real = std::atoi(c6 + 1);
                  if (const char * c7 = std::strchr(c6 + 1, ','); c7 != nullptr) k.creep = std::max(0.5, std::atof(c7 + 1));
                }
              }
            }
          }
        }
      }
      if (const char * r = std::getenv("NERO_LC_ABORT_ROOM"); r != nullptr && *r != '\0' && std::string(r) != "0") {
        k.room = std::max(0.0, std::atof(r));
      }
      if (k.gap > 0.0 && k.pass > 0.0) {
        std::fprintf(
          stderr, "[NERO_LC_ABORT_CLEAR] v6: NERO_LC_ABORT_ROOM gate A lets an abort return onto the previous output where it clears a "
          "standing car by >= %.2f m; no hold until passed (v4) and no close-pass hold (v5); measured on %s\n", k.pass,
          k.real == 4 ? "the abort's own firm return, planned at the creep speed with the abort's speed capped over it when the robot is slow (v10)" :
          k.real == 3 ? "the abort's own firm return, which it then takes (v9)" :
          k.real == 2 ? "the abort's own return, the firm one where the gentle one passes closer (v8)" :
          k.real == 1 ? "the abort's own return (v7: calcAbortPath's profile on the previous output)" :
                        "the previous output shifted by 0, 1/2 and all of the robot's offset");
      }
      if (k.gap > 0.0) {
        std::fprintf(
          stderr, "[NERO_LC_ABORT_CLEAR] v5: close pass %.2f m within the abort-refused reach (NERO_LC_ABORT_ROOM margin %.1f m%s)\n",
          k.close, k.room, k.room < 0.0 ? ": unset, no close-pass hold" : "");
        std::fprintf(
          stderr, "[NERO_LC_ABORT_CLEAR] on: at >= %.1f m/s an approval waits while the path an abort returns to passes a parked vehicle "
          "(<= %.1f m/s) closer than %.2f m (mode %d: %s; normal lane change only)\n", k.v_min, k.v_parked, k.gap, k.mode,
          k.mode == 1 ? "act" : "log only");
      }
    }
    return k;
  }();
  return cfg;
}
}  // namespace

void NormalLaneChange::nero_abort_clear_check(int & safe_count)
{
  const auto & cfg = nero_abort_clear_cfg();
  if (cfg.gap <= 0.0 || type_ != LaneChangeModuleType::NORMAL || !status_.is_safe || !status_.is_valid_path) return;
  const double v = getEgoVelocity();
  if (v < cfg.v_min) return;
  const auto & lcp = status_.lane_change_path;
  const auto & pts = prev_module_output_.path.points;
  if (lcp.path.points.size() < 2 || pts.size() < 2) return;

  using L = autoware_perception_msgs::msg::ObjectClassification;
  using utils::path_safety_checker::filter::velocity_filter;
  const auto & lanes_polygon = *common_data_ptr_->lanes_polygon_ptr;
  const auto & lc_param = *common_data_ptr_->lc_param_ptr;
  const auto stopped_th = std::max(lc_param.safety.th_stopped_object_velocity, cfg.v_parked);
  const auto & rh = *common_data_ptr_->route_handler_ptr;
  std::vector<const ExtendedPredictedObject *> parked;
  // why the cars in reach were left out (the log): moving, off the current lanes, not parked (in the lane centre: a queue)
  int n_moving = 0, n_off = 0, n_unparked = 0;
  std::string left_out;
  const auto note = [&](const ExtendedPredictedObject & o, const char * why) {
    if (left_out.size() < 160) {
      char b[64];
      std::snprintf(
        b, sizeof(b), "%s%s %.0fm %s", left_out.empty() ? "" : ", ", autoware_utils::to_hex_string(o.uuid).substr(0, 4).c_str(),
        o.dist_from_ego, why);
      left_out += b;
    }
  };
  const auto consider = [&](const auto & objs) {
    for (const auto & o : objs) {
      const auto lb = o.classification.label;
      if (lb != L::CAR && lb != L::TRUCK && lb != L::BUS && lb != L::TRAILER && lb != L::MOTORCYCLE && lb != L::UNKNOWN) continue;
      if (o.dist_from_ego + 0.5 * o.shape.dimensions.x < -2.0 || o.dist_from_ego - 0.5 * o.shape.dimensions.x > 80.0) continue;
      if (!velocity_filter(o.initial_twist, -std::numeric_limits<double>::epsilon(), stopped_th)) {
        ++n_moving;
        if (o.dist_from_ego < 60.0) {
          char why[24];
          std::snprintf(why, sizeof(why), "moving %.1f", std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y));
          note(o, why);
        }
        continue;
      }
      if (boost::geometry::disjoint(o.initial_polygon, lanes_polygon.current)) {
        ++n_off;
        continue;
      }
      if (!utils::lane_change::isParkedObject(
            prev_module_output_.path, rh, o, lc_param.delay.min_road_shoulder_width, lc_param.delay.th_parked_vehicle_shift_ratio,
            stopped_th)) {
        ++n_unparked;
        note(o, "unparked");
        continue;
      }
      parked.push_back(&o);
    }
  };
  consider(filtered_objects_.current_lane);
  consider(filtered_objects_.others);

  // v4: a car this check has held an approval for keeps holding it until the robot has passed it (its front behind base_link): once
  // static avoidance has registered its in-lane pass the path an abort returns to clears that car, but an approval given then comes
  // beside it, where NERO_LC_ABORT_ROOM refuses every abort (the car inside the return): an unsafe moment held the robot on the approved
  // path 3.7 m behind 5823 and the car itself then kept that path unsafe to the end (forced e51 1207-171958, a 30 s stand; READY there:
  // the abort onto 5823, no stand). Held, the robot passes it in its lane on static avoidance's line and changes after, as in the field.
  // Released when the car is passed, moves (> v_parked), or is not seen for 1 s.
  struct Sticky
  {
    std::string uuid;
    std::chrono::steady_clock::time_point seen{};
    std::chrono::steady_clock::time_point logged{};
  };
  static std::unordered_map<const void *, Sticky> sticky_map;
  auto & sk = sticky_map[this];
  const auto now_st = std::chrono::steady_clock::now();
  if (!sk.uuid.empty()) {
    const ExtendedPredictedObject * so = nullptr;
    const auto find = [&](const auto & objs) {
      for (const auto & o : objs) {
        if (so == nullptr && autoware_utils::to_hex_string(o.uuid) == sk.uuid) so = &o;
      }
    };
    find(filtered_objects_.current_lane);
    find(filtered_objects_.others);
    find(filtered_objects_.target_lane_leading.stopped);
    find(filtered_objects_.target_lane_leading.stopped_at_bound);
    find(filtered_objects_.target_lane_leading.moving);
    find(filtered_objects_.target_lane_trailing);
    if (so != nullptr) sk.seen = now_st;
    const bool lost = so == nullptr && now_st - sk.seen > std::chrono::milliseconds(1000);
    const bool passed = so != nullptr && so->dist_from_ego + 0.5 * so->shape.dimensions.x < 0.0;
    const bool moving = so != nullptr && !velocity_filter(so->initial_twist, -std::numeric_limits<double>::epsilon(), stopped_th);
    if (lost || passed || moving) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_CLEAR] %s hold on parked %s released: %s", direction_ == Direction::LEFT ? "L" : "R",
        sk.uuid.substr(0, 6).c_str(), lost ? "not seen for 1 s" : (passed ? "passed (its front behind the robot)" : "it moves"));
      sk = Sticky{};
    } else {
      if (cfg.mode == 1) {
        status_.is_safe = false;
        safe_count = 0;
      }
      if (now_st - sk.logged > std::chrono::milliseconds(1000)) {
        sk.logged = now_st;
        RCLCPP_INFO(
          logger_, "[NERO_LC_ABORT_CLEAR] %s %s until the robot has passed parked %s (%.1f m ahead; the abort would be refused beside it)",
          direction_ == Direction::LEFT ? "L" : "R", cfg.mode == 1 ? "safe path held" : "would hold (log only)", sk.uuid.substr(0, 6).c_str(),
          so != nullptr ? so->dist_from_ego : -1.0);
      }
      return;
    }
  }

  if (parked.empty()) {
    static std::chrono::steady_clock::time_point last_none{};
    const auto now0 = std::chrono::steady_clock::now();
    if (cfg.mode == 2 && n_unparked > 0 && now0 - last_none > std::chrono::milliseconds(1000)) {
      last_none = now0;
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_CLEAR] %s no parked car in reach (left out: moving %d, off the current lanes %d, not parked %d: %s)",
        direction_ == Direction::LEFT ? "L" : "R", n_moving, n_off, n_unparked, left_out.c_str());
    }
    return;
  }

  // the window: the change's own reach to the end of its lane changing + the stock abort return length
  double to_lc_end = 0.0;
  {
    const auto & lp = lcp.path.points;
    const size_t j0 = autoware::motion_utils::findNearestIndex(lp, getEgoPosition());
    const auto & lc_end = lcp.info.lane_changing_end.position;
    for (size_t j = j0 + 1; j < lp.size(); ++j) {
      to_lc_end += autoware_utils::calc_distance2d(lp.at(j - 1), lp.at(j));
      if (autoware_utils::calc_distance2d(lp.at(j).point.pose.position, lc_end) < 1.0) break;
    }
  }
  const double ret = std::max(lc_param.trajectory.min_lane_changing_velocity, v) *
                     (lc_param.cancel.delta_time + lc_param.cancel.duration);
  const double s_end = std::min(to_lc_end + ret, 80.0);

  // the previous module's poses as it gave them (NERO_LC_BUSY_OWN: this module's own lean taken out, when this cycle wrote one)
  const std::vector<geometry_msgs::msg::Pose> * raw = nullptr;
  if (const auto rit = nero_raw_prev().find(this); rit != nero_raw_prev().end() && rit->second.poses.size() == pts.size()) {
    raw = &rit->second.poses;
  }
  const auto pose_at = [&](const size_t i) -> const geometry_msgs::msg::Pose & {
    return raw != nullptr ? (*raw)[i] : pts.at(i).point.pose;
  };
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
  constexpr double step = 0.5;
  double s = 0.0, min_d = std::numeric_limits<double>::max(), min_s = 0.0;
  const ExtendedPredictedObject * min_o = nullptr;
  std::vector<double> d_car(parked.size(), std::numeric_limits<double>::max());  // v5: each car's closest pass
  const auto test = [&](const geometry_msgs::msg::Pose & pose, const double s_here) {
    const auto fp = utils::lane_change::get_ego_footprint(pose, vi);
    for (size_t ci = 0; ci < parked.size(); ++ci) {
      const auto * o = parked[ci];
      const double d = boost::geometry::distance(fp, o->initial_polygon);
      d_car[ci] = std::min(d_car[ci], d);
      if (d < min_d) {
        min_d = d;
        min_s = s_here;
        min_o = o;
      }
    }
  };
  test(pose_at(i0), 0.0);
  for (size_t i = i0 + 1; i < pts.size() && s < s_end; ++i) {
    const auto & pa = pose_at(i - 1);
    const auto & pb = pose_at(i);
    const double seg = autoware_utils::calc_distance2d(pa, pb);
    if (seg < 1e-3) continue;
    const int n = std::max(1, static_cast<int>(std::ceil(seg / step)));
    for (int k = 1; k <= n && s + seg * k / n <= s_end + step; ++k) {
      test(autoware_utils::calc_interpolated_pose(pa, pb, static_cast<double>(k) / n, false), s + seg * k / n);
    }
    s += seg;
  }
  if (min_o == nullptr) return;
  const bool hold = min_d < cfg.gap;
  if (hold && cfg.mode == 1) {
    status_.is_safe = false;
    safe_count = 0;
  }
  if (hold && cfg.pass <= 0.0) {  // v4: held until passed (above); v6: off
    sk.uuid = autoware_utils::to_hex_string(min_o->uuid);
    sk.seen = now_st;
  }
  // v5: a parked car the path an abort returns to passes closer than <close> whose rear lies within NERO_LC_ABORT_ROOM's refusal reach
  // (the abort's return + its margin) plus 2 s of travel (the prepare and the footprint leaving the current lane): an approval now
  // could not be aborted beside it and an unsafe moment would hold the robot on the approved path next to it (forced e53 1207-172323:
  // approved 25 m before 5823 on static avoidance's registered line, 0.57 m; held, then a late abort at 0.3 m/s, a 2.2 s stand; e51
  // 171958: 30 s). Held until the robot has passed it (v4), as the field did.
  if (!hold && cfg.room >= 0.0 && cfg.close > 0.0 && cfg.pass <= 0.0) {  // v6: off
    const double reach = ret + cfg.room + std::max(lc_param.trajectory.min_lane_changing_velocity, v) * 2.0;
    const ExtendedPredictedObject * co = nullptr;
    double c_rear = 0.0, c_d = 0.0;
    for (size_t ci = 0; ci < parked.size(); ++ci) {
      const auto * o = parked[ci];
      const double rear = o->dist_from_ego - 0.5 * o->shape.dimensions.x;
      if (d_car[ci] < cfg.close && rear < reach && (co == nullptr || rear < c_rear)) {
        co = o;
        c_rear = rear;
        c_d = d_car[ci];
      }
    }
    if (co != nullptr) {
      if (cfg.mode == 1) {
        status_.is_safe = false;
        safe_count = 0;
      }
      sk.uuid = autoware_utils::to_hex_string(co->uuid);
      sk.seen = now_st;
      sk.logged = now_st;
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_ABORT_CLEAR] %s %s: the path an abort returns to passes parked %s at %.2f m (< %.2f), its rear %.1f m ahead inside the "
        "reach where an abort would be refused (return %.1f + NERO_LC_ABORT_ROOM %.1f + 2 s at %.2f m/s = %.1f m): until the robot has "
        "passed it",
        direction_ == Direction::LEFT ? "L" : "R", cfg.mode == 1 ? "safe path held" : "would hold (log only)",
        sk.uuid.substr(0, 6).c_str(), c_d, cfg.close, c_rear, ret, cfg.room, v, reach);
      return;
    }
  }
  static std::chrono::steady_clock::time_point last_log{};
  const auto now = std::chrono::steady_clock::now();
  if (now - last_log > std::chrono::milliseconds(hold ? 300 : 1000)) {
    last_log = now;
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_ABORT_CLEAR] %s %s: the path an abort returns to (the previous module's) passes parked %s (%.1f m ahead) at %.2f m, "
      "%.1f m along (%s %.2f m; window %.1f m = to the lane changing end %.1f + return %.1f, v %.2f, %zu parked; left out: moving %d, "
      "off %d, not parked %d%s%s)",
      direction_ == Direction::LEFT ? "L" : "R",
      hold ? (cfg.mode == 1 ? "safe path held" : "would hold (log only)") : "passes",
      autoware_utils::to_hex_string(min_o->uuid).substr(0, 6).c_str(), min_o->dist_from_ego, min_d, min_s, hold ? "<" : ">=",
      cfg.gap, s_end, to_lc_end, ret, v, parked.size(), n_moving, n_off, n_unparked, left_out.empty() ? "" : ": ", left_out.c_str());
  }
}

std::pair<bool, bool> NormalLaneChange::getSafePath(LaneChangePath & safe_path) const
{
  const auto & current_lanes = get_current_lanes();
  const auto & target_lanes = get_target_lanes();

  if (current_lanes.empty() || target_lanes.empty()) {
    return {false, false};
  }

  // NERO_LC_BUSY_SEARCH 4th field (see nero_busy_search): while NERO_LC_BUSY_CLEAR's hold applies (its own conditions: a LEFT change of
  // the normal module asked by the busy extension, ego > 3 m beyond the base zone, the previous module's path shifted ahead), only every
  // 4th cycle searches; the others report UNSAFE with the last search's forced candidate kept (the hold restarts the safe count anyway)
  if (const auto & bs = nero_busy_search(); bs.hold && !isAbortState() && type_ == LaneChangeModuleType::NORMAL &&
                                            direction_ == Direction::LEFT && nero_busy_clear_m() > 0.0) {
    const auto bp = nero_busy_part().find(this);
    if (
      bp != nero_busy_part().end() &&
      std::chrono::steady_clock::now() - bp->second.when < std::chrono::milliseconds(500) &&
      bp->second.to_end > bp->second.base_zone + 3.0) {
      double sh = 0.0, sa = 0.0, ov = 0.0, oa = 0.0;
      auto & r = nero_busy_rot()[this];
      r.skipped_now = false;
      const bool fresh = std::chrono::steady_clock::now() - r.when <= std::chrono::milliseconds(500);
      const bool held = (nero_busy_shift_ahead(nero_busy_clear_m(), sh, sa, ov, oa) && !nero_busy_shift_toward()) ||
                        (nero_busy_own_hold() > 0.0 && !nero_own_released_now(this)) ||  // NERO_LC_BUSY_OWN (5th field: not once released)
                        (r.last_safe && r.held_reset);  // NERO_LC_BUSY_TOWARD: a toward shift searches every cycle
      if (held && fresh && r.hold_skip < 3) {
        ++r.hold_skip;
        ++r.hold_skipped;
        r.skipped_now = true;
        return {r.last_valid, false};
      }
      r.hold_skip = 0;
    }
  }
  // NERO_LC_BUSY_SEARCH 3rd field (see nero_busy_search): in the busy extension's early part, while the waiting change rotates on an
  // UNSAFE result, the cycles between every N-th keep that result as it is (safe_path = status_.lane_change_path untouched)
  if (const auto & bs = nero_busy_search(); bs.rotate && bs.every > 1 && !isAbortState() && nero_busy_early(this)) {
    auto & r = nero_busy_rot()[this];
    const bool fresh = std::chrono::steady_clock::now() - r.when <= std::chrono::milliseconds(500);
    if (!r.last_safe && fresh && r.since + 1 < bs.every) {
      ++r.since;
      ++r.held;
      return {r.last_valid, false};
    }
    r.since = 0;
  }
  LaneChangePaths valid_paths{};
  bool found_safe_path = get_lane_change_paths(valid_paths);
  // if no safe path is found and ego is stuck, try to find a path with a small margin

  if (valid_paths.empty() && terminal_lane_change_path_) {
    valid_paths.push_back(terminal_lane_change_path_.value());
  }

  if (nero_wait_fast::mode() > 0) {
    // NERO_LC_WAIT_FAST: the candidates moved into the debug list (the base copies every one of them), picked from there
    lane_change_debug_.valid_paths = std::move(valid_paths);
    const auto & vp = lane_change_debug_.valid_paths;
    if (nero_busy_search().every > 1 || nero_busy_search().hold) nero_busy_rot()[this].last_valid = !vp.empty();  // NERO_LC_BUSY_SEARCH
    if (vp.empty()) {
      return {false, false};
    }
    safe_path = found_safe_path ? vp.back() : vp.front();
    return {true, found_safe_path};
  }
  lane_change_debug_.valid_paths = valid_paths;
  if (nero_busy_search().every > 1 || nero_busy_search().hold) nero_busy_rot()[this].last_valid = !valid_paths.empty();  // NERO_LC_BUSY_SEARCH

  if (valid_paths.empty()) {
    return {false, false};
  }

  if (found_safe_path) {
    safe_path = valid_paths.back();
  } else {
    // force candidate
    safe_path = valid_paths.front();
  }

  return {true, found_safe_path};
}

// NERO_LC_GIVEUP (see nero_giveup_param): called by isLaneChangeRequired (the idle instance) and by the waiting change's
// failure check (a waiting candidate is never asked isExecutionRequested again: it leaves only by cancel / success)
bool NormalLaneChange::nero_lc_giveup()
{
  if (
    nero_giveup_param().margin < 0.0 || !common_data_ptr_ || !common_data_ptr_->is_data_available() ||
    !common_data_ptr_->is_lanes_available()) {
    return false;
  }
  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  if (
    nero_giveup_param().margin >= 0.0 && type_ == LaneChangeModuleType::NORMAL && direction_ != Direction::NONE &&
    !current_lanes.empty() && !target_lanes.empty()) {
    const auto & gp = nero_giveup_param();
    const auto & rh = common_data_ptr_->route_handler_ptr;
    const auto & cur = current_lanes.back();
    lanelet::ConstLanelet next_in_route;
    const bool leaves_route = !rh->isInGoalRouteSection(cur) && !rh->getNextLaneletWithinRoute(cur, &next_in_route);
    // not for the last changes into the goal's lane: a target lane in the goal's route section (carrying on would turn a short
    // approach into a loop; c13: the keep-right changes into the goal lane right after the turn). Not by straight-line distance:
    // a goal across a U-turn / a turn is near the lane end in metres but not on the way (lcg6: c07 / c13 give-ups lost)
    bool goal_near = std::any_of(
      target_lanes.begin(), target_lanes.end(), [&](const auto & l) { return rh->isInGoalRouteSection(l); });
    {
      // or the target lane leads (within the route) straight into the goal's section (lcgu c13: the keep-right changes after
      // the turn, 2096634 -> 35 -> 36, whose next is the goal section)
      lanelet::ConstLanelet tn;
      if (!goal_near && rh->getNextLaneletWithinRoute(target_lanes.back(), &tn)) goal_near = rh->isInGoalRouteSection(tn);
    }
    // NERO_LC_GIVEUP_GOAL_NEAR=<m> (parkrow job 2026-11-26, QUEUE LCREFUSE-1126): "goal near" above tests every target lanelet,
    // and the target lanes run forward_path_length (300 m) + ego's way along the first target lanelet past that lanelet's end:
    // a goal up to ~450 m of route beyond the end of ego's lane (across a turn and five more lanelets) still switched the
    // give-up off (sim 1126-182041: left change 2097179 -> 2097178 before the left turn 1506123, goal on 2096958, 292 m of route
    // after the lane end: 34.8 + 146.1 + 36.3 + 11.1 + 43.2 + 20.8 = 292.3 m < 300 m -> 2096958 is a target lanelet -> no stage
    // A, no give-up, 29 s stand at lane_change_left's stop with the lane hidden by the follower). The rule was made for the last
    // changes into the goal's lane (c13: the keep-right changes right after the turn). With the switch the goal counts as near
    // only when its route section starts within <m> metres of route after the END of ego's lanes (measured along the target
    // lanes); farther goals leave the give-up on. The c13 changes (the target lane is in / leads straight into the goal's
    // section: ~0 m) stay "near" for any <m> >= 0. Nothing else changes: who may give up, when, and every safety check.
    // Unset = the car.
    static const double goal_near_m = [] {
      const char * e = std::getenv("NERO_LC_GIVEUP_GOAL_NEAR");
      const double m = (e != nullptr && *e != '\0') ? std::atof(e) : -1.0;
      if (m >= 0.0) {
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_GIVEUP_GOAL_NEAR] on: the goal keeps a change from being given up only when its section starts within %.0f m "
          "of route after the end of ego's lanes", m);
      }
      return m;
    }();
    if (leaves_route && goal_near && goal_near_m >= 0.0) {
      const double s_ego_t = lanelet::utils::getArcCoordinates(target_lanes, common_data_ptr_->get_ego_pose()).length;
      double s_goal = 0.0;  // along the target lanes to where the goal's section starts (their end when only their next is in it)
      for (const auto & l : target_lanes) {
        if (rh->isInGoalRouteSection(l)) break;
        s_goal += lanelet::utils::getLaneletLength2d(l);
      }
      const double after_end = s_goal - s_ego_t - common_data_ptr_->transient_data.dist_to_terminal_end;
      if (after_end > goal_near_m) {
        goal_near = false;
        static double last_gn_log = 0.0;
        const double now_g = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (now_g - last_gn_log > 5.0) {
          last_gn_log = now_g;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_GIVEUP_GOAL_NEAR] %s change into %ld: the goal's section starts %.0f m of route after the end of lane %ld "
            "(> %.0f m): not near, the give-up stays on",
            direction_ == Direction::LEFT ? "left" : "right", target_lanes.front().id(), after_end, cur.id(), goal_near_m);
        }
      }
    }
    if (!(leaves_route && !goal_near) && nero_giveup_debug_every(this)) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_GIVEUP_DBG] %s lane %ld tgt %ld: off (leaves_route %d goal_near %d) safe %d", 
        direction_ == Direction::LEFT ? "L" : "R", cur.id(), target_lanes.front().id(), leaves_route ? 1 : 0, goal_near ? 1 : 0,
        status_.is_safe ? 1 : 0);
    }
    if (leaves_route && !goal_near) {
      auto & gs = nero_giveup_state();
      const auto stamp = getRouteHeader().stamp;
      const bool same = gs.lane == cur.id() && gs.sec == stamp.sec && gs.nanosec == stamp.nanosec;
      const auto now_s = std::chrono::steady_clock::now();
      const double v_e = std::max(0.0, getEgoVelocity());
      // the speed the robot drove at over the last 8 s: the waiting change's own slow-down toward its stop (NERO_LC_WAIT_DECEL)
      // must not shrink the distance (the give-up comes before that slow-down, ego keeps its speed)
      static std::deque<std::pair<std::chrono::steady_clock::time_point, double>> v_hist;
      v_hist.emplace_back(now_s, v_e);
      while (!v_hist.empty() && now_s - v_hist.front().first > std::chrono::seconds(8)) v_hist.pop_front();
      double v_ref = v_e;
      for (const auto & h : v_hist) v_ref = std::max(v_ref, h.second);
      const double v_ref8 = v_ref;
      // NERO_LC_GIVEUP_HOLDV=1 (lcnosafe 2026-12-03, QUEUE LCNOSAFE-1203): the zone and the 3 m/s gate are judged at the highest
      // speed the robot had on this lane under this route while a route change from it was wanted (per direction; a new lane or a
      // new route starts over), not only over the last 8 s. Any slow-down inside the approach then no longer shrinks the zone or
      // shuts the gate: a bump (#10 17:40:46), the rolling wait's own cap (2.5 m/s at the give-up point at 15 km/h), an approved
      // change aborted near the stop (sim ns_03 run 2: v_ref 2.99 after the abort, 29 s stand at 2097125's stop). The latch also
      // carries over a lane switch under the same route and direction when it was last fed <= 20 s before: two changes due in a row
      // (#10: left lane 2097124 -> middle 2097125 -> right 2097126), the first made during the bump at 2 m/s, the second's give-up
      // code first ran 6 s after it with 2.46 m/s as the last 8 s' best -> stand at 2097125's stop (sim ns_07 nochase / chase20 on
      // TIMED_VB_NEW). A robot that entered the lane slowly (after a turn, lcgv c13: no route change was wanted on the way there)
      // never had 3 m/s for this change and keeps the wait. Unset = the car.
      static const bool holdv = [] {
        const char * e = std::getenv("NERO_LC_GIVEUP_HOLDV");
        return e != nullptr && std::atoi(e) > 0;
      }();
      double v_latch = -1.0;
      if (holdv) {
        struct NeroHoldV
        {
          lanelet::Id lane{lanelet::InvalId};
          int32_t sec{0};
          uint32_t nanosec{0};
          double v{0.0};
          std::chrono::steady_clock::time_point fed{};
        };
        static std::array<NeroHoldV, 3> latch{};
        auto & l = latch.at(direction_ == Direction::LEFT ? 0 : (direction_ == Direction::RIGHT ? 1 : 2));
        const bool same_route = l.sec == stamp.sec && l.nanosec == stamp.nanosec;
        if (!same_route) {
          l = NeroHoldV{cur.id(), stamp.sec, stamp.nanosec, 0.0, now_s};
        } else if (l.lane != cur.id()) {
          // a lane switch under the same route: the approach speed carries over from a latch fed in the last 20 s, or when the new
          // lane lies beside the latched one (or beside its successor) on this change's side = the robot made a change of this
          // route toward it (sim ns_09 nochase VB_NEW: the first change took 22 s with a stand at the bump, the 20 s alone reset
          // the latch to 2.49 m/s -> stand at 2097125's stop). A latch from further back on the route starts over.
          const bool recent = now_s - l.fed <= std::chrono::seconds(20);
          bool beside = false;
          if (!recent && l.lane != lanelet::InvalId && rh->getLaneletMapPtr()->laneletLayer.exists(l.lane)) {
            const auto from = rh->getLaneletsFromId(l.lane);
            lanelet::ConstLanelets cands{from};
            for (const auto & n : rh->getNextLanelets(from)) cands.push_back(n);
            for (const auto & c : cands) {
              const auto nb = direction_ == Direction::LEFT ? rh->getLeftLanelet(c, false, false) : rh->getRightLanelet(c, false, false);
              beside = beside || (nb && nb->id() == cur.id());
            }
          }
          l = NeroHoldV{cur.id(), stamp.sec, stamp.nanosec, (recent || beside) ? l.v : 0.0, now_s};
        }
        l.fed = now_s;
        l.v = std::max(l.v, v_ref);
        v_latch = l.v;
        if (l.v > v_ref + 0.3) {
          static lanelet::Id holdv_logged_lane = lanelet::InvalId;
          static int32_t holdv_logged_sec = 0;
          if (holdv_logged_lane != cur.id() || holdv_logged_sec != stamp.sec) {
            holdv_logged_lane = cur.id();
            holdv_logged_sec = stamp.sec;
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_GIVEUP_HOLDV] lane %ld: the robot slowed from %.1f to %.1f m/s on its approach: the give-up zone is judged "
              "at %.1f m/s (the last 8 s alone: %.1f m/s)",
              cur.id(), l.v, v_e, l.v, v_ref);
          }
        }
        v_ref = std::max(v_ref, l.v);
        // NERO_LC_GIVEUP_HOLDV=1,1 (soacrawl 2026-12-03, QUEUE GIVEUPREFUSED-1203): the latch is not used on a lane whose way
        // straight on has no route to the goal (the held change is the only way, e.g. toward U-turn 2123447: 2124013 -> 2123443
        // ends in the map). There the give-up it makes due is refused by the mission planner (`no route straight on from ego's
        // lane to the goal`), the lamp goes off for the 3 s wait and the held lean was given back early (S5b 1203-145853 40.6 s,
        // S5 r2 1203-141447 80.9 s: from 54 m instead of ~34 m). The zone, its 3 m/s gate and the lean-back then run on the last
        // 8 s as without the latch (the car's timing). Only lanes the latch had raised are tested (the routing graph's own route
        // from the first ordinary lane straight on, as NERO_LC_GIVEUP_DEADEND tests it), once per lane and route. Every lane
        // with a way straight on keeps the latch. Unset / 1 = as HOLDV=1.
        static const bool holdv_deadend = [] {
          const char * e = std::getenv("NERO_LC_GIVEUP_HOLDV");
          const char * c = e != nullptr ? std::strchr(e, ',') : nullptr;
          const bool on = c != nullptr && std::atoi(c + 1) > 0;
          if (on) {
            RCLCPP_INFO(
              rclcpp::get_logger("lane_change"),
              "[NERO_LC_GIVEUP_HOLDV] on (2nd field): the latch is not used where the way straight on has no route to the goal");
          }
          return on;
        }();
        if (holdv_deadend && l.v > v_ref8 + 1e-3) {
          struct NeroDeadEnd
          {
            lanelet::Id lane{lanelet::InvalId};
            int32_t sec{0};
            uint32_t nanosec{0};
            bool dead{false};
            lanelet::Id wp{lanelet::InvalId};
          };
          static NeroDeadEnd de{};
          if (de.lane != cur.id() || de.sec != stamp.sec || de.nanosec != stamp.nanosec) {
            de = NeroDeadEnd{cur.id(), stamp.sec, stamp.nanosec, false, lanelet::InvalId};
            const auto straightest = [](const lanelet::ConstLanelet & from, const lanelet::ConstLanelets & cands) {
              const auto fcl = from.centerline2d();
              double fyaw = 0.0;
              if (fcl.size() >= 2) {
                fyaw = std::atan2(
                  fcl[fcl.size() - 1].y() - fcl[fcl.size() - 2].y(), fcl[fcl.size() - 1].x() - fcl[fcl.size() - 2].x());
              }
              lanelet::ConstLanelet b = cands.front();
              double ba = 1e9;
              for (const auto & n : cands) {
                const auto ncl = n.centerline2d();
                if (ncl.size() < 2) continue;
                double a = std::abs(std::remainder(
                  std::atan2(ncl.back().y() - ncl.front().y(), ncl.back().x() - ncl.front().x()) - fyaw, 2.0 * M_PI));
                if (std::string(n.attributeOr("turn_direction", "else")) == "straight") a -= 10.0;
                if (a < ba) {
                  ba = a;
                  b = n;
                }
              }
              return b;
            };
            const auto nexts = rh->getNextLanelets(cur);
            lanelet::ConstLanelet goal_ll;
            if (nexts.empty()) {
              de.dead = true;
            } else if (rh->getGoalLanelet(&goal_ll)) {
              lanelet::ConstLanelet wl = straightest(cur, nexts);
              for (int hop = 0; hop < 3; ++hop) {
                const bool ordinary = static_cast<double>(lanelet::geometry::length(wl.centerline2d())) >= 15.0 &&
                                      !wl.hasAttribute("turn_direction");
                if (ordinary) break;
                const auto nn = rh->getNextLanelets(wl);
                if (nn.empty()) break;
                wl = straightest(wl, nn);
              }
              de.wp = wl.id();
              de.dead = !rh->getRoutingGraphPtr()->getRoute(wl, goal_ll, 0);
            }
            if (de.dead) {
              RCLCPP_INFO(
                logger_,
                "[NERO_LC_GIVEUP_HOLDV] lane %ld: the way straight on (%ld) has no route to the goal: the latch (%.1f m/s) is not "
                "used, the give-up zone and the lean-back stay at the last 8 s (%.1f m/s; a give-up here would be refused)",
                cur.id(), de.wp, l.v, v_ref8);
            }
          }
          if (de.dead) v_ref = v_ref8;
        }
      }
      // give up when ego would now have to start braking for the change's waiting stop (at the terminal start): braking from
      // v_ref at the car's wait deceleration (NERO_LC_WAIT_DECEL, else 0.5 m/s2) + 1 s + margin. A robot coming at speed gives up
      // before its slow-down (it keeps its speed); one that entered the lane slowly (after a turn) still gets its time to find a gap.
      static const double b_wait = [] {
        const char * e = std::getenv("NERO_LC_WAIT_DECEL");
        const double b = e ? std::atof(e) : 0.0;
        return b > 0.05 ? b : 0.5;
      }();
      const double to_end = common_data_ptr_->transient_data.dist_to_terminal_end;
      const double to_ts = common_data_ptr_->transient_data.dist_to_terminal_start;
      const double d_go = v_ref * v_ref / (2.0 * b_wait) + v_ref * 1.0 + gp.margin;
      // stage A (smooth): from the return distance before the give-up point a still-held change brings its lean back to the lane
      // centre (the waiting path ramps it out over ret_len), so the cancel at the give-up point is no sideways jump (lcg5 c07:
      // the 1 m lean dropped in one cycle -> path jump 1.44 m, -1.5 m/s2 lateral)
      const double d_ret = std::max(15.0, 3.0 * v_ref);
      // NERO_LC_SLOW_CHANGE (lcturn C1, src/nero_c1.cpp): 1 = a change behind the standing vehicles of the target lane still
      // fits and the re-route is expensive: no lean-back, no give-up yet; 2 = that change no longer fits: the give-up below
      // also for a robot it slowed under 3 m/s; 0 (always, with the switch unset) = the car
      const int nero_c1_gate = nero_c1_giveup_gate();
      // NERO_LC_GIVEUP_NOFIT=1 (stops job 2026-11-25, QUEUE NFUTURN-1123 / NOFACTOR-1122): two or more changes due before the
      // end of ego's lanes whose shortest form does not fit where the first target lane runs beside them can never be planned
      // there ("no valid path"): the module's waiting stop then holds the robot for good, with no planning factor (22/23 Nov
      // U-turn 2118496 -> 2097023 with the preferred lane 2097025 two to the right within 18.8 m: 3 of 3 passes stood at the
      // apex, 2 takeovers). Such a change is given up as soon as it is due, at any speed (no gap can help: the speed gate is
      // for a slow robot's chance to find one) and wherever ego is before its waiting stop. Unset = the car.
      static const bool nofit_on = [] {
        const char * e = std::getenv("NERO_LC_GIVEUP_NOFIT");
        return e != nullptr && std::atoi(e) > 0;
      }();
      double nf_window = 0.0;
      double nf_need = 0.0;
      size_t nf_n = 0;
      const bool nofit =
        nofit_on && calculation::nero_changes_cannot_fit(common_data_ptr_, current_lanes, nf_window, nf_need, nf_n);
      // NERO_LC_GIVEUP_DUE=1 (parkrow job 2026-11-26, QUEUE LCREFUSE-1126): only a change that is DUE before the end of ego's
      // lanes is given up, i.e. one toward the preferred lane of the last current lanelet on this module's side (the change the
      // waiting stop at that lane end belongs to). A keep-right change (NERO_KEEP_RIGHT_LANES prefers the right lane in the
      // sections before a left turn's commit zone) from a middle lane whose end leaves the route on the OTHER side is not due
      // there: getLateralIntervalsToPreferredLane(last current lanelet, this side) is empty, so its distance buffer is DBL_MAX
      // and dist_to_terminal_start is -DBL_MAX. "to_ts <= d_go" then passed on that sentinel the moment the robot reached
      // 3 m/s, anywhere on the road: 26 Nov 15:44:18 in lane 2097167 (B of three, route turning left from 2097178 285 m on) the
      // RIGHT change into 2097168, rightly held by the keep-right gate (parked noses in 2097168), was "given up" ("waiting stop
      // in -1.8e308 m <= 24 m") although it has no waiting stop. Its two marks stayed on lane 2097179 for the rest of the route:
      // (1) stage A's "lean back to the lane centre" (ret_lane) kept the later LEFT change's NERO_LC_SIGHT lean at 0 (the
      // robot never looked past its follower), (2) the give-up refused by the mission planner (the waypoint 6 sections on, it
      // looks 4 on) made the LEFT change's real give-up at the lane end "same lane, same route: never again" -> the robot
      // waited at lane_change_left's stop behind a follower hiding lane A (takeover 15:45:57; sim 1126-173400 stood 29 s).
      // Had the mission planner accepted (ego <= 4 sections before the lane end), the robot would have dropped its left turn
      // for a loop round the block over a keep-right change. With the switch a change that is not due leaves the give-up
      // state alone (no stage A, no give-up, no refusal); every change that is due behaves as before. No safety check is
      // touched (NERO_LC_SIGHT and the gap checks hold the change exactly as before). Unset = the car.
      static const bool due_on = [] {
        const char * e = std::getenv("NERO_LC_GIVEUP_DUE");
        const bool on = e != nullptr && std::atoi(e) > 0;
        if (on) {
          RCLCPP_INFO(
            rclcpp::get_logger("lane_change"),
            "[NERO_LC_GIVEUP_DUE] on: only a change due before the end of ego's lanes (toward the preferred lane there) is given up");
        }
        return on;
      }();
      const bool due = !due_on || !rh->getLateralIntervalsToPreferredLane(cur, direction_).empty();
      if (!due && !same && !status_.is_safe && v_ref >= 3.0) {
        static double last_due_log = 0.0;
        const double now_d = std::chrono::duration<double>(now_s.time_since_epoch()).count();
        if (now_d - last_due_log > 5.0) {
          last_due_log = now_d;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_GIVEUP_DUE] %s change into %ld is not due before the end of lane %ld (in %.0f m; the preferred lane there "
            "is not on that side, no waiting stop): not given up, the give-up state is left alone",
            direction_ == Direction::LEFT ? "left" : "right", target_lanes.front().id(), cur.id(), to_end);
        }
      }
      // NERO_LC_WAIT_STEADY=2 (the held lean): the lean is held up to the give-up point, stage A's smooth return runs from there and the
      // give-up comes after it (to_ts <= d_go - d_ret, still >= the braking distance at 1 m/s2 + 1 s): with the return started d_ret before
      // the give-up point the robot came back while the passing car was still beside it and the approval a second later crossed from a
      // half-return (sim stress keep 1129-230336: 0.92 -> 0.37 m, then across). Unset / 1 = the car's timing.
      static const bool held_mode = [] {
        const char * e = std::getenv("NERO_LC_WAIT_STEADY");
        return e != nullptr && std::atoi(e) == 2;
      }();
      const double ret_at = held_mode ? d_go : d_go + d_ret;
      const double go_at = held_mode ? std::max(d_go - d_ret, v_ref * v_ref / 2.0 + v_ref) : d_go;
      if (due && !same && to_ts <= ret_at && !status_.is_safe && v_ref >= 3.0 && nero_c1_gate != 1) {
        if (!(gs.ret_lane == cur.id() && gs.ret_sec == stamp.sec && gs.ret_nanosec == stamp.nanosec)) {
          gs.ret_lane = cur.id();
          gs.ret_sec = stamp.sec;
          gs.ret_nanosec = stamp.nanosec;
          gs.ret_len = d_ret;
          RCLCPP_INFO(
            logger_, "[NERO_LC_GIVEUP] lane %ld: change still held %.0f m before its waiting stop: lean back to the lane centre over %.0f m",
            cur.id(), to_ts, d_ret);
        }
      }
      // only for a robot approaching at speed (>= 3 m/s over the last 8 s: the stand at a lane end it removes; a robot crawling
      // after a turn toward the goal road keeps the wait - lcgv c13: given up there over and over, then 30 s standing), and at most
      // one give-up per 20 s (no give-up / re-route ping-pong)
      static std::chrono::steady_clock::time_point last_giveup{};
      static lanelet::Id last_giveup_lane = lanelet::InvalId;  // NERO_LC_GIVEUP_REST_LANE: the lane of the last give-up
      // NERO_LC_GIVEUP_APEX=<m>[,<s>] (mainlc-45 2026-12-10, MAINLC group C; the real trip t1627: U-turn 2118542 -> Hussain W left
      // lane 2118539 (26.7 m) -> right turn out 1068899 from the right lane 2118541 = two right changes after the U-turn): a robot
      // that comes out of a turn never had 3 m/s, so the speed gate below kept it at the change's waiting stop, which lies 2 m after
      // the U-turn's exit. It stood in the LEFT lane of a main street at the U-turn's apex with 45 km/h traffic coming behind (sim
      // c2_hu30 flow 1210-223407: 29 s, the last 25 s hidden by the car that stopped behind it; 22/23 Nov U-turn 2118496: 3 of 3
      // passes stood at the apex, 2 takeovers). With the switch the gate is waived where the lane before ego's lane in the route
      // is a turn (turn_direction left / right) and the waiting stop lies within <m> of that turn's exit, once a valid change path
      // has been held for <s> s (default 1.0; held = a valid path not safe, or none with ego at or past its waiting stop): a gap
      // that is there at the exit is still taken (c2_hu30 eonly:
      // valid -> safe in 0.6 s, both changes inside the 26.7 m), a held change is given up and the route goes on straight (the
      // next turn out, or round the block) instead of a stand at the apex. The gap checks, the sight hold and every other
      // condition of the give-up (due, goal near, refused, rested, NERO_LC_GIVEUP_COUNTING) are untouched. Unset = the car.
      struct NeroApexParam
      {
        double m{-1.0};
        double s{1.0};
      };
      static const NeroApexParam apx = [] {
        NeroApexParam q;
        if (const char * e = std::getenv("NERO_LC_GIVEUP_APEX")) {
          std::sscanf(e, "%lf,%lf", &q.m, &q.s);
          RCLCPP_INFO(
            rclcpp::get_logger("lane_change"),
            "[NERO_LC_GIVEUP_APEX] on: a held change whose waiting stop lies within %.1f m after a turn's exit (held %.1f s with a "
            "valid path) is given up at any speed",
            q.m, q.s);
        }
        return q;
      }();
      bool apex = false;
      double apex_at = -1.0;
      double apex_held = 0.0;
      lanelet::Id apex_turn = lanelet::InvalId;
      if (apx.m >= 0.0) {
        struct NeroApexHeld
        {
          std::chrono::steady_clock::time_point since{};
          std::chrono::steady_clock::time_point fed{};
        };
        static std::unordered_map<const void *, NeroApexHeld> held_since;
        // held = not safe with a valid path (gap / sight holds), or not safe with ego at or past its waiting stop: there the change
        // can no longer be planned (c2_hu30 flow READY 1210-223615: an approved change cancelled 3.5 m past the stop, no valid path,
        // 30 s stand). While ego is still in the turn, before its stop, "no valid path" is only "not yet" and counts nothing
        const bool at_stop = std::isfinite(to_ts) && std::abs(to_ts) < 1e6 && to_ts <= 0.5;
        if (!status_.is_safe && (status_.is_valid_path || at_stop)) {
          // c2b: an entry not fed for 1 s is stale (a module that ended while held - give-up, re-route - leaves its entry, and a
          // later module can get the same address): the hold starts again, it never inherits an old one's time
          auto it = held_since.find(this);
          if (it == held_since.end() || now_s - it->second.fed > std::chrono::seconds(1)) {
            it = held_since.insert_or_assign(this, NeroApexHeld{now_s, now_s}).first;
          }
          it->second.fed = now_s;
          apex_held = std::chrono::duration<double>(now_s - it->second.since).count();
        } else {
          held_since.erase(this);
        }
        const double len_cur = static_cast<double>(lanelet::geometry::length(cur.centerline2d()));
        if (std::isfinite(to_end) && std::isfinite(to_ts) && std::abs(to_end) < 1e6 && std::abs(to_ts) < 1e6) {
          apex_at = len_cur - to_end + to_ts;  // the waiting stop's arc length on ego's last current lanelet (from its start)
          lanelet::ConstLanelets prevs;
          if (apex_at <= apx.m && rh->getPreviousLaneletsWithinRoute(cur, &prevs)) {
            for (const auto & pl : prevs) {
              const std::string td = pl.attributeOr("turn_direction", "else");
              if (td == "left" || td == "right") apex_turn = pl.id();
            }
          }
        }
        apex = apex_turn != lanelet::InvalId && apex_held >= apx.s;
        if (apex && v_ref < 3.0 && !nofit && due && !same && !status_.is_safe) {
          static lanelet::Id apex_logged_lane = lanelet::InvalId;
          static int32_t apex_logged_sec = 0;
          if (apex_logged_lane != cur.id() || apex_logged_sec != stamp.sec) {
            apex_logged_lane = cur.id();
            apex_logged_sec = stamp.sec;
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_GIVEUP_APEX] lane %ld: the waiting stop lies %.1f m after turn %ld's exit, a valid path held %.1f s at %.2f m/s "
              "(v_ref %.2f): the give-up's 3 m/s gate is waived",
              cur.id(), apex_at, apex_turn, apex_held, v_e, v_ref);
          }
        }
      }
      const bool fast_enough = v_ref >= 3.0 || nofit || nero_c1_gate == 2 || apex;
      // NERO_LC_GIVEUP_REST_LANE=<s> (mainlc-46 2026-12-10, MAINLC group C): the 20 s rest after a give-up holds the SAME lane
      // only; a held change in another lane waits <s> s after the last give-up (the re-route is in by then). After the apex give-up
      // at U-turn 2118542 the new route needs two right changes 92 m on (turn out 2160875) and, held there, the global rest made the
      // robot brake from 5.6 m/s to its waiting stop and stand until 20 s had passed (c2_hu30 flow c2a 1210-224434: 1 s,
      // flowc 225630: 2 s). The ping-pong the rest is for (lcgv c13: given up at one place over and over) is one lane: still 20 s.
      // Unset = the car (20 s for every lane).
      static const double rest_lane_s = [] {
        double v = -1.0;
        if (const char * e = std::getenv("NERO_LC_GIVEUP_REST_LANE")) {
          v = std::max(0.0, std::atof(e));
          RCLCPP_INFO(
            rclcpp::get_logger("lane_change"),
            "[NERO_LC_GIVEUP_REST_LANE] on: the 20 s rest after a give-up holds its own lane; another lane waits %.1f s", v);
        }
        return v;
      }();
      const bool rested20 = now_s - last_giveup > std::chrono::seconds(20);
      const bool rested_lane = rest_lane_s >= 0.0 && last_giveup_lane != cur.id() &&
                               std::chrono::duration<double>(now_s - last_giveup).count() > rest_lane_s;
      const bool rested = rested20 || rested_lane;
      if (!rested20 && rested_lane && due && !same && (to_ts <= go_at || nofit) && !status_.is_safe && fast_enough) {
        static lanelet::Id rl_logged_lane = lanelet::InvalId;
        static int32_t rl_logged_sec = 0;
        if (rl_logged_lane != cur.id() || rl_logged_sec != stamp.sec) {
          rl_logged_lane = cur.id();
          rl_logged_sec = stamp.sec;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_GIVEUP_REST_LANE] lane %ld: the last give-up was in lane %ld %.1f s ago: the 20 s rest holds that lane only",
            cur.id(), last_giveup_lane, std::chrono::duration<double>(now_s - last_giveup).count());
        }
      }
      if (nero_giveup_debug_every(this)) {
        const auto sit = nero_sight_state().find(this);
        const bool sl = sit != nero_sight_state().end() && now_s - sit->second.last < std::chrono::milliseconds(500);
        const bool fire = due && !same && (to_ts <= go_at || nofit) && !status_.is_safe && fast_enough && rested && nero_c1_gate != 1;
        RCLCPP_INFO(
          logger_,
          "[NERO_LC_GIVEUP_DBG] %s lane %ld tgt %ld: to_ts %.1f to_end %.1f go_at %.1f ret_at %.1f v %.2f v_ref %.2f (8 s %.2f, latch %.2f) "
          "| due %d same %d refused %d safe %d fast %d rested %d c1 %d nofit %d apex %d (stop %.1f m after turn %ld, held %.1f s) | "
          "sight %s view %.1f need %.1f | %s",
          direction_ == Direction::LEFT ? "L" : "R", cur.id(), target_lanes.front().id(), to_ts, to_end, go_at, ret_at, v_e, v_ref,
          v_ref8, v_latch,
          due ? 1 : 0, same ? 1 : 0, gs.refused ? 1 : 0, status_.is_safe ? 1 : 0, fast_enough ? 1 : 0, rested ? 1 : 0, nero_c1_gate,
          nofit ? 1 : 0, apex ? 1 : 0, apex_at, apex_turn, apex_held, sl ? (sit->second.lacking ? "lacking" : "ok") : "-",
          sl ? sit->second.view : -1.0, sl ? sit->second.need : -1.0,
          fire ? "GIVE UP" : (to_ts <= go_at ? "in zone, held by a gate" : "before the zone"));
      }
      // NERO_LC_GIVEUP_COUNTING=<max s> (mainlc-42, QUEUE MAINLC-H6; sim h6yrnc 1210-193150): the give-up read "no safe gap" from
      // !is_safe while a safe path found 0.3 s earlier was still being confirmed (NERO_LC_MIN_SAFE_CYCLES = 5; the gap behind d5e1 opened at
      // 25.6 s, the give-up fired at 25.91 s with the count at 3 and re-routed the robot past its turn; Ahmed merged there in the field).
      // With <max s> > 0 the give-up waits while the change's safe count is climbing (a safe path found and no hold this cycle, count
      // 1 .. N-1) or the found safe path is held only by NERO_LC_ROLL's passing hold (a real target-lane car clearing ego's nose; h4,
      // sim 1210-194911: d5e1 0.4 s later than in 193150, the give-up fired as it passed), at most <max s> per lane: the change is then approved on every check and the full count, or the count restarts and
      // the give-up fires as before. Never approves anything; the waiting stop stays in the path. Unset / 0 = the car.
      static const double count_max_s = [] {
        const char * e = std::getenv("NERO_LC_GIVEUP_COUNTING");
        const double m = e != nullptr ? std::atof(e) : 0.0;
        if (m > 0.0) {
          RCLCPP_INFO(
            rclcpp::get_logger("lane_change"),
            "[NERO_LC_GIVEUP_COUNTING] on: a give-up waits while a found safe path is being confirmed (safe count climbing) or a real "
            "target-lane car is clearing ego's nose (h5), at most %.1f s per lane and only with room to stop at the wait deceleration",
            m);
        }
        return m;
      }();
      bool counting_wait = false;
      if (
        count_max_s > 0.0 && due && !same && (to_ts <= go_at || nofit) && !status_.is_safe && fast_enough && rested &&
        nero_c1_gate != 1) {
        static const int n_need = [] {
          const char * v = std::getenv("NERO_LC_MIN_SAFE_CYCLES");
          return v ? std::max(1, std::atoi(v)) : 1;
        }();
        const auto cit = nero_safe_counts().find(this);
        const int n_now = cit != nero_safe_counts().end() ? cit->second.n : 0;
        const auto pit = nero_passing_only_last().find(this);
        const bool passing_only =
          pit != nero_passing_only_last().end() && now_s - pit->second < std::chrono::milliseconds(300);
        // h5 (mainlc-43; sims h6yrd10 1210-201355 / h6yr51cutxl15 202303 / h3 194911): with no safe path yet, the give-up came while a
        // REAL target-lane car was still passing ego's nose (d5e1 beside it, braking a little for the lean, so the module's passer rule
        // kept it in the RSS); the gap behind it opened ~1 s later (Ahmed merged there in the field). The give-up also waits while such a
        // car (nero_passing_behind: faster than ego + 1.5 m/s, within 40 m behind, its rear past ego's nose within 8 s; NERO_LC_YIELD_LIKELY's
        // set) is clearing ego's nose or cleared it < 1 s ago, same per-lane budget; and every wait needs room to stop at the waiting
        // stop from ego's speed now at the wait deceleration + 1 s (never a harder stop than the car's).
        static std::unordered_map<const void *, std::chrono::steady_clock::time_point> passer_seen;
        const std::string passer = nero_passing_behind();
        if (!passer.empty()) passer_seen[this] = now_s;
        const auto psit = passer_seen.find(this);
        const bool passer_clearing =
          psit != passer_seen.end() && now_s - psit->second < std::chrono::milliseconds(1000);
        // h6: the room is the stop itself (wait decel + 1 s), not d_go's margin (held mode: d_go = 54 m at 5.6 m/s; 1210-203006 ended
        // the wait at 36 m with 21 m needed)
        const bool room = to_ts >= v_e * v_e / (2.0 * b_wait) + v_e * 1.0;
        const bool climbing = room && ((cit != nero_safe_counts().end() && n_now >= 1 && n_now < n_need &&
                                        now_s - cit->second.last < std::chrono::milliseconds(300)) ||
                                       passing_only || passer_clearing);
        static std::unordered_map<const void *, std::pair<lanelet::Id, double>> spent;  // per instance: lane, seconds waited
        static std::unordered_map<const void *, std::chrono::steady_clock::time_point> tick;
        auto & sp = spent[this];
        if (sp.first != cur.id()) sp = {cur.id(), 0.0};
        const auto tk = tick.find(this);
        const double dt = tk == tick.end()
                            ? 0.1
                            : std::clamp(std::chrono::duration<double>(now_s - tk->second).count(), 0.0, 0.2);
        tick[this] = now_s;
        if (climbing && sp.second < count_max_s) {
          sp.second += dt;
          counting_wait = true;
          static double lc_log = 0.0;
          const double now_c = std::chrono::duration<double>(now_s.time_since_epoch()).count();
          if (now_c - lc_log > 0.3) {
            lc_log = now_c;
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_GIVEUP_COUNTING] %s change into %ld: give-up waits, a safe path is being confirmed (count %d / %d%s%s%s), "
              "waiting stop in %.0f m <= %.0f m, %.1f of %.1f s used on lane %ld",
              direction_ == Direction::LEFT ? "left" : "right", target_lanes.front().id(), n_now, n_need,
              passing_only ? ", held only for a target-lane car clearing ego's nose" : "",
              (!passing_only && passer_clearing) ? ", a target-lane car clearing ego's nose: " : "",
              (!passing_only && passer_clearing) ? (passer.empty() ? "(just cleared)" : passer.c_str()) : "", to_ts, go_at,
              sp.second, count_max_s, cur.id());
          }
        }
      }
      // NERO_LC_GIVEUP_FRESH=<s> (lcperfect-6 2026-12-13, QUEUE GIVEUP-FRESH-1213): the second of two changes was given up on its FIRST
      // cycle, before a single gap check, whenever the first change finished inside the second's give-up zone: "no safe gap" was only
      // the fresh change's is_safe = false. The car's build at G01 (12-09 11:19, sim 1213-155155: right 1 done at 262 s, right 2 into
      // 2096648 given up the same cycle, 31 m left -> re-route) and fix A's route at block 2097049 (g17 1213-181709: left 2 into
      // 2097047 given up the cycle left 1 ended, 35 m left -> +420 m loop; the same change took a gap at 22 m in 1213-180548). With
      // <s> > 0 the give-up waits while the change's target lane has been the module's for less than <s> s, only with room to stop at
      // the waiting stop at <b> + 1 s (a gentle stop, never harder than the car's lane-change stop) and never for a change that cannot fit
      // (NOFIT). Never approves anything; the waiting stop stays in the path; after <s> s the give-up fires as before. Unset / 0 = the car.
      // <b> (default 0.6 m/s2): the room check's deceleration. The car's NERO_LC_WAIT_DECEL (0.4) + 1 s refused both field cases (G01:
      // 24 m needed at 4.0 m/s with 23 m left; g17: 27 m at 4.3 m/s) although their stop needs only 0.42 / 0.49 m/s2, half the car's
      // own comfortable lane-change stop (NERO_LC_STOP_COMFORT 1.0).
      static const std::pair<double, double> fresh_cfg = [] {
        std::pair<double, double> c{0.0, 0.6};
        if (const char * e = std::getenv("NERO_LC_GIVEUP_FRESH")) {
          c.first = std::max(0.0, std::atof(e));
          if (const char * k = std::strchr(e, ',')) {
            const double b = std::atof(k + 1);
            if (b > 0.05) c.second = b;
          }
        }
        if (c.first > 0.0) {
          RCLCPP_INFO(
            rclcpp::get_logger("lane_change"),
            "[NERO_LC_GIVEUP_FRESH] on: a change is not given up before its target lane has been checked for %.1f s (room to stop at "
            "%.2f m/s2 + 1 s; never for a change that cannot fit)",
            c.first, c.second);
        }
        return c;
      }();
      const double fresh_s = fresh_cfg.first;
      bool fresh_wait = false;
      if (fresh_s > 0.0) {
        static std::unordered_map<const void *, std::pair<lanelet::Id, std::chrono::steady_clock::time_point>> fresh_seen;
        auto & fs = fresh_seen[this];
        const lanelet::Id fresh_tgt = target_lanes.front().id();
        if (fs.first != fresh_tgt) fs = {fresh_tgt, now_s};
        const double age = std::chrono::duration<double>(now_s - fs.second).count();
        const double need = v_e * v_e / (2.0 * fresh_cfg.second) + v_e * 1.0;
        if (
          due && !same && to_ts <= go_at && !nofit && !status_.is_safe && fast_enough && rested && nero_c1_gate != 1 &&
          !counting_wait && age < fresh_s && to_ts >= need) {
          fresh_wait = true;
          static double fresh_log = 0.0;
          const double now_c = std::chrono::duration<double>(now_s.time_since_epoch()).count();
          if (now_c - fresh_log > 0.3) {
            fresh_log = now_c;
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_GIVEUP_FRESH] %s change into %ld: give-up waits, its target lane checked %.1f of %.1f s, waiting stop in "
              "%.0f m <= %.0f m (a stop needs %.0f m at %.2f m/s), lane %ld",
              direction_ == Direction::LEFT ? "left" : "right", fresh_tgt, age, fresh_s, to_ts, go_at, need, v_e, cur.id());
          }
        }
      }
      if (
        due && !same && (to_ts <= go_at || nofit) && !status_.is_safe && fast_enough && rested && nero_c1_gate != 1 &&
        !counting_wait && !fresh_wait) {
        // NERO_LC_GIVEUP_NOFIT also arms the 20 s rest only when a change is really given up: a lane with no lane after it
        // (nothing given up, the change waits as before) must not hold the next give-up (stops e16 U-turn: the left change
        // into 2097020 at 14 s held the cannot-fit give-up until 34 s, after its waiting stop had slowed the robot to 0.4 m/s)
        const auto giveup_before = last_giveup;  // NERO_LC_GIVEUP_DEADEND: a give-up not made does not take the 20 s rest
        const auto giveup_lane_before = last_giveup_lane;
        if (!nofit_on) {
          last_giveup = now_s;
          last_giveup_lane = cur.id();
        }
        const auto nexts = rh->getNextLanelets(cur);
        if (nexts.empty()) {
          static double last_log = 0.0;
          const double now = std::chrono::duration<double>(now_s.time_since_epoch()).count();
          if (now - last_log > 2.0) {
            last_log = now;
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_GIVEUP] lane %ld ends in %.0f m with no lane after it in the map: the change into %ld waits at its "
              "end as before",
              cur.id(), to_end, target_lanes.front().id());
          }
        } else {
          if (nofit_on) {
            last_giveup = now_s;
            last_giveup_lane = cur.id();
          }
          // the lane straight on: turn_direction "straight" first, else the smallest heading change
          const auto ccl = cur.centerline2d();
          double cyaw = 0.0;
          if (ccl.size() >= 2) {
            const auto & a = ccl[ccl.size() - 2];
            const auto & b = ccl[ccl.size() - 1];
            cyaw = std::atan2(b.y() - a.y(), b.x() - a.x());
          }
          lanelet::ConstLanelet best = nexts.front();
          double best_a = 1e9;
          for (const auto & n : nexts) {
            const auto ncl = n.centerline2d();
            if (ncl.size() < 2) continue;
            const double nyaw =
              std::atan2(ncl.back().y() - ncl.front().y(), ncl.back().x() - ncl.front().x());
            double a = std::abs(std::remainder(nyaw - cyaw, 2.0 * M_PI));
            if (std::string(n.attributeOr("turn_direction", "else")) == "straight") a -= 10.0;
            if (a < best_a) {
              best_a = a;
              best = n;
            }
          }
          // start: ego projected on its lane's centre line. Waypoint: on the first ordinary lane straight on (>= 15 m, no
          // turn_direction: past the junction pieces, at most 3 lanelets on), half way, at most 20 m in. A waypoint inside a
          // junction piece is also inside the turn pieces that overlap it, and the planner starts the next leg from every
          // lanelet holding the waypoint (lcg2 c07: the old route came back).
          geometry_msgs::msg::PoseArray m;
          m.header.stamp = stamp;
          m.header.frame_id = "map";
          const auto & ego = common_data_ptr_->get_ego_pose();
          // NERO_LC_GIVEUP_NOFIT gives up before ego reaches the last current lane (e16 U-turn: ego on 2097020, cur = 2097023
          // across the turn): the route then starts on the current lane ego is on (projected on cur, the start fell on the exit
          // section 2097023/24/25 -> "Current lanelets is empty" -> validator "trajectory too far" -> EMERGENCY_STOP)
          lanelet::ConstLanelet start_ll = cur;
          if (nofit_on) {
            lanelet::ConstLanelet c;
            if (lanelet::utils::query::getClosestLanelet(current_lanes, ego, &c)) start_ll = c;
          }
          m.poses.push_back(lanelet::utils::getClosestCenterPose(start_ll, ego.position));
          const auto straightest = [&](const lanelet::ConstLanelet & from, const lanelet::ConstLanelets & cands) {
            const auto fcl = from.centerline2d();
            double fyaw = 0.0;
            if (fcl.size() >= 2) {
              fyaw = std::atan2(
                fcl[fcl.size() - 1].y() - fcl[fcl.size() - 2].y(), fcl[fcl.size() - 1].x() - fcl[fcl.size() - 2].x());
            }
            lanelet::ConstLanelet b = cands.front();
            double ba = 1e9;
            for (const auto & n : cands) {
              const auto ncl = n.centerline2d();
              if (ncl.size() < 2) continue;
              double a = std::abs(std::remainder(
                std::atan2(ncl.back().y() - ncl.front().y(), ncl.back().x() - ncl.front().x()) - fyaw, 2.0 * M_PI));
              if (std::string(n.attributeOr("turn_direction", "else")) == "straight") a -= 10.0;
              if (a < ba) {
                ba = a;
                b = n;
              }
            }
            return b;
          };
          lanelet::ConstLanelet wl = best;
          for (int hop = 0; hop < 3; ++hop) {
            const bool ordinary = static_cast<double>(lanelet::geometry::length(wl.centerline2d())) >= 15.0 &&
                                  !wl.hasAttribute("turn_direction");
            if (ordinary) break;
            const auto nn = rh->getNextLanelets(wl);
            if (nn.empty()) break;
            wl = straightest(wl, nn);
          }
          const auto wcl = wl.centerline2d();
          const double s = std::min(0.5 * static_cast<double>(lanelet::geometry::length(wcl)), 20.0);
          const auto bp = lanelet::geometry::interpolatedPointAtDistance(wcl, s);
          geometry_msgs::msg::Point wp;
          wp.x = bp.x();
          wp.y = bp.y();
          wp.z = ego.position.z;
          m.poses.push_back(lanelet::utils::getClosestCenterPose(wl, wp));
          const lanelet::Id gs_wp_lane = wl.id();
          // NERO_LC_GIVEUP_DEADEND=1 (lclate 2026-11-30, QUEUE LCLATE-1129, 29 Nov 19:37:53 capture #8): the lane straight on can be a
          // map dead end (2128069 -> 2124013 -> 2123443, no lanelet after it, 5.7 m past the lane end before the U-turn 2123447):
          // the give-up re-route was refused ("Failed to plan route", "no route straight on from ego's lane to the goal") and for
          // the 3.0 s wait the change had no request and no lamp (19:37:53.2-56.3, 64 -> 51 m before the lane end, in the queue's
          // gaps). With the switch the give-up is not made when the routing graph has no way from the waypoint lane to the goal
          // (lane changes included, as the mission planner routes): the change keeps waiting with its lamp, as after a refusal.
          // Unset = the car.
          static const bool giveup_deadend = [] {
            const char * e = std::getenv("NERO_LC_GIVEUP_DEADEND");
            return e != nullptr && std::atoi(e) > 0;
          }();
          bool dead_end = false;
          if (giveup_deadend) {
            lanelet::ConstLanelet goal_ll;
            if (rh->getGoalLanelet(&goal_ll) && !rh->getRoutingGraphPtr()->getRoute(wl, goal_ll, 0)) {
              dead_end = true;
              last_giveup = giveup_before;
              last_giveup_lane = giveup_lane_before;
              static double dl_log = 0.0;
              const double now = std::chrono::duration<double>(now_s.time_since_epoch()).count();
              if (now - dl_log > 2.0) {
                dl_log = now;
                RCLCPP_INFO(
                  logger_,
                  "[NERO_LC_GIVEUP_DEADEND] %s change into %ld not given up: lane %ld ends in %.0f m and the way straight on "
                  "(%ld, waypoint in %ld) has no route to the goal (map dead end): the change waits with its lamp",
                  direction_ == Direction::LEFT ? "left" : "right", target_lanes.front().id(), cur.id(), to_end, best.id(),
                  gs_wp_lane);
              }
            }
          }
          if (!dead_end) {
          // the way on from the waypoint lane to the goal: where it comes back into the current route (a U-turn that is the only
          // way to the goal's side, 22 Nov 14:25 c07), the route cannot pass that road twice (route sections are built back from
          // the goal) -> a first leg that ends on the lanelet before the way rejoins the current route (poses[2]); the mission
          // planner swaps to the goal 150 m before it
          {
            lanelet::ConstLanelet goal_ll;
            if (rh->getGoalLanelet(&goal_ll)) {
              const auto rt = rh->getRoutingGraphPtr()->getRoute(wl, goal_ll, 0);
              if (rt) {
                const auto sp = rt->shortestPath();
                size_t k = 0;
                for (size_t q = 1; q < sp.size(); ++q) {
                  if (rh->isRouteLanelet(sp[q])) {
                    k = q;
                    break;
                  }
                }
                // two legs only when the way on comes back into the road ego is on now (its section): re-entering the route
                // further on (e.g. at the goal's road from its other end) is a plain route (lcgu c13: two legs there swapped
                // back at once and the give-up repeated)
                const auto & g = rh->getRoutingGraphPtr();
                lanelet::ConstLanelets nb{cur};
                for (const auto & l : g->lefts(cur)) nb.push_back(l);
                for (const auto & l : g->rights(cur)) nb.push_back(l);
                for (const auto & l : g->adjacentLefts(cur)) nb.push_back(l);
                for (const auto & l : g->adjacentRights(cur)) nb.push_back(l);
                const bool same_road =
                  k > 0 && std::any_of(nb.begin(), nb.end(), [&](const auto & l) { return l.id() == sp[k].id(); });
                if (k >= 2 && same_road) {
                  // the lanelet before the re-entry; one more back if it is short (a junction piece)
                  size_t gi = k - 1;
                  if (static_cast<double>(lanelet::geometry::length(sp[gi].centerline2d())) < 15.0 && gi >= 2) --gi;
                  const auto gcl = sp[gi].centerline2d();
                  const auto gpt = lanelet::geometry::interpolatedPointAtDistance(
                    gcl, 0.5 * static_cast<double>(lanelet::geometry::length(gcl)));
                  geometry_msgs::msg::Point g1;
                  g1.x = gpt.x();
                  g1.y = gpt.y();
                  g1.z = ego.position.z;
                  m.poses.push_back(lanelet::utils::getClosestCenterPose(sp[gi], g1));
                  RCLCPP_INFO(
                    logger_,
                    "[NERO_LC_GIVEUP] the way on comes back into this route at %ld: first leg to %ld, then the goal",
                    sp[k].id(), sp[gi].id());
                }
              }
            }
          }
          gs.refused = false;
          gs.last_pub = std::chrono::steady_clock::time_point{};
          gs.lane = cur.id();
          gs.sec = stamp.sec;
          gs.nanosec = stamp.nanosec;
          gs.since = now_s;
          gs.msg = m;
          const auto sit = nero_sight_state().find(this);
          const bool sight = sit != nero_sight_state().end() && sit->second.lacking &&
                             now_s - sit->second.last < std::chrono::milliseconds(500);
          char why[160];
          if (sight) {
            std::snprintf(
              why, sizeof(why), "the target lane behind is not seen far enough (view %.1f m < need %.1f m)",
              sit->second.view, sit->second.need);
          } else {
            if (nofit) {
              std::snprintf(
                why, sizeof(why), "%zu changes due cannot fit before the lane end (window %.1f m < %.1f m, NERO_LC_GIVEUP_NOFIT)",
                nf_n, nf_window, nf_need);
            } else {
              std::snprintf(why, sizeof(why), "no safe gap");
            }
          }
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_GIVEUP] %s change into %ld given up: lane %ld ends in %.0f m, waiting stop in %.0f m <= %.0f m (braking "
            "from %.1f m/s; now %.1f m/s), %s; carry on into %ld (waypoint in %ld) and re-route to the goal",
            direction_ == Direction::LEFT ? "left" : "right", target_lanes.front().id(), cur.id(), to_end, to_ts, go_at, v_ref, v_e,
            why, best.id(), gs_wp_lane);
          }  // !dead_end (NERO_LC_GIVEUP_DEADEND)
        }
      }
      if (gs.lane == cur.id() && gs.sec == stamp.sec && gs.nanosec == stamp.nanosec && !gs.refused) {
        if (std::chrono::duration<double>(now_s - gs.since).count() > gp.wait) {
          gs.refused = true;
          RCLCPP_WARN(
            logger_, "[NERO_LC_GIVEUP] no new route within %.1f s: the change from lane %ld waits as before", gp.wait,
            cur.id());
        } else {
          auto & pub = nero_lc_giveup_pub();
          if (pub && now_s - gs.last_pub > std::chrono::milliseconds(1000)) {
            pub->publish(gs.msg);
            gs.last_pub = now_s;
          }
          return true;
        }
      }
    }
  }

  return false;
}

bool NormalLaneChange::isLaneChangeRequired()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  nero_kru_tick();  // NERO_LC_KR_UTURN: the U-turn window (nothing when unset)

  if (
    !common_data_ptr_ || !common_data_ptr_->is_data_available() ||
    !common_data_ptr_->is_lanes_available()) {
    return false;
  }

  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr_->lanes_ptr->target;

  const auto ego_dist_to_target_start =
    calculation::calc_ego_dist_to_lanes_start(common_data_ptr_, current_lanes, target_lanes);
  const auto max_prepare_length = calculation::calc_maximum_prepare_length(common_data_ptr_);
  // NERO_LC_DEBUG (log only, lca job): which condition keeps the module from being requested (once per 0.5 s)
  const auto nero_req_log = [&](const char * why) {
    const std::string key = std::string("req_") + typeid(*this).name() + (direction_ == Direction::LEFT ? "L" : "R");
    if (!nero_lc_debug_every(key, 500)) return;
    const bool only_tl = getStopTime() >= lane_change_parameters_->th_stop_time;
    RCLCPP_INFO(
      logger_, "[NERO_LC_REQ] %s %s | cur %ld tgt %ld | to_tgt_start %.1f max_prep %.1f to_reg %.1f near_term %d",
      direction_ == Direction::LEFT ? "L" : (direction_ == Direction::RIGHT ? "R" : "-"), why,
      current_lanes.front().id(), target_lanes.front().id(), ego_dist_to_target_start, max_prepare_length,
      utils::lane_change::get_distance_to_next_regulatory_element(common_data_ptr_, only_tl, only_tl),
      common_data_ptr_->transient_data.is_ego_near_current_terminal_start ? 1 : 0);
  };

  if (ego_dist_to_target_start > max_prepare_length) {
    nero_req_log("no: target start beyond max prepare");
    return false;
  }

  // NERO_LC_GIVEUP (see nero_giveup_param): a route change still held near the end of ego's lane is given up; ego carries
  // on straight and the mission planner re-routes from the lane after ego's lane (no waiting stop at the lane end)
  if (nero_lc_giveup()) {
    nero_req_log("no: given up (NERO_LC_GIVEUP), carrying on");
    return false;
  }

  // KRUTURN-1209 (NERO_LC_KR_UTURN, kruturn/DESIGN.md R1): in the window after a U-turn the keep-right change is requested lamp first:
  // not held by the junction ahead (stock "near regulatory element", keepright-4's reg_soon), the rear view, the minimum speed or the
  // request margin. Those hold the lean and the crossing instead (the held lean's block, nero_kr_hold_approval; stock ends every
  // candidate path before the next regulatory element). Rule (a) and the time between two changes still refuse the request.
  const bool nero_kru_first = nero_kru_lamp_first();

  if (!nero_kru_first && is_near_regulatory_element()) {
    RCLCPP_DEBUG(logger_, "Ego is close to regulatory element, don't run LC module");
    nero_req_log("no: near regulatory element");
    return false;
  }

  {
    // keepright-4 (NERO_LC_KEEP_RIGHT_GATE field 10 <steady s>, src 1): a keep-right change is requested only after the gate passed
    // without a break for <steady s> (run 1208-090842: a view jumping 58 m <-> 6-12 m from one second to the next and a car ahead
    // at 48-50 m against lead_m 50 gave 5 lamp-on / cancel cycles in 33 s). The per-cycle verdict still gives a drift back at once.
    struct Streak
    {
      double pass_since{-1.0};
      double last{-1.0};
    };
    static std::unordered_map<const NormalLaneChange *, Streak> streaks;
    const bool blocks = nero_keep_right_gate_blocks();
    if (nero_kru_first) {
      // lamp first: the wait is judged cycle by cycle in nero_kr_cancel_ready / the held lean / nero_kr_hold_approval
    } else if (nero_kr_instance()) {
      auto & st = streaks[this];
      const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
      const double now = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
      // keepright-4 (field 11 <request margin m>): only a pass with the view <request margin> beyond S_crit counts for the streak
      const auto & ks = nero_kr::state(this);
      const bool spare = ks.view >= ks.need + nero_kr::param().req_margin;
      // ku4 (junction test; ks.fit_ok is true when it is off): not requested when the drift could not become a crossing before the junction
      const bool good = !blocks && spare && !ks.lead_soon && ks.reg_soon_d < 0.0 && ks.fit_ok;
      if (!good || st.last < 0.0 || now - st.last > 0.3 || now < st.last) {
        st.pass_since = good ? now : -1.0;
      } else if (st.pass_since < 0.0) {
        st.pass_since = now;
      }
      st.last = now;
      if (!blocks && (!good || now - st.pass_since < nero_kr::param().steady_s)) {
        static double last_log = -1.0;
        if (now - last_log >= 1.0 || now < last_log) {
          last_log = now;
          if (ks.reg_soon_d >= 0.0) {
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_KEEP_RIGHT_GATE] gate passes, but a junction / crosswalk %.1f m ahead comes before the drift and the "
              "crossing: keep-right change not requested",
              ks.reg_soon_d);
          } else if (ks.lead_soon) {
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_KEEP_RIGHT_GATE] gate passes, but a slower car %.1f m ahead in the target lane would hold the crossing: "
              "keep-right change not requested",
              ks.lead_soon_d);
          } else if (!ks.fit_ok) {
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_KEEP_RIGHT_GATE] gate passes, but the drift + the crossing do not fit before the next junction / crosswalk "
              "(junction test): keep-right change not requested");
          } else if (!good) {
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_KEEP_RIGHT_GATE] gate passes on the edge (rear view %.1f m < S_crit %.1f m + %.1f m): keep-right change not "
              "requested",
              ks.view, ks.need, nero_kr::param().req_margin);
          } else {
            RCLCPP_INFO(
              logger_, "[NERO_LC_KEEP_RIGHT_GATE] gate passes %.1f s of %.1f s before the keep-right change is requested",
              now - st.pass_since, nero_kr::param().steady_s);
          }
        }
        nero_req_log("no: keep-right gate passes, not yet steady");
        return false;
      }
    } else if (auto it = streaks.find(this); it != streaks.end()) {
      it->second = Streak{};
    }
    if (blocks && !nero_kru_first) {
      nero_req_log("no: keep-right gate");
      return false;
    }
  }

  // NERO_LC_COMMIT_ZONE=<D0>,<D1> (izlanechange 2026-11-23, Ahmed 22 Nov: "went left too early", "didnt make new plan"):
  // a route lane change to the LEFT is not started while ego is farther than D0 + D1 x (lane changes due) metres from
  // the end of its own lane, when that lane leaves the route there (no following lanelet within the route, not the goal
  // section). This is the commit zone the mission planner's keep-right (NERO_KEEP_RIGHT_LANES) already keeps, but per
  // lanelet: on a 287 m / 621 m lanelet the whole lanelet became preferred and the change started at its start (22 Nov
  // 14:24:5x 2096587 -> 86, ~240 m early; 16:29:47 2096558 -> 57 -> 56, ~560 m early, twice, against keep right).
  // Not for: right changes (keep right), avoidance by lane change (its own type), a lane that continues in the route
  // (a dashboard lane request moves the preferred lane beside a lane that continues). Unset / "0" = the car.
  {
    // 3rd field <busy m> (default 0): while a moving car (> 2 m/s) is seen in the target lane within 80 m behind / 40 m ahead
    // of ego, the zone is that much longer (a busy lane is joined earlier, so a stream does not leave the robot standing at the
    // lane end: mac/app-30's must-keep, the Alfalah boulevard stands of 15-16 Nov)
    static const std::array<double, 3> cz = [] {
      double d0 = -1.0, d1 = 40.0, busy = 0.0;
      if (const char * e = std::getenv("NERO_LC_COMMIT_ZONE")) {
        std::sscanf(e, "%lf,%lf,%lf", &d0, &d1, &busy);
      }
      return std::array<double, 3>{d0, std::max(d1, 0.0), std::max(busy, 0.0)};
    }();
    // NERO_LC_COMMIT_ROUTE (lcearly 2026-11-24): the same zone, decided from where ego's own lane leaves the route
    if (nero_commit_route_param().walk) {
      if (nero_commit_zone_holds("request")) {
        nero_req_log("no: commit zone (route walk)");
        return false;
      }
    } else if (cz[0] > 0.0 && type_ == LaneChangeModuleType::NORMAL && direction_ == Direction::LEFT && !current_lanes.empty()) {
      const auto & rh = common_data_ptr_->route_handler_ptr;
      lanelet::ConstLanelet next;
      const bool leaves_route =
        !rh->isInGoalRouteSection(current_lanes.back()) && !rh->getNextLaneletWithinRoute(current_lanes.back(), &next);
      if (leaves_route) {
        const int n = std::max(1, std::abs(rh->getNumLaneToPreferredLane(current_lanes.back(), Direction::LEFT)));
        double zone = cz[0] + cz[1] * static_cast<double>(n);
        bool busy = false;
        if (cz[2] > 0.0) {
          const auto spd = [](const auto & o) { return std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y); };
          for (const auto & o : filtered_objects_.target_lane_trailing) {
            if (spd(o) > 2.0 && std::abs(o.dist_from_ego) < 80.0) busy = true;
          }
          for (const auto & o : filtered_objects_.target_lane_leading.moving) {
            if (spd(o) > 2.0 && std::abs(o.dist_from_ego) < 40.0) busy = true;
          }
          if (busy) zone += cz[2];
        }
        const double to_end = common_data_ptr_->transient_data.dist_to_terminal_end;
        if (to_end > zone) {
          static double last_log = 0.0;
          const double now =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
          if (now - last_log > 1.0) {
            last_log = now;
            RCLCPP_INFO(
              logger_, "[NERO_LC_COMMIT_ZONE] left change held: lane %ld ends in %.0f m, zone %.0f m (%d change%s due%s)",
              current_lanes.back().id(), to_end, zone, n, n > 1 ? "s" : "", busy ? ", target lane busy" : "");
          }
          nero_req_log("no: commit zone");
          return false;
        }
      }
    }
  }

  nero_req_log("yes");
  return true;
}

// NERO_LC_COMMIT_ROUTE=<walk>[,<recheck>] (lcearly 2026-11-24, Ahmed 24 Nov: "why did it want to turn left so early", "a
// mistake like this ... should have been fixed in the sim"): NERO_LC_COMMIT_ZONE decided "the lane leaves the route" from
// current_lanes.back(). current_lanes is getLaneletSequence(ego's lanelet, forward 300 m), which stops once the FOLLOWING
// lanelets cover 300 m: from the 21 m junction piece 2096555 it ended at 2096558 (614 m), which continues in the route, so
// the gate let a left change through 735 m before the lane really left the route (2096570; 24 Nov 14:38:18, lamp 9 s, an
// approval, an abort). And a change already waiting for approval is never asked again: the planner manager keeps an existing
// candidate without isExecutionRequested (planner_manager.cpp "module already exist").
//   walk 1: ego's lane is followed along the route from ego's own lanelet (getNextLaneletWithinRoute) until it leaves the
//           route (zone measured to that lanelet's end, changes due counted there) or reaches the goal section / runs on
//           20 km (no hold: a lane that continues to the goal, as before).
//   recheck 1 (default with walk): a change still waiting for approval is cancelled while the zone holds it (no blinker, no
//           candidate, no approval before the zone). An approved change is never touched.
//   free 1: the zone is counted in metres where a change may START: every intersection piece in it (a turn_direction
//           lanelet whose bounds do not allow lane changes, where is_near_regulatory_element blocks the request) and the
//           max prepare length before it are added, until stable. 24 Nov road: the 130 / 180 m zone before 2096569 /
//           2096570 holds two junctions (2096559-61, 2096565-67): the change was pushed past the first one onto the 57 m
//           piece 2118547 (a squeezed change and a stand there); counted in free metres it starts on the 614 m lanelet.
// The zone itself is NERO_LC_COMMIT_ZONE's (D0 + D1 x changes due [+ busy]). Unset / "0" = the car (current_lanes.back()).
const NormalLaneChange::NeroCommitRouteParam & NormalLaneChange::nero_commit_route_param()
{
  static const NeroCommitRouteParam p = [] {
    NeroCommitRouteParam r;
    if (const char * e = std::getenv("NERO_LC_COMMIT_ROUTE")) {
      int w = 0, c = 1, f = 0;
      const int n = std::sscanf(e, "%d,%d,%d", &w, &c, &f);
      r.walk = n >= 1 && w > 0;
      r.recheck = r.walk && (n < 2 || c > 0);
      r.free = r.walk && n >= 3 && f > 0;
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"), "[NERO_LC_COMMIT_ROUTE] on: walk %d recheck %d free %d (from '%s')",
        r.walk ? 1 : 0, r.recheck ? 1 : 0, r.free ? 1 : 0, e);
    }
    return r;
  }();
  return p;
}

// NERO_LC_BUSY_CLEAR (lclate 2026-11-30, QUEUE LCSOAQ-1130): while a change asked early by the busy extension waits (its approval held)
// because static avoidance shifts the path ahead, the lamp stays off and no held lean is started: the robot passes the parked car as
// without a change wanted, and signals again once past it (sim S5 C5 1130-071858: the lamp on from 279 m through the 0.7-1.56 m shift
// round 5823 and back read as "it wanted to start switching lanes", Ahmed 29 Nov). Inside the base zone: the car + lcturn_1129.
bool NormalLaneChange::nero_busy_lamp_off() const
{
  const double m = nero_busy_clear_m();
  if (m <= 0.0 || type_ != LaneChangeModuleType::NORMAL || direction_ != Direction::LEFT) return false;
  const auto bp = nero_busy_part().find(this);
  if (
    bp == nero_busy_part().end() || std::chrono::steady_clock::now() - bp->second.when > std::chrono::milliseconds(500) ||
    bp->second.to_end <= bp->second.base_zone + 3.0) {
    return false;
  }
  double sh = 0.0, sa = 0.0, ov = 0.0, oa = 0.0;
  const bool off = nero_busy_shift_ahead(m, sh, sa, ov, oa);
  if (off) {
    static double bl = 0.0;
    const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (now - bl > 1.0) {
      bl = now;
      RCLCPP_INFO(
        logger_, "[NERO_LC_BUSY_CLEAR] lamp off while the early change waits: the previous module's path is shifted %+.2f m %.1f m ahead",
        sh, sa);
    }
  }
  return off;
}

namespace
{
std::unordered_map<const void *, std::array<double, 2>> & nero_busy_offs()
{
  static std::unordered_map<const void *, std::array<double, 2>> m;
  return m;
}
}  // namespace

// NERO_LC_BUSY_CLEAR (lclate 2026-11-30): within <lookahead> m ahead of ego, the largest offset of the previous module's path from the
// current lane's centre (static avoidance's shift; + = left) and how far the body would be over the left line; true = a shift (> 0.3 m)
// or the body over the line (> 0.05 m)
bool NormalLaneChange::nero_busy_shift_ahead(
  const double lookahead, double & shift, double & shift_at, double & over, double & over_at) const
{
  shift = shift_at = over = over_at = 0.0;
  if (
    lookahead <= 0.0 || !common_data_ptr_ || !common_data_ptr_->is_data_available() || !common_data_ptr_->is_lanes_available() ||
    common_data_ptr_->lanes_ptr->current.empty()) {
    return false;
  }
  // computed once per planning cycle per instance (the approval hold, the waiting output's lamp and the held lean ask it in the same
  // cycle: the cost gate on S5 counted the scan three times per waiting cycle)
  struct Memo
  {
    std::chrono::steady_clock::time_point t{};
    double shift{0.0}, shift_at{0.0}, over{0.0}, over_at{0.0};
    bool res{false};
  };
  static std::unordered_map<const void *, Memo> memo;
  const auto t_now = std::chrono::steady_clock::now();
  if (auto mi = memo.find(this); mi != memo.end() && t_now - mi->second.t < std::chrono::milliseconds(40)) {
    shift = mi->second.shift, shift_at = mi->second.shift_at, over = mi->second.over, over_at = mi->second.over_at;
    return mi->second.res;
  }
  const auto & cur_lanes = common_data_ptr_->lanes_ptr->current;
  const auto & pts = prev_module_output_.path.points;
  // NERO_LC_BUSY_OWN: the poses as the previous module gave them (this module's own lean taken out), when this cycle wrote one
  const std::vector<geometry_msgs::msg::Pose> * raw = nullptr;
  if (nero_busy_own().on) {
    const auto rit = nero_raw_prev().find(this);
    if (rit != nero_raw_prev().end() && rit->second.poses.size() == pts.size()) raw = &rit->second.poses;
  }
  const auto pose_at = [&](const size_t k) -> const geometry_msgs::msg::Pose & {
    return raw != nullptr ? (*raw)[k] : pts[k].point.pose;
  };
  const double half_w = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  const auto & ego = common_data_ptr_->get_ego_pose().position;
  double along = 0.0, next_at = 0.0;
  bool ahead = false;
  double off_lo = 0.0, off_hi = 0.0;  // NERO_LC_BUSY_TOWARD: the most right / left offset ahead
  for (size_t i = 0; i < pts.size(); ++i) {
    const auto & p = pose_at(i).position;
    if (!ahead) {
      // the first path point ahead of ego (the path starts a little behind it)
      if (i + 1 < pts.size()) {
        const auto & q = pose_at(i + 1).position;
        const double dx = q.x - p.x, dy = q.y - p.y;
        if ((ego.x - p.x) * dx + (ego.y - p.y) * dy > dx * dx + dy * dy) continue;
      }
      ahead = true;
    } else {
      const auto & q = pose_at(i - 1).position;
      along += std::hypot(p.x - q.x, p.y - q.y);
    }
    if (along > lookahead) break;
    if (along < next_at) continue;  // sample every 1.5 m of path
    next_at = along + 1.5;
    lanelet::ConstLanelet ll;
    if (!lanelet::utils::query::getClosestLanelet(cur_lanes, pose_at(i), &ll)) continue;
    const lanelet::BasicPoint2d pt(p.x, p.y);
    const bool inside = boost::geometry::covered_by(pt, ll.polygon2d().basicPolygon());
    const double room = inside ? static_cast<double>(lanelet::geometry::distance2d(ll.leftBound2d(), pt)) : 0.0;
    if (half_w - room > over) {
      over = half_w - room;
      over_at = along;
    }
    const double room_r = inside ? static_cast<double>(lanelet::geometry::distance2d(ll.rightBound2d(), pt)) : 0.0;
    const double off = inside ? 0.5 * (room_r - room) : 0.0;
    off_lo = std::min(off_lo, off);
    off_hi = std::max(off_hi, off);
    if (std::abs(off) > std::abs(shift)) {
      shift = off;
      shift_at = along;
    }
  }
  const bool res = over > 0.05 || std::abs(shift) > 0.3;
  memo[this] = Memo{t_now, shift, shift_at, over, over_at, res};
  nero_busy_offs()[this] = {off_lo, off_hi};  // NERO_LC_BUSY_TOWARD
  return res;
}

namespace
{
// NERO_LC_BUSY_TOWARD's fields (see below); moved out of nero_busy_shift_toward unchanged (lczone: NERO_LC_BUSY_OWN reads <min_due>)
const std::array<double, 3> & nero_busy_toward_cfg()
{
  static const std::array<double, 3> cfg = [] {
    std::array<double, 3> p{-1.0, 0.2, 2.0};
    if (const char * e = std::getenv("NERO_LC_BUSY_TOWARD")) std::sscanf(e, "%lf,%lf,%lf", &p[0], &p[1], &p[2]);
    if (p[0] > 0.0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_BUSY_TOWARD] on: no busy-clear hold while the path ahead is shifted >= %.2f m toward the target lane (away <= %.2f m), "
        "with >= %.0f changes due",
        p[0], p[1], p[2]);
    }
    return p;
  }();
  return cfg;
}
}  // namespace

// NERO_LC_BUSY_TOWARD=<min_toward m>[,<max_away m>] (lcfinish-3 2026-12-01, QUEUE LCLATE-1129 #8; sim S5 1201-102013 25.5-41.3 s and
// lcfinish-2's three misses 26-41 s): NERO_LC_BUSY_CLEAR held the early (busy-lane) LEFT change for ~15 s while static avoidance shifted the
// path up to +1.37 m TOWARD the target lane round the angle-parked row, with the target lane's gap clear by the module's own safety check
// (`ACCEPT` every searched cycle 30.8-41.3 s); the gap closed meanwhile. With the switch that hold (and NERO_LC_BUSY_SEARCH's search skip
// under it) does not apply while, within BUSY_CLEAR's look-ahead, the previous module's path is shifted >= <min_toward> m toward the target
// lane and nowhere more than <max_away> m away from it: the change is approved only by the module's own checks (safety, sight, yield,
// commit zone) as anywhere else, its prepare segment starts on static avoidance's shifted path. A shift AWAY from the target lane, or the
// body over the line without a toward shift, holds as before. The lamp stays off during the shift until a change is approved (lclate's
// rule unchanged). Log `[NERO_LC_BUSY_TOWARD]` once a second. Unset / 0 = the base (BUSY_CLEAR's hold for every shift).
bool NormalLaneChange::nero_busy_shift_toward() const
{
  // 3rd field <min_due> (default 2; lcfinish-3 sim S5 copy map 1201-103834 / 104222 / 104318: released for the SECOND change too, the robot
  // crossed into the far-left lane 172-197 m before the end (lcfinish-2: 89-99 m), met a parked outline there (?72919,41514) and
  // obstacle_stop braked -3.4 to a stand): only a change with >= <min_due> changes still due from ego's lane is released (the first of
  // two toward the U-turn); the last change keeps BUSY_CLEAR's hold.
  const auto & cfg = nero_busy_toward_cfg();
  if (cfg[0] <= 0.0 || type_ != LaneChangeModuleType::NORMAL || direction_ != Direction::LEFT) return false;
  if (const auto bp = nero_busy_part().find(this); bp == nero_busy_part().end() || bp->second.n_due < static_cast<int>(cfg[2] + 0.5)) {
    return false;
  }
  double sh = 0.0, sa = 0.0, ov = 0.0, oa = 0.0;
  nero_busy_shift_ahead(nero_busy_clear_m(), sh, sa, ov, oa);
  const auto it = nero_busy_offs().find(this);
  if (it == nero_busy_offs().end()) return false;
  const double lo = it->second[0], hi = it->second[1];
  return hi >= cfg[0] && lo >= -cfg[1];
}

// NERO_LC_BUSY_OWN (see nero_busy_own): the last change (one NERO_LC_BUSY_TOWARD does not release) holding its own lean (> 0.3 m within
// NERO_LC_BUSY_CLEAR's look-ahead, this cycle) in the busy extension's early part waits for the base zone; returns the lean (0 = no hold)
double NormalLaneChange::nero_busy_own_hold() const
{
  if (!nero_busy_own().on || type_ != LaneChangeModuleType::NORMAL || direction_ != Direction::LEFT || nero_busy_clear_m() <= 0.0) {
    return 0.0;
  }
  const auto bp = nero_busy_part().find(this);
  if (
    bp == nero_busy_part().end() || std::chrono::steady_clock::now() - bp->second.when > std::chrono::milliseconds(500) ||
    bp->second.to_end <= bp->second.base_zone + 3.0) {
    return 0.0;
  }
  const auto & tc = nero_busy_toward_cfg();
  if (tc[0] > 0.0 && bp->second.n_due >= static_cast<int>(tc[2] + 0.5)) return 0.0;  // BUSY_TOWARD releases this one: no own-lean hold
  const auto rit = nero_raw_prev().find(this);
  if (rit == nero_raw_prev().end() || rit->second.own_max <= 0.3) return 0.0;
  return rit->second.own_max;
}

bool NormalLaneChange::nero_commit_zone_holds(const char * where)
{
  static const std::array<double, 3> cz = [] {
    double d0 = -1.0, d1 = 40.0, busy = 0.0;
    if (const char * e = std::getenv("NERO_LC_COMMIT_ZONE")) {
      std::sscanf(e, "%lf,%lf,%lf", &d0, &d1, &busy);
    }
    return std::array<double, 3>{d0, std::max(d1, 0.0), std::max(busy, 0.0)};
  }();
  if (
    cz[0] <= 0.0 || type_ != LaneChangeModuleType::NORMAL || direction_ != Direction::LEFT || !common_data_ptr_ ||
    !common_data_ptr_->is_data_available() || !common_data_ptr_->is_lanes_available()) {
    return false;
  }
  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;
  if (current_lanes.empty()) {
    return false;
  }
  const auto & rh = common_data_ptr_->route_handler_ptr;
  const auto & ego_pose = common_data_ptr_->get_ego_pose();
  // ego's own lanelet: the current lane nearest ego (current_lanes is ego's lane sequence, refreshed while waiting)
  lanelet::ConstLanelet ego_ll;
  if (!lanelet::utils::query::getClosestLanelet(current_lanes, ego_pose, &ego_ll)) {
    return false;
  }
  // walk along the route; the part beyond ego's lanelet is cached per (instance, lanelet, route)
  struct Walk
  {
    lanelet::Id from{lanelet::InvalId};
    int32_t sec{0};
    uint32_t nanosec{0};
    bool leaves{false};
    lanelet::Id leave_id{lanelet::InvalId};
    double beyond{0.0};  // length of the lanelets after ego's lanelet up to and including the leaving one
    int n_due{1};
    int hops{0};
    std::vector<std::pair<double, double>> ix;  // free 1: intersection pieces as (distance of their end before the route end, length)
  };
  static std::unordered_map<const void *, Walk> cache;
  const auto stamp = getRouteHeader().stamp;
  auto & w = cache[this];
  if (w.from != ego_ll.id() || w.sec != stamp.sec || w.nanosec != stamp.nanosec) {
    w = Walk{};
    w.from = ego_ll.id();
    w.sec = stamp.sec;
    w.nanosec = stamp.nanosec;
    constexpr double kMaxSearch = 20000.0;
    std::unordered_set<lanelet::Id> seen{ego_ll.id()};
    lanelet::ConstLanelet cur = ego_ll;
    while (w.beyond < kMaxSearch) {
      if (rh->isInGoalRouteSection(cur)) {
        break;  // ego's lane reaches the goal's section: not a lane that leaves the route (as before)
      }
      lanelet::ConstLanelet next;
      if (!rh->getNextLaneletWithinRoute(cur, &next)) {
        w.leaves = true;
        w.leave_id = cur.id();
        w.n_due = std::max(1, std::abs(rh->getNumLaneToPreferredLane(cur, Direction::LEFT)));
        break;
      }
      if (!seen.insert(next.id()).second) {
        break;  // loop in the route: no hold
      }
      const double next_len = lanelet::utils::getLaneletLength2d(next);
      if (nero_commit_route_param().free && next.hasAttribute("turn_direction")) {
        bool lc_yes = false;
        for (const auto & bound : {next.rightBound(), next.leftBound()}) {
          if (
            bound.hasAttribute(lanelet::AttributeNamesString::LaneChange) &&
            bound.attribute(lanelet::AttributeNamesString::LaneChange).value() == std::string("yes")) {
            lc_yes = true;
          }
        }
        if (!lc_yes) {
          w.ix.emplace_back(w.beyond + next_len, next_len);  // its end measured from ego's lanelet end for now
        }
      }
      w.beyond += next_len;
      ++w.hops;
      cur = next;
    }
    if (w.leaves) {
      for (auto & e : w.ix) e.first = w.beyond - e.first;  // -> distance of the piece's end before the route end
    } else {
      w.ix.clear();
    }
  }
  if (!w.leaves) {
    return false;
  }
  const double s_ego = lanelet::utils::getArcCoordinates({ego_ll}, ego_pose).length;
  const double to_end = std::max(0.0, lanelet::utils::getLaneletLength2d(ego_ll) - s_ego) + w.beyond;
  double zone = cz[0] + cz[1] * static_cast<double>(w.n_due);
  bool busy = false;
  if (cz[2] > 0.0) {
    const auto spd = [](const auto & o) { return std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y); };
    // NERO_LC_BUSY_CLEAR on (lclate 2026-11-30): only a car whose centre is inside the target lane makes it busy. The escort following
    // in ego's own lane 1.4 m toward the line (sim c07 fol3 1130-082616: chase car 39.6 m behind) overlapped the target lane, read as
    // busy and released the request at 280 m instead of 180 m in a free lane (the LCEARLY early lamp).
    const auto & tl = common_data_ptr_->lanes_ptr->target;
    const auto in_target = [&](const auto & o) {
      if (nero_busy_clear_m() <= 0.0) return true;
      const lanelet::BasicPoint2d c(o.initial_pose.position.x, o.initial_pose.position.y);
      for (const auto & ll : tl) {
        if (boost::geometry::covered_by(c, ll.polygon2d().basicPolygon())) return true;
      }
      return false;
    };
    for (const auto & o : filtered_objects_.target_lane_trailing) {
      if (spd(o) > 2.0 && std::abs(o.dist_from_ego) < 80.0 && in_target(o)) busy = true;
    }
    for (const auto & o : filtered_objects_.target_lane_leading.moving) {
      if (spd(o) > 2.0 && std::abs(o.dist_from_ego) < 40.0 && in_target(o)) busy = true;
    }
    // NERO_LC_BUSY_HOLD=<s> (lclate-2 2026-11-30, QUEUE LCLATE-1129): once the busy extension has had ego inside its longer zone on this
    // approach (the early change could be asked), the target lane seen free (no moving car within 80 m behind / 40 m ahead) keeps the
    // longer zone for <s> s after the last busy sighting: a gap opening in the busy lane no longer withdraws the waiting change (the zone
    // falling back to the base one cancels it through NERO_LC_COMMIT_ROUTE's recheck) and leaves the robot to ask again at the base zone
    // in the queue (S5 long no831e 1130-103259: safe from 203 m, held for static avoidance's return until 74.5 s, the lane read free at
    // 75.4 s as 5472 went 40 m ahead -> withdrawn, asked again at 129 m, stand beside the queue). A lane never seen busy on the approach
    // keeps the base zone (free lanes as before). Keyed by the lane where ego's lane leaves the route (the idle instance asks, the
    // waiting one rechecks); a new approach (to_end grows by > 30 m) starts unlatched. 0 / unset = the base.
    static const double busy_hold_s = [] {
      double v = 0.0;
      if (const char * e = std::getenv("NERO_LC_BUSY_HOLD")) v = std::atof(e);
      return std::max(0.0, v);
    }();
    if (busy_hold_s > 0.0) {
      struct BusyLatch
      {
        double to_end{-1.0};
        bool armed{false};
        std::chrono::steady_clock::time_point last_busy{};
      };
      static std::unordered_map<lanelet::Id, BusyLatch> latch;
      auto & bl = latch[w.leave_id];
      const auto now_bl = std::chrono::steady_clock::now();
      if (bl.to_end >= 0.0 && to_end > bl.to_end + 30.0) bl = BusyLatch{};
      bl.to_end = to_end;
      if (busy) {
        bl.last_busy = now_bl;
        // NERO_LC_BUSY_ARM=1 (lcperfect-4 2026-12-13, RC-ROUTE C2 left): a busy sighting up to one hold time of ego's travel
        // before the longer zone arms the latch too. Sim g01_1209 dense (1213-161157): busy from 578 to 368 m (zone 330 m), free
        // at 332 m (a platoon gap) -> never armed -> zone 180 m, the change held through the gap, asked at 222 m into the next
        // platoon, every cycle unsafe, given up 71 m before the lane end -> a 3.2 km detour. Unset = the car (armed inside only).
        static const bool busy_arm = [] {
          const char * e = std::getenv("NERO_LC_BUSY_ARM");
          return e != nullptr && std::atoi(e) > 0;
        }();
        const double arm_m = busy_arm ? std::max(getEgoVelocity(), 2.0) * busy_hold_s : 0.0;
        if (to_end <= zone + cz[2] + arm_m) {
          if (!bl.armed && busy_arm && to_end > zone + cz[2]) {
            RCLCPP_INFO(
              logger_, "[NERO_LC_BUSY_ARM] (%s) target lane busy %.0f m before the lane end, %.0f m before the busy zone (%.0f m, "
              "arm reach %.0f m): the busy hold is armed", where, to_end, to_end - zone - cz[2], zone + cz[2], arm_m);
          }
          bl.armed = true;
        }
      } else if (
        bl.armed && to_end > zone &&
        std::chrono::duration<double>(now_bl - bl.last_busy).count() < busy_hold_s) {
        busy = true;
        static std::unordered_map<std::string, double> last_hold_log;
        const double now_s = std::chrono::duration<double>(now_bl.time_since_epoch()).count();
        double & lh = last_hold_log[where];
        if (now_s - lh > 1.0) {
          lh = now_s;
          RCLCPP_INFO(
            logger_, "[NERO_LC_BUSY_HOLD] (%s) target lane free for %.1f s (< %.0f s) on a busy approach: zone kept at %.0f m (lane end in %.0f m)",
            where, std::chrono::duration<double>(now_bl - bl.last_busy).count(), busy_hold_s, zone + cz[2], to_end);
        }
      } else if (
        nero_busy_own().on && bl.armed && to_end > zone && to_end <= zone + cz[2] &&
        std::chrono::duration<double>(now_bl - std::max(nero_lean_held_last(0), nero_lean_out_last(0))).count() <
          nero_busy_own().lean_s) {
        // NERO_LC_BUSY_OWN: the waiting change holds its lean (the lamp and the lean already told the lane): not withdrawn when the
        // busy extension ends; the same for its re-created instance's request (planner_manager re-creates a displaced waiting change)
        busy = true;
        static std::unordered_map<std::string, double> last_own_log;
        const double now_s = std::chrono::duration<double>(now_bl.time_since_epoch()).count();
        double & lo = last_own_log[where];
        if (now_s - lo > 1.0) {
          lo = now_s;
          RCLCPP_INFO(
            logger_, "[NERO_LC_BUSY_OWN] (%s) target lane free for %.1f s on a busy approach, the waiting change holds its lean: zone kept at "
            "%.0f m (lane end in %.0f m), not withdrawn",
            where, std::chrono::duration<double>(now_bl - bl.last_busy).count(), zone + cz[2], to_end);
        }
      }
    }
    if (busy) zone += cz[2];
  }
  double zone_free_add = 0.0;
  if (nero_commit_route_param().free && !w.ix.empty()) {
    const double margin = std::max(0.0, common_data_ptr_->transient_data.max_prepare_length);
    const double base = zone;
    for (int it = 0; it < 8; ++it) {
      double add = 0.0;
      for (const auto & [end_before, len] : w.ix) {
        if (end_before < base + add) add += len + margin;  // the piece reaches into the zone: no change may start there
      }
      if (std::abs(add - zone_free_add) < 1e-6) break;
      zone_free_add = add;
    }
    zone = base + zone_free_add;
  }
  // NERO_LC_BUSY_CLEAR reads where ego is against the zone without the busy extension (refreshed by the request / recheck calls)
  nero_busy_part()[this] = {
    to_end, cz[0] + cz[1] * static_cast<double>(w.n_due) + zone_free_add, std::chrono::steady_clock::now(),
    static_cast<int>(w.n_due)};
  if (to_end <= zone) {
    return false;
  }
  static std::unordered_map<std::string, double> last_log;
  const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  double & l = last_log[where];
  if (now - l > 1.0) {
    l = now;
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_COMMIT_ZONE] left change held (%s): lane %ld ends in %.0f m, zone %.0f m (%d change%s due%s, +%.0f m "
      "intersection pieces); route walk from %ld, %d lanelet%s on (current lanes end at %ld)",
      where, w.leave_id, to_end, zone, w.n_due, w.n_due > 1 ? "s" : "", busy ? ", target lane busy" : "", zone_free_add,
      ego_ll.id(), w.hops, w.hops == 1 ? "" : "s", current_lanes.back().id());
  }
  return true;
}

bool NormalLaneChange::nero_commit_zone_recheck()
{
  return nero_commit_route_param().recheck && nero_commit_zone_holds("waiting change cancelled");
}

namespace
{
struct NeroKeepRightGate
{
  double min_end{-1.0};  // <= 0: off
  double lead_dv{1.0};
  double lead_m{50.0};
  double lead_t{30.0};
};

const NeroKeepRightGate & nero_keep_right_gate()
{
  static const NeroKeepRightGate g = [] {
    NeroKeepRightGate r;
    if (const char * e = std::getenv("NERO_LC_KEEP_RIGHT_GATE")) {
      std::sscanf(e, "%lf,%lf,%lf,%lf", &r.min_end, &r.lead_dv, &r.lead_m, &r.lead_t);
    }
    return r;
  }();
  return g;
}

// UN R79 5.6.4.7: the gap a rear vehicle needs to brake at 3 m/s^2 after 0.4 s and keep a 1 s gap
double nero_scrit(const double v_e, const double v_r)
{
  const double dv = std::max(v_r - v_e, 0.0);
  return dv * 0.4 + dv * dv / 6.0 + v_e * 1.0;
}

bool nero_kr_log_tick()
{
  static double last = 0.0;
  const double now =
    std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (now - last < 1.0) return false;
  last = now;
  return true;
}
}  // namespace

namespace
{
// NERO_LC_KEEP_RIGHT_NEEDED=1 (lcperfect-4 2026-12-13, fix D of RC-ROUTE cause C2): a right change the ROUTE needs is not a
// keep-right change at any distance. Needed = ego's lane sequence leaves the route before the goal's section (the lane end the
// give-up and the terminal use) and the preferred lane at that end lies to the right. Before: every right change with the lane
// end > NERO_LC_KEEP_RIGHT_GATE's first field (120 m) away was held by the keep-right gate (4.5 m/s minimum, rear view for an
// unseen car at 60 km/h, junction fit, lamp first after a U-turn) and only the last 120 m were a needed change: 12-09 G01 had
// 49 m (120 -> 71 m, the give-up) for two right changes; in the sim (lcp06, fix A's 750 m for 2 changes) the gate held the
// second change from 733 m to 132 m on the meter alone (passing platoon shadows), then the give-up. A keep-right change whose
// lane carries on in the route (kr_uturn, kru_flow: leaves_route 0) is untouched. Unset / 0 = the car.
bool nero_kr_needed_on()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_LC_KEEP_RIGHT_NEEDED");
    return e != nullptr && std::atoi(e) > 0;
  }();
  return on;
}
}  // namespace

bool NormalLaneChange::nero_keep_right_discretionary() const
{
  const auto & g = nero_keep_right_gate();
  if (
    g.min_end <= 0.0 || type_ != LaneChangeModuleType::NORMAL || direction_ != Direction::RIGHT || !common_data_ptr_ ||
    !common_data_ptr_->is_data_available() || !common_data_ptr_->is_lanes_available()) {
    return false;
  }
  if (common_data_ptr_->transient_data.dist_to_terminal_end <= g.min_end) {
    return false;
  }
  if (nero_kr_needed_on()) {
    const auto & current_lanes = common_data_ptr_->lanes_ptr->current;
    const auto & target_lanes = common_data_ptr_->lanes_ptr->target;
    if (!current_lanes.empty()) {
      const auto & rh = common_data_ptr_->route_handler_ptr;
      const auto & last = current_lanes.back();
      lanelet::ConstLanelet next;
      const bool leaves_route = !rh->isInGoalRouteSection(last) && !rh->getNextLaneletWithinRoute(last, &next);
      const int to_pref = leaves_route ? rh->getNumLaneToPreferredLane(last, Direction::RIGHT) : 0;
      if (leaves_route && to_pref < 0) {
        // one line per (instance, lane end, target) while it lasts
        struct Seen
        {
          lanelet::Id last{lanelet::InvalId};
          lanelet::Id target{lanelet::InvalId};
        };
        static std::unordered_map<const void *, Seen> seen;
        auto & s = seen[this];
        const lanelet::Id tgt = target_lanes.empty() ? lanelet::InvalId : target_lanes.front().id();
        if (s.last != last.id() || s.target != tgt) {
          s.last = last.id();
          s.target = tgt;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_KEEP_RIGHT_NEEDED] right change into %ld is a route change, not a keep-right change: lane %ld leaves the "
            "route in %.0f m (> %.0f m), the preferred lane is %d to the right: the keep-right gate does not hold it",
            tgt, last.id(), common_data_ptr_->transient_data.dist_to_terminal_end, g.min_end, -to_pref);
        }
        return false;
      }
    }
  }
  return true;
}

namespace
{
// KRVIEW-1210 (NERO_LC_KEEP_RIGHT_GATE 13th field <view hold s>): per instance, one rear view (meter) block EPISODE (odometry clock):
// it starts at a cycle the meter rule alone holds the gate (since; < 0: no episode), sums the time the meter blocked (blocked: a
// meter that flickers adds up, kv2), and ends only once the gate has passed <steady s> in a row (pass_since: the first pass after
// the last block) or another rule holds the gate; seen = the last cycle recorded; logged: 0 none, 1 holding, 2 over
struct NeroKrViewBlock
{
  double since{-1.0};
  double last{-1.0};
  double blocked{0.0};
  double pass_since{-1.0};
  double seen{-1.0};
  int logged{0};
};
std::unordered_map<const void *, NeroKrViewBlock> & nero_kr_view_blocks()
{
  static std::unordered_map<const void *, NeroKrViewBlock> m;
  return m;
}
}  // namespace

bool NormalLaneChange::nero_keep_right_gate_blocks() const
{
  return !nero_kr_gate_why().empty();
}

bool NormalLaneChange::nero_kr_instance() const
{
  return nero_kr::param().src == 1 && type_ == LaneChangeModuleType::NORMAL && direction_ == Direction::RIGHT &&
         nero_keep_right_discretionary();
}

// The gate's verdict ("" = passes). keepright-3: computed once per planning cycle per instance (the request, the held lean, the
// approval hold and the waiting change's cancel ask it in the same cycle), keyed by the odometry stamp.
std::string NormalLaneChange::nero_kr_gate_why() const
{
  if (!nero_keep_right_discretionary()) {
    return "";
  }
  struct Cache
  {
    int32_t sec{-1};
    uint32_t nsec{0};
    std::string why;
  };
  static std::unordered_map<const NormalLaneChange *, Cache> cache;
  const auto & odom_stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
  {
    auto & c = cache[this];
    if (c.sec == odom_stamp.sec && c.nsec == odom_stamp.nanosec) {
      return c.why;
    }
  }
  const auto & g = nero_keep_right_gate();
  const auto & kp = nero_kr::param();
  const double v_e = std::max(0.0, getEgoVelocity());
  // the speed ego drives at: the planner's max_vel, or the external limit when lower (the car's 20 km/h cap)
  double v_max = common_data_ptr_->bpp_param_ptr->max_vel;
  if (planner_data_ && planner_data_->external_limit_max_velocity) {
    v_max = std::min(v_max, static_cast<double>(planner_data_->external_limit_max_velocity->max_velocity));
  }
  const auto speed = [](const auto & o) { return std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y); };
  // keepright-3 (NERO_LC_KEEP_RIGHT_GATE field 5 >= 1): the rear view meter, measured every cycle on the car's occupancy grid
  // (utils/nero_kr.hpp / src/nero_kr.cpp): the target lane behind ego's rear, every branch leading into it
  nero_kr::Result mr;
  const bool metered = kp.src >= 1;
  if (metered) {
    std::vector<lanelet::ConstLanelets> chains;
    const auto & tl = common_data_ptr_->lanes_ptr->target;
    if (!tl.empty()) {
      // keepright-4: the meter walks the lanes behind the target lanelet itself (routing graph, every branch, range + 20 m),
      // not the module's preceding_target (computed when the lane set changes, for the module's own checks, cut at the current
      // lanes): runs 1208-091858 / 092419 read "no mapped lane behind" (view 0 or a fixed 16 m) with mapped lanes behind.
      // The chain runs on through the target lanes up to the one holding ego's rear bumper.
      const auto & ep = common_data_ptr_->get_ego_pose();
      const auto & q = ep.orientation;
      const double eyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      const double ro = common_data_ptr_->bpp_param_ptr->vehicle_info.rear_overhang_m;
      const lanelet::BasicPoint2d rp(ep.position.x - std::cos(eyaw) * ro, ep.position.y - std::sin(eyaw) * ro);
      // keepright-5: ego's rear bumper is in ITS lane, never inside a target lanelet (the old `inside` test never matched, the
      // chain stopped at tl.front() and every cell read "no mapped lane behind" once the rear passed its end: run 1208-100823
      // view 0 for 5-14 s on a straight at 5.6 m/s). Find the target lanelet beside the rear by arc length along the target
      // lanes, and take one more (the meter walks back from the rear's projection; a lanelet ahead costs nothing).
      size_t k_end = 0;
      {
        geometry_msgs::msg::Pose rpose = ep;
        rpose.position.x = rp.x();
        rpose.position.y = rp.y();
        const double s_r = lanelet::utils::getArcCoordinates(tl, rpose).length;
        double acc = 0.0;
        const size_t n_tl = std::min<size_t>(tl.size(), 4);
        for (size_t i = 0; i < n_tl; ++i) {
          k_end = i;
          acc += lanelet::utils::getLaneletLength2d(tl[i]);
          if (s_r <= acc) break;
        }
        k_end = std::min(k_end + 1, n_tl - 1);
      }
      const lanelet::ConstLanelets head(tl.begin(), tl.begin() + static_cast<std::ptrdiff_t>(k_end) + 1);
      const auto seqs =
        common_data_ptr_->route_handler_ptr->getPrecedingLaneletSequence(tl.front(), kp.range + 20.0, {tl.front()});
      for (const auto & seq : seqs) {
        if (chains.size() >= 8) break;
        auto ch = seq;
        ch.insert(ch.end(), head.begin(), head.end());
        chains.push_back(ch);
      }
      if (chains.empty()) chains.push_back(head);
      auto & ks = nero_kr::state(this);
      ks.chains.clear();
      for (const auto & ch : chains) {
        if (!ks.chains.empty()) ks.chains += " | ";
        for (size_t i = 0; i < ch.size(); ++i) {
          ks.chains += (i ? "<" : "") + std::to_string(ch[ch.size() - 1 - i].id());
        }
      }
    }
    std::vector<nero_kr::Obj> objs;
    if (planner_data_ && planner_data_->dynamic_object) {
      objs.reserve(planner_data_->dynamic_object->objects.size());
      for (const auto & o : planner_data_->dynamic_object->objects) {
        nero_kr::Obj x;
        x.pose = o.kinematics.initial_pose_with_covariance.pose;
        x.lx = o.shape.dimensions.x;
        x.ly = o.shape.dimensions.y;
        x.h = o.shape.dimensions.z;
        x.v = std::hypot(
          o.kinematics.initial_twist_with_covariance.twist.linear.x, o.kinematics.initial_twist_with_covariance.twist.linear.y);
        x.id = autoware_utils::to_hex_string(o.object_id);
        objs.push_back(x);
      }
    }
    // the grid's age against the odometry stamp (the planner's clock may be the system clock under a replay's sim time)
    const rclcpp::Time now(odom_stamp, RCL_ROS_TIME);
    mr = nero_kr::measure(
      planner_data_ ? planner_data_->occupancy_grid.get() : nullptr, now, chains, common_data_ptr_->get_ego_pose(),
      common_data_ptr_->bpp_param_ptr->vehicle_info.rear_overhang_m, objs);
  }
  std::string why;
  double need_log = -1.0;
  const auto block = [&](const char * w, const double a, const double b) {
    char buf[256];
    std::snprintf(buf, sizeof(buf), "%s %.1f / %.1f", w, a, b);
    why = buf;
    if (nero_kr_log_tick()) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_KEEP_RIGHT_GATE] keep-right change held (%s %.1f / %.1f), v_e %.1f (max %.1f), end in %.0f m",
        w, a, b, v_e, v_max, common_data_ptr_->transient_data.dist_to_terminal_end);
    }
  };
  const auto & target = common_data_ptr_->lanes_ptr->target;
  // the unseen car comes along the target lane BEHIND ego: the highest speed limit of the target lanelet beside ego and
  // the preceding target lanelets (a junction piece's own turn limit, e.g. 10 km/h, is not the limit of the road behind
  // it; run 1024-220631); a lanelet without a tag counts as 50 km/h
  double limit_kmh = target.empty() ? 50.0 : target.front().attributeOr("speed_limit", 50.0);
  for (const auto & seq : common_data_ptr_->lanes_ptr->preceding_target) {
    for (const auto & ll : seq) {
      limit_kmh = std::max(limit_kmh, ll.attributeOr("speed_limit", 50.0));
    }
  }
  const double v_phantom = (limit_kmh + 30.0) / 3.6;
  const double need = nero_scrit(v_e, v_phantom);
  need_log = need;
  // KRUTURN-1209 (NERO_LC_KR_UTURN): in the window after a U-turn the "no lamp" reasons (the time between two changes, rule (a)) are
  // judged before the speed, the verdict's kind is kept (1 = a waiting kind: the lamp stays on, 2 / 3 = no lamp) and below the
  // minimum speed the gate may pass with the rear view >= S_crit + the request margin (<slow>). Unset: kru_on false, nothing changes.
  nero_kru_tick();
  const double now_o = static_cast<double>(odom_stamp.sec) + 1e-9 * static_cast<double>(odom_stamp.nanosec);
  const bool kru_on = nero_kr::kru_param().on && kp.src == 1;
  const bool kru_w = kru_on && nero_kr::kru_open(now_o);
  int kru_kind = 0;
  bool meter_rule = false;  // KRVIEW-1210: this cycle's hold is the rear view (meter) rule's
  // rule (a), see below: the first slower / standing car ahead in the target lane that holds the change
  const auto slower_ahead = [&](double & d_lead, double & v_lead) {
    const auto & lead = filtered_objects_.target_lane_leading;
    for (const auto * set : {&lead.moving, &lead.stopped, &lead.stopped_at_bound}) {
      for (const auto & o : *set) {
        const double v = speed(o);
        if (v >= v_max - g.lead_dv) {
          continue;
        }
        const bool reach = v >= 0.5 && o.dist_from_ego / std::max(v_max - v, 0.1) < g.lead_t;
        if (o.dist_from_ego < g.lead_m || reach) {
          d_lead = o.dist_from_ego;
          v_lead = v;
          return true;
        }
      }
    }
    return false;
  };
  // keepright-4: rule (a) as it will stand at the crossing (run 1208-092419: a drift held 3 s next to the line was given back when
  // a standing car in the target lane came within lead_m 50.0 m): the request (not the drift) also holds for a slower car that
  // would trigger rule (a) after the request streak + the held drift + 2 s of ramp at today's closing speed
  {
    auto & ks = nero_kr::state(this);
    ks.lead_soon = false;
    ks.lead_soon_d = -1.0;
    if (kp.src == 1) {
      const double T = kp.steady_s + kp.lean_s + 2.0;
      const auto & lead = filtered_objects_.target_lane_leading;
      for (const auto * set : {&lead.moving, &lead.stopped, &lead.stopped_at_bound}) {
        for (const auto & o : *set) {
          const double v = speed(o);
          if (v >= v_max - g.lead_dv) continue;
          const double d = o.dist_from_ego - std::max(v_e - v, 0.0) * T;
          const bool reach = v >= 0.5 && d / std::max(v_max - v, 0.1) < g.lead_t;
          if (d < g.lead_m || reach) {
            ks.lead_soon = true;
            ks.lead_soon_d = o.dist_from_ego;
          }
        }
      }
    }
  }
  // keepright-4: the junction / crosswalk ahead (run 1208-094055 t 47 / 94: a drift requested 30-40 m before a junction slowed with
  // the road below v_min and was dropped by the module's own "near regulatory element" check): the request waits while the next
  // regulatory element is closer than the module's prepare length + the held drift + 2 s of ramp
  {
    auto & ks = nero_kr::state(this);
    ks.reg_soon_d = -1.0;
    if (kp.src == 1 && !common_data_ptr_->transient_data.is_ego_near_current_terminal_start) {
      const bool only_tl = getStopTime() >= lane_change_parameters_->th_stop_time;
      const double d_reg = utils::lane_change::get_distance_to_next_regulatory_element(common_data_ptr_, only_tl, only_tl);
      const double need_d = common_data_ptr_->transient_data.max_prepare_length + v_e * (kp.lean_s + 2.0);
      if (d_reg < need_d) ks.reg_soon_d = d_reg;
    }
  }
  [&] {
    // keepright-3 (src 1): (c) no keep-right change below <v_min> (KEEPRIGHT_DESIGN: slow forward is harmful, the closing speed of
    // the unseen car rises: 0 m/s needs 53 m, 4.5 m/s 34 m); (e) <gap s> between two changes
    if (kp.src == 1 && v_e < kp.v_min && !kru_w) {
      block("speed below the keep-right minimum: m/s", v_e, kp.v_min);
      kru_kind = 1;
      return;
    }
    if (kp.src == 1 && nero_kr::since_last_end() < kp.gap_s) {
      block("a lane change ended s ago, minimum s", nero_kr::since_last_end(), kp.gap_s);
      kru_kind = 2;
      return;
    }
    // (a) a slower or standing car ahead in the target lane: stay left and pass it first (a standing one within lead_m, a
    // moving one also when ego at its maximum would reach it within lead_t: merging behind it means following it)
    {
      double d_lead = 0.0, v_lead = 0.0;
      if (slower_ahead(d_lead, v_lead)) {
        block("slower car ahead in the target lane: m / m/s", d_lead, v_lead);
        kru_kind = 3;
        return;
      }
    }
    kru_kind = 1;  // every hold from here on is a waiting kind (set back to 0 when the gate passes)
    // ku5 (read only when NERO_LC_KR_UTURN is on; run 1209-222528 26.2 s, 1209-221526 36.3-38.5 s): a tracked car behind in the
    // target lane hides the lane behind it ("shadow of ..."), so while it passes the verdict is the rear view's, not the seen-car
    // rule's. Kind 4 = a seen car behind in the target lane (not the robot's own follower) is closing inside its S_crit: it is
    // passing, the hold goes with it (a follower's shadow, an untracked return, the lidar's reach stay kind 1).
    const auto passing_seen = [&]() {
      if (!kru_on) return false;
      const double rear_o = common_data_ptr_->bpp_param_ptr->vehicle_info.rear_overhang_m;
      const auto & cur = common_data_ptr_->lanes_ptr->current;
      for (const auto & o : filtered_objects_.target_lane_trailing) {
        const double v = speed(o);
        if (v < v_e + 0.3) continue;  // not closing
        if (-o.dist_from_ego - rear_o - 0.5 * o.shape.dimensions.x >= nero_scrit(v_e, v)) continue;
        if (std::any_of(cur.begin(), cur.end(), [&](const auto & ll) { return lanelet::utils::isInLanelet(o.initial_pose, ll); })) {
          continue;  // the robot's own follower
        }
        return true;
      }
      return false;
    };
    if (kru_w && v_e < kp.v_min && !nero_kr::kru_param().slow) {
      block("speed below the keep-right minimum: m/s", v_e, kp.v_min);
      return;
    }
    // (b) never merge blind: the rear view of the target lane must cover S_crit for an unseen car at the limit + 30 km/h.
    // Source 0 / 2: 40 m (the 10-19/20 rule; a car following ego was taken not to shorten it). Source 1: the meter's view (the
    // robot reliably tracks cars behind in the next lane only within ~17-25 m: keepright 29 Nov, seerange 12-01).
    const double view = kp.src == 1 ? mr.view : 40.0;
    if (view < need) {
      meter_rule = kp.src == 1;
      block(
        kp.src == 1 ? "rear view (meter) m < S_crit m for an unseen car" : "rear view m < S_crit m for an unseen car", view,
        need);
      if (passing_seen()) kru_kind = 4;
      return;
    }
    // KRUTURN-1209 <slow>: below the minimum speed only with the request margin to spare (slow = more view needed: S_crit grows by
    // itself, 43.7 m at 2 m/s; the margin on top replaces the floor)
    if (kru_w && v_e < kp.v_min && view < need + kp.req_margin) {
      meter_rule = true;
      block("below the keep-right minimum speed the rear view (meter) m < S_crit + the request margin m", view, need + kp.req_margin);
      if (passing_seen()) kru_kind = 4;
      return;
    }
    // every seen car behind in the target lane needs S_crit
    const double rear = common_data_ptr_->bpp_param_ptr->vehicle_info.rear_overhang_m;
    for (const auto & o : filtered_objects_.target_lane_trailing) {
      const double gap = -o.dist_from_ego - rear - 0.5 * o.shape.dimensions.x;
      if (gap < nero_scrit(v_e, speed(o))) {
        block("car behind in the target lane: gap m < S_crit m", gap, nero_scrit(v_e, speed(o)));
        if (passing_seen()) kru_kind = 4;  // ku4 / ku5: a seen car that is passing (read only when NERO_LC_KR_UTURN is on)
        return;
      }
    }
    kru_kind = 0;
  }();
  // ku4 (kruturn/DESIGN.md section 9): the junction test of the lean + crossing, this cycle (off: fit.ok stays true, nothing reads it)
  // ku5: of a NEW lean (as_new). State::fit_ok is read where a lean or a request starts; the idle instance the manager keeps can
  // hold a lean "taken" that the robot never drove, and the shorter rest of a taken lean let a request start 4.3 m too late.
  nero_kr::Fit fit;
  if (kp.src == 1 && nero_kr_fit_on()) fit = nero_kr_fit(nero_kr::kru_param().fit_s, true);
  nero_kr::state(this).fit_ok = fit.ok;
  if (kru_on) {
    // the steady counters of the lamp-first request (rule (a) and its look-ahead clear) and of the lean (the full gate passing, no
    // junction before the lean and the crossing, the request margin after a given-back lean), counted from the approach on
    auto & ki = nero_kr::kru_inst(this);
    const auto & ks = nero_kr::state(this);
    const bool fresh = ki.last >= 0.0 && now_o >= ki.last && now_o - ki.last <= 0.3;
    double d_lead = 0.0, v_lead = 0.0;
    const bool a_clear = !ks.lead_soon && !slower_ahead(d_lead, v_lead);
    // ku4: the steady count is the gate's alone (ku3 counted the junction too: `reg_soon_d < 0`, which also reads "clear" inside a
    // junction, where the distance is negative: run 1209-220859 51.18-53.67 s, the lean taken / given back every cycle there); the
    // junction (reg_soon and the junction test) is judged the cycle the lean is taken, so the lean can start at the junction's end
    const bool lean_good = why.empty() && !ks.lead_soon;
    ki.a_since = !a_clear ? -1.0 : (fresh && ki.a_since >= 0.0 ? ki.a_since : now_o);
    ki.pass_since = !lean_good ? -1.0 : (fresh && ki.pass_since >= 0.0 ? ki.pass_since : now_o);
    ki.kind = why.empty() ? 0 : kru_kind;
    ki.lead_soon = ks.lead_soon;
    ki.last = now_o;
    auto & kg = nero_kr::kru();
    if (kru_w) {
      static double last_log = -1.0;
      if (now_o - last_log >= 1.0 || now_o < last_log) {
        last_log = now_o;
        char wbuf[160];
        if (kg.spent) {
          std::snprintf(wbuf, sizeof(wbuf), "the wait is spent: the normal rules");
        } else if (kg.wait_since >= 0.0 && !kg.end_why.empty()) {
          std::snprintf(
            wbuf, sizeof(wbuf), "the wait is ending after %.1f s: the lean goes back by its ramp, lamp on, then cancelled",
            now_o - kg.wait_since);
        } else if (kg.wait_since >= 0.0) {
          std::snprintf(wbuf, sizeof(wbuf), "lamp first, waited %.1f s of %.0f s", now_o - kg.wait_since, nero_kr::kru_param().wait_s);
        } else if (kg.late) {
          std::snprintf(wbuf, sizeof(wbuf), "no request (the next one comes with the lean: the gate passing %.1f s)",
            std::max(kp.steady_s, kp.lean_s));
        } else {
          std::snprintf(wbuf, sizeof(wbuf), "no lamp-first request");
        }
        char jbuf[200];
        // the junction test as it acts now: of the lean this instance holds (its rest), else of a new one
        const bool held_now = ks.taken && std::chrono::steady_clock::now() - ks.last < std::chrono::milliseconds(300);
        const double fit_s_log = held_now ? std::min(0.5, nero_kr::kru_param().fit_s) : nero_kr::kru_param().fit_s;
        const auto fl = held_now ? nero_kr_fit(fit_s_log, false) : fit;
        if (fl.reg) {
          std::snprintf(
            jbuf, sizeof(jbuf), "%s (%.1f m ahead; %s %.1f + crossing %.1f + %.1f s = %.1f m)",
            held_now ? (fl.ok ? "clear for the held lean" : "before the held lean's crossing")
                     : ((ks.reg_soon_d >= 0.0 || !fl.ok) ? "before the lean and the crossing" : "clear"),
            fl.to_reg, held_now ? "the lean's rest" : "lean", fl.lean, fl.cross, fit_s_log, fl.need);
        } else {
          std::snprintf(jbuf, sizeof(jbuf), "%s", ks.reg_soon_d >= 0.0 ? "before the lean and the crossing" : "clear");
        }
        RCLCPP_INFO(
          logger_,
          "[NERO_LC_KR_UTURN] %.1f s of %.0f s after U-turn %ld: %s | gate: %s (%s) | view %.1f m, need %.1f m%s, v_e %.1f | no slower "
          "car ahead %.1f s, gate steady %.1f s%s, junction %s",
          now_o - kg.t_exit, nero_kr::kru_param().win_s, kg.uturn_id, wbuf, why.empty() ? "passes" : why.c_str(),
          ki.kind == 0 ? "the lean / the crossing may go on"
                       : ki.kind == 1 ? "waiting kind: lamp on, lane kept"
                                      : ki.kind == 4 ? "a seen car behind is passing: lamp on, lane kept, the wait does not run out on it"
                                                     : "no lamp",
          mr.view, need, (v_e < kp.v_min && nero_kr::kru_param().slow) ? " + the request margin (below the minimum speed)" : "", v_e,
          ki.a_since >= 0.0 ? now_o - ki.a_since : 0.0, ki.pass_since >= 0.0 ? now_o - ki.pass_since : 0.0,
          kg.gave_back ? " (a lean was given back: the next one after the lean time of passing, or with the request margin)" : "",
          jbuf);
      }
    } else if (kg.t_exit >= 0.0 && now_o - kg.t_exit > nero_kr::kru_param().win_s && !kg.close_logged) {
      kg.close_logged = true;
      RCLCPP_INFO(
        logger_, "[NERO_LC_KR_UTURN] the window of U-turn %ld is over (%.0f s): the keep-right change follows the normal rules",
        kg.uturn_id, nero_kr::kru_param().win_s);
    }
  }
  if (metered) {
    static double last_log = 0.0;
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (t - last_log >= 1.0) {
      last_log = t;
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_REAR_METER] src %d view %.1f m (first unseen %.1f m: %s; %d/%d cells, %d branch%s, grid age %.2f s) need %.1f m "
        "at v_e %.1f (unseen car %.0f km/h) -> %s%s%s [lanes back: %s]",
        kp.src, mr.view, mr.first_unseen, mr.why.c_str(), mr.cells_seen, mr.cells, mr.branches, mr.branches == 1 ? "" : "es",
        mr.grid_age, need_log, v_e, v_phantom * 3.6, why.empty() ? "passes" : "held: ", why.c_str(),
        kp.src == 2 ? (mr.view < need_log ? " | meter alone would HOLD" : " | meter alone would pass") : "",
        nero_kr::state(this).chains.c_str());
    }
    const auto & ks = nero_kr::state(this);
    nero_kr::publish_markers(
      mr, common_data_ptr_->get_ego_pose(), rclcpp::Time(odom_stamp, RCL_ROS_TIME), need_log, why,
      ks.kr ? &ks : nullptr);
  }
  {
    auto & ks = nero_kr::state(this);
    ks.view = kp.src == 1 ? mr.view : 40.0;
    ks.need = need_log;
  }
  {
    // KRVIEW-1210 (kv2): the rear view (meter) block episode of this instance: blocked time summed, ended by <steady s> of passes
    auto & vb = nero_kr_view_blocks()[this];
    if (vb.since >= 0.0 && (vb.seen < 0.0 || now_o < vb.seen || now_o - vb.seen > 1.0)) {
      vb = NeroKrViewBlock{};  // not recorded for > 1 s (or the clock went back): a stale episode
    }
    const double dt = (vb.seen >= 0.0 && now_o > vb.seen) ? std::min(now_o - vb.seen, 0.2) : 0.1;
    if (meter_rule && !why.empty()) {
      if (vb.since < 0.0) {
        vb = NeroKrViewBlock{};
        vb.since = now_o;
      } else {
        vb.blocked += dt;
      }
      vb.last = now_o;
      vb.pass_since = -1.0;
    } else if (vb.since >= 0.0) {
      if (why.empty() && vb.pass_since < 0.0) {
        vb.pass_since = now_o;
      }
      if (!why.empty() || now_o - vb.pass_since >= nero_kr::param().steady_s) {
        if (vb.logged == 1) {
          const std::string end_why = why.empty() ? std::string("the gate passed its steady time, the lean stayed out")
                                                  : "another rule holds the gate (" + why + "), no view hold for it";
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_KEEP_RIGHT_GATE] view hold: the rear view (meter) block episode ended after %.1f s (%.1f s blocked): %s",
            vb.last - vb.since + 0.1, vb.blocked + 0.1, end_why.c_str());
        }
        vb = NeroKrViewBlock{};
      }
    }
    vb.seen = now_o;
  }
  auto & c = cache[this];
  c.sec = odom_stamp.sec;
  c.nsec = odom_stamp.nanosec;
  c.why = why;
  return why;
}

std::string NormalLaneChange::nero_kr_gate_why_lean(const bool lean_out) const
{
  const auto why = nero_kr_gate_why();
  const double hold_s = nero_kr::param().view_hold_s;
  if (why.empty() || hold_s <= 0.0 || !lean_out) {
    return why;
  }
  auto & m = nero_kr_view_blocks();
  const auto it = m.find(this);
  if (it == m.end() || it->second.since < 0.0) {
    return why;  // not the rear view (meter) rule alone: at once, as before
  }
  auto & vb = it->second;
  const double age = vb.blocked;  // kv2: the blocked time summed over the episode (a flickering meter adds up)
  if (age + 1e-3 >= hold_s) {  // kv3: 1 ms tolerance, the summed odometry steps (~0.0999 s) otherwise give back one cycle late
    if (vb.logged == 1) {
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_KEEP_RIGHT_GATE] view hold over: the rear view (meter) blocked %.1f s >= %.1f s in this episode (%.1f s long), the "
        "lean is given back",
        age, hold_s, vb.last - vb.since);
    }
    vb.logged = 2;
    return why;
  }
  if (vb.logged == 0) {
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_KEEP_RIGHT_GATE] view hold: the lean stays out through a rear view (meter) block (%s) for up to %.1f s; the "
      "crossing waits for the gate",
      why.c_str(), hold_s);
    vb.logged = 1;
  }
  return "";
}

bool NormalLaneChange::nero_kr_hold_approval() const
{
  if (!nero_kr_instance()) {
    return false;
  }
  const auto why = nero_kr_gate_why();
  auto & ks = nero_kr::state(this);
  const auto now = std::chrono::steady_clock::now();
  const bool lean_active = now - ks.last < std::chrono::milliseconds(300);  // the held lean ran this cycle
  std::string hold;
  char b[200];
  // KRVIEW-1210 (kv2): after a rear view (meter) block episode the crossing waits until the gate has passed <steady s> in a row again
  // (a fresh look behind: what the block hid is tracked again), the same steady time a new lean needs; only with the 13th field set
  const NeroKrViewBlock * vbs = nullptr;
  if (nero_kr::param().view_hold_s > 0.0) {
    const auto vit = nero_kr_view_blocks().find(this);
    if (vit != nero_kr_view_blocks().end() && vit->second.since >= 0.0 && vit->second.pass_since >= 0.0) {
      vbs = &vit->second;
    }
  }
  if (!why.empty()) {
    hold = "gate: " + why;
  } else if (vbs) {
    std::snprintf(
      b, sizeof(b), "view hold: the rear view (meter) has passed %.1f s of %.1f s since the block", vbs->seen - vbs->pass_since,
      nero_kr::param().steady_s);
    hold = b;
  } else if (ks.returning) {
    hold = "the drift is being given back";
  } else if (lean_active && !ks.taken) {
    hold = "the drift is not taken";
  } else if (lean_active && now - ks.taken_since < std::chrono::duration<double>(nero_kr::param().lean_s)) {
    std::snprintf(
      b, sizeof(b), "the drift is held %.1f s of %.1f s", std::chrono::duration<double>(now - ks.taken_since).count(),
      nero_kr::param().lean_s);
    hold = b;
  } else if (lean_active && ks.ego_lat < ks.signal - 0.15) {
    std::snprintf(b, sizeof(b), "the robot is %.2f m toward the line of %.2f m", ks.ego_lat, ks.signal);
    hold = b;
  }
  // KRUTURN-1209 (R4): a lamp-first request was not held back by the junction ahead or by the gate's steady time, so the crossing is:
  // not while a regulatory element is within the prepare length (stock's request test), and only from a taken lean (without the held
  // lean's block: only after the gate passed <steady s>)
  if (hold.empty() && nero_kru_waiting()) {
    const auto & ki = nero_kr::kru_inst(this);
    const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
    const double now_o = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
    if (!nero_kr::kru().end_why.empty()) {
      hold = "KR_UTURN: the wait is ending (" + nero_kr::kru().end_why + ")";  // ku4
    } else if (is_near_regulatory_element()) {
      hold = "KR_UTURN: a junction / crosswalk / traffic light within the prepare length";
    } else if (lean_active && !ks.taken) {
      hold = "KR_UTURN: the lean is not taken";
    } else if (!lean_active && !(ki.last == now_o && ki.pass_since >= 0.0 && now_o - ki.pass_since >= nero_kr::param().steady_s)) {
      hold = "KR_UTURN: the gate has not passed its steady time";
    }
  }
  static auto last_hold_log = std::chrono::steady_clock::time_point{};
  if (!hold.empty() && now - last_hold_log > std::chrono::seconds(1)) {
    last_hold_log = now;
    RCLCPP_INFO(logger_, "[NERO_LC_KEEP_RIGHT_GATE] the crossing waits: %s", hold.c_str());
  }
  return !hold.empty();
}

bool NormalLaneChange::nero_kr_cancel_ready() const
{
  if (!nero_kr_instance()) {
    return false;
  }
  auto & ks = nero_kr::state(this);
  const auto now = std::chrono::steady_clock::now();
  const bool lean_active = now - ks.last < std::chrono::milliseconds(300);
  // KRVIEW-1210 (13th field): a waiting change whose lean is out does not end for a rear view (meter) block younger than <view hold s>
  const auto why = nero_kr_gate_why_lean(lean_active && ks.taken);
  // KRUTURN-1209 (R2): a lamp-first request stands while the verdict is a waiting kind (rear view, speed, a seen car behind): lamp on,
  // lane centre, judged again next cycle.
  // ku4 (kruturn/DESIGN.md section 9): THE one place a standing wait ends, as one ordered sequence: (1) the reason is latched
  // (kru().end_why): rule (a) / the time between two changes; <wait s> over with the gate holding on an unseen-view kind; past
  // <wait s> or the window with no lean + crossing that still fits before the next junction; (2) the lean goes back to the lane
  // centre by its own ramp (the held lean's block reads end_why), the lamp stays on, the crossing is held; (3) with the robot
  // within 0.1 m of the centre the lamp goes off and the change is cancelled (NeroKeepRightView). Never a held lean dropped at
  // once: the stock "near regulatory element" cancel waits for this (nero_kr_reg_cancel_waits), a re-created instance goes on
  // with the wait (nero_kru_lamp_first). Past <wait s> the wait goes on only while the crossing is still coming: the gate passes,
  // or holds only for a SEEN car behind (kind 4: it is passing; run 1209-222528 39.89 s ended the wait 2.7 s before the car had
  // passed), and lean + crossing fit before the junction; the window's end bounds it (a held lean with the gate passing may
  // finish its crossing).
  if (nero_kr::kru_param().on) {
    auto & kg = nero_kr::kru();
    const auto & ki = nero_kr::kru_inst(this);
    const auto & kup = nero_kr::kru_param();
    const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
    const double now_o = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
    if (nero_kru_waiting() && !ks.returning) {
      kg.wait_seen = now_o;
      if (lean_active && (ks.taken || ks.ego_lat >= 0.1)) kg.out_seen = now_o;
      const double waited = now_o - kg.wait_since;
      if (kg.end_why.empty()) {
        const int kind = ki.last == now_o ? ki.kind : (why.empty() ? 0 : 1);
        const bool win_over = !nero_kr::kru_open(now_o);
        std::string end;
        bool end_spent = false;
        if (kind == 2 || kind == 3) {
          end = why;  // rule (a) / the time between two changes: no lamp (as before; a later request comes with the lean)
        } else if (waited > kup.wait_s || win_over) {
          const bool taken = lean_active && ks.taken;
          const double fit_s = taken ? std::min(0.5, kup.fit_s) : kup.fit_s;
          const auto fit = nero_kr_fit(fit_s, !taken);
          char eb[256];
          if (!why.empty() && kind != 4) {
            std::snprintf(
              eb, sizeof(eb), "%s and the gate still holds: %s", win_over ? "the window is over" : "its time is over", why.c_str());
            end = eb;
            end_spent = true;
          } else if (win_over && (!(taken && why.empty() && fit.ok) || now_o - kg.t_exit > kup.win_s + kup.wait_s)) {
            // ku5: and a held lean whose crossing is not approved (gate passing, no safe path) ends <wait s> after the window
            std::snprintf(eb, sizeof(eb), "the window is over (%.0f s)", kup.win_s);
            end = eb;
            end_spent = true;
          } else if (!fit.ok) {
            std::snprintf(
              eb, sizeof(eb),
              "%s and no lean + crossing fits before the junction %.1f m ahead (lean %.1f + crossing %.1f + %.1f s = %.1f m)",
              win_over ? "the window is over" : "its time is over", fit.to_reg, fit.lean, fit.cross, fit_s, fit.need);
            end = eb;
          } else if (now_o - kg.over_log >= 1.0 || now_o < kg.over_log) {
            kg.over_log = now_o;
            char jb[96];
            if (fit.reg) {
              std::snprintf(jb, sizeof(jb), "the next junction (%.1f m ahead, needs %.1f m)", fit.to_reg, fit.need);
            } else {
              std::snprintf(jb, sizeof(jb), "any junction (none ahead)");
            }
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_KR_UTURN] the wait goes on past %.0f s (waited %.1f s): %s, and a lean + crossing still fits before %s; the "
              "window bounds it",
              kup.wait_s, waited, why.empty() ? "the gate passes" : ("only a seen car holds it: " + why).c_str(), jb);
          }
        } else if (kg.late) {
          // ku5: a request that came with the lean (after a wait of this exit ended without a change) has no lamp-first part:
          // it ends, in the same order, the first cycle no lean + crossing fits before the next junction (its lean was given back
          // for the junction, or by the gate with no room left for a new one): no lamp on into a junction with nothing behind it
          const bool taken = lean_active && ks.taken;
          const double fit_s = taken ? std::min(0.5, kup.fit_s) : kup.fit_s;
          const auto fit = nero_kr_fit(fit_s, !taken);
          if (!fit.ok) {
            char eb[256];
            std::snprintf(
              eb, sizeof(eb),
              "requested with the lean, and no lean + crossing fits before the junction %.1f m ahead any more (lean %.1f + crossing "
              "%.1f + %.1f s = %.1f m)",
              fit.to_reg, fit.lean, fit.cross, fit_s, fit.need);
            end = eb;
          }
        }
        if (!end.empty()) {
          kg.end_why = end;
          kg.end_spent = end_spent;
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_KR_UTURN] the lamp-first wait ends after %.1f s (%s): %s",
            waited, end.c_str(),
            (lean_active && ks.ego_lat >= 0.1) ? "the lean goes back to the lane centre by its ramp with the lamp on, then lamp off"
                                               : "the robot is at its lane centre");
        } else {
          static double last_log = -1.0;
          if (!why.empty() && (now_o - last_log >= 1.0 || now_o < last_log)) {
            last_log = now_o;
            RCLCPP_INFO(
              logger_, "[NERO_LC_KR_UTURN] lamp on, the robot keeps its lane and checks again: %s (waited %.1f s of %.0f s)", why.c_str(),
              waited, kup.wait_s);
          }
          return false;
        }
      }
      if (lean_active && ks.ego_lat >= 0.1) {
        return false;  // the lean is going back to the centre by its ramp, the lamp on
      }
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_KR_UTURN] the lamp-first wait is over after %.1f s (%s): lamp off, change cancelled (NeroKeepRightView), robot "
        "%.2f m off the centre; %s",
        waited, kg.end_why.c_str(), lean_active ? ks.ego_lat : 0.0,
        kg.end_spent ? "the normal rules until the next U-turn"
                     : "a later request of this window comes with the lean (the gate passed its lean time, the junction test)");
      if (kg.end_spent) kg.spent = true;
      kg.late = true;
      kg.wait_since = -1.0;
      kg.gave_back = false;
      kg.end_why.clear();
      kg.end_spent = false;
      nero_kr::note_end();
      ks = nero_kr::State{};
      return true;
    }
  }
  // ku4 (junction test, the normal rules): a drift given back because no crossing fits before the junction any more is a
  // returning drift (the lamp off, cancelled once it is back at the centre); ks.fit_why is never set when the test is off
  const std::string & back_why = !why.empty() ? why : ks.fit_why;
  if (!back_why.empty() && !ks.returning) {
    ks.returning = true;
    RCLCPP_INFO(
      logger_, "[NERO_LC_KEEP_RIGHT_GATE] waiting keep-right change: %s -> the drift is given back, the lamp off, then cancelled",
      back_why.c_str());
  }
  if (!ks.returning) {
    return false;
  }
  if (lean_active && ks.ego_lat >= 0.1) {
    return false;  // still coming back to the centre (the held lean's own smooth ramp)
  }
  RCLCPP_INFO(
    logger_, "[NERO_LC_KEEP_RIGHT_GATE] waiting keep-right change cancelled (NeroKeepRightView), robot %.2f m off the centre",
    lean_active ? ks.ego_lat : 0.0);
  nero_kr::note_end();
  ks = nero_kr::State{};
  // KRUTURN-1209: this wait is over. ku5: a wait that ended here (no cycle of its waiting change for 0.5 s, then the gate's
  // give-back) ended without a change too: a later request of this window comes with the lean (ku4 left it a new lamp-first one)
  if (nero_kr::kru().wait_since >= 0.0) nero_kr::kru().late = true;
  nero_kr::kru().wait_since = -1.0;
  nero_kr::kru().gave_back = false;
  nero_kr::kru().end_why.clear();
  return true;
}

// KRUTURN-1209 (NERO_LC_KR_UTURN, utils/nero_kr.hpp, kruturn/DESIGN.md)
namespace
{
// a U-turn lanelet: a turn lanelet whose centre line turns by >= 120 deg (junction turns are ~90)
bool nero_kru_is_uturn(const lanelet::ConstLanelet & ll)
{
  static std::unordered_map<lanelet::Id, bool> memo;
  if (const auto it = memo.find(ll.id()); it != memo.end()) return it->second;
  bool u = false;
  const std::string td = ll.attributeOr("turn_direction", "else");
  const auto cl = ll.centerline2d();
  if ((td == "left" || td == "right") && cl.size() >= 2) {
    const size_t n = cl.size();
    const double y0 = std::atan2(cl[1].y() - cl[0].y(), cl[1].x() - cl[0].x());
    const double y1 = std::atan2(cl[n - 1].y() - cl[n - 2].y(), cl[n - 1].x() - cl[n - 2].x());
    u = std::abs(autoware_utils::normalize_radian(y1 - y0)) >= autoware_utils::deg2rad(120.0);
  }
  memo[ll.id()] = u;
  return u;
}
}  // namespace

void NormalLaneChange::nero_kru_tick() const
{
  if (
    !nero_kr::kru_param().on || type_ != LaneChangeModuleType::NORMAL || direction_ != Direction::RIGHT || !common_data_ptr_ ||
    !common_data_ptr_->is_data_available()) {
    return;
  }
  auto & kg = nero_kr::kru();
  const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
  const double now = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
  if (now == kg.t_tick) return;
  if (now < kg.t_tick - 1.0) kg = nero_kr::Kru{};  // the clock went back (a new run)
  kg.t_tick = now;
  lanelet::ConstLanelet ll;
  if (!common_data_ptr_->route_handler_ptr->getClosestLaneletWithinRoute(getEgoPose(), &ll)) return;
  if (nero_kru_is_uturn(ll)) {
    // the closest lanelet may read the same U-turn lanelet again at its end (a robot standing in a queue at the exit): the open
    // window is kept, the same U-turn re-arms only after its window (ku2: was 10 s, a second window + wait for one U-turn)
    if (kg.uturn_id == ll.id() && kg.t_exit >= 0.0 && now - kg.t_exit < std::max(10.0, nero_kr::kru_param().win_s)) return;
    if (kg.t_exit >= 0.0 || kg.uturn_id != ll.id()) {
      // a new U-turn re-arms the window
      kg = nero_kr::Kru{};
      kg.t_tick = now;
      kg.uturn_id = ll.id();
      RCLCPP_INFO(logger_, "[NERO_LC_KR_UTURN] in U-turn lanelet %ld: the window opens when the robot leaves it along its lane", ll.id());
    }
    kg.t_in = now;
    return;
  }
  if (kg.t_in < 0.0 || kg.t_exit >= 0.0) return;
  if (now - kg.t_in > 3.0) {
    RCLCPP_INFO(logger_, "[NERO_LC_KR_UTURN] U-turn %ld left, the heading not along the lane within 3 s: no window", kg.uturn_id);
    kg.t_in = -1.0;
    return;
  }
  // "as the heading straightens": out of the U-turn lanelet with the heading within 20 deg of the lane it is on
  const auto & ep = getEgoPose();
  const auto & q = ep.orientation;
  const double eyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  const auto cp = lanelet::utils::getClosestCenterPose(ll, ep.position);
  const auto & cq = cp.orientation;
  const double lyaw = std::atan2(2.0 * (cq.w * cq.z + cq.x * cq.y), 1.0 - 2.0 * (cq.y * cq.y + cq.z * cq.z));
  const double dev = std::abs(autoware_utils::normalize_radian(eyaw - lyaw));
  if (dev > autoware_utils::deg2rad(20.0)) return;
  kg.t_exit = now;
  RCLCPP_INFO(
    logger_,
    "[NERO_LC_KR_UTURN] U-turn %ld done, on lanelet %ld, heading %.0f deg off the lane: window open for %.0f s (lamp first; the lean "
    "after the gate passed %.1f s; the crossing on the gate every cycle)",
    kg.uturn_id, ll.id(), autoware_utils::rad2deg(dev), nero_kr::kru_param().win_s, nero_kr::param().steady_s);
}

bool NormalLaneChange::nero_kru_lamp_first() const
{
  const auto & p = nero_kr::kru_param();
  if (!p.on || !nero_kr_instance()) {
    return false;
  }
  const auto why = nero_kr_gate_why();  // this cycle's verdict and counters (also ticks the window)
  auto & kg = nero_kr::kru();
  const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
  const double now = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
  if (kg.spent) {
    return false;
  }
  // ku4: a wait kept by a waiting change within the last 0.5 s STANDS, whatever the clock says: its end (<wait s>, the window, rule
  // (a), the junction) is taken in order by nero_kr_cancel_ready, never here (ku3 ended it here for the re-created instance: run
  // 1209-221526 47.38 s, the held lean dropped at once). A wait nothing keeps any more is over with the clock.
  const bool seen = kg.wait_seen >= 0.0 && now >= kg.wait_seen && now - kg.wait_seen <= 0.5;
  const bool standing = kg.wait_since >= 0.0 && seen;
  const bool open = nero_kr::kru_open(now);
  if (!standing && kg.wait_since >= 0.0 && (!open || now - kg.wait_since > p.wait_s)) {
    kg.spent = true;
    kg.wait_since = -1.0;
    kg.end_why.clear();
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_KR_UTURN] the lamp-first wait is over (%s) with no waiting change left: the normal rules until the next U-turn (gate "
      "now: %s)",
      open ? "its time" : "the window", why.empty() ? "passes" : why.c_str());
    return false;
  }
  if (!open && !standing) {
    return false;
  }
  const auto & ki = nero_kr::kru_inst(this);
  // ku4: the standing wait's robot is out of its lane centre (the lean held, or coming back), or the wait is ending: the re-created
  // instance goes on with it whatever its own verdict is, and nero_kr_cancel_ready ends it by the ramp
  const bool out = standing &&
                   (!kg.end_why.empty() || (kg.out_seen >= 0.0 && now >= kg.out_seen && now - kg.out_seen <= 0.5));
  if (!out && (ki.last != now || ki.kind == 2 || ki.kind == 3 || ki.lead_soon)) {
    return false;  // the time between two changes, a slower car ahead in the target lane (now or by the crossing): no lamp
  }
  // ku2: the steady time (rule (a) clear <steady s>) is counted per instance. The manager re-creates a waiting change when another
  // module is approved (stock clearCandidateModules): the new instance goes on with a wait that stood within the last 0.5 s at once
  // (ku1: its lamp went off for <steady s> and the held lean outlived NERO_LC_LEAN_CARRY's 1 s). Rule (a) / its look-ahead are this
  // cycle's (above); at most 5 times per wait, then the steady time again.
  const bool a_steady = ki.a_since >= 0.0 && now - ki.a_since >= nero_kr::param().steady_s;
  if (!out && !a_steady && !(standing && kg.cont < 5)) {
    return false;
  }
  if (kg.wait_since < 0.0) {
    // ku4: ONE lamp-first request per U-turn exit (and per finished change). After a wait of this window ended without a change
    // (rule (a), the junction) the next request comes with the lean: the full gate passing max(<steady s>, <lean s>) and the
    // junction test (run 1209-222837: four lamp-first requests in 24 s, each ended by rule (a) or a false "finished")
    const double late_need = std::max(nero_kr::param().steady_s, nero_kr::param().lean_s);
    const auto & ks = nero_kr::state(this);
    if (kg.late && !(ki.pass_since >= 0.0 && now - ki.pass_since >= late_need && ks.fit_ok && ks.reg_soon_d < 0.0)) {
      return false;
    }
    kg.wait_since = now;
    kg.gave_back = false;
    kg.cont = 0;
    kg.end_why.clear();
    kg.end_spent = false;
    kg.out_seen = -1.0;
    if (kg.late) {
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_KR_UTURN] keep-right change requested with the lean %.1f s after U-turn %ld at %.1f m/s (the gate passed %.1f s, "
        "a lean + crossing fits before the next junction); up to %.0f s",
        now - kg.t_exit, kg.uturn_id, std::max(0.0, getEgoVelocity()), now - ki.pass_since, p.wait_s);
    } else {
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_KR_UTURN] lamp first: keep-right change requested %.1f s after U-turn %ld at %.1f m/s (gate now: %s); the robot keeps "
        "its lane with the lamp on, up to %.0f s",
        now - kg.t_exit, kg.uturn_id, std::max(0.0, getEgoVelocity()), why.empty() ? "passes" : why.c_str(), p.wait_s);
    }
  } else if (!a_steady || !seen) {
    if (!a_steady) ++kg.cont;
    if (!seen) {
      kg.end_why.clear();  // ku5: taken up again after its lamp was off: an end latched before that is not this one's
      kg.end_spent = false;
    }
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_KR_UTURN] the lamp-first wait goes on with a new lane change instance (%s%s; waited %.1f s of %.0f s; gate now: %s)",
      !a_steady ? "re-created, at once" : "its lamp was off",
      out ? (kg.end_why.empty() ? ", the robot is out of its lane centre" : ", the wait is ending") : "", now - kg.wait_since, p.wait_s,
      why.empty() ? "passes" : why.c_str());
  }
  kg.wait_seen = now;
  return true;
}

bool NormalLaneChange::nero_kru_waiting() const
{
  const auto & p = nero_kr::kru_param();
  if (!p.on || !nero_kr_instance()) {
    return false;
  }
  // ku4: a wait stands while a request / a waiting change kept it within the last 0.5 s (nero_kru_lamp_first,
  // nero_kr_cancel_ready), until nero_kr_cancel_ready has ended it in order; <wait s> and the window are judged there (ku3: here,
  // so past them the stock near-junction cancel and the request's refusals dropped a held lean at once)
  const auto & kg = nero_kr::kru();
  const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
  const double now = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
  return !kg.spent && kg.wait_since >= 0.0 && kg.wait_seen >= 0.0 && now >= kg.wait_seen && now - kg.wait_seen <= 0.5;
}

bool NormalLaneChange::nero_kru_pending() const
{
  if (!nero_kr::kru_param().on || !nero_kr_instance()) {
    return false;
  }
  const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
  const double now = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
  return nero_kr::kru_open(now) && !nero_kr::kru().spent;
}

// KRUTURN ku4 (kruturn/DESIGN.md section 9): the junction test of the lean + crossing (utils/nero_kr.hpp struct Fit)
bool NormalLaneChange::nero_kr_fit_on() const
{
  if (!nero_kr_instance()) {
    return false;
  }
  if (nero_kr::param().fit > 0) {
    return true;  // NERO_LC_KEEP_RIGHT_GATE 12th field: everywhere
  }
  if (!nero_kr::kru_param().on) {
    return false;
  }
  const auto & stamp = common_data_ptr_->self_odometry_ptr->header.stamp;
  const double now = static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
  return nero_kr::kru_open(now) || nero_kru_waiting();  // NERO_LC_KR_UTURN: in its window, and while its wait stands
}

nero_kr::Fit NormalLaneChange::nero_kr_fit(const double margin_s, const bool as_new) const
{
  nero_kr::Fit f;
  if (!common_data_ptr_ || !common_data_ptr_->is_data_available() || !common_data_ptr_->is_lanes_available()) {
    return f;
  }
  const auto & td = common_data_ptr_->transient_data;
  if (td.is_ego_near_current_terminal_start) {
    return f;  // stock has no regulatory element test there (is_near_regulatory_element, the candidates' length limit)
  }
  const bool only_tl = getStopTime() >= lane_change_parameters_->th_stop_time;
  const double to_reg = utils::lane_change::get_distance_to_next_regulatory_element(common_data_ptr_, only_tl, only_tl);
  if (to_reg > 1.0e5) {
    return f;  // none ahead
  }
  f.reg = true;
  f.to_reg = to_reg;
  const auto & ks = nero_kr::state(this);
  const auto & kp = nero_kr::param();
  const auto now = std::chrono::steady_clock::now();
  const bool fresh = now - ks.last < std::chrono::milliseconds(300);  // the held lean's block wrote this instance's lean state
  const double v = std::max(0.0, getEgoVelocity());
  // the held lean's ramp angle (update_transient_data's NERO_LC_WAIT_STEADY_DEG, the same parse)
  static const double tan_deg = [] {
    const char * e = std::getenv("NERO_LC_WAIT_STEADY_DEG");
    const double d = (e != nullptr && *e != '\0') ? std::atof(e) : 3.0;
    return std::tan(std::clamp(d, 0.5, 10.0) * M_PI / 180.0);
  }();
  // the lean: what is left of it before the approval (nero_kr_hold_approval: held <lean s>, the robot within 0.15 m of the level).
  // A new lean (as_new, or none taken): its ramp from where the robot is (path length max(8 m, 1.5 e / tan); 28.3 m for 0.99 m:
  // kru_quiet 1209-220859 was within 0.16 m of the level 26.7 m after "lean taken to 0.99 m"), at least v x <lean s>.
  // A taken one: the measured rest, less 0.6 s of way for the robot's response (ku5; kru_quiet: the robot was 6.4 m into the
  // ramp before it moved, the measured rest + the way driven read 30.4 m against the 28.3 m its start was tested with: a lean
  // started with less than 2.1 m to spare would be given back 6 m later; a lean that fitted when it started is not given back
  // while it goes to plan). No lean state of this instance yet (its first cycle): the hold time alone.
  double e = 0.0;
  f.lean = v * kp.lean_s;
  if (fresh) {
    e = std::max(0.0, ks.signal - ks.ego_lat);
    if (as_new || !ks.taken) {
      f.lean = std::max(v * kp.lean_s, e > 0.15 ? std::max(8.0, 1.5 * e / tan_deg) : 0.0);
    } else {
      const double held = std::chrono::duration<double>(now - ks.taken_since).count();
      f.lean = std::max(v * std::max(0.0, kp.lean_s - held), e > 0.15 ? std::max(0.0, 1.5 * (e - 0.15) / tan_deg - 0.6 * v) : 0.0);
    }
  }
  // the crossing: the shortest change the candidate search can build at this speed, with the search's own functions
  // (get_prepare_metrics' calc_prepare_phase_metrics, get_lane_changing_metrics' calc_shift_phase_metrics, the car's shape), from
  // the lean level (candidates are built from the leaned path). Inside the stock prepare length the approval is held anyway.
  const double v_now = getEgoVelocity();
  const double max_path_velocity = td.current_path_velocity;
  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  const double dist_to_target_start = calculation::calc_ego_dist_to_lanes_start(common_data_ptr_, current_lanes, target_lanes);
  auto preps = calculation::calc_prepare_phase_metrics(
    common_data_ptr_, v_now, max_path_velocity, dist_to_target_start, td.dist_to_terminal_start);
  if (preps.empty()) {
    // no prepare length in range now: the change from here with no prepare phase
    const double v_lc = std::clamp(
      v_now, lane_change_parameters_->trajectory.min_lane_changing_velocity, common_data_ptr_->bpp_param_ptr->max_vel);
    preps.emplace_back(0.0, 0.0, v_lc, 0.0, 0.0, 0.0);
  }
  const double shift =
    std::max(0.1, std::abs(lanelet::utils::getLateralDistanceToClosestLanelet(target_lanes, getEgoPose())) - e);
  double best = std::numeric_limits<double>::max();
  for (const auto & pm : preps) {
    const auto lcs = calculation::calc_shift_phase_metrics(
      common_data_ptr_, shift, pm.velocity, max_path_velocity, pm.sampled_lon_accel, std::numeric_limits<double>::max(), false);
    for (const auto & lm : lcs) {
      best = std::min(best, pm.length + lm.length);
    }
  }
  f.cross = best < std::numeric_limits<double>::max() ? std::max(best, td.max_prepare_length) : td.max_prepare_length;
  f.need = f.lean + f.cross + v * margin_s;
  f.ok = to_reg >= f.need;
  return f;
}

bool NormalLaneChange::nero_kr_reg_cancel_waits() const
{
  if (nero_kru_waiting()) {
    return true;  // a lamp-first wait stands (ku1); ku4: until nero_kr_cancel_ready has ended it in order
  }
  if (!nero_kr_fit_on()) {
    return false;
  }
  // the junction test: this keep-right change's lean is still out (held, or coming back): nero_kr_cancel_ready, asked right after
  // this, makes it a returning drift (lamp off) and cancels once it is back at the lane centre
  const auto & ks = nero_kr::state(this);
  const bool lean_active = std::chrono::steady_clock::now() - ks.last < std::chrono::milliseconds(300);
  return ks.kr && lean_active && (ks.taken || ks.ego_lat >= 0.1);
}

bool NormalLaneChange::is_near_regulatory_element() const
{
  if (!common_data_ptr_ || !common_data_ptr_->is_data_available()) return false;

  if (common_data_ptr_->transient_data.is_ego_near_current_terminal_start) return false;

  const bool only_tl = getStopTime() >= lane_change_parameters_->th_stop_time;

  if (only_tl) {
    RCLCPP_DEBUG(logger_, "Stop time is over threshold. Ignore crosswalk and intersection checks.");
  }

  return common_data_ptr_->transient_data.max_prepare_length >
         utils::lane_change::get_distance_to_next_regulatory_element(
           common_data_ptr_, only_tl, only_tl);
}

bool NormalLaneChange::isStoppedAtRedTrafficLight() const
{
  return utils::traffic_light::isStoppedAtRedTrafficLightWithinDistance(
    get_current_lanes(), status_.lane_change_path.path, planner_data_,
    status_.lane_change_path.info.length.sum());
}

TurnSignalInfo NormalLaneChange::get_current_turn_signal_info() const
{
  const auto original_turn_signal_info = prev_module_output_.turn_signal_info;

  // NERO_ABLC_BLINK=1 (mainlane 2026-11-11): avoidance by lane change signals toward its target lane while it waits for a
  // gap, as a route lane change does (upstream passes the previous module's blinker through for this module type, so the
  // robot waited behind a wall / parked car with no blinker: target-lane drivers could not see it wanted in; sim r24c
  // 2-12 s). Its signal while executing is unchanged. Unset = upstream.
  static const bool nero_ablc_blink = [] {
    const char * v = std::getenv("NERO_ABLC_BLINK");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (
    nero_ablc_blink && getModuleType() == LaneChangeModuleType::AVOIDANCE_BY_LANE_CHANGE &&
    !get_current_lanes().empty() && (direction_ == Direction::LEFT || direction_ == Direction::RIGHT) &&
    status_.is_valid_path) {
    set_signal_activation_time();
    return get_turn_signal(getEgoPose(), getLaneChangePath().info.lane_changing_end);
  }

  if (getModuleType() != LaneChangeModuleType::NORMAL || get_current_lanes().empty()) {
    return original_turn_signal_info;
  }

  // keepright-3: a keep-right drift being given back (the rear view gate holds) shows no lamp
  if (nero_kr::param().src == 1 && direction_ == Direction::RIGHT) {
    const auto & ks = nero_kr::state(this);
    if (ks.kr && ks.returning) {
      return original_turn_signal_info;
    }
  }

  if (direction_ != Direction::LEFT && direction_ != Direction::RIGHT) {
    return original_turn_signal_info;
  }

  const auto & path = prev_module_output_.path;
  const auto & original_command = original_turn_signal_info.turn_signal.command;
  // NERO_LC_FIX_11545=1: port of upstream #11545: with no valid path the blinker points toward the end of the lane
  // path (before: toward a stale / empty lane-changing end -> no blinker at 93699, 10-26e #25 "should go left").
  // Also (routelc): a module instance with no change to make (no shift interval: an "infinite" distance buffer; the
  // lane_change_right instance that appears beside a running left change at 93699) passes the blinker through: its
  // terminal blinker, placed with that buffer, started at the path front and turned the left change's blinker right.
  static const bool fix_11545 = [] {
    const char * v = std::getenv("NERO_LC_FIX_11545");
    return v != nullptr && std::atoi(v) > 0;
  }();
  const bool has_change = common_data_ptr_ && common_data_ptr_->transient_data.current_dist_buffer.min < 1e6;
  if (fix_11545 && !has_change) {
    return original_turn_signal_info;
  }
  if (
    !path.points.empty() && original_command != TurnIndicatorsCommand::DISABLE &&
    original_command != TurnIndicatorsCommand::NO_COMMAND) {
    return get_terminal_turn_signal_info();
  }

  if (fix_11545 && !status_.is_valid_path && !path.points.empty()) {
    return get_turn_signal(getEgoPose(), path.points.back().point.pose);
  }

  set_signal_activation_time();

  return get_turn_signal(getEgoPose(), getLaneChangePath().info.lane_changing_end);
}

TurnSignalInfo NormalLaneChange::get_terminal_turn_signal_info() const
{
  const auto & lane_change_param = getLaneChangeParam();
  const auto & common_param = getCommonParam();
  const auto & current_pose = getEgoPose();
  const auto & path = prev_module_output_.path;

  const auto original_turn_signal_info = prev_module_output_.turn_signal_info;

  const auto buffer = common_data_ptr_->transient_data.current_dist_buffer.min +
                      lane_change_param.min_length_for_turn_signal_activation +
                      common_param.base_link2front;
  const double path_length = autoware::motion_utils::calcArcLength(path.points);
  const auto start_pose = nero_mu::calcLongitudinalOffsetPose(
    path.points, 0, std::max(path_length - buffer, 0.0));

  if (!start_pose) return original_turn_signal_info;

  const auto terminal_turn_signal_info =
    get_turn_signal(*start_pose, getLaneChangePath().info.lane_changing_end);

  const auto nearest_dist_threshold = common_param.ego_nearest_dist_threshold;
  const auto nearest_yaw_threshold = common_param.ego_nearest_yaw_threshold;
  const auto current_nearest_seg_idx = common_data_ptr_->transient_data.current_path_seg_idx;

  const auto turn_signal_info = getTurnSignalDecider().overwrite_turn_signal(
    path, current_pose, current_nearest_seg_idx, original_turn_signal_info,
    terminal_turn_signal_info, nearest_dist_threshold, nearest_yaw_threshold);

  set_signal_activation_time(
    turn_signal_info.turn_signal.command != terminal_turn_signal_info.turn_signal.command);

  return turn_signal_info;
}

LaneChangePath NormalLaneChange::getLaneChangePath() const
{
  return status_.lane_change_path;
}

BehaviorModuleOutput NormalLaneChange::getTerminalLaneChangePath() const
{
  if (
    !lane_change_parameters_->terminal_path.enable ||
    !common_data_ptr_->transient_data.is_ego_near_current_terminal_start) {
    return prev_module_output_;
  }

  const auto is_near_goal = lane_change_parameters_->terminal_path.disable_near_goal &&
                            common_data_ptr_->lanes_ptr->target_lane_in_goal_section &&
                            common_data_ptr_->transient_data.dist_to_target_end <
                              common_data_ptr_->transient_data.lane_changing_length.max;
  if (is_near_goal) {
    return prev_module_output_;
  }

  const auto & current_lanes = get_current_lanes();
  if (current_lanes.empty()) {
    RCLCPP_DEBUG(logger_, "Current lanes not found. Returning previous module's path as output.");
    return prev_module_output_;
  }

  const auto terminal_lc_path = compute_terminal_lane_change_path();

  if (!terminal_lc_path) {
    RCLCPP_DEBUG(logger_, "Terminal path not found. Returning previous module's path as output.");
    return prev_module_output_;
  }

  auto output = prev_module_output_;

  output.path = *terminal_lc_path;
  output.turn_signal_info = get_current_turn_signal_info();

  extendOutputDrivableArea(output);

  return output;
}

// NERO_LC_STOP_COMFORT 4th field ret (mainlc-14, la17): steady time of the last cycle a closer's near-end return stopped at the
// last change's reach; the comfort latch placed right after that return keeps the same place (no stop jumping nearer).
namespace
{
double & nero_closer_reach_t()
{
  static double t = -1.0e9;
  return t;
}
// la21 (7th field short): how far before the reach that return's stop aimed (0 = at the reach); the latch right after it keeps it
double & nero_closer_reach_aim()
{
  static double a = 0.0;
  return a;
}
// NERO_LC_STOP_COMFORT 5th field <tail m> and 6th field <t_pre s> (mainlc-21 la20, 2026-12-09; need the 4th field ret; unset = qp4).
// Why: y2_60f_d65 qp4 1209-053148 (the closer seen 0.65 m over the line): the closer's return (12.3 m) ended 0.1-0.3 m BEFORE / AFTER
// the last change's reach (the place the re-change still starts from), la16's rule wants the reach >= 0.5 m past the return's end,
// so at 44.73 s (body 0.33 m clear, braking 0.72 m/s2 would do) the stop stayed at the lanes' end, the robot rolled past the reach
// at 2.35 m/s and stood at the lanes' end with no candidate to the scene's end (Ahmed: "it gav up on the uturn").
// <tail>: where the reach lies less than 0.5 m past the return's end (qp4: never the reach), the stop goes to the reach when the
//   return's sideways offset still left there is <= tail (the robot then stands in its own lane, at most that far from the path it
//   returns to; 12.3 m return: 0.03 m / 5 deg at 1.1 m before its end, 0.17 m / 13 deg at 2.0 m, 0.27 m / 16 deg at 2.4 m);
//   the abort is finished when the robot stands at that stop with its footprint inside the current lanes (the stock end = passing
//   the return's end, which lies at / behind the stop).
// <t_pre>: there (only there) the braking for the reach may also begin once the closer's front is within t_pre s (its closing speed)
//   of the robot's rear, or beside it. The least side clearance of a pass is at its first overlap (the robot keeps moving back in);
//   a stop published 0.5 s before it changes the robot's speed by ~0.03 m/s until then (d50 1209-052308: stop out 44.23 s,
//   acc -0.05 at 44.58, -0.45 at 44.92), so nothing of la18's loss (0.4 m for braking 2.5 s astride). Without it a return that
//   ends ~2 m past the reach (1209-052938's place) gets its stop ~2 m ahead at 2.4 m/s (la15's hard brake).
// 7th field <short m> and 8th field <a_short m/s2> (mainlc-22 la21, 2026-12-09; need the 5th field tail; unset = la20 exactly).
// Why: the reach (terminal start + 1.2 m) leaves the stop 0.3 m of overshoot before the last change's borrow ends (1.5 m), and the
// robot's stops land 0.0-0.33 m past their point (the controller's stopping state begins 0.49 m before it and then slows ~0.75
// m/s2: early places 1209-060246 / 060454 / 061125 stood 1.31 / 1.39 / 1.35 m past the terminal start; late places, the stop
// first out 4.0-4.1 m ahead at 2.4-2.5 m/s: 1209-061601 1.35 m, 1209-060915 1.51 m = no borrow, no candidate, no stop, rolled to
// the lanes' end and stood there to the scene's end, Ahmed: "it gav up on the uturn").
// <short>: the closer return's stop for the last change aims this far BEFORE the reach, so the stand has short + 0.3 m to the
//   borrow's end. Less than <short> where the place that far back still has more than <tail> of the return's offset, or where
//   stopping there from this speed asks more than <a_short> (v^2 / 2 d): then as far back as both allow (0 = la20's place).
//   Fixed once the stop is taken; the latch right after the return keeps the same place. Nothing changes before the stop is
//   taken (t_pre / closer passed / body clear as la20): no braking is added before the closer's arrival.
// <a_short>: see <short> (0.85: a stop first out 3.5 m ahead at 2.4 m/s; la20's late places were 0.71 / 0.77 with command
//   minima -1.49 / -1.59). Clamped 0.3-1.5; absent = 0.85.
// 9th-12th fields <behind s>,<a_go m/s2>,<tail_b m>,<a_b m/s2> (mainlc-23 la22, 2026-12-09; need the 5th field tail; unset = la21
// exactly). Why: d65_y6 la21 1209-071555 (the closer brakes 6 m/s2, stands 7-9 m behind the robot, drives on once the robot is back
// on its side): the return ended 3.4 m past the reach (the body 0.3 m clear of the target lanes only 1.1 m before the reach;
// la21's other 21 runs: 1.9-8.1 m before it). 44.13 s `no stop at the reach 4.2 m ahead yet (0.45 m of its offset left there,
// tail 0.40: too far out)`, 45.22 s `fits ... closer front at the robot's rear in 1000000000.0 s` = a closer that stays behind
// never "passes" and never comes within t_pre, so only la19's "body 0.3 m clear" was left: 45.58 s, the reach 1.1 m ahead at
// 2.27 m/s (2.4 m/s2 > a_reach) -> no stop, the robot rolled past the borrow window to the lanes' end and stood there to the
// scene's end, no re-change, no U-turn (Ahmed: "it gav up on the uturn sfter the cancel of lane change").
// <behind>: where t_pre acts (the reach less than 0.5 m past the return's end) the stop may also be taken while NO car behind in
//   the target lanes can reach the robot's rear before the robot's body is clear of them, even though the robot brakes for the
//   stop: every such car (the closer, seen now; any object touching the target lanes or the lanes before them, its front
//   behind the robot's front) keeps its present speed (no credit for its braking) and from the moment the robot's body is out
//   of its lanes speeds up <a_go>; the robot brakes evenly to the stop from now (the real robot lags ~0.5 s and is further on);
//   <behind> s after the body is 0.3 m clear (footprint at the path's poses, + the robot's sideways distance from the path
//   towards the target lanes) that car's front must still be >= 1.0 m short of the robot's rear. A car beside the robot, the
//   closer not in the object list, a stop place less than 0.4 m clear = not taken (la21's conditions go on as they are).
//   A closer that does pass arrives while the robot is astride, so this is false until la21's own conditions hold (checked
//   on all 21 la21 runs with a passing closer: -3.2 m .. -34.7 m at la21's take, 1.0 needed; s5/work/m23/behind_eval.py);
//   nothing brakes earlier before a passing closer.
// <a_go>: see <behind> (2.0; d65_y6's car drives on at 1.5). Absent = 2.0.
// <tail_b>: with this rule the stop place may have up to this much of the return's offset left (tail 0.40 refused the reach at
//   44.13 s with 0.45 m: the robot's footprint there is 0.75 m clear of the target lanes, 0.6 m clear 0.5 m before it). The
//   place is la21's (short / a_short, cut back while more than <tail_b> is left there). Never less than <tail>; absent = 0.5.
// <a_b>: the rule takes the stop only while v^2 / (2 x distance) <= this (1.0: the robot brakes with a car behind it, and a
//   first stop at 1.49 gave la15's command -3.5). Never more than a_reach; absent = 1.0.
struct NeroReachTail
{
  double tail{-1.0};
  double t_pre{-1.0};
  double shrt{-1.0};
  double a_short{0.85};
  double behind{-1.0};  // la22: s after the body is clear (< 0 = off)
  double a_go{2.0};
  double tail_b{0.5};
  double a_b{1.0};
};
const NeroReachTail & nero_reach_tail()
{
  static const NeroReachTail c = [] {
    NeroReachTail r;
    double a = -1.0, a_reach = -1.0, tail = -1.0, t_pre = -1.0, shrt = -1.0, a_short = -1.0;
    double t_m = -1.0, a_go = -1.0, tail_b = -1.0, a_b = -1.0;  // la22
    int latch = 0, ret = 0;
    if (const char * v = std::getenv("NERO_LC_STOP_COMFORT")) {
      const int n = std::sscanf(
        v, "%lf,%d,%lf,%d,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &a, &latch, &a_reach, &ret, &tail, &t_pre, &shrt, &a_short, &t_m,
        &a_go, &tail_b, &a_b);
      if (n >= 5 && ret > 0 && a_reach > 0.0 && tail > 0.0) {
        r.tail = std::clamp(tail, 0.01, 1.0);
        r.t_pre = n >= 6 && t_pre > 0.0 ? std::clamp(t_pre, 0.05, 2.0) : -1.0;
        if (n >= 7 && shrt > 0.0) {
          r.shrt = std::clamp(shrt, 0.05, 1.0);
          r.a_short = n >= 8 && a_short > 0.0 ? std::clamp(a_short, 0.3, 1.5) : 0.85;
          std::fprintf(
            stderr, "[NERO_LC_STOP_COMFORT] on: a closer's near-end return stops up to %.2f m before the last change's reach "
            "(less where that place has more than %.2f m of the return's offset left or asks more than %.2f m/s2), the latch "
            "after it keeps that place\n", r.shrt, r.tail, r.a_short);
        }
        std::fprintf(
          stderr, "[NERO_LC_STOP_COMFORT] on: a closer's near-end return whose end lies within 0.5 m of / past the last change's reach "
          "stops at the reach when <= %.2f m of its sideways offset is left there; the abort ends when the robot stands at that stop "
          "inside its lanes; braking for it from %.2f s before the closer's front reaches the robot's rear (< 0: only once the "
          "closer passed or the body is 0.3 m clear)\n", r.tail, r.t_pre);
        if (n >= 9 && t_m > 0.0) {
          r.behind = std::clamp(t_m, 0.1, 3.0);
          r.a_go = n >= 10 && a_go >= 0.0 ? std::min(a_go, 5.0) : 2.0;
          r.tail_b = std::clamp(n >= 11 && tail_b > 0.0 ? tail_b : 0.5, r.tail, 1.0);
          r.a_b = std::clamp(n >= 12 && a_b > 0.0 ? a_b : 1.0, 0.3, std::max(0.3, a_reach));
          std::fprintf(
            stderr, "[NERO_LC_STOP_COMFORT] on: there the stop is also taken while no car behind in the target lanes can reach "
            "the robot's rear before its body is clear of them (each at its present speed, + %.2f m/s2 once the body is out of its "
            "lanes; >= 1.0 m short %.2f s after the body is 0.3 m clear), at a place with <= %.2f m of the return's offset left "
            "and >= 0.4 m clear, braking <= %.2f m/s2\n", r.a_go, r.behind, r.tail_b, r.a_b);
        }
      }
    }
    return r;
  }();
  return c;
}
// la20: the reach stop of a closer's return, per instance (hasFinishedAbort reads it)
struct NeroReachStop
{
  const void * path{nullptr};   // the abort path it was taken for
  double t{-1.0e9};             // steady time of the last cycle it was the output's stop
  bool tail{false};             // taken where the reach lies < 0.5 m past the return's end (5th field)
  geometry_msgs::msg::Point p;  // its place
  double off{0.0};              // the return's offset left there
  double aim{0.0};              // la21 (7th field short): how far before the reach it lies
  bool behind{false};           // la22 (9th field behind): taken while the closer stays behind
};
std::unordered_map<const void *, NeroReachStop> & nero_reach_stops()
{
  static std::unordered_map<const void *, NeroReachStop> m;
  return m;
}
}  // namespace

BehaviorModuleOutput NormalLaneChange::generateOutput()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  // la20 (NERO_LC_ABORT_CLOSER a_stop / NERO_LC_STOP_COMFORT tail): a closer's return built past the stock tests stays the output
  // while the change has no candidate. The status is searched again every cycle of an abort; past the change's terminal start
  // (no borrow while approved) it finds nothing -> "no valid path" -> the abort path was dropped for the previous module's path,
  // its stop for the module's own (10 m behind: none). y2_60f_d65 qp4 1209-053148 46.02 s, 1.2 m before the return's end.
  bool nero_keep_return = false;
  if (!status_.is_valid_path && (nero_abort_closer().a_stop > 0.0 || nero_reach_tail().tail > 0.0) && isAbortState() && abort_path_) {
    const auto kit = nero_closer_states().find(this);
    nero_keep_return =
      kit != nero_closer_states().end() && kit->second.bypass_path != nullptr && kit->second.bypass_path == abort_path_.get();
    if (nero_keep_return && nero_lc_debug_every("abort_closer_keep_return", 1000)) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_CLOSER] closer return: no candidate this cycle (%.1f m to the change's terminal start): the return "
        "and its stop stay the output", common_data_ptr_->transient_data.dist_to_terminal_start);
    }
  }
  // NERO_LC_ABORT_KEEP=1 (mainlc-29, LCABORT-MRM): ANY abort path stays the output while the abort runs and the candidate search
  // of this cycle finds no lane change path (la20 above keeps only the closer's return built past the stock tests). Why: a firm
  // closer return that passed the stock tests, started deep in the crossing (heading 6.5 deg), met `lc 0 no_lc 4` on the next
  // cycle -> the previous module's lane-following path 1.9 m beside the robot became the output -> control_validator
  // max_distance_deviation (1.0 m) + trajectory_deviation -> EMERGENCY_STOP 1 s, command -3.7 m/s2 (sim x_d60 1209-130133 45.7 s,
  // x_d60_nb 1208-183759 46.1 s). The abort itself is unchanged: it ends as before (hasFinishedAbort / NeroAbortStalled), its
  // stop is insert_stop_point on the current lanes as for a kept abort. Unset = the car.
  static const bool nero_abort_keep = [] {
    const char * v = std::getenv("NERO_LC_ABORT_KEEP");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (
    nero_abort_keep && !status_.is_valid_path && !nero_keep_return && isAbortState() && abort_path_ &&
    abort_path_->path.points.size() >= 2) {
    nero_keep_return = true;
    if (nero_lc_debug_every("abort_keep", 1000)) {
      const double dev = prev_module_output_.path.points.size() >= 2
                           ? autoware::motion_utils::calcLateralOffset(prev_module_output_.path.points, getEgoPosition())
                           : 0.0;
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_KEEP] abort: no lane change candidate this cycle: the abort path stays the output (the previous "
        "module's path would be %.2f m beside the robot), %.1f m of it left", std::abs(dev),
        motion_utils::calcSignedArcLength(abort_path_->path.points, getEgoPosition(), abort_path_->info.shift_line.end.position));
    }
  }
  if (!status_.is_valid_path && !nero_keep_return) {
    RCLCPP_DEBUG(logger_, "No valid path found. Returning previous module's path as output.");
    insert_stop_point(get_current_lanes(), prev_module_output_.path);
    return prev_module_output_;
  }

  auto output = prev_module_output_;
  if (isAbortState() && abort_path_) {
    // NERO_BPP_ABORT_KEEP_SOA bit 4 (see nero_abort_rebase_cfg): the abort path on this cycle's previous output, with its speeds
    if (const auto & rb = nero_abort_rebase_cfg(); rb.on) {
      auto & st = nero_abort_rebase_states()[this];
      std::string why;
      double r_ego = 0.0, jump = 0.0;
      const bool rebased =
        nero_abort_rebase_build(prev_module_output_.path, getEgoPose(), rb.tol, st, *abort_path_, why, r_ego, jump);
      rebased ? ++st.rebuilt : ++st.kept;
      output.path = abort_path_->path;
      const double v_before = nero_abort_v_at(output.path, getEgoPosition());
      const double stop_at = nero_abort_carry_speed(prev_module_output_.path, getEgoPose(), output.path);
      const double v_after = nero_abort_v_at(output.path, getEgoPosition());
      const double now = nero_steady_s();
      const bool first = st.rebuilt + st.kept == 1;
      if (first || now - st.last_log > 1.0 || (v_after < v_before - 0.3 && now - st.last_log > 0.3)) {
        st.last_log = now;
        RCLCPP_INFO(
          logger_,
          "[NERO_BPP_ABORT_KEEP_SOA] abort path %s%s%s: %.1f m of the %.1f m return done, sideways change at the robot %.2f m (tol "
          "%.2f); speed at the robot %.2f -> %.2f m/s after the previous output's speeds, standstill %s (%d re-based, %d kept)",
          rebased ? "re-based on the previous output" : "kept (", rebased ? "" : why.c_str(), rebased ? "" : ")", r_ego,
          st.prof.total, jump, rb.tol, v_before, v_after,
          stop_at < 0.0 ? "none" : (std::to_string(stop_at).substr(0, 5) + " m ahead").c_str(), st.rebuilt, st.kept);
      }
    } else {
      output.path = abort_path_->path;
    }
    // NERO_LC_ABORT_CLOSER (mainlc-10): a closer's return built past the stock abort tests (calcAbortPath: no room before the change's
    // terminal start) stops at the current lanes' end, not at that terminal start it already passed (sim y2_40nb 1208-181733: the stop
    // held the robot astride, 6.8 m into its 12.5 m return, for 29 s with the target lane free)
    const auto cit = nero_closer_states().find(this);
    if (cit != nero_closer_states().end() && cit->second.bypass_path != nullptr && cit->second.bypass_path == abort_path_.get()) {
      const auto & cur = get_current_lanes();
      if (!cur.empty() && getRouteHandler()->getNumLaneToPreferredLane(cur.back()) != 0 && output.path.points.size() >= 2) {
        const double from_front = motion_utils::calcSignedArcLength(
          output.path.points, output.path.points.front().point.pose.position, getEgoPosition());
        const double end_arc = from_front + common_data_ptr_->transient_data.dist_to_terminal_end -
                               common_data_ptr_->bpp_param_ptr->base_link2front;
        // NERO_LC_STOP_COMFORT 4th field ret (mainlc-14): for the LAST change before the lanes' end, the closer's return stops at the
        // place the re-change still starts from (la15's reach: terminal start + finish judge buffer - 0.8 m), not at the lanes' end,
        // when that place lies >= 0.5 m past the return's end and the robot can stop there braking <= a_reach (3rd field). Why: y2_60f
        // la15 1208-212439: the stop went to the lanes' end for the whole return; la15's latch then pulled it back to 2.3 m ahead at
        // 2.60 m/s ("braking 1.49") and the robot braked 2.28 m/s2 over 1 s, command -3.5 (the stop's lag). Known 15 m ahead at the
        // abort, the same stop takes the smoother's normal braking. Unset field = la15 exactly.
        static const double ret_a = [] {
          double a = -1.0, r = -1.0;
          int l = 0, f = 0;
          if (const char * v = std::getenv("NERO_LC_STOP_COMFORT")) {
            if (std::sscanf(v, "%lf,%d,%lf,%d", &a, &l, &r, &f) == 4 && f > 0 && r > 0.0) return r;
          }
          return -1.0;
        }();
        double stop_arc = nero_comfort_stop_arc(end_arc, output.path, end_arc);
        const char * stop_why = "closer return: current lanes' end";
        const auto & td = common_data_ptr_->transient_data;
        if (ret_a > 0.0 && td.next_dist_buffer.min < calculation::eps) {
          // mainlc-20: from the true terminal start (a borrow of this cycle taken back out, as in insert_stop_point_on_current_lanes)
          const auto bit = nero_overrun_borrow().find(this);
          const double reach_arc = from_front + td.dist_to_terminal_start -
                                   (bit == nero_overrun_borrow().end() ? 0.0 : bit->second) +
                                   lane_change_parameters_->lane_change_finish_judge_buffer - 0.8;
          const double ret_end_arc = motion_utils::calcSignedArcLength(
            output.path.points, output.path.points.front().point.pose.position, abort_path_->info.shift_line.end.position);
          const double v = std::max(0.0, getEgoVelocity());
          const double room = reach_arc - from_front;
          double a_need = room > 0.1 ? v * v / (2.0 * room) : 1.0e9;
          // once taken for this return it is kept (no flip back to the lanes' end while the robot brakes for it)
          static std::unordered_map<const void *, std::pair<const void *, double>> taken;
          auto & tk = taken[this];
          const double now_s = nero_steady_s();
          const bool kept = tk.first == abort_path_.get() && now_s - tk.second < 1.0;
          // la18 (mainlc-14): only once the closer's rear is ahead of the robot's front. Why: y2_60f la16 1208-215607: braking for
          // the reach from the abort on (2.96 -> 2.35 m/s by 43.5 s, la15 2.71) left the robot 8.7 m into its 12.5 m return when
          // car_y2 passed: 0.76 m (la13-la15 0.95-1.32). Until then the stop stays at the lanes' end (la15); a closer not found
          // in the object list counts as not passed.
          // la19 (mainlc-14): or once the robot's body is >= 0.3 m clear of the target lanes (back in its own lane, as a driver brakes
          // after pulling back in). Why: y2_60f la18 1208-220535: the closer passed only after the return ended 0.6 m before the reach
          // at 2.6 m/s -> 1.69 m past the terminal start, no borrow, stranded (Ahmed's U-turn remark).
          double body_clear = -1.0;
          if (const auto & lpp = common_data_ptr_->lanes_polygon_ptr; lpp && !lpp->target.empty()) {
            const auto & bp = *common_data_ptr_->bpp_param_ptr;
            body_clear = boost::geometry::distance(
              autoware_utils::to_footprint(getEgoPose(), bp.base_link2front, bp.base_link2rear, bp.vehicle_width), lpp->target);
          }
          bool passed = kept || body_clear >= 0.3;
          // la20 (5th field tail, see nero_reach_tail): the reach less than 0.5 m past the return's end, <= tail of the return's
          // offset left there (between the two path points around it)
          const auto & tl = nero_reach_tail();
          auto & rs = nero_reach_stops()[this];
          const bool rs_kept = rs.path == abort_path_.get() && now_s - rs.t < 1.0;
          const auto off_at = [&](const double arc) {
            const auto & sh = abort_path_->shifted_path.shift_length;
            const auto & op = output.path.points;
            double s_acc = 0.0;
            for (size_t i = 0; sh.size() == op.size() && i + 1 < op.size(); ++i) {
              const double s_next = s_acc + autoware_utils::calc_distance2d(op.at(i), op.at(i + 1));
              if (s_next >= arc) {
                const double x = s_next > s_acc + 1e-6 ? std::clamp((arc - s_acc) / (s_next - s_acc), 0.0, 1.0) : 1.0;
                return std::abs(sh.at(i) + x * (sh.at(i + 1) - sh.at(i)));
              }
              s_acc = s_next;
            }
            return 1.0e9;
          };
          // la21 (7th / 8th fields short, a_short, see nero_reach_tail): the stop aims `aim` m before the reach: at most <short>,
          // braking <= <a_short> from here, at least 0.5 m ahead, <= tail of the return's offset left there; fixed once taken
          double aim = 0.0;
          if (tl.shrt > 0.0) {
            if (rs_kept) {
              aim = rs.aim;
            } else {
              aim = std::clamp(std::min(room - v * v / (2.0 * tl.a_short), room - 0.5), 0.0, tl.shrt);
              while (aim > 0.0 && reach_arc - aim < ret_end_arc + 0.5 && off_at(reach_arc - aim) > tl.tail) {
                aim = aim > 0.1 ? aim - 0.1 : 0.0;
              }
            }
            if (aim > 0.0) {
              a_need = room - aim > 0.1 ? v * v / (2.0 * (room - aim)) : 1.0e9;
            }
          }
          double goal_arc = reach_arc - aim;  // aim 0 (short unset): the reach itself, la20 (la22: the rule's own place below)
          bool tail_zone = tl.tail > 0.0 && goal_arc < ret_end_arc + 0.5;
          double off_reach = tail_zone ? off_at(goal_arc) : 1.0e9;
          bool tail_ok = tail_zone && off_reach <= tl.tail;
          bool behind = false;       // la22: taken by the 9th field's rule this cycle
          char behind_txt[640] = "";
          const bool tail_kept = kept && rs_kept && rs.tail;
          const bool goal_kept = tl.shrt > 0.0 && kept && rs_kept;  // la21: a stop taken with <short> set is not dropped again
          double arrive_in = -1.0;  // 6th field t_pre: the closer's front at the robot's rear in this many s (0 = beside)
          double closer_ahead = -999.0;
          if (!passed && planner_data_ && planner_data_->dynamic_object && !cit->second.id0.empty()) {
            const double ego_front = from_front + common_data_ptr_->bpp_param_ptr->base_link2front;
            const autoware_perception_msgs::msg::PredictedObject * closer_obj = nullptr;
            for (const auto & o : planner_data_->dynamic_object->objects) {
              if (boost::uuids::to_string(autoware_utils::to_boost_uuid(o.object_id)).substr(0, 6) == cit->second.id0) {
                closer_obj = &o;
                break;
              }
            }
            if (closer_obj != nullptr) {
              const double s_c = motion_utils::calcSignedArcLength(
                output.path.points, output.path.points.front().point.pose.position,
                closer_obj->kinematics.initial_pose_with_covariance.pose.position);
              closer_ahead = s_c - 0.5 * closer_obj->shape.dimensions.x - ego_front;
              passed = closer_ahead > 0.0;
              // la21: t_pre only where la20 has it (the reach itself less than 0.5 m past the return's end), also when <short>
              // brings the stop that near the return's end: no braking is added before the closer's arrival
              if (!passed && tail_ok && tl.t_pre > 0.0 && reach_arc < ret_end_arc + 0.5) {
                const double gap = from_front - common_data_ptr_->bpp_param_ptr->base_link2rear -
                                   (s_c + 0.5 * closer_obj->shape.dimensions.x);
                const double closing = std::abs(closer_obj->kinematics.initial_twist_with_covariance.twist.linear.x) - v;
                arrive_in = gap <= 0.0 ? 0.0 : (closing > 0.1 ? gap / closing : 1.0e9);
                passed = arrive_in <= tl.t_pre;
              }
              // la22 (9th-12th fields behind, a_go, tail_b, a_b, see nero_reach_tail): the closer stays behind. In t_pre's zone
              // the stop is also taken while no car behind in the target lanes can reach the robot's rear before the robot's
              // body is clear of them, the robot braking for the stop from now.
              if (!passed && tl.behind > 0.0 && reach_arc < ret_end_arc + 0.5) {
                const auto & bp = *common_data_ptr_->bpp_param_ptr;
                const auto & lpp = common_data_ptr_->lanes_polygon_ptr;
                const auto & op = output.path.points;
                // the place: la21's, with tail_b for tail
                double aim_b = 0.0;
                if (tl.shrt > 0.0) {
                  aim_b = std::clamp(std::min(room - v * v / (2.0 * tl.a_short), room - 0.5), 0.0, tl.shrt);
                  while (aim_b > 0.0 && off_at(reach_arc - aim_b) > tl.tail_b) {
                    aim_b = aim_b > 0.1 ? aim_b - 0.1 : 0.0;
                  }
                }
                const double goal_b = reach_arc - aim_b;
                const double d_stop = goal_b - from_front;
                const double off_b = off_at(goal_b);
                const double a_b = d_stop > 0.1 ? v * v / (2.0 * d_stop) : 1.0e9;
                const char * why = "";
                double d_out = -1.0, d_clear = -1.0, clr_stop = -1.0, t_out = 0.0, t_clear = 0.0, dev = 0.0;
                double slack = 1.0e9, w_gap = 0.0, w_v = 0.0;
                std::string w_id = "none";
                if (!lpp || lpp->target.empty() || op.size() < 2) {
                  why = "no target lanes";
                } else if (v < 0.3) {
                  why = "the robot stands";
                } else if (off_b > tl.tail_b) {
                  why = "too far out at the stop";
                } else if (a_b > tl.a_b) {
                  why = "braking over a_b";
                } else {
                  // the body against the target lanes along the path, from the robot to the stop, every 0.2 m (heading at a
                  // path point = the direction between its neighbours); + the robot's sideways distance from the path now
                  // (only towards the target lanes: there the robot is less clear than the path's pose says)
                  dev = std::max(
                    0.0, (direction_ == Direction::LEFT ? 1.0 : -1.0) * nero_mu::calcLateralOffset(op, getEgoPosition()));
                  const auto yaw_at = [&op](const size_t i) {
                    const auto & p0 = op.at(i > 0 ? i - 1 : 0).point.pose.position;
                    const auto & p1 = op.at(std::min(i + 1, op.size() - 1)).point.pose.position;
                    return std::atan2(p1.y - p0.y, p1.x - p0.x);
                  };
                  bool at_stop = false;
                  double s_acc = 0.0, next = from_front;
                  for (size_t i = 0; i + 1 < op.size() && !at_stop; ++i) {
                    const auto & p0 = op.at(i).point.pose.position;
                    const auto & p1 = op.at(i + 1).point.pose.position;
                    const double seg = std::hypot(p1.x - p0.x, p1.y - p0.y);
                    const double y0 = yaw_at(i);
                    const double dy = autoware_utils::normalize_radian(yaw_at(i + 1) - y0);
                    while (!at_stop && next <= s_acc + seg) {
                      const double x = seg > 1.0e-6 ? std::clamp((next - s_acc) / seg, 0.0, 1.0) : 0.0;
                      geometry_msgs::msg::Pose q;
                      q.position.x = p0.x + x * (p1.x - p0.x);
                      q.position.y = p0.y + x * (p1.y - p0.y);
                      q.position.z = p0.z;
                      q.orientation = autoware_utils::create_quaternion_from_yaw(y0 + x * dy);
                      const double c = boost::geometry::distance(
                        autoware_utils::to_footprint(q, bp.base_link2front, bp.base_link2rear, bp.vehicle_width), lpp->target);
                      if (d_out < 0.0 && c > dev) d_out = next - from_front;
                      if (d_clear < 0.0 && c >= 0.3 + dev) d_clear = next - from_front;
                      clr_stop = c;
                      at_stop = next >= goal_b;
                      next = std::min(next + 0.2, goal_b);
                    }
                    s_acc += seg;
                  }
                  if (!at_stop || d_clear < 0.0 || clr_stop < 0.4 + dev) {
                    why = "the body is not 0.4 m clear at the stop";
                  } else {
                    // even braking to the stop from now: the time to a place d ahead (d <= d_stop)
                    const auto t_to = [&](const double d) {
                      return d <= 0.0 ? 0.0 : (2.0 * d_stop / v) * (1.0 - std::sqrt(std::max(0.0, 1.0 - d / d_stop)));
                    };
                    t_out = t_to(std::max(0.0, d_out));
                    t_clear = t_to(d_clear);
                    const double t_all = t_clear + tl.behind;
                    const double rear = from_front - bp.base_link2rear;
                    const auto & path_front = op.front().point.pose.position;
                    for (const auto & o : planner_data_->dynamic_object->objects) {
                      const auto & o_pose = o.kinematics.initial_pose_with_covariance.pose;
                      bool in_lanes = &o == closer_obj;
                      if (!in_lanes) {
                        const auto o_poly = autoware_utils::to_polygon2d(o_pose, o.shape);
                        in_lanes = !boost::geometry::disjoint(o_poly, lpp->target);
                        for (size_t k = 0; !in_lanes && k < lpp->preceding_target.size(); ++k) {
                          in_lanes = !boost::geometry::disjoint(o_poly, lpp->preceding_target.at(k));
                        }
                      }
                      if (!in_lanes) continue;
                      const double s_o = nero_mu::calcSignedArcLength(op, path_front, o_pose.position);
                      const double half = 0.5 * o.shape.dimensions.x;
                      if (s_o - half > ego_front) continue;  // its rear ahead of the robot's front: passed
                      const double g = rear - (s_o + half);
                      const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
                      const double v_o = std::hypot(tw.x, tw.y);
                      const double go = std::max(0.0, t_all - t_out);
                      const double sl = g <= 0.0 ? -999.0 : g + d_clear - v_o * t_all - 0.5 * tl.a_go * go * go;
                      if (sl < slack) {
                        slack = sl;
                        w_gap = g;
                        w_v = v_o;
                        w_id = boost::uuids::to_string(autoware_utils::to_boost_uuid(o.object_id)).substr(0, 6);
                      }
                    }
                    if (slack < 1.0) why = w_gap <= 0.0 ? "a car beside the robot" : "a car behind can reach the robot first";
                  }
                }
                behind = why[0] == '\0';
                std::snprintf(
                  behind_txt, sizeof(behind_txt),
                  "; behind: %s%s (stop %.1f m ahead, %.2f m before the reach, %.2f m of the offset left there <= %.2f, braking "
                  "%.2f <= %.2f; the body out of the target lanes %.1f m ahead in %.2f s, 0.3 m clear %.1f m ahead in %.2f s, "
                  "%.2f m clear at the stop, the robot %.2f m off the path towards them now; nearest car behind %s gap %.1f m at %.2f m/s: %.1f m short "
                  "of the robot's rear %.2f s after that with a_go %.1f, >= 1.0)",
                  behind ? "no car behind can reach the robot before its body is clear" : "no, ", why, d_stop, aim_b,
                  off_b < 1.0e8 ? off_b : -1.0, tl.tail_b, std::min(a_b, 99.0), tl.a_b, d_out, t_out, d_clear, t_clear, clr_stop,
                  dev, w_id.c_str(), w_gap, w_v, std::clamp(slack, -999.0, 999.0), tl.behind, tl.a_go);
                if (behind) {
                  passed = true;
                  aim = aim_b;
                  a_need = a_b;
                  goal_arc = goal_b;
                  tail_zone = true;
                  off_reach = off_b;
                  tail_ok = true;
                }
              }
            }
          }
          // la20: a tail stop once taken holds also when the robot stands a little past it (it is this return's last stop)
          const bool use_reach = passed && goal_arc < end_arc - 0.1 &&
                                 (goal_arc >= ret_end_arc + 0.5 || tail_ok || tail_kept || goal_kept) &&
                                 (goal_arc > from_front || ((tail_kept || goal_kept) && reach_arc > from_front - 0.5)) &&
                                 (kept || a_need <= ret_a);
          // la21: what the lines below add when <short> is set (the place they print is the stop's own)
          char aim_txt[160] = "";
          if (tl.shrt > 0.0) {
            std::snprintf(
              aim_txt, sizeof(aim_txt), "; short: the stop is %.2f m before the reach %.1f m ahead (<= %.2f, a_short %.2f)", aim,
              room, tl.shrt, tl.a_short);
          }
          if (use_reach) {
            tk = {abort_path_.get(), now_s};
            nero_closer_reach_t() = now_s;
            nero_closer_reach_aim() = aim;
            stop_arc = goal_arc;
            stop_why = "closer return: the last change's reach";
            if (tl.tail > 0.0) {
              const bool first = !rs_kept;
              const bool in_tail = rs_kept ? rs.tail : goal_arc < ret_end_arc + 0.5;
              if (first || in_tail) {
                if (const auto pt = motion_utils::calcLongitudinalOffsetPoint(output.path.points, 0, goal_arc)) rs.p = *pt;
                if (off_reach < 1.0e8) rs.off = off_reach;
              }
              rs.path = abort_path_.get();
              rs.t = now_s;
              rs.tail = in_tail;
              rs.aim = aim;
              if (first) rs.behind = behind;  // la22
              if (rs.behind && !behind) std::snprintf(behind_txt, sizeof(behind_txt), "; behind: kept");
              if (in_tail && (first || nero_lc_debug_every("abort_closer_reach_tail", 1000))) {
                RCLCPP_INFO(
                  logger_,
                  "[NERO_LC_STOP_COMFORT] closer return, tail: stop at the reach %.1f m ahead, %.1f m before the return's end (%.2f m "
                  "of its offset left there, <= %.2f) at %.2f m/s, braking %.2f m/s2; closer %s front at the robot's rear in %.1f s "
                  "(t_pre %.2f; -1 = not asked), the body %.2f m clear of the target lanes%s%s%s",
                  goal_arc - from_front, ret_end_arc - goal_arc, rs.off, rs.behind ? tl.tail_b : tl.tail, v,
                  std::min(a_need, 99.0), cit->second.id0.c_str(), arrive_in, tl.t_pre, body_clear, aim_txt, behind_txt,
                  first ? " [taken]" : "");
              } else if (!in_tail && first && tl.shrt > 0.0) {
                RCLCPP_INFO(
                  logger_,
                  "[NERO_LC_STOP_COMFORT] closer return: stop %.1f m ahead, %.1f m past the return's end, at %.2f m/s, braking %.2f "
                  "m/s2%s [taken]", goal_arc - from_front, goal_arc - ret_end_arc, v, std::min(a_need, 99.0), aim_txt);
              }
            }
          } else if (tail_zone && nero_lc_debug_every("abort_closer_reach_tail_no", 1000)) {
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_STOP_COMFORT] closer return, tail: no stop at the reach %.1f m ahead yet (%.1f m before the return's end, "
              "%.2f m of its offset left there, tail %.2f: %s; braking %.2f m/s2, limit %.2f; closer %s front at the robot's rear "
              "in %.1f s, t_pre %.2f; the body %.2f m clear%s%s)",
              goal_arc - from_front, ret_end_arc - goal_arc, off_reach < 1.0e8 ? off_reach : -1.0, tl.tail,
              tail_ok ? "fits" : "too far out there: the stop stays at the lanes' end", std::min(a_need, 99.0), ret_a,
              cit->second.id0.c_str(), arrive_in, tl.t_pre, body_clear, aim_txt, behind_txt);
          }
          if (nero_lc_debug_every("abort_closer_reach_stop", 1000)) {
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_STOP_COMFORT] closer return, last change: %s %.1f m ahead (the borrow's reach %.1f m, the return ends %.1f m, "
              "the lanes' end %.1f m) at %.2f m/s, braking %.2f m/s2 (<= %.2f); closer %s rear %.1f m ahead of the robot's front, the "
              "body %.2f m clear of the target lanes%s",
              use_reach ? "stop at the reach" : "stop kept at the lanes' end", stop_arc - from_front, room,
              ret_end_arc - from_front, end_arc - from_front, v, a_need, ret_a, cit->second.id0.c_str(), closer_ahead, body_clear,
              passed ? "" : " (closer not passed, body not back in its lane: no braking for the reach yet)");
          }
        }
        set_stop_pose(stop_arc, output.path, stop_why);
        if (nero_lc_debug_every("abort_closer_bypass_stop", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_ABORT_CLOSER] closer return past the stock tests: stop at the current lanes' end %.1f m ahead "
            "(the change's terminal start %.1f m)", end_arc - from_front, common_data_ptr_->transient_data.dist_to_terminal_start);
        }
      }
    } else {
      insert_stop_point(get_current_lanes(), output.path);
    }
  } else {
    output.path = status_.lane_change_path.path;

    const auto found_extended_path = extendPath();
    if (found_extended_path) {
      output.path = utils::combinePath(output.path, *found_extended_path);
    }
    output.reference_path = getReferencePath();

    if (isStopState()) {
      const auto current_velocity = getEgoVelocity();
      const auto current_dist = calcSignedArcLength(
        output.path.points, output.path.points.front().point.pose.position, getEgoPosition());
      const auto stop_dist =
        -(current_velocity * current_velocity / (2.0 * planner_data_->parameters.min_acc));
      set_stop_pose(stop_dist + current_dist, output.path, "incoming rear object");
    } else {
      insert_stop_point(get_target_lanes(), output.path);
      // NERO_LC_GAP_AHEAD_PACE (mainlane-9): reach the lane-leave point no earlier than the planned passer's rear has its margin
      double s_leave = 0.0, s_lc = 0.0, v_lat = -1.0;
      const double v_cap = nero_pace_cap(s_leave, s_lc, v_lat);
      if (v_cap > 0.0 && output.path.points.size() >= 2) {
        const double ease = std::max(0.1, nero_pace_params()[2]);
        const double v0 = std::max(0.0, getEgoVelocity());
        const size_t ego_idx = autoware::motion_utils::findNearestIndex(output.path.points, getEgoPosition());
        double s_acc = 0.0;
        for (size_t i = ego_idx; i < output.path.points.size(); ++i) {
          if (i > ego_idx) s_acc += autoware_utils::calc_distance2d(output.path.points.at(i - 1), output.path.points.at(i));
          if (s_acc > s_leave + 1.0) break;
          const double seg = (v_lat > 0.0 && s_acc >= s_lc) ? v_lat : v_cap;  // v2: the sideways part at v_lat
          const double lim = std::max(seg, std::sqrt(std::max(0.0, v0 * v0 - 2.0 * ease * s_acc)));
          auto & pv = output.path.points.at(i).point.longitudinal_velocity_mps;
          pv = std::min(pv, static_cast<float>(lim));
        }
      }
      // NERO_LC_QUEUE: the same v_follow (<= v_q) as the queue prediction, a stop point behind a standing L
      if (nero_queue_on()) {
        nero_queue_cap_output(output.path);
      }
    }
  }

  extendOutputDrivableArea(output);

  const auto turn_signal_info =
    get_turn_signal(getEgoPose(), status_.lane_change_path.info.lane_changing_end);
  const auto current_seg_idx = planner_data_->findEgoSegmentIndex(output.path.points);
  output.turn_signal_info = planner_data_->turn_signal_decider.overwrite_turn_signal(
    output.path, getEgoPose(), current_seg_idx, prev_module_output_.turn_signal_info,
    turn_signal_info, planner_data_->parameters.ego_nearest_dist_threshold,
    planner_data_->parameters.ego_nearest_yaw_threshold);

  set_signal_activation_time(
    output.turn_signal_info.turn_signal.command != turn_signal_info.turn_signal.command);

  return output;
}

void NormalLaneChange::extendOutputDrivableArea(BehaviorModuleOutput & output) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & dp = planner_data_->drivable_area_expansion_parameters;

  auto drivable_lanes = utils::lane_change::generateDrivableLanes(
    *getRouteHandler(), get_current_lanes(), get_target_lanes());
  // NERO_LC_DRIVABLE_PREV_WIDE=1 (mainlane-18, 2026-11-15, LC19): a lane change approved ON TOP of a running static
  // avoidance shift toward the change side keeps the previous module's widening of the current-lane-only elements. Its own
  // elements behind the target lanes' start are the current lane alone ([81349||81349]); combineDrivableAreaInfo matches
  // lanes by id AND bound ids, this module's are expanded copies, so static avoidance's [81349||124728] is never merged
  // (only its elements from the 2nd on are appended behind). Sim lc19s (m18d / m18g, 2 of 2): static avoidance had put the
  // robot 2.2 m left into 124728 / 149201 to pass a SUV standing where 93787's change zone begins; lane_change_left was
  // approved there, the robot was outside the drivable area, the path optimizer set a wall 0.8-1.2 m ahead for 2 cycles and
  // the velocity smoother kept its zero start: -4.2 m/s2 from 3.6 m/s to a stand. Here an own element that is one lane L,
  // contained in a previous-module element P whose lanes reach further toward the change side, takes P's lanes from L up to
  // P's outermost lane on that side (walked lane by lane through the left / right and adjacent neighbours; skipped if the
  // walk does not reach it). Lanes on the other side stay as they are. Unset = the car.
  {
    static const bool nero_prev_wide = [] {
      const char * v = std::getenv("NERO_LC_DRIVABLE_PREV_WIDE");
      return v != nullptr && std::atoi(v) > 0;
    }();
    if (nero_prev_wide && direction_ != Direction::NONE) {
      const auto & prev_lanes = prev_module_output_.drivable_area_info.drivable_lanes;
      const auto rh = getRouteHandler();
      const bool left = direction_ == Direction::LEFT;
      int widened = 0;
      std::string first;
      for (auto & d : drivable_lanes) {
        if (d.left_lane.id() != d.right_lane.id() || !d.middle_lanes.empty()) continue;
        const auto lid = d.left_lane.id();
        for (const auto & p : prev_lanes) {
          bool has = p.left_lane.id() == lid || p.right_lane.id() == lid;
          for (const auto & m : p.middle_lanes) has = has || m.id() == lid;
          if (!has) continue;
          const auto outer_id = left ? p.left_lane.id() : p.right_lane.id();
          if (outer_id == lid) break;
          // walk from L toward the change side until P's outermost lane on that side
          lanelet::ConstLanelets walk;
          lanelet::ConstLanelet cur = d.left_lane;
          bool reached = false;
          for (int k = 0; k < 6; ++k) {
            const auto nb = left ? rh->getLeftLanelet(cur, true, false) : rh->getRightLanelet(cur, true, false);
            if (!nb) break;
            cur = *nb;
            walk.push_back(cur);
            if (cur.id() == outer_id) {
              reached = true;
              break;
            }
          }
          if (!reached) break;
          for (size_t k = 0; k + 1 < walk.size(); ++k) d.middle_lanes.push_back(walk[k]);
          if (left) {
            d.left_lane = walk.back();  // L stays the right lane
          } else {
            d.right_lane = walk.back();  // L stays the left lane
          }
          if (widened++ == 0) first = std::to_string(lid) + "->" + std::to_string(outer_id);
          break;
        }
      }
      if (widened > 0 && nero_lc_debug_every("prev_wide", 1000)) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_DA_PREV] %d current-lane element(s) widened to the previous module's lanes (%s), %s change",
          widened, first.c_str(), left ? "left" : "right");
      }
    }
  }
  const auto shorten_lanes = utils::cutOverlappedLanes(output.path, drivable_lanes);
  const auto expanded_lanes = utils::expandLanelets(
    shorten_lanes, dp.drivable_area_left_bound_offset, dp.drivable_area_right_bound_offset,
    dp.drivable_area_types_to_skip);

  // for new architecture
  DrivableAreaInfo current_drivable_area_info;
  current_drivable_area_info.drivable_lanes = expanded_lanes;
  output.drivable_area_info = utils::combineDrivableAreaInfo(
    current_drivable_area_info, prev_module_output_.drivable_area_info);

  // NERO_LC_DRIVABLE_DEDUP=1 (lcfinish job 2026-10-27): combineDrivableLanes matches lanes by lanelet id AND bound ids;
  // this module's lanes are expanded copies (new bound ids), so nothing matches and the previous module's lanes after its
  // first one are appended behind ours: [93795|93828] [140954|140953] [140954|140954]. The left bound then runs along
  // 140953 and steps back to 140954's left edge, so past the end of the first lanelet pair the drivable area is the
  // current lane only; the path optimizer pulled the trajectory back toward it and the robot stopped for the next change
  // across the 93795 / 93828 line (sim o04, 10-26e #4-#7: lat -1.33, a car in 93795 passed at 0.24 m). Drop the appended
  // elements whose lanelets this module's own elements already hold; lanes beyond them stay. Upstream main the same.
  // Not while the change is held / stopping (the car's NERO hold, upstream's 'incoming rear object' stop): the robot then
  // stops on its merge path, and there the old bounds kept it nearer its own lane (sim c25: +0.30 m vs +0.51 m with the
  // dedupe, a car coming up beside it); that stays as on the car. Unset = the car.
  static const bool nero_dedup = [] {
    const char * v = std::getenv("NERO_LC_DRIVABLE_DEDUP");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (
    nero_dedup && !isStopState() &&
    output.drivable_area_info.drivable_lanes.size() > expanded_lanes.size()) {
    auto & combined = output.drivable_area_info.drivable_lanes;
    const auto own_end = combined.begin() + static_cast<std::ptrdiff_t>(expanded_lanes.size());
    std::unordered_set<lanelet::Id> own_ids;
    for (auto it = combined.begin(); it != own_end; ++it) {
      own_ids.insert(it->right_lane.id());
      own_ids.insert(it->left_lane.id());
      for (const auto & m : it->middle_lanes) own_ids.insert(m.id());
    }
    const auto covered = [&own_ids](const DrivableLanes & d) {
      return own_ids.count(d.right_lane.id()) > 0 && own_ids.count(d.left_lane.id()) > 0 &&
             std::all_of(d.middle_lanes.begin(), d.middle_lanes.end(), [&own_ids](const auto & m) {
               return own_ids.count(m.id()) > 0;
             });
    };
    combined.erase(std::remove_if(own_end, combined.end(), covered), combined.end());
  }

  // NERO_LC_DEBUG (log only, lcfinish job): which lanes the drivable area is built from (o04: past the end of 93828 the
  // bounds held 140954 only, the path optimizer pulled the robot back toward it)
  if (
    direction_ != Direction::NONE &&
    nero_lc_debug_tick(direction_ == Direction::LEFT ? "drivable_lanes_l" : "drivable_lanes_r")) {
    const auto ids = [](const lanelet::ConstLanelets & ls) {
      std::string s;
      for (const auto & l : ls) s += std::to_string(l.id()) + " ";
      return s;
    };
    const auto dl = [](const std::vector<DrivableLanes> & v) {
      std::string s;
      for (const auto & d : v) {
        s += "[" + std::to_string(d.right_lane.id()) + "|";
        for (const auto & m : d.middle_lanes) s += std::to_string(m.id()) + ",";
        s += "|" + std::to_string(d.left_lane.id()) + "] ";
      }
      return s;
    };
    RCLCPP_INFO(
      logger_, "[NERO_LC] drivable (%s): current %s target %s lc %s short %s prev %s out %s",
      direction_ == Direction::LEFT ? "left" : "right", ids(get_current_lanes()).c_str(),
      ids(get_target_lanes()).c_str(), dl(drivable_lanes).c_str(), dl(shorten_lanes).c_str(),
      dl(prev_module_output_.drivable_area_info.drivable_lanes).c_str(),
      dl(output.drivable_area_info.drivable_lanes).c_str());
  }
}

void NormalLaneChange::insert_stop_point(
  const lanelet::ConstLanelets & lanelets, PathWithLaneId & path, const bool is_waiting_approval)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (lanelets.empty()) {
    return;
  }

  const auto & route_handler = getRouteHandler();

  if (route_handler->getNumLaneToPreferredLane(lanelets.back()) == 0) {
    return;
  }

  const auto & current_lanes = get_current_lanes();
  const auto is_current_lane = lanelets.front().id() == current_lanes.front().id() &&
                               lanelets.back().id() == current_lanes.back().id();

  // if input is not current lane, we can just insert the points at terminal.
  if (!is_current_lane) {
    if (common_data_ptr_->transient_data.next_dist_buffer.min < calculation::eps) {
      return;
    }
    const auto arc_length_to_stop_pose = motion_utils::calcArcLength(path.points) -
                                         common_data_ptr_->transient_data.next_dist_buffer.min;
    set_stop_pose(
      nero_comfort_stop_arc(
        arc_length_to_stop_pose, path,
        motion_utils::calcArcLength(path.points) - common_data_ptr_->bpp_param_ptr->base_link2front),
      path, "next lc terminal");
    return;
  }

  insert_stop_point_on_current_lanes(path, is_waiting_approval);
}

void NormalLaneChange::insert_stop_point_on_current_lanes(
  PathWithLaneId & path, const bool is_waiting_approval)
{
  const auto & path_front_pose = path.points.front().point.pose;
  const auto & ego_pose = common_data_ptr_->get_ego_pose();
  const auto dist_from_path_front =
    motion_utils::calcSignedArcLength(path.points, path_front_pose.position, ego_pose.position);

  const auto & transient_data = common_data_ptr_->transient_data;
  const auto & lanes_ptr = common_data_ptr_->lanes_ptr;
  const auto & lc_param_ptr = common_data_ptr_->lc_param_ptr;

  const auto dist_to_terminal_start = transient_data.dist_to_terminal_start - nero_stop_offset();

  const auto & bpp_param_ptr = common_data_ptr_->bpp_param_ptr;
  const auto dist_to_terminal_stop_raw = std::invoke([&]() -> double {
    const auto & curr_lanes_poly = common_data_ptr_->lanes_polygon_ptr->current;
    // NERO_LC_FIX_13079: port of upstream #13079: ego counts as within its original lanes (the terminal stop then is
    // the last place the body still fits, not the terminal start) up to overhang_tolerance outside them (0.0 = as
    // before; it is 0.0 unless the switch is set and the launch sets lane_change.overhang_tolerance).
    if (!utils::isEgoWithinOriginalLane(
          curr_lanes_poly, getEgoPose(), *bpp_param_ptr,
          lane_change_parameters_->overhang_tolerance)) {
      return dist_from_path_front + dist_to_terminal_start;
    }

    if (
      terminal_lane_change_path_ && is_waiting_approval &&
      lc_param_ptr->terminal_path.stop_at_boundary) {
      return calculation::calc_dist_to_last_fit_width(common_data_ptr_, path);
    }

    const auto dist_to_last_fit_width = calculation::calc_dist_to_last_fit_width(
      lanes_ptr->current, path.points.front().point.pose, *bpp_param_ptr);

    return std::min(dist_from_path_front + dist_to_terminal_start, dist_to_last_fit_width);
  });

  const auto terminal_stop_reason = status_.is_valid_path ? "no safe path" : "no valid path";
  // NERO_LC_STOP_AT_TARGET=<m> (routelc job 2026-10-26): the terminal stop is never placed before the point <m> past
  // where the target lane begins (as long as that point is still before the latest lane-changing start). Before it,
  // where the window is short (KRS with both changes counted: the stop 5.5 m before 93732 begins; 93699), the robot
  // stood where no prepare from standstill (<= 3 m) reaches the target lane: no candidate for good. Unset = the car.
  const auto dist_to_terminal_stop_placed = std::invoke([&]() -> double {
    static const double at_target = [] {
      const char * v = std::getenv("NERO_LC_STOP_AT_TARGET");
      return v != nullptr ? std::atof(v) : -1.0;
    }();
    if (at_target < 0.0 || lanes_ptr->target_neighbor.empty()) {
      return dist_to_terminal_stop_raw;
    }
    const auto & front_lane = lanes_ptr->target_neighbor.front();
    if (front_lane.centerline2d().size() < 2) {
      return dist_to_terminal_stop_raw;
    }
    const auto target_front = utils::to_geom_msg_pose(front_lane.centerline2d().front(), front_lane);
    const double s_target_start = motion_utils::calcSignedArcLength(
      common_data_ptr_->current_lanes_path.points, path_front_pose.position, target_front.position);
    const double s_clamp = s_target_start + at_target;
    const double s_latest_start = dist_from_path_front + transient_data.dist_to_terminal_start;
    if (dist_to_terminal_stop_raw >= s_clamp || s_clamp > s_latest_start) {
      return dist_to_terminal_stop_raw;
    }
    if (nero_lc_debug_tick("stop_at_target")) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_STOP_AT_TARGET] terminal stop %.1f m ahead -> %.1f m (target lane begins %.1f m ahead)",
        dist_to_terminal_stop_raw - dist_from_path_front, s_clamp - dist_from_path_front,
        s_target_start - dist_from_path_front);
    }
    return s_clamp;
  });
  // NERO_LC_STOP_COMFORT a_reach (mainlc-13): the last change's latest stop the overrun borrow still reaches
  // mainlc-20: measured from the TRUE terminal start (this cycle's borrow taken back out). Why: y2_60f qp3 repeat 1209-031828: the
  // closer's return ended 0.67 m past the terminal start at 1.21 m/s, the borrow (1.17 m) had moved dist_to_terminal_start, the
  // latch put the stop at that moved reach 1.7 m ahead (0.5 m true) -> stood 2.48 m past it (borrow limit 1.5 m): no candidate,
  // stranded 29 s with the left lane free (Ahmed's U-turn remark). Without a borrow (or with the car's switches) nothing changes.
  const double nero_borrow_now = [&] {
    const auto it = nero_overrun_borrow().find(this);
    return it == nero_overrun_borrow().end() ? 0.0 : it->second;
  }();
  const double arc_reach =
    transient_data.next_dist_buffer.min < calculation::eps
      ? dist_from_path_front + transient_data.dist_to_terminal_start - nero_borrow_now +
          lane_change_parameters_->lane_change_finish_judge_buffer - 0.8
      : std::numeric_limits<double>::infinity();
  if (nero_borrow_now > 0.0 && std::isfinite(arc_reach) && nero_lc_debug_tick("comfort_reach_unborrowed")) {
    const double s_e = motion_utils::calcSignedArcLength(path.points, path.points.front().point.pose.position, getEgoPosition());
    RCLCPP_INFO(
      logger_, "[NERO_LC_STOP_COMFORT] reach from the true terminal start: %.1f m ahead (this cycle's borrow %.2f m taken out)",
      arc_reach - s_e, nero_borrow_now);
  }
  // NERO_LC_SIGHT_PEEK_ROOM: the room the peek needs is kept before the waiting stop (decided in the held lean, last cycle)
  double placed_pr = dist_to_terminal_stop_placed;
  if (nero_peek_room_param().room > 0.0) {
    const auto it = nero_peek_room_map().find(this);
    if (
      it != nero_peek_room_map().end() && it->second.want &&
      std::chrono::steady_clock::now() - it->second.last < std::chrono::milliseconds(300)) {
      const double v = std::abs(common_data_ptr_->get_ego_speed());
      const double s_new = dist_to_terminal_stop_placed - nero_peek_room_param().room;
      if (s_new - dist_from_path_front > 0.5 * v * v / 0.8) {
        placed_pr = s_new;
        if (nero_lc_debug_every("peek_room_stop", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_SIGHT_PEEK_ROOM] waiting stop held %.1f m ahead (the change's own stop %.1f m ahead)",
            s_new - dist_from_path_front, dist_to_terminal_stop_placed - dist_from_path_front);
        }
      }
    }
  }
  const auto dist_to_terminal_stop = nero_comfort_stop_arc(
    placed_pr, path,
    dist_from_path_front + transient_data.dist_to_terminal_end - bpp_param_ptr->base_link2front, true, arc_reach);
  if (
    filtered_objects_.current_lane.empty() ||
    !lane_change_parameters_->enable_stopped_vehicle_buffer) {
    set_stop_pose(dist_to_terminal_stop, path, terminal_stop_reason);
    return;
  }

  const auto & center_line = common_data_ptr_->current_lanes_path.points;
  const auto dist_to_target_lane_start = std::invoke([&]() -> double {
    const auto & front_lane = lanes_ptr->target_neighbor.front();
    const auto target_front =
      utils::to_geom_msg_pose(front_lane.centerline2d().front(), front_lane);
    return motion_utils::calcSignedArcLength(
      center_line, path_front_pose.position, target_front.position);
  });

  const auto arc_length_to_current_obj = utils::lane_change::get_min_dist_to_current_lanes_obj(
    common_data_ptr_, filtered_objects_, dist_to_target_lane_start, path);

  // margin with leading vehicle
  // consider rss distance when the LC need to avoid obstacles
  const auto rss_dist = calcRssDistance(
    0.0, lc_param_ptr->trajectory.min_lane_changing_velocity,
    lc_param_ptr->safety.rss_params_for_parked);

  const auto stop_margin = transient_data.lane_changing_length.min +
                           lc_param_ptr->backward_length_buffer_for_blocking_object + rss_dist +
                           bpp_param_ptr->base_link2front;
  const auto stop_arc_length_behind_obj = arc_length_to_current_obj - stop_margin;
  // NERO_LC_STOP_COMFORT also for the module's waiting place behind a car ahead in the current lane (room to pull out
  // behind it; the car itself is obstacle_stop's / obstacle_cruise's): never past 2 m behind that car (sim o37: this
  // stop appeared 2.4 m ahead at 10.9 km/h behind 1f9640 at 2-3 m/s -> -2.68)
  const double obj_hard_end = std::min(
    dist_from_path_front + transient_data.dist_to_terminal_end - bpp_param_ptr->base_link2front,
    arc_length_to_current_obj - bpp_param_ptr->base_link2front - 2.0);
  const auto comfort_obj = [&](const double arc) { return nero_comfort_stop_arc(arc, path, obj_hard_end); };

  if (stop_arc_length_behind_obj < dist_to_target_lane_start) {
    set_stop_pose(comfort_obj(dist_to_target_lane_start), path, "maintain distance to front object");
    return;
  }

  if (stop_arc_length_behind_obj > dist_to_terminal_stop) {
    set_stop_pose(dist_to_terminal_stop, path, terminal_stop_reason);
    return;
  }

  //  If the target lane in the lane change section is blocked by a stationary obstacle, there
  //  is no reason for stopping with a lane change margin. Instead, stop right behind the
  //  obstacle.
  //  ----------------------------------------------------------
  //                            [obj]>
  //  ----------------------------------------------------------
  //    [ego]>          | <--- stop margin --->  [obj]>
  //  ----------------------------------------------------------
  const auto has_blocking_target_lane_obj = utils::lane_change::has_blocking_target_object(
    filtered_objects_.target_lane_leading, stop_arc_length_behind_obj, path);

  if (has_blocking_target_lane_obj || stop_arc_length_behind_obj <= 0.0) {
    set_stop_pose(dist_to_terminal_stop, path, terminal_stop_reason);
    return;
  }

  set_stop_pose(comfort_obj(stop_arc_length_behind_obj), path, "maintain distance to front object");
}

PathWithLaneId NormalLaneChange::getReferencePath() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  lanelet::ConstLanelet closest_lanelet;
  if (!lanelet::utils::query::getClosestLanelet(
        get_target_lanes(), getEgoPose(), &closest_lanelet)) {
    return prev_module_output_.reference_path;
  }
  auto reference_path = utils::getCenterLinePathFromLanelet(closest_lanelet, planner_data_);
  if (reference_path.points.empty()) {
    return prev_module_output_.reference_path;
  }
  return reference_path;
}

std::optional<PathWithLaneId> NormalLaneChange::extendPath()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto path = status_.lane_change_path.path;

  auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  const auto & transient_data = common_data_ptr_->transient_data;

  const auto forward_path_length = getCommonParam().forward_path_length;

  if (
    (transient_data.target_lane_length - transient_data.target_lanes_ego_arc.length) >
    forward_path_length) {
    return std::nullopt;
  }
  const auto dist_to_end_of_path =
    lanelet::utils::getArcCoordinates(target_lanes, path.points.back().point.pose).length;

  if (common_data_ptr_->lanes_ptr->target_lane_in_goal_section) {
    const auto goal_pose = getRouteHandler()->getGoalPose();

    const auto dist_to_goal = lanelet::utils::getArcCoordinates(target_lanes, goal_pose).length;

    return getRouteHandler()->getCenterLinePath(target_lanes, dist_to_end_of_path, dist_to_goal);
  }

  lanelet::ConstLanelet next_lane;
  if (!getRouteHandler()->getNextLaneletWithinRoute(target_lanes.back(), &next_lane)) {
    return getRouteHandler()->getCenterLinePath(
      target_lanes, dist_to_end_of_path, transient_data.target_lane_length);
  }

  target_lanes.push_back(next_lane);

  const auto target_pose = std::invoke([&]() {
    const auto is_goal_in_next_lane = getRouteHandler()->isInGoalRouteSection(next_lane);
    if (is_goal_in_next_lane) {
      return getRouteHandler()->getGoalPose();
    }

    return utils::to_geom_msg_pose(next_lane.centerline2d().back(), next_lane);
  });

  const auto dist_to_target_pose =
    lanelet::utils::getArcCoordinates(target_lanes, target_pose).length;

  return getRouteHandler()->getCenterLinePath(
    target_lanes, dist_to_end_of_path, dist_to_target_pose);
}

void NormalLaneChange::resetParameters()
{
  is_abort_path_approved_ = false;
  is_abort_approval_requested_ = false;
  current_lane_change_state_ = LaneChangeStates::Normal;
  abort_path_ = nullptr;
  if (nero_abort_rebase_cfg().on) nero_abort_rebase_states().erase(this);  // NERO_BPP_ABORT_KEEP_SOA bit 4
  if (const auto it = nero_closer_states().find(this); it != nero_closer_states().end()) {
    it->second.bypass_path = nullptr;
    it->second.id0.clear();
  }
  status_ = LaneChangeStatus();
  unsafe_hysteresis_count_ = 0;
  lane_change_debug_.reset();

  RCLCPP_DEBUG(logger_, "reset all flags and debug information.");
}

TurnSignalInfo NormalLaneChange::updateOutputTurnSignal() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & current_lanes = get_current_lanes();
  const auto & shift_line = status_.lane_change_path.info.shift_line;
  const auto & shift_path = status_.lane_change_path.shifted_path;
  const auto current_shift_length = common_data_ptr_->transient_data.current_lanes_ego_arc.distance;
  constexpr bool is_driving_forward = true;
  // The getBehaviorTurnSignalInfo method expects the shifted line to be generated off of the ego's
  // current lane, lane change is different, so we set this flag to false.
  constexpr bool egos_lane_is_shifted = false;
  constexpr bool is_pull_out = false;
  constexpr bool is_lane_change = true;

  const auto [new_signal, is_ignore] = planner_data_->getBehaviorTurnSignalInfo(
    shift_path, shift_line, current_lanes, current_shift_length, is_driving_forward,
    egos_lane_is_shifted, is_pull_out, is_lane_change);
  return new_signal;
}

lanelet::ConstLanelets NormalLaneChange::get_lane_change_lanes(
  const lanelet::ConstLanelets & current_lanes) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (current_lanes.empty()) {
    return {};
  }
  // Get lane change lanes
  const auto & route_handler = getRouteHandler();

  const auto lane_change_lane =
    utils::lane_change::get_lane_change_target_lane(common_data_ptr_, current_lanes);

  if (!lane_change_lane) {
    return {};
  }

  const auto forward_length = std::invoke([&]() {
    const auto front_pose =
      utils::to_geom_msg_pose(lane_change_lane->centerline().front(), *lane_change_lane);
    const auto signed_distance = utils::getSignedDistance(front_pose, getEgoPose(), current_lanes);
    const auto forward_path_length = planner_data_->parameters.forward_path_length;
    return forward_path_length + std::max(signed_distance, 0.0);
  });

  return route_handler->getLaneletSequence(
    lane_change_lane.value(), getEgoPose(), 0.0, forward_length);
}

bool NormalLaneChange::hasFinishedLaneChange() const
{
  const auto & current_pose = getEgoPose();
  const auto & lane_change_end = status_.lane_change_path.info.shift_line.end;
  const auto & target_lanes = get_target_lanes();
  const double dist_to_lane_change_end =
    utils::getSignedDistance(current_pose, lane_change_end, target_lanes);

  const auto finish_judge_buffer = std::invoke([&]() {
    const double ego_velocity = getEgoVelocity();
    // If ego velocity is low, relax finish judge buffer
    if (std::abs(ego_velocity) < 1.0) {
      return 0.0;
    }
    return lane_change_parameters_->lane_change_finish_judge_buffer;
  });

  const auto has_passed_end_pose = dist_to_lane_change_end + finish_judge_buffer < 0.0;

  lane_change_debug_.distance_to_lane_change_finished =
    dist_to_lane_change_end + finish_judge_buffer;

  if (has_passed_end_pose) {
    const auto & lanes_polygon = common_data_ptr_->lanes_polygon_ptr->target;
    return !boost::geometry::disjoint(
      lanes_polygon,
      lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(current_pose.position)));
  }

  // NERO_LC_CONT_FINISH=<lateral m>,<yaw deg> (streamjoin2, 2026-10-27): a change made from the waiting place with a
  // further change in the same direction due finishes once ego is within these of the target lane's centre line (instead
  // of th_finish_judge_lateral_diff / _yaw_diff, 0.1 m / 1 deg): the next change's module starts while ego is still
  // settling, and its own checks decide (10-26e #28 / #29: the operator's second change came straight out of the first,
  // 41986 s 30-31.6; sim c28: the second change's module started 0.7 s / ~2 m after the robot was within 0.3 m).
  // Unset = the car.
  static const std::pair<double, double> cont_finish = [] {
    const char * v = std::getenv("NERO_LC_CONT_FINISH");
    double lat = -1.0;
    double yaw_deg = -1.0;
    if (v != nullptr && std::sscanf(v, "%lf,%lf", &lat, &yaw_deg) != 2) {
      lat = yaw_deg = -1.0;
    }
    return std::make_pair(lat, yaw_deg);
  }();
  const bool cont_relaxed = cont_finish.first > 0.0 && nero_stand_start() && nero_two_or_more_due();
  const double th_yaw = cont_relaxed ? std::max(lane_change_parameters_->th_finish_judge_yaw_diff,
                                                autoware_utils::deg2rad(cont_finish.second))
                                     : lane_change_parameters_->th_finish_judge_yaw_diff;
  const double th_lat = cont_relaxed
                          ? std::max(lane_change_parameters_->th_finish_judge_lateral_diff, cont_finish.first)
                          : lane_change_parameters_->th_finish_judge_lateral_diff;

  const auto yaw_deviation_to_centerline =
    utils::lane_change::calc_angle_to_lanelet_segment(target_lanes, current_pose);

  if (yaw_deviation_to_centerline > th_yaw) {
    return false;
  }

  const auto & arc_length = common_data_ptr_->transient_data.target_lanes_ego_arc;
  const auto reach_target_lane = std::abs(arc_length.distance) < th_lat;

  lane_change_debug_.distance_to_lane_change_finished = arc_length.distance;

  return reach_target_lane;
}

bool NormalLaneChange::isAbleToReturnCurrentLane() const
{
  if (status_.lane_change_path.path.points.size() < 2) {
    lane_change_debug_.is_able_to_return_to_current_lane = false;
    return false;
  }

  const auto & curr_lanes_poly = common_data_ptr_->lanes_polygon_ptr->current;
  if (!utils::isEgoWithinOriginalLane(
        curr_lanes_poly, getEgoPose(), planner_data_->parameters,
        lane_change_parameters_->cancel.overhang_tolerance)) {
    lane_change_debug_.is_able_to_return_to_current_lane = false;
    return false;
  }

  if (common_data_ptr_->transient_data.in_turn_direction_lane) {
    return true;
  }

  const auto nearest_idx = nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
    status_.lane_change_path.path.points, getEgoPose(),
    planner_data_->parameters.ego_nearest_dist_threshold,
    planner_data_->parameters.ego_nearest_yaw_threshold);

  const double ego_velocity =
    std::max(getEgoVelocity(), lane_change_parameters_->trajectory.min_lane_changing_velocity);
  const double estimated_travel_dist = ego_velocity * lane_change_parameters_->cancel.delta_time;

  double dist = 0.0;
  for (size_t idx = nearest_idx; idx < status_.lane_change_path.path.points.size() - 1; ++idx) {
    dist += calcSignedArcLength(status_.lane_change_path.path.points, idx, idx + 1);
    if (dist > estimated_travel_dist) {
      const auto & estimated_pose = status_.lane_change_path.path.points.at(idx + 1).point.pose;
      auto is_ego_within_original_lane = utils::isEgoWithinOriginalLane(
        curr_lanes_poly, estimated_pose, planner_data_->parameters,
        lane_change_parameters_->cancel.overhang_tolerance);
      lane_change_debug_.is_able_to_return_to_current_lane = is_ego_within_original_lane;
      return is_ego_within_original_lane;
    }
  }

  lane_change_debug_.is_able_to_return_to_current_lane = true;
  return true;
}

bool NormalLaneChange::is_near_terminal() const
{
  if (!common_data_ptr_ || !common_data_ptr_->is_data_available()) {
    return true;
  }

  // TODO(Azu) fully change to transient data
  const auto & lc_param_ptr = common_data_ptr_->lc_param_ptr;
  const auto backward_buffer = calculation::calc_stopping_distance(lc_param_ptr);

  const auto current_min_dist_buffer = common_data_ptr_->transient_data.current_dist_buffer.min;
  const auto min_lc_dist_with_buffer = backward_buffer + current_min_dist_buffer;

  return common_data_ptr_->transient_data.dist_to_terminal_end < min_lc_dist_with_buffer;
}

bool NormalLaneChange::isEgoOnPreparePhase() const
{
  const auto & start_position = status_.lane_change_path.info.shift_line.start.position;
  const auto & path_points = status_.lane_change_path.path.points;
  return calcSignedArcLength(path_points, start_position, getEgoPosition()) < 0.0;
}

bool NormalLaneChange::isAbleToStopSafely() const
{
  if (status_.lane_change_path.path.points.size() < 2) {
    return false;
  }

  const auto nearest_idx = nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
    status_.lane_change_path.path.points, getEgoPose(),
    planner_data_->parameters.ego_nearest_dist_threshold,
    planner_data_->parameters.ego_nearest_yaw_threshold);

  const auto current_velocity = getEgoVelocity();
  const auto stop_dist =
    -(current_velocity * current_velocity / (2.0 * planner_data_->parameters.min_acc));

  const auto & curr_lanes_poly = common_data_ptr_->lanes_polygon_ptr->current;
  double dist = 0.0;
  for (size_t idx = nearest_idx; idx < status_.lane_change_path.path.points.size() - 1; ++idx) {
    dist += calcSignedArcLength(status_.lane_change_path.path.points, idx, idx + 1);
    if (dist > stop_dist) {
      const auto & estimated_pose = status_.lane_change_path.path.points.at(idx + 1).point.pose;
      return utils::isEgoWithinOriginalLane(
        curr_lanes_poly, estimated_pose, planner_data_->parameters);
    }
  }
  return true;
}

bool NormalLaneChange::hasFinishedAbort() const
{
  if (!abort_path_) {
    return true;
  }

  const auto distance_to_finish = calcSignedArcLength(
    abort_path_->path.points, getEgoPosition(), abort_path_->info.shift_line.end.position);
  lane_change_debug_.distance_to_abort_finished = distance_to_finish;

  auto has_finished_abort = distance_to_finish < 0.0;
  // NERO_LC_STOP_COMFORT 5th field tail (la20, see nero_reach_tail): a closer's return that stops at the last change's reach before
  // its own end is finished when the robot stands at that stop with its footprint inside the current lanes
  if (!has_finished_abort && nero_reach_tail().tail > 0.0 && current_lane_change_state_ == LaneChangeStates::Abort) {
    const auto rit = nero_reach_stops().find(this);
    if (
      rit != nero_reach_stops().end() && rit->second.path == abort_path_.get() && nero_steady_s() - rit->second.t < 1.0 &&
      std::abs(getEgoVelocity()) < 0.1 &&
      autoware_utils::calc_distance2d(getEgoPosition(), rit->second.p) < 1.0 + rit->second.aim) {  // la21: + what it aimed short
      const auto & curr_lanes_poly = common_data_ptr_->lanes_polygon_ptr->current;
      has_finished_abort =
        !curr_lanes_poly.empty() && utils::isEgoWithinOriginalLane(curr_lanes_poly, getEgoPose(), planner_data_->parameters, 0.0);
      if (nero_lc_debug_every(has_finished_abort ? "abort_closer_reach_stand" : "abort_closer_reach_stand_no", 1000)) {
        RCLCPP_INFO(
          logger_,
          "[NERO_LC_STOP_COMFORT] closer return, tail: the robot stands %.2f m from its reach stop, %.1f m before the return's end "
          "(%.2f m of its offset was left at the stop): %s",
          autoware_utils::calc_distance2d(getEgoPosition(), rit->second.p), distance_to_finish, rit->second.off,
          has_finished_abort ? "footprint inside the current lanes, the abort is finished"
                             : "footprint not inside the current lanes, the abort goes on");
      }
    }
  }
  if (has_finished_abort && nero_abort_smooth().on && current_lane_change_state_ == LaneChangeStates::Abort) {
    nero_abort_end_s() = nero_steady_s();  // NERO_LC_ABORT_SMOOTH settle
  }

  return has_finished_abort;
}

bool NormalLaneChange::isAbortState() const
{
  if (!lane_change_parameters_->cancel.enable_on_lane_changing_phase) {
    return false;
  }

  if (current_lane_change_state_ != LaneChangeStates::Abort) {
    return false;
  }

  return abort_path_ != nullptr;
}

lane_change::TargetObjects NormalLaneChange::get_target_objects(
  const FilteredLanesObjects & filtered_objects,
  [[maybe_unused]] const lanelet::ConstLanelets & current_lanes) const
{
  ExtendedPredictedObjects leading_objects = filtered_objects.target_lane_leading.moving;
  auto insert_leading_objects = [&](const auto & objects) {
    ranges::actions::insert(leading_objects, leading_objects.end(), objects);
  };

  insert_leading_objects(filtered_objects.target_lane_leading.stopped);
  insert_leading_objects(filtered_objects.target_lane_leading.stopped_at_bound);
  const auto chk_obj_in_curr_lanes =
    lane_change_parameters_->safety.collision_check.check_current_lane;
  if (chk_obj_in_curr_lanes || common_data_ptr_->transient_data.is_ego_stuck) {
    insert_leading_objects(filtered_objects.current_lane);
  }

  const auto chk_obj_in_other_lanes =
    lane_change_parameters_->safety.collision_check.check_other_lanes;
  if (chk_obj_in_other_lanes) {
    insert_leading_objects(filtered_objects.others);
  }

  // NERO_LC_TRAILING_LIKELY=<c> (lcfinish job 2026-10-27): for the change's safety check (approval, the approved path's
  // re-check -> hold / cancel / 'incoming rear object' stop), a car behind ego whose body is not in the target lanes (nor
  // in the lanes leading into them) counts only through a predicted path of confidence >= <c> that enters the target
  // lanes. Upstream counts any predicted path (use_all_predicted_paths): map_based_prediction gives every car going
  // straight a left and a right change at 0.188 (lane keeping 0.625), so the cars queued behind the robot in the lane it
  // was leaving became target-lane trailing cars once the robot was half its width aside; they pulled away as it left
  // their way and the change was held / cancelled / stopped half-way (sims c02 / o04, 10-26 #2 / 10-26e #4-#7: the robot
  // stood 0.9 m off its lane's centre or across the 140953 / 140952 line while they passed at 0.65-0.81 m). A car that
  // really pulls over gets its change at ~0.77, and its body is in the target lane after ~0.5 m sideways. The hug
  // (NERO_LC_INCH*), the keep-right gate and the yield cap keep the full list. Unset = upstream (the car).
  static const double nero_trailing_likely = [] {
    const char * v = std::getenv("NERO_LC_TRAILING_LIKELY");
    return v != nullptr ? std::atof(v) : -1.0;
  }();
  if (nero_trailing_likely > 0.0) {
    const auto & lp = *common_data_ptr_->lanes_polygon_ptr;
    ExtendedPredictedObjects trailing;
    trailing.reserve(filtered_objects.target_lane_trailing.size());
    for (const auto & o : filtered_objects.target_lane_trailing) {
      const bool body_in = !boost::geometry::disjoint(o.initial_polygon, lp.target) ||
                           std::any_of(lp.preceding_target.begin(), lp.preceding_target.end(), [&](const auto & poly) {
                             return !boost::geometry::disjoint(o.initial_polygon, poly);
                           });
      const bool likely = std::any_of(o.predicted_paths.begin(), o.predicted_paths.end(), [&](const auto & pp) {
        if (pp.confidence < nero_trailing_likely) return false;
        autoware_utils::LineString2d ls;
        ls.reserve(pp.path.size());
        for (const auto & pt : pp.path) ls.push_back(autoware_utils::from_msg(pt.pose.position).to_2d());
        return !boost::geometry::disjoint(ls, lp.target);
      });
      if (body_in || likely) trailing.push_back(o);
    }
    return {leading_objects, trailing};
  }

  return {leading_objects, filtered_objects.target_lane_trailing};
}

FilteredLanesObjects NormalLaneChange::filter_objects() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  auto objects = *planner_data_->dynamic_object;
  utils::path_safety_checker::filterObjectsByClass(
    objects, lane_change_parameters_->safety.target_object_types);

  if (objects.objects.empty()) {
    return {};
  }

  filterOncomingObjects(objects);

  if (objects.objects.empty()) {
    return {};
  }

  if (!common_data_ptr_->is_lanes_available()) {
    return {};
  }

  const auto & current_pose = common_data_ptr_->get_ego_pose();
  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;

  const auto & current_lanes_ref_path = common_data_ptr_->current_lanes_path;

  const auto & lanes_polygon = *common_data_ptr_->lanes_polygon_ptr;
  const auto dist_ego_to_current_lanes_center =
    lanelet::utils::getLateralDistanceToClosestLanelet(current_lanes, current_pose);

  FilteredLanesObjects filtered_objects;
  const auto reserve_size = objects.objects.size();
  filtered_objects.current_lane.reserve(reserve_size);
  auto & target_lane_leading = filtered_objects.target_lane_leading;
  target_lane_leading.stopped.reserve(reserve_size);
  target_lane_leading.moving.reserve(reserve_size);
  target_lane_leading.stopped_at_bound.reserve(reserve_size);
  filtered_objects.target_lane_trailing.reserve(reserve_size);
  filtered_objects.others.reserve(reserve_size);

  for (const auto & object : objects.objects) {
    auto ext_object = utils::lane_change::transform(object, *lane_change_parameters_);
    const auto & ext_obj_pose = ext_object.initial_pose;
    ext_object.dist_from_ego = nero_mu::calcSignedArcLength(
      current_lanes_ref_path.points, current_pose.position, ext_obj_pose.position);

    const auto is_before_terminal =
      utils::lane_change::is_before_terminal(common_data_ptr_, current_lanes_ref_path, ext_object);

    // NERO_LC_FIX_11342=1: port of upstream #11342: an object is ahead of ego only when its whole extent along the
    // current lanes is ahead of ego's front (before: when its front is ahead of ego's front), and an object whose extent
    // overlaps ego's (beside ego, stopped or not) in the target lanes is a trailing target. Unset = the car.
    bool ahead_of_ego = false;
    bool overlapping_with_ego = false;
    if (utils::lane_change::nero_lc_fix_11342()) {
      const auto ego_object_proximity = utils::lane_change::calc_ego_object_proximity(
        common_data_ptr_, current_lanes_ref_path, ext_object);
      ahead_of_ego = ego_object_proximity.is_ahead_of_ego;
      overlapping_with_ego = ego_object_proximity.is_overlapping();
    } else {
      ahead_of_ego =
        utils::lane_change::is_ahead_of_ego(common_data_ptr_, current_lanes_ref_path, ext_object);
    }

    if (utils::lane_change::filter_target_lane_objects(
          common_data_ptr_, ext_object, dist_ego_to_current_lanes_center, ahead_of_ego,
          is_before_terminal, target_lane_leading, filtered_objects.target_lane_trailing,
          overlapping_with_ego)) {
      continue;
    }

    if (
      ahead_of_ego && is_before_terminal &&
      !boost::geometry::disjoint(ext_object.initial_polygon, lanes_polygon.current)) {
      // check only the objects that are in front of the ego vehicle
      filtered_objects.current_lane.push_back(ext_object);
      continue;
    }

    filtered_objects.others.push_back(ext_object);
  }

  const auto dist_comparator = [](const auto & obj1, const auto & obj2) {
    return obj1.dist_from_ego < obj2.dist_from_ego;
  };

  // There are no use cases for other lane objects yet, so to save some computation time, we dont
  // have to sort them.
  ranges::sort(filtered_objects.current_lane, dist_comparator);
  ranges::sort(target_lane_leading.stopped_at_bound, dist_comparator);
  ranges::sort(target_lane_leading.stopped, dist_comparator);
  ranges::sort(target_lane_leading.moving, dist_comparator);
  // NERO_LC_FIX_10866=1: port of upstream #10866: a strict weak order for the trailing objects (farthest behind first:
  // obj2 < obj1); `!dist_comparator` is not one (true for equal distances: UB in std::sort, a rare node crash).
  // Unset = the car.
  static const bool fix_10866 = [] {
    const char * v = std::getenv("NERO_LC_FIX_10866");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (fix_10866) {
    ranges::sort(filtered_objects.target_lane_trailing, [](const auto & obj1, const auto & obj2) {
      return obj2.dist_from_ego < obj1.dist_from_ego;
    });
  } else {
    ranges::sort(filtered_objects.target_lane_trailing, [&](const auto & obj1, const auto & obj2) {
      return !dist_comparator(obj1, obj2);
    });
  }

  lane_change_debug_.filtered_objects = filtered_objects;

  return filtered_objects;
}

void NormalLaneChange::filterOncomingObjects(PredictedObjects & objects) const
{
  const auto & current_pose = getEgoPose();

  const auto is_same_direction = [&](const PredictedObject & object) {
    const auto & object_pose = object.kinematics.initial_pose_with_covariance.pose;
    return !utils::path_safety_checker::isTargetObjectOncoming(
      current_pose, object_pose,
      common_data_ptr_->lc_param_ptr->safety.collision_check.th_incoming_object_yaw);
  };

  //  Perception noise could make stationary objects seem opposite the ego vehicle; check the
  //  velocity to prevent this.
  const auto is_stopped_object = [](const auto & object) -> bool {
    constexpr double min_vel_th = -0.5;
    constexpr double max_vel_th = 0.5;
    return velocity_filter(
      object.kinematics.initial_twist_with_covariance.twist, min_vel_th, max_vel_th);
  };

  utils::path_safety_checker::filterObjects(objects, [&](const PredictedObject & object) {
    const auto same_direction = is_same_direction(object);
    if (same_direction) {
      return true;
    }

    return is_stopped_object(object);
  });
}

// NERO_LC_LEAD_FOLLOW=<reach_s> (lcuturnl 2026-11-30, QUEUE LCUTURNL-1130; 29 Nov 19:37 the last U-turn home: joining the U-turn queue).
// Upstream plans every candidate up to the path's speed (5.56 m/s) and, away from the lane end, only with the max acceleration, so a
// target-lane car ahead that stands or crawls inside the prediction's reach makes every change "unsafe": predicted at speed into it
// (sim left a4k 1130-171245 31.2 s: the approved change aborted, `approved path unsafe (abort rss) ... d9b8a7 (the standing queue's tail
// 55 m ahead) front rss 12.8 gap 9.2`), or an approved change accelerates into the gap behind it and aborts (2 m/s queue 1130-172624
// 83-86 s: v 2.72 -> 3.43 behind d71037 at 2.0 m/s, gap 9.1 -> 6.5). With the switch the slowest target-lane vehicle ahead (stopped or
// moving, not one stopped at the lane bound) within max(ego, path speed) x reach_s + 10 m that is slower than the path speed by
// >= 0.3 m/s caps the candidates' speed at max(its speed, min_lane_changing_velocity): the prepare phase slows to it (one sampled
// acceleration, as before; the long prepare durations too while ego is faster than the cap), the lane-changing phase keeps it, the path's points up to the change's end carry it. Only ever slower;
// every candidate keeps the full safety check, which now judges the speed the robot will really drive. Unset = the car.
double NormalLaneChange::nero_lead_follow_cap(const double path_velocity, const double current_velocity) const
{
  static const double reach_s = [] {
    const char * e = std::getenv("NERO_LC_LEAD_FOLLOW");
    return e != nullptr ? std::atof(e) : -1.0;
  }();
  calculation::nero_lead_cap() = -1.0;
  if (reach_s <= 0.0) return path_velocity;
  const double reach = std::max(std::max(0.0, current_velocity), path_velocity) * reach_s + 10.0;
  const ExtendedPredictedObject * who = nullptr;
  double v_min = std::numeric_limits<double>::max();
  const auto take = [&](const ExtendedPredictedObjects & objs) {
    for (const auto & o : objs) {
      if (o.dist_from_ego < 0.0 || o.dist_from_ego > reach) continue;
      double v_o = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
      // NERO_LC_LEAD_BRAKE: a braking leader is planned behind as standing at its predicted stand (when that is within reach)
      const double stop_d =
        (nero_lead_brake_cfg().on || nero_lead_queue_on()) ? nero_lead_brake_stop_from_ego(autoware_utils::to_hex_string(o.uuid))
                                                            : -1.0;
      if (stop_d >= 0.0 && stop_d <= reach) v_o = 0.0;
      if (v_o < v_min) {
        v_min = v_o;
        who = &o;
      }
    }
  };
  take(filtered_objects_.target_lane_leading.stopped);
  take(filtered_objects_.target_lane_leading.moving);
  if (who == nullptr || v_min > path_velocity - 0.3) return path_velocity;
  const double cap = std::max(v_min, lane_change_parameters_->trajectory.min_lane_changing_velocity);
  if (cap >= path_velocity) return path_velocity;
  calculation::nero_lead_cap() = cap;
  if (nero_lc_debug_every("lead_follow", 1000)) {
    RCLCPP_INFO(
      logger_, "[NERO_LC_LEAD_FOLLOW] %s %.1f m ahead in the target lane at %.2f m/s (reach %.1f m): candidates capped %.2f -> %.2f m/s (ego %.2f)",
      autoware_utils::to_hex_string(who->uuid).substr(0, 6).c_str(), who->dist_from_ego, v_min, reach, path_velocity, cap,
      current_velocity);
  }
  return cap;
}

std::vector<LaneChangePhaseMetrics> NormalLaneChange::get_prepare_metrics() const
{
  const auto & current_lanes = common_data_ptr_->lanes_ptr->current;
  const auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  const auto current_velocity = getEgoVelocity();
  // set speed limit to be current path velocity;
  double max_path_velocity = common_data_ptr_->transient_data.current_path_velocity;
  max_path_velocity = nero_lead_follow_cap(max_path_velocity, current_velocity);  // NERO_LC_LEAD_FOLLOW (unset: unchanged)

  const auto dist_to_target_start =
    calculation::calc_ego_dist_to_lanes_start(common_data_ptr_, current_lanes, target_lanes);
  const double max_prepare_length = common_data_ptr_->transient_data.dist_to_terminal_start;
  // NERO_LC_GAP_AHEAD_PREP v8: a target-lane vehicle behind (within 40 m) faster than ego by >= 1 m/s -> the long prepares are sampled too
  {
    static const bool gp_on = std::getenv("NERO_LC_GAP_AHEAD_PREP") != nullptr;
    bool coming = false;
    if (gp_on) {
      const double v_e = std::max(0.0, current_velocity);
      for (const auto & o : filtered_objects_.target_lane_trailing) {
        const double v_o = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
        if (v_o >= v_e + 1.0 && o.dist_from_ego > -40.0) {
          coming = true;
          break;
        }
      }
    }
    calculation::nero_prep_long() = coming;
  }
  // NERO_LC_LEAD_FOLLOW: while ego is faster than the leader cap the long prepare durations are sampled too (NERO_LC_GAP_AHEAD_PREP's
  // v8 hook), so the slowing happens in the prepare phase at <= min_longitudinal_acc: the lane-changing segment is capped flat at its
  // terminal speed (construct_candidate_path), and a 0.5 s prepare asked for the cap ~2 m ahead (sim left b 1130-174956 37.1-37.7 s:
  // -2.67..-3.58 m/s2 with a lane-changing phase slowing to the cap; that phase now keeps its speed as upstream)
  if (calculation::nero_lead_cap() >= 0.0 && current_velocity > calculation::nero_lead_cap() + 0.3) {
    calculation::nero_prep_long() = true;
  }
  auto nero_metrics = calculation::calc_prepare_phase_metrics(
    common_data_ptr_, current_velocity, max_path_velocity, dist_to_target_start,
    max_prepare_length);
  // NERO_LC_SIGNALLED_PREPARE=1 (streamjoin job 2026-10-27): upstream shortens the prepare phase by the time the blinker
  // has been on (calc_actual_prepare_duration: max_prepare_duration - signal time, at least min_prepare_duration), but near
  // the lane end samples max_prepare_duration .. 0 and takes the smoothest = the longest. For a change made from the
  // waiting place with two or more changes due (NERO_LC_MULTI_STAND_PREPARE's flag: the blinker has been on through the
  // wait) and for a change that continues one in the same direction (the blinker stayed on), only prepare durations up to
  // min_prepare_duration are kept (if any are left). Sim c28: change 1 steered 4.4 s after the robot moved (the operator
  // 1.2 s), change 2 ran 3-4 s straight after change 1 (the operator: straight out of change 1). Unset = the car.
  {
    if (nero_signalled_prepare() && (nero_stand_start() || nero_continues_change())) {
      const double cap = lane_change_parameters_->trajectory.min_prepare_duration + 1e-3;
      std::vector<LaneChangePhaseMetrics> kept;
      for (const auto & m : nero_metrics) {
        if (m.duration <= cap) kept.push_back(m);
      }
      if (!kept.empty()) {
        if (nero_lc_debug_every("signalled_prep", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_SIGNALLED_PREPARE] %zu of %zu prepare metrics <= %.1f s (%s)", kept.size(),
            nero_metrics.size(), cap, nero_stand_start() ? "from the waiting place" : "continues the last change");
        }
        nero_metrics = std::move(kept);
      }
    }
  }
  // NERO_LC_QUEUE: in the queue mode only prepare durations <= 0.5 s (if any): from a stand each 1.5 m of prepare costs ~3 s
  // before the corner reaches the line
  if (nero_queue_on() && nero_queue_eval()) {
    std::vector<LaneChangePhaseMetrics> kept;
    for (const auto & m : nero_metrics) {
      if (m.duration <= 0.5 + 1e-3) kept.push_back(m);
    }
    if (!kept.empty()) nero_metrics = std::move(kept);
  }
  // NERO_LC_CONT_SHORT_PREPARE=<s> (streamjoin2, 2026-10-27): the change that continues a change made from the waiting
  // place (same direction, the blinker on since the first change) gets this prepare duration instead of
  // min_prepare_duration (update_transient_data; away from the lane end the module offers that one duration only) and,
  // near the lane end, tries its sampled durations from the shortest up: the first safe candidate wins, so it steers out
  // of the first change at once when that is safe (10-26e #28 / #29: the operator's second change began straight out of
  // the first, 41986 s 30-31.6; sim c28 ran 1 s / ~2.5 m straight first and crossed 3 s after the operator). Every
  // candidate keeps the full safety check (the follower in the target lane checked as before). Unset = the car.
  {
    if (nero_cont_short_prepare() >= 0.0 && nero_continues_change() && !nero_stand_start()) {
      std::stable_sort(nero_metrics.begin(), nero_metrics.end(), [](const auto & a, const auto & b) {
        return a.duration < b.duration;
      });
    }
  }
  // NERO_LC_GAP_AHEAD_PREP (calculation::calc_prepare_durations): the shortest prepare first, so the first safe candidate starts soonest
  if (std::getenv("NERO_LC_GAP_AHEAD_PREP") != nullptr) {
    std::stable_sort(nero_metrics.begin(), nero_metrics.end(), [](const auto & a, const auto & b) {
      return a.duration < b.duration;
    });
  }
  if (nero_lc_debug_tick("prep")) {
    RCLCPP_INFO(
      logger_, "[NERO_LC] prepare metrics %zu (v %.2f, dist_to_terminal_start %.2f, max_prep %.2f, "
      "min_prep %.2f, near_terminal %d)", nero_metrics.size(), current_velocity,
      common_data_ptr_->transient_data.dist_to_terminal_start, max_prepare_length, dist_to_target_start,
      common_data_ptr_->transient_data.is_ego_near_current_terminal_start);
  }
  return nero_metrics;
}

namespace
{
// NERO_LC_ADJ_LIMIT=1 (session 5): the distance from ego to the end of the stretch of current lanes (from ego's lanelet
// on) whose lane-changeable neighbour on the change side is a target lane. A lane change has to end within it — beyond,
// the two lanes are not side by side for lanelet2 (93612 / 28800 share nodes but not a bound). Infinite = no limit.
double nero_dist_to_end_of_adjacency(
  const lane_change::CommonDataPtr & common_data_ptr, const Direction direction,
  const geometry_msgs::msg::Pose & ego_pose)
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_LC_ADJ_LIMIT");
    return v && std::atoi(v) > 0;
  }();
  const double inf = std::numeric_limits<double>::max();
  if (!on || (direction != Direction::LEFT && direction != Direction::RIGHT)) {
    return inf;
  }
  const auto & cur = common_data_ptr->lanes_ptr->current;
  const auto & tgt = common_data_ptr->lanes_ptr->target;
  const auto rg = common_data_ptr->route_handler_ptr->getRoutingGraphPtr();
  if (cur.empty() || tgt.empty() || !rg) {
    return inf;
  }
  std::unordered_set<lanelet::Id> tgt_ids;
  for (const auto & t : tgt) {
    tgt_ids.insert(t.id());
  }
  const auto ego_arc = lanelet::utils::getArcCoordinates(cur, ego_pose).length;
  double acc = 0.0;
  bool in_stretch = false;
  for (const auto & ll : cur) {
    const double len = lanelet::utils::getLaneletLength2d(ll);
    const double end = acc + len;
    acc = end;
    if (end <= ego_arc) {
      continue;  // behind ego
    }
    const auto nb = direction == Direction::RIGHT ? rg->right(ll) : rg->left(ll);
    const bool adjacent = nb && tgt_ids.count(nb->id()) > 0;
    if (adjacent) {
      in_stretch = true;
      continue;
    }
    if (in_stretch) {
      return (end - len) - ego_arc;  // the stretch ended at the start of this lanelet
    }
  }
  return inf;
}
}  // namespace

namespace
{
bool nero_queue_pace_on();  // NERO_LC_QUEUE_PACE: the switch (defined with NeroQueuePaceCfg)
}  // namespace

std::vector<LaneChangePhaseMetrics> NormalLaneChange::get_lane_changing_metrics(
  const PathWithLaneId & prep_segment, const LaneChangePhaseMetrics & prep_metric,
  const double shift_length, const double dist_to_reg_element,
  lane_change::MetricsDebug & debug_metrics) const
{
  const auto & transient_data = common_data_ptr_->transient_data;
  const auto dist_lc_start_to_end_of_lanes = calculation::calc_dist_from_pose_to_terminal_end(
    common_data_ptr_, common_data_ptr_->lanes_ptr->target_neighbor,
    prep_segment.points.back().point.pose);

  const auto max_lane_changing_length = std::invoke([&]() {
    double max_length =
      transient_data.is_ego_near_current_terminal_start
        ? transient_data.dist_to_terminal_end - prep_metric.length
        : std::min(transient_data.dist_to_terminal_end, dist_to_reg_element) - prep_metric.length;
    max_length =
      std::min(max_length, dist_lc_start_to_end_of_lanes - transient_data.next_dist_buffer.min);
    // NERO_LC_ADJ_LIMIT: and within the stretch where the target lane is actually beside ego's lane
    const double d_adj = nero_dist_to_end_of_adjacency(common_data_ptr_, direction_, getEgoPose());
    if (d_adj < std::numeric_limits<double>::max()) {
      max_length = std::min(max_length, d_adj - prep_metric.length);
    }
    return max_length;
  });

  debug_metrics.max_lane_changing_length = max_lane_changing_length;
  double max_path_velocity = prep_segment.points.back().point.longitudinal_velocity_mps;
  if (calculation::nero_lead_cap() >= 0.0) {  // NERO_LC_LEAD_FOLLOW: the change keeps behind the target-lane leader's speed
    max_path_velocity = std::min(max_path_velocity, calculation::nero_lead_cap());
  }
  // NERO_LC_GRADUAL 4th / 5th field <headway s>,<min gap m> (izlanechange-3 18:4x): the gentle shape keeps the body astride the
  // line longer, so it is offered only while every vehicle behind in the target lane is at least max(<min gap>, <headway> x its
  // speed) behind the robot's rear; otherwise the car's shape only (shorter exposure). Sim reg_1822 1123-183440: at the U-turn
  // approach the gentle change was taken with a queue car 4 m behind (TTC 1.9 s; the car's shape there 4.5 m / TTC 4.8 s).
  bool nero_gentle_ok = true;
  {
    // 6th field <room m> (18:5x): and only while the latest start point of the change is at least <room> ahead
    // (dist_to_terminal_start): where two changes must be made in a short lane (the U-turn approach, 61 m for two) the gentle
    // first change used 1.4 s more of it and the second met the queue car alongside (sim 1123-185145: held mid-shift).
    // Long roads: 117-146 m (c13), the U-turn approach 24-28 m.
    // 7th field <room m for the last change> (20:1x, dials loop 4): a change with no further change due after it may take the
    // gentle shape with this much less room (default = the 6th): the last right change after the U-turn 16.1 -> 11.9 deg; the
    // FIRST of two in the U-turn approach must keep 40 m (with 10 m it was gentler, 20.8 -> 15.4 deg, but the second change then met
    // the queue car: TTC 3.1 -> 1.7 s, crossing at 1.25 m/s; sim 1123-2008xx).
    static const std::array<double, 5> g = [] {
      std::array<double, 5> r{-1.0, 4.0, 20.0, 40.0, 40.0};
      if (const char * v = std::getenv("NERO_LC_GRADUAL"); v && *v && std::string(v) != "0") {
        double j = 0.0, a0 = 0.0, a1 = 0.0, h = 4.0, m = 20.0, room = 40.0, room_last = -1.0;
        std::sscanf(v, "%lf,%lf,%lf,%lf,%lf,%lf,%lf", &j, &a0, &a1, &h, &m, &room, &room_last);
        r = {j, std::max(0.0, h), std::max(0.0, m), std::max(0.0, room), room_last >= 0.0 ? room_last : std::max(0.0, room)};
      }
      return r;
    }();
    const double room_need = nero_two_or_more_due() ? g[3] : g[4];
    if (g[0] > 0.0 && transient_data.dist_to_terminal_start < room_need) {
      nero_gentle_ok = false;
      if (nero_lc_debug_every("gradual_room", 1000)) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_GRADUAL] the car's shape only: latest start %.1f m ahead (< %.0f m%s)",
          transient_data.dist_to_terminal_start, room_need, nero_two_or_more_due() ? ", another change follows" : "");
      }
    }
    if (g[0] > 0.0 && nero_gentle_ok) {
      const double rear = common_data_ptr_->bpp_param_ptr->vehicle_info.rear_overhang_m;
      for (const auto & o : filtered_objects_.target_lane_trailing) {
        const double v_o = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
        const double gap = -(o.dist_from_ego + 0.5 * o.shape.dimensions.x) - rear;
        const double need = std::max(g[2], g[1] * v_o);
        if (gap < need) {
          nero_gentle_ok = false;
          if (nero_lc_debug_every("gradual_rear", 1000)) {
            RCLCPP_INFO(
              logger_, "[NERO_LC_GRADUAL] the car's shape only: %s %.1f m behind in the target lane at %.1f m/s (gentle needs %.1f m)",
              autoware_utils::to_hex_string(o.uuid).substr(0, 6).c_str(), gap, v_o, need);
          }
          break;
        }
      }
    }
  }
  // NERO_LC_QUEUE_PACE: in the queue mode inside the pace zone only the car's shape, as near the terminal start (where the gentle
  // candidates are never offered): a 5-7 deg diagonal at 2 m/s takes 23-33 s beside a queue whose follower would have to hold that long
  if (nero_gentle_ok && nero_queue_pace_on() && nero_queue_eval()) nero_gentle_ok = false;
  return calculation::calc_shift_phase_metrics(
    common_data_ptr_, shift_length, prep_metric.velocity, max_path_velocity,
    prep_metric.sampled_lon_accel, max_lane_changing_length, nero_gentle_ok);
}

bool NormalLaneChange::get_lane_change_paths(LaneChangePaths & candidate_paths) const
{
  if (nero_wait_fast::mode() > 0) nero_wait_fast::new_search();  // NERO_LC_WAIT_FAST: shared values live one search
  const nero_wait_fast::SearchScope nero_search_scope;
  lane_change_debug_.collision_check_objects.clear();
  lane_change_debug_.lane_change_metrics.clear();

  if (!common_data_ptr_->is_lanes_available()) {
    RCLCPP_WARN(logger_, "lanes are not available. Not expected.");
    return false;
  }

  if (common_data_ptr_->lanes_polygon_ptr->target_neighbor.empty()) {
    RCLCPP_WARN(logger_, "target_lane_neighbors_polygon_2d is empty. Not expected.");
    return false;
  }

  const auto & current_lanes = get_current_lanes();

  const auto target_objects = get_target_objects(filtered_objects_, current_lanes);

  const auto prepare_phase_metrics = get_prepare_metrics();

  const auto sorted_lane_ids = utils::lane_change::get_sorted_lane_ids(common_data_ptr_);
  if (
    common_data_ptr_->lc_param_ptr->frenet.enable &&
    common_data_ptr_->transient_data.is_ego_near_current_terminal_start) {
    return get_path_using_frenet(
      prepare_phase_metrics, target_objects, sorted_lane_ids, candidate_paths);
  }

  const bool nero_found = get_path_using_path_shifter(
    prepare_phase_metrics, target_objects, sorted_lane_ids, candidate_paths);
  if (nero_busy_search().rotate || nero_busy_search().hold) {
    // NERO_LC_BUSY_SEARCH: what this search found decides whether the next early-part cycle rotates
    auto & r = nero_busy_rot()[this];
    r.last_safe = nero_found;
    r.when = std::chrono::steady_clock::now();
  }
  return nero_found;
}

namespace
{
// NERO_LC_FRENET_CACHE=1 (MRM job 2026-10-25): reuse the frenet candidates of the previous cycle when everything they
// are generated from is exactly the same (ego pose and speed, lanes, transient data, the previous module's path, the
// prepare metrics, the generation parameters): the robot standing at the lane end waiting for a gap. The candidates
// are then identical; the safety check against the objects still runs on them every cycle (time_limit as before).
// At the lane end generate_frenet_candidates() ran before the time_limit check: 57 prepare metrics -> 90-118 ms per
// cycle and per module under the car's CPU load, behavior_path_planner under 5 Hz -> MRM (car 10-25 12:43).
// One slot per module type and direction (the field re-created the module every cycle). Unset = upstream.
bool nero_frenet_cache_on()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_LC_FRENET_CACHE");
    const bool b = v != nullptr && std::atoi(v) > 0;
    if (b) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_FRENET_CACHE] 1: frenet candidates reused while their inputs are unchanged");
    }
    return b;
  }();
  return on;
}

std::vector<int64_t> nero_frenet_key(
  const lane_change::CommonDataPtr & cd, const PathWithLaneId & prev,
  const std::vector<LaneChangePhaseMetrics> & metrics)
{
  std::vector<int64_t> k;
  k.reserve(64 + prev.points.size() * 8 + metrics.size() * 6);
  const auto q = [&k](const double v, const double res) {
    k.push_back(
      std::isfinite(v) ? static_cast<int64_t>(std::llround(v / res))
                       : (v > 0 ? std::numeric_limits<int64_t>::max() : std::numeric_limits<int64_t>::min()));
  };
  const auto ids = [&k](const lanelet::ConstLanelets & lls) {
    k.push_back(-1);
    for (const auto & ll : lls) k.push_back(ll.id());
  };
  const auto & ego = cd->get_ego_pose();
  q(ego.position.x, 1e-4); q(ego.position.y, 1e-4); q(ego.position.z, 1e-3);
  q(ego.orientation.x, 1e-7); q(ego.orientation.y, 1e-7); q(ego.orientation.z, 1e-7); q(ego.orientation.w, 1e-7);
  q(cd->get_ego_speed(), 1e-4);
  k.push_back(static_cast<int64_t>(cd->direction));
  ids(cd->lanes_ptr->current); ids(cd->lanes_ptr->target); ids(cd->lanes_ptr->target_neighbor);
  k.push_back(cd->lanes_ptr->current_lane_in_goal_section); k.push_back(cd->lanes_ptr->target_lane_in_goal_section);
  const auto & t = cd->transient_data;
  q(t.lane_changing_length.min, 1e-6); q(t.lane_changing_length.max, 1e-6);
  q(t.current_dist_buffer.min, 1e-6); q(t.current_dist_buffer.max, 1e-6);
  q(t.next_dist_buffer.min, 1e-6); q(t.next_dist_buffer.max, 1e-6);
  q(t.dist_to_terminal_end, 1e-6); q(t.dist_to_terminal_start, 1e-6); q(t.max_prepare_length, 1e-6);
  q(t.dist_from_prev_intersection, 1e-6); q(t.target_lane_length, 1e-6); q(t.dist_to_target_end, 1e-6);
  q(t.current_path_velocity, 1e-6); q(t.lane_change_prepare_duration, 1e-6);
  k.push_back(static_cast<int64_t>(t.current_path_seg_idx));
  k.push_back(t.is_ego_near_current_terminal_start); k.push_back(t.is_ego_stuck);
  k.push_back(t.in_turn_direction_lane); k.push_back(t.in_intersection);
  const auto & lp = *cd->lc_param_ptr;
  q(lp.lane_change_finish_judge_buffer, 1e-9); q(lp.trajectory.th_lane_changing_length_diff, 1e-9);
  q(lp.trajectory.lateral_jerk, 1e-9); q(lp.trajectory.min_lane_changing_velocity, 1e-9);
  k.push_back(lp.trajectory.lat_acc_sampling_num); k.push_back(lp.trajectory.lon_acc_sampling_num);
  q(lp.frenet.th_yaw_diff_deg, 1e-9); q(lp.frenet.th_curvature_smoothing, 1e-9);
  k.push_back(reinterpret_cast<int64_t>(cd->route_handler_ptr.get()));
  k.push_back(-2);
  for (const auto & m : metrics) {
    q(m.duration, 1e-9); q(m.length, 1e-9); q(m.velocity, 1e-9);
    q(m.sampled_lon_accel, 1e-9); q(m.actual_lon_accel, 1e-9); q(m.lat_accel, 1e-9);
  }
  k.push_back(-3);
  for (const auto & pt : prev.points) {
    const auto & ps = pt.point.pose;
    q(ps.position.x, 1e-4); q(ps.position.y, 1e-4); q(ps.position.z, 1e-3);
    q(ps.orientation.z, 1e-7); q(ps.orientation.w, 1e-7);
    q(pt.point.longitudinal_velocity_mps, 1e-4);
    k.push_back(-4);
    for (const auto id : pt.lane_ids) k.push_back(id);
  }
  return k;
}

// NERO_LC_FRENET_STAND=<pos m>,<yaw rad>[,<check>] (lcjitter 2026-11-28, FCJITTER-1127): NERO_LC_FRENET_CACHE keys on the ego pose at
// 1e-4 m / 1e-7 quaternion; the car's EKF output moves 0.5 mm (median) per 0.1 s while it stands (the key changed at 100 % of 0.1 s
// steps on every recorded stand, 11-05 .. 11-24), so on the car a standing lane-end wait rebuilt every frenet candidate every cycle.
// With this setting a cycle whose exact key misses reuses the candidates of the last build when ALL of these hold:
//  - ego stands (|v| < 0.01 m/s) now and at that build, its speed key identical;
//  - every input of the exact key that is not ego's position is identical (lanes, direction, goal-section flags, path segment index,
//    terminal / stuck / turn / intersection flags, current path velocity, prepare duration, generation parameters, the route, the
//    prepare metrics' duration / velocity / accelerations, the previous path's point count, lane ids and velocities);
//  - ego's pose, the transient distances and lengths, the metrics' lengths and every previous-path point are within <pos> m (and the
//    yaws within <yaw> rad) of their values AT THAT BUILD (not of last cycle: no drift accumulates; a larger move rebuilds);
//  - the last cycle's search found no safe candidate: once a candidate is safe every cycle builds fresh, so the safe-cycle count that
//    approves a change (NERO_LC_MIN_SAFE_CYCLES, 5 on the car) ends on candidates built from the current pose, and the approved path
//    and its output are always fresh.
// The safety check still runs on every candidate every cycle against the current objects and ego state. <check> = 1: check mode: the
// module decides on a fresh build every cycle (= the base) and, in every cycle where the setting would have reused, runs the search
// a second time on the reused candidates and compares the verdict (safe or not, which candidate: prepare metric, durations, lengths
// within <pos>) and how far the paths are apart; counters every 10 s. Unset = NERO_LC_FRENET_CACHE as before.
struct NeroStandParam
{
  double pos{-1.0};
  double yaw{-1.0};
  int check{0};
};
const NeroStandParam & nero_frenet_stand_param()
{
  static const NeroStandParam p = [] {
    NeroStandParam r;
    if (const char * e = std::getenv("NERO_LC_FRENET_STAND")) {
      std::sscanf(e, "%lf,%lf,%d", &r.pos, &r.yaw, &r.check);
    }
    // the first safe cycle may be found on reused candidates; it must not approve by itself: only with NERO_LC_MIN_SAFE_CYCLES >= 2
    // (the car: 5) do the cycles that approve run on fresh builds
    const char * msc = std::getenv("NERO_LC_MIN_SAFE_CYCLES");
    if (r.pos > 0.0 && (msc == nullptr || std::atoi(msc) < 2)) {
      RCLCPP_WARN(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_FRENET_STAND] off: needs NERO_LC_MIN_SAFE_CYCLES >= 2 (the approving cycles must run on fresh candidates)");
      r.pos = -1.0;
    }
    if (r.pos > 0.0 && r.yaw > 0.0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_FRENET_STAND] on: while ego stands, frenet candidates reused within %.3f m / %.4f rad of their build%s", r.pos,
        r.yaw, r.check ? " (CHECK MODE: decided on a fresh build, reuse compared)" : "");
    } else {
      r.pos = -1.0;
    }
    return r;
  }();
  return p;
}
struct NeroFrenetLoose
{
  std::vector<int64_t> exact;
  double v{0.0};
  std::array<double, 4> ego{};               // x y z yaw
  std::vector<double> dists;                 // transient distances / lengths, metric lengths
  std::vector<std::array<double, 4>> pts;    // previous path x y z yaw
};
double nero_yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
NeroFrenetLoose nero_frenet_loose(
  const lane_change::CommonDataPtr & cd, const PathWithLaneId & prev, const std::vector<LaneChangePhaseMetrics> & metrics)
{
  NeroFrenetLoose L;
  auto & k = L.exact;
  k.reserve(64 + prev.points.size() * 4 + metrics.size() * 5);
  const auto q = [&k](const double v, const double res) {
    k.push_back(
      std::isfinite(v) ? static_cast<int64_t>(std::llround(v / res))
                       : (v > 0 ? std::numeric_limits<int64_t>::max() : std::numeric_limits<int64_t>::min()));
  };
  const auto ids = [&k](const lanelet::ConstLanelets & lls) {
    k.push_back(-1);
    for (const auto & ll : lls) k.push_back(ll.id());
  };
  const auto & ego = cd->get_ego_pose();
  L.ego = {ego.position.x, ego.position.y, ego.position.z, nero_yaw_of(ego.orientation)};
  L.v = cd->get_ego_speed();
  q(L.v, 1e-4);
  k.push_back(static_cast<int64_t>(cd->direction));
  ids(cd->lanes_ptr->current); ids(cd->lanes_ptr->target); ids(cd->lanes_ptr->target_neighbor);
  k.push_back(cd->lanes_ptr->current_lane_in_goal_section); k.push_back(cd->lanes_ptr->target_lane_in_goal_section);
  const auto & t = cd->transient_data;
  L.dists = {t.lane_changing_length.min, t.lane_changing_length.max, t.current_dist_buffer.min, t.current_dist_buffer.max,
             t.next_dist_buffer.min, t.next_dist_buffer.max, t.dist_to_terminal_end, t.dist_to_terminal_start,
             t.max_prepare_length, t.dist_from_prev_intersection, t.target_lane_length, t.dist_to_target_end};
  q(t.current_path_velocity, 1e-6); q(t.lane_change_prepare_duration, 1e-6);
  k.push_back(static_cast<int64_t>(t.current_path_seg_idx));
  k.push_back(t.is_ego_near_current_terminal_start); k.push_back(t.is_ego_stuck);
  k.push_back(t.in_turn_direction_lane); k.push_back(t.in_intersection);
  const auto & lp = *cd->lc_param_ptr;
  q(lp.lane_change_finish_judge_buffer, 1e-9); q(lp.trajectory.th_lane_changing_length_diff, 1e-9);
  q(lp.trajectory.lateral_jerk, 1e-9); q(lp.trajectory.min_lane_changing_velocity, 1e-9);
  k.push_back(lp.trajectory.lat_acc_sampling_num); k.push_back(lp.trajectory.lon_acc_sampling_num);
  q(lp.frenet.th_yaw_diff_deg, 1e-9); q(lp.frenet.th_curvature_smoothing, 1e-9);
  k.push_back(reinterpret_cast<int64_t>(cd->route_handler_ptr.get()));
  k.push_back(-2);
  for (const auto & m : metrics) {
    q(m.duration, 1e-9); q(m.velocity, 1e-9); q(m.sampled_lon_accel, 1e-9); q(m.actual_lon_accel, 1e-9); q(m.lat_accel, 1e-9);
    L.dists.push_back(m.length);
  }
  k.push_back(-3);
  k.push_back(static_cast<int64_t>(prev.points.size()));
  L.pts.reserve(prev.points.size());
  for (const auto & pt : prev.points) {
    const auto & ps = pt.point.pose;
    L.pts.push_back({ps.position.x, ps.position.y, ps.position.z, nero_yaw_of(ps.orientation)});
    q(pt.point.longitudinal_velocity_mps, 1e-4);
    k.push_back(-4);
    for (const auto id : pt.lane_ids) k.push_back(id);
  }
  return L;
}
// "" = within the setting's bounds of the build b; else why not
const char * nero_frenet_loose_diff(const NeroFrenetLoose & b, const NeroFrenetLoose & c, const NeroStandParam & p)
{
  constexpr double v_stand = 0.01;
  if (std::abs(b.v) >= v_stand || std::abs(c.v) >= v_stand) return "moving";
  if (b.exact != c.exact) return "inputs";
  const auto dyaw = [](const double a, const double b2) { return std::abs(autoware_utils::normalize_radian(a - b2)); };
  if (std::hypot(b.ego[0] - c.ego[0], b.ego[1] - c.ego[1], b.ego[2] - c.ego[2]) > p.pos || dyaw(b.ego[3], c.ego[3]) > p.yaw) {
    return "ego pose";
  }
  if (b.dists.size() != c.dists.size()) return "inputs";
  for (size_t i = 0; i < b.dists.size(); ++i) {
    const double x = b.dists[i], y = c.dists[i];
    if (x == y) continue;
    if (!std::isfinite(x) || !std::isfinite(y) || std::abs(x - y) > p.pos) return "lengths";
  }
  if (b.pts.size() != c.pts.size()) return "inputs";
  for (size_t i = 0; i < b.pts.size(); ++i) {
    const auto & x = b.pts[i];
    const auto & y = c.pts[i];
    if (std::hypot(x[0] - y[0], x[1] - y[1], x[2] - y[2]) > p.pos || dyaw(x[3], y[3]) > p.yaw) return "previous path";
  }
  return "";
}
struct NeroStandStats
{
  uint64_t exact_hits{0}, stand_hits{0}, misses{0}, checks{0}, verdict_diff{0}, pick_diff{0}, front_diff{0}, side_time_limit{0};
  uint64_t fresh_pairs{0}, fresh_churn{0};  // check mode: the base's own forced candidate vs its last cycle's
  double max_pick_dist{0.0}, max_front_dist{0.0};
  std::map<std::string, uint64_t> why;
  std::chrono::steady_clock::time_point last{};
  ~NeroStandStats()
  {
    if (exact_hits + stand_hits + misses > 0) {
      std::fprintf(
        stderr, "[NERO_LC_FRENET_STAND] total: exact hits %lu stand hits %lu misses %lu | checked %lu: verdict differences %lu, "
        "other candidate picked %lu, other forced candidate %lu, max path distance %.4f / %.4f m\n",
        static_cast<unsigned long>(exact_hits), static_cast<unsigned long>(stand_hits), static_cast<unsigned long>(misses),
        static_cast<unsigned long>(checks), static_cast<unsigned long>(verdict_diff), static_cast<unsigned long>(pick_diff),
        static_cast<unsigned long>(front_diff), max_pick_dist, max_front_dist);
    }
  }
};
NeroStandStats & nero_stand_stats()
{
  static NeroStandStats s;
  return s;
}
// the largest distance from a point of a to the polyline b (both paths' points), for the check's "how far apart"
double nero_path_gap(const PathWithLaneId & a, const PathWithLaneId & b)
{
  if (a.points.empty() || b.points.empty()) return a.points.size() == b.points.size() ? 0.0 : 1e9;
  double worst = 0.0;
  for (const auto & p : a.points) {
    double best = 1e18;
    for (size_t i = 0; i + 1 < b.points.size(); ++i) {
      const auto & s0 = b.points[i].point.pose.position;
      const auto & s1 = b.points[i + 1].point.pose.position;
      const double dx = s1.x - s0.x, dy = s1.y - s0.y, l2 = dx * dx + dy * dy;
      double u = l2 > 0 ? ((p.point.pose.position.x - s0.x) * dx + (p.point.pose.position.y - s0.y) * dy) / l2 : 0.0;
      u = std::clamp(u, 0.0, 1.0);
      best = std::min(best, std::hypot(p.point.pose.position.x - (s0.x + u * dx), p.point.pose.position.y - (s0.y + u * dy)));
    }
    if (b.points.size() == 1) {
      best = std::hypot(p.point.pose.position.x - b.points[0].point.pose.position.x, p.point.pose.position.y - b.points[0].point.pose.position.y);
    }
    worst = std::max(worst, best);
  }
  return worst;
}
// the same candidate: the same prepare metric (duration, acceleration) and lane-changing sample; the frenet sampler's lane-changing
// duration / length / acceleration move in the 6th digit with the start pose (4.729614 vs 4.729615 s): compared within 1 ms /
// 1e-3 m/s2 / <pos> m
bool nero_same_pick(const LaneChangePath & a, const LaneChangePath & b, const double pos)
{
  return a.info.duration.prepare == b.info.duration.prepare &&
         a.info.longitudinal_acceleration.prepare == b.info.longitudinal_acceleration.prepare &&
         std::abs(a.info.duration.lane_changing - b.info.duration.lane_changing) <= 1e-3 &&
         std::abs(a.info.longitudinal_acceleration.lane_changing - b.info.longitudinal_acceleration.lane_changing) <= 1e-3 &&
         std::abs(a.info.length.prepare - b.info.length.prepare) <= pos &&
         std::abs(a.info.length.lane_changing - b.info.length.lane_changing) <= pos;
}
}  // namespace

bool NormalLaneChange::get_path_using_frenet(
  const std::vector<LaneChangePhaseMetrics> & prepare_metrics,
  const lane_change::TargetObjects & target_objects,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids,
  LaneChangePaths & candidate_paths) const
{
  stop_watch_.tic(__func__);
  constexpr auto found_safe_path = true;
  // NERO_LC_WAIT_FAST: the cache's candidates shared (the base copies all of them every cycle, hit or miss)
  using NeroTGs = std::vector<lane_change::TrajectoryGroup>;
  std::shared_ptr<const NeroTGs> nero_fc;
  // NERO_LC_FRENET_STAND (see nero_frenet_stand_param): the slot whose last verdict this search sets, and the reused candidates the
  // check mode compares against the fresh build
  struct SlotF
  {
    std::vector<int64_t> key;
    std::shared_ptr<const NeroTGs> candidates;
    size_t hits{0};
    size_t misses{0};
    size_t stand_hits{0};
    NeroFrenetLoose anchor;                     // the inputs of the build the stand reuse is measured from
    std::shared_ptr<const NeroTGs> st_cands;    // that build's candidates
    bool last_safe{false};
  };
  SlotF * nero_slot = nullptr;
  std::shared_ptr<const NeroTGs> nero_side;      // check mode: the candidates the setting would have reused this cycle
  static std::mutex mtx_f;
  if (nero_wait_fast::mode() > 0) {
    nero_fc = std::invoke([&]() -> std::shared_ptr<const NeroTGs> {
      if (!nero_frenet_cache_on()) {
        return std::make_shared<const NeroTGs>(utils::lane_change::generate_frenet_candidates(
          common_data_ptr_, prev_module_output_.path, prepare_metrics));
      }
      static std::unordered_map<std::string, SlotF> slots_f;
      auto key = nero_frenet_key(common_data_ptr_, prev_module_output_.path, prepare_metrics);
      const auto & sp = nero_frenet_stand_param();
      const std::lock_guard<std::mutex> lock(mtx_f);
      auto & slot = slots_f[std::string(typeid(*this).name()) + (direction_ == Direction::LEFT ? "L" : "R")];
      nero_slot = &slot;
      auto & ss = nero_stand_stats();
      const char * why = nullptr;
      if (slot.candidates && slot.key == key) {
        ++slot.hits;
        ++ss.exact_hits;
      } else {
        bool stand_ok = false;
        NeroFrenetLoose loose;
        if (sp.pos > 0.0) {
          loose = nero_frenet_loose(common_data_ptr_, prev_module_output_.path, prepare_metrics);
          why = !slot.st_cands ? "no build" : slot.last_safe ? "last cycle safe" : nero_frenet_loose_diff(slot.anchor, loose, sp);
          stand_ok = why[0] == '\0';
        }
        if (stand_ok && sp.check == 0) {
          ++slot.stand_hits;
          ++ss.stand_hits;
          slot.candidates = slot.st_cands;  // the key stays the build's: next cycle compares with the build again
        } else {
          if (stand_ok) nero_side = slot.st_cands;  // check mode: decide on a fresh build, compare the reuse after
          ++slot.misses;
          ++ss.misses;
          if (why != nullptr && why[0] != '\0') ++ss.why[why];
          slot.candidates = std::make_shared<const NeroTGs>(utils::lane_change::generate_frenet_candidates(
            common_data_ptr_, prev_module_output_.path, prepare_metrics));
          slot.key = std::move(key);
          if (sp.pos > 0.0 && !stand_ok) {
            // a new build for the setting to measure from (in check mode only when the setting itself would have rebuilt)
            slot.anchor = std::move(loose);
            slot.st_cands = slot.candidates;
          }
        }
      }
      if (nero_lc_debug_tick("frenet_cache")) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_FRENET_CACHE] %zu candidates, hits %zu misses %zu%s", slot.candidates->size(), slot.hits,
          slot.misses, sp.pos > 0.0 ? (" stand hits " + std::to_string(slot.stand_hits)).c_str() : "");
      }
      if (sp.pos > 0.0 && std::chrono::steady_clock::now() - ss.last > std::chrono::seconds(10)) {
        ss.last = std::chrono::steady_clock::now();
        std::string w;
        for (const auto & [k2, n] : ss.why) w += " " + k2 + " " + std::to_string(n);
        RCLCPP_INFO(
          logger_,
          "[NERO_LC_FRENET_STAND] exact hits %lu stand hits %lu misses %lu (rebuilt:%s) | checked %lu: verdict differences %lu, "
          "other candidate picked %lu, other forced candidate %lu (the base's own forced candidate changed in %lu of %lu cycle pairs), "
          "side pass at the time limit %lu, max path distance %.4f / %.4f m",
          static_cast<unsigned long>(ss.exact_hits), static_cast<unsigned long>(ss.stand_hits),
          static_cast<unsigned long>(ss.misses), w.empty() ? " -" : w.c_str(), static_cast<unsigned long>(ss.checks),
          static_cast<unsigned long>(ss.verdict_diff), static_cast<unsigned long>(ss.pick_diff),
          static_cast<unsigned long>(ss.front_diff), static_cast<unsigned long>(ss.fresh_churn),
          static_cast<unsigned long>(ss.fresh_pairs), static_cast<unsigned long>(ss.side_time_limit), ss.max_pick_dist,
          ss.max_front_dist);
      }
      return slot.candidates;
    });
  }
  const auto nero_frenet_candidates_base = nero_fc ? NeroTGs{} : std::invoke([&]() {
    if (!nero_frenet_cache_on()) {
      return utils::lane_change::generate_frenet_candidates(
        common_data_ptr_, prev_module_output_.path, prepare_metrics);
    }
    struct Slot
    {
      std::vector<int64_t> key;
      std::vector<lane_change::TrajectoryGroup> candidates;
      size_t hits{0};
      size_t misses{0};
    };
    static std::mutex mtx;
    static std::unordered_map<std::string, Slot> slots;
    auto key = nero_frenet_key(common_data_ptr_, prev_module_output_.path, prepare_metrics);
    const std::lock_guard<std::mutex> lock(mtx);
    auto & slot = slots[std::string(typeid(*this).name()) + (direction_ == Direction::LEFT ? "L" : "R")];
    if (slot.key == key) {
      ++slot.hits;
    } else {
      ++slot.misses;
      slot.candidates = utils::lane_change::generate_frenet_candidates(
        common_data_ptr_, prev_module_output_.path, prepare_metrics);
      slot.key = std::move(key);
    }
    if (nero_lc_debug_tick("frenet_cache")) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_FRENET_CACHE] %zu candidates, hits %zu misses %zu", slot.candidates.size(),
        slot.hits, slot.misses);
    }
    return slot.candidates;
  });
  const NeroTGs & frenet_candidates = nero_fc ? *nero_fc : nero_frenet_candidates_base;
  if (nero_lc_debug_tick("frenet")) {
    RCLCPP_INFO(logger_, "[NERO_LC] frenet candidates %zu from %zu prepare metrics",
      frenet_candidates.size(), prepare_metrics.size());
  }
  RCLCPP_DEBUG(
    logger_, "Generated %lu candidate paths in %2.2f[us]", frenet_candidates.size(),
    stop_watch_.toc(__func__));

  NeroSearchCount nc;
  const auto nero_report = [&](const char * outcome) {
    const std::string key = std::string("frenet_") + typeid(*this).name() + (direction_ == Direction::LEFT ? "L" : "R");
    if (!nero_lc_debug_every(key, 500)) return;
    const auto & td = common_data_ptr_->transient_data;
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_FRENET] %s %s | v %.2f to_term_start %.1f to_term_end %.1f next_buf %.1f objs %zu | cands %zu "
      "from %zu prep | rej %d unsafe %d thrown %d | rej: %s | unsafe: %s | thrown: %s",
      direction_ == Direction::LEFT ? "L" : "R", outcome, common_data_ptr_->get_ego_speed(),
      td.dist_to_terminal_start, td.dist_to_terminal_end, td.next_dist_buffer.min,
      target_objects.leading.size() + target_objects.trailing.size(), frenet_candidates.size(),
      prepare_metrics.size(), nc.rej, nc.unsafe, nc.thrown, nc.rej_msg.c_str(), nc.unsafe_msg.c_str(),
      nc.thrown_msg.c_str());
  };
  const char * nero_fn = __func__;  // the stop watch key (inside the lambda __func__ is operator())
  // the candidate loop (the base's, unchanged); side = NERO_LC_FRENET_STAND's check pass (no report, its own time budget from t0)
  const auto nero_frenet_loop =
    [&](const NeroTGs & cands, LaneChangePaths & out, const bool side, const double t0, bool & hit_limit) -> bool {
    out.reserve(cands.size());
    lane_change_debug_.frenet_states.clear();
    lane_change_debug_.frenet_states.reserve(cands.size());
    for (const auto & frenet_candidate : cands) {
      if (stop_watch_.toc(nero_fn) - t0 >= lane_change_parameters_->time_limit) {
        hit_limit = true;
        break;
      }

      lane_change_debug_.frenet_states.emplace_back(
        frenet_candidate.prepare_metric, frenet_candidate.lane_changing.sampling_parameter,
        frenet_candidate.max_lane_changing_length);

      std::optional<LaneChangePath> candidate_path_opt;
      try {
        candidate_path_opt =
          utils::lane_change::get_candidate_path(frenet_candidate, common_data_ptr_, sorted_lane_ids);
      } catch (const std::exception & e) {
        RCLCPP_DEBUG(logger_, "%s", e.what());
        if (!side && nero_lc_debug_tick("frenet_cand")) RCLCPP_INFO(logger_, "[NERO_LC] frenet candidate rejected: %s", e.what());
        if (!side && nc.rej++ == 0) nc.rej_msg = e.what();
      }

      if (!candidate_path_opt) {
        continue;
      }

      try {
        if (check_candidate_path_safety(*candidate_path_opt, target_objects)) {
          RCLCPP_DEBUG(
            logger_, "Found safe path after %lu candidate(s). Total time: %2.2f[us]",
            cands.size(), stop_watch_.toc(nero_fn));
          utils::lane_change::nero_fill_frenet_ref(*candidate_path_opt, frenet_candidate);  // NERO_LC_WAIT_FAST
          utils::lane_change::append_target_ref_to_candidate(
            *candidate_path_opt, common_data_ptr_->lc_param_ptr->frenet.th_curvature_smoothing);
          if (nero_wait_fast::mode() > 0) {
            out.push_back(std::move(*candidate_path_opt));  // NERO_LC_WAIT_FAST: not used after
          } else {
            out.push_back(*candidate_path_opt);
          }
          if (!side) nero_report("ACCEPT");
          return found_safe_path;
        }
        if (!side && nero_lc_debug_tick("frenet_unsafe")) RCLCPP_INFO(logger_, "[NERO_LC] frenet candidate unsafe");
        if (!side && nc.unsafe++ == 0) nc.unsafe_msg = nero_first_unsafe(lane_change_debug_.collision_check_objects);
      } catch (const std::exception & e) {
        RCLCPP_DEBUG(logger_, "%s", e.what());
        if (!side && nero_lc_debug_tick("frenet_safety")) RCLCPP_INFO(logger_, "[NERO_LC] frenet safety check threw: %s", e.what());
        if (!side && nc.thrown++ == 0) nc.thrown_msg = e.what();
      }

      // appending all paths affect performance
      if (out.empty()) {
        if (nero_wait_fast::mode() > 0) {
          utils::lane_change::nero_fill_frenet_ref(*candidate_path_opt, frenet_candidate);
          out.push_back(std::move(*candidate_path_opt));  // NERO_LC_WAIT_FAST: not used after
        } else {
          out.push_back(*candidate_path_opt);
        }
      }
    }

    RCLCPP_DEBUG(
      logger_, "No safe path after %lu candidate(s). Total time: %2.2f[us]", cands.size(),
      stop_watch_.toc(nero_fn));
    if (!side) nero_report("none");
    return !found_safe_path;
  };

  bool nero_limit = false;
  const bool nero_found = nero_frenet_loop(frenet_candidates, candidate_paths, false, 0.0, nero_limit);
  if (nero_slot != nullptr) {
    const std::lock_guard<std::mutex> lock(mtx_f);
    nero_slot->last_safe = nero_found;
  }
  if (nero_frenet_stand_param().check && nero_slot != nullptr && !nero_found && !candidate_paths.empty()) {
    // check mode: how often the BASE's own forced candidate (a fresh build every cycle) changes from one cycle to the next under the
    // pose jitter (candidates of near-equal average curvature swap places in the sort)
    static std::unordered_map<const void *, LaneChangePath> last_front;
    const std::lock_guard<std::mutex> lock(mtx_f);
    auto & ss = nero_stand_stats();
    auto it = last_front.find(nero_slot);
    if (it != last_front.end()) {
      ++ss.fresh_pairs;
      if (!nero_same_pick(it->second, candidate_paths.front(), nero_frenet_stand_param().pos)) ++ss.fresh_churn;
    }
    last_front[nero_slot] = candidate_paths.front();
  }
  if (nero_side) {
    // NERO_LC_FRENET_STAND check mode: the same search on the candidates the setting would have reused, after the decision (its
    // safety checks may advance per-cycle histories as any further candidate of this cycle would); the debug output restored
    auto dbg_save = lane_change_debug_;
    LaneChangePaths side_paths;
    bool side_limit = false;
    const bool side_found = nero_frenet_loop(*nero_side, side_paths, true, stop_watch_.toc(__func__), side_limit);
    lane_change_debug_ = std::move(dbg_save);
    auto & ss = nero_stand_stats();
    const std::lock_guard<std::mutex> lock(mtx_f);
    ++ss.checks;
    if (side_limit || nero_limit) ++ss.side_time_limit;
    const auto & sp = nero_frenet_stand_param();
    if (side_found != nero_found) {
      ++ss.verdict_diff;
      RCLCPP_WARN(
        logger_, "[NERO_LC_FRENET_STAND] check: VERDICT differs: fresh %s (%zu paths, limit %d), reused %s (%zu paths, limit %d)",
        nero_found ? "safe" : "unsafe", candidate_paths.size(), nero_limit ? 1 : 0, side_found ? "safe" : "unsafe",
        side_paths.size(), side_limit ? 1 : 0);
    } else if (!candidate_paths.empty() && !side_paths.empty()) {
      const auto & a = nero_found ? candidate_paths.back() : candidate_paths.front();
      const auto & b = nero_found ? side_paths.back() : side_paths.front();
      const double gap = std::max(nero_path_gap(a.path, b.path), nero_path_gap(b.path, a.path));
      if (!nero_same_pick(a, b, sp.pos)) {
        ++(nero_found ? ss.pick_diff : ss.front_diff);
        RCLCPP_WARN(
          logger_, "[NERO_LC_FRENET_STAND] check: %s candidate differs: fresh prep %.6f s %.6f m acc %.6f lc %.6f s %.6f m acc %.6f, "
          "reused prep %.6f s %.6f m acc %.6f lc %.6f s %.6f m acc %.6f, apart %.4f m",
          nero_found ? "SAFE" : "forced", a.info.duration.prepare, a.info.length.prepare, a.info.longitudinal_acceleration.prepare,
          a.info.duration.lane_changing, a.info.length.lane_changing, a.info.longitudinal_acceleration.lane_changing,
          b.info.duration.prepare, b.info.length.prepare, b.info.longitudinal_acceleration.prepare, b.info.duration.lane_changing,
          b.info.length.lane_changing, b.info.longitudinal_acceleration.lane_changing, gap);
      } else {
        double & mx = nero_found ? ss.max_pick_dist : ss.max_front_dist;
        mx = std::max(mx, gap);
      }
    } else if (candidate_paths.empty() != side_paths.empty()) {
      ++ss.front_diff;
      RCLCPP_WARN(
        logger_, "[NERO_LC_FRENET_STAND] check: valid candidates: fresh %zu, reused %zu", candidate_paths.size(), side_paths.size());
    }
  }
  return nero_found;
}

bool NormalLaneChange::get_path_using_path_shifter(
  const std::vector<LaneChangePhaseMetrics> & prepare_metrics,
  const lane_change::TargetObjects & target_objects,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids,
  LaneChangePaths & candidate_paths) const
{
  stop_watch_.tic(__func__);
  const auto & target_lanes = get_target_lanes();
  candidate_paths.reserve(
    prepare_metrics.size() * lane_change_parameters_->trajectory.lat_acc_sampling_num);

  const bool only_tl = getStopTime() >= lane_change_parameters_->th_stop_time;
  const auto dist_to_next_regulatory_element =
    utils::lane_change::get_distance_to_next_regulatory_element(common_data_ptr_, only_tl, only_tl);

  auto check_length_diff =
    [&](const double prep_length, const double lc_length, const bool check_lc) {
      if (candidate_paths.empty()) return true;

      const auto prep_diff = std::abs(candidate_paths.back().info.length.prepare - prep_length);
      if (prep_diff > lane_change_parameters_->trajectory.th_prepare_length_diff) return true;

      if (!check_lc) return false;

      const auto lc_diff = std::abs(candidate_paths.back().info.length.lane_changing - lc_length);
      return lc_diff > lane_change_parameters_->trajectory.th_lane_changing_length_diff;
    };

  NeroSearchCount nc;
  const auto nero_report = [&](const char * outcome) {
    const std::string key = std::string("shifter_") + typeid(*this).name() + (direction_ == Direction::LEFT ? "L" : "R");
    if (!nero_lc_debug_every(key, 500)) return;
    const auto & td = common_data_ptr_->transient_data;
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_SHIFTER] %s %s | v %.2f to_term_start %.1f to_term_end %.1f next_buf %.1f objs %zu | prep %zu used %d "
      "fail %d | lc %d no_lc %d skip %d rej %d unsafe %d thrown %d | rej: %s | unsafe: %s | thrown: %s",
      direction_ == Direction::LEFT ? "L" : "R", outcome, common_data_ptr_->get_ego_speed(),
      td.dist_to_terminal_start, td.dist_to_terminal_end, td.next_dist_buffer.min,
      target_objects.leading.size() + target_objects.trailing.size(), prepare_metrics.size(), nc.prep,
      nc.prep_fail, nc.lc, nc.no_lc, nc.skip, nc.rej, nc.unsafe, nc.thrown, nc.rej_msg.c_str(),
      nc.unsafe_msg.c_str(), nc.thrown_msg.c_str());
  };

  // NERO_LC_TAIL_LAZY (utils/nero_tail_lazy.hpp): 0 = the search below exactly as it was
  int nero_tail_mode = nero_tl::mode();
  if (nero_tail_mode > 0) {
    // the lane-changing RSS sets must not read the candidate's path ("along_path" extends ego's polygon along it)
    const auto & sf = lane_change_parameters_->safety;
    if (
      sf.rss_params.extended_polygon_policy != "rectangle" ||
      sf.rss_params_for_parked.extended_polygon_policy != "rectangle" ||
      sf.rss_params_for_stuck.extended_polygon_policy != "rectangle") {
      nero_tail_mode = 0;
    }
  }
  // the candidates the debug markers draw (showAllValidLaneChangePath: one per colour) and the forced one (the first)
  static const size_t nero_tail_colors = marker_utils::colors::colors_list().size();
  const size_t nero_tail_keep =
    lane_change_parameters_->publish_debug_marker ? std::max<size_t>(1, nero_tail_colors) : 1;
  // target-lane reference kept past the lane-changing end: the predictions end near it; NERO_LC_QUEUE's runs 2 s on
  const double nero_tail_margin = std::max(10.0, 2.1 * std::max(0.0, nero_tail_queue_v()) + 6.0);
  if (nero_tail_mode > 0) {
    ++nero_tl::stats().searches;
    nero_tl::maybe_print();
  }

  // NERO_LC_BUSY_SEARCH (see nero_busy_search): in the busy extension's early part, after a search with no safe candidate, one prepare
  // duration per cycle in turn
  const auto & nero_bs = nero_busy_search();
  const bool nero_bs_early = (nero_bs.rotate || nero_bs.share) && nero_busy_early(this);
  std::vector<LaneChangePhaseMetrics> nero_bs_one;
  if (nero_bs_early && nero_bs.rotate && prepare_metrics.size() > 1) {
    auto & r = nero_busy_rot()[this];
    const bool fresh = std::chrono::steady_clock::now() - r.when <= std::chrono::milliseconds(500);
    if (!r.last_safe && fresh) {
      const size_t k = r.next % prepare_metrics.size();
      nero_bs_one.push_back(prepare_metrics[k]);
      ++r.next;
      ++r.rot;
    } else {
      ++r.full;
    }
    if (std::getenv("NERO_LC_DEBUG") != nullptr && nero_lc_debug_every(std::string("busy_search_") + (direction_ == Direction::LEFT ? "L" : "R"), 1000)) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_BUSY_SEARCH] early part: %s (prepare %.1f s of %zu) | searches: rotating %lu full %lu | cycles held %lu, in the shift hold %lu",
        nero_bs_one.empty() ? "full search" : "one prepare duration",
        nero_bs_one.empty() ? -1.0 : nero_bs_one.front().duration, prepare_metrics.size(), static_cast<unsigned long>(r.rot),
        static_cast<unsigned long>(r.full), static_cast<unsigned long>(r.held), static_cast<unsigned long>(r.hold_skipped));
    }
  }
  const auto & nero_bs_metrics = nero_bs_one.empty() ? prepare_metrics : nero_bs_one;

  for (const auto & prep_metric : nero_bs_metrics) {
    const auto debug_print = [&](const std::string & s) {
      RCLCPP_DEBUG(
        logger_, "%s | prep_time: %.5f | lon_acc: %.5f | prep_len: %.5f", s.c_str(),
        prep_metric.duration, prep_metric.actual_lon_accel, prep_metric.length);
    };

    if (!check_length_diff(prep_metric.length, 0.0, false)) {
      RCLCPP_DEBUG(logger_, "Skip: Change in prepare length is less than threshold.");
      continue;
    }

    PathWithLaneId prepare_segment;
    try {
      if (!utils::lane_change::get_prepare_segment(
            common_data_ptr_, prev_module_output_.path, prep_metric.length, prepare_segment)) {
        debug_print("Reject: failed to get valid prepare segment!");
        ++nc.prep_fail;
        continue;
      }
    } catch (const std::exception & e) {
      debug_print(e.what());
      ++nc.prep_fail;
      break;
    }
    ++nc.prep;

    debug_print("Prepare path satisfy constraints");

    const auto & lane_changing_start_pose = prepare_segment.points.back().point.pose;

    const auto shift_length =
      lanelet::utils::getLateralDistanceToClosestLanelet(target_lanes, lane_changing_start_pose);

    lane_change_debug_.lane_change_metrics.emplace_back();
    auto & debug_metrics = lane_change_debug_.lane_change_metrics.back();
    debug_metrics.prep_metric = prep_metric;
    debug_metrics.max_prepare_length = common_data_ptr_->transient_data.dist_to_terminal_start;
    const auto lane_changing_metrics = get_lane_changing_metrics(
      prepare_segment, prep_metric, shift_length, dist_to_next_regulatory_element, debug_metrics);

    // set_prepare_velocity must only be called after computing lane change metrics, as lane change
    // metrics rely on the prepare segment's original velocity as max_path_velocity.
    utils::lane_change::set_prepare_velocity(
      prepare_segment, common_data_ptr_->get_ego_speed(), prep_metric.velocity);
    if (lane_changing_metrics.empty()) ++nc.no_lc;
    // NERO_LC_BUSY_SEARCH 2nd field: this segment's candidates share one target-lane reference end (reset at the end of the iteration)
    struct NeroSegLenGuard
    {
      ~NeroSegLenGuard() { nero_tl::seg_lc_len() = -1.0; }
    } nero_seg_len_guard;
    if (nero_bs_early && nero_bs.share && nero_tail_mode == 1) {
      double mx = -1.0;
      for (const auto & m : lane_changing_metrics) mx = std::max(mx, m.length);
      nero_tl::seg_lc_len() = mx;
    }

    for (const auto & lc_metric : lane_changing_metrics) {
      if (stop_watch_.toc(__func__) >= lane_change_parameters_->time_limit) {
        RCLCPP_DEBUG(logger_, "Time limit reached and no safe path was found.");
        nero_report("time_limit");
        return false;
      }
      ++nc.lc;

      debug_metrics.lc_metrics.emplace_back(lc_metric, -1);

      const auto debug_print_lat = [&](const std::string & s) {
        RCLCPP_DEBUG(
          logger_, "%s | lc_time: %.5f | lon_acc: %.5f | lat_acc: %.5f | lc_len: %.5f", s.c_str(),
          lc_metric.duration, lc_metric.actual_lon_accel, lc_metric.lat_accel, lc_metric.length);
      };

      if (!check_length_diff(prep_metric.length, lc_metric.length, true)) {
        RCLCPP_DEBUG(logger_, "Skip: Change in lane changing length is less than threshold.");
        ++nc.skip;
        continue;
      }

      if (nero_tail_mode > 0) {
        // NERO_LC_TAIL_LAZY: this candidate built without its target-lane tail (1), or both ways with the base deciding (2)
        auto & nero_st = nero_tl::stats();
        const auto nero_tail_run = [&](const LaneChangePath & c, std::string & msg) -> int {
          try {
            return check_candidate_path_safety(c, target_objects) ? 1 : 0;
          } catch (const std::exception & e) {
            msg = e.what();
            return 2;
          }
        };
        const auto nero_tail_warn = [&](const char * what, const std::string & detail) {
          static uint64_t n = 0;
          if (++n > 40 && n % 50 != 0) return;
          RCLCPP_WARN(
            logger_,
            "[NERO_LC_TAIL_LAZY] MISMATCH %s (#%lu): search %lu candidate %zu (prepare %.3f s %.3f m, lane changing %.3f s "
            "%.3f m, lat acc %.3f), ego v %.3f: %s",
            what, static_cast<unsigned long>(n), static_cast<unsigned long>(nero_st.searches), candidate_paths.size(),
            prep_metric.duration, prep_metric.length, lc_metric.duration, lc_metric.length, lc_metric.lat_accel,
            common_data_ptr_->get_ego_speed(), detail.c_str());
        };
        nero_tl::Info nero_ti;
        int nero_out = 0;
        std::string nero_msg;
        // the prediction's longest arc past the nominal lane-changing end (it does not cap its length where it caps its
        // speed) is kept too
        const double nero_pred_len = nero_tail_pred_len(
          common_data_ptr_, prep_metric.actual_lon_accel, prep_metric.duration, prep_metric.velocity,
          lc_metric.actual_lon_accel, lc_metric.duration);
        const double nero_tail_margin_c =
          std::max(nero_tail_margin, std::min(120.0, nero_pred_len - (prep_metric.length + lc_metric.length) + 8.0));
        if (nero_tail_mode == 1) {
          std::optional<LaneChangePath> nero_built_opt;  // (a default-constructed candidate draws a shift-line uuid)
          try {
            NERO_TAIL_PROF(lazy_build)
            nero_built_opt = utils::lane_change::nero_lazy_candidate_path(
              common_data_ptr_, prep_metric, lc_metric, prepare_segment, sorted_lane_ids, shift_length, nero_tail_margin_c,
              nero_ti);
          } catch (const std::exception & e) {
            debug_print_lat(std::string("Reject: ") + e.what());
            if (nc.rej++ == 0) nc.rej_msg = e.what();
            continue;
          }
          auto & nero_built = *nero_built_opt;
          if (nero_ti.head) {
            NERO_TAIL_PROF(cert)
            // may the safety check run on the cut path? if not, on the base candidate (the tail appended first)
            if (const char * why = nero_tail_cert(nero_built, nero_ti, common_data_ptr_, nero_stand_start())) {
              nero_tail_count_cert(why);
              utils::lane_change::nero_lazy_append_tail(nero_built, nero_ti);
            }
          }
          candidate_paths.push_back(std::move(nero_built));
          const size_t nero_idx = candidate_paths.size() - 1;
          debug_metrics.lc_metrics.back().second = static_cast<int>(nero_idx);
          {
            NERO_TAIL_PROF(lazy_check)
            const NeroTailCtxScope nero_scope(&candidate_paths[nero_idx], &nero_ti);
            nero_out = nero_tail_run(candidate_paths[nero_idx], nero_msg);
          }
          // the candidates that leave the search get their tail: the safe one, the forced one / the ones the markers draw
          if (nero_ti.head && (nero_out == 1 || nero_idx < nero_tail_keep)) {
            ++(nero_out == 1 ? nero_st.done_accept : nero_st.done_keep);
            utils::lane_change::nero_lazy_append_tail(candidate_paths[nero_idx], nero_ti);
          }
        } else {
          // check mode: the base candidate (it decides), the lazy one beside it
          LaneChangePath nero_base;
          bool nero_base_ok = true;
          std::string nero_base_msg;
          try {
            nero_base = utils::lane_change::get_candidate_path(
              common_data_ptr_, prep_metric, lc_metric, prepare_segment, sorted_lane_ids, shift_length);
          } catch (const std::exception & e) {
            nero_base_ok = false;
            nero_base_msg = e.what();
          }
          LaneChangePath nero_lazy;
          bool nero_lazy_ok = true;
          std::string nero_lazy_msg;
          try {
            nero_lazy = utils::lane_change::nero_lazy_candidate_path(
              common_data_ptr_, prep_metric, lc_metric, prepare_segment, sorted_lane_ids, shift_length, nero_tail_margin_c,
              nero_ti);
          } catch (const std::exception & e) {
            nero_lazy_ok = false;
            nero_lazy_msg = e.what();
          }
          ++nero_st.chk_cands;
          if (nero_base_ok != nero_lazy_ok || nero_base_msg != nero_lazy_msg) {
            ++nero_st.chk_exc;
            nero_tail_warn(
              "exception", "base '" + (nero_base_ok ? std::string("built") : nero_base_msg) + "' lazy '" +
                             (nero_lazy_ok ? std::string("built") : nero_lazy_msg) + "'");
          }
          if (!nero_base_ok) {
            debug_print_lat(std::string("Reject: ") + nero_base_msg);
            if (nc.rej++ == 0) nc.rej_msg = nero_base_msg;
            continue;
          }
          bool nero_on_head = nero_lazy_ok && nero_ti.head;
          if (nero_lazy_ok) {
            if (nero_ti.head) {
              const auto d_head = utils::lane_change::nero_lazy_diff(nero_base, nero_lazy, true);
              if (!d_head.empty()) {
                ++nero_st.chk_head;
                nero_tail_warn("points before the cut", d_head);
                nero_on_head = false;
              }
              auto with_tail = nero_lazy;
              auto ti2 = nero_ti;
              utils::lane_change::nero_lazy_append_tail(with_tail, ti2);
              const auto d_full = utils::lane_change::nero_lazy_diff(nero_base, with_tail, false);
              if (!d_full.empty()) {
                ++nero_st.chk_full;
                nero_tail_warn("with the tail", d_full);
              }
            } else {
              const auto d_full = utils::lane_change::nero_lazy_diff(nero_base, nero_lazy, false);
              if (!d_full.empty()) {
                ++nero_st.chk_full;
                nero_tail_warn("built the base way", d_full);
              }
            }
          }
          if (nero_on_head) {
            if (const char * why = nero_tail_cert(nero_lazy, nero_ti, common_data_ptr_, nero_stand_start())) {
              nero_tail_count_cert(why);  // mode 1 would append the tail and check the base candidate: nothing to compare
              nero_on_head = false;
            }
          }
          candidate_paths.push_back(std::move(nero_base));
          const size_t nero_idx = candidate_paths.size() - 1;
          debug_metrics.lc_metrics.back().second = static_cast<int>(nero_idx);
          if (!nero_on_head) {
            nero_out = nero_tail_run(candidate_paths[nero_idx], nero_msg);
          } else {
            // the base run (real), then the lazy run on the debug entries as they were before it; one clock reading
            auto & clk = nero_tail_clock();
            clk.now = clock_.now().seconds();
            clk.frozen = true;
            const auto dbg_before = lane_change_debug_.collision_check_objects;
            nero_out = nero_tail_run(candidate_paths[nero_idx], nero_msg);
            auto dbg_base = lane_change_debug_.collision_check_objects;
            const auto queue_base = nero_tail_queue_snapshot(this);
            lane_change_debug_.collision_check_objects = dbg_before;
            int lazy_out = 0;
            std::string lazy_msg;
            {
              const NeroTailCtxScope nero_scope(&nero_lazy, &nero_ti);
              lazy_out = nero_tail_run(nero_lazy, lazy_msg);
            }
            const auto dbg_lazy = std::move(lane_change_debug_.collision_check_objects);
            lane_change_debug_.collision_check_objects = std::move(dbg_base);
            nero_tail_queue_restore(this, queue_base);
            clk.frozen = false;
            ++nero_st.chk_verdicts;
            std::string why;
            if (lazy_out != nero_out || lazy_msg != nero_msg) {
              ++nero_st.chk_verdict;
              const char * names[3] = {"unsafe", "SAFE", "thrown"};
              nero_tail_warn(
                "verdict", std::string("base ") + names[nero_out] + " '" + nero_msg + "' lazy " + names[lazy_out] + " '" +
                             lazy_msg + "'");
            } else if (!nero_tail_same_debug(lane_change_debug_.collision_check_objects, dbg_lazy, why)) {
              ++nero_st.chk_debug;
              nero_tail_warn("debug entries", why);
            }
          }
        }
        const LaneChangePath & nero_cand = candidate_paths.back();
        if (nero_out == 1) {
          debug_print_lat("ACCEPT!!!: it is valid and safe!");
          nero_report("ACCEPT");
          return true;
        }
        if (nero_out == 2) {
          debug_print_lat(std::string("Reject: ") + nero_msg);
          ++nc.thrown;
          nc.thrown_msg = nero_msg;
          nero_report("thrown");
          return false;
        }
        if (nc.unsafe++ == 0) {
          char b[96];
          std::snprintf(
            b, sizeof(b), "T %.1f/%.1f v_prep %.2f: ", prep_metric.duration, lc_metric.duration,
            nero_cand.info.velocity.prepare);
          nc.unsafe_msg = b + nero_first_unsafe(lane_change_debug_.collision_check_objects);
        }
        debug_print_lat("Reject: sampled path is not safe.");
        continue;
      }

      LaneChangePath candidate_path;
      try {
        NERO_TAIL_PROF(base_build)
        candidate_path = utils::lane_change::get_candidate_path(
          common_data_ptr_, prep_metric, lc_metric, prepare_segment, sorted_lane_ids, shift_length);
      } catch (const std::exception & e) {
        debug_print_lat(std::string("Reject: ") + e.what());
        if (nc.rej++ == 0) nc.rej_msg = e.what();
        continue;
      }

      // NERO_LC_WAIT_FAST: the candidate moved into the list and checked there (the base copies it in and checks the local)
      const bool nero_moved = nero_wait_fast::mode() > 0;
      if (nero_moved) {
        candidate_paths.push_back(std::move(candidate_path));
      } else {
        candidate_paths.push_back(candidate_path);
      }
      const LaneChangePath & nero_cand = nero_moved ? candidate_paths.back() : candidate_path;
      debug_metrics.lc_metrics.back().second = static_cast<int>(candidate_paths.size()) - 1;

      try {
        NERO_TAIL_PROF(base_check)
        if (check_candidate_path_safety(nero_cand, target_objects)) {
          debug_print_lat("ACCEPT!!!: it is valid and safe!");
          nero_report("ACCEPT");
          return true;
        }
      } catch (const std::exception & e) {
        debug_print_lat(std::string("Reject: ") + e.what());
        ++nc.thrown;
        nc.thrown_msg = e.what();
        nero_report("thrown");
        return false;
      }

      if (nc.unsafe++ == 0) {
        char b[96];
        std::snprintf(
          b, sizeof(b), "T %.1f/%.1f v_prep %.2f: ", prep_metric.duration, lc_metric.duration,
          nero_cand.info.velocity.prepare);
        nc.unsafe_msg = b + nero_first_unsafe(lane_change_debug_.collision_check_objects);
      }
      debug_print_lat("Reject: sampled path is not safe.");
    }
  }

  RCLCPP_DEBUG(logger_, "No safety path found.");
  nero_report("none");
  return false;
}

bool NormalLaneChange::check_candidate_path_safety(
  const LaneChangePath & candidate_path, const lane_change::TargetObjects & target_objects) const
{
  NCF_SEG(30, "cs.total");
  const auto is_stuck = common_data_ptr_->transient_data.is_ego_stuck;
  if (utils::lane_change::has_overtaking_turn_lane_object(
        common_data_ptr_, filtered_objects_.target_lane_trailing)) {
    throw std::logic_error("Ego is nearby intersection, and there might be overtaking vehicle.");
  }

  // NERO_LC_DELAY_NO_ROOM=<m> (streamjoin job 2026-10-27): for a change made from the waiting place with two or more
  // changes due (NERO_LC_MULTI_STAND_PREPARE's flag) or one continuing it, a stopped target-lane car delays the change
  // only if the change could still be made after passing it: its far end + <m> before the latest change start.
  // Upstream's exemption (is_near_end: the car's centre within one change's buffer of the lane end) misses a car just
  // before that: 10-26e #28 / #29 (sim c28) the curb-parked 97db75 6 m before the right turn held change 2 for 2.7-3.0 s
  // at 41986 s 40 in 5 of 5 runs (a knife edge on the candidate's length) although no change fits after it. The car stays
  // in the collision check (the parked RSS). Unset = the car.
  static const double no_room_margin = [] {
    const char * v = std::getenv("NERO_LC_DELAY_NO_ROOM");
    return v != nullptr ? std::atof(v) : -1.0;
  }();
  auto delay_objects = filtered_objects_.target_lane_leading.stopped;
  if (no_room_margin >= 0.0 && (nero_stand_start() || nero_continues_change())) {
    const double latest_start = common_data_ptr_->transient_data.dist_to_terminal_start;
    delay_objects.erase(
      std::remove_if(
        delay_objects.begin(), delay_objects.end(),
        [&](const auto & o) {
          return o.dist_from_ego + 0.5 * o.shape.dimensions.x + no_room_margin > latest_start;
        }),
      delay_objects.end());
  }
  if (
    !is_stuck && utils::lane_change::is_delay_lane_change(
                   common_data_ptr_, candidate_path, delay_objects,
                   lane_change_debug_.collision_check_objects)) {
    throw std::logic_error(
      "Ego is not stuck and parked vehicle exists in the target lane. Skip lane change.");
  }

  const auto lc_start_velocity = candidate_path.info.velocity.prepare;
  const auto min_lc_velocity = lane_change_parameters_->trajectory.min_lane_changing_velocity;
  constexpr double margin = 0.1;
  // path is unsafe if it exceeds target lane boundary with a high velocity
  if (
    lane_change_parameters_->safety.enable_target_lane_bound_check &&
    lc_start_velocity > min_lc_velocity + margin &&
    // NERO_LC_TAIL_LAZY: a candidate built the lazy way: its own points up to the cut, the tail's verdict from its
    // centerline's shared flags (the same test on the same poses); any other candidate as before
    (nero_tail_info_of(candidate_path) != nullptr
       ? utils::lane_change::nero_lazy_exceeds_bound(
           common_data_ptr_, candidate_path, *nero_tail_info_of(candidate_path),
           planner_data_->parameters.vehicle_info)
       : utils::lane_change::path_footprint_exceeds_target_lane_bound(
           common_data_ptr_, candidate_path.shifted_path.path, planner_data_->parameters.vehicle_info))) {
    throw std::logic_error("Path footprint exceeds target lane boundary. Skip lane change.");
  }

  // NERO_LC_QUEUE: the queue verdict of this candidate (nullopt = not active: the car's check below); its standstill ends
  // NERO_LC_PASSED_CLEAR's footprint sweep
  std::optional<PathSafetyStatus> nero_queue_verdict;
  double nero_queue_stop = -1.0;
  if (nero_queue_on()) {
    nero_queue_verdict = nero_queue_path_check(
      candidate_path, target_objects, false, lane_change_debug_.collision_check_objects, &nero_queue_stop);
  }

  // NERO_LC_PASSED_CLEAR=<m> (mainlane 2026-11-11): a STOPPED object in the target lane whose front is no longer ahead of
  // ego's front is dropped by filter_target_lane_objects (neither leading nor trailing), so no check looks at it: a change
  // back into the lane of a wall / parked car just passed started beside its end and swept the robot's body 0.59 m past
  // its corner (sim lc05 drv_close r26, the keep-right return after avoidance by lane change); past the middle of a longer
  // object it would turn into it. Keep the robot's footprint along the candidate (from ego to 5 m past the end of its lane
  // changing) at least <m> from every such object (within 30 m behind). Unset = the car.
  {
    static const double passed_clear = [] {
      const char * v = std::getenv("NERO_LC_PASSED_CLEAR");
      return v != nullptr ? std::atof(v) : -1.0;
    }();
    if (passed_clear > 0.0 && candidate_path.path.points.size() >= 2) {
      using utils::path_safety_checker::filter::velocity_filter;
      const auto & lanes_polygon = *common_data_ptr_->lanes_polygon_ptr;
      const auto stopped_th = common_data_ptr_->lc_param_ptr->safety.th_stopped_object_velocity;
      // the dropped ones (others) and the leading stopped ones beside the robot (a wall whose far end is still just ahead of
      // ego's front counts as leading: sim r40 returned past its end at 0.59 m with them only checked by the RSS polygons)
      std::vector<const ExtendedPredictedObject *> passed;
      const auto consider = [&](const auto & objs) {
        for (const auto & o : objs) {
          if (o.dist_from_ego < -30.0 || o.dist_from_ego - 0.5 * o.shape.dimensions.x > 5.0) continue;
          if (!velocity_filter(o.initial_twist, -std::numeric_limits<double>::epsilon(), stopped_th)) continue;
          if (boost::geometry::disjoint(o.initial_polygon, lanes_polygon.target)) continue;
          passed.push_back(&o);
        }
      };
      consider(filtered_objects_.others);
      consider(filtered_objects_.target_lane_leading.stopped);
      consider(filtered_objects_.target_lane_leading.stopped_at_bound);
      if (!passed.empty()) {
        const auto & pts = candidate_path.path.points;
        const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
        const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
        const auto & lc_end = candidate_path.info.lane_changing_end.position;
        double s_end = 0.0;
        for (size_t i = i0 + 1; i < pts.size(); ++i) {
          s_end += autoware_utils::calc_distance2d(pts.at(i - 1), pts.at(i));
          if (autoware_utils::calc_distance2d(pts.at(i).point.pose.position, lc_end) < 1.0) break;
        }
        if (nero_queue_on() && nero_queue_verdict && nero_queue_stop >= 0.0) {
          s_end = std::min(s_end, nero_queue_stop);  // NERO_LC_QUEUE: the sweep ends at the prediction's standstill
        }
        double s = 0.0;
        double min_d = std::numeric_limits<double>::max();
        for (size_t i = i0; i < pts.size() && s <= s_end; ++i) {
          if (i > i0) s += autoware_utils::calc_distance2d(pts.at(i - 1), pts.at(i));
          const auto fp = utils::lane_change::get_ego_footprint(pts.at(i).point.pose, vi);
          for (const auto * o : passed) {
            min_d = std::min(min_d, static_cast<double>(boost::geometry::distance(fp, o->initial_polygon)));
          }
        }
        if (min_d < passed_clear) {
          if (nero_lc_debug_every("passed_clear", 500)) {
            RCLCPP_INFO(
              logger_, "[NERO_LC_PASSED] candidate rejected: %.2f m from a stopped object just passed (< %.2f), %zu such",
              min_d, passed_clear, passed.size());
          }
          throw std::logic_error("NERO: a stopped object just passed is too close to the lane change path.");
        }
      }
    }
  }

  if (nero_queue_on() && nero_queue_verdict) {
    nero_queue_note_candidate();  // NERO_LC_QUEUE: this candidate's log line (one line per cycle, see updateLaneChangeStatus)
    return nero_queue_verdict->is_safe;
  }

  if ((target_objects.empty()) || candidate_path.path.points.empty()) {
    RCLCPP_DEBUG(logger_, "There is nothing to check.");
    return true;
  }

  constexpr size_t decel_sampling_num = 1;
#ifdef NERO_LC_COLL_PROF
  const auto ego_predicted_paths = [&] {
    NCF_SEG(32, "cs.convert");
    return utils::lane_change::convert_to_predicted_paths(common_data_ptr_, candidate_path, decel_sampling_num);
  }();
#else
  const auto ego_predicted_paths = utils::lane_change::convert_to_predicted_paths(
    common_data_ptr_, candidate_path, decel_sampling_num);
#endif

  const auto safety_check_with_normal_rss = isLaneChangePathSafe(
    candidate_path, ego_predicted_paths, target_objects,
    common_data_ptr_->lc_param_ptr->safety.rss_params, lane_change_debug_.collision_check_objects);

  // NERO_LC_DEBUG (log only, streamjoin job): from a stand with two or more changes due, per prepare duration (0.3 s): the
  // verdict and the first unsafe object (who holds the start: front / rear, rss and minimum gaps, predicted gap)
  // (streamjoin2: also for the change continuing a flagged change: who holds the second change, tagged "cont")
  if ((nero_stand_start() || nero_continues_change()) && !ego_predicted_paths.empty()) {
    const auto & info = candidate_path.info;
    const std::string key = std::string(nero_stand_start() ? "stand_cand_" : "cont_cand_") +
                            std::to_string(static_cast<int>(info.duration.prepare * 10.0 + 0.5));
    if (nero_lc_debug_every(key, 300)) {
      std::string why = "-";
      for (const auto & [uuid, d] : lane_change_debug_.collision_check_objects) {
        if (d.is_safe) continue;
        char b2[200];
        std::snprintf(
          b2, sizeof(b2), "%s %s front %d rss %.1f min_lon %.1f gap %.1f", boost::uuids::to_string(uuid).substr(0, 6).c_str(),
          d.unsafe_reason.c_str(), d.is_front ? 1 : 0, d.rss_longitudinal, d.inter_vehicle_distance,
          autoware_utils::calc_distance2d(d.expected_ego_pose, d.expected_obj_pose));
        why = b2;
        break;
      }
      RCLCPP_INFO(
        logger_, "[NERO_LC_STAND] %s T %.1f v_prep %.2f lc_v %.2f t_split %.1f safe %d | %s",
        nero_stand_start() ? "stand" : "cont", info.duration.prepare,
        info.velocity.prepare, info.terminal_lane_changing_velocity,
        nero_time_to_lc_start(candidate_path, ego_predicted_paths.front(), getEgoPosition()),
        safety_check_with_normal_rss.is_safe ? 1 : 0, why.c_str());
    }
  }

  bool nero_safe = safety_check_with_normal_rss.is_safe;
  if (!nero_safe && is_stuck) {
    const auto safety_check_with_stuck_rss = isLaneChangePathSafe(
      candidate_path, ego_predicted_paths, target_objects,
      common_data_ptr_->lc_param_ptr->safety.rss_params_for_stuck,
      lane_change_debug_.collision_check_objects);
    nero_safe = safety_check_with_stuck_rss.is_safe;
  }

  // NERO_LC_STAND_PASSER (1): near a stand a frenet candidate the stock prediction clears is judged again on the approved check's rebuilt
  // prediction (s3: only then, so a wait where every candidate is unsafe costs what it costs the car; the same RSS sets, the stuck set
  // only when the stock verdict needed it)
  if (
    nero_safe && nero_stand_passer_v() > 0.0 && nero_approved_pred_fix() && getEgoVelocity() < nero_stand_passer_v() &&
    candidate_path.type == lane_change::PathType::FrenetPlanner && !ego_predicted_paths.empty()) {
    const double res = lane_change_parameters_->safety.collision_check.prediction_time_resolution;
    auto pp = ego_predicted_paths;
    const double prep = nero_rebuild_approved_prediction(pp.front(), candidate_path, getEgoPose(), getEgoVelocity(), res);
    if (prep >= 0.0) {
      for (size_t k = 1; k < pp.size(); ++k) pp[k] = pp.front();
      nero_prep_override = prep;
      bool safe2 = isLaneChangePathSafe(
                     candidate_path, pp, target_objects, common_data_ptr_->lc_param_ptr->safety.rss_params,
                     lane_change_debug_.collision_check_objects)
                     .is_safe;
      if (!safe2 && is_stuck && !safety_check_with_normal_rss.is_safe) {
        safe2 = isLaneChangePathSafe(
                  candidate_path, pp, target_objects, common_data_ptr_->lc_param_ptr->safety.rss_params_for_stuck,
                  lane_change_debug_.collision_check_objects)
                  .is_safe;
      }
      nero_prep_override = -1.0;
      if (nero_lc_debug_every("stand_passer_pred", 1000)) {
        RCLCPP_INFO(logger_, "[NERO_LC_STAND_PASSER] frenet candidate judged on the rebuilt prediction at v %.2f: %zu poses, end %.1f s, "
          "prepare left %.1f s: %s", getEgoVelocity(), pp.front().size(),
          pp.front().empty() ? 0.0 : static_cast<double>(pp.front().back().time), prep, safe2 ? "safe" : "unsafe");
      }
      nero_safe = safe2;
    }
  }
  return nero_safe;
}

std::optional<PathWithLaneId> NormalLaneChange::compute_terminal_lane_change_path() const
{
  const auto & transient_data = common_data_ptr_->transient_data;
  const auto dist_to_terminal_start = transient_data.dist_to_terminal_start;
  const auto min_lc_velocity = lane_change_parameters_->trajectory.min_lane_changing_velocity;
  const auto current_velocity = getEgoVelocity();

  PathWithLaneId prepare_segment;
  try {
    if (!utils::lane_change::get_prepare_segment(
          common_data_ptr_, prev_module_output_.path, dist_to_terminal_start, prepare_segment)) {
      RCLCPP_DEBUG(logger_, "failed to get valid prepare segment for terminal LC path");
      return std::nullopt;
    }
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(logger_, "failed to get terminal LC path: %s", e.what());
    return std::nullopt;
  }

  // t = 2 * d / (v1 + v2)
  const auto duration_to_lc_start =
    2.0 * dist_to_terminal_start / (current_velocity + min_lc_velocity);
  const auto lon_accel = std::invoke([&]() -> double {
    if (duration_to_lc_start < calculation::eps) {
      return 0.0;
    }
    return std::clamp(
      (min_lc_velocity - current_velocity) / duration_to_lc_start,
      lane_change_parameters_->trajectory.min_longitudinal_acc,
      lane_change_parameters_->trajectory.max_longitudinal_acc);
  });
  const auto vel_on_prep = current_velocity + lon_accel * duration_to_lc_start;
  const LaneChangePhaseMetrics prep_metric(
    duration_to_lc_start, dist_to_terminal_start, vel_on_prep, lon_accel, lon_accel, 0.0);

  if (terminal_lane_change_path_) {
    terminal_lane_change_path_->info.set_prepare(prep_metric);
    if (prepare_segment.points.empty()) {
      terminal_lane_change_path_->path = terminal_lane_change_path_->shifted_path.path;
      return terminal_lane_change_path_->path;
    }
    prepare_segment.points.pop_back();
    terminal_lane_change_path_->path =
      utils::combinePath(prepare_segment, terminal_lane_change_path_->shifted_path.path);
    return terminal_lane_change_path_->path;
  }

  const auto & lane_changing_start_pose = prepare_segment.points.back().point.pose;
  const auto & target_lanes = common_data_ptr_->lanes_ptr->target;
  const auto shift_length =
    lanelet::utils::getLateralDistanceToClosestLanelet(target_lanes, lane_changing_start_pose);

  const auto dist_lc_start_to_end_of_lanes = calculation::calc_dist_from_pose_to_terminal_end(
    common_data_ptr_, common_data_ptr_->lanes_ptr->target_neighbor,
    prepare_segment.points.back().point.pose);

  const auto max_lane_changing_length = std::invoke([&]() {
    double max_length = transient_data.dist_to_terminal_end - prep_metric.length;
    return std::min(
      max_length, dist_lc_start_to_end_of_lanes - transient_data.next_dist_buffer.min);
  });

  const auto max_path_velocity = prepare_segment.points.back().point.longitudinal_velocity_mps;
  constexpr double lane_changing_lon_accel{0.0};
  const auto lane_changing_metrics = calculation::calc_shift_phase_metrics(
    common_data_ptr_, shift_length, prep_metric.velocity, max_path_velocity,
    lane_changing_lon_accel, max_lane_changing_length, false);  // NERO_LC_GRADUAL: the car's shape at the terminal

  const auto sorted_lane_ids = utils::lane_change::get_sorted_lane_ids(common_data_ptr_);

  LaneChangePath candidate_path;
  for (const auto & lc_metric : lane_changing_metrics) {
    try {
      candidate_path = utils::lane_change::get_candidate_path(
        common_data_ptr_, prep_metric, lc_metric, prepare_segment, sorted_lane_ids, shift_length);
    } catch (const std::exception & e) {
      continue;
    }
    terminal_lane_change_path_ = candidate_path;
    return candidate_path.path;
  }

  return std::nullopt;
}

namespace
{
// NERO_LC_HOLD_V=<m/s> (+ NERO_LC_HOLD_OVERHANG, default 0.6 m; NERO_LC_HOLD_SAFE_CYCLES, default 5): after approval,
// while ego is slow and essentially still in its own lane, an approved lane change that turns unsafe is HELD — ego
// stays stopped on the merge path — and resumes only after the strict (execution) safety check has passed for N
// consecutive cycles. Upstream re-checks with the looser abort/cancel set and resumes on the first safe cycle (its
// stop "is not working properly" by its own comment): lc_mixed:1 stopped at the line for a closing car, resumed one
// cycle later and crawled into the path of a 20 km/h car 25 m behind -> collision.
struct NeroHold
{
  double v{-1.0};
  double overhang{0.6};
  int safe_cycles{5};
};
const NeroHold & nero_hold()
{
  static const NeroHold h = [] {
    NeroHold r;
    if (const char * v = std::getenv("NERO_LC_HOLD_V")) r.v = std::atof(v);
    if (const char * v = std::getenv("NERO_LC_HOLD_OVERHANG")) r.overhang = std::atof(v);
    if (const char * v = std::getenv("NERO_LC_HOLD_SAFE_CYCLES")) r.safe_cycles = std::max(1, std::atoi(v));
    return r;
  }();
  return h;
}
struct NeroHoldState
{
  bool holding{false};
  int unsafe_n{0};
  int safe_n{0};
  int reach{-1};  // NERO_LC_HOLD_REACH: -1 not judged for this hold, 0 the stop is out of reach, 1 it is reachable
  std::chrono::steady_clock::time_point last{};
};
std::unordered_map<const void *, NeroHoldState> & nero_hold_states()
{
  static std::unordered_map<const void *, NeroHoldState> m;
  return m;
}
}  // namespace

namespace
{
// NERO_LC_QUEUE=<v_q m/s>,<g_front m>,<t_front s>,<g_rear m>,<closing m/s>,<hold_s s>[,<g_stop m>[,<keep_gf m>]] (mainlane-19 2026-11-15, LCQUEUE step 1, option A;
// design research/lcqueue/FABLE_LCQ.md section 3). King Rd South change 1 (field 11-08 13:57): a right change at a lane end beside a
// target-lane queue crawling at ~1 m/s. Every change was predicted at >= min_lane_changing_velocity (2.0 m/s); the approved re-check
// (the rebuilt prediction to 2 s past the change) caught up the slow car ahead and cancelled, a new candidate (judged with a shorter,
// launch-capped prediction) was accepted again: an approve / cancel loop every ~1.1 s and a stand until the queue cleared (hold run
// 1115-175011: 24 s with a slot held open). With the switch, while the robot is near the terminal start, <= NERO_LC_HOLD_V (2.5 m/s)
// and the target-lane car ahead in its line L (rear within 15 m) has been <= v_q over the last 1 s (ACTIVE, a route change only):
// - ONE ego prediction for the candidate and the approved path: along the path from the robot, every 0.05 s, v = min(path speed, v_q,
//   v0 + NERO_LC_PRED_LAUNCH_ACC t, v_follow), v_follow = the largest speed whose front-rule need (below) still fits the predicted gap
//   to L (L carried at its measured speed with its measured slowing only), to 2 s past the lane-changing end or to the standstill
//   behind a standing L;
// - front rule (the robot is the rear car once its footprint is in L's lane): every predicted pose from the predicted lane-leave on
//   needs gap(t) >= need(v, v_L) = max(v x 1.0 + v^2 / 5 - v_L^2 / 12, g_front + t_front x max(v, v_L)) (robot reaction 0.5 + 0.5 s,
//   2.5 m/s2, L stopping at 6 m/s2) on the same L model as v_follow (lc19a used the stock is_colliding on all of L's predicted paths:
//   a low-confidence left-change path of L into the robot's lane said "WAIT front" at a 9 m gap, run 1115-183657 49.7 s);
//   rear rule on F (the target-lane car behind, its front within 30 m of the tail), measured motion only:
//   none / HOLDING (its gap has not shrunk faster than <closing> over <hold_s>, gap >= <g_rear>, not faster than the robot + 0.3 m/s;
//   latched, revoked the cycle it fails, re-accepted only after a full <hold_s> again) / FAR (a moving car passing NERO_LC_R79_REAR's
//   S_crit at the predicted lane-leave); anything else = WAIT rear;
// - option A: a path is SAFE only if its prediction gets the body centre past the line (COMMITTED) before its standstill behind L,
//   else WAIT astride: the robot never starts into the slot of a standing queue, it moves sideways only while the change completes;
//   behind a STANDING L (< 0.3 m/s) the need's base gap is max(g_front, <g_stop>), <g_stop> (default 3.2 m) = where the robot really
//   stops: obstacle_stop keeps min_behavior_stop_margin 3.0 m along the path once the queue's own stop point is near (lc19a run
//   1115-184138 brake_ahead: predicted COMMITTED 0.4 s before a standstill 2.0 m behind L, really stopped by obstacle_stop 3.2 m behind
//   it ASTRIDE for 40 s, the pickup passed at 0.48 m);
// - L and F leave the stock RSS lists of that path; every other object keeps today's checks (the execution RSS on both sides: no
//   abort / strict flip at the near-terminal boundary); F HOLDING is a NERO_LC_R79_SHIELD blocker; prepare durations <= 0.5 s;
// - the approved path: WAIT rear, WAIT astride (it cannot commit before its stop behind L) and WAIT front while L stops hold the robot
//   on its path at once (in its lane or astride); WAIT other: astride at once, in its lane on the 2nd cycle; a WAIT front with L moving
//   only caps the speed (no stop); no cancel / abort while held, released after NERO_LC_HOLD_SAFE_CYCLES safe cycles (F must hold
//   again for <hold_s> first);
//   COMMITTED finishes; the output speed is capped by the same v_follow (<= v_q) with a stop point behind a standing L
//   (obstacle_stop / obstacle_cruise untouched).
// Log: [NERO_LC_QUEUE] every cycle while ACTIVE ("inactive: <reason>" once a second near the terminal). Unset = the car.
struct NeroQueueCfg
{
  double v_q{-1.0};
  double g_front{2.0};
  double t_front{1.0};
  double g_rear{2.5};
  double closing{0.3};
  double hold_s{1.0};
  double g_stop{3.2};
  double keep_gf{15.0};  // 8th field (lcuturnl 2026-11-30): L's gap that keeps an APPROVED change under the queue rule
};
const NeroQueueCfg & nero_queue_cfg()
{
  static const NeroQueueCfg c = [] {
    NeroQueueCfg r;
    if (const char * e = std::getenv("NERO_LC_QUEUE")) {
      std::sscanf(
        e, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &r.v_q, &r.g_front, &r.t_front, &r.g_rear, &r.closing, &r.hold_s, &r.g_stop,
        &r.keep_gf);
    }
    r.keep_gf = std::max(15.0, r.keep_gf);
    r.g_front = std::max(0.0, r.g_front);
    r.t_front = std::max(0.0, r.t_front);
    r.hold_s = std::max(0.2, r.hold_s);
    return r;
  }();
  return c;
}
// NERO_LC_QUEUE_PACE=<zone m>[,<dv m/s>[,<floor m/s>[,<ease m/s2>[,<keep s>[,<soft 0|1>]]]]] (mainlc-16 2026-12-08, QUEUE S5QUEUE-1208, qp1;
// design /work/ahmed/mainlc/s5/QUEUE_PACE.md). Needs NERO_LC_QUEUE. S5 bench q_long (run 1208-223833, the car's build): the robot
// passed a U-turn queue moving ~2 m/s at 5.56 m/s, crawled the last 15 m at 1.2 m/s and stood at its terminal stop; the queue rule's
// HOLDING test (the follower's gap not shrinking, the follower not faster than the robot + 0.3 m/s) can never pass for a robot that
// stands or crawls beside a moving queue, so it stood until a driver stopped for it. With the switch, while a ROUTE change waits for
// approval within <zone> m of its terminal start and a slow MOVING queue car was the car ahead in the target lane within <keep> s
// (within 20 m of the nose, <= min(v_q, NERO_LC_HOLD_V + 0.3) over 1 s; it or the car beside / just behind >= 0.5 m/s), the waiting output gets ONE more speed
// cap (min with every other cap and stop, eased at <ease> <= 1.0 m/s2, never a hard brake), from the SLOT beside the robot = the
// target-lane cars whose centres are next ahead (L) and next behind (F) of the robot's body centre:
// - the slot fits (L's rear to F's front, less 2 s of F's closing on L, >= the front need at L's speed + 0.3 m + the robot + g_rear
//   + 0.3 m; 0.6 m of hysteresis; no F: it fits): RIDE at max(L's speed + up to 0.7 m/s while the robot is behind its place, F's
//   speed, <floor>), never above v_follow (the queue rule's own following speed behind L, <= v_q); nearer L than the need: DROP_IN,
//   L's 2.5 s mean speed - min(<dv>, 0.2 + 0.5 x the shortfall) until L has pulled ahead;
// - it does not fit: DROP, F's mean speed - <dv> (not below <floor>; 0 beside a car slower than <floor> + 0.3): F passes, the next
//   slot comes alongside. The robot only ever falls back along the queue: no gap is forced, nobody is cut off;
// - L more than 20 m ahead / none inside <keep> s: KEEP, NERO_LC_HOLD_V - 0.1 (no sprint between two waves of the queue).
// Riding in a slot the robot is as fast as its follower, so the EXISTING rule can see F HOLDING and judge the change as today.
// Also with the switch: (1) the queue mode may be ACTIVE inside <zone> while pacing is engaged or an approved change is under the
// queue rule (every other condition of ACTIVE unchanged; its candidates there have the car's shape, never NERO_LC_GRADUAL's gentle
// ones, as near the terminal start); (2) an approved change under the queue rule stays <= NERO_LC_HOLD_V - 0.1
// until COMMITTED (it stays in the rule's speed range); (3) <soft> = 1 (default): inside <zone> but not yet near the terminal start,
// an unsafe queue verdict with the body still in its lane does not latch the queue hold (a stand mid-road beside a moving queue):
// the car's own handling of an unsafe approved change decides there (cancel / return, then pacing again); 0 = the queue hold.
// Standing queue, fast lane, empty lane, no L: nothing is capped. Never raises a speed, never approves, no check is loosened.
// qp2 (fields 7, 8; run 1208-232749 q_long with qp1: the rule approved with L 2.1 m ahead, on the approved path obstacle_stop
// (stop_margin 5.0 m to L's footprint now, any car slower than 3.0 / 3.5 m/s; the rule's own v_follow was 0 too) stood the robot
// in its lane, the moving F closed, the change was cancelled):
// <os> = obstacle_stop's stop margin (m, default 5.0; 0 = off). Behind an L that obstacle_stop stops for (its 1 s max < 3.5 m/s):
// - the robot's place in the slot is obstacle_stop's RELEASE distance: g_f >= <os> + 0.4 + d_free(v), d_free(v) = v^2 / 2 + v / 2 =
//   the smoother's way to shed v (normal.min_acc -1.0, min_jerk -1.0), v = the riding speed there; the slot fits only with that
//   need + g_rear, RIDE never goes nearer (v <= the speed whose d_free fits g_f - <os> - 0.2);
// - inside the zone, not yet near the terminal start, a CANDIDATE is "WAIT front (obstacle_stop release)" while L's rear is
//   nearer than <os> + 0.2 + d_free(max(the robot's speed, a near F's speed)) (a standing L: + the way to COMMITTED): the rule
//   approves only where the approved path does not make obstacle_stop stop the robot now. One more hold, nothing is loosened;
// - an approved change there, until COMMITTED, is capped at the speed whose d_free fits g_f - <os> - 0.2 (not below 0.3 m/s:
//   the standstill behind L is obstacle_stop's), eased: the robot follows L at the release distance instead of running into the stop.
// <fa> (m/s2, default 0.3; 0 = off): in the same place a candidate is "WAIT rear (F speeds up)" while F (within 15 m) gained
// more than <fa> over the last ~1 s (runs 1208-233242 / 1208-234020: approved at a start-up, F was faster a second later).
// qp3 (fields 9, 10; mainlc-18 2026-12-09; both unset / 0 = qp2 exactly). Stress runs with qp2: r_q_long_c 1209-010349 (a courteous
// driver q14 stood 20 s for the robot, but q13 was between them: the robot rode beside q13 for 12 s (DROP_IN tracks L's mean speed,
// the cap 0.50 was run at 0.83 m/s) and the gap behind q13 came 1.3 s after q14 had given up), q_long_cl 1209-010933 and
// r_q_long_c seed 2 1209-012322 (the car's own check approved at 3.0 m/s behind a queue car 17 m ahead that was slowing / with a
// queue car beside; 2 s later 'approved path unsafe', abort from 0.2-0.3 m, the courteous driver lost).
// <fb> (m/s2, <= 1.0; 0 = off): FALL_BACK = the robot lets one queue car go ahead and takes the slot behind it, when that slot is
// held open:
//   A. the slot fits but L is too near (qp2's DROP_IN) and the car behind either stands (>= 1 s, >= g_rear behind the tail) with at
//      least 13 m free between L's rear and its front (more than the widest jam gap: it is not waiting for room, it yields), or
//      there is none within 30 m;
//   B. F comes up from behind (moving, more than 0.3 m/s faster than the robot or closing, its front within 10 m of the tail) and
//      the car behind F stands (>= 1 s) with at least 13 m free between them: F passes first, then A behind it.
//   The cap is the RELEASE speed behind that car instead of a speed tracking it: 0 until its rear is <os> + 0.4 m ahead of the
//   nose (B: until it has passed), then the speed whose stopping way fits the room to obstacle_stop's stop point (the queue rule's
//   v_follow behind a faster car), so the robot stands with the lamp on, the car pulls ahead at its own speed, and the robot is
//   rolling at the release distance when the rule can approve. Braked at <fb> (the smoother's normal limits), and ANCHORED AT THE
//   ROBOT: every other cap here is written as max(cap, sqrt(v0^2 - 2 a s)) from the nearest path point with v0 = the robot's own
//   speed of this cycle, so the path's limit at the robot is always the robot's speed and the cap starts on the next point (1 m
//   path grid from the robot: ~1.7 m ahead on the trajectory); the smoother (10 dense points of 0.2 s x v, then 4 m steps) sees
//   the cap inside its dense reach only above 1.7 m / 2 s = 0.85 m/s and then holds its speed (a stop: while d_free(v) < 1.7 m) =
//   the 0.83 m/s run under the 0.50 cap of 1209-010349 55.6-61 s and the 0.51 m/s creep under cap 0.00 at 43-45 s. FALL_BACK writes
//   max(cap, v0 - 0.3) on the nearest point and the two behind it; its stand (cap 0) is ONE stop point fixed on the road, at the
//   smoother's stopping way + 0.5 s x v + 0.3 m from where the stand began, tracked like the terminal stop (1209-010349 84-92 s:
//   0.85 m/s -> 0, command >= -0.8 m/s2), never more than 0.4 m behind the robot (the controller's overshoot stop is -3.4 m/s2
//   from 0.5 m). At most 12 s per car, then qp2's law (no long stand mid-road).
// <vd> (m/s; 0 = off): inside the zone, not yet near the terminal start, with pacing engaged, a candidate is approved by the car's
//   OWN check (the queue rule not active) only if the target-lane car ahead (the rule's L and the slot's L, rear within 40 m) is
//   (1) at least <vd> faster than the robot, (2) its rear at least the queue rule's front need ahead of the nose (behind a car
//   obstacle_stop stops for also <os> + 0.2 + d_free(the robot's speed)), (3) not a queue car in a wave inside the rule's place
//   (robot <= NERO_LC_HOLD_V, rear within 15 m, its 1 s max speed in v_q .. v_q + 1.5), and (4) no car passes the robot (F faster
//   than the robot + 0.3 with its front less than 1 m behind the tail) or is let pass (FALL_BACK). Else WAIT: the pace cap settles
//   the robot behind that car and the queue rule, whose prediction follows it, judges. A refusal only: no check is loosened.
// qp4 (field 11; mainlc-20 2026-12-09; unset / 0 = qp3 exactly). Stress run q_long_c seed 2 with qp3, 1209-033131: the queue started up
// beside the robot (L q10 4.2 -> 4.5 m/s, pulling away: <vd> no longer refused), the car behind in the slot (q11, 5.8-6.1 m behind the
// tail) gained 0.74-0.76 m/s2 (2.90 -> 3.16 m/s) while the robot was still easing to the RIDE cap (3.36 -> 3.18 m/s): slower than the
// robot at that moment, so the car's own check let it out (NERO_LC_R79 "3 of 3 pass S_crit: RSS skipped"; NERO_LC_REAR_ACCEL's 0.8 m/s2
// was not reached before 26.91 s) on 5 cycles, approval 26.02 s; 0.6 s later q11 was 0.8 m/s faster ('approved path unsafe'), abort
// from 0.02 m at 27.11 s, a second request. The same window was open in the passes (seed 0 1209-021824: one safe cycle at 25.71 s,
// then REAR_ACCEL read 0.80 at 25.81 s): 0.74-0.80 m/s2 is the bench queue's start-up, on either side of that threshold by chance.
// <ra> (m/s2; 0 = off): in the same place as <vd> (inside the zone, not yet near the terminal start, pacing engaged, the queue rule not
//   active, a CANDIDATE), the car's own check does not approve while the car behind (the slot's F and the rule's F: moving >= 0.5 m/s,
//   its front within 15 m of the tail, beside the robot included) gained more than <ra> over its newest sample >= 0.8 s old (the
//   measure of <fa>, which holds the queue rule's candidates in the same way): "WAIT rear (the car's own check ...: <id> speeds up
//   behind)". It ends ~0.2 s after that car stops gaining (a yield: at once). A refusal only: no check is loosened, no cap changes.
// Log: "[NERO_LC_QUEUE_PACE] <phase> | L .. | F .. | ego .. | cap .. | why" every cycle it caps (RIDE / DROP_IN / DROP / KEEP /
// FALL_BACK waiting, GO approved), "idle" once a second inside the zone with a target-lane car near, "cand | .. WAIT front (the
// car's own check: ..)" for <vd>, "cand | .. WAIT rear (the car's own check: ..)" for <ra>, "on:" once.
// Unset = the car (not one value changes).
struct NeroQueuePaceCfg
{
  double zone{-1.0};
  double dv{1.0};
  double floor{0.5};
  double ease{0.8};
  double keep{12.0};
  int soft{1};
  double os{5.0};
  double fa{0.3};
  double fb{0.0};  // qp3: FALL_BACK's braking (0 = off)
  double vd{0.0};  // qp3: the car's own check approves only behind a car this much faster than the robot (0 = off)
  double ra{0.0};  // qp4: the car's own check waits while the car behind gained more than this over ~1 s (0 = off)
  double pu{0.0};  // qp5 (lcperfect-12): PASS_UP, at most this long per car (s); 0 = off
  bool on() const { return zone > 0.0 && nero_queue_cfg().v_q > 0.0; }
};
const NeroQueuePaceCfg & nero_queue_pace_cfg()
{
  static const NeroQueuePaceCfg c = [] {
    NeroQueuePaceCfg r;
    if (const char * e = std::getenv("NERO_LC_QUEUE_PACE")) {
      double soft = 1.0;
      std::sscanf(
        e, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &r.zone, &r.dv, &r.floor, &r.ease, &r.keep, &soft, &r.os, &r.fa, &r.fb,
        &r.vd, &r.ra, &r.pu);
      r.soft = soft > 0.5 ? 1 : 0;
      r.dv = std::clamp(r.dv, 0.2, 2.0);
      r.floor = std::clamp(r.floor, 0.0, 1.5);
      r.ease = std::clamp(r.ease, 0.2, 1.0);
      r.keep = std::clamp(r.keep, 1.0, 60.0);
      r.os = std::clamp(r.os, 0.0, 10.0);
      r.fa = std::clamp(r.fa, 0.0, 5.0);
      r.fb = std::clamp(r.fb, 0.0, 1.0);
      r.vd = std::clamp(r.vd, 0.0, 5.0);
      r.ra = std::clamp(r.ra, 0.0, 5.0);
      r.pu = std::clamp(r.pu, 0.0, 30.0);
      if (r.on()) {
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_QUEUE_PACE] on: a waiting route change within %.0f m of its terminal start paces beside a slow moving target-lane "
          "queue (drop back at %.2f m/s below the cars, not below %.2f m/s, eased at %.2f m/s2, kept %.0f s after the last queue car; "
          "soft %d; obstacle_stop release %.1f m, F speeding up %.2f m/s2; fall back %.2f m/s2, the car's own check behind a car "
          "%.2f m/s faster and not while the car behind gains %.2f m/s2 [0 = off]): a speed cap and more holds in the zone, the queue "
          "rule decides as before",
          r.zone, r.dv, r.floor, r.ease, r.keep, r.soft, r.os, r.fa, r.fb, r.vd, r.ra);
        if (r.pu > 0.0) {
          RCLCPP_INFO(
            rclcpp::get_logger("lane_change"),
            "[NERO_LC_QUEUE_PACE] on: qp5 PASS_UP %.0f s - the car ahead stands with >= %.0f m free ahead of it (it yields): the robot "
            "drives past it at the pace speed to the slot it holds, at most %.0f s per car",
            r.pu, 13.0, r.pu);
        }
      } else if (r.zone > 0.0) {
        RCLCPP_WARN(rclcpp::get_logger("lane_change"), "[NERO_LC_QUEUE_PACE] set but NERO_LC_QUEUE is not: off");
      }
    }
    return r;
  }();
  return c;
}
bool nero_queue_pace_on()
{
  return nero_queue_pace_cfg().on();
}
// NERO_LC_QUEUE_PACE <os>: the way the smoother needs to shed the speed v before a stop point (normal.min_acc -1.0, min_jerk -1.0),
// and its inverse (the speed whose way fits `room`)
double nero_queue_pace_dfree(const double v)
{
  const double u = std::max(0.0, v);
  return 0.5 * u * u + 0.5 * u;
}
double nero_queue_pace_v_os(const double room)
{
  return room <= 0.0 ? 0.0 : -0.5 + std::sqrt(0.25 + 2.0 * room);
}
constexpr double kNeroPaceOsBuf = 0.4;   // pacing places the robot this far past the release distance
constexpr double kNeroPaceOsGate = 0.2;  // the candidate hold / the caps keep this much
constexpr double kNeroPaceOsV = 3.5;     // obstacle_stop stops for cars below this (obstacle_velocity_threshold_from_stop)
constexpr double kNeroPaceYieldRoom = 13.0;  // qp3: a standing car with this much free ahead of it is not waiting for room (jam gaps <= 10 m)
constexpr double kNeroPaceFbMax = 12.0;      // qp3: FALL_BACK at most this long for one car (s)
constexpr double kNeroPaceFbLead = 0.3;      // qp3: FALL_BACK's cap is anchored this far below the robot's speed (m/s)
constexpr double kNeroPaceFbStopGap = 0.3;   // qp3: FALL_BACK's stop point: this far past the smoother's stopping way (m)
constexpr double kNeroPaceFbStopBack = 0.4;  // qp3: ... and never further behind a robot that ran over it (m; the controller's
                                             // overshoot stop: weak -0.8 m/s2 from 0.3 m, strong -3.4 m/s2 from 0.5 m)
constexpr double kNeroPaceWaveV = 1.5;       // qp3 <vd>: a queue car in a wave: its 1 s max speed up to v_q + this
// NERO_LC_R79_REAR's S_crit parameters (a, t_react, t_gap) for the FAR test (a <= 0 / unset: 2.5, as the R79 block's default)
const std::array<double, 3> & nero_queue_r79()
{
  static const std::array<double, 3> p = [] {
    std::array<double, 4> q{-1.0, 0.4, 1.0, 0.0};
    if (const char * e = std::getenv("NERO_LC_R79_REAR")) {
      std::sscanf(e, "%lf,%lf,%lf,%lf", &q[0], &q[1], &q[2], &q[3]);
    }
    return std::array<double, 3>{q[0] > 0.0 ? q[0] : 2.5, q[1], q[2]};
  }();
  return p;
}
// the front rule's need behind L (get_collided_polygons' formula with the queue set: max(RSS distance, min longitudinal length))
// the base gap: g_front, behind a standing L (< 0.3 m/s) max(g_front, g_stop) = where obstacle_stop really stops the robot
double nero_queue_base_gap(const double v_l)
{
  const auto & c = nero_queue_cfg();
  return v_l < 0.3 ? std::max(c.g_front, c.g_stop) : c.g_front;
}
double nero_queue_need(const double v, const double v_l)
{
  const auto & c = nero_queue_cfg();
  const double rss = v * 1.0 + v * v / (2.0 * 2.5) - v_l * v_l / (2.0 * 6.0);
  return std::max(rss, nero_queue_base_gap(v_l) + c.t_front * std::max(v, v_l));
}
// v_follow: the largest speed (<= v_q) whose need fits the gap d to L's rear (0.1 m margin); 0 = none (wait)
double nero_queue_v_follow(const double d, const double v_l)
{
  const auto & c = nero_queue_cfg();
  const double room = d - 0.1;
  const double g = nero_queue_base_gap(v_l);
  if (g + c.t_front * std::max(0.0, v_l) > room) return 0.0;
  double v = c.v_q;
  if (c.t_front > 1e-6) v = std::min(v, (room - g) / c.t_front);
  const double q = room + v_l * v_l / 12.0;  // v x 1.0 + v^2 / 5 <= q
  if (q <= 0.0) return 0.0;
  v = std::min(v, 2.5 * (-1.0 + std::sqrt(1.0 + 0.8 * q)));
  return std::max(0.0, v);
}
// the queue prediction (FABLE_LCQ 3.2): nero_rebuild_approved_prediction's structure with the queue speed law
struct NeroQueuePred
{
  std::vector<PoseWithVelocityStamped> pp;
  std::vector<std::array<double, 2>> gap;  // per pose of pp: (L's rear - the robot's nose along the lane, L's speed): the front rule
  std::vector<std::array<double, 2>> lim;  // (arc from the robot, min(v_q, v_follow)) per 0.05 s step: the output cap
  double prep_left{0.0};                   // the time to the lane-changing start (0 once past it)
  double t_end{0.0};
  double s_stop{-1.0};   // arc from the robot to the standstill behind a standing L (< 0: none)
  double cap_now{-1.0};  // min(v_q, v_follow) at the robot now
};
NeroQueuePred nero_queue_prediction(
  const LaneChangePath & lcp, const Pose & ego, const double v0_in, const double resolution, const double gf0,
  const double v_l0, const double a_l)
{
  NeroQueuePred r;
  const auto & c = nero_queue_cfg();
  const auto & pts = lcp.path.points;
  if (pts.size() < 2 || resolution <= 0.0) return r;
  std::vector<double> cum(pts.size(), 0.0);
  for (size_t i = 1; i < pts.size(); ++i) cum[i] = cum[i - 1] + autoware_utils::calc_distance2d(pts[i - 1], pts[i]);
  const double s_ego = std::max(0.0, nero_mu::calcSignedArcLength(pts, size_t{0}, ego.position));
  const double s_end = cum.back();
  const double s_lcs = nero_mu::calcSignedArcLength(pts, size_t{0}, lcp.info.lane_changing_start.position);
  const double s_lce = nero_mu::calcSignedArcLength(pts, size_t{0}, lcp.info.lane_changing_end.position);
  const double a = nero_pred_launch_acc();
  const auto v_plan = [&](const double s_q) {
    const size_t k = static_cast<size_t>(std::distance(cum.begin(), std::upper_bound(cum.begin(), cum.end(), s_q)));
    return std::max(0.0, static_cast<double>(pts.at(std::min(k, pts.size() - 1)).point.longitudinal_velocity_mps));
  };
  const double t_stop_l = a_l < -1e-3 ? std::max(0.0, v_l0) / -a_l : 1e9;
  const auto lead_gap_at = [&](const double t, double & v_l) {  // L's rear - the robot's nose at its start, at time t
    const double tt = std::min(t, t_stop_l);
    const double acc = a_l < -1e-3 ? a_l : 0.0;
    v_l = std::max(0.0, v_l0 + acc * tt);
    return gf0 + std::max(0.0, v_l0) * tt + 0.5 * acc * tt * tt;
  };
  double v_l = 0.0;
  double v = std::max(0.0, v0_in), s = s_ego, t = 0.0, next = resolution, t_prep = s >= s_lcs ? 0.0 : -1.0, t_lce = -1.0;
  const double gap0 = lead_gap_at(0.0, v_l);
  r.cap_now = std::min(c.v_q, nero_queue_v_follow(gap0, v_l));
  r.pp.emplace_back(0.0, ego, v);
  r.gap.push_back({gap0, v_l});
  r.lim.push_back({0.0, r.cap_now});
  constexpr double dt = 0.05;
  double vp = v_plan(s), s_vp = s;
  while (s < s_end - 0.01 && t < 30.0) {
    if (s - s_vp > 0.5) {
      vp = v_plan(s);
      s_vp = s;
    }
    const double vf = std::min(c.v_q, nero_queue_v_follow(lead_gap_at(t, v_l) - (s - s_ego), v_l));
    if (vf < 0.05 && v_l < 0.05) {  // standing behind a standing L: the prediction ends here
      r.s_stop = s - s_ego;
      break;
    }
    v = std::min({vp > 0.05 ? vp : 0.0, vf, v + a * dt});
    if (v <= 1e-3 && vp <= 0.05) break;  // the plan stops here: so does the prediction
    s += v * dt;
    t += dt;
    if (t_prep < 0.0 && s >= s_lcs) t_prep = t;
    if (t_lce < 0.0 && s >= s_lce) t_lce = t;
    r.lim.push_back({s - s_ego, vf});
    if (t + 1e-6 >= next) {
      r.pp.emplace_back(t, autoware::motion_utils::calcInterpolatedPose(pts, s), v);
      const double g = lead_gap_at(t, v_l) - (s - s_ego);
      r.gap.push_back({g, v_l});
      next += resolution;
    }
    if (t_lce >= 0.0 && t >= t_lce + 2.0) break;
  }
  if (r.s_stop >= 0.0 && t > static_cast<double>(r.pp.back().time) + 1e-3) {
    r.pp.emplace_back(t, autoware::motion_utils::calcInterpolatedPose(pts, s), 0.0);
    const double g = lead_gap_at(t, v_l) - (s - s_ego);
    r.gap.push_back({g, v_l});
  }
  r.t_end = t;
  r.prep_left = std::max(0.0, t_prep < 0.0 ? t : t_prep);
  return r;
}
// 10 Hz histories per object (as the R79 block's nero_hist), every target-lane vehicle near the robot (standing ones too)
struct NeroQueueHist
{
  std::deque<std::array<double, 4>> h;  // clock time, speed, g_f (its rear - the robot's nose), g_r (the robot's tail - its front)
  bool held{false};
  double held_since{-1.0};
  double revoked_at{-1e9};
};
std::unordered_map<std::string, NeroQueueHist> & nero_queue_hist()
{
  static std::unordered_map<std::string, NeroQueueHist> m;
  return m;
}
struct NeroQueueCar
{
  bool found{false};
  ExtendedPredictedObject o;
  std::string uid;
  std::string id{"-"};
  double v{0.0}, a{0.0}, gap{0.0}, lat{0.0}, closing{0.0}, held{0.0};
  int cls{0};  // F: 0 none, 1 far (per path), 2 holding, 3 closing, 4 new
};
constexpr int kNeroQueueIn = 0;
constexpr int kNeroQueueAstride = 1;
constexpr int kNeroQueueCommitted = 2;
// NERO_LC_QUEUE_PACE: one car of the slot beside the robot, and this cycle's pacing decision (filled only with the switch set)
struct NeroQueuePaceCar
{
  bool found{false};
  std::string uid;
  std::string id{"-"};
  double v{0.0}, v_avg{0.0}, v_max1{0.0}, span{0.0}, gf{0.0}, gr{0.0}, closing{0.0};
  double len{0.0};  // qp3
  double a{0.0};    // qp4 <ra>: its speed gain over the newest sample at least 0.8 s old (m/s2; as the rule's F.a)
};
struct NeroQueuePaceEval
{
  bool in_zone{false};
  bool engaged{false};
  NeroQueuePaceCar lead, fol;  // the cars whose centres are next ahead / next behind of the robot's body centre
  double need{0.0};            // the front need at L's speed + 0.3 m
  double cap{-1.0};            // the speed cap of this cycle (< 0: none)
  bool fb{false};              // qp3: FALL_BACK (braked at <fb>, the cap anchored at the robot)
  std::string phase{"idle"};
  std::string why{"-"};
};
struct NeroQueuePaceState
{
  double t_eval{-1e9};   // the last evaluation (a pause > 1 s: a new request, start again)
  double t_queue{-1e9};  // the last cycle with a slow moving queue car ahead
  std::string l_uid, f_uid, fit_key;
  bool fit{false};
  double last_idle_log{-1e9};
  std::string fb_uid;   // qp3: the car FALL_BACK lets go ahead, and since when
  double fb_t0{-1e9};
  std::string pu_uid;   // qp5: the standing yielder PASS_UP drives past, and since when
  double pu_t0{-1e9};
  double fb_stop_x{0.0}, fb_stop_y{0.0};  // qp3: FALL_BACK's stand: its stop point, fixed on the road while the stand lasts
  double fb_stop_t{-1e9};
};
std::unordered_map<const void *, NeroQueuePaceState> & nero_queue_pace_states()
{
  static std::unordered_map<const void *, NeroQueuePaceState> m;
  return m;
}
struct NeroQueueEval
{
  double t{-1e9}, obj_stamp{-1.0}, ego_x{0.0}, ego_y{0.0};
  bool active{false};
  bool zone_only{false};  // NERO_LC_QUEUE_PACE: ACTIVE inside the pace zone, not yet near the terminal start
  bool near_ts{false};    // qp3 <vd>: near the terminal start
  double lead_vmax{0.0};  // qp3 <vd>: L's 1 s max speed
  std::string why{"-"};
  NeroQueueCar lead, fol;
  int phase{kNeroQueueIn};
  double ego_v{0.0}, ego_lat{0.0}, over{0.0};
  NeroQueuePaceEval pace;
};
struct NeroQueueState
{
  NeroQueueEval ev;
  // the approved path's verdict of this cycle (isApprovedPathSafe -> evaluateApprovedPathWithUnsafeHysteresis)
  double appr_t{-1e9};
  bool appr_active{false};
  int appr_kind{0};  // 0 safe / GO, 1 hold at once, 2 speed cap only, 3 hold astride at once / in its lane on the 2nd cycle
  std::string appr_head, appr_tag, appr_tail;
  // the hold of the approved path
  bool hold{false};
  int unsafe_n{0};
  int safe_n{0};
  std::chrono::steady_clock::time_point last{};
  // the candidates of this cycle (one line per cycle)
  std::string cand_pending, cand_first, cand_safe;
  bool cand_pending_safe{false};
  int n_cand{0};
  int n_safe{0};
  double last_inactive_log{-1e9};
  double last_none_log{-1e9};
};
std::unordered_map<const void *, NeroQueueState> & nero_queue_states()
{
  static std::unordered_map<const void *, NeroQueueState> m;
  return m;
}
// F holding: a NERO_LC_R79_SHIELD blocker while the queue check runs isLaneChangePathSafe on the other objects
thread_local const ExtendedPredictedObject * nero_queue_shield = nullptr;
const char * nero_queue_phase_str(const int p)
{
  return p == kNeroQueueCommitted ? "COMMITTED" : (p == kNeroQueueAstride ? "ASTRIDE" : "IN");
}
const char * nero_queue_cls_str(const int c)
{
  switch (c) {
    case 1:
      return "far";
    case 2:
      return "holding";
    case 3:
      return "closing";
    case 4:
      return "new";
    default:
      return "none";
  }
}

// ---- NERO_LC_TAIL_LAZY (utils/nero_tail_lazy.hpp): the queue rule's speed, its per-cycle state, and the certificate ----
double nero_tail_queue_v()
{
  return nero_queue_cfg().v_q;
}
std::shared_ptr<void> nero_tail_queue_snapshot(const void * self)
{
  return std::make_shared<NeroQueueState>(nero_queue_states()[self]);
}
void nero_tail_queue_restore(const void * self, const std::shared_ptr<void> & snapshot)
{
  nero_queue_states()[self] = *std::static_pointer_cast<NeroQueueState>(snapshot);
}
void nero_tail_count_cert(const char * why)
{
  auto & st = nero_tl::stats();
  ++st.cert_fail;
  const std::string w(why);
  if (w == "nearest") {
    ++st.cert_nearest;
  } else if (w == "ego") {
    ++st.cert_ego;
  } else if (w == "arc") {
    ++st.cert_arc;
  } else if (w == "passed") {
    ++st.cert_passed;
  } else if (w == "queue") {
    ++st.cert_queue;
  } else if (w == "delay") {
    ++st.cert_delay;
  } else if (w == "along") {
    ++st.cert_along;
  } else {
    ++st.cert_short;
  }
}

// The longest arc convert_to_predicted_path(s) asks of a candidate's path beyond ego (its own loops, the same
// expressions): the travelled length at every prediction time of the prepare and the lane-changing phase. < 0: none.
double nero_tail_pred_len(
  const lane_change::CommonDataPtr & cd, const double prepare_acc, const double prepare_time, const double v_prepare,
  const double lane_changing_acc, const double lane_changing_time)
{
  const auto & lc = *cd->lc_param_ptr;
  const auto & bpp = *cd->bpp_param_ptr;
  const double v0 = cd->get_ego_speed();
  const double duration = prepare_time + lane_changing_time;  // info.duration.sum()
  const double resolution = lc.safety.collision_check.prediction_time_resolution;
  if (!(resolution > 1e-6) || !(duration < 1e4)) return -1.0;
  constexpr size_t deceleration_sampling_num = 1;  // check_candidate_path_safety's
  const double min_acc = std::min(lane_changing_acc, bpp.min_acc);
  const size_t sampling_num = std::abs(min_acc - lane_changing_acc) > 1e-3 ? deceleration_sampling_num : 1;
  const double acc_resolution = (min_acc - lane_changing_acc) / static_cast<double>(sampling_num);
  double max_len = 0.0;
  for (size_t k = 0; k < sampling_num; ++k) {
    const double acc = lane_changing_acc + static_cast<double>(k) * acc_resolution;
    for (double t = 0.0; t < prepare_time; t += resolution) {
      max_len = std::max(max_len, v0 * t + 0.5 * prepare_acc * t * t);
    }
    const double lane_changing_velocity = std::clamp(v0 + prepare_acc * prepare_time, 0.0, v_prepare);
    const double offset = v0 * prepare_time + 0.5 * prepare_acc * prepare_time * prepare_time;
    for (double t = prepare_time; t < duration; t += resolution) {
      const double delta_t = t - prepare_time;
      max_len = std::max(max_len, lane_changing_velocity * delta_t + 0.5 * acc * delta_t * delta_t + offset);
    }
  }
  return max_len;
}

// May check_candidate_path_safety run on the candidate as cut (ti.head)? nullptr = yes: every read it makes of the
// candidate's path ends before the cut and no nearest-point search can end in the missing tail (TAIL.md, one item per
// reader). Otherwise the reason; the caller then appends the tail first (the check runs on the base candidate).
const char * nero_tail_cert(
  const LaneChangePath & cand, const nero_tl::Info & ti, const lane_change::CommonDataPtr & cd, const bool stand_start)
{
  const auto & pts = cand.path.points;
  const size_t n = pts.size();
  if (!ti.head || !ti.canon || n < ti.guard + 4) return "short";
  const size_t n_int = n - ti.guard;  // the points a nearest search may end on (their neighbours are the base's too)
  const auto & lc = *cd->lc_param_ptr;
  const auto & bpp = *cd->bpp_param_ptr;
  const auto & info = cand.info;
  const auto & ego = cd->get_ego_pose();

  // (1) is_delay_lane_change -> isParkedObject searches the whole path for the point nearest each stopped object
  if (lc.delay.enable && lc.delay.check_only_parked_vehicle) return "delay";
  // (2) NERO_LC_MULTI_STAND_PREPARE: the prepare-phase RSS extends ego's polygon ALONG the path ("along_path")
  static const bool stand_prepare = [] {
    const char * v = std::getenv("NERO_LC_MULTI_STAND_PREPARE");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (stand_prepare && stand_start) return "along";

  // (3) nearest-point searches for ego, the lane-changing start and end over the whole path (findNearestIndex /
  // findNearestSegmentIndex / calcSignedArcLength / calcLateralOffset): the first minimum is among the first n_int points
  // when every later point of the base candidate (the guard points, the tail) is farther than that minimum
  double m_ego = std::numeric_limits<double>::max();
  for (const auto * q : {&ego.position, &info.lane_changing_start.position, &info.lane_changing_end.position}) {
    double m = std::numeric_limits<double>::max();
    for (size_t i = 0; i < n_int; ++i) {
      m = std::min(m, autoware_utils::calc_squared_distance2d(pts[i], *q));
    }
    if (!utils::lane_change::nero_lazy_tail_farther(ti, *q, m)) return "nearest";
    if (q == &ego.position) m_ego = m;
  }

  // (4) ego's first nearest index with soft constraints (convert_to_predicted_path): found within both thresholds (its
  // first pass), and no later point of the base candidate is within the distance threshold (the pass ends before them)
  const double thr = bpp.ego_nearest_dist_threshold;
  const double ythr = bpp.ego_nearest_yaw_threshold;
  const size_t idx = autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(pts, ego, thr, ythr);
  if (idx >= n_int) return "ego";
  const double d2 = autoware_utils::calc_squared_distance2d(pts[idx], ego.position);
  const double yaw = autoware_utils::calc_yaw_deviation(pts[idx].point.pose, ego);
  if (!(d2 <= thr * thr * (1.0 - 1e-9)) || !(std::abs(yaw) <= ythr - 1e-9)) return "ego";
  if (!utils::lane_change::nero_lazy_tail_farther(ti, ego.position, std::max(m_ego, thr * thr))) return "ego";

  // (5) convert_to_predicted_path(s): calcInterpolatedPose(path, ego's arc + the travelled length) for every prediction
  // time; past the path's last point it returns that point. The largest arc asked for must lie before the cut.
  {
    // ego's frenet length as convertToFrenetPoint has it (the segment of idx, the arc to it, the offset on it), with the
    // copy-free helpers: the comparison below has 1 mm to spare
    size_t seg_idx = idx;
    if (idx > 0 && nero_mu::calcLongitudinalOffsetToSegment(pts, idx, ego.position) <= 0.0) seg_idx = idx - 1;
    double s_ego = nero_mu::calcLongitudinalOffsetToSegment(pts, seg_idx, ego.position);
    for (size_t i = 0; i < seg_idx; ++i) s_ego += autoware_utils::calc_distance2d(pts[i], pts[i + 1]);
    const double max_len = nero_tail_pred_len(
      cd, info.longitudinal_acceleration.prepare, info.duration.prepare, info.velocity.prepare,
      info.longitudinal_acceleration.lane_changing, info.duration.lane_changing);
    double len3d = 0.0;
    for (size_t i = 0; i + 1 < n; ++i) {
      len3d += autoware_utils::calc_distance3d(pts[i].point.pose, pts[i + 1].point.pose);
    }
    if (!(max_len >= 0.0) || !(s_ego + max_len <= len3d - 1e-3)) return "arc";
  }

  // (6) NERO_LC_PASSED_CLEAR: its sweep ends at the first point after ego's nearest within 1 m of the lane-changing end;
  // without one it would run to the path's last point
  static const double passed_clear = [] {
    const char * v = std::getenv("NERO_LC_PASSED_CLEAR");
    return v != nullptr ? std::atof(v) : -1.0;
  }();
  if (passed_clear > 0.0) {
    const size_t i0 = autoware::motion_utils::findNearestIndex(pts, ego.position);
    bool found = false;
    for (size_t i = i0 + 1; i + 1 < n; ++i) {
      if (autoware_utils::calc_distance2d(pts[i].point.pose.position, info.lane_changing_end.position) < 1.0) {
        found = true;
        break;
      }
    }
    if (!found) return "passed";
  }

  // (7) NERO_LC_QUEUE: its prediction runs along the path until 2 s after the lane-changing end at no more than v_q
  // (or 30 s before it), reading the path's total length as its limit
  const double v_q = nero_tail_queue_v();
  if (v_q > 0.0) {
    double cum = 0.0;
    for (size_t i = 1; i < n; ++i) cum += autoware_utils::calc_distance2d(pts[i - 1], pts[i]);
    const double s_e = std::max(0.0, nero_mu::calcSignedArcLength(pts, size_t{0}, ego.position));
    const double s_lce = nero_mu::calcSignedArcLength(pts, size_t{0}, info.lane_changing_end.position);
    if (!(std::max(s_e, s_lce) + 2.1 * v_q + 0.1 <= cum - 0.02)) return "queue";
  }
  return nullptr;
}

// check mode: the collision-check debug entries of the lazy run against the base run's
bool nero_tail_same_debug(const CollisionCheckDebugMap & a, const CollisionCheckDebugMap & b, std::string & why)
{
  if (a.size() != b.size()) {
    why = "entries " + std::to_string(a.size()) + " vs " + std::to_string(b.size());
    return false;
  }
  for (const auto & [k, x] : a) {
    const auto it = b.find(k);
    if (it == b.end()) {
      why = "an entry of another object";
      return false;
    }
    const auto & y = it->second;
    const double u[9] = {x.rss_longitudinal,         x.inter_vehicle_distance,   x.expected_ego_pose.position.x,
                         x.expected_ego_pose.position.y, x.expected_obj_pose.position.x, x.expected_obj_pose.position.y,
                         x.forward_lon_offset,       x.backward_lon_offset,      x.lat_offset};
    const double w[9] = {y.rss_longitudinal,         y.inter_vehicle_distance,   y.expected_ego_pose.position.x,
                         y.expected_ego_pose.position.y, y.expected_obj_pose.position.x, y.expected_obj_pose.position.y,
                         y.forward_lon_offset,       y.backward_lon_offset,      y.lat_offset};
    if (
      x.is_safe != y.is_safe || x.is_front != y.is_front || x.unsafe_reason != y.unsafe_reason ||
      std::memcmp(u, w, sizeof(u)) != 0 || x.ego_predicted_path.size() != y.ego_predicted_path.size() ||
      x.obj_predicted_path.size() != y.obj_predicted_path.size()) {
      why = "entry " + boost::uuids::to_string(k).substr(0, 6) + " safe " + std::to_string(x.is_safe) + "/" +
            std::to_string(y.is_safe) + " reason '" + x.unsafe_reason + "'/'" + y.unsafe_reason + "' ego path " +
            std::to_string(x.ego_predicted_path.size()) + "/" + std::to_string(y.ego_predicted_path.size());
      return false;
    }
    for (size_t i = 0; i < x.ego_predicted_path.size(); ++i) {
      const auto & p = x.ego_predicted_path[i];
      const auto & q = y.ego_predicted_path[i];
      const double e[7] = {p.time, p.velocity, p.pose.position.x, p.pose.position.y, p.pose.position.z,
                           p.pose.orientation.z, p.pose.orientation.w};
      const double f[7] = {q.time, q.velocity, q.pose.position.x, q.pose.position.y, q.pose.position.z,
                           q.pose.orientation.z, q.pose.orientation.w};
      if (std::memcmp(e, f, sizeof(e)) != 0) {
        why = "entry " + boost::uuids::to_string(k).substr(0, 6) + " ego predicted pose " + std::to_string(i);
        return false;
      }
    }
  }
  return true;
}
}  // namespace

bool NormalLaneChange::nero_queue_on()
{
  return nero_queue_cfg().v_q > 0.0;
}

bool NormalLaneChange::nero_queue_eval() const
{
  auto & st = nero_queue_states()[this];
  auto & ev = st.ev;
  const auto & cfg = nero_queue_cfg();
  const double now = nero_tail_now(clock_);  // NERO_LC_TAIL_LAZY check mode: one reading per candidate pair; else the clock
  const auto & ego = getEgoPose();
  const double obj_stamp = (planner_data_ && planner_data_->dynamic_object)
                             ? rclcpp::Time(planner_data_->dynamic_object->header.stamp).seconds()
                             : -1.0;
  if (
    now >= ev.t && now - ev.t < 0.5 && ev.obj_stamp == obj_stamp && ev.ego_x == ego.position.x &&
    ev.ego_y == ego.position.y) {
    return ev.active;  // this cycle's evaluation (the same objects and ego pose: every candidate, the output, the approved check)
  }
  NeroQueueEval e;
  e.t = now;
  e.obj_stamp = obj_stamp;
  e.ego_x = ego.position.x;
  e.ego_y = ego.position.y;
  if (
    !common_data_ptr_ || !common_data_ptr_->is_data_available() || !common_data_ptr_->is_lanes_available() ||
    !common_data_ptr_->lanes_polygon_ptr || common_data_ptr_->lanes_polygon_ptr->current.empty() ||
    common_data_ptr_->lanes_polygon_ptr->target.empty()) {
    e.why = "no lanes";
    ev = e;
    return false;
  }
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const auto & lp = *common_data_ptr_->lanes_polygon_ptr;
  const auto & td = common_data_ptr_->transient_data;
  const double v_e = std::max(0.0, getEgoVelocity());
  const double nose = vi.max_longitudinal_offset_m;
  const double tail = -vi.rear_overhang_m;
  e.ego_v = v_e;
  e.ego_lat = td.target_lanes_ego_arc.distance;
  e.near_ts = td.is_ego_near_current_terminal_start;
  // the phase from the footprint: IN (inside its lanes), ASTRIDE (a corner over the line), COMMITTED (the body centre past it)
  {
    const auto fp = utils::lane_change::get_ego_footprint(ego, vi);
    for (const auto & p : fp.outer()) {
      const lanelet::BasicPoint2d q(p.x(), p.y());
      if (!boost::geometry::covered_by(q, lp.current)) {
        e.over = std::max(e.over, static_cast<double>(boost::geometry::distance(q, lp.current)));
      }
    }
    const double yaw = tf2::getYaw(ego.orientation);
    const double off = 0.5 * (nose + tail);
    const lanelet::BasicPoint2d centre(ego.position.x + off * std::cos(yaw), ego.position.y + off * std::sin(yaw));
    e.phase = e.over <= 0.0 ? kNeroQueueIn
                            : (boost::geometry::covered_by(centre, lp.current) ? kNeroQueueAstride : kNeroQueueCommitted);
  }
  // the target-lane vehicles near the robot: the leading lists, the trailing list and the dropped ones ('others': a standing car
  // behind is in no list) whose body is in the target lanes or the lanes leading into them
  std::vector<const ExtendedPredictedObject *> cars;
  const auto in_target = [&](const ExtendedPredictedObject & o) {
    if (!boost::geometry::disjoint(o.initial_polygon, lp.target)) return true;
    return std::any_of(lp.preceding_target.begin(), lp.preceding_target.end(), [&](const auto & poly) {
      return !boost::geometry::disjoint(o.initial_polygon, poly);
    });
  };
  const auto add = [&](const ExtendedPredictedObjects & objs) {
    for (const auto & o : objs) {
      if (o.dist_from_ego < -40.0 || o.dist_from_ego > 30.0) continue;
      if (!utils::path_safety_checker::filter::is_vehicle(o.classification) || !in_target(o)) continue;
      // NERO_LC_NEXT_LANE_SLOW: a slow car of the lane beyond (a line-hugger of the U-turn queue) is neither L nor F (twin s5d
      // c_stand on s2 1209-113424: the left-lane hugger q03, 0.37 m over the line, was F `closing` for 10 s)
      if (utils::lane_change::nero_next_lane_slow_skip(common_data_ptr_, o)) continue;
      cars.push_back(&o);
    }
  };
  add(filtered_objects_.target_lane_leading.moving);
  add(filtered_objects_.target_lane_leading.stopped);
  add(filtered_objects_.target_lane_leading.stopped_at_bound);
  add(filtered_objects_.target_lane_trailing);
  add(filtered_objects_.others);
  auto & hist = nero_queue_hist();
  if (hist.size() > 200) {  // forget cars not seen for 10 s
    for (auto it = hist.begin(); it != hist.end();) {
      it = (it->second.h.empty() || now - it->second.h.back()[0] > 10.0) ? hist.erase(it) : std::next(it);
    }
  }
  struct Seen
  {
    const ExtendedPredictedObject * o;
    std::string uid;
    double v, gf, gr;
    NeroQueueHist * h;
  };
  std::vector<Seen> seen;
  seen.reserve(cars.size());
  for (const auto * o : cars) {
    const double v = std::hypot(o->initial_twist.linear.x, o->initial_twist.linear.y);
    const double gf = o->dist_from_ego - 0.5 * o->shape.dimensions.x - nose;
    const double gr = tail - (o->dist_from_ego + 0.5 * o->shape.dimensions.x);
    const std::string uid = autoware_utils::to_hex_string(o->uuid);
    auto & h = hist[uid];
    if (!h.h.empty() && (now - h.h.back()[0] > 0.5 || now < h.h.back()[0])) {  // a hole in its history: start again
      h.h.clear();
      h.held = false;
      h.revoked_at = -1e9;
    }
    if (h.h.empty() || now - h.h.back()[0] >= 0.09) h.h.push_back({now, v, gf, gr});
    while (!h.h.empty() && now - h.h.front()[0] > 2.5) h.h.pop_front();
    seen.push_back({o, uid, v, gf, gr, &h});
  }
  // L: the nearest rear at or ahead of the robot's tail, in the robot's line in the target lane (its body within the robot's
  // width + 0.5 m of the target lane's centre: a car at the lane's edge is not followed, it stays in the stock check);
  // F: the nearest front behind the tail, within 30 m
  const Seen * lead = nullptr;
  const Seen * fol = nullptr;
  double lead_lat = 0.0;
  {
    std::vector<const Seen *> ahead;
    for (const auto & s : seen) {
      const double rear = s.o->dist_from_ego - 0.5 * s.o->shape.dimensions.x;
      const double front = s.o->dist_from_ego + 0.5 * s.o->shape.dimensions.x;
      if (rear >= tail) {
        ahead.push_back(&s);
      } else if (front < tail && s.gr <= 30.0 && (fol == nullptr || s.gr < fol->gr)) {
        fol = &s;
      }
    }
    std::sort(ahead.begin(), ahead.end(), [](const Seen * x, const Seen * y) { return x->gf < y->gf; });
    const auto & target_lanes = get_target_lanes();
    for (const auto * s : ahead) {
      const double lat = lanelet::utils::getArcCoordinates(target_lanes, s->o->initial_pose).distance;
      if (std::abs(lat) - 0.5 * s->o->shape.dimensions.y >= 0.5 * vi.vehicle_width_m + 0.5) continue;
      lead = s;
      lead_lat = lat;
      break;
    }
  }
  double lead_span = 0.0;
  double lead_vmax = 0.0;
  if (lead != nullptr) {
    auto & L = e.lead;
    L.found = true;
    L.o = *lead->o;
    L.uid = lead->uid;
    L.id = lead->uid.substr(0, 6);
    L.v = lead->v;
    L.gap = lead->gf;
    L.lat = lead_lat;
    const std::array<double, 4> * old = nullptr;  // the newest sample at least 0.8 s old: its measured acceleration
    lead_vmax = lead->v;
    for (const auto & s : lead->h->h) {
      if (now - s[0] <= 1.0 + 1e-3) lead_vmax = std::max(lead_vmax, s[1]);
      if (now - s[0] >= 0.8) old = &s;
    }
    L.a = old != nullptr ? (lead->v - (*old)[1]) / std::max(1e-3, now - (*old)[0]) : 0.0;
    lead_span = lead->h->h.empty() ? 0.0 : now - lead->h->h.front()[0];
    e.lead_vmax = lead_vmax;
  }
  if (fol != nullptr) {
    auto & F = e.fol;
    F.found = true;
    F.o = *fol->o;
    F.uid = fol->uid;
    F.id = fol->uid.substr(0, 6);
    F.v = fol->v;
    F.gap = fol->gr;
    auto & h = *fol->h;
    const std::array<double, 4> * old_hold = nullptr;  // the newest sample at least hold_s old
    const std::array<double, 4> * old_acc = nullptr;   // the newest sample at least 0.8 s old
    for (const auto & s : h.h) {
      if (now - s[0] >= cfg.hold_s - 0.05) old_hold = &s;
      if (now - s[0] >= 0.8) old_acc = &s;
    }
    F.a = old_acc != nullptr ? (fol->v - (*old_acc)[1]) / std::max(1e-3, now - (*old_acc)[0]) : 0.0;
    if (old_hold == nullptr) {
      F.cls = 4;  // no history yet (it just came / cut in): WAIT unless FAR
      h.held = false;
    } else {
      F.closing = ((*old_hold)[3] - fol->gr) / std::max(1e-3, now - (*old_hold)[0]);
      const bool holding_now = F.closing <= cfg.closing && fol->gr >= cfg.g_rear && fol->v <= v_e + 0.3;
      if (holding_now && (h.held || now - h.revoked_at >= cfg.hold_s)) {
        if (!h.held) h.held_since = now;
        h.held = true;
      } else {
        if (h.held) h.revoked_at = now;
        h.held = false;
      }
      F.cls = h.held ? 2 : 3;
      F.held = h.held ? now - h.held_since : 0.0;
    }
  }
  const double hold_v = nero_hold().v > 0.0 ? nero_hold().v : 2.5;
  // NERO_LC_QUEUE_PACE (see NeroQueuePaceCfg): the slot beside the robot and this cycle's speed cap; pace_zone = the queue mode may
  // be ACTIVE here although the robot is not yet near the terminal start. Switch unset: nothing below runs, pace_zone stays false.
  bool pace_zone = false;
  if (const auto & pc = nero_queue_pace_cfg(); pc.on()) {
    auto & ps = nero_queue_pace_states()[this];
    if (now < ps.t_eval || now - ps.t_eval > 1.0) ps = NeroQueuePaceState{};
    ps.t_eval = now;
    auto & P = e.pace;
    P.in_zone = type_ == LaneChangeModuleType::NORMAL && !nero_keep_right_discretionary() && td.dist_to_terminal_start <= pc.zone &&
                td.dist_to_terminal_start > -100.0;
    if (P.in_zone) {
      // the slot: target-lane cars (centre in the target lanes or the lanes leading in, not in the robot's own lanes) by their
      // centre against the robot's body centre; last cycle's L / F keep their side for 0.5 m (no flicker beside a car)
      const double c0 = 0.5 * (nose + tail);
      const Seen * ls = nullptr;
      const Seen * fs = nullptr;
      double l_pos = 0.0, f_pos = 0.0;
      const auto in_slot_lane = [&](const Seen & s) {
        const lanelet::BasicPoint2d c(s.o->initial_pose.position.x, s.o->initial_pose.position.y);
        if (boost::geometry::covered_by(c, lp.current)) return false;
        return boost::geometry::covered_by(c, lp.target) ||
               std::any_of(lp.preceding_target.begin(), lp.preceding_target.end(), [&c](const auto & poly) {
                 return boost::geometry::covered_by(c, poly);
               });
      };
      for (const auto & s : seen) {
        if (!in_slot_lane(s)) continue;
        const double pos = s.o->dist_from_ego + (s.uid == ps.l_uid ? 0.5 : (s.uid == ps.f_uid ? -0.5 : 0.0));
        if (pos >= c0) {
          if (ls == nullptr || pos < l_pos) {
            ls = &s;
            l_pos = pos;
          }
        } else if (s.gr <= 30.0 && (fs == nullptr || pos > f_pos)) {
          fs = &s;
          f_pos = pos;
        }
      }
      const auto fill = [&](const Seen & s, NeroQueuePaceCar & c) {
        c.found = true;
        c.uid = s.uid;
        c.id = s.uid.substr(0, 6);
        c.v = s.v;
        c.gf = s.gf;
        c.gr = s.gr;
        c.len = s.o->shape.dimensions.x;
        c.v_max1 = s.v;
        double sum = 0.0;
        const std::array<double, 4> * old = nullptr;  // the newest sample at least hold_s old: its closing on the robot's tail
        const std::array<double, 4> * old_a = nullptr;  // qp4 <ra>: the newest sample at least 0.8 s old: its speed gain
        for (const auto & q : s.h->h) {
          sum += q[1];
          if (now - q[0] <= 1.0 + 1e-3) c.v_max1 = std::max(c.v_max1, q[1]);
          if (now - q[0] >= cfg.hold_s - 0.05) old = &q;
          if (now - q[0] >= 0.8) old_a = &q;
        }
        c.a = old_a != nullptr ? (s.v - (*old_a)[1]) / std::max(1e-3, now - (*old_a)[0]) : 0.0;
        c.v_avg = s.h->h.empty() ? s.v : sum / static_cast<double>(s.h->h.size());
        c.span = s.h->h.empty() ? 0.0 : now - s.h->h.front()[0];
        c.closing = old != nullptr ? ((*old)[3] - s.gr) / std::max(1e-3, now - (*old)[0]) : 0.0;
      };
      if (ls != nullptr) fill(*ls, P.lead);
      if (fs != nullptr) fill(*fs, P.fol);
      ps.l_uid = P.lead.uid;
      ps.f_uid = P.fol.uid;
      const auto & L = P.lead;
      const auto & F = P.fol;
      constexpr double v_move = 0.5;   // a queue car that moves
      constexpr double r_ahead = 20.0;  // L within this of the nose
      constexpr double margin = 0.3;
      // a queue car the rule can take the robot in behind / ahead of: not faster than the follower HOLDING allows (the robot <=
      // NERO_LC_HOLD_V, the follower <= the robot + 0.3) and <= v_q, over the last second
      const double v_eng = std::min(cfg.v_q, hold_v + 0.3);
      const bool l_near = L.found && L.gf <= r_ahead;
      const bool l_slow = l_near && L.span >= 0.9 && L.v_max1 <= v_eng;
      if (l_slow && (L.v >= v_move || (F.found && F.gr <= 10.0 && F.v >= v_move && F.v_max1 <= v_eng))) ps.t_queue = now;
      P.engaged = now - ps.t_queue <= pc.keep;
      const auto drop = [&](const double v_car, const double d) {
        const double c = std::min(v_car, cfg.v_q) - d;
        return c >= pc.floor ? c : (v_car >= pc.floor + 0.3 ? pc.floor : 0.0);
      };
      char pw[160] = "";
      if (!P.engaged) {
        std::snprintf(
          pw, sizeof(pw), "%s", !l_near ? "no target-lane car within 20 m ahead"
                                        : (l_slow ? "the queue stands" : "the car ahead is not a slow queue car (1 s)"));
      } else if (!l_near) {
        P.phase = "KEEP";
        P.cap = hold_v - 0.1;
        std::snprintf(pw, sizeof(pw), "no car within 20 m ahead, a queue car %.1f s ago", now - ps.t_queue);
      } else {
        P.need = nero_queue_need(L.v, L.v) + margin;
        // <os>: behind a car obstacle_stop stops for, the place is obstacle_stop's release distance at the riding speed there
        const bool l_os = pc.os > 0.0 && L.v_max1 < kNeroPaceOsV;
        if (l_os) {
          const double v_m = std::min(std::max({L.v, F.found ? F.v : 0.0, pc.floor}), cfg.v_q);
          P.need = std::max(P.need, pc.os + kNeroPaceOsBuf + nero_queue_pace_dfree(v_m));
        }
        const double e_f = L.gf - P.need;
        bool fit = true;
        double s_pred = 0.0, s_need = 0.0;
        if (F.found) {
          s_need = P.need + cfg.g_rear + margin;
          s_pred = L.gf + F.gr - std::max(0.0, F.v_avg - L.v_avg) * 2.0;
          const std::string key = L.uid + "|" + F.uid;
          fit = s_pred >= s_need - ((key == ps.fit_key && ps.fit) ? 2.0 * margin : 0.0);
          ps.fit_key = key;
          ps.fit = fit;
        } else {
          ps.fit_key.clear();
          ps.fit = true;
        }
        if (!fit) {
          P.phase = "DROP";
          P.cap = drop(F.v_avg, pc.dv);
          std::snprintf(
            pw, sizeof(pw), "the slot %.1f m < %.1f m: %s", s_pred, s_need,
            F.v_avg < pc.floor + 0.3 ? "F stands, waiting for it to open" : "F passes first");
        } else if (e_f < 0.0) {
          P.phase = "DROP_IN";
          P.cap = drop(L.v_avg, std::clamp(0.2 + 0.5 * -e_f, 0.2, pc.dv));
          std::snprintf(
            pw, sizeof(pw), "the slot fits, L %.1f m too near%s: L pulls ahead", -e_f, l_os ? " for obstacle_stop's release" : "");
        } else {
          P.phase = "RIDE";
          const double up = std::clamp(0.5 * (e_f - margin), 0.0, 0.7);
          P.cap = std::min(std::max({L.v + up, F.found ? F.v : 0.0, pc.floor}), nero_queue_v_follow(L.gf, L.v));
          if (l_os) P.cap = std::min(P.cap, nero_queue_pace_v_os(L.gf - pc.os - kNeroPaceOsGate));
          std::snprintf(
            pw, sizeof(pw), "in the slot (%.1f m behind its place%s)", std::max(0.0, e_f - margin),
            l_os ? " = obstacle_stop's release" : "");
        }
      }
      // qp3 <fb> (see NeroQueuePaceCfg): FALL_BACK = let one queue car go ahead and take the slot held open behind it. It replaces
      // this cycle's phase and cap only; the pair, the slot test and 'engaged' above are qp2's. <fb> unset: nothing here runs.
      if (pc.fb > 0.0 && P.engaged) {
        const auto stood = [&](const NeroQueuePaceCar & c) { return c.found && c.span >= 0.9 && c.v_max1 < v_move; };
        std::string target;
        double cap_fb = 0.0;
        char fw[160] = "";
        // B: F comes up from behind and the car behind it holds a slot open: F passes first
        if (F.found && F.v >= v_move && F.gr <= 10.0 && (F.v > v_e + 0.3 || F.closing > cfg.closing)) {
          const Seen * f2s = nullptr;
          for (const auto & s : seen) {
            if (s.uid == F.uid || s.uid == L.uid || s.o->dist_from_ego >= fs->o->dist_from_ego || !in_slot_lane(s)) continue;
            if (f2s == nullptr || s.o->dist_from_ego > f2s->o->dist_from_ego) f2s = &s;
          }
          if (f2s != nullptr) {
            NeroQueuePaceCar f2;
            fill(*f2s, f2);
            const double room = f2.gr - F.gr - F.len;  // F's rear -> the front of the car behind it
            if (stood(f2) && room >= kNeroPaceYieldRoom) {
              target = F.uid;
              std::snprintf(
                fw, sizeof(fw), "F passes first: the car behind it (%s) stands with %.1f m open, the slot behind F", f2.id.c_str(),
                room);
            }
          }
        }
        // A: the slot fits, L is too near (qp2's DROP_IN), and the slot behind L is held open (F stands with room) or empty
        if (target.empty() && P.phase == "DROP_IN") {
          const double room = L.gf + (nose - tail) + F.gr;  // L's rear -> F's front
          if (!F.found || (stood(F) && F.gr >= cfg.g_rear && room >= kNeroPaceYieldRoom)) {
            const bool l_os = pc.os > 0.0 && L.v_max1 < kNeroPaceOsV;
            target = L.uid;
            cap_fb = std::min(
              nero_queue_v_follow(L.gf, L.v), l_os ? nero_queue_pace_v_os(L.gf - pc.os - kNeroPaceOsBuf) : cfg.v_q);
            if (cap_fb < 0.3) cap_fb = 0.0;  // no crawl below 0.3 m/s: stand (as the GO cap's 0.3)
            if (F.found) {
              std::snprintf(
                fw, sizeof(fw), "the slot behind L is open (F stands, %.1f m): L %.1f m too near, %s", room, P.need - L.gf,
                cap_fb > 0.0 ? "its release speed" : "standing until it is ahead");
            } else {
              std::snprintf(
                fw, sizeof(fw), "the slot behind L is open (no F): L %.1f m too near, %s", P.need - L.gf,
                cap_fb > 0.0 ? "its release speed" : "standing until it is ahead");
            }
          }
        }
        if (!target.empty()) {
          if (target != ps.fb_uid) {
            ps.fb_uid = target;
            ps.fb_t0 = now;
          }
          if (now - ps.fb_t0 <= kNeroPaceFbMax) {  // else qp2's law for this car (no long stand mid-road)
            P.phase = "FALL_BACK";
            P.cap = cap_fb;
            P.fb = true;
            std::snprintf(pw, sizeof(pw), "%s", fw);
          }
        }
      }
      // qp5 <pu> (lcperfect-12, uq02 beside_polite 1214-023823): PASS_UP = the car ahead (L*) stands with the room ahead of it open
      // (>= kNeroPaceYieldRoom from its front to the next target-lane car, or none within 30 m): it is holding the slot AHEAD of it for
      // the robot (a courteous stop; a jam car has <= 10 m). qp2 would cap the robot at 0 beside it ("F stands, waiting for it to
      // open", the slot behind it that its follower closes), which crept at 0.6 m/s for 8 s. PASS_UP caps at the KEEP speed (and
      // behind the next car at v_follow) so the robot drives past the yielder; the slot ahead of it is then the queue rule's / the
      // car's own check's as before. Never loosens a check; only while the robot can still be g_rear past the yielder's front
      // before the terminal start; at most <pu> s per car, then qp2's law. <pu> unset = 0: nothing here runs.
      if (pc.pu > 0.0 && P.engaged && !P.fb && l_near && ls != nullptr && L.span >= 0.9 && L.v_max1 < v_move) {
        const Seen * l2s = nullptr;
        for (const auto & s : seen) {
          if (s.uid == L.uid || s.o->dist_from_ego <= ls->o->dist_from_ego || !in_slot_lane(s)) continue;
          if (l2s == nullptr || s.o->dist_from_ego < l2s->o->dist_from_ego) l2s = &s;
        }
        NeroQueuePaceCar l2;
        if (l2s != nullptr) fill(*l2s, l2);
        const double room = l2.found ? l2.gf - L.gf - L.len : 1e9;  // L's front -> the next car's rear (none seen: open)
        const bool same = ps.pu_uid == L.uid;
        const double pass = L.gf + L.len + cfg.g_rear + (nose - tail);  // the nose's way until the tail is g_rear past L's front
        if (room >= kNeroPaceYieldRoom - (same ? 3.0 : 0.0) && pass <= td.dist_to_terminal_start) {
          if (!same) {
            ps.pu_uid = L.uid;
            ps.pu_t0 = now;
          }
          if (now - ps.pu_t0 <= pc.pu) {
            P.phase = "PASS_UP";
            P.cap = hold_v - 0.1;
            if (l2.found) P.cap = std::min(P.cap, std::max(0.3, nero_queue_v_follow(l2.gf, l2.v)));
            std::snprintf(
              pw, sizeof(pw), "L stands with %.1f m open ahead of it (%s): passing it to that slot, %.1f m to go", std::min(room, 99.9),
              l2.found ? l2.id.c_str() : "none", std::max(0.0, pass));
          }
        }
      }
      P.why = pw;
      pace_zone = P.engaged || st.appr_active || clock_.now().seconds() - st.appr_t < 0.5;
    }
  }
  // qp5 <pu> stage 2 (lcperfect-13, uq03 beside_polite 1214-025052): PASS_UP drove the robot past the standing yielder, which is now
  // the slot's F (behind the robot's body centre) holding the slot ahead of it; L (the next queue car) was 20-22 m ahead: > 15 m, so
  // the queue rule stayed inactive for the candidates and field 10 refused the car's own check ("L is not pulling away") -> every
  // candidate unsafe with no object for 8.5 s, approval 16.8 s. While F is that yielder (within 2 x <pu> s of the pass's start) the
  // candidates are judged under the queue rule with L up to keep_gf (NERO_LC_QUEUE 8th field), as an approved change already is: a
  // longer gap to L only gives the front rule more room; every rule of the queue check still applies (F judged from its own
  // motion). <pu> unset = 0: the limit is the car's.
  double nero_lead_lim = (st.appr_active || clock_.now().seconds() - st.appr_t < 0.5) ? cfg.keep_gf : 15.0;
  bool nero_pu_slot = false;
  if (const auto & pc = nero_queue_pace_cfg(); pc.on() && pc.pu > 0.0 && e.pace.in_zone && cfg.keep_gf > nero_lead_lim) {
    const auto & ps = nero_queue_pace_states()[this];
    // ... and only once the robot's rear is g_rear past the yielder's front (uq04 1214-031053: PU_SLOT from the yielder's centre
    // behind the robot's centre, g_r 0.0 at 9.1 s: the queue rule, whose F was the car behind the yielder, approved at 8.2 s and the
    // approved path's strict check aborted at 9.2 s on the yielder beside the robot's rear)
    if (
      !ps.pu_uid.empty() && e.pace.fol.found && e.pace.fol.uid == ps.pu_uid && e.pace.fol.gr >= cfg.g_rear &&
      now - ps.pu_t0 <= 2.0 * pc.pu) {
      nero_lead_lim = cfg.keep_gf;
      nero_pu_slot = true;
    }
  }
  // ACTIVE
  char why[200] = "";
  if (type_ != LaneChangeModuleType::NORMAL) {
    std::snprintf(why, sizeof(why), "not a route change");
  } else if (nero_keep_right_discretionary()) {
    std::snprintf(why, sizeof(why), "keep-right change");
  } else if (!td.is_ego_near_current_terminal_start && !pace_zone) {
    std::snprintf(why, sizeof(why), "not near the terminal start (%.1f m)", td.dist_to_terminal_start);
  } else if (v_e > hold_v) {
    std::snprintf(why, sizeof(why), "ego v %.2f > %.2f", v_e, hold_v);
  } else if (lead == nullptr) {
    std::snprintf(why, sizeof(why), "no target-lane car ahead in the robot's line");
  } else if (lead->gf > nero_lead_lim) {
    // NERO_LC_QUEUE 8th field <keep_gf> (lcuturnl 2026-11-30, QUEUE LCUTURNL-1130): an APPROVED change judged under the queue rule
    // in the last 0.5 s stays under it while L is within keep_gf m (default 15 = the car). Sim left qw 1130-173704: F stopped for
    // the waiting robot (HOLDING), SAFE + approved 54.4 s, the robot needed ~2 s to start, L drove on at 2.5 m/s and passed 15 m at
    // 56.72 s -> inactive -> the stock strict check (it cannot see F holding) held the approved change, the robot stood for good.
    // A longer gap to L only gives the front rule more room; every rule of the queue check still applies.
    std::snprintf(why, sizeof(why), "L %s g_f %.1f > %.0f m", e.lead.id.c_str(), lead->gf, nero_lead_lim);
  } else if (lead_span < 0.9) {
    std::snprintf(why, sizeof(why), "L %s history %.1f s < 1 s", e.lead.id.c_str(), lead_span);
  } else if (lead_vmax > cfg.v_q) {
    std::snprintf(why, sizeof(why), "L %s v %.2f > %.2f within 1 s", e.lead.id.c_str(), lead_vmax, cfg.v_q);
  } else {
    e.active = true;
    e.zone_only = !td.is_ego_near_current_terminal_start;
    if (nero_pu_slot && lead->gf > 15.0 && nero_lc_debug_every("qp5_pu_slot", 1000)) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_QUEUE_PACE] PU_SLOT: F %s is the yielder passed: the queue rule judges with L %s at g_f %.1f (<= %.0f m)",
        e.pace.fol.id.c_str(), e.lead.id.c_str(), lead->gf, nero_lead_lim);
    }
  }
  e.why = why;
  ev = e;
  if (!e.active && type_ == LaneChangeModuleType::NORMAL && td.is_ego_near_current_terminal_start &&
      now - st.last_inactive_log > 1.0) {
    st.last_inactive_log = now;
    RCLCPP_INFO(
      logger_, "[NERO_LC_QUEUE] inactive: %s | ego v %.2f %s over %.2f | L %s g_f %.1f v %.2f | F %s g_r %.1f v %.2f",
      why, v_e, nero_queue_phase_str(e.phase), e.over, e.lead.id.c_str(), e.lead.gap, e.lead.v, e.fol.id.c_str(), e.fol.gap,
      e.fol.v);
  }
  return e.active;
}

std::optional<PathSafetyStatus> NormalLaneChange::nero_queue_path_check(
  const LaneChangePath & path, const lane_change::TargetObjects & objects, const bool approved,
  CollisionCheckDebugMap & debug_data, double * s_stop_out) const
{
  auto & st = nero_queue_states()[this];
  if (!nero_queue_eval()) {
    if (approved) st.appr_active = false;
    // NERO_LC_QUEUE_PACE <vd> (qp3, see NeroQueuePaceCfg): the queue rule is not active, so the car's own check would judge this
    // CANDIDATE. Inside the pace zone, not yet near the terminal start, with pacing engaged, it may approve only behind a car that
    // pulls away, from at least the queue rule's / obstacle_stop's front distance, and not beside a car that passes or that the
    // robot lets pass (FALL_BACK): else WAIT (the pace cap settles the robot behind that car and the queue rule judges). It only
    // refuses; never the approved path, never near the terminal start. <vd> unset: nothing here runs.
    // qp4 <ra>: nor while the car behind gains speed (the car's own check takes a car that speeds up at less than
    // NERO_LC_REAR_ACCEL's rate at its speed of now). Each of <vd> / <ra> unset: its part does not run.
    if (const auto & pc = nero_queue_pace_cfg(); !approved && pc.on() && (pc.vd > 0.0 || pc.ra > 0.0)) {
      const auto & ev = st.ev;
      const auto & P = ev.pace;
      if (P.in_zone && P.engaged && !ev.near_ts) {
        const auto & cfg = nero_queue_cfg();
        const double v_e = ev.ego_v;
        const double hold_v = nero_hold().v > 0.0 ? nero_hold().v : 2.5;
        char b[200] = "";
        const char * side = "front";
        if (pc.vd > 0.0) {
          const auto car = [&](const char * id, const double v, const double gap, const double v_max1) {
            if (b[0] != '\0' || gap > 40.0) return;
            double need = nero_queue_need(v_e, v);
            if (pc.os > 0.0 && v < kNeroPaceOsV) need = std::max(need, pc.os + kNeroPaceOsGate + nero_queue_pace_dfree(v_e));
            if (v < v_e + pc.vd) {
              std::snprintf(b, sizeof(b), "%s v %.2f g_f %.1f is not pulling away: < ego %.2f + %.2f", id, v, gap, v_e, pc.vd);
            } else if (gap < need) {
              std::snprintf(b, sizeof(b), "%s v %.2f g_f %.1f < %.1f: too near", id, v, gap, need);
            } else if (v_e <= hold_v && gap <= 15.0 && v_max1 > cfg.v_q && v_max1 <= cfg.v_q + kNeroPaceWaveV) {
              std::snprintf(
                b, sizeof(b), "%s v %.2f g_f %.1f, a queue car in a wave (1 s max %.2f): the queue rule judges once it is <= %.2f",
                id, v, gap, v_max1, cfg.v_q);
            }
          };
          if (P.fb) {
            std::snprintf(b, sizeof(b), "FALL_BACK: %s", P.why.c_str());
          } else if (P.fol.found && P.fol.gr < 1.0 && P.fol.v > v_e + 0.3) {
            std::snprintf(b, sizeof(b), "%s v %.2f g_r %.1f passes the robot", P.fol.id.c_str(), P.fol.v, P.fol.gr);
          }
          if (ev.lead.found) car(ev.lead.id.c_str(), ev.lead.v, ev.lead.gap, ev.lead_vmax);
          if (P.lead.found && P.lead.uid != ev.lead.uid) car(P.lead.id.c_str(), P.lead.v, P.lead.gf, P.lead.v_max1);
        }
        if (pc.ra > 0.0 && b[0] == '\0') {
          const auto rear = [&](const char * id, const double v, const double gr, const double a) {
            if (b[0] != '\0' || gr > 15.0 || v < 0.5 || a <= pc.ra) return;
            std::snprintf(b, sizeof(b), "%s v %.2f g_r %.1f speeds up %.2f m/s2 behind", id, v, gr, a);
            side = "rear";
          };
          if (P.fol.found) rear(P.fol.id.c_str(), P.fol.v, P.fol.gr, P.fol.a);
          if (ev.fol.found && ev.fol.uid != P.fol.uid) rear(ev.fol.id.c_str(), ev.fol.v, ev.fol.gap, ev.fol.a);
        }
        if (b[0] != '\0') {
          char line[520];
          std::snprintf(
            line, sizeof(line),
            "[NERO_LC_QUEUE_PACE] cand | L %s v %.2f g_f %.1f | F %s v %.2f g_r %.1f | ego v %.2f | WAIT %s (the car's own "
            "check does not approve here: %s)",
            P.lead.id.c_str(), P.lead.v, P.lead.gf, P.fol.id.c_str(), P.fol.v, P.fol.gr, v_e, side, b);
          st.cand_pending = line;
          st.cand_pending_safe = false;
          return PathSafetyStatus{false, false};
        }
      }
    }
    return std::nullopt;
  }
  const auto & ev = st.ev;
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const auto & lp = *common_data_ptr_->lanes_polygon_ptr;
  const double v_e = ev.ego_v;
  const double stopped_th = lane_change_parameters_->safety.th_stopped_object_velocity;
  const double res = lane_change_parameters_->safety.collision_check.prediction_time_resolution;
  const auto qp = nero_queue_prediction(path, getEgoPose(), v_e, res, ev.lead.gap, ev.lead.v, std::min(ev.lead.a, 0.0));
  if (s_stop_out != nullptr) *s_stop_out = qp.s_stop;
  // along the prediction: the leave (the first pose whose footprint is not within the current lanes) and COMMITTED (the body
  // centre past the line)
  double t_leave = -1.0, s_leave = 0.0, v_leave = 0.0, t_comm = -1.0, s_acc = 0.0, s_comm = -1.0;
  size_t i_leave = qp.pp.size();
  {
    const double off = 0.5 * (vi.max_longitudinal_offset_m - vi.rear_overhang_m);
    for (size_t i = 0; i < qp.pp.size(); ++i) {
      const auto & q = qp.pp[i];
      if (i > 0) s_acc += autoware_utils::calc_distance2d(qp.pp[i - 1].pose, q.pose);
      if (t_leave < 0.0 && !utils::isEgoWithinOriginalLane(lp.current, q.pose, planner_data_->parameters, 0.0)) {
        t_leave = q.time;
        s_leave = s_acc;
        v_leave = std::max(0.0, static_cast<double>(q.velocity));
        i_leave = i;
      }
      if (t_leave >= 0.0) {
        const double yaw = tf2::getYaw(q.pose.orientation);
        const lanelet::BasicPoint2d c(q.pose.position.x + off * std::cos(yaw), q.pose.position.y + off * std::sin(yaw));
        if (!boost::geometry::covered_by(c, lp.current)) {
          t_comm = q.time;
          s_comm = s_acc;
          break;
        }
      }
    }
  }
  CollisionCheckDebugMap dbg;
  // front rule: from the predicted lane-leave on (the robot is then the rear car in L's lane), every predicted pose needs
  // gap >= need(v, v_L) on the same L model and need function as v_follow (consistent by construction: it can fail only where the
  // robot already is too close / too fast for the gap); the tightest pose is logged (t, v, gap, need)
  bool front_ok = true;
  double f_t = -1.0, f_v = 0.0, f_gap = 0.0, f_need = 0.0, f_margin = 1e9;
  if (ev.lead.found) {
    for (size_t i = i_leave; i < qp.pp.size() && i < qp.gap.size(); ++i) {
      const double v_i = std::max(0.0, static_cast<double>(qp.pp[i].velocity));
      const double need_i = nero_queue_need(v_i, qp.gap[i][1]);
      const double margin = qp.gap[i][0] - need_i;
      if (front_ok && margin < f_margin) {
        f_margin = margin;
        f_t = qp.pp[i].time;
        f_v = v_i;
        f_gap = qp.gap[i][0];
        f_need = need_i;
      }
      if (margin < -0.05 && front_ok) front_ok = false;  // keep the first failing pose
    }
  }
  const double prep_save = nero_prep_override;
  nero_prep_override = qp.prep_left;
  // rear rule: none / holding (per cycle) / FAR (R79_REAR's S_crit at the predicted lane-leave, a moving car)
  int f_cls = ev.fol.found ? ev.fol.cls : 0;
  bool rear_ok = !ev.fol.found || ev.fol.cls == 2;
  double far_gap = 0.0, far_need = 0.0;
  if (ev.fol.found && ev.fol.cls != 2 && ev.fol.v > stopped_th && t_leave >= 0.0) {
    const auto & r79 = nero_queue_r79();
    double v_r = ev.fol.v;
    if (ev.fol.a >= 0.5) v_r += ev.fol.a * r79[1];  // measured: speeding up; its speed after the reaction time (as R79)
    const double f_front = -vi.rear_overhang_m - ev.fol.gap;  // along the current lanes, base_link = 0
    far_gap = (s_leave - vi.rear_overhang_m) - (f_front + v_r * t_leave);
    const double dv = std::max(v_r - v_leave, 0.0);
    far_need = dv * r79[1] + dv * dv / (2.0 * r79[0]) + v_leave * r79[2];
    if (far_gap >= far_need) {
      rear_ok = true;
      f_cls = 1;
    }
  }
  // option A: the prediction completes (the body centre past the line before its standstill behind L)
  const bool committed_now = ev.phase == kNeroQueueCommitted;
  const bool completes = committed_now || t_comm >= 0.0;
  // NERO_LC_QUEUE_PACE <os> / <fa> (qp2, see NeroQueuePaceCfg): two more holds for a CANDIDATE inside the pace zone, not yet near
  // the terminal start (never for the approved path, never near the terminal start: the car's flow there). Unset: both stay true.
  bool os_ok = true, fa_ok = true;
  double os_need = 0.0;
  if (const auto & pc = nero_queue_pace_cfg(); pc.on() && !approved && !committed_now && ev.zone_only) {
    const bool f_near = ev.fol.found && ev.fol.gap <= 15.0;
    if (pc.os > 0.0 && ev.lead.found && ev.lead.v < kNeroPaceOsV) {
      os_need = pc.os + kNeroPaceOsGate + nero_queue_pace_dfree(std::max(v_e, f_near ? ev.fol.v : 0.0));
      // a standing L: obstacle_stop's stop behind it must lie past COMMITTED (else the robot stands in its lane or astride)
      if (ev.lead.v < 0.5 && s_comm >= 0.0) os_need = std::max(os_need, pc.os + kNeroPaceOsGate + s_comm);
      os_ok = ev.lead.gap >= os_need;
    }
    fa_ok = !(pc.fa > 0.0 && f_near && ev.fol.a > pc.fa);
  }
  // every other object: today's checks (L and F leave the lists of this path; F holding shields the cars behind it)
  PathSafetyStatus others{true, false};
  {
    lane_change::TargetObjects rest{ExtendedPredictedObjects{}, ExtendedPredictedObjects{}};
    const auto keep = [&](const ExtendedPredictedObject & o) {
      const std::string uid = autoware_utils::to_hex_string(o.uuid);
      return !(ev.lead.found && uid == ev.lead.uid) && !(ev.fol.found && uid == ev.fol.uid);
    };
    for (const auto & o : objects.leading) {
      if (keep(o)) rest.leading.push_back(o);
    }
    for (const auto & o : objects.trailing) {
      if (keep(o)) rest.trailing.push_back(o);
    }
    if (!rest.empty()) {
      nero_queue_shield = (ev.fol.found && ev.fol.cls == 2) ? &ev.fol.o : nullptr;
      const std::vector<std::vector<PoseWithVelocityStamped>> pps{qp.pp};
      others = isLaneChangePathSafe(
        path, pps, rest, lane_change_parameters_->safety.rss_params, dbg, false, nullptr);
      nero_queue_shield = nullptr;
    }
  }
  nero_prep_override = prep_save;
  std::string tag;
  bool safe = false;
  if (committed_now) {
    safe = others.is_safe;
    tag = others.is_safe ? "GO" : "GO others unsafe: " + nero_first_unsafe(dbg);
  } else if (!os_ok) {
    char b[120];
    std::snprintf(b, sizeof(b), "WAIT front (obstacle_stop release: g_f %.1f < %.1f)", ev.lead.gap, os_need);
    tag = b;
  } else if (!front_ok) {
    char b[120];
    std::snprintf(b, sizeof(b), "WAIT front t %.1f v %.2f gap %.1f need %.1f", f_t, f_v, f_gap, f_need);
    tag = b;
  } else if (!rear_ok) {
    tag = "WAIT rear";
  } else if (!fa_ok) {
    char b[120];
    std::snprintf(b, sizeof(b), "WAIT rear (F speeds up %.2f m/s2)", ev.fol.a);
    tag = b;
  } else if (!completes) {
    tag = "WAIT astride";
  } else if (!others.is_safe) {
    tag = "WAIT other " + nero_first_unsafe(dbg);
  } else {
    safe = true;
    tag = "SAFE";
  }
  for (const auto & kv : dbg) debug_data[kv.first] = kv.second;
  char head[600];
  std::snprintf(
    head, sizeof(head),
    "[NERO_LC_QUEUE] %s | L %s v %.2f a %.2f g_f %.1f need %.1f lat %.2f | F %s v %.2f g_r %.1f closing %.2f held %.1f %s | "
    "ego v %.2f lat %.2f over %.2f %s | cap %.2f stop_in %.1f stop_gap %.1f pred_end %.1f %s",
    approved ? "appr" : "cand", ev.lead.id.c_str(), ev.lead.v, ev.lead.a, ev.lead.gap, nero_queue_need(v_e, ev.lead.v),
    ev.lead.lat, ev.fol.id.c_str(), ev.fol.v, ev.fol.gap, ev.fol.closing, ev.fol.held, nero_queue_cls_str(f_cls), v_e,
    ev.ego_lat, ev.over, nero_queue_phase_str(ev.phase), qp.cap_now, qp.s_stop,
    (qp.s_stop >= 0.0 && !qp.gap.empty()) ? qp.gap.back()[0] : -1.0, qp.t_end, qp.s_stop >= 0.0 ? "stopped" : "done");
  char tail[200];
  std::snprintf(
    tail, sizeof(tail), " | T %.1f leave %.1f comm %.1f far %.1f/%.1f front %.1f/%.2f/%.1f/%.1f", path.info.duration.prepare,
    t_leave, t_comm, far_gap, far_need, f_t, f_v, f_gap, f_need);
  if (approved) {
    st.appr_t = clock_.now().seconds();
    st.appr_active = true;
    const bool lead_stopping = ev.lead.v < stopped_th || ev.lead.a <= -0.3;  // standing or measurably slowing
    // 1 = hold at once (WAIT rear; WAIT front while L stops; WAIT astride: the change cannot commit before the stop behind L),
    // 2 = WAIT front with L moving (speed cap only), 3 = WAIT other (astride at once, in its lane on the 2nd cycle)
    st.appr_kind = (safe || committed_now) ? 0 : (!rear_ok ? 1 : (!front_ok ? (lead_stopping ? 1 : 2) : (!completes ? 1 : 3)));
    st.appr_head = head;
    st.appr_tag = tag;
    st.appr_tail = tail;
  } else {
    st.cand_pending = std::string(head) + " | " + tag + tail;
    st.cand_pending_safe = safe;
  }
  return PathSafetyStatus{safe, (!committed_now && (!rear_ok || !fa_ok)) || others.is_trailing_object};
}

void NormalLaneChange::nero_queue_note_candidate() const
{
  auto & st = nero_queue_states()[this];
  if (st.cand_pending.empty()) return;
  ++st.n_cand;
  if (st.cand_pending_safe) {
    ++st.n_safe;
    if (st.cand_safe.empty()) st.cand_safe = st.cand_pending;
  }
  if (st.cand_first.empty()) st.cand_first = st.cand_pending;
  st.cand_pending.clear();
}

void NormalLaneChange::nero_queue_flush_candidates() const
{
  auto & st = nero_queue_states()[this];
  const double now = clock_.now().seconds();
  if (st.n_cand > 0) {
    const auto & line = st.cand_safe.empty() ? st.cand_first : st.cand_safe;
    RCLCPP_INFO(logger_, "%s | cands %d safe %d", line.c_str(), st.n_cand, st.n_safe);
  } else if (st.ev.active && now - st.ev.t < 0.3 && now - st.last_none_log > 1.0) {
    st.last_none_log = now;
    RCLCPP_INFO(logger_, "[NERO_LC_QUEUE] cand | active, no candidate reached the queue check");
  }
  st.cand_pending.clear();
  st.cand_first.clear();
  st.cand_safe.clear();
  st.n_cand = 0;
  st.n_safe = 0;
}

std::optional<PathSafetyStatus> NormalLaneChange::nero_queue_hysteresis(const PathSafetyStatus & approved_path_safety_status)
{
  auto & st = nero_queue_states()[this];
  const auto now_c = std::chrono::steady_clock::now();
  if (now_c - st.last > std::chrono::milliseconds(500)) {  // a new module instance / a pause
    st.hold = false;
    st.unsafe_n = 0;
    st.safe_n = 0;
  }
  st.last = now_c;
  const double now = clock_.now().seconds();
  const bool active = st.appr_active && now >= st.appr_t && now - st.appr_t < 0.3;
  if (!active && !st.hold) return std::nullopt;
  const int phase = st.ev.phase;
  if (!active && phase == kNeroQueueIn) {  // the queue mode ended with the robot in its lane: the car's check decides again
    st.hold = false;
    st.unsafe_n = 0;
    st.safe_n = 0;
    RCLCPP_INFO(logger_, "[NERO_LC_QUEUE] hold released: queue inactive (%s), robot in its lane", st.ev.why.c_str());
    return std::nullopt;
  }
  const bool safe = approved_path_safety_status.is_safe;
  const std::string check = active ? st.appr_tag : std::string("inactive, car check ") + (safe ? "safe" : "unsafe");
  const auto print = [&](const std::string & tag) {
    if (active) {
      RCLCPP_INFO(logger_, "%s | %s%s", st.appr_head.c_str(), tag.c_str(), st.appr_tail.c_str());
    } else if (nero_lc_debug_every("queue_hold_inactive", 1000)) {
      RCLCPP_INFO(logger_, "[NERO_LC_QUEUE] appr | %s (%s) | %s", tag.c_str(), check.c_str(), nero_queue_phase_str(phase));
    }
  };
  if (phase == kNeroQueueCommitted) {  // finish: the stock handling (near the terminal it neither cancels nor aborts)
    if (st.hold) RCLCPP_INFO(logger_, "[NERO_LC_QUEUE] hold released: COMMITTED, finishing");
    st.hold = false;
    st.unsafe_n = 0;
    st.safe_n = 0;
    print(check);
    return std::nullopt;
  }
  // a WAIT front with L moving: no hold, no cancel; the approved path goes on under the v_follow cap (nero_queue_cap_output)
  const bool cap_only = active && !safe && st.appr_kind == 2;
  if (cap_only) {
    st.safe_n = 0;
    st.unsafe_n = 0;
  } else if (
    !safe && !st.hold && active && st.ev.zone_only && phase == kNeroQueueIn && nero_queue_pace_cfg().on() &&
    nero_queue_pace_cfg().soft > 0) {
    // NERO_LC_QUEUE_PACE <soft>: inside the pace zone, not yet near the terminal start, the body in its lane: no queue hold (it would
    // stand the robot mid-road beside a moving queue, where no follower can hold for it); the unsafe verdict goes to the car's own
    // handling of an approved change (cancel / return to the lane), the change waits again and paces on
    st.safe_n = 0;
    st.unsafe_n = 0;
    print(check + " (pace zone, in its lane: no queue hold, the car's handling)");
    return std::nullopt;
  } else if (!safe) {
    st.safe_n = 0;
    ++st.unsafe_n;
    if (!st.hold && ((active && st.appr_kind == 1) || phase == kNeroQueueAstride || st.unsafe_n >= 2)) {
      st.hold = true;
      RCLCPP_INFO(logger_, "[NERO_LC_QUEUE] hold latched (%s, %s): stop on the path, no cancel / abort", check.c_str(),
        nero_queue_phase_str(phase));
    }
  } else {
    st.unsafe_n = 0;
    if (st.hold && ++st.safe_n >= nero_hold().safe_cycles) {
      st.hold = false;
      st.safe_n = 0;
      RCLCPP_INFO(logger_, "[NERO_LC_QUEUE] hold released after %d safe cycles (%s)", nero_hold().safe_cycles,
        nero_queue_phase_str(phase));
    }
  }
  if (st.hold) {
    char b[160];
    std::snprintf(b, sizeof(b), "HOLD safe %d/%d (%s)", st.safe_n, nero_hold().safe_cycles, check.c_str());
    print(b);
    PathSafetyStatus unsafe;
    unsafe.is_safe = false;
    unsafe.is_trailing_object = safe ? true : approved_path_safety_status.is_trailing_object;
    return unsafe;
  }
  if (cap_only) {
    print(check + " (L moving: speed cap only)");
    return PathSafetyStatus{};
  }
  if (!safe) {
    print(check + " (1st unsafe cycle in its lane: not yet)");
    return PathSafetyStatus{};
  }
  print(check);
  return approved_path_safety_status;
}

bool NormalLaneChange::nero_queue_hold_latched() const
{
  if (!nero_queue_on()) return false;
  const auto it = nero_queue_states().find(this);
  return it != nero_queue_states().end() && it->second.hold &&
         std::chrono::steady_clock::now() - it->second.last < std::chrono::milliseconds(500);
}

void NormalLaneChange::nero_queue_cap_output(PathWithLaneId & path) const
{
  if (path.points.size() < 2 || status_.lane_change_path.path.points.size() < 2 || !nero_queue_eval()) return;
  const auto & ev = nero_queue_states()[this].ev;
  const auto & cfg = nero_queue_cfg();
  const double res = lane_change_parameters_->safety.collision_check.prediction_time_resolution;
  const auto qp = nero_queue_prediction(
    status_.lane_change_path, getEgoPose(), ev.ego_v, res, ev.lead.gap, ev.lead.v, std::min(ev.lead.a, 0.0));
  if (qp.lim.empty()) return;
  // the same v_follow (<= v_q) along the path (the v_q part eased at 0.8 m/s2 from the robot's speed, v_follow not), a stop point
  // behind a standing L; combined by min with every cap already on the path (PACE, the module's own)
  constexpr double ease = 0.8;
  const double v0 = ev.ego_v;
  const size_t ego_idx = autoware::motion_utils::findNearestIndex(path.points, getEgoPosition());
  // NERO_LC_QUEUE_PACE: until COMMITTED the approved change stays in the queue rule's speed range (<= NERO_LC_HOLD_V - 0.1): paced
  // changes are approved at the queue's speed, and above NERO_LC_HOLD_V the rule that approved them would drop out mid-change
  const double v_top = (nero_queue_pace_cfg().on() && ev.phase != kNeroQueueCommitted)
                         ? std::min(cfg.v_q, (nero_hold().v > 0.0 ? nero_hold().v : 2.5) - 0.1)
                         : cfg.v_q;
  // NERO_LC_QUEUE_PACE <os> (qp2): inside the pace zone, not yet near the terminal start, until COMMITTED: behind an L that
  // obstacle_stop stops for, not faster than the speed whose stopping way fits the room to obstacle_stop's stop point (eased; not
  // below 0.3 m/s: the standstill is obstacle_stop's): the robot follows L at the release distance. < 0: none (the car / qp1).
  double v_os = -1.0;
  if (const auto & pc = nero_queue_pace_cfg();
      pc.on() && pc.os > 0.0 && ev.zone_only && ev.phase != kNeroQueueCommitted && ev.lead.found && ev.lead.v < kNeroPaceOsV) {
    v_os = std::max(0.3, nero_queue_pace_v_os(ev.lead.gap - pc.os - kNeroPaceOsGate));
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_QUEUE_PACE] GO | L %s v %.2f g_f %.1f need %.1f | F %s v %.2f g_r %.1f closing %.2f | ego v %.2f | cap %.2f | "
      "approved: behind L at obstacle_stop's release distance",
      ev.lead.id.c_str(), ev.lead.v, ev.lead.gap, pc.os + kNeroPaceOsGate + nero_queue_pace_dfree(v0), ev.fol.id.c_str(), ev.fol.v,
      ev.fol.gap, ev.fol.closing, v0, std::min(v_os, v_top));
  }
  double s_acc = 0.0;
  size_t k = 0;
  for (size_t i = ego_idx; i < path.points.size(); ++i) {
    if (i > ego_idx) s_acc += autoware_utils::calc_distance2d(path.points.at(i - 1), path.points.at(i));
    while (k < qp.lim.size() && qp.lim[k][0] < s_acc) ++k;
    const double vf = k < qp.lim.size() ? qp.lim[k][1] : cfg.v_q;
    const double eased = std::sqrt(std::max(0.0, v0 * v0 - 2.0 * ease * s_acc));
    double lim = std::min(vf, std::max(v_top, eased));
    if (v_os >= 0.0) lim = std::min(lim, std::max(v_os, eased));
    auto & pv = path.points.at(i).point.longitudinal_velocity_mps;
    pv = std::min(pv, static_cast<float>(lim));
  }
  if (qp.s_stop >= 0.0) {
    const double s_ego = nero_mu::calcSignedArcLength(path.points, size_t{0}, getEgoPosition());
    utils::insertStopPoint(std::max(0.0, s_ego) + qp.s_stop, path);
  }
}

void NormalLaneChange::nero_queue_pace_output(PathWithLaneId & path) const
{
  // NERO_LC_QUEUE_PACE (see NeroQueuePaceCfg): the waiting output's speed cap of this cycle's pacing decision (nero_queue_eval),
  // eased from the robot's speed; min with every cap and stop already on the path. Switch unset: returns at once.
  const auto & pc = nero_queue_pace_cfg();
  if (!pc.on() || path.points.size() < 2) return;
  nero_queue_eval();
  const auto & P = nero_queue_states()[this].ev.pace;
  if (!P.in_zone) return;
  const double v0 = std::max(0.0, getEgoVelocity());
  const auto & td = common_data_ptr_->transient_data;
  char line[520];
  std::snprintf(
    line, sizeof(line),
    "[NERO_LC_QUEUE_PACE] %s | L %s v %.2f g_f %.1f need %.1f | F %s v %.2f g_r %.1f closing %.2f | ego v %.2f to_ts %.1f | cap %.2f | %s",
    P.phase.c_str(), P.lead.id.c_str(), P.lead.v, P.lead.gf, P.need, P.fol.id.c_str(), P.fol.v, P.fol.gr, P.fol.closing, v0,
    td.dist_to_terminal_start, P.cap, P.why.c_str());
  if (P.cap < 0.0) {
    auto & ps = nero_queue_pace_states()[this];
    const double now = clock_.now().seconds();
    // idle: once a second, and only with a target-lane car beside / near (an empty target lane prints nothing)
    if ((P.lead.found || P.fol.found) && (now < ps.last_idle_log || now - ps.last_idle_log > 1.0)) {
      ps.last_idle_log = now;
      RCLCPP_INFO(logger_, "%s", line);
    }
    return;
  }
  RCLCPP_INFO(logger_, "%s", line);
  const size_t ego_idx = autoware::motion_utils::findNearestIndex(path.points, getEgoPosition());
  double s_acc = 0.0;
  if (P.fb) {
    // qp3 FALL_BACK (see NeroQueuePaceCfg). Never a zero-speed point more than kNeroPaceFbStopBack behind the robot.
    auto & ps = nero_queue_pace_states()[this];
    const double now = clock_.now().seconds();
    if (P.cap <= 0.0) {
      // stand: ONE stop point, fixed on the road while the stand lasts (a stop renewed from the robot every cycle is never
      // reached), no nearer than the smoother's normal stopping way from this speed (d_free, + 0.5 s for a robot that still
      // accelerates): it brakes to it at its normal limits like to any stop line
      const double s_ego = std::max(0.0, nero_mu::calcSignedArcLength(path.points, size_t{0}, getEgoPosition()));
      if (now < ps.fb_stop_t || now - ps.fb_stop_t > 0.25) {
        const double s_end = autoware::motion_utils::calcArcLength(path.points);
        const double d = nero_queue_pace_dfree(v0) + 0.5 * v0 + kNeroPaceFbStopGap;
        const auto at = autoware::motion_utils::calcInterpolatedPose(path.points, std::min(s_ego + d, s_end)).position;
        ps.fb_stop_x = at.x;
        ps.fb_stop_y = at.y;
      }
      ps.fb_stop_t = now;
      auto at = getEgoPosition();
      at.x = ps.fb_stop_x;
      at.y = ps.fb_stop_y;
      const double s_stop = nero_mu::calcSignedArcLength(path.points, size_t{0}, at);
      utils::insertStopPoint(std::max({0.0, s_ego - kNeroPaceFbStopBack, s_stop}), path);
      return;
    }
    // moving: the cap anchored at the robot: kNeroPaceFbLead below its speed on the nearest point and the two behind it (the
    // robot is between two points of the 1 m grid, and a later stage holds each speed to its next point), <fb> from there; the
    // smoother brakes at its normal limits (-1.0 m/s2, -1.0 m/s3). A robot slower than the cap is not touched.
    ps.fb_stop_t = -1e9;
    const double a_fb = std::max(pc.ease, pc.fb);
    const double v_s = std::max(P.cap, v0 - kNeroPaceFbLead);
    for (size_t i = ego_idx >= 2 ? ego_idx - 2 : 0; i < path.points.size(); ++i) {
      if (i > ego_idx) s_acc += autoware_utils::calc_distance2d(path.points.at(i - 1), path.points.at(i));
      const double lim = std::max(P.cap, std::sqrt(std::max(0.0, v_s * v_s - 2.0 * a_fb * s_acc)));
      auto & pv = path.points.at(i).point.longitudinal_velocity_mps;
      pv = std::min(pv, static_cast<float>(lim));
    }
    return;
  }
  for (size_t i = ego_idx; i < path.points.size(); ++i) {
    if (i > ego_idx) s_acc += autoware_utils::calc_distance2d(path.points.at(i - 1), path.points.at(i));
    const double lim = std::max(P.cap, std::sqrt(std::max(0.0, v0 * v0 - 2.0 * pc.ease * s_acc)));
    auto & pv = path.points.at(i).point.longitudinal_velocity_mps;
    pv = std::min(pv, static_cast<float>(lim));
  }
}

double NormalLaneChange::nero_yield_cap() const
{
  // NERO_LC_YIELD_FRONT="dv,v_min,dir,rear": while waiting for approval, a moving car in the target lane AHEAD of ego
  // (within 20 m, or alongside) -> ease off to dv below its speed (not below v_min) so it pulls ahead and ego can slot in
  // behind it; rear=1: the same for a car BEHIND within 30 m that is not slower than ego (let it by). Uses the module's
  // own filtered target-lane objects (the per-object safety debug map is assembled across candidates: not a reliable
  // "what blocks me").
  static const std::array<double, 4> p = [] {
    std::array<double, 4> r{-1.0, 1.0, 2.0, 0.0};
    if (const char * e = std::getenv("NERO_LC_YIELD_FRONT")) {
      std::sscanf(e, "%lf,%lf,%lf,%lf", &r[0], &r[1], &r[2], &r[3]);
    }
    return r;
  }();
  const double dv = p[0], v_min = p[1];
  const int dir = static_cast<int>(p[2]);
  if (dv <= 0.0 || direction_ == Direction::NONE) return -1.0;
  // NERO_LC_MULTI_YIELD_FRONT=1 (routelc job 2026-10-26): with two or more changes due the easing off applies to both
  // directions (the car: dir 2 = right only). At 93795 (two left changes) a 2-3 m/s car alongside in the target lane
  // kept pace with the robot rolling at 9 km/h (NERO_LC_MULTI_WAIT_CRAWL) and no gap opened behind it (sim o37);
  // easing off lets it pull ahead, then the change goes behind it (the operator's way). Unset = the car.
  static const bool multi_yield = [] {
    const char * v = std::getenv("NERO_LC_MULTI_YIELD_FRONT");
    return v != nullptr && std::atoi(v) > 0;
  }();
  const bool dir_ok = !((dir == 1 && direction_ != Direction::LEFT) || (dir == 2 && direction_ != Direction::RIGHT));
  if (!dir_ok && !(multi_yield && nero_two_or_more_due())) return -1.0;
  if (nero_keep_right_discretionary()) return -1.0;  // NERO_LC_KEEP_RIGHT_GATE: a keep-right change never eases off
  if (status_.is_safe && status_.is_valid_path) return -1.0;  // a gap is there: no easing
  const double ego_v = getEgoVelocity();
  double cap = std::numeric_limits<double>::max();
  for (const auto & o : filtered_objects_.target_lane_leading.moving) {
    const double v_obj = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    if (v_obj < 0.5 || o.dist_from_ego > 20.0) continue;
    cap = std::min(cap, std::max(v_min, v_obj - dv));
  }
  if (p[3] > 0.5) {
    for (const auto & o : filtered_objects_.target_lane_trailing) {
      const double v_obj = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
      if (v_obj < std::max(0.5, ego_v - 0.5) || std::abs(o.dist_from_ego) > 30.0) continue;
      cap = std::min(cap, std::max(v_min, v_obj - dv));
    }
  }
  return cap == std::numeric_limits<double>::max() ? -1.0 : cap;
}

bool NormalLaneChange::nero_in_hold_mode() const
{
  const auto & h = nero_hold();
  // NERO_LC_MULTI_HOLD_V=<m/s>[,<room m>] (lca job 2026-10-28): for the changes of a double change (two or more due, or the change
  // continuing one) the hold below applies up to this speed instead of NERO_LC_HOLD_V: until the robot's body leaves its
  // lane, an approved change goes on only while it would still be approved (the strict check). Sim S1 (10-27 #6): the
  // change was approved behind bb521a with the target lane empty; 0.3 s later bf651d turned into it 17 m behind at
  // 3.4 m/s and ran up to 6.8 m/s; the robot rolled at the 2.5 m/s two-change crawl, a hair above NERO_LC_HOLD_V 2.5,
  // so only the loose abort check ran and the change went on in front of it (bf651d had to brake; the car's stack
  // without the parked car the same, 0.01 m). Unset = the car.
  // ,<room m> (default 3): only while the robot can still stop and then start the change from standstill before its
  // terminal start (dist_to_terminal_start > v^2 / 2 m/s2 + room): a hold closer than that cancels the change for good
  // (sim o04: held 2.9 m before it, cancelled, no prepare room left -> stood 50 s nosed 0.5 m toward the line; S1 park_s20
  // the same at the terminal start); there the car's own check decides as before.
  static const std::pair<double, double> multi_hold = [] {
    double v = -1.0, room = 3.0;
    if (const char * e = std::getenv("NERO_LC_MULTI_HOLD_V")) {
      std::sscanf(e, "%lf,%lf", &v, &room);
    }
    return std::make_pair(v, room);
  }();
  const double ego_v = std::max(0.0, getEgoVelocity());
  const bool multi_hold_room =
    common_data_ptr_ &&
    common_data_ptr_->transient_data.dist_to_terminal_start > ego_v * ego_v / 2.0 + multi_hold.second;
  const double hold_v = (multi_hold.first > h.v && h.v > 0.0 && multi_hold_room &&
                         (nero_two_or_more_due() || nero_continues_change()))
                          ? multi_hold.first
                          : h.v;
  if (h.v <= 0.0 || getEgoVelocity() > hold_v) {
    return false;
  }
  // NERO_LC_HOLD_DIR=1 (session 5): hold only LEFT lane changes (the merge before the U-turn, which has no other lane
  // to fall back to). A change to the right (keep right after the U-turn, attempted right out of the junction with the
  // inner lane kept in the route) is cancelled back into the inner lane instead and tried again further on — held, it
  // stood at the end of 18952 for good while junction traffic streamed into the right lane
  static const int hold_dir = [] {
    const char * v = std::getenv("NERO_LC_HOLD_DIR");
    return v ? std::atoi(v) : 0;
  }();
  // NERO_LC_HOLD_COMMITTED=1 (mainlane 2026-11-11, Fable research/r79 "B"): a RIGHT change that can no longer be cancelled
  // (the robot past the change's shift start, or near the terminal: upstream then neither cancels nor aborts) is held like a
  // left one while the robot is slow and its body still inside its lane. Without it a right change re-checks with the loose
  // abort RSS only, and upstream's 'incoming rear object' stop brakes ALONG the sideways path after 6 unsafe cycles: sim
  // D1108 y, a yielder standing 2.95 m behind drove off as the robot launched -> the car squeezed him to 0.47 m, held: 1.40 m.
  // A right change still in its prepare phase keeps being cancelled as before (session 5's 18952 stall). Unset = the car.
  static const bool hold_committed = [] {
    const char * e = std::getenv("NERO_LC_HOLD_COMMITTED");
    return e && std::atoi(e) != 0;
  }();
  if (
    hold_dir == 1 && direction_ != Direction::LEFT &&
    (!hold_committed || status_.lane_change_path.path.points.size() < 2 ||
     (isEgoOnPreparePhase() && !is_near_terminal()))) {
    return false;
  }
  return utils::isEgoWithinOriginalLane(
    common_data_ptr_->lanes_polygon_ptr->current, getEgoPose(), planner_data_->parameters, h.overhang);
}

// NERO_LC_HOLD_REACH=<a m/s2>[,<margin m>] (izlanechange-4, 2026-11-23; sim c13 abort2c 1123-200233): the hold STOPS the robot on
// its approved path (isRequiredStop) when the change has turned unsafe and can no longer be cancelled; that only helps if the robot
// can stop at <a> before that path takes its body out of the current lanes. At 5.6 m/s in the middle of the move (15 m to stop at
// 1 m/s2, the body over the line ~5 m on) it cannot: there it slowed the robot 5.6 -> 2.1 m/s while the path carried it on into the
// target lane in front of the car it was holding for (that car then needed 1.7 m/s2). Judged once per hold, when its stop would
// start: out of reach -> no NERO hold stop (the change goes on at its speed, the car's own stop rules unchanged). The hold mode
// itself (the strict check of the approved path, the faster verdict) is unchanged. -1 / unset = the car.
std::pair<double, double> nero_hold_reach_param()
{
  static const std::pair<double, double> reach = [] {
    double a = -1.0, m = 1.0;
    if (const char * e = std::getenv("NERO_LC_HOLD_REACH")) std::sscanf(e, "%lf,%lf", &a, &m);
    return std::make_pair(a, m);
  }();
  return reach;
}

// NERO_LC_RUN_CLEAR (abortsoa v12d): true only inside nero_run_clear's first check of a bumped path: isApprovedPathSafe() then judges
// with the strict RSS (rss_params) whatever the hold says. Never set when the switch is unset.
static bool & nero_run_clear_strict()
{
  static thread_local bool f = false;
  return f;
}

PathSafetyStatus NormalLaneChange::isApprovedPathSafe() const
{
  if (nero_queue_on()) {
    nero_queue_states()[this].appr_active = false;  // NERO_LC_QUEUE: set again by this cycle's queue check (an early return: none)
  }
  const auto & path = status_.lane_change_path;
  const auto & current_lanes = get_current_lanes();
  const auto & target_lanes = get_target_lanes();

  if (current_lanes.empty() || target_lanes.empty()) {
    return {true, true};
  }

  auto target_objects = get_target_objects(filtered_objects_, current_lanes);
  nero_stuck_clear(target_objects);  // NERO_LC_STUCK_CLEAR (unset: nothing)

  CollisionCheckDebugMap debug_data;

  const auto has_overtaking_object = utils::lane_change::has_overtaking_turn_lane_object(
    common_data_ptr_, filtered_objects_.target_lane_trailing);

  if (has_overtaking_object) {
    if (nero_preapprove_flag()) nero_preapprove_why() = "an overtaking turn-lane object";
    return {false, true};
  }

  // NERO_LC_APPROVED_NO_DELAY=1 (session 4): once a lane change is approved, "delay lane change" (a stopped car in the
  // target lane ahead) is not a reason to call the approved path unsafe — it is a choice made before approval, not a
  // collision risk; with it, the hold (NERO_LC_HOLD_V) waited for a parked car to move and held ego for good.
  static const bool nero_approved_no_delay = [] {
    const char * e = std::getenv("NERO_LC_APPROVED_NO_DELAY");
    return e && std::atoi(e) != 0;
  }();
  if (
    !nero_approved_no_delay &&
    utils::lane_change::is_delay_lane_change(
      common_data_ptr_, path, filtered_objects_.target_lane_leading.stopped, debug_data)) {
    RCLCPP_DEBUG(logger_, "Lane change has been delayed.");
    if (nero_preapprove_flag()) nero_preapprove_why() = "delay lane change (a stopped car in the target lane ahead)";
    return {false, false};
  }

  // NERO_LC_QUEUE: while the queue mode is active the approved path is judged as its candidates were (one prediction, one RSS set)
  if (nero_queue_on()) {
    if (const auto q = nero_queue_path_check(path, target_objects, true, debug_data)) {
      if (nero_preapprove_flag()) {  // NERO_LC_APPROVE_CHECK: the verdict only
        if (!q->is_safe) nero_preapprove_why() = "queue check: " + nero_first_unsafe(debug_data);
        return *q;
      }
      lane_change_debug_.collision_check_objects.clear();  // the debug bookkeeping below, unchanged
      lane_change_debug_.collision_check_object_debug_lifetime += (stop_watch_.toc(getModuleTypeStr()) / 1000);
      if (lane_change_debug_.collision_check_object_debug_lifetime > 2.0) {
        stop_watch_.toc(getModuleTypeStr(), true);
        lane_change_debug_.collision_check_object_debug_lifetime = 0.0;
        lane_change_debug_.collision_check_objects_after_approval.clear();
      }
      if (!q->is_safe) lane_change_debug_.collision_check_objects_after_approval = debug_data;
      return *q;
    }
  }

  const auto decel_sampling_num =
    static_cast<size_t>(lane_change_parameters_->cancel.deceleration_sampling_num);
  // gapahead_1112u (mainlane-10, QUEUE GAPU): mainlane_1111u's NERO_LC_FIX_11360 + gapahead_1112b's NERO_LC_APPROVED_PRED_FIX.
  // An approved FRENET path rebuilt by PRED_FIX (from the robot, the plan's speeds capped by v0 + a t) feeds BOTH the RSS and the
  // NERO_LC_R79_* block: its sampled prediction is the frozen clock PRED_FIX removes, and the rebuild starts from the same sampled
  // prediction as in gapahead_1112c. Every other approved path: #11360 exactly as in mainlane_1111u (clipped for the RSS, sampled for
  // R79). PRED_FIX unset = mainlane_1111u; 11360 unset = gapahead_1112c; both unset = the car.
  const bool nero_pf_rebuild = nero_approved_pred_fix() && path.type == lane_change::PathType::FrenetPlanner;
  auto ego_predicted_paths = utils::lane_change::convert_to_predicted_paths(
    common_data_ptr_, path, decel_sampling_num, !nero_pf_rebuild);
  std::vector<std::vector<PoseWithVelocityStamped>> r79_paths;
  if (utils::lane_change::nero_lc_fix_11360() && !nero_pf_rebuild) {
    r79_paths =
      utils::lane_change::convert_to_predicted_paths(common_data_ptr_, path, decel_sampling_num);
  }
  double nero_prep_left = -1.0;
  if (nero_pf_rebuild) {  // NERO_LC_APPROVED_PRED_FIX
    const double res = lane_change_parameters_->safety.collision_check.prediction_time_resolution;
    // a frenet path's 'decel samples' are identical copies (convert_to_predicted_paths ignores the acceleration for frenet): build once
    if (!ego_predicted_paths.empty()) {
      nero_prep_left = nero_rebuild_approved_prediction(ego_predicted_paths.front(), path, getEgoPose(), getEgoVelocity(), res);
      for (size_t k = 1; k < ego_predicted_paths.size(); ++k) ego_predicted_paths[k] = ego_predicted_paths.front();
    }
  }
  nero_prep_override = nero_prep_left;
  const auto safety_status = isLaneChangePathSafe(
    path, ego_predicted_paths, target_objects,
    (nero_in_hold_mode() || nero_run_clear_strict())
      ? lane_change_parameters_->safety.rss_params  // strict while slow and in lane (NERO hold); NERO_LC_RUN_CLEAR's first check
      : lane_change_parameters_->safety.rss_params_for_abort,
    debug_data, true, (utils::lane_change::nero_lc_fix_11360() && !nero_pf_rebuild) ? &r79_paths : nullptr);
  nero_prep_override = -1.0;
  if (nero_preapprove_flag()) {  // NERO_LC_APPROVE_CHECK: the verdict only (no approved-path log line, no debug markers)
    if (!safety_status.is_safe) nero_preapprove_why() = nero_first_unsafe(debug_data);
    return safety_status;
  }
  // NERO_LC_DEBUG (mainlane-8, log only): a SAFE verdict for an approved path near a stand (Fable review 1b: invisible before)
  if (nero_prep_left >= 0.0 && safety_status.is_safe && getEgoVelocity() < 0.5 && nero_lc_debug_every("approved_safe_slow", 1000)) {
    const auto & pk = ego_predicted_paths.front();
    RCLCPP_INFO(logger_, "[NERO_LC_PRED_FIX] approved frenet path SAFE at v %.2f: %zu poses, end %.1f s, prepare left %.1f s",
      getEgoVelocity(), pk.size(), pk.empty() ? 0.0 : static_cast<double>(pk.back().time), nero_prep_left);
  }
  {
    // only for debug purpose
    lane_change_debug_.collision_check_objects.clear();
    lane_change_debug_.collision_check_object_debug_lifetime +=
      (stop_watch_.toc(getModuleTypeStr()) / 1000);
    if (lane_change_debug_.collision_check_object_debug_lifetime > 2.0) {
      stop_watch_.toc(getModuleTypeStr(), true);
      lane_change_debug_.collision_check_object_debug_lifetime = 0.0;
      lane_change_debug_.collision_check_objects_after_approval.clear();
    }

    if (!safety_status.is_safe) {
      lane_change_debug_.collision_check_objects_after_approval = debug_data;
      // NERO_LC_DEBUG (mainlane-7, gap-ahead): what makes an APPROVED change unsafe (log only)
      if (std::getenv("NERO_LC_GAP_AHEAD") != nullptr && nero_lc_debug_every("approved_unsafe", 300)) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_GAP_AHEAD] approved path unsafe (%s, %zu ego paths, v %.2f): %s",
          nero_in_hold_mode() ? "strict" : "abort rss", ego_predicted_paths.size(), getEgoVelocity(),
          nero_first_unsafe(debug_data).c_str());
      }
    }
  }

  return safety_status;
}

// NERO_LC_STUCK_CLEAR=<gap m>[,<mode>] (abortsoa v12, 2026-12-07; Ahmed's ABORTPASS answer: "my instinct says do 2 [wait behind the
// parked car] ... but 30s wait isnt practical and crepping at walking speed is dangerous in a main street"). Upstream adds every
// current-lane object to the change's safety check once the robot is stuck (is_ego_stuck: stopped >= th_stop_time with a standing
// object ahead). Held on its approved path a few metres behind a parked car (forced e51 on v8, 1207-201644: 3.4 m behind 5823), the RSS
// box of that very car overlaps the robot's extended polygon from the first pose of the prediction (`582306 overlap_extended_polygon
// front 1 rss 1.2 min_lon 3.5`), so the approved path never turns safe again: the robot stood 30 s after the stream had gone. With the
// switch a STANDING object of the current lanes is judged against the approved path by the footprint clearance instead (from the robot
// to the end of the lane changing, as NERO_LC_PATH_CLEAR judges the path at the approval): >= <gap> m -> left out of the RSS check (the
// path goes around it), < <gap> m -> kept (the change stays held). Moving objects and every target-lane object are checked as before;
// obstacle_stop and every brake are untouched. Only while stuck; mode 1 = act, 2 = log only. Unset = the car.
void NormalLaneChange::nero_stuck_clear(lane_change::TargetObjects & objs) const
{
  struct Cfg
  {
    double gap{-1.0};
    int mode{1};
    double probe{-1.0};  // v12b 3rd field: the body gap a stand-start change must keep from the held standing car (log the candidates)
  };
  static const Cfg cfg = [] {
    Cfg k;
    if (const char * e = std::getenv("NERO_LC_STUCK_CLEAR"); e != nullptr && *e != '\0') {
      std::sscanf(e, "%lf,%d,%lf", &k.gap, &k.mode, &k.probe);
      std::fprintf(
        stderr, "[NERO_LC_STUCK_CLEAR] on: while stuck, a standing current-lane object the approved path clears by >= %.2f m is "
        "judged by that clearance, not the RSS (mode %d); stand-start probe %s (gap %.2f m)\n", k.gap, k.mode,
        k.probe > 0.0 ? "on" : "off", k.probe);
    }
    return k;
  }();
  if (cfg.gap <= 0.0 || !common_data_ptr_ || !common_data_ptr_->transient_data.is_ego_stuck) return;
  if (lane_change_parameters_->safety.collision_check.check_current_lane) return;  // checked by the car's own setting: as it is
  const auto & pts = status_.lane_change_path.path.points;
  if (pts.size() < 2 || objs.leading.empty() || filtered_objects_.current_lane.empty()) return;
  using utils::path_safety_checker::filter::velocity_filter;
  const auto stopped_th = common_data_ptr_->lc_param_ptr->safety.th_stopped_object_velocity;
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
  const auto & lc_end = status_.lane_change_path.info.lane_changing_end.position;
  std::vector<autoware_utils::Polygon2d> fps;
  for (size_t i = i0; i < pts.size(); ++i) {
    fps.push_back(utils::lane_change::get_ego_footprint(pts.at(i).point.pose, vi));
    if (autoware_utils::calc_distance2d(pts.at(i).point.pose.position, lc_end) < 1.0) break;
  }
  if (fps.empty()) return;
  ExtendedPredictedObjects kept;
  kept.reserve(objs.leading.size());
  std::string out, held;
  ExtendedPredictedObjects held_objs;  // v12b probe: the standing cars the approved path squeezes
  for (const auto & o : objs.leading) {
    const bool current = std::any_of(
      filtered_objects_.current_lane.begin(), filtered_objects_.current_lane.end(),
      [&](const auto & c) { return c.uuid == o.uuid; });
    if (!current || !velocity_filter(o.initial_twist, -std::numeric_limits<double>::epsilon(), stopped_th)) {
      kept.push_back(o);
      continue;
    }
    double min_d = std::numeric_limits<double>::max();
    for (const auto & fp : fps) min_d = std::min(min_d, static_cast<double>(boost::geometry::distance(fp, o.initial_polygon)));
    char buf[64];
    std::snprintf(buf, sizeof(buf), " %s %.2f m", autoware_utils::to_hex_string(o.uuid).substr(0, 6).c_str(), min_d);
    if (min_d >= cfg.gap) {
      out += buf;
      if (cfg.mode == 1) continue;
    } else {
      held += buf;
      held_objs.push_back(o);
    }
    kept.push_back(o);
  }
  static std::chrono::steady_clock::time_point last_log{};
  const auto now = std::chrono::steady_clock::now();
  const bool log_now = (!out.empty() || !held.empty()) && now - last_log > std::chrono::milliseconds(1000);
  if (log_now) {
    last_log = now;
    RCLCPP_INFO(
      logger_, "[NERO_LC_STUCK_CLEAR] %s stuck at v %.2f: the approved path clears standing%s (>= %.2f m: %s)%s%s",
      direction_ == Direction::LEFT ? "L" : "R", getEgoVelocity(), out.empty() ? " -" : out.c_str(), cfg.gap,
      cfg.mode == 1 ? "left out of the RSS" : "log only", held.empty() ? "" : "; kept (closer):", held.c_str());
  }
  objs.leading = std::move(kept);
  // v12b first experiment (log only): the approved path squeezes the standing car; what would a fresh change from here do?
  if (cfg.probe > 0.0 && !held_objs.empty() && log_now && !nero_preapprove_flag()) {
    nero_stand_probe(objs, held_objs, cfg.probe);
  }
}

// NERO_LC_STUCK_CLEAR 3rd field <gap m> (abortsoa v12b, 2026-12-07, LOG ONLY): held stuck on an approved change whose path squeezes a
// standing car of the current lane (v12a forced e51: 0.21-0.25 m, 3.4-4.7 m behind 5823), build the changes a stand start would make
// from the robot's pose now (the module's own builders: prepare 0 / 1 / 2 m on the previous module's path, the lane changing metrics of
// the standard lateral-acceleration samples from v now with launch accelerations 0.3 / 0.5 / 1.0 m/s2) and log for each: its lengths,
// the least footprint gap to every held standing car (robot -> lane changing end), and the RSS verdict against the change's objects
// with each held car left out where that gap is >= <gap> (strict = the normal RSS set, stuck = the stuck set) and the first unsafe
// object. Ahmed's pull-outs at deep parked cars (passes/deep): ~2 s more standing, out from standstill, crossing at 4-6 km/h, body gap
// ~0.9 m (0.46-1.2). Nothing is changed: no path, no state, no verdict.
void NormalLaneChange::nero_stand_probe(
  const lane_change::TargetObjects & objs, const ExtendedPredictedObjects & held_objs, const double gap_need) const
{
  try {
    const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
    const auto & target_lanes = get_target_lanes();
    if (target_lanes.empty() || prev_module_output_.path.points.size() < 2) return;
    const double v0 = getEgoVelocity();
    const auto sorted_lane_ids = utils::lane_change::get_sorted_lane_ids(common_data_ptr_);
    const auto & td = common_data_ptr_->transient_data;
    // where the robot is against each held car now
    std::string now_s;
    {
      const auto fp0 = utils::lane_change::get_ego_footprint(getEgoPose(), vi);
      for (const auto & o : held_objs) {
        char b[96];
        std::snprintf(
          b, sizeof(b), " %s body %.2f m, dist %.1f m", autoware_utils::to_hex_string(o.uuid).substr(0, 6).c_str(),
          static_cast<double>(boost::geometry::distance(fp0, o.initial_polygon)), o.dist_from_ego);
        now_s += b;
      }
    }
    RCLCPP_INFO(
      logger_, "[NERO_LC_STAND_PROBE] %s v %.2f stuck, held behind:%s | to_term_end %.1f to_term_start %.1f | prev path %zu pts",
      direction_ == Direction::LEFT ? "L" : "R", v0, now_s.c_str(), td.dist_to_terminal_end, td.dist_to_terminal_start,
      prev_module_output_.path.points.size());
    int n = 0;
    for (const double prep_len : {0.0, 1.0, 2.0}) {
      PathWithLaneId seg;
      if (!utils::lane_change::get_prepare_segment(common_data_ptr_, prev_module_output_.path, prep_len, seg) || seg.points.empty()) {
        RCLCPP_INFO(logger_, "[NERO_LC_STAND_PROBE]   prep %.0f m: no prepare segment", prep_len);
        continue;
      }
      const auto & lc_start = seg.points.back().point.pose;
      const double shift_length = lanelet::utils::getLateralDistanceToClosestLanelet(target_lanes, lc_start);
      const double seg_v = seg.points.back().point.longitudinal_velocity_mps;
      for (const double lon_acc : {0.3, 0.5, 1.0}) {
        const double prep_t = prep_len > 0.0 ? std::sqrt(2.0 * prep_len / lon_acc) : 0.0;
        const double prep_v = v0 + lon_acc * prep_t;
        LaneChangePhaseMetrics prep(prep_t, prep_len, prep_v, lon_acc, lon_acc, 0.0);
        const auto lc_metrics = calculation::calc_shift_phase_metrics(
          common_data_ptr_, shift_length, prep_v, std::max(seg_v, 4.17), lon_acc, td.dist_to_terminal_end - prep_len, false);
        for (const auto & lm : lc_metrics) {
          ++n;
          char head[200];
          std::snprintf(
            head, sizeof(head), "  #%d prep %.0f m %.1f s | lon %.1f lat_acc %.2f: lc %.1f m %.1f s v_end %.2f shift %.2f (seg v %.2f)",
            n, prep_len, prep_t, lon_acc, lm.lat_accel, lm.length, lm.duration, lm.velocity, shift_length, seg_v);
          LaneChangePath cand;
          try {
            cand = utils::lane_change::get_candidate_path(common_data_ptr_, prep, lm, seg, sorted_lane_ids, shift_length);
          } catch (const std::exception & e) {
            RCLCPP_INFO(logger_, "[NERO_LC_STAND_PROBE] %s | not built: %s", head, e.what());
            continue;
          }
          // footprint gap to each held car: from the robot to the lane changing end (+ the car's length)
          const auto & pts = cand.path.points;
          if (pts.size() < 2) continue;
          const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
          const auto & lc_end = cand.info.lane_changing_end.position;
          double max_head = 0.0;
          std::vector<double> gaps(held_objs.size(), std::numeric_limits<double>::max());
          const double ego_yaw = tf2::getYaw(getEgoPose().orientation);
          for (size_t i = i0; i < pts.size(); ++i) {
            const auto fp = utils::lane_change::get_ego_footprint(pts.at(i).point.pose, vi);
            for (size_t k = 0; k < held_objs.size(); ++k) {
              gaps[k] = std::min(gaps[k], static_cast<double>(boost::geometry::distance(fp, held_objs[k].initial_polygon)));
            }
            const double dy = autoware_utils::normalize_radian(tf2::getYaw(pts.at(i).point.pose.orientation) - ego_yaw);
            max_head = std::max(max_head, std::abs(dy));
            if (autoware_utils::calc_distance2d(pts.at(i).point.pose.position, lc_end) < 0.5) break;
          }
          lane_change::TargetObjects o2 = objs;
          std::string gs;
          for (size_t k = 0; k < held_objs.size(); ++k) {
            char b[64];
            std::snprintf(b, sizeof(b), " %s %.2f", autoware_utils::to_hex_string(held_objs[k].uuid).substr(0, 6).c_str(), gaps[k]);
            gs += b;
            if (gaps[k] >= gap_need) {
              o2.leading.erase(
                std::remove_if(o2.leading.begin(), o2.leading.end(), [&](const auto & x) { return x.uuid == held_objs[k].uuid; }),
                o2.leading.end());
            }
          }
          const auto pred = utils::lane_change::convert_to_predicted_paths(common_data_ptr_, cand, 1);
          CollisionCheckDebugMap d1, d2;
          const auto s1 = isLaneChangePathSafe(cand, pred, o2, common_data_ptr_->lc_param_ptr->safety.rss_params, d1);
          const auto s2 = isLaneChangePathSafe(cand, pred, o2, common_data_ptr_->lc_param_ptr->safety.rss_params_for_stuck, d2);
          RCLCPP_INFO(
            logger_, "[NERO_LC_STAND_PROBE] %s | gap%s (need %.2f) | max heading %.0f deg | objs %zu+%zu | strict %d%s%s | stuck %d%s%s",
            head, gs.c_str(), gap_need, max_head * 180.0 / M_PI, o2.leading.size(), o2.trailing.size(), s1.is_safe ? 1 : 0,
            s1.is_safe ? "" : ": ", s1.is_safe ? "" : nero_first_unsafe(d1).c_str(), s2.is_safe ? 1 : 0, s2.is_safe ? "" : ": ",
            s2.is_safe ? "" : nero_first_unsafe(d2).c_str());
        }
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_INFO(logger_, "[NERO_LC_STAND_PROBE] failed: %s", e.what());
  }
}

// NERO_LC_STAND_OUT=<body gap m>[,<max heading deg>[,<safe s>[,<mode 1 act | 2 log>]]] (abortsoa v12b, 2026-12-07; Ahmed's ABORTPASS
// answer: "my instinct says do 2 [wait behind the parked car] ... but 30s wait isnt practical and crepping at walking speed is dangerous
// in a main street"; what he did at deep parked cars he was stopped behind (passes/deep/DEEP_TABLE.md): ~2 s more standing, out from
// standstill, a full lane change around it, crossing the line at 4-6 km/h, body gap ~0.9 m (0.46-1.2), never a squeeze in the lane).
// Held stuck (is_ego_stuck, standing) on an approved change that is unsafe and whose path passes a standing car of the current lanes by
// less than <gap> (forced e51 on v12a: 0.21-0.25 m from 3.4-4.7 m behind 5823; the robot stood 30 s), the change is made again from
// where the robot stands: the module's own builders (prepare 1 then 2 m on the previous module's path, launch 0.5 / 1.0 / 0.3 m/s2,
// the standard lateral-acceleration samples; prepare 0 is never built: the shifter's yaw limit). The first candidate that clears every
// standing current-lane car by >= <gap> (footprint, robot -> lane changing end), turns at most <max heading> from the robot's heading,
// stays inside the target lane's far bound and is safe by the STRICT RSS (rss_params) against every other object of the change, for
// <safe s> continuously, replaces the approved path (the change stays approved: no cancel, which would hand the robot to the previous
// module's in-lane line = the squeeze). No candidate -> the hold stays (logged). Brakes, obstacle_stop and the RSS sets are untouched.
// Unset = the car.
struct NeroStandOutCfg
{
  double gap{-1.0};
  double head_deg{25.0};
  double safe_s{1.0};
  int mode{1};
};
static const NeroStandOutCfg & nero_stand_out_cfg()
{
  static const NeroStandOutCfg c = [] {
    NeroStandOutCfg k;
    if (const char * e = std::getenv("NERO_LC_STAND_OUT"); e != nullptr && *e != '\0') {
      std::sscanf(e, "%lf,%lf,%lf,%d", &k.gap, &k.head_deg, &k.safe_s, &k.mode);
      std::fprintf(
        stderr, "[NERO_LC_STAND_OUT] on: held stuck behind a standing car the approved path passes < %.2f m, a stand-start change "
        "around it (heading <= %.0f deg, strict RSS safe %.1f s) replaces it (mode %d)\n", k.gap, k.head_deg, k.safe_s, k.mode);
    }
    return k;
  }();
  return c;
}

std::optional<LaneChangePath> NormalLaneChange::nero_stand_out_pick(
  const lane_change::TargetObjects & objs, const ExtendedPredictedObjects & standing, const double gap_need,
  const double max_head_deg, std::string & why) const
{
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const auto & target_lanes = get_target_lanes();
  if (target_lanes.empty() || prev_module_output_.path.points.size() < 2) {
    why = "no lanes / previous path";
    return std::nullopt;
  }
  const double v0 = getEgoVelocity();
  const auto sorted_lane_ids = utils::lane_change::get_sorted_lane_ids(common_data_ptr_);
  const auto & td = common_data_ptr_->transient_data;
  const double ego_yaw = tf2::getYaw(getEgoPose().orientation);
  int n_built = 0, n_gap = 0, n_head = 0, n_bound = 0, n_unsafe = 0;
  double best_gap = -1.0;
  std::string first_unsafe;
  for (const double prep_len : {1.0, 2.0}) {
    PathWithLaneId seg;
    if (!utils::lane_change::get_prepare_segment(common_data_ptr_, prev_module_output_.path, prep_len, seg) || seg.points.empty()) {
      continue;
    }
    const auto & lc_start = seg.points.back().point.pose;
    const double shift_length = lanelet::utils::getLateralDistanceToClosestLanelet(target_lanes, lc_start);
    const double seg_v = seg.points.back().point.longitudinal_velocity_mps;
    for (const double lon_acc : {0.5, 1.0, 0.3}) {
      const double prep_t = std::sqrt(2.0 * prep_len / lon_acc);
      const double prep_v = v0 + lon_acc * prep_t;
      LaneChangePhaseMetrics prep(prep_t, prep_len, prep_v, lon_acc, lon_acc, 0.0);
      const auto lc_metrics = calculation::calc_shift_phase_metrics(
        common_data_ptr_, shift_length, prep_v, std::max(seg_v, 4.17), lon_acc, td.dist_to_terminal_end - prep_len, false);
      for (const auto & lm : lc_metrics) {
        LaneChangePath cand;
        try {
          PathWithLaneId seg_v_set = seg;
          utils::lane_change::set_prepare_velocity(seg_v_set, v0, prep_v);
          cand = utils::lane_change::get_candidate_path(common_data_ptr_, prep, lm, seg_v_set, sorted_lane_ids, shift_length);
        } catch (const std::exception &) {
          continue;
        }
        const auto & pts = cand.path.points;
        if (pts.size() < 2) continue;
        ++n_built;
        const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
        const auto & lc_end = cand.info.lane_changing_end.position;
        double max_head = 0.0, min_gap = std::numeric_limits<double>::max();
        for (size_t i = i0; i < pts.size(); ++i) {
          const auto fp = utils::lane_change::get_ego_footprint(pts.at(i).point.pose, vi);
          for (const auto & o : standing) {
            min_gap = std::min(min_gap, static_cast<double>(boost::geometry::distance(fp, o.initial_polygon)));
          }
          max_head = std::max(
            max_head, std::abs(autoware_utils::normalize_radian(tf2::getYaw(pts.at(i).point.pose.orientation) - ego_yaw)));
          if (autoware_utils::calc_distance2d(pts.at(i).point.pose.position, lc_end) < 0.5) break;
        }
        if (min_gap < gap_need) {
          ++n_gap;
          best_gap = std::max(best_gap, min_gap);
          continue;
        }
        if (max_head * 180.0 / M_PI > max_head_deg) {
          ++n_head;
          continue;
        }
        if (utils::lane_change::path_footprint_exceeds_target_lane_bound(common_data_ptr_, cand.shifted_path.path, vi)) {
          ++n_bound;
          continue;
        }
        // the standing cars it clears are judged by that clearance; every other object of the change by the strict RSS
        lane_change::TargetObjects o2 = objs;
        o2.leading.erase(
          std::remove_if(
            o2.leading.begin(), o2.leading.end(),
            [&](const auto & x) {
              return std::any_of(standing.begin(), standing.end(), [&](const auto & s) { return s.uuid == x.uuid; });
            }),
          o2.leading.end());
        const auto pred = utils::lane_change::convert_to_predicted_paths(common_data_ptr_, cand, 1);
        CollisionCheckDebugMap dbg;
        const auto st = isLaneChangePathSafe(cand, pred, o2, common_data_ptr_->lc_param_ptr->safety.rss_params, dbg);
        if (!st.is_safe) {
          if (n_unsafe++ == 0) first_unsafe = nero_first_unsafe(dbg);
          continue;
        }
        char b[220];
        std::snprintf(
          b, sizeof(b), "prep %.0f m / %.1f s at %.1f m/s2, lc %.1f m / %.1f s (lat %.2f m/s2), v_end %.2f, body gap %.2f m, heading %.0f deg",
          prep_len, prep_t, lon_acc, lm.length, lm.duration, lm.lat_accel, lm.velocity, min_gap, max_head * 180.0 / M_PI);
        why = b;
        return cand;
      }
    }
  }
  char b[320];
  std::snprintf(
    b, sizeof(b), "none of %d: %d pass the car < %.2f (best %.2f), %d turn > %.0f deg, %d leave the target lane, %d unsafe%s%s",
    n_built, n_gap, gap_need, best_gap, n_head, max_head_deg, n_bound, n_unsafe, n_unsafe > 0 ? " (first: " : "",
    n_unsafe > 0 ? (first_unsafe + ")").c_str() : "");
  why = b;
  return std::nullopt;
}

void NormalLaneChange::nero_stand_out(const bool approved_safe)
{
  const auto & cfg = nero_stand_out_cfg();
  if (cfg.gap <= 0.0) return;
  struct St
  {
    std::optional<std::chrono::steady_clock::time_point> safe_since;
    std::chrono::steady_clock::time_point last_log{};
    int swaps{0};
  };
  static std::unordered_map<const void *, St> states;
  auto & s = states[this];
  const auto now = std::chrono::steady_clock::now();
  const auto reset = [&] { s.safe_since.reset(); };
  if (
    type_ != LaneChangeModuleType::NORMAL || isAbortState() || approved_safe || !common_data_ptr_ ||
    !common_data_ptr_->transient_data.is_ego_stuck || getEgoVelocity() > 0.1) {
    reset();
    return;
  }
  if (lane_change_parameters_->safety.collision_check.check_current_lane) return;  // checked by the car's own setting: as it is
  const auto & pts = status_.lane_change_path.path.points;
  if (pts.size() < 2 || filtered_objects_.current_lane.empty()) {
    reset();
    return;
  }
  // the standing cars of the current lanes, and how close the held approved path passes them
  using utils::path_safety_checker::filter::velocity_filter;
  const auto stopped_th = common_data_ptr_->lc_param_ptr->safety.th_stopped_object_velocity;
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const auto objs = get_target_objects(filtered_objects_, get_current_lanes());
  ExtendedPredictedObjects standing;
  for (const auto & o : objs.leading) {
    const bool current = std::any_of(
      filtered_objects_.current_lane.begin(), filtered_objects_.current_lane.end(),
      [&](const auto & c) { return c.uuid == o.uuid; });
    if (current && velocity_filter(o.initial_twist, -std::numeric_limits<double>::epsilon(), stopped_th)) standing.push_back(o);
  }
  if (standing.empty()) {
    reset();
    return;
  }
  const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
  const auto & lc_end = status_.lane_change_path.info.lane_changing_end.position;
  double appr_gap = std::numeric_limits<double>::max();
  for (size_t i = i0; i < pts.size(); ++i) {
    const auto fp = utils::lane_change::get_ego_footprint(pts.at(i).point.pose, vi);
    for (const auto & o : standing) appr_gap = std::min(appr_gap, static_cast<double>(boost::geometry::distance(fp, o.initial_polygon)));
    if (autoware_utils::calc_distance2d(pts.at(i).point.pose.position, lc_end) < 1.0) break;
  }
  if (appr_gap >= cfg.gap) {
    reset();
    return;
  }
  std::string why;
  auto cand = nero_stand_out_pick(objs, standing, cfg.gap, cfg.head_deg, why);
  const bool log_now = now - s.last_log > std::chrono::milliseconds(1000);
  if (!cand) {
    reset();
    if (log_now) {
      s.last_log = now;
      RCLCPP_INFO(
        logger_, "[NERO_LC_STAND_OUT] %s held (approved path passes a standing car at %.2f m < %.2f): %s",
        direction_ == Direction::LEFT ? "L" : "R", appr_gap, cfg.gap, why.c_str());
    }
    return;
  }
  if (!s.safe_since) s.safe_since = now;
  const double safe_for = std::chrono::duration<double>(now - *s.safe_since).count();
  if (safe_for < cfg.safe_s) {
    if (log_now) {
      s.last_log = now;
      RCLCPP_INFO(
        logger_, "[NERO_LC_STAND_OUT] %s candidate safe for %.1f s (< %.1f): %s", direction_ == Direction::LEFT ? "L" : "R",
        safe_for, cfg.safe_s, why.c_str());
    }
    return;
  }
  s.last_log = now;
  if (cfg.mode != 1) {
    RCLCPP_INFO(
      logger_, "[NERO_LC_STAND_OUT] %s would replace the held approved path (passes a standing car at %.2f m): %s (log only)",
      direction_ == Direction::LEFT ? "L" : "R", appr_gap, why.c_str());
    reset();
    return;
  }
  ++s.swaps;
  RCLCPP_INFO(
    logger_, "[NERO_LC_STAND_OUT] %s REPLACED the held approved path (it passed a standing car at %.2f m) after %.1f s safe: %s (#%d)",
    direction_ == Direction::LEFT ? "L" : "R", appr_gap, safe_for, why.c_str(), s.swaps);
  status_.lane_change_path = std::move(*cand);
  reset();
}

// NERO_LC_RUN_CLEAR=<gap m>[,<trigger m>[,<max bump m>[,<max heading deg>[,<max a_lat m/s2>[,<mode 1 act | 2 log>]]]]] (abortsoa v12d,
// 2026-12-08; Ahmed's own passes of deep parked cars, passes/PASS_TABLE.md + passes/deep/DEEP_TABLE.md: still moving he is out from
// ~26 m before the car's rear, a full change at 16-17 km/h, body gap 0.94 m, never closer than 0.46 m). Forced e53 / e51b on v12c
// (1207-235802, 1208-000049, 1208-000625): the waiting left change is approved 26 m before parked car 5823 at 14-16 km/h; it is the
// gentle 59 m / 14.6 s shape (NERO_LC_GRADUAL_HEAD's 5 deg), so the robot is only 37 % into it at 5823's rear, and NERO_LC_PATH_CLEAR
// measured 0.62 m against a box that was 0.25 m shallower seen from 23-33 m than from 17 m on. The approved path really passes the
// car at 0.34 m (the behavior path in the trace) and the robot's front-right corner passes its rear-left corner at 0.39-0.42 m at
// 8-13 km/h. Nothing (upstream neither) looks at an approved path against a standing object of the current lanes again.
// With the switch, while a NORMAL lane change is approved (not aborting, its last verdict safe; not a frenet path), every cycle the
// approved path's footprint (walked every 0.5 m, the robot -> the lane changing end) is measured against the CURRENT polygon of every
// standing object (|v| <= th_stopped) that touches the current lanes. One passed closer than <trigger> (default <gap> - 0.1) with the
// target lane on the path's other side makes the approved path BUMP sideways toward the target lane:
//   offset(s) = D x smootherstep((s - s0) / (s1 - s0))  from s0 = max(1 m, 0.5 s x v) ahead of the robot (no offset, slope or curvature
//               step there) to s1 = 0.5 m before the first pose within <gap> of the car,
//   offset(s) = D x rem(s) / rem(s1)  after s1 (rem = the path's distance left to the target lane's centre line): the rest of the
//               change is the approved one scaled, so it never crosses the target centre and ends at the same lane changing end.
// D = the smallest of 0.10, 0.15 ... <max bump> whose path keeps >= <gap> to every such car and brings no other standing object under
// min(<gap>, the gap it had), with the added heading atan(1.875 D / (s1 - s0)) <= <max heading> and the added lateral acceleration
// 5.77 D v^2 / (s1 - s0)^2 <= <max a_lat>. The bumped path must then pass the approved-path check with the STRICT RSS (rss_params)
// and the check it will be held to (isApprovedPathSafe(), verdict only as NERO_LC_APPROVE_CHECK calls it); only then it replaces the
// approved path's points (same change: info, lane changing end, lane ids, speeds, lamp untouched; the change stays approved).
// No such bump (too late, limits, another standing object, unsafe) -> the approved path is kept as it is, with the reason logged.
// No approval is held, no cancel / abort / stop is made, brakes and obstacle_stop are untouched. Mode 2 = log only. Unset = the car.
struct NeroRunClearCfg
{
  double gap{-1.0};
  double trigger{-1.0};
  double max_bump{0.6};
  double head_deg{6.0};
  double a_lat{0.6};
  int mode{1};
};
static const NeroRunClearCfg & nero_run_clear_cfg()
{
  static const NeroRunClearCfg c = [] {
    NeroRunClearCfg k;
    if (const char * e = std::getenv("NERO_LC_RUN_CLEAR"); e != nullptr && *e != '\0') {
      std::sscanf(e, "%lf,%lf,%lf,%lf,%lf,%d", &k.gap, &k.trigger, &k.max_bump, &k.head_deg, &k.a_lat, &k.mode);
      if (k.gap > 0.0) {
        if (k.trigger <= 0.0 || k.trigger > k.gap) k.trigger = std::max(0.05, k.gap - 0.1);
        k.max_bump = std::clamp(k.max_bump, 0.1, 1.5);
        std::fprintf(
          stderr, "[NERO_LC_RUN_CLEAR] on: an approved path that passes a standing current-lane car < %.2f m is bumped toward the "
          "target lane to >= %.2f m (bump <= %.2f m, heading <= +%.1f deg, a_lat <= +%.2f m/s2, strict RSS; mode %d)\n",
          k.trigger, k.gap, k.max_bump, k.head_deg, k.a_lat, k.mode);
      }
    }
    return k;
  }();
  return c;
}

void NormalLaneChange::nero_run_clear(const bool approved_safe)
{
  const auto & cfg = nero_run_clear_cfg();
  if (cfg.gap <= 0.0) return;
  if (type_ != LaneChangeModuleType::NORMAL || isAbortState() || !status_.is_valid_path || !common_data_ptr_) return;
  if (direction_ != Direction::LEFT && direction_ != Direction::RIGHT) return;
  auto & pts = status_.lane_change_path.path.points;
  if (pts.size() < 3) return;
  struct St
  {
    bool has_end{false};
    double ex{0.0}, ey{0.0};  // the approved path's lane changing end: another one = another approved path (the count restarts)
    int bumps{0};
    std::chrono::steady_clock::time_point last_try{}, last_log{};
  };
  static std::unordered_map<const void *, St> states;
  struct P
  {
    double x, y, yaw, s;
  };
  struct Obj
  {
    const ExtendedPredictedObject * o;
    bool current;                                     // touches the current lanes (may trigger)
    double cx, cy, r;                                 // centre and reach of its polygon
    double gap{std::numeric_limits<double>::max()};   // least footprint gap on the approved path
    double gap2{std::numeric_limits<double>::max()};  // on the bumped path
    double first_s{-1.0};                             // the first walked pose of the approved path within <gap> of it
    P at{0.0, 0.0, 0.0, 0.0};                         // the approved path's pose of the least gap
    bool trigger{false};
  };
  const auto fmt = [](const char * f, auto... a) {
    char b[640];
    std::snprintf(b, sizeof(b), f, a...);
    return std::string(b);
  };
  try {
    using utils::path_safety_checker::filter::velocity_filter;
    const auto & lanes_polygon = *common_data_ptr_->lanes_polygon_ptr;
    const auto stopped_th = common_data_ptr_->lc_param_ptr->safety.th_stopped_object_velocity;
    const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
    const double sign = direction_ == Direction::LEFT ? 1.0 : -1.0;
    const char * dir = direction_ == Direction::LEFT ? "L" : "R";
    const double v = getEgoVelocity();

    // the approved path from the robot to the end of its lane changing
    const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
    const size_t i_end =
      autoware::motion_utils::findNearestIndex(pts, status_.lane_change_path.info.lane_changing_end.position);
    if (i_end < i0 + 2) return;
    std::vector<P> base;
    base.reserve(i_end - i0 + 1);
    for (size_t i = i0; i <= i_end; ++i) {
      const auto & q = pts[i].point.pose;
      const double s =
        base.empty() ? 0.0 : base.back().s + std::hypot(q.position.x - base.back().x, q.position.y - base.back().y);
      base.push_back({q.position.x, q.position.y, tf2::getYaw(q.orientation), s});
    }

    // the standing objects near it (cheap: centre distances only)
    const double fp_reach =
      std::hypot(std::max(vi.max_longitudinal_offset_m, vi.rear_overhang_m), 0.5 * vi.vehicle_width_m);
    const double near = fp_reach + cfg.gap + cfg.max_bump + 1.0;
    std::vector<Obj> objs;
    bool any_current = false;
    const auto consider = [&](const auto & list, const bool may_trigger) {
      for (const auto & o : list) {
        if (o.dist_from_ego + 0.5 * o.shape.dimensions.x < -2.0 || o.dist_from_ego - 0.5 * o.shape.dimensions.x > 60.0) continue;
        if (!velocity_filter(o.initial_twist, -std::numeric_limits<double>::epsilon(), stopped_th)) continue;
        const auto & ring = o.initial_polygon.outer();
        if (ring.size() < 3) continue;
        double cx = 0.0, cy = 0.0, r = 0.0;
        for (const auto & p : ring) {
          cx += p.x();
          cy += p.y();
        }
        cx /= static_cast<double>(ring.size());
        cy /= static_cast<double>(ring.size());
        for (const auto & p : ring) r = std::max(r, std::hypot(p.x() - cx, p.y() - cy));
        double d_min = std::numeric_limits<double>::max();
        for (const auto & b : base) d_min = std::min(d_min, std::hypot(b.x - cx, b.y - cy));
        if (d_min > r + near) continue;
        Obj ob;
        ob.o = &o;
        ob.current = may_trigger && !boost::geometry::disjoint(o.initial_polygon, lanes_polygon.current);
        ob.cx = cx;
        ob.cy = cy;
        ob.r = r;
        any_current = any_current || ob.current;
        objs.push_back(ob);
      }
    };
    consider(filtered_objects_.current_lane, true);
    consider(filtered_objects_.others, true);
    if (!any_current) return;
    consider(filtered_objects_.target_lane_leading.stopped, false);
    consider(filtered_objects_.target_lane_leading.stopped_at_bound, false);

    // the footprint walked every 0.5 m against them (second = the bumped path)
    const auto walk = [&](const std::vector<P> & w, const bool second) {
      for (auto & ob : objs) (second ? ob.gap2 : ob.gap) = std::numeric_limits<double>::max();
      for (size_t i = 0; i < w.size(); ++i) {
        const bool last = i + 1 >= w.size();
        const double len = last ? 0.0 : w[i + 1].s - w[i].s;
        const size_t n = last ? 1 : std::max<size_t>(1, static_cast<size_t>(std::ceil(len / 0.5)));
        for (size_t k = 0; k < n; ++k) {
          P q = w[i];
          if (k > 0) {
            const double t = static_cast<double>(k) / static_cast<double>(n);
            q.x += (w[i + 1].x - w[i].x) * t;
            q.y += (w[i + 1].y - w[i].y) * t;
            q.yaw += autoware_utils::normalize_radian(w[i + 1].yaw - w[i].yaw) * t;
            q.s += len * t;
          }
          std::optional<autoware_utils::Polygon2d> fp;
          for (auto & ob : objs) {
            if (std::hypot(q.x - ob.cx, q.y - ob.cy) > ob.r + near) continue;
            if (!fp) {
              geometry_msgs::msg::Pose pose;
              pose.position.x = q.x;
              pose.position.y = q.y;
              pose.orientation = autoware_utils::create_quaternion_from_yaw(q.yaw);
              fp = utils::lane_change::get_ego_footprint(pose, vi);
            }
            const double d = boost::geometry::distance(*fp, ob.o->initial_polygon);
            if (second) {
              ob.gap2 = std::min(ob.gap2, d);
              continue;
            }
            if (d < ob.gap) {
              ob.gap = d;
              ob.at = q;
            }
            if (d < cfg.gap && ob.first_s < 0.0) ob.first_s = q.s;
          }
        }
      }
    };
    walk(base, false);

    // the cars that trigger: under the trigger, the target lane on the path's other side
    const Obj * nearest = nullptr;  // the closest passed standing object of the current lanes
    const Obj * worst = nullptr;    // the closest passed trigger
    int n_side = 0;
    for (auto & ob : objs) {
      if (!ob.current) continue;
      if (nearest == nullptr || ob.gap < nearest->gap) nearest = &ob;
      if (ob.gap >= cfg.trigger) continue;
      const double lat = -(ob.cx - ob.at.x) * std::sin(ob.at.yaw) + (ob.cy - ob.at.y) * std::cos(ob.at.yaw);
      if (sign * lat >= 0.0) {
        ++n_side;
        continue;
      }
      ob.trigger = true;
      if (worst == nullptr || ob.gap < worst->gap) worst = &ob;
    }
    auto & s = states[this];
    const auto now = std::chrono::steady_clock::now();
    {
      const auto & e = status_.lane_change_path.info.lane_changing_end.position;
      if (!s.has_end || std::hypot(e.x - s.ex, e.y - s.ey) > 0.5) {
        s.has_end = true;
        s.ex = e.x;
        s.ey = e.y;
        s.bumps = 0;
      }
    }
    const bool log_now = now - s.last_log > std::chrono::milliseconds(1000);
    const auto id = [](const Obj & ob) { return autoware_utils::to_hex_string(ob.o->uuid).substr(0, 6); };
    if (worst == nullptr) {
      if (nearest != nullptr && nearest->gap < cfg.gap + 0.5 && log_now) {
        s.last_log = now;
        RCLCPP_INFO(
          logger_, "[NERO_LC_RUN_CLEAR] %s passes: the approved path passes standing %s (%.1f m ahead) at %.2f m (%s), v %.2f, "
          "%d bump(s) so far", dir, id(*nearest).c_str(), nearest->o->dist_from_ego, nearest->gap,
          n_side > 0 ? "on the change side of the path: a bump would close on it" :
                       fmt(">= %.2f m", cfg.trigger).c_str(), v, s.bumps);
      }
      return;
    }
    const auto kept = [&](const std::string & why) {
      if (!log_now) return;
      s.last_log = now;
      RCLCPP_INFO(
        logger_, "[NERO_LC_RUN_CLEAR] %s kept: the approved path passes standing %s (%.1f m ahead) at %.2f m (< %.2f), v %.2f: %s",
        dir, id(*worst).c_str(), worst->o->dist_from_ego, worst->gap, cfg.trigger, v, why.c_str());
    };
    if (!approved_safe) return kept("the approved path is unsafe now (the hold / cancel / abort chain decides)");
    if (status_.lane_change_path.type == lane_change::PathType::FrenetPlanner) return kept("a frenet (terminal) path: not handled");
    if (s.bumps >= 4) return kept("bumped 4 times already");
    if (now - s.last_try < std::chrono::milliseconds(cfg.mode == 1 ? 300 : 1000)) return;
    s.last_try = now;

    // the bump: from s0 ahead of the robot to its full size s1, 0.5 m before the first pose within <gap> of a trigger
    double s_first = std::numeric_limits<double>::max();
    for (const auto & ob : objs) {
      if (ob.trigger && ob.first_s >= 0.0) s_first = std::min(s_first, ob.first_s);
    }
    const double s0 = std::max(1.0, 0.5 * v);
    const double s1 = s_first - 0.5;
    const double len = s1 - s0;
    if (len < 2.0) {
      return kept(fmt("too late: the path is within %.2f m of it from %.1f m ahead (a bump needs >= %.1f m)", cfg.gap, s_first, s0 + 2.5));
    }
    const auto & tl = common_data_ptr_->target_lanes_path.points;
    size_t ia = 0;
    while (ia + 1 < base.size() && base[ia + 1].s <= s1) ++ia;
    if (tl.size() < 2 || ia + 1 >= base.size()) return kept("no target centre line beside it");
    // v12e (nero_lint): calcLateralOffset(tl, p) copied the whole target lane path per call (removeOverlapPoints) for every
    // pose below. The same numbers without the copies: the overlap-removed centre line once (eps 1e-8 per axis against the
    // last kept point), then per pose its arithmetic: the nearest point (first strict minimum, 2D), the segment chosen by
    // the signed projection onto the next one (<= 0 -> the one before), the cross product over the segment's length.
    std::vector<geometry_msgs::msg::Point> tlp;
    tlp.reserve(tl.size());
    for (const auto & q : tl) {
      const auto & qp = q.point.pose.position;
      if (!tlp.empty() && std::abs(tlp.back().x - qp.x) < 1.0e-8 && std::abs(tlp.back().y - qp.y) < 1.0e-8) continue;
      tlp.push_back(qp);
    }
    const auto lat_to_tl = [&tlp](const geometry_msgs::msg::Point & p) {
      if (tlp.size() < 2) return std::numeric_limits<double>::quiet_NaN();
      size_t k = 0;
      double best = std::numeric_limits<double>::max();
      for (size_t j = 0; j < tlp.size(); ++j) {
        const double dd = (tlp[j].x - p.x) * (tlp[j].x - p.x) + (tlp[j].y - p.y) * (tlp[j].y - p.y);
        if (dd < best) {
          best = dd;
          k = j;
        }
      }
      size_t sg = k;
      if (k == tlp.size() - 1) {
        sg = k - 1;
      } else if (k > 0) {
        const double ux = tlp[k + 1].x - tlp[k].x, uy = tlp[k + 1].y - tlp[k].y;
        if (ux * (p.x - tlp[k].x) + uy * (p.y - tlp[k].y) <= 0.0) sg = k - 1;
      }
      const double sx = tlp[sg + 1].x - tlp[sg].x, sy = tlp[sg + 1].y - tlp[sg].y;
      const double n = std::hypot(sx, sy);
      return n > 0.0 ? (sx * (p.y - tlp[sg].y) - sy * (p.x - tlp[sg].x)) / n : std::numeric_limits<double>::quiet_NaN();
    };
    std::vector<double> rem(base.size(), 0.0);  // the approved path's distance left to the target centre line (from ia on)
    for (size_t i = ia; i < base.size(); ++i) {
      const double off = lat_to_tl(pts[i0 + i].point.pose.position);
      rem[i] = std::isfinite(off) ? std::max(0.0, -sign * off) : 0.0;
    }
    const double rem_end = rem.back();
    const double t1 = (s1 - base[ia].s) / std::max(1e-3, base[ia + 1].s - base[ia].s);
    const double rem1 = rem[ia] + (rem[ia + 1] - rem[ia]) * std::clamp(t1, 0.0, 1.0) - rem_end;
    if (rem1 < 0.5) return kept(fmt("the path is %.2f m from the target centre line there", rem1));
    const auto smooth = [](double u) {
      u = std::clamp(u, 0.0, 1.0);
      return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
    };
    const double v_ref = std::max(v, 1.0);
    std::vector<P> bumped;
    std::vector<double> dl(base.size(), 0.0);
    // the path bumped by d, walked: the least gap to the triggers, and a standing object it would close on (if any)
    const auto build = [&](const double d, const Obj *& closed) {
      for (size_t i = 0; i < base.size(); ++i) {
        const double sv = base[i].s;
        dl[i] = sv <= s0 ? 0.0 :
                sv < s1 ? d * smooth((sv - s0) / len) : d * std::clamp((rem[i] - rem_end) / rem1, 0.0, 1.0);
      }
      bumped = base;
      for (size_t i = 0; i < base.size(); ++i) {
        const size_t a = i > 0 ? i - 1 : i, b = i + 1 < base.size() ? i + 1 : i;
        if (dl[a] <= 0.0 && dl[i] <= 0.0 && dl[b] <= 0.0) continue;
        const double ds = base[b].s - base[a].s;
        const double slope = ds > 1e-3 ? (dl[b] - dl[a]) / ds : 0.0;
        bumped[i].x = base[i].x - sign * std::sin(base[i].yaw) * dl[i];
        bumped[i].y = base[i].y + sign * std::cos(base[i].yaw) * dl[i];
        bumped[i].yaw = base[i].yaw + sign * std::atan(slope);
      }
      walk(bumped, true);
      closed = nullptr;
      double g_tr = std::numeric_limits<double>::max();
      for (const auto & ob : objs) {
        if (ob.trigger) {
          g_tr = std::min(g_tr, ob.gap2);
        } else if (ob.gap2 < std::min(ob.gap, cfg.gap) - 1e-3) {
          closed = &ob;
        }
      }
      return g_tr;
    };
    const auto head_of = [&](const double d) { return std::atan(1.875 * d / len) * 180.0 / M_PI; };
    const auto a_lat_of = [&](const double d) { return 5.774 * d * v_ref * v_ref / (len * len); };
    double d_ok = -1.0, g_new = 0.0, best = -1.0, best_d = 0.0;
    bool full = false;
    std::string stop_why;
    for (double d = 0.10; d <= cfg.max_bump + 1e-6; d += 0.05) {
      if (d > 0.8 * rem1) {
        stop_why = fmt("a bump of %.2f m would reach the target centre line (%.2f m left there)", d, rem1);
        break;
      }
      if (head_of(d) > cfg.head_deg || a_lat_of(d) > cfg.a_lat) {
        stop_why = fmt(
          "a bump of %.2f m over %.1f m turns %.1f deg more at +%.2f m/s2 (limits %.1f deg, %.2f m/s2)", d, len, head_of(d),
          a_lat_of(d), cfg.head_deg, cfg.a_lat);
        break;
      }
      const Obj * closed = nullptr;
      const double g_tr = build(d, closed);
      if (closed != nullptr) {
        stop_why = fmt(
          "a bump of %.2f m passes standing %s at %.2f m (it had %.2f)", d, id(*closed).c_str(), closed->gap2, closed->gap);
        break;
      }
      if (g_tr > best) {
        best = g_tr;
        best_d = d;
      }
      if (g_tr >= cfg.gap) {
        full = true;
        break;
      }
    }
    if (stop_why.empty() && !full) stop_why = fmt("no bump up to %.2f m clears it by %.2f m", cfg.max_bump, cfg.gap);
    // the full gap, or (too late / at a limit for it) the largest bump inside the limits when it gains >= 0.05 m and keeps >= 0.30 m
    if (full || (best >= worst->gap + 0.05 && best >= 0.30)) {
      d_ok = best_d;
      g_new = best;
      if (!full) {
        const Obj * closed = nullptr;
        build(d_ok, closed);  // `bumped` again as for best_d
      }
    }
    if (d_ok < 0.0) {
      return kept(stop_why + (best >= 0.0 ? fmt(" (best: %.2f m with a bump of %.2f m over %.1f m)", best, best_d, len) : ""));
    }
    const double head = head_of(d_ok), a_lat = a_lat_of(d_ok);

    // the bumped path in the approved path's place, judged as an approved path: the strict RSS first, then the check it is held to
    const decltype(status_.lane_change_path.path.points) saved(
      pts.begin() + static_cast<long>(i0), pts.begin() + static_cast<long>(i_end) + 1);
    for (size_t i = 0; i < base.size(); ++i) {
      if (bumped[i].x == base[i].x && bumped[i].y == base[i].y && bumped[i].yaw == base[i].yaw) continue;
      auto & q = pts[i0 + i].point.pose;
      q.position.x = bumped[i].x;
      q.position.y = bumped[i].y;
      q.orientation = autoware_utils::create_quaternion_from_yaw(bumped[i].yaw);
    }
    const auto restore = [&] { std::copy(saved.begin(), saved.end(), pts.begin() + static_cast<long>(i0)); };
    bool unsafe_strict = false, unsafe_held = false;
    std::string why_unsafe;
    try {
      nero_run_clear_strict() = true;
      unsafe_strict = nero_approve_check_unsafe(why_unsafe);
      nero_run_clear_strict() = false;
      if (!unsafe_strict && !nero_in_hold_mode()) unsafe_held = nero_approve_check_unsafe(why_unsafe);
    } catch (...) {
      nero_run_clear_strict() = false;
      restore();
      throw;
    }
    const std::string what = fmt(
      "%.2f m toward the target lane, full %.1f m ahead (from %.1f m, +%.1f deg, +%.2f m/s2 at %.2f m/s; %.2f m to the target centre "
      "there): it passes standing %s (%.1f m ahead) at %.2f m (< %.2f), bumped %.2f m (%s %.2f%s%s)",
      d_ok, s1, s0, head, a_lat, v_ref, rem1, id(*worst).c_str(), worst->o->dist_from_ego, worst->gap, cfg.trigger, g_new,
      full ? ">=" : "<", cfg.gap, full ? "" : ", the most inside the limits: ", full ? "" : stop_why.c_str());
    if (unsafe_strict || unsafe_held) {
      restore();
      return kept(
        "a bump of " + what + " is unsafe by " + (unsafe_strict ? "the strict RSS: " : "the check it is held to: ") + why_unsafe);
    }
    s.last_log = now;
    if (cfg.mode != 1) {
      restore();
      RCLCPP_INFO(logger_, "[NERO_LC_RUN_CLEAR] %s would bump the approved path %s; strict RSS safe (log only)", dir, what.c_str());
      return;
    }
    ++s.bumps;
    RCLCPP_INFO(
      logger_, "[NERO_LC_RUN_CLEAR] %s BUMPED the approved path %s; strict RSS safe (#%d)", dir, what.c_str(), s.bumps);
  } catch (const std::exception & e) {
    nero_run_clear_strict() = false;
    RCLCPP_INFO(logger_, "[NERO_LC_RUN_CLEAR] failed (the approved path is kept): %s", e.what());
  }
}

bool NormalLaneChange::nero_approve_check_unsafe(std::string & why) const
{
  // the queue bookkeeping isApprovedPathSafe() writes for the approved path (appr_*): kept as it was
  const bool q_on = const_cast<NormalLaneChange *>(this)->nero_queue_on();
  std::optional<NeroQueueState> q_saved;
  if (q_on) {
    const auto it = nero_queue_states().find(this);
    if (it != nero_queue_states().end()) q_saved = it->second;
  }
  nero_preapprove_why().clear();
  nero_preapprove_flag() = true;
  PathSafetyStatus st{true, false};
  try {
    st = isApprovedPathSafe();
  } catch (...) {
    nero_preapprove_flag() = false;
    if (q_on) {
      if (q_saved) nero_queue_states()[this] = *q_saved; else nero_queue_states().erase(this);
    }
    throw;
  }
  nero_preapprove_flag() = false;
  if (q_on) {
    if (q_saved) nero_queue_states()[this] = *q_saved; else nero_queue_states().erase(this);
  }
  why = nero_preapprove_why().empty() ? std::string("-") : nero_preapprove_why();
  return !st.is_safe;
}

bool NormalLaneChange::nero_lead_approve_refuses(std::string & why) const
{
  // NERO_LC_LEAD_APPROVE (see nero_lead_approve_cfg): the approved-path check with the target-lane leaders braking from now
  const auto & c = nero_lead_approve_cfg();
  if (!c.on) return false;
  auto & leading = const_cast<NormalLaneChange *>(this)->filtered_objects_.target_lane_leading.moving;
  if (leading.empty()) return false;
  const auto saved = leading;
  std::string ids;
  for (auto & o : leading) {
    if (o.dist_from_ego <= 0.0 || !utils::path_safety_checker::filter::is_vehicle(o.classification)) continue;
    const double v = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    if (v < c.v_min) continue;
    const std::string uid = autoware_utils::to_hex_string(o.uuid);
    if (nero_lead_brake_stop_from_ego(uid) >= 0.0) continue;  // already predicted braking (NERO_LC_LEAD_BRAKE / NERO_LC_LEAD_QUEUE)
    nero_brake_replace(o, v, c.a);
    char b[96];
    std::snprintf(b, sizeof(b), "%s%s %.1f m ahead at %.2f", ids.empty() ? "" : ", ", uid.substr(0, 6).c_str(), o.dist_from_ego, v);
    ids += b;
  }
  if (ids.empty()) return false;
  std::string w;
  bool unsafe = false;
  try {
    unsafe = nero_approve_check_unsafe(w);
  } catch (...) {
    leading = saved;
    throw;
  }
  leading = saved;
  if (unsafe) {
    char b[64];
    std::snprintf(b, sizeof(b), " braking %.1f m/s2 from now: ", c.a);
    why = "leader may brake: " + ids + b + w;
  }
  return unsafe;
}

bool NormalLaneChange::nero_approve_preview_refuses(const LaneChangePath & path, std::string & why) const
{
  // NERO_LC_APPROVE_CHECK=<mode>,<clip s>,<peak window s> (see updateLaneChangeStatus). Fable research/fable_lc2check/REPORT.md section 3:
  // the approved check re-reads a car behind every cycle; R79's speed-up clause takes a two-point difference against a sample 1 s old, so
  // a car whose reported speed dips just before the approval is read faster within the next second (1201-103035: 7.36 at the approval,
  // 7.74 against the 7.09 dip -> +0.65 m/s2 -> 9.03 m/s, S_crit margin +5.5 -> -4.0), and the abort RSS then fails at the clipped last
  // pose of the approved prediction. Preview: v* = the highest speed of the last <peak window> s + (rise >= 0.5 m/s2 ? rise x t_react : 0),
  // rise = (highest - lowest of the last 1.0 s) / min(1 s, history age) (<= 2.5); refuse unless
  //  (A) the approved form of S_crit (no choosing margin) holds at v* at the robot's leave pose one 0.5 s step later, or
  //  (B) the abort RSS (rss_params_for_abort) holds at the end of the change with the car at v_B = max(peak, v_now + rise_now x 1.5 s)
  //      travelling <clip s> longer than the change takes.
  // Measured holders (NERO_LC_R79_YIELD's latch) are exempt (the approved check lets them out as well).
  // 4th field = 1 (lczone 2026-12-02, Ahmed: "test with indecisive drivers ... the robot should know when to commit"; sim
  // scenarios/lczone/stress3.yaml waver1 1202-135237: a driver behind yielded to the lamp, 8 -> 6.5 m/s, and changed his mind at 20.86 s;
  // R79's S_crit let him out and the change was approved at 21.4 s while he was speeding up again; 0.05 s later NERO_LC_REAR_ACCEL's 1 s
  // least squares flagged him (1.01 m/s2 -> 10.8 m/s in 3 s, "not let out by R79, left to the RSS") and the approved check aborted at
  // 22.0 s (rss 18.0 > gap 16.8): an out-and-back. B took his speed-up from the oldest sample of the last second (a V: none), and A is
  // R79's, which REAR_ACCEL switches off for him a moment later. With the field a car whose speed has risen since the lowest sample of
  // the last 1.0 s (that low >= 0.2 s old) by >= REAR_ACCEL's dv_min at >= its a_th is judged now as REAR_ACCEL will judge it: no A, B with
  // REAR_ACCEL's prediction (that rate, <= a_max, for t_acc s, <= v_max) travelled over the change. Needs NERO_LC_REAR_ACCEL on.
  // Only ever refuses more. Unset = as lc2check_1201.
  static const std::array<double, 4> cfg = [] {
    std::array<double, 4> c{0.0, 0.0, 1.5, 0.0};
    if (const char * e = std::getenv("NERO_LC_APPROVE_CHECK")) std::sscanf(e, "%lf,%lf,%lf,%lf", &c[0], &c[1], &c[2], &c[3]);
    c[1] = std::max(0.0, c[1]);
    c[2] = std::clamp(c[2], 1.0, 3.0);
    return c;
  }();
  static const std::array<double, 4> r79 = [] {
    std::array<double, 4> p{-1.0, 0.4, 1.0, 0.0};
    if (const char * e = std::getenv("NERO_LC_R79_REAR")) std::sscanf(e, "%lf,%lf,%lf,%lf", &p[0], &p[1], &p[2], &p[3]);
    return p;
  }();
  if (!common_data_ptr_ || !common_data_ptr_->is_data_available() || !common_data_ptr_->is_lanes_available()) return false;
  const auto & current_lanes = get_current_lanes();
  if (current_lanes.empty() || get_target_lanes().empty() || path.path.points.empty()) return false;
  const auto target_objects = get_target_objects(filtered_objects_, current_lanes);
  if (target_objects.trailing.empty()) return false;
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const double stopped_th = lane_change_parameters_->safety.th_stopped_object_velocity;
  const double a_r79 = r79[0] > 0.0 ? r79[0] : 2.5;
  const double t_react = r79[0] > 0.0 ? r79[1] : 0.4;
  const double t_gap = r79[0] > 0.0 ? r79[2] : 1.0;
  const double now_s = nero_tail_now(clock_);
  // the robot's leave: the first pose of the candidate-form prediction whose footprint is not within the current lanes (R79's A test)
  bool lv_found = false;
  double lv_t = 0.0, lv_s = 0.0, lv_v = 0.0;
  {
    const auto pp = utils::lane_change::convert_to_predicted_paths(common_data_ptr_, path, 1);
    const auto & lane_poly = common_data_ptr_->lanes_polygon_ptr->current;
    const auto & ego_pose = getEgoPose();
    const double c = std::cos(tf2::getYaw(ego_pose.orientation)), sn = std::sin(tf2::getYaw(ego_pose.orientation));
    if (!pp.empty() && !lane_poly.empty()) {
      double s_e = 0.0, lon_max = -1e9;
      const geometry_msgs::msg::Pose * prev = nullptr;
      for (const auto & p : pp.front()) {
        const double lon = (p.pose.position.x - ego_pose.position.x) * c + (p.pose.position.y - ego_pose.position.y) * sn;
        if (lon < lon_max - 0.05) continue;
        lon_max = std::max(lon_max, lon);
        if (prev != nullptr) s_e += autoware_utils::calc_distance2d(*prev, p.pose);
        prev = &p.pose;
        if (!utils::isEgoWithinOriginalLane(lane_poly, p.pose, planner_data_->parameters, 0.0)) {
          lv_found = true;
          lv_t = std::max(0.0, static_cast<double>(p.time));
          lv_s = s_e;
          lv_v = std::max(0.0, static_cast<double>(p.velocity));
          break;
        }
      }
    }
  }
  const auto & rss = lane_change_parameters_->safety.rss_params_for_abort;
  const double t_tot = path.info.duration.prepare + path.info.duration.lane_changing;
  const double s_tot = path.info.length.prepare + path.info.length.lane_changing;
  const double ve_end = std::max(0.0, path.info.velocity.lane_changing);
  bool refuse = false;
  for (const auto & o : target_objects.trailing) {
    const double v_now = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    if (v_now <= stopped_th || !utils::path_safety_checker::filter::is_vehicle(o.classification)) continue;
    const double obj_front = o.dist_from_ego + 0.5 * o.shape.dimensions.x;
    if (obj_front > -vi.rear_overhang_m) continue;  // not fully behind the robot (R79 does not judge it either)
    const std::string uid = autoware_utils::to_hex_string(o.uuid);  // = nero_cf_hex (R79's history key)
    double v_pk = v_now, v_lo = v_now, age = 0.0, v_old1 = v_now, t_old1 = now_s, t_lo = now_s;
    bool held = false;
    const auto it = nero_r79_hist().find(uid);
    if (it != nero_r79_hist().end()) {
      held = it->second.held;  // a measured holder (NERO_LC_R79_YIELD's latch)
      if (held && cfg[3] < 1.0) continue;
      const auto & hh = it->second.h;
      if (!hh.empty()) age = now_s - hh.front()[0];
      for (const auto & e : hh) {
        const double dt = now_s - e[0];
        if (dt <= cfg[2] + 1e-3) v_pk = std::max(v_pk, e[1]);
        if (dt <= 1.0 + 1e-3 && e[1] < v_lo) {
          v_lo = e[1];
          t_lo = e[0];
        }
        if (dt <= 1.05 && e[0] < t_old1) {  // the oldest sample within the last ~1 s
          t_old1 = e[0];
          v_old1 = e[1];
        }
      }
    }
    // 4th field: speeding up again since its low of the last second (an indecisive driver who took his yield back)
    // its low from R79's history or from REAR_ACCEL's (every cycle), whichever shows the rise
    const auto & rac = nero_rear_accel_cfg();
    const auto rate = [](const double dv, const double dt) { return dv / std::max(0.2, dt); };
    const auto rising = [&](const double dv, const double dt) { return dt >= 0.2 && dv >= rac.dv_min && rate(dv, dt) >= rac.a_th; };
    double up_dv = v_now - v_lo, up_dt = now_s - t_lo;
    double ra_dv = 0.0, ra_dt = 0.0;
    if (
      cfg[3] >= 1.0 && nero_rear_accel_rise(uid, v_now, ra_dv, ra_dt) && rising(ra_dv, ra_dt) &&
      (!rising(up_dv, up_dt) || rate(ra_dv, ra_dt) > rate(up_dv, up_dt))) {
      up_dv = ra_dv;
      up_dt = ra_dt;
    }
    const bool turning_up = cfg[3] >= 1.0 && rac.on && rising(up_dv, up_dt);
    // 5th field: just turning up from a low after slowing -> wait and see (the held exemption does not apply: a holder that turns up)
    if (double u_dv = 0.0, u_age = 0.0, u_sl = 0.0;
        !turning_up && obj_front >= -40.0 && nero_uptick_of(uid, v_now, u_dv, u_age, u_sl)) {
      refuse = true;
      char bu[220];
      std::snprintf(
        bu, sizeof(bu), "%s %.1f m behind at %.2f: turning up %+.2f m/s from its low %.1f s ago after slowing %.1f m/s: waiting to see "
        "(uptick)%s", uid.substr(0, 6).c_str(), -obj_front - vi.rear_overhang_m, v_now, u_dv, u_age, u_sl, held ? " (was holding)" : "");
      why = bu;
      break;
    }
    // a measured holder is exempt, unless it is speeding up again: then it is no holder (NERO_LC_REAR_ACCEL's rule (3), which the
    // approved check applies a moment later; sim stress3 hover 1202-143723: latched 23.82 s, approved 24.52 s, "is no holder:
    // speeding up 1.01 m/s2" 24.82 s, abort from the 0.86 m lean out to 1.07 m)
    if (held && !turning_up) continue;
    const double span = std::min(1.0, std::max(0.2, age));
    const double rise = std::min((v_pk - v_lo) / span, 2.5);
    const double v_star = std::min(v_pk + (rise >= 0.5 ? rise * t_react : 0.0), std::max(13.9, v_pk));
    // (A) at the leave one 0.5 s step later
    double m_a = -1e9;
    if (lv_found) {
      const double t2 = lv_t + 0.5, s2 = lv_s + lv_v * 0.5;
      const double gap = (s2 - vi.rear_overhang_m) - (obj_front + v_star * t2);
      const double dv = std::max(v_star - lv_v, 0.0);
      m_a = gap - (dv * t_react + dv * dv / (2.0 * a_r79) + lv_v * t_gap);
    }
    // (B) the abort RSS at the end of the change
    const double rise_now = std::max(0.0, (v_now - v_old1) / std::max(0.2, std::min(1.0, now_s - t_old1)));
    const double v_b = std::min(std::max(v_pk, v_now + std::min(rise_now, 2.5) * 1.5), std::max(13.9, v_pk));
    const double gap0 = -obj_front - vi.rear_overhang_m;
    const double g_end = gap0 + s_tot - v_b * (t_tot + cfg[1]);
    const double rss_d = v_b * (rss.rear_vehicle_reaction_time + rss.rear_vehicle_safety_time_margin) +
                         v_b * v_b / (2.0 * std::abs(rss.rear_vehicle_deceleration)) -
                         ve_end * ve_end / (2.0 * std::abs(rss.front_vehicle_deceleration));
    const double need = std::max(rss_d, rss.longitudinal_distance_min_threshold + rss.longitudinal_velocity_delta_time * std::max(v_b, ve_end));
    double m_b = g_end - need;
    // 4th field: a car speeding up again since its low of the last second (an indecisive driver who took his yield back)
    double a_up = 0.0, v_bt = 0.0;
    if (turning_up) {
      const auto & rc = nero_rear_accel_cfg();
      const double a = up_dv / std::max(0.2, up_dt);
      {
        a_up = std::min(a, rc.a_max);
        const double v_cap = std::max(v_now, std::min(v_now + a_up * rc.t_acc, rc.v_max));
        const double t_cap = (v_cap - v_now) / a_up;
        const double tt = t_tot + cfg[1];
        const double ta = std::min(tt, t_cap);
        const double s_car = v_now * ta + 0.5 * a_up * ta * ta + v_cap * std::max(0.0, tt - t_cap);
        v_bt = std::min(v_cap, v_now + a_up * tt);
        const double rss_t = v_bt * (rss.rear_vehicle_reaction_time + rss.rear_vehicle_safety_time_margin) +
                             v_bt * v_bt / (2.0 * std::abs(rss.rear_vehicle_deceleration)) -
                             ve_end * ve_end / (2.0 * std::abs(rss.front_vehicle_deceleration));
        const double need_t =
          std::max(rss_t, rss.longitudinal_distance_min_threshold + rss.longitudinal_velocity_delta_time * std::max(v_bt, ve_end));
        m_a = -1e9;  // REAR_ACCEL will not let it out by R79
        m_b = std::min(m_b, gap0 + s_tot - s_car - need_t);
      }
    }
    if (std::max(m_a, m_b) < 0.0) {
      refuse = true;
      char b2[300];
      std::snprintf(
        b2, sizeof(b2), "%s %.1f m behind at %.2f (peak %.2f low %.2f age %.1f s -> v* %.2f, v_B %.2f): A %+.1f m%s, B %+.1f m",
        uid.substr(0, 6).c_str(), gap0, v_now, v_pk, v_lo, age, v_star, v_b, m_a, lv_found ? "" : " (no leave)", m_b);
      why = b2;
      if (a_up > 0.0) {
        char b3[120];
        std::snprintf(
          b3, sizeof(b3), " | speeding up again %.2f m/s2 since %.1f s ago -> %.1f m/s at the end%s", a_up, up_dt, v_bt,
          held ? " (was holding)" : "");
        why += b3;
      }
      break;
    }
  }
  return refuse;
}

PathSafetyStatus NormalLaneChange::evaluateApprovedPathWithUnsafeHysteresis(
  PathSafetyStatus approved_path_safety_status)
{
  // NERO_LC_QUEUE: the queue hold (in its lane and astride; no cancel / abort while latched, see check_transit_failure)
  if (nero_queue_on()) {
    if (const auto q = nero_queue_hysteresis(approved_path_safety_status)) {
      return *q;
    }
  }
  if (nero_hold().v > 0.0) {
    auto & st = nero_hold_states()[this];
    const auto now = std::chrono::steady_clock::now();
    if (now - st.last > std::chrono::milliseconds(500)) {
      st = NeroHoldState{};  // a new module instance / a pause
    }
    st.last = now;
    if (st.holding || nero_in_hold_mode()) {
      if (!approved_path_safety_status.is_safe) {
        st.safe_n = 0;
        if (++st.unsafe_n >= 2) {
          st.holding = true;
        }
      } else {
        st.unsafe_n = 0;
        if (st.holding && ++st.safe_n >= nero_hold().safe_cycles) {
          st.holding = false;
          st.reach = -1;  // NERO_LC_HOLD_REACH: judged again for the next hold
          st.safe_n = 0;
        }
      }
      if (st.holding) {
        if (nero_lc_debug_tick("hold")) {
          RCLCPP_INFO(logger_, "[NERO_LC] holding the approved lane change (strict check, safe %d/%d)",
            st.safe_n, nero_hold().safe_cycles);
        }
        PathSafetyStatus unsafe;
        unsafe.is_safe = false;
        unsafe.is_trailing_object = approved_path_safety_status.is_safe ? true
                                                                       : approved_path_safety_status.is_trailing_object;
        return unsafe;
      }
      if (!approved_path_safety_status.is_safe) {
        return {};  // first unsafe cycle: not yet
      }
      return approved_path_safety_status;
    }
  }
  if (!approved_path_safety_status.is_safe) {
    ++unsafe_hysteresis_count_;
    RCLCPP_DEBUG(
      logger_, "%s: Increasing hysteresis count to %d.", __func__, unsafe_hysteresis_count_);
    // NERO_LC_ABORT_SMOOTH 10th field = 1 (izlanechange-4, 2026-11-23; sim c13 stream6c s1 1123-204029): the unsafe hysteresis
    // (cancel.unsafe_hysteresis_threshold 5 = 0.6 s) keeps a flicker from cancelling a change, but it also carried the robot past
    // the point where a return still fits: a car at 13 m/s came into view (the ~50 m tracker range) at 27.6 s with the robot
    // 0.4 m out, the verdict passed the hysteresis at 28.15 s with it 0.72 m out, too late to return -> it crossed in front of
    // that car (it needed 1.9 m/s2). Now, if a return fits now but would not after the rest of the hysteresis, the unsafe
    // verdict is passed on at once (abort / cancel as the car decides it). Unset = the car.
    const int th = lane_change_parameters_->cancel.th_unsafe_hysteresis;
    // NERO_LC_ABORT_CLOSER: a closer's unsafe verdict is passed on at once when its firm return fits (the gate then allows the abort).
    // mainlc-10: also in the prepare phase once the body is out of the current lanes (the stock cancel needs it inside; sim y12_flow
    // 1208-181937: car_y2 closing at 8.8 m/s met the robot in prepare 0.2 m over: 6 hysteresis cycles, then "TooNearTerminal")
    if (nero_closer_update(true) && unsafe_hysteresis_count_ <= th && (!isEgoOnPreparePhase() || !isAbleToReturnCurrentLane()) &&
        nero_closer_return_possible(true)) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_CLOSER] unsafe %d/%d: acted on at once (no hysteresis)", unsafe_hysteresis_count_, th + 1);
      unsafe_hysteresis_count_ = th + 1;
      return approved_path_safety_status;
    }
    // NERO_LC_DEBUG (log only, LCABORT-1208): the cycles an unsafe verdict waits in the hysteresis, and where the body is meanwhile
    if (std::getenv("NERO_LC_DEBUG") != nullptr && unsafe_hysteresis_count_ <= th + 1) {
      const auto & nero_cur_poly = common_data_ptr_->lanes_polygon_ptr->current;
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_FAIL] unsafe cycle %d (acted on from %d): body inside the current lanes %d (tolerance %.2f m), prepare %d, "
        "stock return (1 s on) %d, v %.2f",
        unsafe_hysteresis_count_, th + 1,
        (!nero_cur_poly.empty() &&
         utils::isEgoWithinOriginalLane(
           nero_cur_poly, getEgoPose(), planner_data_->parameters, lane_change_parameters_->cancel.overhang_tolerance))
          ? 1
          : 0,
        lane_change_parameters_->cancel.overhang_tolerance, isEgoOnPreparePhase() ? 1 : 0, isAbleToReturnCurrentLane() ? 1 : 0,
        getEgoVelocity());
    }
    if (
      nero_abort_smooth().on && nero_abort_smooth().pnr_now == 1 && unsafe_hysteresis_count_ <= th &&
      !isEgoOnPreparePhase()) {
      const double rest_s = 0.1 * static_cast<double>(th + 1 - unsafe_hysteresis_count_);
      const bool fits_now = isAbleToReturnCurrentLane() || nero_return_fits(0.0, false);
      if (fits_now && !nero_return_fits(rest_s, false)) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_ABORT_SMOOTH] unsafe %d/%d: a return fits now but not in %.1f s: acted on at once",
          unsafe_hysteresis_count_, th + 1, rest_s);
        unsafe_hysteresis_count_ = th + 1;
        return approved_path_safety_status;
      }
    }
  } else {
    if (unsafe_hysteresis_count_ > 0) {
      RCLCPP_DEBUG(logger_, "%s: Lane change is now SAFE. Resetting hysteresis count.", __func__);
    }
    unsafe_hysteresis_count_ = 0;
    nero_closer_update(false);  // NERO_LC_ABORT_CLOSER: no closer on a safe cycle
  }
  if (unsafe_hysteresis_count_ > lane_change_parameters_->cancel.th_unsafe_hysteresis) {
    RCLCPP_DEBUG(
      logger_, "%s: hysteresis count exceed threshold. lane change is now %s", __func__,
      (approved_path_safety_status.is_safe ? "safe" : "UNSAFE"));
    return approved_path_safety_status;
  }
  return {};
}

bool NormalLaneChange::isValidPath(const PathWithLaneId & path) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & route_handler = planner_data_->route_handler;
  const auto & dp = planner_data_->drivable_area_expansion_parameters;

  // check lane departure
  const auto drivable_lanes = utils::lane_change::generateDrivableLanes(
    *route_handler, utils::extendLanes(route_handler, get_current_lanes()),
    utils::extendLanes(route_handler, get_target_lanes()));
  const auto expanded_lanes = utils::expandLanelets(
    drivable_lanes, dp.drivable_area_left_bound_offset, dp.drivable_area_right_bound_offset,
    dp.drivable_area_types_to_skip);

  const auto lanelets = utils::transformToLanelets(expanded_lanes);

  // check path points are in any lanelets
  for (const auto & point : path.points) {
    bool is_in_lanelet = false;
    for (const auto & lanelet : lanelets) {
      if (lanelet::utils::isInLanelet(point.point.pose, lanelet)) {
        is_in_lanelet = true;
        break;
      }
    }
    if (!is_in_lanelet) {
      return false;
    }
  }

  // check relative angle
  return utils::checkPathRelativeAngle(path, M_PI);
}

// NERO_LC_ABORT_ROOM=<margin m>,<stall s> (mainlane-6 2026-11-11, Fable design research/mutualwait/DESIGN.md): at 93795 the car's
// strict hold stopped an approved left change for a target-lane car coming up behind, check_transit_failure then found an abort
// path (ABORT), the abort returns to the current lane over max(v, min_lc_v) x (cancel.delta_time + cancel.duration) (= 12 m at a
// stand), a TRUCK stood 6.5 m ahead in that lane: the robot stopped for it and the abort could only end past its shift end
// (hasFinishedAbort) -> stuck in ABORT for good (sim 1111-183343 / 1111-190201: 30 s, the stuck end; even a safe candidate did not
// leave ABORT). A) no abort while the hold is latched, something stands within that return length + margin in the current lane and
// the hold can stop the robot on its approved path with the footprint still in the current lanes (isAbleToStopSafely): the hold
// then stops it there and resumes after its safe cycles (no exposure: it stays in its lane). B) an abort stalled >= stall s with the
// footprint inside the current lanes is cancelled (the same exit as "Aborted"): a fresh approval with the full strict check.
namespace
{
struct NeroAbortRoom
{
  bool on{false};
  double margin{4.0};
  double stall_s{2.0};
};
const NeroAbortRoom & nero_abort_room()
{
  static const NeroAbortRoom a = [] {
    NeroAbortRoom r;
    if (const char * v = std::getenv("NERO_LC_ABORT_ROOM"); v && *v && std::string(v) != "0") {
      r.on = true;
      double m = 4.0, st = 2.0;
      if (std::sscanf(v, "%lf,%lf", &m, &st) >= 1) {
        r.margin = std::max(0.0, m);
        r.stall_s = std::max(0.5, st);
      }
    }
    return r;
  }();
  return a;
}
struct NeroAbortRoomState
{
  std::unordered_map<std::string, std::deque<std::array<double, 3>>> hist;  // uuid -> (t, x, y), last ~1.5 s
  double stall_since{-1.0};
  double last_log{-1.0};
  double last_pass_log{-1.0};  // NERO_LC_ABORT_CLEAR v6
  double quick_at{-1.0};       // NERO_LC_ABORT_CLEAR v8: gate A allowed this cycle's abort on the firm return (calcAbortPath reads it)
  double quick_v{-1.0};        // v10: planned at this speed and capped at it over the return (< 0: the car's speed, no cap)
  double quick_xlag{0.0};      // v11: the extra lag that keeps the lag distance the robot's own at that planning speed
};
std::unordered_map<const void *, NeroAbortRoomState> & nero_abort_room_states()
{
  static std::unordered_map<const void *, NeroAbortRoomState> m;
  return m;
}
double nero_now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

// NERO_LC_ABORT_CLEAR v6: the least footprint-to-box distance of the path an abort returns to (the previous module's output as it
// gave it, walked every 0.5 m from the robot for len m, shifted by 0, 1/2 and all of the robot's lateral offset from it); < 0: no path.
double NormalLaneChange::nero_return_clearance(const ExtendedPredictedObject & o, const double len) const
{
  const auto & pts = prev_module_output_.path.points;
  if (pts.size() < 2) return -1.0;
  const std::vector<geometry_msgs::msg::Pose> * raw = nullptr;
  if (const auto rit = nero_raw_prev().find(this); rit != nero_raw_prev().end() && rit->second.poses.size() == pts.size()) {
    raw = &rit->second.poses;
  }
  const auto pose_at = [&](const size_t i) -> const geometry_msgs::msg::Pose & {
    return raw != nullptr ? (*raw)[i] : pts.at(i).point.pose;
  };
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const size_t i0 = autoware::motion_utils::findNearestIndex(pts, getEgoPosition());
  const double off = autoware::motion_utils::calcLateralOffset(pts, getEgoPosition());
  double d_min = std::numeric_limits<double>::max();
  const auto test = [&](const geometry_msgs::msg::Pose & pose) {
    for (const double k : {0.0, 0.5, 1.0}) {
      const auto q = autoware_utils::calc_offset_pose(pose, 0.0, k * off, 0.0);
      d_min = std::min(d_min, boost::geometry::distance(utils::lane_change::get_ego_footprint(q, vi), o.initial_polygon));
    }
  };
  test(pose_at(i0));
  double s = 0.0;
  for (size_t i = i0 + 1; i < pts.size() && s < len; ++i) {
    const auto & pa = pose_at(i - 1);
    const auto & pb = pose_at(i);
    const double seg = autoware_utils::calc_distance2d(pa, pb);
    if (seg < 1e-3) continue;
    const int n = std::max(1, static_cast<int>(std::ceil(seg / 0.5)));
    for (int k = 1; k <= n; ++k) test(autoware_utils::calc_interpolated_pose(pa, pb, static_cast<double>(k) / n, false));
    s += seg;
  }
  return d_min;
}

// NERO_LC_ABORT_CLEAR v7 (7th field = 1, abortsoa 2026-12-07): the least footprint-to-box distance along the path an abort decided
// now would drive, built as calcAbortPath builds it under NERO_LC_ABORT_SMOOTH: the previous output resampled every 0.5 m + one
// return from the robot's own offset and heading (nero_return_profile: the lag on the change path, then the quintic to 0), firm where
// the car's abort is too late or (10th field) the gentle return would leave the lane; walked from the robot for len m. v6's test
// shifted the whole previous output by all of the robot's offset (forced e51 1207-185553: refused for 30 s), but the return's offset
// decays to 0 over its length. < 0: no smooth return to measure (the stock abort would run: no exemption).
double NormalLaneChange::nero_abort_return_clearance(
  const ExtendedPredictedObject & o, const double len, double & d0, double & L, bool & firm, const bool force_firm,
  const double v_plan, const double extra_lag) const
{
  d0 = 0.0;
  L = 0.0;
  firm = false;
  const auto & sm = nero_abort_smooth();
  const auto & cur = status_.lane_change_path.path.points;
  if (!sm.on || prev_module_output_.path.points.size() < 2 || cur.size() < 2) return -1.0;
  const auto base = utils::resamplePathWithSpline(prev_module_output_.path, 0.5);
  const auto & pts = base.points;
  if (pts.size() < 3) return -1.0;
  const auto ego = getEgoPose();
  const double v =
    v_plan > 0.0 ? v_plan : std::max(lane_change_parameters_->trajectory.min_lane_changing_velocity, getEgoVelocity());
  const size_t seg = autoware::motion_utils::findNearestSegmentIndex(pts, ego.position);
  const size_t ya = seg + 1 < pts.size() ? seg : seg - 1;
  const double yaw_seg = std::atan2(
    pts.at(ya + 1).point.pose.position.y - pts.at(ya).point.pose.position.y,
    pts.at(ya + 1).point.pose.position.x - pts.at(ya).point.pose.position.x);
  firm = force_firm || !isAbleToReturnCurrentLane();
  if (!firm && sm.pnr_now == 1) {
    const auto gentle = nero_return_profile(pts, cur, ego, v, false);
    const double dg0 = autoware::motion_utils::calcLateralOffset(pts, ego.position, seg);
    auto moved = ego;
    moved.position.x -= std::sin(yaw_seg) * (gentle.peak - dg0);
    moved.position.y += std::cos(yaw_seg) * (gentle.peak - dg0);
    const auto & cpoly = common_data_ptr_->lanes_polygon_ptr->current;
    firm = !cpoly.empty() && !utils::isEgoWithinOriginalLane(
                               cpoly, moved, planner_data_->parameters,
                               lane_change_parameters_->cancel.overhang_tolerance + sm.ret_tol);
  }
  const auto prof = nero_return_profile(pts, cur, ego, v, firm, extra_lag);
  d0 = prof.d0;
  L = prof.total;
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const double s_ego = autoware::motion_utils::calcSignedArcLength(pts, size_t{0}, ego.position);
  double d_min = std::numeric_limits<double>::max();
  double s = 0.0;
  for (size_t i = 0; i < pts.size(); ++i) {
    if (i > 0) s += autoware_utils::calc_distance2d(pts.at(i - 1), pts.at(i));
    const double r = s - s_ego;
    if (r < -0.5) continue;
    if (r > len) break;
    double off = 0.0, slope = 0.0;
    prof.at(std::max(0.0, r), off, slope);
    const size_t k = i + 1 < pts.size() ? i : i - 1;
    const double yaw = std::atan2(
      pts.at(k + 1).point.pose.position.y - pts.at(k).point.pose.position.y,
      pts.at(k + 1).point.pose.position.x - pts.at(k).point.pose.position.x);
    auto q = pts.at(i).point.pose;
    q.position.x -= std::sin(yaw) * off;
    q.position.y += std::cos(yaw) * off;
    q.orientation = autoware_utils::create_quaternion_from_yaw(yaw + std::atan(slope));
    d_min = std::min(d_min, boost::geometry::distance(utils::lane_change::get_ego_footprint(q, vi), o.initial_polygon));
  }
  return d_min == std::numeric_limits<double>::max() ? -1.0 : d_min;
}

std::optional<std::string> NormalLaneChange::nero_abort_room_refuse(const bool decide)
{
  const auto & cfg = nero_abort_room();
  if (!cfg.on) return std::nullopt;
  auto & st = nero_abort_room_states()[this];
  const double now = nero_now_s();
  const auto & curr = get_current_lanes();
  if (curr.empty()) return std::nullopt;
  const double ego_s = lanelet::utils::getArcCoordinates(curr, getEgoPose()).length;
  const double v_ret = std::max(lane_change_parameters_->trajectory.min_lane_changing_velocity, getEgoVelocity());
  const double ret = v_ret * (lane_change_parameters_->cancel.delta_time + lane_change_parameters_->cancel.duration);
  std::optional<std::string> reason;
  std::unordered_set<std::string> alive;
  bool quick = false;  // NERO_LC_ABORT_CLEAR v8
  // v10 / v11: the firm return planned at the creep speed (the abort capped at it over the return) for a robot at <= creep + 2 m/s
  // whose gentle return would not be done 2 m (its front) before the standing car's rear; its lag stays the robot's own
  // (s_lag = v_ego x t_lag: extra lag t_lag x (v_ego / creep - 1) at the creep speed)
  const double v_ego_now = std::max(0.0, getEgoVelocity());
  const double creep_cfg = nero_abort_clear_cfg().creep;
  const bool slow = nero_abort_clear_cfg().real == 4 && v_ego_now <= creep_cfg + 2.0;
  const double creep_xlag = slow ? nero_abort_smooth().t_lag * std::max(0.0, v_ego_now / creep_cfg - 1.0) : 0.0;
  bool creep_used = false;
  for (const auto & o : filtered_objects_.current_lane) {
    const std::string uid = autoware_utils::to_hex_string(o.uuid);
    alive.insert(uid);
    auto & h = st.hist[uid];
    const auto & p = o.initial_pose.position;
    h.push_back({now, p.x, p.y});
    while (!h.empty() && now - h.front()[0] > 1.5) h.pop_front();
    if (reason) continue;
    const double v = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    if (v > 0.3 || h.size() < 2 || now - h.front()[0] < 1.0) continue;
    if (std::hypot(p.x - h.front()[1], p.y - h.front()[2]) >= 0.3) continue;  // standing by its positions, not only its speed
    const double rear = lanelet::utils::getArcCoordinates(curr, o.initial_pose).length - o.shape.dimensions.x / 2.0 - ego_s;
    if (rear < 0.0 || rear >= ret + cfg.margin) continue;
    // NERO_LC_ABORT_CLEAR v6 (6th field <pass>, abortsoa 2026-12-07): with NERO_BPP_ABORT_KEEP_SOA bit 4 the abort runs on the previous
    // module's output (+ a return offset from the robot's lean that decays to 0); where that output passes this standing car with >= pass
    // between the robot's footprint and its box (tested at 0, 1/2 and all of the robot's offset from it), the abort is an in-lane pass of
    // the car (static avoidance's registered pass, the field's), not a stop on it: no refusal. Forced e51 1207-171958: refused beside
    // 5823 on a 0.5 m pass -> held on the approved path 3.7 m behind it, 30 s.
    if (decide && nero_abort_clear_cfg().gap > 0.0 && nero_abort_clear_cfg().pass > 0.0 && nero_abort_rebase_cfg().on) {
      const double len = rear + o.shape.dimensions.x + 1.0;
      const double dk = nero_return_clearance(o, len);
      double d0 = 0.0, L = 0.0;
      bool firm = false;
      double dr = nero_abort_return_clearance(
        o, len, d0, L, firm, quick, creep_used ? creep_cfg : -1.0, creep_used ? creep_xlag : 0.0);  // v7; logged under v6 too
      double drf = -1.0;  // v8 / v9: the firm return's
      if (nero_abort_clear_cfg().real >= 2 && !firm) {
        // v8: the gentle return reaches the car still out on the robot's offset; the firm one (the car's safety-return limits) may
        // be back on the previous output before it. v9 (real = 3): beside a standing car the abort always takes the firm return
        // (forced e51 1207-201317: a return nearly done before the car is driven at the planned gap; one still under way loses
        // 0.17 m to the trajectory). v10 (real = 4): always only for a slow robot, at the creep speed; at speed as v8 (forced e53
        // 1207-202717 on v9: a firm return at 4.8 m/s where the gentle one cleared e77a by 0.77 m)
        const double pass_m = nero_abort_clear_cfg().pass;
        const bool late = slow && L > rear - 2.0;  // v11: the gentle return still under way when the robot's front reaches the car
        const bool always = nero_abort_clear_cfg().real == 3 || late;
        if (always || dr < pass_m) {
          double d0f = 0.0, Lf = 0.0;
          bool ff = false;
          drf = nero_abort_return_clearance(o, len, d0f, Lf, ff, true, late ? creep_cfg : -1.0, late ? creep_xlag : 0.0);
          if (always || drf >= pass_m) {
            quick = drf >= pass_m || quick;
            creep_used = creep_used || (late && drf >= pass_m);
            dr = drf, L = Lf, firm = true;
          }
        }
      }
      const double d = nero_abort_clear_cfg().real >= 1 ? dr : dk;
      const bool pass = d >= nero_abort_clear_cfg().pass;
      if (now - st.last_pass_log > 1.0) {
        st.last_pass_log = now;
        RCLCPP_INFO(
          logger_, "[NERO_LC_ABORT_CLEAR] %s abort %s: %s stands %.1f m ahead (< return %.1f + %.1f m); the path the abort returns to "
          "passes it at %.2f m (v6 shifted 0 / 1/2 / all: %.2f; the abort's own return: %.2f from offset %.2f over %.1f m%s, the firm "
          "one %.2f; need %.2f) (v %.2f)",
          nero_abort_clear_cfg().real == 4 ? (creep_used ? "v11 (creep)" : "v11") : nero_abort_clear_cfg().real == 3 ? "v9" :
          nero_abort_clear_cfg().real == 2 ? "v8" : nero_abort_clear_cfg().real == 1 ? "v7" : "v6",
          pass ? (quick ? "allowed on the firm return: an in-lane pass, not a stop" : "allowed: an in-lane pass, not a stop") :
                 "not exempt",
          uid.substr(0, 6).c_str(), rear, ret, cfg.margin, d, dk, dr, d0, L, firm ? ", firm" : "", drf, nero_abort_clear_cfg().pass,
          getEgoVelocity());
      }
      if (pass) continue;
    }
    if (decide && !isAbleToStopSafely()) return std::nullopt;  // the stop would end across the line: abort as the car does
    char buf[200];
    std::snprintf(
      buf, sizeof(buf), "%s stands %.1f m ahead in the current lane (< return %.1f + %.1f m): held on the approved path (v %.2f)",
      uid.substr(0, 6).c_str(), rear, ret, cfg.margin, getEgoVelocity());
    reason = std::string(buf);
  }
  for (auto it = st.hist.begin(); it != st.hist.end();) it = alive.count(it->first) ? std::next(it) : st.hist.erase(it);
  if (!decide) return std::nullopt;  // history only (called every cycle: the standing test needs >= 1 s of positions)
  st.quick_at = quick && !reason ? now : -1.0;  // v8: this cycle's abort (calcAbortPath next) takes the firm return
  st.quick_v = quick && !reason && creep_used ? creep_cfg : -1.0;  // v10: at the creep speed (< 0: the car's)
  st.quick_xlag = creep_xlag;                                       // v11: with the robot's own lag
  const auto hit = nero_hold_states().find(this);
  if (hit == nero_hold_states().end() || !hit->second.holding) return std::nullopt;
  if (reason && now - st.last_log > 1.0) {
    st.last_log = now;
    RCLCPP_INFO(logger_, "[NERO_LC_ABORT_ROOM] no abort: %s", reason->c_str());
  }
  return reason;
}

// NERO_LC_CANCEL_CLEAR=1 (abortsoa v12c, 2026-12-07; needs NERO_LC_ABORT_ROOM + NERO_LC_ABORT_CLEAR's <pass>): gate A refuses an ABORT
// whose return would pass a standing current-lane car closer than <pass>; a change still in its PREPARE phase is cancelled before gate A
// is asked ("SafeToCancel"), and the cancel hands the robot to the previous module's line, which may squeeze the same car (S5 1207-234414
// on v12p2: approved 29.7 s, a 15.7 m/s car closing in the target lane, cancel at 33.56 s 16 m behind 5823, then static avoidance's
// in-lane pass at body 0.27 m at 2.0-2.5 m/s = the walking-speed squeeze Ahmed called dangerous on 12-07). The same test for the cancel:
// a standing current-lane car (>= 1 s by its positions) whose rear lies within the abort's return + gate A's margin, passed by the
// previous module's path at < <pass>, refuses the cancel while the NERO hold holds the change and the robot can stop inside its lane
// (isAbleToStopSafely): the change stays approved, the hold stops the robot behind the car (isRequiredStop), and NERO_LC_STAND_OUT
// takes it out around the car once the target lane allows. Unset = the car.
bool NormalLaneChange::nero_cancel_squeeze_refuse()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_LC_CANCEL_CLEAR");
    const bool b = e != nullptr && *e != '\0' && std::string(e) != "0";
    if (b) std::fprintf(stderr, "[NERO_LC_CANCEL_CLEAR] on: no prepare-phase cancel onto a squeeze of a standing car\n");
    return b;
  }();
  if (!on) return false;
  const auto & cfg = nero_abort_room();
  const double pass = nero_abort_clear_cfg().pass;
  if (!cfg.on || pass <= 0.0 || nero_abort_clear_cfg().gap <= 0.0) return false;
  const auto hit = nero_hold_states().find(this);
  if (hit == nero_hold_states().end() || !hit->second.holding) return false;
  auto & st = nero_abort_room_states()[this];
  const double now = nero_now_s();
  const auto & curr = get_current_lanes();
  if (curr.empty()) return false;
  const double ego_s = lanelet::utils::getArcCoordinates(curr, getEgoPose()).length;
  const double v_ret = std::max(lane_change_parameters_->trajectory.min_lane_changing_velocity, getEgoVelocity());
  const double ret = v_ret * (lane_change_parameters_->cancel.delta_time + lane_change_parameters_->cancel.duration);
  for (const auto & o : filtered_objects_.current_lane) {
    const std::string uid = autoware_utils::to_hex_string(o.uuid);
    const auto it = st.hist.find(uid);
    if (it == st.hist.end()) continue;
    const auto & h = it->second;
    const auto & p = o.initial_pose.position;
    const double v = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
    if (v > 0.3 || h.size() < 2 || now - h.front()[0] < 1.0) continue;
    if (std::hypot(p.x - h.front()[1], p.y - h.front()[2]) >= 0.3) continue;
    const double rear = lanelet::utils::getArcCoordinates(curr, o.initial_pose).length - o.shape.dimensions.x / 2.0 - ego_s;
    if (rear < 0.0 || rear >= ret + cfg.margin) continue;
    const double dk = nero_return_clearance(o, rear + o.shape.dimensions.x + 1.0);
    if (dk < 0.0 || dk >= pass) continue;
    const bool stop_ok = isAbleToStopSafely();
    if (now - st.last_log > 1.0) {
      st.last_log = now;
      RCLCPP_INFO(
        logger_, "[NERO_LC_CANCEL_CLEAR] %s: the previous module's path passes standing %s (rear %.1f m ahead, < return %.1f + %.1f m) "
        "at %.2f m (< %.2f) (v %.2f)", stop_ok ? "no cancel, held on the approved change behind it" :
        "cancel allowed: the stop would end across the line", uid.substr(0, 6).c_str(), rear, ret, cfg.margin, dk, pass,
        getEgoVelocity());
    }
    return stop_ok;
  }
  return false;
}

bool NormalLaneChange::nero_abort_stalled()
{
  const auto & cfg = nero_abort_room();
  if (!cfg.on || !isAbortState() || hasFinishedAbort()) {
    if (cfg.on) nero_abort_room_states()[this].stall_since = -1.0;
    return false;
  }
  auto & st = nero_abort_room_states()[this];
  const double now = nero_now_s();
  if (std::abs(getEgoVelocity()) >= 0.1) {
    st.stall_since = -1.0;
    return false;
  }
  if (st.stall_since < 0.0) st.stall_since = now;
  if (now - st.stall_since < cfg.stall_s) return false;
  const auto & curr_lanes_poly = common_data_ptr_->lanes_polygon_ptr->current;
  if (curr_lanes_poly.empty() || !utils::isEgoWithinOriginalLane(curr_lanes_poly, getEgoPose(), planner_data_->parameters, 0.0)) {
    if (now - st.last_log > 1.0) {
      st.last_log = now;
      RCLCPP_INFO(logger_, "[NERO_LC_ABORT_ROOM] abort stalled %.1f s but the footprint is not inside the current lanes: no action",
                  now - st.stall_since);
    }
    return false;
  }
  RCLCPP_INFO(logger_, "[NERO_LC_ABORT_ROOM] abort stalled %.1f s before its end: cancelled (footprint inside the current lanes)",
              now - st.stall_since);
  st.stall_since = -1.0;
  return true;
}

bool NormalLaneChange::isRequiredStop(const bool is_trailing_object)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (nero_hold().v > 0.0) {
    const auto it = nero_hold_states().find(this);
    if (it != nero_hold_states().end() && it->second.holding) {
      const auto reach = nero_hold_reach_param();
      if (reach.first > 0.0 && it->second.reach < 0 && status_.lane_change_path.path.points.size() >= 2) {
        // NERO_LC_HOLD_REACH (see nero_hold_reach_param): judged once, when the hold's stop would start
        const auto & pts = status_.lane_change_path.path.points;
        const auto ego = getEgoPose();
        const double v = std::max(0.0, getEgoVelocity());
        const double need = v * v / (2.0 * reach.first) + reach.second;
        size_t i = autoware::motion_utils::findNearestIndex(pts, ego.position);
        double s = 0.0;
        it->second.reach = 1;
        for (; i + 1 < pts.size() && s <= need; ++i) {
          s += autoware_utils::calc_distance2d(pts.at(i), pts.at(i + 1));
          if (!utils::isEgoWithinOriginalLane(
                common_data_ptr_->lanes_polygon_ptr->current, pts.at(i + 1).point.pose, planner_data_->parameters,
                nero_hold().overhang)) {
            it->second.reach = 0;
            RCLCPP_INFO(
              logger_, "[NERO_LC_HOLD_REACH] no hold stop: the approved path takes the body out of its lane in %.1f m, a stop at "
              "%.1f m/s needs %.1f m", s, v, need);
            break;
          }
        }
      }
      if (it->second.reach != 0) {
        return true;  // NERO hold: stop on the merge path, whatever the zero-tolerance in-lane test says
      }
    }
  }
  if (nero_queue_on() && nero_queue_hold_latched()) {
    return true;  // NERO_LC_QUEUE: the queue hold stops the robot on its path (in its lane or astride)
  }
  return common_data_ptr_->transient_data.is_ego_near_current_terminal_start &&
         isAbleToStopSafely() && is_trailing_object;
}

// NERO_LC_ABORT_SMOOTH: the stock abort needs the robot's footprint still inside the current lanes 1 s (cancel.delta_time) along
// the change path (isAbleToReturnCurrentLane), because it rides the change path that long before turning back. The smooth return
// turns back at once: it is possible while the footprint, moved sideways by the return's overshoot beyond the robot's offset now,
// stays inside the current lanes (cancel.overhang_tolerance). Sim c13 abort2 (1123-191046 car / 1123-191434): unsafe 2 s after
// approval, "too late" for the stock abort -> the hold slowed the robot by 3 m/s in the middle of the move and it crossed in front of
// the closing car (TTC 1.5 s).
bool NormalLaneChange::nero_smooth_return_possible() const
{
  return nero_return_fits(0.0, true);
}

// the firm return from where the robot will be after the lag (+ extra_lag s more along its current path) keeps the body within
// ret_tol of the current lanes (NERO_LC_ABORT_SMOOTH)
bool NormalLaneChange::nero_return_fits(const double extra_lag, const bool log) const
{
  if (!nero_abort_smooth().on || prev_module_output_.path.points.size() < 2) return false;
  const auto & curr_lanes_poly = common_data_ptr_->lanes_polygon_ptr->current;
  const auto ego = getEgoPose();
  const double tol = lane_change_parameters_->cancel.overhang_tolerance;
  if (curr_lanes_poly.empty() || !utils::isEgoWithinOriginalLane(curr_lanes_poly, ego, planner_data_->parameters, tol)) {
    // NERO_LC_DEBUG (log only, LCABORT-1208): this refusal was silent
    if (log && std::getenv("NERO_LC_DEBUG") != nullptr && nero_lc_debug_every("smooth_return_over", 300)) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_SMOOTH] stock abort too late and the body is already over the current lanes' line "
        "(tolerance %.2f m): no return is tried, the change goes on", tol);
    }
    return false;
  }
  const auto & pts = prev_module_output_.path.points;
  const size_t seg = autoware::motion_utils::findNearestSegmentIndex(pts, ego.position);
  const auto & p = pts.at(seg).point.pose.position;
  const auto & q = pts.at(seg + 1).point.pose.position;
  const double byaw = std::atan2(q.y - p.y, q.x - p.x);
  const double d0 = autoware::motion_utils::calcLateralOffset(pts, ego.position, seg);
  const double v = std::max(lane_change_parameters_->trajectory.min_lane_changing_velocity, getEgoVelocity());
  // a safety return: firm limits, from where the robot will be after the lag along its current path
  const auto prof = nero_return_profile(pts, status_.lane_change_path.path.points, ego, v, true, extra_lag);
  const double extra = prof.peak - d0;  // further sideways than now (signed, left +)
  auto moved = ego;
  moved.position.x -= std::sin(byaw) * extra;
  moved.position.y += std::cos(byaw) * extra;
  const bool ok =
    utils::isEgoWithinOriginalLane(curr_lanes_poly, moved, planner_data_->parameters, tol + nero_abort_smooth().ret_tol);
  if (log && nero_lc_debug_every("smooth_return", 500)) {
    RCLCPP_INFO(
      logger_,
      "[NERO_LC_ABORT_SMOOTH] stock abort too late; the return from %.2f m (%.2f m after the %.1f m lag) peaks %.2f m (%.2f s): %s",
      d0, prof.d1, prof.s_lag, prof.peak, prof.q.T, ok ? "inside the lane, abort" : "outside the lane, no abort");
  }
  return ok;
}

// NERO_LC_ABORT_CLOSER (see nero_abort_closer): this cycle's closer among the target-lane trailing objects the approved-path check
// called unsafe (the debug map of this cycle's verdict); the one arriving first. False (state cleared) when none.
bool NormalLaneChange::nero_closer_update(const bool unsafe)
{
  auto & st = nero_closer_states()[this];
  const auto & cfg = nero_abort_closer();
  if (!cfg.on || !unsafe || !common_data_ptr_ || !common_data_ptr_->is_lanes_available()) {
    st.at = -1.0e9;
    return false;
  }
  const auto & dbg = lane_change_debug_.collision_check_objects_after_approval;
  const auto & tgt_lanes = common_data_ptr_->lanes_ptr->target;
  const auto & lp = *common_data_ptr_->lanes_polygon_ptr;
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const auto ego = getEgoPose();
  const double v_ego = getEgoVelocity();
  const double s_ego = lanelet::utils::getArcCoordinates(tgt_lanes, ego).length;
  bool found = false;
  NeroCloserState best;
  for (const auto & o : filtered_objects_.target_lane_trailing) {
    const auto it = dbg.find(autoware_utils::to_boost_uuid(o.uuid));
    if (it == dbg.end() || it->second.is_safe) continue;
    const double dv = std::max(0.0, o.initial_twist.linear.x) - v_ego;
    if (dv <= 0.0) continue;
    double s_obj = lanelet::utils::getArcCoordinates(tgt_lanes, o.initial_pose).length;
    // mainlc-9: a car behind the target lanes' first lanelet (a slow robot's lanes start a few metres behind it) is projected onto that
    // lanelet's start (length 0): y1_60 1208-175613 (Abbas left change, 2.7 m/s) read a car ~20 m back as 6.8 m, arriving in 0.5 s, and
    // refused every return. Such a car takes its (negative) arc length on the module's preceding target lanes; in none of them, the
    // unclamped projection on the first centreline segment. A car on the target lanes is measured as before.
    const bool in_tgt = std::any_of(tgt_lanes.begin(), tgt_lanes.end(), [&](const auto & ll) {
      return lanelet::utils::isInLanelet(o.initial_pose, ll);
    });
    if (!in_tgt && !tgt_lanes.empty()) {
      bool in_prec = false;
      for (const auto & seq : common_data_ptr_->lanes_ptr->preceding_target) {
        if (seq.empty() || !std::any_of(seq.begin(), seq.end(), [&](const auto & ll) {
              return lanelet::utils::isInLanelet(o.initial_pose, ll);
            })) {
          continue;
        }
        s_obj = lanelet::utils::getArcCoordinates(seq, o.initial_pose).length - lanelet::utils::getLaneletLength2d(seq);
        in_prec = true;
        break;
      }
      const auto & cl = tgt_lanes.front().centerline2d();
      if (!in_prec && cl.size() >= 2) {
        const double ux = cl[1].x() - cl[0].x(), uy = cl[1].y() - cl[0].y(), ul = std::hypot(ux, uy);
        if (ul > 1.0e-3) {
          const double along =
            ((o.initial_pose.position.x - cl[0].x()) * ux + (o.initial_pose.position.y - cl[0].y()) * uy) / ul;
          if (along < 0.0) s_obj = along;
        }
      }
    }
    const double gap = s_ego - vi.rear_overhang_m - (s_obj + 0.5 * o.shape.dimensions.x);
    const double a_need = dv * dv / (2.0 * std::max(gap - dv * cfg.react, 0.5));
    if (a_need < cfg.a_need) continue;
    const double t_arr = std::max(gap, 0.0) / dv;
    if (found && t_arr >= best.t_arr) continue;
    found = true;
    best.id = boost::uuids::to_string(autoware_utils::to_boost_uuid(o.uuid)).substr(0, 6);
    best.gap = gap, best.dv = dv, best.a_need = a_need, best.t_arr = t_arr, best.v_ego = v_ego;
    best.strip = lp.current.empty() ? -1.0 : boost::geometry::distance(o.initial_polygon, lp.current);
    best.poly = o.initial_polygon;
  }
  if (!found) {
    st.at = -1.0e9;
    return false;
  }
  best.at = nero_steady_s();
  best.bypass_path = st.bypass_path;  // mainlc-10: the abort path's marker outlives the closer's updates (la8 1208-182450: wiped)
  // mainlc-10: the near-terminal test (a_end) is made on the closer's a_need at its FIRST verdict: a car that does not brake needs more
  // every cycle, and a late abort is the worst of both (la11 y2_40nb 1208-184104: 3.0 at first, >= 4 by 42.0 s -> aborted, still
  // grazed, then stranded at the lane end)
  if (!st.id0.empty() && st.id0 == best.id) {
    best.id0 = st.id0, best.a_need0 = st.a_need0;
  } else {
    best.id0 = best.id, best.a_need0 = best.a_need;
  }
  st = best;
  return true;
}

// a closer found within the last 0.35 s (the verdict is made in postProcess, the gate and the abort path in the next cycle)
bool NormalLaneChange::nero_closer_active() const
{
  const auto it = nero_closer_states().find(this);
  return nero_abort_closer().on && it != nero_closer_states().end() && nero_steady_s() - it->second.at < 0.35;
}

// mainlc-10 (9th field): a closer near the change's terminal is aborted for only when it needs >= a_end (see NeroAbortCloser)
bool NormalLaneChange::nero_closer_past_terminal() const
{
  if (!nero_closer_active() || nero_abort_closer().a_end <= 0.0) return false;
  const auto & st = nero_closer_states()[this];
  return st.id0 == st.id && st.a_need0 >= nero_abort_closer().a_end;
}

// the firm return (closer limits) from where the robot will be after the lag keeps the body's edge >= clear from the closer's inner
// side from its constant-speed arrival on, and no car of the current lanes is close behind the robot
bool NormalLaneChange::nero_closer_return_possible(const bool log) const
{
  if (!nero_closer_active() || !nero_abort_smooth().on || prev_module_output_.path.points.size() < 2) return false;
  auto & st = nero_closer_states()[this];
  const auto & cfg = nero_abort_closer();
  const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
  const double v_ego = getEgoVelocity();
  std::string why;
  double min_clr = 1.0e9;
  // (1) a car of the current lanes behind the robot (upstream's reason to abort only from inside the lane). mainlc-8: taken from every
  // object (x_fol4 1208-171800: a follower 4.0 m behind in the robot's lane was in no list this checked - filtered_objects_.others
  // only where it touched lanes_polygon.current - and the guard never saw it): centre behind base_link, within 1.6 m of the path the
  // robot returns to; gap = the robot's rear bumper to its front (negative = alongside). With field 8 (a_ret_max > 0) it is judged by
  // the brake the return asks of it (a_f, below); without, by <rear gap> + <rear react> x its closing speed (as before).
  const auto & bpts = prev_module_output_.path.points;
  double f_gap = 1.0e9, f_close = 0.0, f_a = 0.0, f_score = -1.0e9;
  std::string f_id;
  if (planner_data_ && planner_data_->dynamic_object) {
    const auto eg = getEgoPose();
    const double yaw = tf2::getYaw(eg.orientation), cy = std::cos(yaw), sy = std::sin(yaw);
    const double tail = std::max(0.0, -vi.min_longitudinal_offset_m);
    for (const auto & o : planner_data_->dynamic_object->objects) {
      const auto & p = o.kinematics.initial_pose_with_covariance.pose.position;
      const double dx = (p.x - eg.position.x) * cy + (p.y - eg.position.y) * sy;
      if (dx > 0.0 || dx < -60.0) continue;  // ahead: the abort returns behind it (obstacle_stop / the abort room gate)
      if (std::abs(nero_mu::calcLateralOffset(bpts, p, nero_mu::findNearestSegmentIndex(bpts, p))) > 1.6) continue;
      const double gap = -dx - tail - 0.5 * o.shape.dimensions.x;
      const double close = std::max(0.0, o.kinematics.initial_twist_with_covariance.twist.linear.x) - v_ego;
      const double a_f = close > 0.0 ? close * close / (2.0 * std::max(gap - close * cfg.rear_react, 0.5)) : 0.0;
      // the worst one: inside the hard floor first, then the largest brake asked (legacy: the least margin)
      const double score = cfg.a_ret_max > 0.0 ? (gap < cfg.rear_gap ? 1.0e6 - gap : a_f)
                                               : cfg.rear_gap + cfg.rear_react * std::max(0.0, close) - gap;
      if (!f_id.empty() && score <= f_score) continue;
      f_score = score, f_gap = gap, f_close = close, f_a = a_f;
      f_id = boost::uuids::to_string(autoware_utils::to_boost_uuid(o.object_id)).substr(0, 6);
    }
  }
  if (!f_id.empty()) {
    const bool refuse = cfg.a_ret_max > 0.0 ? (f_gap < cfg.rear_gap || f_a > cfg.a_ret_max || f_a >= st.a_need)
                                            : (f_gap < cfg.rear_gap + cfg.rear_react * std::max(0.0, f_close));
    if (refuse) {
      char b[200];
      std::snprintf(
        b, sizeof(b), "a current-lane car behind (%s) %.1f m back closing at %.1f m/s (a return asks it for %.2f m/s2)", f_id.c_str(),
        f_gap, f_close, f_a);
      why = b;
    } else if (log) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_CLOSER] current-lane car behind %s: %.1f m back closing at %.1f m/s, a return asks it for %.2f m/s2: "
        "no reason to stay out", f_id.c_str(), f_gap, f_close, f_a);
    }
  }
  // (2) the return's clearance from the closer's arrival on
  if (why.empty()) {
    const auto & pts = prev_module_output_.path.points;
    const auto ego = getEgoPose();
    const double v = std::max(lane_change_parameters_->trajectory.min_lane_changing_velocity, v_ego);
    const auto prof =
      nero_return_profile(pts, status_.lane_change_path.path.points, ego, v, true, 0.0, cfg.a_lat, cfg.j_lat);
    const double side = (direction_ == Direction::LEFT) ? 1.0 : -1.0;  // the target side's sign of a lateral offset (left +)
    double d_obj = side * 1.0e9;  // the closer's inner side: its corner nearest to the base path
    for (const auto & q : st.poly.outer()) {
      geometry_msgs::msg::Point pt;
      pt.x = q.x(), pt.y = q.y(), pt.z = ego.position.z;
      const double d = nero_mu::calcLateralOffset(pts, pt, nero_mu::findNearestSegmentIndex(pts, pt));  // nero_lint: no path copy
      d_obj = side > 0.0 ? std::min(d_obj, d) : std::max(d_obj, d);
    }
    const double w2 = 0.5 * vi.vehicle_width_m;
    // the corner reach of a body turned by the slope toward the closer's side: heading out (side x slope > 0, the lag) the nose's
    // outer corner (front of base_link: max_longitudinal_offset), heading back the tail's (rear overhang: -min_longitudinal_offset)
    // (mainlc-7: a8e6d1758f took the nose over the whole return; on this robot 1.25 m vs 0.35 m, ~0.2 m too much at 10-15 deg)
    const double nose = vi.max_longitudinal_offset_m, tail = std::max(0.0, -vi.min_longitudinal_offset_m);
    const double r_arr = std::max(0.0, v_ego * st.t_arr);
    const double r_end = std::max(r_arr, prof.total);
    double m_r = r_arr, m_off = 0.0, m_slope = 0.0, m_corner = 0.0;
    for (int k = 0; k <= 60; ++k) {
      const double r = r_arr + (r_end - r_arr) * k / 60.0;
      double off = 0.0, slope = 0.0;
      prof.at(r, off, slope);
      const double reach = (side * slope > 0.0) ? nose : tail;
      const double corner = reach * std::abs(slope) / std::sqrt(1.0 + slope * slope);
      const double edge = off + side * (w2 + corner);
      const double clr = side * (d_obj - edge);
      if (clr < min_clr) min_clr = clr, m_r = r, m_off = off, m_slope = slope, m_corner = corner;
    }
    // mainlc-8 (8th field): the brake the short return asks of the closer = it reaches the robot's rear only once the body is back
    // >= clear from its inner side for good (the last sample of the whole return still short of it, then the next)
    double a_ret = -1.0, t_clr = 0.0;
    if (min_clr < cfg.clear && cfg.a_ret_max > 0.0) {
      double r_clr = 0.0;
      for (int k = 0; k <= 120; ++k) {
        const double r = r_end * k / 120.0;
        double off = 0.0, slope = 0.0;
        prof.at(r, off, slope);
        const double reach = (side * slope > 0.0) ? nose : tail;
        const double corner = reach * std::abs(slope) / std::sqrt(1.0 + slope * slope);
        if (side * (d_obj - (off + side * (w2 + corner))) < cfg.clear) r_clr = r_end * std::min(k + 1, 120) / 120.0;
      }
      t_clr = r_clr / std::max(v_ego, 0.5);
      const double rem = st.gap - st.dv * cfg.react;  // the gap left when the closer starts braking
      const double t2 = t_clr - cfg.react;
      const double a_stay = st.dv * st.dv / (2.0 * std::max(rem, 0.5));
      if (rem <= 0.0) {
        a_ret = 1.0e9;
      } else if (t2 <= 0.0 || st.dv * t2 <= rem) {
        a_ret = 0.0;
      } else {
        const double a_c = 2.0 * (st.dv * t2 - rem) / (t2 * t2);
        a_ret = (a_c * t2 <= st.dv) ? a_c : a_stay;
      }
    }
    const bool short_ok = a_ret >= 0.0 && std::max(a_ret, f_a) <= cfg.a_ret_max && std::max(a_ret, f_a) < st.a_need;
    if (min_clr < cfg.clear && short_ok) {
      if (log || nero_lc_debug_every("abort_closer_short", 300)) RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_CLOSER] short return: clears it by only %.2f m from its arrival, back %.2f m clear of it for good "
        "%.1f s on: asks the closer for %.2f m/s2 (<= %.2f; the change asks %.2f): abort (start %.2f / %.3f, after the lag %.1f m: "
        "%.2f / %.3f, peak %.2f, closer's inner side %.2f)", min_clr, cfg.clear, t_clr, a_ret, cfg.a_ret_max, st.a_need, prof.d0,
        prof.s0, prof.s_lag, prof.d1, prof.s1, prof.peak, d_obj);
    } else if (min_clr < cfg.clear) {
      char b[480];
      std::snprintf(
        b, sizeof(b), "[a_ret %.2f m/s2 at %.1f s] the firm return clears it by only %.2f m from its arrival (%.1f s, %.1f m on) "
        "(peak offset %.2f m; least at "
        "%.1f m on: offset %.2f, slope %.3f, corner %.2f, closer's inner side %.2f; start %.2f / %.3f, after the lag %.1f m: "
        "%.2f / %.3f)", a_ret, t_clr, min_clr, st.t_arr, r_arr, prof.peak, m_r, m_off, m_slope, m_corner, d_obj, prof.d0, prof.s0,
        prof.s_lag, prof.d1, prof.s1);
      why = b;
    } else if (log) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_CLOSER] return test: least clearance %.2f m at %.1f m on (offset %.2f, slope %.3f, corner %.2f, "
        "closer's inner side %.2f; start offset %.2f slope %.3f, after the lag %.1f m: %.2f / %.3f, peak %.2f)", min_clr, m_r, m_off,
        m_slope, m_corner, d_obj, prof.d0, prof.s0, prof.s_lag, prof.d1, prof.s1, prof.peak);
    }
  }
  st.clr = min_clr;
  st.refused = why;
  if (log || nero_lc_debug_every("abort_closer", 300)) {
    RCLCPP_INFO(
      logger_, "[NERO_LC_ABORT_CLOSER] closer %s: gap %.1f m, closing %.1f m/s (needs %.1f m/s2 to stay behind), arrives in %.1f s, "
      "%.2f m beside the current lanes: %s%s",
      st.id.c_str(), st.gap, st.dv, st.a_need, st.t_arr, st.strip, why.empty() ? "the firm return clears it, abort" : "no abort: ",
      why.empty() ? "" : why.c_str());
  }
  return why.empty();
}

bool NormalLaneChange::calcAbortPath()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & route_handler = getRouteHandler();
  const auto & common_param = getCommonParam();
  const auto current_velocity =
    std::max(lane_change_parameters_->trajectory.min_lane_changing_velocity, getEgoVelocity());
  const auto current_pose = getEgoPose();
  const auto & selected_path = status_.lane_change_path;

  const auto ego_nearest_dist_threshold = common_param.ego_nearest_dist_threshold;
  const auto ego_nearest_yaw_threshold = common_param.ego_nearest_yaw_threshold;

  const auto current_min_dist_buffer = common_data_ptr_->transient_data.current_dist_buffer.min;

  const auto & lane_changing_path = selected_path.path;
  const auto & reference_lanelets = get_current_lanes();
  const auto lane_changing_end_pose_idx = std::invoke([&]() {
    constexpr double s_start = 0.0;
    const double s_end = std::max(
      lanelet::utils::getLaneletLength2d(reference_lanelets) - current_min_dist_buffer, 0.0);

    const auto ref = route_handler->getCenterLinePath(reference_lanelets, s_start, s_end);
    return autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
      lane_changing_path.points, ref.points.back().point.pose, ego_nearest_dist_threshold,
      ego_nearest_yaw_threshold);
  });

  const auto ego_pose_idx = autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
    lane_changing_path.points, current_pose, ego_nearest_dist_threshold, ego_nearest_yaw_threshold);

  const auto get_abort_idx_and_distance = [&](const double param_time) {
    if (ego_pose_idx > lane_changing_end_pose_idx) {
      return std::make_pair(ego_pose_idx, 0.0);
    }

    const auto desired_distance = current_velocity * param_time;
    const auto & points = lane_changing_path.points;

    for (size_t idx = ego_pose_idx; idx < lane_changing_end_pose_idx; ++idx) {
      const double distance =
        utils::getSignedDistance(current_pose, points.at(idx).point.pose, reference_lanelets);
      if (distance > desired_distance) {
        return std::make_pair(idx, distance);
      }
    }

    return std::make_pair(ego_pose_idx, 0.0);
  };

  const auto [abort_start_idx, abort_start_dist] =
    get_abort_idx_and_distance(lane_change_parameters_->cancel.delta_time);
  const auto [abort_return_idx, abort_return_dist] = get_abort_idx_and_distance(
    lane_change_parameters_->cancel.delta_time + lane_change_parameters_->cancel.duration);

  // NERO_LC_ABORT_CLOSER (mainlc-10): the stock tests below measure the room to finish the CHANGE (its return point on the change
  // path before the current lanes' end minus the change's buffer; dist_to_terminal_start). Near the route's lane end they refuse every
  // abort (sim y2_40nb 1208-180959, the change into the left lane ~25 m before the U-turn: the closer said "abort" for 7 cycles, each
  // ended "abort start idx and return idx is equal", the change went on into a 40 km/h car that never brakes). A closer's return needs
  // only the room to get back and stop inside the current lanes: its own return below, checked against the lanes' end itself.
  const bool closer_bypass = nero_closer_past_terminal() && nero_abort_smooth().on && prev_module_output_.path.points.size() >= 2;
  std::string stock_refusal;
  if (abort_start_idx >= abort_return_idx) {
    if (!closer_bypass) {
      RCLCPP_ERROR(logger_, "abort start idx and return idx is equal. can't compute abort path.");
      return false;
    }
    stock_refusal = "abort start idx and return idx is equal";
  } else {
    const auto enough_abort_dist =
      abort_start_dist + abort_return_dist +
        calculation::calc_stopping_distance(common_data_ptr_->lc_param_ptr) <=
      common_data_ptr_->transient_data.dist_to_terminal_start;

    if (!enough_abort_dist) {
      if (!closer_bypass) {
        RCLCPP_ERROR(logger_, "insufficient distance to abort.");
        return false;
      }
      stock_refusal = "insufficient distance to abort";
    }
  }

  // NERO_LC_ABORT_SMOOTH (see nero_abort_smooth): the return from the robot's own offset and heading on the previous
  // module's path; on any failure the stock abort below. Only here, after the stock checks passed: an abort is made exactly
  // when the car makes one (sim reg_1822 1123-181725: the short smooth return fitted before the dead-end U-turn lane where
  // the stock one did not ("insufficient distance to abort": the car carries on and changes), the robot aborted, then
  // stood 29 s behind the queue at the lane end); only its path is smoother
  if (const auto & sm = nero_abort_smooth(); sm.on && prev_module_output_.path.points.size() >= 2) {
    const auto base = utils::resamplePathWithSpline(prev_module_output_.path, 0.5);
    const auto & pts = base.points;
    const auto yaw_at = [&pts](const size_t i) {
      const size_t a = i + 1 < pts.size() ? i : i - 1;
      const auto & p = pts.at(a).point.pose.position;
      const auto & q = pts.at(a + 1).point.pose.position;
      return std::atan2(q.y - p.y, q.x - p.x);
    };
    std::string why;
    double nero_room_need = -1.0;  // la20 (log only): the room a refused near-terminal return needed
    if (pts.size() >= 3) {
      const size_t seg = autoware::motion_utils::findNearestSegmentIndex(pts, current_pose.position);
      const double d0 = autoware::motion_utils::calcLateralOffset(pts, current_pose.position, seg);
      const double he =
        autoware_utils::normalize_radian(tf2::getYaw(current_pose.orientation) - yaw_at(seg));
      const double slope0 = std::tan(std::clamp(he, -0.35, 0.35));
      const double v = current_velocity;
      const double s_ego = calcSignedArcLength(pts, size_t{0}, current_pose.position);
      (void)slope0;
      const bool stock_late = !isAbleToReturnCurrentLane();  // the car's abort would be 'too late': a safety return, firm limits
      // NERO_LC_ABORT_CLEAR v8: gate A allowed this abort beside a standing car only on the firm return (set this cycle)
      const bool quick = nero_abort_room().on && nero_abort_room_states()[this].quick_at > 0.0 &&
                         nero_now_s() - nero_abort_room_states()[this].quick_at < 0.5;
      const double v_cap = quick ? nero_abort_room_states()[this].quick_v : -1.0;  // NERO_LC_ABORT_CLEAR v10
      bool firm = stock_late || quick;
      // 10th field = 1 (izlanechange-4; sim c13 stream6i 1123-2233xx): the car's abort test (footprint 1 s along the change path)
      // can pass while the gentle return, planned after the lag from a robot moving out at 0.47 m/s, still carries the body over
      // the line (peak 1.81 m: the centre crossed, the closing car needed 4 m/s2): the firm limits then, when they keep it in
      if (!firm && sm.pnr_now == 1) {
        const auto gentle = nero_return_profile(pts, selected_path.path.points, current_pose, v, false);
        auto moved = current_pose;
        moved.position.x -= std::sin(yaw_at(seg)) * (gentle.peak - d0);
        moved.position.y += std::cos(yaw_at(seg)) * (gentle.peak - d0);
        const auto & cpoly = common_data_ptr_->lanes_polygon_ptr->current;
        firm = !cpoly.empty() && !utils::isEgoWithinOriginalLane(
                                   cpoly, moved, planner_data_->parameters,
                                   lane_change_parameters_->cancel.overhang_tolerance + sm.ret_tol);
      }
      // NERO_LC_ABORT_CLOSER: the return from a closer takes at least its limits (the ones its gate test assumed)
      const bool closer = nero_closer_active();
      if (closer) firm = true;
      const auto prof = nero_return_profile(
        pts, selected_path.path.points, current_pose, v_cap > 0.0 ? v_cap : v, firm,
        v_cap > 0.0 ? nero_abort_room_states()[this].quick_xlag : 0.0, closer ? nero_abort_closer().a_lat : -1.0,
        closer ? nero_abort_closer().j_lat : -1.0);
      const double T = prof.q.T + nero_abort_smooth().t_lag, a_pk = prof.q.a_pk, j_pk = prof.q.j_pk, L = prof.total;
      const double stock_stop_dist = calculation::calc_stopping_distance(common_data_ptr_->lc_param_ptr);
      // NERO_LC_ABORT_CLOSER 10th field a_stop (la20, see nero_abort_closer): past the stock tests the stop after the return is
      // the robot's own stop from its speed, front at the lanes' end (never more than the stock buffer)
      const double a_stop = stock_refusal.empty() ? 0.0 : nero_abort_closer().a_stop;
      const double stop_dist =
        a_stop > 0.0 ? std::min(stock_stop_dist, v * v / (2.0 * a_stop) + common_data_ptr_->bpp_param_ptr->base_link2front + 0.5)
                     : stock_stop_dist;
      // the closer's return past the stock tests: room to the current lanes' end (not the change's terminal start)
      const double room = stock_refusal.empty() ? common_data_ptr_->transient_data.dist_to_terminal_start
                                                : common_data_ptr_->transient_data.dist_to_terminal_end;
      if (L + stop_dist > room) {
        nero_room_need = L + stop_dist;
        why = stock_refusal.empty() ? "no room before the terminal" : "no room before the current lanes' end";
      } else {
        PathWithLaneId out;
        out.header = base.header;
        out.left_bound = base.left_bound;
        out.right_bound = base.right_bound;
        std::vector<double> shifts;
        double s = 0.0, peak = d0;
        std::optional<size_t> start_idx, end_idx;
        for (size_t i = 0; i < pts.size(); ++i) {
          if (i > 0) s += autoware_utils::calc_distance2d(pts.at(i - 1), pts.at(i));
          const double r = s - s_ego;
          if (r < -6.0) continue;
          double off = 0.0, slope = 0.0;
          prof.at(r, off, slope);
          if (r >= 0.0 && r <= L && std::abs(off) > std::abs(peak)) peak = off;
          auto p = pts.at(i);
          const double yaw = yaw_at(i);
          p.point.pose.position.x -= std::sin(yaw) * off;
          p.point.pose.position.y += std::cos(yaw) * off;
          p.point.pose.orientation = autoware_utils::create_quaternion_from_yaw(yaw + std::atan(slope));
          if (!start_idx && r >= 0.0) start_idx = out.points.size();
          if (!end_idx && r >= L) end_idx = out.points.size();
          if (v_cap > 0.0 && r <= L) {  // NERO_LC_ABORT_CLEAR v10: no faster than the return was planned for
            p.point.longitudinal_velocity_mps = std::min(p.point.longitudinal_velocity_mps, static_cast<float>(v_cap));
          }
          out.points.push_back(p);
          shifts.push_back(off);
        }
        if (!start_idx || !end_idx || *end_idx <= *start_idx) {
          why = "the previous path ends before the return";
        } else {
          ShiftLine sl;
          sl.start = out.points.at(*start_idx).point.pose;
          sl.end = out.points.at(*end_idx).point.pose;
          sl.start_shift_length = d0;
          sl.end_shift_length = 0.0;
          sl.start_idx = *start_idx;
          sl.end_idx = *end_idx;
          auto abort_path = selected_path;
          abort_path.path = out;
          abort_path.shifted_path.path = out;
          abort_path.shifted_path.shift_length = shifts;
          abort_path.info.shift_line = sl;
          abort_path_ = std::make_shared<LaneChangePath>(abort_path);
          if (nero_abort_rebase_cfg().on) {  // NERO_BPP_ABORT_KEEP_SOA bit 4: the return's profile, to lay it on later outputs
            auto & rb = nero_abort_rebase_states()[this];
            NeroAbortRebase fresh;
            rb = fresh;
            rb.valid = true;
            rb.prof = prof;
            rb.ref = current_pose.position;
            rb.r_ref = 0.0;
            rb.v_cap = v_cap;
          }
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_ABORT_SMOOTH] abort from offset %.2f m, heading %.1f deg (v_lat %.2f m/s) at %.2f m/s: back to the "
            "lane in %.2f s / %.1f m, peak offset %.2f m, a_lat %.2f m/s2, jerk %.2f m/s3 (stock: delta %.1f s + %.1f s)%s",
            d0, he * 180.0 / M_PI, getEgoVelocity() * std::sin(he), getEgoVelocity(), T, L, peak, a_pk, j_pk,
            lane_change_parameters_->cancel.delta_time, lane_change_parameters_->cancel.duration,
            closer ? " [firm, closer limits: NERO_LC_ABORT_CLOSER]" :
            firm ? (stock_late ? " [firm: the car's abort was too late]" :
                    quick ? (v_cap > 0.0 ? " [firm at the creep speed, capped over the return: gate A's pass of a standing car (NERO_LC_ABORT_CLEAR v10)]" :
                                           " [firm: gate A's pass of a standing car (NERO_LC_ABORT_CLEAR v8)]") :
                            " [firm: the gentle return would leave the lane]") : "");
          nero_closer_states()[this].bypass_path = stock_refusal.empty() ? nullptr : abort_path_.get();
          if (!stock_refusal.empty()) {
            RCLCPP_INFO(
              logger_, "[NERO_LC_ABORT_CLOSER] the stock abort refused (%s, %.1f m to the change's terminal start): the closer's own "
              "return, %.1f m + stop %.1f m within the %.1f m to the current lanes' end", stock_refusal.c_str(),
              common_data_ptr_->transient_data.dist_to_terminal_start, L, stop_dist,
              common_data_ptr_->transient_data.dist_to_terminal_end);
            if (a_stop > 0.0 && stop_dist < stock_stop_dist) {
              RCLCPP_INFO(
                logger_, "[NERO_LC_ABORT_CLOSER] a_stop: the stop after the return is %.1f m (from %.2f m/s at %.2f m/s2 + the front "
                "overhang + 0.5 m; the stock end-of-lane buffer %.1f m %s)", stop_dist, v, a_stop, stock_stop_dist,
                L + stock_stop_dist > room ? "would have refused this return" : "fits too");
            }
          }
          return true;
        }
      }
    } else {
      why = "previous path too short";
    }
    if (!stock_refusal.empty()) {  // no stock path to fall back on (its indices failed)
      RCLCPP_INFO(
        logger_, "[NERO_LC_ABORT_CLOSER] the stock abort refused (%s) and the closer's own return failed (%s, %.1f m to the "
        "current lanes' end): no abort", stock_refusal.c_str(), why.c_str(), common_data_ptr_->transient_data.dist_to_terminal_end);
      if (nero_abort_closer().a_stop > 0.0 && nero_room_need > 0.0) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_ABORT_CLOSER] a_stop: that return needs %.1f m (its length + the robot's stop at %.2f m/s2 + the front "
          "overhang + 0.5 m, at most the stock end-of-lane buffer)", nero_room_need, nero_abort_closer().a_stop);
      }
      return false;
    }
    RCLCPP_INFO(logger_, "[NERO_LC_ABORT_SMOOTH] %s: the stock abort path", why.c_str());
  }
  if (!stock_refusal.empty()) return false;  // smooth return off (closer_bypass needs it): unreachable


  const auto abort_start_pose = lane_changing_path.points.at(abort_start_idx).point.pose;
  const auto abort_return_pose = lane_changing_path.points.at(abort_return_idx).point.pose;
  const auto shift_length =
    lanelet::utils::getArcCoordinates(reference_lanelets, abort_return_pose).distance;

  ShiftLine shift_line;
  shift_line.start = abort_start_pose;
  shift_line.end = abort_return_pose;
  shift_line.end_shift_length = -shift_length;
  shift_line.start_idx = abort_start_idx;
  shift_line.end_idx = abort_return_idx;

  PathShifter path_shifter;
  path_shifter.setPath(lane_changing_path);
  path_shifter.addShiftLine(shift_line);
  const auto lateral_jerk = autoware::motion_utils::calc_jerk_from_lat_lon_distance(
    shift_line.end_shift_length, abort_start_dist, current_velocity);
  path_shifter.setVelocity(current_velocity);
  const auto lateral_acc_range =
    lane_change_parameters_->trajectory.lat_acc_map.find(current_velocity);
  const double & max_lateral_acc = lateral_acc_range.second;
  path_shifter.setLateralAccelerationLimit(max_lateral_acc);

  if (lateral_jerk > lane_change_parameters_->cancel.max_lateral_jerk) {
    RCLCPP_ERROR(logger_, "Aborting jerk is too strong. lateral_jerk = %f", lateral_jerk);
    return false;
  }

  ShiftedPath shifted_path;
  // offset front side
  if (!path_shifter.generate(&shifted_path)) {
    RCLCPP_ERROR(logger_, "failed to generate abort shifted path.");
  }

  auto reference_lane_segment = prev_module_output_.path;
  {
    // const auto terminal_path =
    //   calcTerminalLaneChangePath(reference_lanelets, get_target_lanes());
    // if (terminal_path) {
    //   reference_lane_segment = terminal_path->path;
    // }
    const auto return_pose = shifted_path.path.points.at(abort_return_idx).point.pose;
    const auto seg_idx = nero_mu::findFirstNearestSegmentIndexWithSoftConstraints(
      reference_lane_segment.points, return_pose, common_param.ego_nearest_dist_threshold,
      common_param.ego_nearest_yaw_threshold);
    reference_lane_segment.points = autoware::motion_utils::cropPoints(
      reference_lane_segment.points, return_pose.position, seg_idx,
      common_param.forward_path_length, 0.0);
  }

  auto abort_path = selected_path;
  abort_path.shifted_path = shifted_path;
  abort_path.info.shift_line = shift_line;

  {
    PathWithLaneId aborting_path;
    aborting_path.points.insert(
      aborting_path.points.begin(), shifted_path.path.points.begin(),
      shifted_path.path.points.begin() + static_cast<int>(abort_return_idx));

    if (!reference_lane_segment.points.empty()) {
      abort_path.path = utils::combinePath(aborting_path, reference_lane_segment);
    } else {
      abort_path.path = aborting_path;
    }
  }

  abort_path_ = std::make_shared<LaneChangePath>(abort_path);
  if (nero_abort_rebase_cfg().on) nero_abort_rebase_states().erase(this);  // NERO_BPP_ABORT_KEEP_SOA bit 4: stock path, speeds only
  if (const auto it = nero_closer_states().find(this); it != nero_closer_states().end()) it->second.bypass_path = nullptr;
  return true;
}

namespace
{
// NERO_LC_GAP_AHEAD: per module instance, the last time a candidate check dropped a passer coming from behind (a gap is being planned)
std::unordered_map<const void *, double> & nero_ga_pick_times()
{
  static std::unordered_map<const void *, double> m;
  return m;
}
}  // namespace

bool NormalLaneChange::nero_lean_first_out() const
{
  const auto & m = nero_lean_first_map();
  const auto it = m.find(this);
  return it != m.end() && it->second;
}

bool NormalLaneChange::nero_gap_picked() const
{
  const auto it = nero_ga_pick_times().find(this);
  return it != nero_ga_pick_times().end() && clock_.now().seconds() - it->second < 0.5;
}

double NormalLaneChange::nero_pace_cap(double & s_leave, double & s_lc, double & v_lat) const
{
  if (nero_pace_params()[0] < 0.0) return -1.0;
  const auto it = nero_pace_map().find(this);
  if (it == nero_pace_map().end() || clock_.now().seconds() - it->second.t > 0.35) return -1.0;
  s_leave = it->second.s_leave;
  s_lc = it->second.s_lc;
  v_lat = it->second.v2;
  return it->second.v1 > 0.0 ? it->second.v1 : it->second.v_cap;
}

namespace
{
// NERO_LC_WAIT_FAST: this isLaneChangePathSafe call's is_colliding results (see is_colliding)
struct NeroCollKey
{
  std::array<const void *, 3> p{};  // the path, the object, the ego prediction (stable within one call)
  std::array<uint64_t, 7> rss{};    // the RSS set by value (the callers pass a local copy)
  std::string policy;
  bool prep{false};
  bool operator==(const NeroCollKey & o) const
  {
    return p == o.p && rss == o.rss && prep == o.prep && policy == o.policy;
  }
};
NeroCollKey nero_coll_key(
  const void * path, const void * obj, const void * ego, const utils::path_safety_checker::RSSparams & r, const bool prep)
{
  NeroCollKey k;
  k.p = {path, obj, ego};
  const double v[7] = {r.rear_vehicle_reaction_time,        r.rear_vehicle_safety_time_margin, r.lateral_distance_max_threshold,
                       r.longitudinal_distance_min_threshold, r.longitudinal_velocity_delta_time, r.front_vehicle_deceleration,
                       r.rear_vehicle_deceleration};
  std::memcpy(k.rss.data(), v, sizeof(v));
  k.policy = r.extended_polygon_policy;
  k.prep = prep;
  return k;
}
struct NeroCollEntry
{
  NeroCollKey key;
  const void * map{nullptr};
  uint64_t seq{0};
  bool result{false};
};
struct NeroCollMemo
{
  // by object (its address within this call); no copy of the debug entry: a repeat is answered only while the debug map still holds
  // the entry this call wrote last for that object (no is_colliding call wrote that object into that map since: `writes`), so the
  // base's repeat would rewrite it unchanged; otherwise the call runs
  std::unordered_map<const void *, std::vector<NeroCollEntry>> by_obj;
  std::map<std::pair<const void *, boost::uuids::uuid>, uint64_t> writes;
  bool busy{false};
};
NeroCollMemo *& nero_coll_memo()
{
  static thread_local NeroCollMemo * m = nullptr;
  return m;
}
struct NeroCollMemoScope
{
  NeroCollMemo memo;
  NeroCollMemo * prev{nullptr};
  explicit NeroCollMemoScope(const bool on) : prev(nero_coll_memo()) { nero_coll_memo() = on ? &memo : nullptr; }
  ~NeroCollMemoScope() { nero_coll_memo() = prev; }
};
}  // namespace

namespace
{
// NERO_LC_RSS_FAST=1 (lcjitter 2026-11-28): port of upstream #13059 (perf(behavior_path_planner): optimize lane-change collision
// checks, open; approved by one maintainer) onto v0.44.2's get_collided_polygons, in this module only (behavior_path_planner_common
// untouched): (1) the ego's interpolated pose + footprint at a query time is the same for every object checked against one ego
// predicted path: cached per (prediction, time) for the life of one isLaneChangePathSafe call (its ego predictions are const
// arguments alive for the whole call; a prediction not among them is not cached); (2) an axis-aligned-box broad phase before both
// boost::geometry::intersects calls (disjoint boxes = disjoint polygons). The body is get_collided_polygons' own (same order, same
// debug fields, same first-hit rule). Only the "rectangle" extended-polygon policy (the car's, every RSS set): any other policy runs
// the common function. =2: check mode: every call also runs the common function; polygons + debug compared (counters). Unset = the car.
int nero_rss_fast_mode()
{
  static const int m = [] {
    const char * v = std::getenv("NERO_LC_RSS_FAST");
    const int x = (v != nullptr) ? std::atoi(v) : 0;
    if (x > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_RSS_FAST] %d: upstream #13059 (ego footprint per prediction and time shared across objects, box broad phase)%s", x,
        x == 2 ? " + check mode (the common function too, compared)" : "");
    }
    return x;
  }();
  return m;
}

using NeroEgoInterp = std::optional<utils::path_safety_checker::PoseWithVelocityAndPolygonStamped>;
struct NeroEgoInterpScope
{
  const std::vector<std::vector<PoseWithVelocityStamped>> * paths{nullptr};
  const std::vector<std::vector<PoseWithVelocityStamped>> * paths2{nullptr};
  std::vector<std::map<double, NeroEgoInterp>> cache;
  // NERO_LC_COLL_FAST (4): the interpolated pose + velocity alone (calc_interpolated_pose_with_velocity: what the footprint
  // version computes first), per (prediction, time)
  std::vector<std::map<double, std::optional<PoseWithVelocityStamped>>> cache_pose;
  NeroEgoInterpScope * prev{nullptr};
  NeroEgoInterpScope(
    const std::vector<std::vector<PoseWithVelocityStamped>> & p, const std::vector<std::vector<PoseWithVelocityStamped>> * p2,
    const bool on);
  ~NeroEgoInterpScope();
  std::map<double, NeroEgoInterp> * find(const std::vector<PoseWithVelocityStamped> & ego)
  {
    if (paths != nullptr && !paths->empty() && &ego >= paths->data() && &ego < paths->data() + paths->size()) {
      return &cache[static_cast<size_t>(&ego - paths->data())];
    }
    if (paths2 != nullptr && !paths2->empty() && &ego >= paths2->data() && &ego < paths2->data() + paths2->size()) {
      return &cache[(paths ? paths->size() : 0) + static_cast<size_t>(&ego - paths2->data())];
    }
    return nullptr;
  }
};
NeroEgoInterpScope *& nero_ei_scope()
{
  static thread_local NeroEgoInterpScope * s = nullptr;
  return s;
}
NeroEgoInterpScope::NeroEgoInterpScope(
  const std::vector<std::vector<PoseWithVelocityStamped>> & p, const std::vector<std::vector<PoseWithVelocityStamped>> * p2,
  const bool on)
: prev(nero_ei_scope())
{
  if (on) {
    paths = &p;
    paths2 = p2;
    cache.resize(p.size() + (p2 ? p2->size() : 0));
    if (nero_coll_fast::part_lazy()) cache_pose.resize(cache.size());
    nero_ei_scope() = this;
  } else {
    nero_ei_scope() = nullptr;
  }
}
NeroEgoInterpScope::~NeroEgoInterpScope() { nero_ei_scope() = prev; }

struct NeroRssFastStats
{
  uint64_t calls{0}, interp{0}, interp_cached{0}, bp_tests{0}, bp_skipped{0}, checked{0}, mismatch{0};
  std::chrono::steady_clock::time_point last{};
  ~NeroRssFastStats()
  {
    if (calls > 0) {
      std::fprintf(
        stderr,
        "[NERO_LC_RSS_FAST] total: %lu calls, ego interpolations %lu (%lu from the cache), intersects %lu (%lu skipped by the box), "
        "checked %lu mismatches %lu\n",
        static_cast<unsigned long>(calls), static_cast<unsigned long>(interp), static_cast<unsigned long>(interp_cached),
        static_cast<unsigned long>(bp_tests), static_cast<unsigned long>(bp_skipped), static_cast<unsigned long>(checked),
        static_cast<unsigned long>(mismatch));
    }
  }
};
NeroRssFastStats & nero_rss_fast_stats()
{
  static NeroRssFastStats s;
  return s;
}
void nero_rss_fast_maybe_print()
{
  auto & s = nero_rss_fast_stats();
  const auto now = std::chrono::steady_clock::now();
  if (now - s.last < std::chrono::seconds(10)) return;
  s.last = now;
  RCLCPP_INFO(
    rclcpp::get_logger("lane_change"),
    "[NERO_LC_RSS_FAST] %lu calls, ego interpolations %lu (%lu from the cache), intersects %lu (%lu skipped by the box), checked %lu "
    "mismatches %lu",
    static_cast<unsigned long>(s.calls), static_cast<unsigned long>(s.interp), static_cast<unsigned long>(s.interp_cached),
    static_cast<unsigned long>(s.bp_tests), static_cast<unsigned long>(s.bp_skipped), static_cast<unsigned long>(s.checked),
    static_cast<unsigned long>(s.mismatch));
}

bool nero_boxes_disjoint(const autoware_utils::Polygon2d & a, const autoware_utils::Polygon2d & b)
{
  double ax0 = std::numeric_limits<double>::max(), ay0 = ax0, ax1 = std::numeric_limits<double>::lowest(), ay1 = ax1;
  for (const auto & p : a.outer()) {
    ax0 = std::min(ax0, p.x()); ay0 = std::min(ay0, p.y()); ax1 = std::max(ax1, p.x()); ay1 = std::max(ay1, p.y());
  }
  double bx0 = std::numeric_limits<double>::max(), by0 = bx0, bx1 = std::numeric_limits<double>::lowest(), by1 = bx1;
  for (const auto & p : b.outer()) {
    bx0 = std::min(bx0, p.x()); by0 = std::min(by0, p.y()); bx1 = std::max(bx1, p.x()); by1 = std::max(by1, p.y());
  }
  return ax1 < bx0 || bx1 < ax0 || ay1 < by0 || by1 < ay0;
}
bool nero_intersects_bp(const autoware_utils::Polygon2d & a, const autoware_utils::Polygon2d & b)
{
  auto & s = nero_rss_fast_stats();
  ++s.bp_tests;
  if (a.outer().empty() || b.outer().empty()) return boost::geometry::intersects(a, b);
  if (nero_boxes_disjoint(a, b)) {
    ++s.bp_skipped;
    return false;
  }
  return boost::geometry::intersects(a, b);
}

// ---- NERO_LC_COLL_FAST (utils/nero_coll_fast.hpp) part (1): one (ego pose, object step) pair of the RSS check proven apart ----
// The base builds the extended polygon of whichever of the two is behind (a rectangle in that one's pose frame: tf2 / Eigen
// transforms, a heap polygon) and asks boost::geometry::intersects against the other's polygon. Here the same rectangle's corners
// are computed with plain arithmetic (within ~1e-9 m of the base's) and the other polygon's own vertices are projected on the
// rectangle's two edge normals: an axis with >= 1 mm between the two intervals separates the convex hulls, so the base's polygons
// (inside those hulls up to ~1e-9 m) do not intersect and intersects() is false. Anything else (no such axis, an empty polygon,
// a pose the arithmetic is not trusted on, "is the object in front" within 1e-6 m of its threshold) = not proven: the base's step.
struct NeroCfOwed  // the step whose createExtendedPolygon would have written debug.{forward_lon,backward_lon,lat}_offset last
{
  bool on{false};
  bool front{false};
  bool stopped{false};
  double lon_offset{0.0}, lat_margin{0.0};
  geometry_msgs::msg::Pose ego_pose;
  const utils::path_safety_checker::PoseWithVelocityAndPolygonStamped * obj{nullptr};
};
enum class NeroCfWhy { APART, EMPTY, POSE, FRONT, CLOSE };
// the pose's rotation matrix (row-major), as tf2::Matrix3x3::setRotation / Eigen's toRotationMatrix of the normalised quaternion
inline bool nero_cf_rot(const geometry_msgs::msg::Quaternion & q, double * m)
{
  const double n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!(n2 > 0.81 && n2 < 1.21)) return false;  // also NaN
  const double s = 2.0 / n2;
  const double xs = q.x * s, ys = q.y * s, zs = q.z * s;
  const double wx = q.w * xs, wy = q.w * ys, wz = q.w * zs;
  const double xx = q.x * xs, xy = q.x * ys, xz = q.x * zs;
  const double yy = q.y * ys, yz = q.y * zs, zz = q.z * zs;
  m[0] = 1.0 - (yy + zz); m[1] = xy - wz; m[2] = xz + wy;
  m[3] = xy + wz; m[4] = 1.0 - (xx + zz); m[5] = yz - wx;
  m[6] = xz - wy; m[7] = yz + wx; m[8] = 1.0 - (xx + yy);
  return true;
}
// ego_polygon == nullptr (part (4)): ego's footprint corners computed here from the pose (to_footprint's four corners, within
// ~1e-9 m), and "apart" then also says the base's FIRST test (the plain polygons) is false:
// - object in front: ego's footprint lies inside ego's extended rectangle when the RSS length and the lateral margin are >= 0
//   (required here; both are ego + R (a, b, 0)), so the axis that separates the rectangle from the object separates the footprint;
// - object not in front: proven on its own, the object's vertices against ego's footprint rectangle on that rectangle's edge
//   normals. (The object's extended rectangle does NOT always hold the object's polygon: the base places it with the inverse of the
//   3-D pose applied to (x, y, 0), so an object pose with pitch at map height z shifts it by ~sin(pitch) z along its heading; the
//   rectangle is reproduced here as the base builds it, and nothing is concluded from it about the plain polygons.)
NeroCfWhy nero_cf_pair_apart(
  const geometry_msgs::msg::Pose & ego_pose, const autoware_utils::Polygon2d * ego_polygon,
  const utils::path_safety_checker::PoseWithVelocityAndPolygonStamped & obj, const double ego_velocity,
  const autoware::vehicle_info_utils::VehicleInfo & vi, const utils::path_safety_checker::RSSparams & rss,
  const double hysteresis_factor, NeroCfOwed & out)
{
  namespace psc = utils::path_safety_checker;
  constexpr double front_margin = 1e-6;  // m: isTargetObjectFront's "> 0" decided only this far from 0
  constexpr double apart_margin = 1e-3;  // m: the clearance a separating axis must show
  const auto & oo = obj.poly.outer();
  if ((ego_polygon != nullptr && ego_polygon->outer().empty()) || oo.empty()) return NeroCfWhy::EMPTY;
  double me[9];
  if (!nero_cf_rot(ego_pose.orientation, me)) return NeroCfWhy::POSE;
  // isTargetObjectFront: any vertex of the object ahead of ego's nose along tf2::getYaw's heading = (m00, m10) normalised
  const double hn2 = me[0] * me[0] + me[3] * me[3];
  if (!(hn2 > 0.25)) return NeroCfWhy::POSE;
  const double hn = std::sqrt(hn2);
  const double cx = me[0] / hn, cy = me[3] / hn;
  const double btf = vi.max_longitudinal_offset_m;
  const double nx = ego_pose.position.x + me[0] * btf, ny = ego_pose.position.y + me[3] * btf;
  double dmax = std::numeric_limits<double>::lowest(), chk = 0.0;
  for (const auto & p : oo) {
    const double d = cx * (p.x() - nx) + cy * (p.y() - ny);
    chk += d;
    if (d > dmax) dmax = d;
  }
  if (!std::isfinite(chk)) return NeroCfWhy::POSE;
  bool front = false;
  if (dmax > front_margin) {
    front = true;
  } else if (!(dmax < -front_margin)) {
    return NeroCfWhy::FRONT;
  }
  const double object_velocity = obj.velocity;
  const double v_front = front ? object_velocity : ego_velocity;
  const double v_rear = front ? ego_velocity : object_velocity;
  const double rss_dist = psc::calcRssDistance(v_front, v_rear, rss);
  const double min_lon_length = psc::calc_minimum_longitudinal_length(v_front, v_rear, rss);
  const double lon_offset = std::max(rss_dist, min_lon_length) * hysteresis_factor;
  const double lat_margin = rss.lateral_distance_max_threshold * hysteresis_factor;
  const bool stopped = object_velocity < 0.3;
  if (ego_polygon == nullptr && !(lon_offset >= 0.0 && lat_margin >= 0.0)) return NeroCfWhy::CLOSE;
  // the extended rectangle in its pose's frame: x in [bx0, bx1], y in [by0, by1]; the other polygon's own vertices
  double bx0 = 0.0, bx1 = 0.0, by0 = 0.0, by1 = 0.0;
  double mo[9];
  const double * m = me;
  const geometry_msgs::msg::Pose * bp = &ego_pose;
  bool other_is_ego = false;
  if (front) {
    bx1 = btf + (stopped ? lon_offset / 2 : lon_offset);
    bx0 = -vi.rear_overhang_m - (stopped ? lon_offset / 2 : 0);
    by1 = vi.vehicle_width_m / 2.0 + lat_margin;
    by0 = -by1;
  } else {
    if (ego_polygon == nullptr) {  // the base's first test: ego's footprint rectangle against the object's vertices
      const double det_e = me[0] * me[4] - me[1] * me[3];
      const double nb2e = me[1] * me[1] + me[4] * me[4];
      if (!(hn2 < 1.0001 && nb2e > 0.25 && nb2e < 1.0001)) return NeroCfWhy::POSE;
      const double hw = vi.vehicle_width_m / 2.0;
      const double fa0 = std::min(-hw * det_e, hw * det_e), fa1 = std::max(-hw * det_e, hw * det_e);
      const double fb0 = std::min(-vi.rear_overhang_m * det_e, btf * det_e), fb1 = std::max(-vi.rear_overhang_m * det_e, btf * det_e);
      double a0 = std::numeric_limits<double>::max(), a1 = std::numeric_limits<double>::lowest();
      double b0 = std::numeric_limits<double>::max(), b1 = std::numeric_limits<double>::lowest();
      for (const auto & p : oo) {
        const double qx = p.x() - ego_pose.position.x, qy = p.y() - ego_pose.position.y;
        const double sa = -me[3] * qx + me[0] * qy;
        const double sb = me[4] * qx - me[1] * qy;
        chk += sa + sb;
        a0 = std::min(a0, sa); a1 = std::max(a1, sa);
        b0 = std::min(b0, sb); b1 = std::max(b1, sb);
      }
      chk += fa0 + fa1 + fb0 + fb1;
      if (!std::isfinite(chk)) return NeroCfWhy::CLOSE;
      if (!(a0 - fa1 > apart_margin || fa0 - a1 > apart_margin || b0 - fb1 > apart_margin || fb0 - b1 > apart_margin)) {
        return NeroCfWhy::CLOSE;
      }
    }
    if (!nero_cf_rot(obj.pose.orientation, mo)) return NeroCfWhy::POSE;
    double max_x = std::numeric_limits<double>::lowest(), min_x = std::numeric_limits<double>::max();
    double max_y = std::numeric_limits<double>::lowest(), min_y = std::numeric_limits<double>::max();
    const double dz = 0.0 - obj.pose.position.z;  // the base transforms (x, y, 0) by the inverse of the 3-D pose
    for (const auto & p : oo) {
      const double dx = p.x() - obj.pose.position.x, dy = p.y() - obj.pose.position.y;
      const double lx = mo[0] * dx + mo[3] * dy + mo[6] * dz;
      const double ly = mo[1] * dx + mo[4] * dy + mo[7] * dz;
      chk += lx + ly;
      max_x = std::max(max_x, lx); min_x = std::min(min_x, lx);
      max_y = std::max(max_y, ly); min_y = std::min(min_y, ly);
    }
    bx1 = max_x + (stopped ? lon_offset / 2 : lon_offset);
    bx0 = min_x - (stopped ? lon_offset / 2 : 0);
    by1 = max_y + lat_margin;
    by0 = min_y - lat_margin;
    m = mo;
    bp = &obj.pose;
    other_is_ego = true;
  }
  // a corner (a, b) of the rectangle is bp + (m0 a + m1 b, m3 a + m4 b); on the normal of its x edge (-m3, m0) the corners lie at
  // b det, on the normal of its y edge (m4, -m1) at a det (det = m0 m4 - m1 m3); both normals are no longer than 1
  const double det = m[0] * m[4] - m[1] * m[3];
  const double na2 = m[0] * m[0] + m[3] * m[3], nb2 = m[1] * m[1] + m[4] * m[4];
  if (!(na2 > 0.25 && na2 < 1.0001 && nb2 > 0.25 && nb2 < 1.0001)) return NeroCfWhy::POSE;
  const double ra0 = std::min(by0 * det, by1 * det), ra1 = std::max(by0 * det, by1 * det);
  const double rb0 = std::min(bx0 * det, bx1 * det), rb1 = std::max(bx0 * det, bx1 * det);
  double oa0 = std::numeric_limits<double>::max(), oa1 = std::numeric_limits<double>::lowest();
  double ob0 = std::numeric_limits<double>::max(), ob1 = std::numeric_limits<double>::lowest();
  const auto project = [&](const double x, const double y) {
    const double qx = x - bp->position.x, qy = y - bp->position.y;
    const double sa = -m[3] * qx + m[0] * qy;
    const double sb = m[4] * qx - m[1] * qy;
    chk += sa + sb;
    oa0 = std::min(oa0, sa); oa1 = std::max(oa1, sa);
    ob0 = std::min(ob0, sb); ob1 = std::max(ob1, sb);
  };
  if (!other_is_ego) {
    for (const auto & p : oo) project(p.x(), p.y());
  } else if (ego_polygon != nullptr) {
    for (const auto & p : ego_polygon->outer()) project(p.x(), p.y());
  } else {  // to_footprint's corners: ego + R (a, b, 0) for (front, +-width / 2), (-rear, +-width / 2)
    const double hw = vi.vehicle_width_m / 2.0;
    const double ca[4] = {btf, btf, -vi.rear_overhang_m, -vi.rear_overhang_m};
    const double cb[4] = {hw, -hw, -hw, hw};
    for (int i = 0; i < 4; ++i) {
      project(
        ego_pose.position.x + me[0] * ca[i] + me[1] * cb[i], ego_pose.position.y + me[3] * ca[i] + me[4] * cb[i]);
    }
  }
  chk += ra0 + ra1 + rb0 + rb1;
  if (!std::isfinite(chk)) return NeroCfWhy::CLOSE;
  if (!(oa0 - ra1 > apart_margin || ra0 - oa1 > apart_margin || ob0 - rb1 > apart_margin || rb0 - ob1 > apart_margin)) {
    return NeroCfWhy::CLOSE;
  }
  out.on = true;
  out.front = front;
  out.stopped = stopped;
  out.lon_offset = lon_offset;
  out.lat_margin = lat_margin;
  if (front) {
    out.ego_pose = ego_pose;
  } else {
    out.obj = &obj;
  }
  return NeroCfWhy::APART;
}

// NERO_LC_COLL_FAST part (3): is_colliding's verdict is "some collided polygon lies in the current or the target lanes". Once a
// collided polygon does, the later steps cannot change it; of them the base keeps only the three debug fields written by the last
// step that builds an extended polygon. With this set the step loop stops at that polygon and writes those fields from that last
// step (found from the end, with the base's own tests and functions).
struct NeroCfEarly
{
  const lanelet::BasicPolygon2d * current{nullptr};
  const lanelet::BasicPolygon2d * target{nullptr};
  bool colliding{false};
};
bool nero_cf_one_in_lanes(const autoware_utils::Polygon2d & p, const lanelet::BasicPolygon2d & lanes);  // part (2), below

// utils::path_safety_checker::get_collided_polygons (v0.44.2, safety_check.cpp) with #13059's two changes; "rectangle" policy only
// nero_cf: NERO_LC_COLL_FAST part (1); nero_early: part (3)
std::vector<autoware_utils::Polygon2d> nero_get_collided_polygons_impl(
  const std::vector<PoseWithVelocityStamped> & predicted_ego_path, const ExtendedPredictedObject & target_object,
  const utils::path_safety_checker::PredictedPathWithPolygon & target_object_path,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info, const utils::path_safety_checker::RSSparams & rss_parameters,
  double hysteresis_factor, const double max_velocity_limit, const double yaw_difference_th,
  utils::path_safety_checker::CollisionCheckDebug & debug,
  utils::path_safety_checker::PredictedPathWithPolygon * owned, const bool nero_cf, NeroCfEarly * nero_early)
{
  using autoware_utils::Polygon2d;
  namespace psc = utils::path_safety_checker;
  NeroCfOwed nero_owed;
  size_t nero_i = static_cast<size_t>(-1), nero_early_from = 0;
  auto & nero_cs = nero_coll_fast::stats();
  if (nero_cf) ++nero_cs.calls;
  {
    NCF_SEG(10, "gc.debug_copy");
    debug.ego_predicted_path = predicted_ego_path;
    if (owned == nullptr) debug.obj_predicted_path = target_object_path.path;  // else moved in after the loop (nothing reads it)
    debug.current_obj_pose = target_object.initial_pose;
  }
  auto & st = nero_rss_fast_stats();
  ++st.calls;
  auto * cache = nero_ei_scope() ? nero_ei_scope()->find(predicted_ego_path) : nullptr;
  // NERO_LC_COLL_FAST (4): a step proven apart from ego's interpolated pose alone needs no footprint polygon (the footprint
  // cache is filled only by the steps that take the base's way)
  auto * nero_pose_cache = (nero_cf && cache != nullptr && nero_coll_fast::part_lazy())
                             ? &nero_ei_scope()->cache_pose[static_cast<size_t>(cache - nero_ei_scope()->cache.data())]
                             : nullptr;
  // one step proven apart or not, from the pose alone; true = the base's step does nothing but write its three debug fields
  const auto nero_apart_from_pose = [&](
                                      const utils::path_safety_checker::PoseWithVelocityAndPolygonStamped & e, bool & no_pose,
                                      bool & yaw_out) {
    no_pose = yaw_out = false;
    auto pit = nero_pose_cache->find(e.time);
    if (pit == nero_pose_cache->end()) {
      pit = nero_pose_cache->emplace(e.time, psc::calc_interpolated_pose_with_velocity(predicted_ego_path, e.time)).first;
    }
    const auto & pv = pit->second;
    if (!pv) {
      no_pose = true;
      return false;
    }
    const double ego_yaw = tf2::getYaw(pv->pose.orientation);
    const double object_yaw = tf2::getYaw(e.pose.orientation);
    const double yaw_difference = autoware_utils::normalize_radian(ego_yaw - object_yaw);
    if (std::abs(yaw_difference) > yaw_difference_th) {
      yaw_out = true;
      return false;
    }
    NCF_SEG(11, "gc.proof");
    ++nero_cs.steps;
    NeroCfOwed o;
    const auto why = nero_cf_pair_apart(
      pv->pose, nullptr, e, std::min(pv->velocity, max_velocity_limit), vehicle_info, rss_parameters, hysteresis_factor, o);
    if (why == NeroCfWhy::APART) {
      ++nero_cs.apart;
      nero_owed = o;  // the base's createExtendedPolygon would have written three debug fields here (written after the loop)
      return true;
    }
    ++nero_cs.exact;
    nero_cs.why_empty += why == NeroCfWhy::EMPTY ? 1 : 0;
    nero_cs.why_quat += why == NeroCfWhy::POSE ? 1 : 0;
    nero_cs.why_front += why == NeroCfWhy::FRONT ? 1 : 0;
    nero_cs.why_close += why == NeroCfWhy::CLOSE ? 1 : 0;
    return false;
  };

  std::vector<Polygon2d> collided_polygons{};
  collided_polygons.reserve(target_object_path.path.size());
  for (const auto & obj_pose_with_poly : target_object_path.path) {
    ++nero_i;
    const auto & current_time = obj_pose_with_poly.time;
    const auto & obj_pose = obj_pose_with_poly.pose;
    const auto & obj_polygon = obj_pose_with_poly.poly;
    const auto object_velocity = obj_pose_with_poly.velocity;

    const auto & ego_vehicle_info = vehicle_info;
    if (nero_pose_cache != nullptr) {  // NERO_LC_COLL_FAST (4)
      bool no_pose = false, yaw_out = false;
      if (nero_apart_from_pose(obj_pose_with_poly, no_pose, yaw_out) || no_pose || yaw_out) continue;
    }
    ++st.interp;
    NeroEgoInterp local;
    const NeroEgoInterp * interp_ptr = nullptr;
    if (cache != nullptr) {
      auto it = cache->find(current_time);
      if (it != cache->end()) {
        ++st.interp_cached;
      } else {
        it = cache
               ->emplace(
                 current_time,
                 psc::get_interpolated_pose_with_velocity_and_polygon_stamped(predicted_ego_path, current_time, ego_vehicle_info))
               .first;
      }
      interp_ptr = &it->second;
    } else {
      local = psc::get_interpolated_pose_with_velocity_and_polygon_stamped(predicted_ego_path, current_time, ego_vehicle_info);
      interp_ptr = &local;
    }
    const auto & interpolated_data = *interp_ptr;
    if (!interpolated_data) {
      continue;
    }
    const auto & ego_pose = interpolated_data->pose;
    const auto & ego_polygon = interpolated_data->poly;
    const auto ego_velocity = std::min(interpolated_data->velocity, max_velocity_limit);

    const double ego_yaw = tf2::getYaw(ego_pose.orientation);
    const double object_yaw = tf2::getYaw(obj_pose.orientation);
    const double yaw_difference = autoware_utils::normalize_radian(ego_yaw - object_yaw);
    if (std::abs(yaw_difference) > yaw_difference_th) continue;

    if (nero_intersects_bp(ego_polygon, obj_polygon)) {
      if (collided_polygons.empty()) {
        debug.unsafe_reason = "overlap_polygon";
        debug.expected_ego_pose = ego_pose;
        debug.expected_obj_pose = obj_pose;
        debug.extended_ego_polygon = ego_polygon;
        debug.extended_obj_polygon = obj_polygon;
      }
      collided_polygons.push_back(obj_polygon);
      if (  // NERO_LC_COLL_FAST (3): the verdict is known
        nero_early != nullptr && (nero_cf_one_in_lanes(obj_polygon, *nero_early->current) ||
                                  nero_cf_one_in_lanes(obj_polygon, *nero_early->target))) {
        nero_early->colliding = true;
        nero_early_from = nero_i + 1;
        break;
      }
      continue;
    }

    if (nero_cf && nero_pose_cache == nullptr) {  // NERO_LC_COLL_FAST (1): proven apart = the base's intersects() below is false
      NCF_SEG(11, "gc.proof");
      ++nero_cs.steps;
      NeroCfOwed o;
      const auto why = nero_cf_pair_apart(
        ego_pose, &ego_polygon, obj_pose_with_poly, ego_velocity, ego_vehicle_info, rss_parameters, hysteresis_factor, o);
      if (why == NeroCfWhy::APART) {
        ++nero_cs.apart;
        nero_owed = o;  // the base's createExtendedPolygon would have written three debug fields here (written after the loop)
        continue;
      }
      ++nero_cs.exact;
      nero_cs.why_empty += why == NeroCfWhy::EMPTY ? 1 : 0;
      nero_cs.why_quat += why == NeroCfWhy::POSE ? 1 : 0;
      nero_cs.why_front += why == NeroCfWhy::FRONT ? 1 : 0;
      nero_cs.why_close += why == NeroCfWhy::CLOSE ? 1 : 0;
    }
    NCF_SEG(12, "gc.exact_step");

    const bool is_object_front =
      psc::isTargetObjectFront(ego_pose, obj_polygon, ego_vehicle_info.max_longitudinal_offset_m);
    // NERO_LC_COLL_FAST (1): this step writes the three debug fields itself (createExtendedPolygon below; the object's version
    // returns before them on an empty polygon): nothing is owed from an earlier step
    if (is_object_front || !obj_polygon.outer().empty()) nero_owed.on = false;
    const auto & [front_object_velocity, rear_object_velocity] =
      is_object_front ? std::make_pair(object_velocity, ego_velocity) : std::make_pair(ego_velocity, object_velocity);
    const auto rss_dist = psc::calcRssDistance(front_object_velocity, rear_object_velocity, rss_parameters);
    const auto min_lon_length =
      psc::calc_minimum_longitudinal_length(front_object_velocity, rear_object_velocity, rss_parameters);
    const auto & lon_offset = std::max(rss_dist, min_lon_length) * hysteresis_factor;
    const auto & lat_margin = rss_parameters.lateral_distance_max_threshold * hysteresis_factor;
    const bool is_stopped_object = object_velocity < 0.3;
    const auto extended_ego_polygon = is_object_front
                                        ? psc::createExtendedPolygon(
                                            ego_pose, ego_vehicle_info, lon_offset, lat_margin, is_stopped_object, debug)
                                        : ego_polygon;
    const auto & extended_obj_polygon =
      is_object_front
        ? obj_polygon
        : psc::createExtendedPolygon(obj_pose_with_poly, lon_offset, lat_margin, is_stopped_object, debug);

    if (nero_intersects_bp(extended_ego_polygon, extended_obj_polygon)) {
      if (collided_polygons.empty()) {
        debug.unsafe_reason = "overlap_extended_polygon";
        debug.rss_longitudinal = rss_dist;
        debug.inter_vehicle_distance = min_lon_length;
        debug.expected_ego_pose = ego_pose;
        debug.expected_obj_pose = obj_pose;
        debug.extended_ego_polygon = extended_ego_polygon;
        debug.extended_obj_polygon = extended_obj_polygon;
        debug.is_front = is_object_front;
      }
      collided_polygons.push_back(obj_polygon);
      if (  // NERO_LC_COLL_FAST (3): the verdict is known
        nero_early != nullptr && (nero_cf_one_in_lanes(obj_polygon, *nero_early->current) ||
                                  nero_cf_one_in_lanes(obj_polygon, *nero_early->target))) {
        nero_early->colliding = true;
        nero_early_from = nero_i + 1;
        break;
      }
    }
  }
  if (nero_early != nullptr && nero_early->colliding) {
    // NERO_LC_COLL_FAST (3): of the steps left the base keeps only debug.{forward_lon,backward_lon,lat}_offset of the last one that
    // builds an extended polygon (a step that has an ego pose, passes the yaw test and whose plain polygons do not overlap; the
    // object's version returns before the fields on an empty polygon): found from the end, written by the base's functions
    NCF_SEG(14, "gc.early_tail");
    ++nero_cs.early;
    const auto & steps = target_object_path.path;
    nero_cs.early_steps += steps.size() - nero_early_from;
    for (size_t j = steps.size(); j-- > nero_early_from;) {
      const auto & e = steps[j];
      if (nero_pose_cache != nullptr) {  // (4): no pose / the yaw test = not a writer; proven apart = the writer (owed, below)
        bool no_pose = false, yaw_out = false;
        if (nero_apart_from_pose(e, no_pose, yaw_out)) break;
        if (no_pose || yaw_out) continue;
      }
      NeroEgoInterp local;
      const NeroEgoInterp * ip = nullptr;
      if (cache != nullptr) {
        auto it = cache->find(e.time);
        if (it == cache->end()) {
          it = cache->emplace(e.time, psc::get_interpolated_pose_with_velocity_and_polygon_stamped(predicted_ego_path, e.time, vehicle_info))
                 .first;
        }
        ip = &it->second;
      } else {
        local = psc::get_interpolated_pose_with_velocity_and_polygon_stamped(predicted_ego_path, e.time, vehicle_info);
        ip = &local;
      }
      if (!*ip) continue;
      const auto & ego_pose = (*ip)->pose;
      const double ego_yaw = tf2::getYaw(ego_pose.orientation);
      const double object_yaw = tf2::getYaw(e.pose.orientation);
      const double yaw_difference = autoware_utils::normalize_radian(ego_yaw - object_yaw);
      if (std::abs(yaw_difference) > yaw_difference_th) continue;
      if (nero_intersects_bp((*ip)->poly, e.poly)) continue;  // the base: collected (not the first: no debug write)
      const bool is_object_front = psc::isTargetObjectFront(ego_pose, e.poly, vehicle_info.max_longitudinal_offset_m);
      if (!is_object_front && e.poly.outer().empty()) continue;  // the object's createExtendedPolygon writes nothing then
      const auto ego_velocity = std::min((*ip)->velocity, max_velocity_limit);
      const auto object_velocity = e.velocity;
      const auto & [front_object_velocity, rear_object_velocity] =
        is_object_front ? std::make_pair(object_velocity, ego_velocity) : std::make_pair(ego_velocity, object_velocity);
      const auto rss_dist = psc::calcRssDistance(front_object_velocity, rear_object_velocity, rss_parameters);
      const auto min_lon_length =
        psc::calc_minimum_longitudinal_length(front_object_velocity, rear_object_velocity, rss_parameters);
      const auto & lon_offset = std::max(rss_dist, min_lon_length) * hysteresis_factor;
      const auto & lat_margin = rss_parameters.lateral_distance_max_threshold * hysteresis_factor;
      const bool is_stopped_object = object_velocity < 0.3;
      if (is_object_front) {
        (void)psc::createExtendedPolygon(ego_pose, vehicle_info, lon_offset, lat_margin, is_stopped_object, debug);
      } else {
        (void)psc::createExtendedPolygon(e, lon_offset, lat_margin, is_stopped_object, debug);
      }
      nero_owed.on = false;  // a later step wrote the fields
      break;
    }
  }
  if (nero_owed.on) {  // NERO_LC_COLL_FAST (1): the debug fields of the last step proven apart, by the base's own function
    NCF_SEG(13, "gc.owed");
    ++nero_cs.owed;
    if (nero_owed.front) {
      (void)psc::createExtendedPolygon(
        nero_owed.ego_pose, vehicle_info, nero_owed.lon_offset, nero_owed.lat_margin, nero_owed.stopped, debug);
    } else {
      (void)psc::createExtendedPolygon(*nero_owed.obj, nero_owed.lon_offset, nero_owed.lat_margin, nero_owed.stopped, debug);
    }
  }
  if (owned != nullptr) debug.obj_predicted_path = std::move(owned->path);
  return collided_polygons;
}

// updateCollisionCheckDebugMap (common) with the entry moved in: for the entry's last write in is_colliding
void nero_update_debug_map_move(
  utils::path_safety_checker::CollisionCheckDebugMap & debug_map, utils::path_safety_checker::CollisionCheckDebugPair & object_debug,
  const bool is_safe)
{
  auto & [key, element] = object_debug;
  element.is_safe = is_safe;
  const auto it = debug_map.find(key);
  if (it != debug_map.end()) {
    it->second = std::move(element);
    return;
  }
  debug_map.emplace(key, std::move(element));
}

bool nero_same_polys(const std::vector<autoware_utils::Polygon2d> & a, const std::vector<autoware_utils::Polygon2d> & b)
{
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i) {
    const auto & x = a[i].outer();
    const auto & y = b[i].outer();
    if (x.size() != y.size()) return false;
    for (size_t j = 0; j < x.size(); ++j) {
      const double u[2] = {x[j].x(), x[j].y()};
      const double w[2] = {y[j].x(), y[j].y()};
      if (std::memcmp(u, w, sizeof(u)) != 0) return false;
    }
  }
  return true;
}
bool nero_same_debug(
  const utils::path_safety_checker::CollisionCheckDebug & b, const utils::path_safety_checker::CollisionCheckDebug & f)
{
  const double u[9] = {b.rss_longitudinal, b.inter_vehicle_distance, b.expected_ego_pose.position.x, b.expected_ego_pose.position.y,
                       b.expected_obj_pose.position.x, b.expected_obj_pose.position.y, b.forward_lon_offset,
                       b.backward_lon_offset, b.lat_offset};
  const double w[9] = {f.rss_longitudinal, f.inter_vehicle_distance, f.expected_ego_pose.position.x, f.expected_ego_pose.position.y,
                       f.expected_obj_pose.position.x, f.expected_obj_pose.position.y, f.forward_lon_offset,
                       f.backward_lon_offset, f.lat_offset};
  return b.unsafe_reason == f.unsafe_reason && b.is_front == f.is_front && std::memcmp(u, w, sizeof(u)) == 0 &&
         nero_same_polys({b.extended_ego_polygon}, {f.extended_ego_polygon}) &&
         nero_same_polys({b.extended_obj_polygon}, {f.extended_obj_polygon}) &&
         b.ego_predicted_path.size() == f.ego_predicted_path.size() && b.obj_predicted_path.size() == f.obj_predicted_path.size();
}

// NERO_LC_COLL_FAST check mode: two debug entries bit for bit (every field)
bool nero_cf_same_pose(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
{
  const double u[7] = {a.position.x, a.position.y, a.position.z, a.orientation.x, a.orientation.y, a.orientation.z, a.orientation.w};
  const double w[7] = {b.position.x, b.position.y, b.position.z, b.orientation.x, b.orientation.y, b.orientation.z, b.orientation.w};
  return std::memcmp(u, w, sizeof(u)) == 0;
}
bool nero_cf_same_twist(const geometry_msgs::msg::Twist & a, const geometry_msgs::msg::Twist & b)
{
  const double u[6] = {a.linear.x, a.linear.y, a.linear.z, a.angular.x, a.angular.y, a.angular.z};
  const double w[6] = {b.linear.x, b.linear.y, b.linear.z, b.angular.x, b.angular.y, b.angular.z};
  return std::memcmp(u, w, sizeof(u)) == 0;
}
bool nero_cf_same_debug_full(
  const utils::path_safety_checker::CollisionCheckDebug & a, const utils::path_safety_checker::CollisionCheckDebug & b)
{
  const double u[5] = {a.rss_longitudinal, a.inter_vehicle_distance, a.forward_lon_offset, a.backward_lon_offset, a.lat_offset};
  const double w[5] = {b.rss_longitudinal, b.inter_vehicle_distance, b.forward_lon_offset, b.backward_lon_offset, b.lat_offset};
  if (
    a.unsafe_reason != b.unsafe_reason || a.is_front != b.is_front || a.is_safe != b.is_safe ||
    std::memcmp(u, w, sizeof(u)) != 0 || !nero_cf_same_twist(a.current_twist, b.current_twist) ||
    !nero_cf_same_twist(a.object_twist, b.object_twist) || !nero_cf_same_pose(a.expected_ego_pose, b.expected_ego_pose) ||
    !nero_cf_same_pose(a.current_obj_pose, b.current_obj_pose) || !nero_cf_same_pose(a.expected_obj_pose, b.expected_obj_pose) ||
    !nero_same_polys({a.extended_ego_polygon}, {b.extended_ego_polygon}) ||
    !nero_same_polys({a.extended_obj_polygon}, {b.extended_obj_polygon}) || !(a.obj_shape == b.obj_shape) ||
    a.ego_predicted_path.size() != b.ego_predicted_path.size() || a.obj_predicted_path.size() != b.obj_predicted_path.size()) {
    return false;
  }
  for (size_t i = 0; i < a.ego_predicted_path.size(); ++i) {
    const auto & x = a.ego_predicted_path[i];
    const auto & y = b.ego_predicted_path[i];
    const double p[2] = {x.time, x.velocity}, q[2] = {y.time, y.velocity};
    if (std::memcmp(p, q, sizeof(p)) != 0 || !nero_cf_same_pose(x.pose, y.pose)) return false;
  }
  for (size_t i = 0; i < a.obj_predicted_path.size(); ++i) {
    const auto & x = a.obj_predicted_path[i];
    const auto & y = b.obj_predicted_path[i];
    const double p[2] = {x.time, x.velocity}, q[2] = {y.time, y.velocity};
    if (std::memcmp(p, q, sizeof(p)) != 0 || !nero_cf_same_pose(x.pose, y.pose) || !nero_same_polys({x.poly}, {y.poly})) {
      return false;
    }
  }
  return true;
}

// NERO_LC_RSS_FAST's port, with NERO_LC_COLL_FAST parts (1) and (3) (never inside the base body of NERO_LC_WAIT_FAST's check)
std::vector<autoware_utils::Polygon2d> nero_get_collided_polygons_fast(
  const std::vector<PoseWithVelocityStamped> & predicted_ego_path, const ExtendedPredictedObject & target_object,
  const utils::path_safety_checker::PredictedPathWithPolygon & target_object_path,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info, const utils::path_safety_checker::RSSparams & rss_parameters,
  double hysteresis_factor, const double max_velocity_limit, const double yaw_difference_th,
  utils::path_safety_checker::CollisionCheckDebug & debug,
  utils::path_safety_checker::PredictedPathWithPolygon * owned = nullptr, NeroCfEarly * early = nullptr)
{
  const int cm = (nero_coll_fast::mode() > 0 && !nero_wait_fast::rss_force_base()) ? nero_coll_fast::mode() : 0;
  const bool pairs = cm > 0 && nero_coll_fast::part_pairs();
  const bool early_on = cm > 0 && early != nullptr && nero_coll_fast::part_early();
  if (cm != 2 || (!pairs && !early_on)) {
    return nero_get_collided_polygons_impl(
      predicted_ego_path, target_object, target_object_path, vehicle_info, rss_parameters, hysteresis_factor, max_velocity_limit,
      yaw_difference_th, debug, owned, pairs, early_on ? early : nullptr);
  }
  // check: the fast way on a copy of the entry (its counters aside), then the base, which decides
  auto & rs = nero_rss_fast_stats();
  const uint64_t keep[6] = {rs.calls, rs.interp, rs.interp_cached, rs.bp_tests, rs.bp_skipped, rs.checked};
  auto dbg_fast = debug;
  NeroCfEarly shadow;
  if (early_on) shadow = *early;
  const auto fast = nero_get_collided_polygons_impl(
    predicted_ego_path, target_object, target_object_path, vehicle_info, rss_parameters, hysteresis_factor, max_velocity_limit,
    yaw_difference_th, dbg_fast, nullptr, pairs, early_on ? &shadow : nullptr);
  rs.calls = keep[0]; rs.interp = keep[1]; rs.interp_cached = keep[2]; rs.bp_tests = keep[3]; rs.bp_skipped = keep[4];
  rs.checked = keep[5];
  auto base = nero_get_collided_polygons_impl(
    predicted_ego_path, target_object, target_object_path, vehicle_info, rss_parameters, hysteresis_factor, max_velocity_limit,
    yaw_difference_th, debug, owned, false, nullptr);
  auto & cs = nero_coll_fast::stats();
  ++cs.checked;
  bool same_polys = true, same_verdict = true;
  if (early_on) {
    // the base's verdict from its whole list; the fast list is the base's up to the polygon that gave the verdict
    const bool base_verdict = !base.empty() && (utils::lane_change::is_collided_polygons_in_lanelet(base, *early->current) ||
                                                utils::lane_change::is_collided_polygons_in_lanelet(base, *early->target));
    same_verdict = base_verdict == shadow.colliding;
    same_polys = shadow.colliding
                   ? (fast.size() <= base.size() &&
                      nero_same_polys(std::vector<autoware_utils::Polygon2d>(base.begin(), base.begin() + fast.size()), fast))
                   : nero_same_polys(base, fast);
  } else {
    same_polys = nero_same_polys(base, fast);
  }
  const bool same_debug = nero_cf_same_debug_full(debug, dbg_fast);
  if (!same_polys || !same_debug || !same_verdict) {
    cs.mm_polys += same_polys ? 0 : 1;
    cs.mm_debug += same_debug ? 0 : 1;
    cs.mm_verdict += same_verdict ? 0 : 1;
    RCLCPP_WARN(
      rclcpp::get_logger("lane_change"),
      "[NERO_LC_COLL_FAST] MISMATCH polygon pairs (polygons %d debug %d verdict %d): base %zu collided (%s, offsets %.6f %.6f %.6f), "
      "fast %zu (%s, %.6f %.6f %.6f)", same_polys ? 0 : 1, same_debug ? 0 : 1, same_verdict ? 0 : 1,
      base.size(), debug.unsafe_reason.c_str(), debug.forward_lon_offset, debug.backward_lon_offset, debug.lat_offset,
      fast.size(), dbg_fast.unsafe_reason.c_str(), dbg_fast.forward_lon_offset, dbg_fast.backward_lon_offset, dbg_fast.lat_offset);
  }
  return base;
}

// ---- NERO_LC_COLL_FAST part (2): utils::lane_change::is_collided_polygons_in_lanelet, one answer per polygon and lanes polygon ----
// The collided polygons are the object's own step polygons (5-point boxes): the candidates of one search collide with the same
// steps and ask the same boost::geometry::disjoint against the same two lanes polygons (current, target). The answer is kept by
// the polygon's bits per lanes polygon (its address and size) for one candidate search (NERO_LC_WAIT_FAST's search generation;
// the lanes polygons are set before the search and const within it) or, outside a search, one isLaneChangePathSafe call.
struct NeroCfLanesMemo
{
  struct Hash
  {
    size_t operator()(const std::array<uint64_t, 10> & k) const noexcept
    {
      uint64_t h = 1469598103934665603ULL;
      for (const auto x : k) h = (h ^ x) * 1099511628211ULL;
      return static_cast<size_t>(h ^ (h >> 29));
    }
  };
  uint64_t gen{0};
  const void * data[2]{nullptr, nullptr};
  size_t n[2]{0, 0};
  std::unordered_map<std::array<uint64_t, 10>, bool, Hash> m[2];
  // part (6): points known to lie inside one lanes polygon (adata, an) with their clearance: x, y, (clearance - margin)^2
  const void * adata{nullptr};
  size_t an{0};
  std::vector<std::array<double, 3>> anchors;
  void reset(const uint64_t g)
  {
    gen = g;
    for (int i = 0; i < 2; ++i) {
      data[i] = nullptr;
      n[i] = 0;
      m[i].clear();
    }
    adata = nullptr;
    an = 0;
    anchors.clear();
  }
};
NeroCfLanesMemo *& nero_cf_lanes_memo()
{
  static thread_local NeroCfLanesMemo * p = nullptr;
  return p;
}
struct NeroCfLanesScope
{
  NeroCfLanesMemo own;
  NeroCfLanesMemo * prev{nullptr};
  explicit NeroCfLanesScope(const bool on) : prev(nero_cf_lanes_memo())
  {
    if (!on) {
      nero_cf_lanes_memo() = nullptr;
    } else if (nero_wait_fast::mode() > 0 && nero_wait_fast::in_search()) {
      static thread_local NeroCfLanesMemo search;
      if (search.gen != nero_wait_fast::generation()) search.reset(nero_wait_fast::generation());
      nero_cf_lanes_memo() = &search;
    } else {
      nero_cf_lanes_memo() = &own;
    }
  }
  ~NeroCfLanesScope() { nero_cf_lanes_memo() = prev; }
};
// one polygon: !lanes.empty() && !boost::geometry::disjoint(p, lanes), shared when a memo is set and the polygon is a 5-point box
bool nero_cf_one_in_lanes(const autoware_utils::Polygon2d & p, const lanelet::BasicPolygon2d & lanes)
{
  if (lanes.empty()) return false;
  auto * memo = nero_coll_fast::part_lanes() ? nero_cf_lanes_memo() : nullptr;
  if (memo == nullptr) return !boost::geometry::disjoint(p, lanes);
  int slot = -1;
  for (int i = 0; i < 2 && slot < 0; ++i) {
    if (memo->data[i] == static_cast<const void *>(lanes.data()) && memo->n[i] == lanes.size()) slot = i;
  }
  for (int i = 0; i < 2 && slot < 0; ++i) {
    if (memo->data[i] == nullptr) {
      memo->data[i] = lanes.data();
      memo->n[i] = lanes.size();
      slot = i;
    }
  }
  auto & cs = nero_coll_fast::stats();
  ++cs.lanes_tests;
  if (slot < 0 || p.outer().size() != 5 || !p.inners().empty()) {
    ++cs.lanes_base;
    return !boost::geometry::disjoint(p, lanes);
  }
  auto & m = memo->m[slot];
  double v[10];
  for (size_t i = 0; i < 5; ++i) {
    v[2 * i] = p.outer()[i].x();
    v[2 * i + 1] = p.outer()[i].y();
  }
  std::array<uint64_t, 10> k{};
  std::memcpy(k.data(), v, sizeof(v));
  const auto it = m.find(k);
  if (it != m.end()) {
    ++cs.lanes_shared;
    if (nero_coll_fast::mode() == 2) {
      ++cs.lanes_checked;
      if ((!boost::geometry::disjoint(p, lanes)) != it->second) {
        ++cs.mm_lanes;
        RCLCPP_WARN(rclcpp::get_logger("lane_change"), "[NERO_LC_COLL_FAST] MISMATCH in-lanes: a shared answer is not the base's");
      }
    }
    return it->second;
  }
  const bool r = !boost::geometry::disjoint(p, lanes);
  m.emplace(k, r);
  return r;
}
bool nero_cf_in_lanes(const std::vector<autoware_utils::Polygon2d> & polys, const lanelet::BasicPolygon2d & lanes)
{
  NCF_SEG(6, "coll.in_lanes");
  if (nero_cf_lanes_memo() == nullptr || !nero_coll_fast::part_lanes() || lanes.empty() || polys.empty()) {
    return utils::lane_change::is_collided_polygons_in_lanelet(polys, lanes);
  }
  const auto one = [&](const autoware_utils::Polygon2d & p) { return nero_cf_one_in_lanes(p, lanes); };
  if (nero_coll_fast::mode() == 2) {  // the base decides
    const bool base = utils::lane_change::is_collided_polygons_in_lanelet(polys, lanes);
    const bool fast = std::any_of(polys.begin(), polys.end(), one);
    if (base != fast) {
      ++nero_coll_fast::stats().mm_lanes;
      RCLCPP_WARN(rclcpp::get_logger("lane_change"), "[NERO_LC_COLL_FAST] MISMATCH in-lanes: base %d fast %d (%zu polygons)",
        base ? 1 : 0, fast ? 1 : 0, polys.size());
    }
    return base;
  }
  return std::any_of(polys.begin(), polys.end(), one);
}

// ---- NERO_LC_COLL_FAST part (6): utils::isEgoWithinOriginalLane(lanes polygon, pose, parameters, 0.0), the R79 block's and the
// gap-ahead's "has ego's footprint left its lanes" test (one per predicted ego pose until the leave; ~10 per candidate) ----
// The base: to_footprint(pose) (5 points, the last = the first), then per point boost::geometry::distance(point, polygon) > 0 =
// out (the distance is 0 for a point the polygon covers; the lanes polygon has a few hundred edges). Here, in the same order:
// - a point that repeats an earlier point of the same footprint bit for bit: the same distance, which was not > 0;
// - a point within (clearance - 1 mm) of an ANCHOR: an earlier point for which the base's distance was 0 (covered) and whose
//   clearance from the polygon's boundary (every edge, the closing one too: lanelet polygons are open rings) was measured here.
//   The open disc of that radius around the anchor does not touch the boundary, so the point is in the anchor's region of the plane
//   (covered) and >= 1 mm from every edge: boost's covered_by is true for it and its distance is 0;
// - any other point: the base's call; a covered one becomes an anchor.
// Anchors live as the in-lanes answers do (one search or one isLaneChangePathSafe call) and for one polygon (address and size).
double nero_cf_clearance(const lanelet::BasicPolygon2d & lp, const double x, const double y)
{
  double best = std::numeric_limits<double>::max();
  const size_t n = lp.size();
  for (size_t i = 0; i < n; ++i) {
    const auto & a = lp[i];
    const auto & b = lp[i + 1 == n ? 0 : i + 1];
    const double ex = b.x() - a.x(), ey = b.y() - a.y();
    const double px = x - a.x(), py = y - a.y();
    const double l2 = ex * ex + ey * ey;
    double t = l2 > 0.0 ? (px * ex + py * ey) / l2 : 0.0;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    const double dx = px - t * ex, dy = py - t * ey;
    const double d2 = dx * dx + dy * dy;
    if (!(d2 >= best)) best = d2;  // a NaN makes the clearance NaN: no anchor
  }
  return std::sqrt(best);
}
template <typename Base>
bool nero_cf_within(
  const lanelet::BasicPolygon2d & lp, const geometry_msgs::msg::Pose & ps, const double base_link2front,
  const double base_link2rear, const double vehicle_width, const Base & base)
{
  const int cm = (nero_coll_fast::part_leave() && !nero_wait_fast::rss_force_base()) ? nero_coll_fast::mode() : 0;
  auto * memo = cm > 0 ? nero_cf_lanes_memo() : nullptr;
  if (memo == nullptr || lp.size() < 3) return base();
  if (memo->adata == nullptr) {
    memo->adata = lp.data();
    memo->an = lp.size();
  }
  if (memo->adata != static_cast<const void *>(lp.data()) || memo->an != lp.size()) return base();
  constexpr double margin = 1e-3;  // m
  auto & cs = nero_coll_fast::stats();
  ++cs.leave_calls;
  const auto vehicle_poly = autoware_utils::to_footprint(ps, base_link2front, base_link2rear, vehicle_width);
  const auto & pts = vehicle_poly.outer();
  bool within = true;
  for (size_t i = 0; i < pts.size(); ++i) {
    const auto & p = pts[i];
    ++cs.leave_points;
    bool repeat = false;
    for (size_t k = 0; k < i && !repeat; ++k) {
      const double u[2] = {p.x(), p.y()}, w[2] = {pts[k].x(), pts[k].y()};
      repeat = std::memcmp(u, w, sizeof(u)) == 0;
    }
    if (repeat) {
      ++cs.leave_repeat;
      continue;
    }
    bool inside = false;
    for (const auto & a : memo->anchors) {
      const double dx = p.x() - a[0], dy = p.y() - a[1];
      if (dx * dx + dy * dy < a[2]) {
        inside = true;
        break;
      }
    }
    if (inside) {
      ++cs.leave_anchor;
      if (cm == 2) {
        ++cs.leave_checked;
        if (boost::geometry::distance(p, lp) > 0.0) {
          ++cs.mm_leave;
          RCLCPP_WARN(rclcpp::get_logger("lane_change"), "[NERO_LC_COLL_FAST] MISMATCH lane-leave: a point inside an anchor is out");
        }
      }
      continue;
    }
    const auto dist = boost::geometry::distance(p, lp);
    if (dist > 0.0) {  // the base: dist > std::max(outer_margin, 0.0) with outer_margin 0.0
      within = false;
      break;
    }
    if (memo->anchors.size() < 256) {
      const double c = nero_cf_clearance(lp, p.x(), p.y());
      if (c > 2.0 * margin) {
        memo->anchors.push_back({p.x(), p.y(), (c - margin) * (c - margin)});
        ++cs.leave_anchors;
      }
    }
  }
  if (cm == 2) {  // the base decides
    const bool b = base();
    ++cs.leave_checked;
    if (b != within) {
      ++cs.mm_leave;
      RCLCPP_WARN(rclcpp::get_logger("lane_change"), "[NERO_LC_COLL_FAST] MISMATCH lane-leave: base %d fast %d", b ? 1 : 0,
        within ? 1 : 0);
    }
    return b;
  }
  return within;
}

// ---- NERO_LC_COLL_FAST part (5): autoware_utils::to_hex_string(uuid) (a std::stringstream per call, ~1 us) kept per uuid ----
// isLaneChangePathSafe's R79 / gap-ahead blocks key their per-car histories and log throttles by the hex string: about four
// conversions per target-lane car and candidate. The string of a uuid never changes: kept by the uuid's 16 bytes.
std::string nero_cf_hex(const unique_identifier_msgs::msg::UUID & id)
{
  const int cm = (nero_coll_fast::part_hex() && !nero_wait_fast::rss_force_base()) ? nero_coll_fast::mode() : 0;
  if (cm == 0) return autoware_utils::to_hex_string(id);
  struct Hash
  {
    size_t operator()(const std::array<uint64_t, 2> & k) const noexcept
    {
      uint64_t h = (k[0] ^ 1469598103934665603ULL) * 1099511628211ULL;
      h = (h ^ k[1]) * 1099511628211ULL;
      return static_cast<size_t>(h ^ (h >> 29));
    }
  };
  static thread_local std::unordered_map<std::array<uint64_t, 2>, std::string, Hash> m;
  std::array<uint64_t, 2> k{};
  std::memcpy(k.data(), id.uuid.data(), 16);
  auto & cs = nero_coll_fast::stats();
  ++cs.hex_calls;
  auto it = m.find(k);
  if (it == m.end()) {
    if (m.size() > 4000) m.clear();
    it = m.emplace(k, autoware_utils::to_hex_string(id)).first;
    if (cm != 2) return it->second;
  } else {
    ++cs.hex_shared;
  }
  if (cm == 2) {  // the base decides
    auto base = autoware_utils::to_hex_string(id);
    ++cs.hex_checked;
    if (base != it->second) ++cs.mm_hex;
    return base;
  }
  return it->second;
}

// the call is_colliding makes: the common function (unset / another policy / the base body of NERO_LC_WAIT_FAST's check) or the port
std::vector<autoware_utils::Polygon2d> nero_collided_polygons(
  const PathWithLaneId & planned_path, const std::vector<PoseWithVelocityStamped> & predicted_ego_path,
  const ExtendedPredictedObject & target_object, const utils::path_safety_checker::PredictedPathWithPolygon & target_object_path,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info, const utils::path_safety_checker::RSSparams & rss_parameters,
  double hysteresis_factor, const double max_velocity_limit, const double yaw_difference_th,
  utils::path_safety_checker::CollisionCheckDebug & debug)
{
  const int m = nero_rss_fast_mode();
  if (m <= 0 || rss_parameters.extended_polygon_policy != "rectangle" || nero_wait_fast::rss_force_base()) {
    return utils::path_safety_checker::get_collided_polygons(
      planned_path, predicted_ego_path, target_object, target_object_path, vehicle_info, rss_parameters, hysteresis_factor,
      max_velocity_limit, yaw_difference_th, debug);
  }
  if (m == 2) {
    auto dbg_base = debug;
    const auto base = utils::path_safety_checker::get_collided_polygons(
      planned_path, predicted_ego_path, target_object, target_object_path, vehicle_info, rss_parameters, hysteresis_factor,
      max_velocity_limit, yaw_difference_th, dbg_base);
    auto fast = nero_get_collided_polygons_fast(
      predicted_ego_path, target_object, target_object_path, vehicle_info, rss_parameters, hysteresis_factor, max_velocity_limit,
      yaw_difference_th, debug);
    auto & st = nero_rss_fast_stats();
    ++st.checked;
    if (!nero_same_polys(base, fast) || !nero_same_debug(dbg_base, debug)) {
      ++st.mismatch;
      RCLCPP_WARN(
        rclcpp::get_logger("lane_change"), "[NERO_LC_RSS_FAST] check mismatch: base %zu polygons (%s), fast %zu (%s)", base.size(),
        dbg_base.unsafe_reason.c_str(), fast.size(), debug.unsafe_reason.c_str());
    }
    nero_rss_fast_maybe_print();
    debug = std::move(dbg_base);
    return base;
  }
  auto r = nero_get_collided_polygons_fast(
    predicted_ego_path, target_object, target_object_path, vehicle_info, rss_parameters, hysteresis_factor, max_velocity_limit,
    yaw_difference_th, debug);
  nero_rss_fast_maybe_print();
  return r;
}
}  // namespace

PathSafetyStatus NormalLaneChange::isLaneChangePathSafe(
  const LaneChangePath & lane_change_path,
  const std::vector<std::vector<PoseWithVelocityStamped>> & ego_predicted_paths,
  const lane_change::TargetObjects & collision_check_objects,
  const utils::path_safety_checker::RSSparams & rss_params,
  CollisionCheckDebugMap & debug_data, const bool is_approved,
  const std::vector<std::vector<PoseWithVelocityStamped>> * r79_ego_predicted_paths) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  constexpr auto is_safe = true;
  constexpr auto is_object_behind_ego = true;
  // NERO_LC_WAIT_FAST (nero_wait_fast.hpp): the object lists read in place (the base deep-copies the trailing and leading objects, the
  // R79-kept ones and the gap-ahead's per-path sets every call), and this call's is_colliding results shared (the gap-ahead's
  // per-path pass and NERO_LC_FIX_11342's pass ask the same object on the same prediction twice). Check mode: the base body first on a
  // copy of the debug map, then the fast body, compared (verdict, every debug entry); the base's result is the one used.
  const int nero_wf = nero_wait_fast::mode();
  if (nero_wf == 2 && !nero_wait_fast::rss_inner()) {
    nero_wait_fast::rss_inner() = true;
    auto dd_base = debug_data;
    nero_wait_fast::rss_force_base() = true;
    const auto r_base = isLaneChangePathSafe(
      lane_change_path, ego_predicted_paths, collision_check_objects, rss_params, dd_base, is_approved, r79_ego_predicted_paths);
    nero_wait_fast::rss_force_base() = false;
    auto dd_fast = debug_data;
    const auto r_fast = isLaneChangePathSafe(
      lane_change_path, ego_predicted_paths, collision_check_objects, rss_params, dd_fast, is_approved, r79_ego_predicted_paths);
    nero_wait_fast::rss_inner() = false;
    auto & rs = nero_wait_fast::rss_stats();
    ++rs.calls;
    bool same = r_base.is_safe == r_fast.is_safe && r_base.is_trailing_object == r_fast.is_trailing_object &&
                dd_base.size() == dd_fast.size();
    for (const auto & [k, b] : dd_base) {
      if (!same) break;
      const auto it = dd_fast.find(k);
      if (it == dd_fast.end()) { same = false; break; }
      const auto & f = it->second;
      const double u[6] = {b.rss_longitudinal, b.inter_vehicle_distance, b.expected_ego_pose.position.x,
                           b.expected_ego_pose.position.y, b.expected_obj_pose.position.x, b.expected_obj_pose.position.y};
      const double w[6] = {f.rss_longitudinal, f.inter_vehicle_distance, f.expected_ego_pose.position.x,
                           f.expected_ego_pose.position.y, f.expected_obj_pose.position.x, f.expected_obj_pose.position.y};
      same = b.is_safe == f.is_safe && b.is_front == f.is_front && b.unsafe_reason == f.unsafe_reason &&
             std::memcmp(u, w, sizeof(u)) == 0 && b.ego_predicted_path.size() == f.ego_predicted_path.size() &&
             b.obj_predicted_path.size() == f.obj_predicted_path.size();
    }
    if (!same) {
      ++rs.mismatch;
      RCLCPP_WARN(logger_, "[NERO_LC_WAIT_FAST] RSS mismatch: base safe %d trailing %d (%zu entries), fast safe %d trailing %d (%zu)",
        r_base.is_safe ? 1 : 0, r_base.is_trailing_object ? 1 : 0, dd_base.size(), r_fast.is_safe ? 1 : 0,
        r_fast.is_trailing_object ? 1 : 0, dd_fast.size());
    }
    nero_wait_fast::maybe_print();
    debug_data = std::move(dd_base);
    return r_base;
  }
  const bool nero_fast = nero_wf > 0 && !nero_wait_fast::rss_force_base();
  NeroCollMemoScope nero_memo_scope(nero_fast);
  // NERO_LC_RSS_FAST (#13059): the ego footprint per (prediction, time) shared by every object checked in this call
  NeroEgoInterpScope nero_ei_scope_guard(
    ego_predicted_paths, r79_ego_predicted_paths, nero_rss_fast_mode() > 0 && !nero_wait_fast::rss_force_base());
  // NERO_LC_COLL_FAST (2): the collided-polygon-in-lanes answers shared (one search / this call); never in the base body of a check
  NeroCfLanesScope nero_cf_lanes_scope(
    (nero_coll_fast::part_lanes() || nero_coll_fast::part_leave()) && !nero_wait_fast::rss_force_base());
  if (nero_coll_fast::mode() > 0) nero_coll_fast::maybe_print();
  NCF_SEG(20, "is.body");
  const auto nero_deref = [](const auto & e) -> const ExtendedPredictedObject & {
    if constexpr (std::is_pointer_v<std::decay_t<decltype(e)>>) {
      return *e;
    } else {
      return e;
    }
  };

  const auto is_check_prepare_phase = check_prepare_phase();
  // NERO_LC_FIX_11360=1: port of upstream #11360: the approved path checks stopped objects with the RSS it is given
  // (rss_params_for_abort, or the NERO hold's rss_params), not rss_params_for_parked. Unset = the car.
  const bool use_parked_rss = !(is_approved && utils::lane_change::nero_lc_fix_11360());

  const auto all_paths_collide = [&](const auto & objects) {
    const auto stopped_obj_vel_th = lane_change_parameters_->safety.th_stopped_object_velocity;
    return ranges::all_of(ego_predicted_paths, [&](const auto & ego_predicted_path) {
      const auto check_for_collision = [&](const auto & object) {
        const auto selected_rss_param =
          (use_parked_rss && object.initial_twist.linear.x <= stopped_obj_vel_th)
            ? lane_change_parameters_->safety.rss_params_for_parked
            : rss_params;
        return is_colliding(
          lane_change_path, object, ego_predicted_path, selected_rss_param, is_check_prepare_phase,
          debug_data);
      };
      return ranges::any_of(objects, check_for_collision);
    });
  };

  // NERO_LC_R79_REAR=<a>,<t_react>,<t_gap> (mainlane 2026-11-11): a moving vehicle fully BEHIND the robot in the target lane is
  // safe when, for every predicted step of the robot's change from the start of its lane changing on, the gap from the robot's
  // rear to its front (it at constant speed) is at least UN R79 5.6.4.7's S_critical = dv t_react + dv^2 / (2 a) + v_ego t_gap
  // (dv = v_rear - v_ego > 0): it can keep a t_gap gap behind the robot by braking <= a after t_react. The car's RSS (rear
  // reaction 1.5 + 0.8 s, 1.5 m/s2) refused 15-28 m gaps behind 8-9 m/s cars to a robot launching from a crawl: 11-08 17:26 at
  // 93795 the robot waited ~50 s (logsim l2d_1726). a = 2.5 m/s2 = MEASURE's bar for a target-lane car's braking. Any other
  // object, and a rear car that fails it, is checked by the RSS as before. Unset = the car.
  static const std::array<double, 4> nero_r79 = [] {
    std::array<double, 4> p{-1.0, 0.4, 1.0, 0.0};
    if (const char * e = std::getenv("NERO_LC_R79_REAR")) {
      std::sscanf(e, "%lf,%lf,%lf,%lf", &p[0], &p[1], &p[2], &p[3]);
    }
    return p;
  }();
  // NERO_LC_R79_REAR 4th field = 1 (mainlane-4 2026-11-11, Fable research/r79 "A"; Ahmed 13:05 "there are no indicators on the car
  // yet"): S_crit is judged at the predicted moment the robot's FOOTPRINT FIRST LEAVES ITS LANE (the first pose of its predicted
  // path not within the current lanes), the rear car carried at its measured speed until then: with no indicator nothing tells
  // the driver behind before the body is over the line, so his reaction (t_react, a) is counted from there. 0 / absent = from the
  // start of the lane changing phase (the 1st version: it nosed the robot out in front of a driver who did not brake, D1108).
  // NERO_LC_R79_YIELD=<hold_closing>,<hold_s>,<slowed>,<slowed_s>,<min_gap> (mainlane 2026-11-11, Ahmed ~09:5x: "it should know if a car
  // is letting it by or not"): a rear car is LETTING THE ROBOT IN when its own MEASURED motion shows a hold: the gap from the robot's
  // rear to its front has not shrunk faster than <hold_closing> m/s over the last <hold_s>, its speed dropped >= <slowed> m/s within
  // the last <slowed_s>, and the gap is >= <min_gap> m. Then S_crit is judged on the gap NOW (no projection of its earlier speed
  // over the prepare time). Field (Fable helper, research/rightchange: 156 episodes of a moving car behind in the next lane, 10 Hz):
  // 0.3,1.0,1.0,4.0,3.0 fires on the real yields (818488 2.5 s before the field robot moved, 584c04) and never on a car that then
  // passed; braking alone must never count (half of the braking cars pass anyway). A car speeding up >= 0.5 m/s2 over 1 s is
  // taken at its speed after the reaction time. Nothing from a prediction or a blinker; no history yet = as R79 above.
  // mainlane-4: its own gate (it works without NERO_LC_R79_REAR: then only measured holders leave the check, a 2.5 / t_gap 1.0), and
  // a car once accepted as holding STAYS accepted while it keeps holding (gap not shrinking faster than <hold_closing>, >= <min_gap>,
  // >= S_crit on the gap now) after its slowing has left the <slowed_s> window (sim K1103 y: the yielder stood 4 s and the robot
  // launching in front of him was stopped); revoked the cycle it closes in.
  static const std::array<double, 5> nero_yield = [] {
    std::array<double, 5> p{-1.0, 1.0, 1.0, 4.0, 3.0};
    if (const char * e = std::getenv("NERO_LC_R79_YIELD")) {
      std::sscanf(e, "%lf,%lf,%lf,%lf,%lf", &p[0], &p[1], &p[2], &p[3], &p[4]);
    }
    return p;
  }();
  // NERO_LC_R79_SHIELD=<lateral m> (mainlane-4 2026-11-11): a car behind in the target lane that is directly behind ANOTHER car of
  // the target lane (centres within <lateral m> across its heading, both four-wheeled) which stands or holds for the robot, cannot
  // reach the robot's gap before that car moves; it is left out of the check (the car in front of it is checked as before). Sim
  // K1103 y (13:15): E held 3.4 m behind, F stood behind E, G came up behind F at 7 m/s -> the strict check carried G at constant
  // speed through F and E and stopped the robot's launch in front of E twice; the yield was wasted (104 s). Unset = off.
  static const double nero_shield = [] {
    const char * e = std::getenv("NERO_LC_R79_SHIELD");
    return e ? std::atof(e) : -1.0;
  }();
  // NERO_LC_FIX_11360: the R79 block below judges on the ego predictions it always had (the approved path's sampled
  // ones), also when the switch gives the RSS check the clipped prediction: r79_ego_predicted_paths. Unset = the same.
  const auto & r79_ego_paths =
    r79_ego_predicted_paths != nullptr ? *r79_ego_predicted_paths : ego_predicted_paths;
  // NERO_LC_LEAVE_SHARE=1 (lcjitter 2026-11-28, LCWAITCOST2-1127): the R79 block and the gap-ahead each scan the ego predictions
  // pose by pose for the first footprint not within the current lanes (utils::isEgoWithinOriginalLane: footprint corners vs the
  // combined lane polygon), the same test on the same poses, the same lanes polygon and margin: answered once per bit-identical pose
  // within one candidate search (the candidates of a prepare metric share their prepare poses) or one call. 2 = check (every shared answer recomputed and compared). Unset = the base.
  static const int nero_leave_share = [] {
    const char * e = std::getenv("NERO_LC_LEAVE_SHARE");
    const int m = e != nullptr ? std::atoi(e) : 0;
    if (m > 0) {
      RCLCPP_INFO(rclcpp::get_logger("lane_change"), "[NERO_LC_LEAVE_SHARE] %d: the lane-leave test shared by R79 and the gap-ahead%s", m,
        m == 2 ? " (check)" : "");
    }
    return m;
  }();
  struct NeroLeaveStats
  {
    uint64_t calls{0}, shared{0}, checked{0}, mismatch{0};
    std::chrono::steady_clock::time_point last{};
  };
  static NeroLeaveStats nero_ls;
  // the memo lives for one candidate search (NERO_LC_WAIT_FAST's search generation: the candidates of one prepare metric repeat the
  // same prepare poses) or, outside a search (an approved path's check), for this call; it holds answers for one polygon
  struct NeroKeyHash
  {
    size_t operator()(const std::array<uint64_t, 4> & k) const noexcept
    {
      uint64_t h = 1469598103934665603ULL;
      for (const auto x : k) h = (h ^ x) * 1099511628211ULL;
      return static_cast<size_t>(h ^ (h >> 29));
    }
  };
  struct NeroWithinMemo
  {
    uint64_t gen{0};
    const void * poly{nullptr};
    std::unordered_map<std::array<uint64_t, 4>, bool, NeroKeyHash> m;  // no allocation per lookup
  };
  static thread_local NeroWithinMemo nero_wm_search;
  NeroWithinMemo nero_wm_call;
  // NERO_LC_COLL_FAST (6): the test itself (unset: the common function)
  const auto nero_within_base = [&](const lanelet::BasicPolygon2d & lp, const geometry_msgs::msg::Pose & ps) -> bool {
    const auto & prm = planner_data_->parameters;
    return nero_cf_within(lp, ps, prm.base_link2front, prm.base_link2rear, prm.vehicle_width, [&] {
      return utils::isEgoWithinOriginalLane(lp, ps, prm, 0.0);
    });
  };
  const auto nero_within = [&](const lanelet::BasicPolygon2d & lp, const geometry_msgs::msg::Pose & ps) -> bool {
    if (nero_leave_share <= 0 || nero_wait_fast::rss_force_base() || ps.orientation.x != 0.0 || ps.orientation.y != 0.0) {
      return nero_within_base(lp, ps);
    }
    NeroWithinMemo * wm = &nero_wm_call;
    if (nero_wait_fast::mode() > 0 && nero_wait_fast::in_search()) {
      wm = &nero_wm_search;
      if (wm->gen != nero_wait_fast::generation()) {
        wm->gen = nero_wait_fast::generation();
        wm->poly = nullptr;
        wm->m.clear();
      }
    }
    if (wm->poly == nullptr) wm->poly = &lp;
    if (wm->poly != &lp) return nero_within_base(lp, ps);
    const double kv[4] = {ps.position.x, ps.position.y, ps.orientation.z, ps.orientation.w};
    std::array<uint64_t, 4> k{};
    std::memcpy(k.data(), kv, sizeof(kv));
    ++nero_ls.calls;
    const auto it = wm->m.find(k);
    if (it != wm->m.end()) {
      ++nero_ls.shared;
      if (nero_leave_share == 2) {
        ++nero_ls.checked;
        if (nero_within_base(lp, ps) != it->second) ++nero_ls.mismatch;
      }
      return it->second;
    }
    const bool r = nero_within_base(lp, ps);
    wm->m.emplace(k, r);
    const auto now = std::chrono::steady_clock::now();
    if (now - nero_ls.last > std::chrono::seconds(10)) {
      nero_ls.last = now;
      RCLCPP_INFO(logger_, "[NERO_LC_LEAVE_SHARE] lane-leave tests %lu, shared %lu, checked %lu, mismatches %lu",
        static_cast<unsigned long>(nero_ls.calls), static_cast<unsigned long>(nero_ls.shared),
        static_cast<unsigned long>(nero_ls.checked), static_cast<unsigned long>(nero_ls.mismatch));
    }
    return r;
  };
  // NERO_LC_WAIT_FAST: the trailing objects in place; a copy only of the ones R79 keeps when it removes any (base: copied here)
  std::vector<ExtendedPredictedObject> nero_tr_own;
  const std::vector<ExtendedPredictedObject> * nero_tr = &collision_check_objects.trailing;
  if (!nero_fast) {
    nero_tr_own = collision_check_objects.trailing;
    nero_tr = &nero_tr_own;
  }
  // NERO_LC_GAP_AHEAD (v5): the R79 and gap-ahead filters judged per ego predicted path (filled in the R79 block when it runs)
  static const bool nero_ga_pp_on = [] {
    const char * e = std::getenv("NERO_LC_GAP_AHEAD");
    return e != nullptr && std::atof(e) > 0.0;
  }();
  std::vector<ExtendedPredictedObject> ga_trailing_all;
  const std::vector<ExtendedPredictedObject> * nero_ga_all = &ga_trailing_all;  // NERO_LC_WAIT_FAST: the list before R79, in place
  std::vector<std::vector<char>> r79_pp;
  if (
    (nero_r79[0] > 0.0 || nero_yield[0] > 0.0) && !(*nero_tr).empty() &&
    !r79_ego_paths.empty()) {
    NCF_SEG(21, "is.r79");
    const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
    const double t_lc = lane_change_path.info.duration.prepare;
    const double stopped_th = lane_change_parameters_->safety.th_stopped_object_velocity;
    const double a_r79 = nero_r79[0] > 0.0 ? nero_r79[0] : 2.5;
    const double tgap_r79 = nero_r79[0] > 0.0 ? nero_r79[2] : 1.0;
    auto & nero_hist = nero_r79_hist();  // (file scope since lc2check: NERO_LC_APPROVE_CHECK's preview reads it; same contents)
    const double now_s = nero_tail_now(clock_);  // NERO_LC_TAIL_LAZY check mode: one reading per candidate pair; else the clock
    if (nero_hist.size() > 200) {  // forget cars not seen for 10 s
      for (auto it = nero_hist.begin(); it != nero_hist.end();) {
        it = (it->second.h.empty() || now_s - it->second.h.back()[0] > 10.0) ? nero_hist.erase(it) : std::next(it);
      }
    }
    // A (4th field 1): per ego predicted path, the first pose whose footprint is not within the current lanes: its time, the arc
    // length driven to it (forward progress only: an approved frenet path restarts its lane-changing poses at its own start) and the
    // robot's speed there. Not found within the path = the car cannot be judged by R79 (left to the RSS).
    struct NeroLeave
    {
      bool found{false};
      double t{0.0}, s{0.0}, v{0.0};
    };
    std::vector<NeroLeave> leaves;
    if (nero_r79[0] > 0.0 && nero_r79[3] > 0.5) {
      NCF_SEG(24, "is.r79.leave");
      const auto & lane_poly = common_data_ptr_->lanes_polygon_ptr->current;
      const auto & ego_pose = getEgoPose();
      const double c = std::cos(tf2::getYaw(ego_pose.orientation)), sn = std::sin(tf2::getYaw(ego_pose.orientation));
      for (const auto & path : r79_ego_paths) {
        NeroLeave lv;
        double s_e = 0.0, lon_max = -1e9;
        const geometry_msgs::msg::Pose * prev = nullptr;
        for (const auto & p : path) {
          const double lon = (p.pose.position.x - ego_pose.position.x) * c + (p.pose.position.y - ego_pose.position.y) * sn;
          if (lon < lon_max - 0.05) continue;  // a pose behind the furthest one taken (frenet restart)
          lon_max = std::max(lon_max, lon);
          if (prev != nullptr) s_e += autoware_utils::calc_distance2d(*prev, p.pose);
          prev = &p.pose;
          if (lane_poly.empty() || !nero_within(lane_poly, p.pose)) {
            lv = {true, std::max(0.0, static_cast<double>(p.time)), s_e, std::max(0.0, static_cast<double>(p.velocity))};
            break;
          }
        }
        leaves.push_back(lv);
      }
    }
    const auto obj_front_of = [&](const ExtendedPredictedObject & o) {
      return o.dist_from_ego + 0.5 * o.shape.dimensions.x;  // along the current lanes, ego base_link = 0
    };
    // the measured hold test (and its latch); updates the car's history once per call
    // (called for every vehicle behind, standing ones too, so a holder's history has no hole when it stops and creeps on)
    const auto measured_hold = [&](const ExtendedPredictedObject & o, const double v_r) {
      if (nero_yield[0] <= 0.0) return false;
      const std::string uid = nero_cf_hex(o.uuid);
      auto & st = nero_hist[uid];
      auto & hh = st.h;
      // mainlane-4 (Fable review 14:04): a car standing <= th_stopped_object_velocity is not in the target-lane trailing list at all,
      // so a stand shows only as a HOLE in its history. A latch never survives a hole, and a car that comes (back) at a crawl stood:
      // it is starting off (its history restarts, the restart time is kept for the A test below).
      if (hh.empty() ? v_r < stopped_th + 0.5 : now_s - hh.back()[0] > 0.5) {
        st.held = false;
        if (v_r < stopped_th + 0.5) {
          st.restart = now_s;
          hh.clear();
        }
      }
      const double gap_now = -vi.rear_overhang_m - obj_front_of(o);
      if (hh.empty() || now_s - hh.back()[0] >= 0.09) hh.push_back({now_s, v_r, gap_now});
      const double keep = std::max(nero_yield[1], nero_yield[3]) + 0.5;
      while (!hh.empty() && now_s - hh.front()[0] > keep) hh.pop_front();
      // the samples nearest to now - hold_s and the speed maximum within slowed_s
      const std::array<double, 3> * h_hold = nullptr;
      double v_max = v_r;
      for (const auto & e : hh) {
        if (now_s - e[0] <= nero_yield[3] + 1e-3) v_max = std::max(v_max, e[1]);
        if (now_s - e[0] >= nero_yield[1] - 0.05 && (h_hold == nullptr || e[0] > (*h_hold)[0])) h_hold = &e;
      }
      if (h_hold == nullptr) return false;  // too young a history (the latch is kept for the next cycle)
      const double dt = now_s - (*h_hold)[0];
      const double closing = ((*h_hold)[2] - gap_now) / dt;  // > 0: the gap shrinks
      const double v_e0 = std::max(0.0, getEgoVelocity());
      const double dv0 = std::max(v_r - v_e0, 0.0);
      const double s_now = dv0 * dv0 / (2.0 * a_r79) + v_e0 * tgap_r79;
      const bool holding_now = closing <= nero_yield[0] && gap_now >= nero_yield[4] && gap_now >= s_now;
      const bool new_hold = holding_now && v_max - v_r >= nero_yield[2];
      const bool kept = holding_now && st.held;
      if ((new_hold || kept) && nero_rear_accel_of(uid) > 0.0) {  // NERO_LC_REAR_ACCEL: a car speeding up is not holding
        if (nero_lc_debug_every("r79_ra_hold_" + uid.substr(0, 6), 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_REAR_ACCEL] %s is no holder: speeding up %.2f m/s2 (closing %.2f m/s over %.1f s, slowed %.1f m/s, gap %.1f m)",
            uid.substr(0, 6).c_str(), nero_rear_accel_of(uid), closing, dt, v_max - v_r, gap_now);
        }
        st.held = false;
        return false;
      }
      if (new_hold || kept) {
        if (nero_lc_debug_every("r79_hold_" + uid.substr(0, 6), 1000)) {
          RCLCPP_INFO(
            logger_,
            "[NERO_LC_R79] %s %s for the robot: closing %.2f m/s over %.1f s, slowed %.1f m/s, gap %.1f m (S_crit now %.1f)",
            uid.substr(0, 6).c_str(), new_hold ? "holds" : "still holds", closing, dt, v_max - v_r, gap_now, s_now);
        }
        st.held = true;
        return true;
      }
      if (st.held && nero_lc_debug_every("r79_rev_" + uid.substr(0, 6), 1000)) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_R79] %s no longer holds: closing %.2f m/s, gap %.1f m (S_crit now %.1f)",
          uid.substr(0, 6).c_str(), closing, gap_now, s_now);
      }
      st.held = false;
      return false;
    };
    // standing or holding four-wheelers behind the robot in the target lane (the shield)
    const auto four_wheeler = [](const ExtendedPredictedObject & o) {
      using L = autoware_perception_msgs::msg::ObjectClassification;
      const auto lb = o.classification.label;
      return lb == L::CAR || lb == L::TRUCK || lb == L::BUS || lb == L::TRAILER;
    };
    std::vector<const ExtendedPredictedObject *> blockers;
    std::unordered_map<const ExtendedPredictedObject *, bool> held_now;
    for (const auto & o : (*nero_tr)) {
      NCF_SEG(25, "is.r79.hold");
      const double v_r = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
      const bool behind = obj_front_of(o) <= -vi.rear_overhang_m;
      const bool hold = behind && utils::path_safety_checker::filter::is_vehicle(o.classification) &&
                        measured_hold(o, v_r) && v_r > stopped_th;
      held_now[&o] = hold;
      if (nero_shield > 0.0 && behind && four_wheeler(o) && (v_r <= stopped_th || hold)) blockers.push_back(&o);
    }
    // NERO_LC_QUEUE: the queue's follower F, holding (left out of these lists by the queue check), shields the cars behind it
    if (nero_queue_on() && nero_queue_shield != nullptr && nero_shield > 0.0 && four_wheeler(*nero_queue_shield)) {
      blockers.push_back(nero_queue_shield);
      held_now[nero_queue_shield] = true;
    }
    const auto shielded = [&](const ExtendedPredictedObject & o) -> const ExtendedPredictedObject * {
      if (nero_shield <= 0.0 || !four_wheeler(o)) return nullptr;
      const double yaw = tf2::getYaw(o.initial_pose.orientation);
      for (const auto * b : blockers) {
        if (b == &o) continue;
        const double b_rear = b->dist_from_ego - 0.5 * b->shape.dimensions.x;
        if (b_rear < obj_front_of(o) || b_rear - obj_front_of(o) > 20.0) continue;  // not in front of it / too far for its line
        const double dx = b->initial_pose.position.x - o.initial_pose.position.x;
        const double dy = b->initial_pose.position.y - o.initial_pose.position.y;
        const double yaw_b = tf2::getYaw(b->initial_pose.orientation);
        if (
          std::abs(-dx * std::sin(yaw) + dy * std::cos(yaw)) <= nero_shield &&
          std::abs(-dx * std::sin(yaw_b) + dy * std::cos(yaw_b)) <= nero_shield) {
          return b;  // on its line by both headings, within 20 m (Fable review 14:04: at 30 m a 2 deg yaw error is 1 m)
        }
      }
      return nullptr;
    };
    const auto r79_safe = [&](const ExtendedPredictedObject & o, const int only = -1) {
      NCF_SEG(26, "is.r79.safe");
      // gapahead_1112u (Fable review C1): a per-path verdict for a path R79 has no prediction of is "not cleared" (fail closed); today
      // r79_ego_paths and ego_predicted_paths always hold the same number of samples, so this never acts
      if (only >= 0 && static_cast<size_t>(only) >= r79_ego_paths.size()) return false;
      double v_r = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
      if (v_r <= stopped_th || !utils::path_safety_checker::filter::is_vehicle(o.classification)) return false;
      const double obj_front = obj_front_of(o);
      if (obj_front > -vi.rear_overhang_m) return false;  // not fully behind the robot
      if (nero_rear_accel_of(nero_cf_hex(o.uuid)) > 0.0) {  // NERO_LC_REAR_ACCEL: speeding up: left to the RSS (its prediction too)
        if (nero_lc_debug_every("r79_rear_accel", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_REAR_ACCEL] %s speeds up behind (%.2f m/s2): not let out by R79, left to the RSS",
            nero_cf_hex(o.uuid).substr(0, 6).c_str(), nero_rear_accel_of(nero_cf_hex(o.uuid)));
        }
        return false;
      }
      if (held_now[&o]) return true;                      // measured hold, judged on the gap now (above)
      if (const auto * b = shielded(o)) {
        if (nero_lc_debug_every("r79_shield", 1000)) {
          RCLCPP_INFO(
            logger_, "[NERO_LC_R79] %s is behind %s (%s) in the target lane: shielded",
            nero_cf_hex(o.uuid).substr(0, 6).c_str(),
            nero_cf_hex(b->uuid).substr(0, 6).c_str(),
            held_now[b] ? "holding" : "standing");
        }
        return true;
      }
      if (nero_r79[0] <= 0.0) return false;  // NERO_LC_R79_YIELD alone: only measured holders leave the check
      const double t_react = nero_r79[1];
      if (nero_yield[0] > 0.0) {  // the speed-up correction of the hold test's history (no new sample)
        const auto it = nero_hist.find(nero_cf_hex(o.uuid));
        // a car that STOOD within the last <slowed_s> and moves now is starting off: his speed by the time the robot is at the
        // line is unknown, so he is never let out by the constant-speed test (sim D1108 y, mlfix7: the yielder standing 2.95 m
        // behind drove off as the robot launched; judged at his first 1-2 m/s he passed S_crit and the strict hold came ~3 s
        // late, the robot 0.6 m out of its lane). The stand is the hole / crawl start marked in measured_hold.
        if (it != nero_hist.end() && now_s - it->second.restart <= nero_yield[3]) {
          if (nero_lc_debug_every("r79_start", 1000)) {
            RCLCPP_INFO(
              logger_, "[NERO_LC_R79] %s starts off behind (%.1f m/s, %.1f s after its stand): left to the RSS",
              nero_cf_hex(o.uuid).substr(0, 6).c_str(), v_r, now_s - it->second.restart);
          }
          return false;
        }
        if (it != nero_hist.end() && it->second.h.size() >= 2) {
          const auto & hh = it->second.h;
          for (auto e = hh.rbegin(); e != hh.rend(); ++e) {  // the newest sample at least hold_s old
            const double dt = now_s - (*e)[0];
            if (dt >= nero_yield[1] - 0.05 && dt > 0.0) {
              const double acc = (v_r - (*e)[1]) / dt;
              if (acc >= 0.5) v_r += acc * t_react;  // measured: speeding up; its speed after the reaction time
              break;
            }
          }
        }
      }
      if (!leaves.empty()) {  // A: at the moment the robot's footprint leaves its lane
        for (size_t k = 0; k < leaves.size(); ++k) {
          if (only >= 0 && static_cast<int>(k) != only) continue;  // NERO_LC_GAP_AHEAD: judged per ego predicted path
          const auto & lv = leaves[k];
          if (!lv.found) return false;
          const double gap = (lv.s - vi.rear_overhang_m) - (obj_front + v_r * lv.t);
          const double dv = std::max(v_r - lv.v, 0.0);
          // NERO_LC_GAP_AHEAD (v10): while CHOOSING a change, 1 s of closing more (the robot launches later than its prediction:
          // lc05cz pass approved from a stand on a knife edge, the car behind closed in, hold + ABORT 5 s); kept with the bare value
          const bool nero_release = nero_approved_pred_fix() && &lane_change_path == &status_.lane_change_path &&
                                    getEgoVelocity() < 0.5;  // NERO_LC_APPROVED_PRED_FIX: the launch comes ~0.8 s after the release
          const double s_crit = dv * t_react + dv * dv / (2.0 * nero_r79[0]) + lv.v * nero_r79[2] +
                                ((nero_ga_pp_on && (&lane_change_path != &status_.lane_change_path || nero_release)) ? dv * 1.0 : 0.0);
          if (gap < s_crit) return false;
        }
        return true;
      }
      // S_critical at the moment the robot starts to move into the target lane (UN R79: "shall not start a lane change if ...");
      // it already contains the rear car's closing and braking, so it is not re-applied to every later step at constant speed
      // (that refused a yielding car 10 m back at +0.8 m/s: sim r45)
      for (size_t k = 0; k < r79_ego_paths.size(); ++k) {
        if (only >= 0 && static_cast<int>(k) != only) continue;  // NERO_LC_GAP_AHEAD: judged per ego predicted path
        const auto & path = r79_ego_paths[k];  // gapahead_1112u: 1111u's r79_ego_paths (= ego_predicted_paths unless #11360 splits them)
        double s_e = 0.0;
        bool checked = false;
        for (size_t i = 0; i < path.size(); ++i) {
          if (i > 0) s_e += autoware_utils::calc_distance2d(path.at(i - 1).pose, path.at(i).pose);
          if (path.at(i).time + 1e-3 < t_lc) continue;
          const double v_e = std::max(0.0, static_cast<double>(path.at(i).velocity));
          const double gap = (s_e - vi.rear_overhang_m) - (obj_front + v_r * path.at(i).time);
          const double dv = std::max(v_r - v_e, 0.0);
          const double s_crit = dv * t_react + dv * dv / (2.0 * nero_r79[0]) + v_e * nero_r79[2];
          if (gap < s_crit) return false;
          checked = true;
          break;
        }
        if (!checked) return false;
      }
      return true;
    };
    if (nero_ga_pp_on) {  // NERO_LC_GAP_AHEAD: R79 per ego predicted path (the RSS's own semantics: unsafe only if every path collides)
      if (nero_fast) {
        nero_ga_all = nero_tr;
      } else {
        ga_trailing_all = *nero_tr;
      }
      r79_pp.assign(ego_predicted_paths.size(), std::vector<char>((*nero_tr).size(), 0));
      for (size_t k = 0; k < ego_predicted_paths.size(); ++k) {
        for (size_t j = 0; j < (*nero_tr).size(); ++j) {
          r79_pp[k][j] = r79_safe((*nero_tr)[j], static_cast<int>(k)) ? 1 : 0;
        }
      }
    }
    std::vector<ExtendedPredictedObject> kept;
    std::vector<char> nero_keep;  // NERO_LC_WAIT_FAST: which ones R79 keeps (the same r79_safe calls, in the same order)
    size_t nero_n_kept = 0;
    if (nero_fast) {
      nero_keep.reserve(nero_tr->size());
      for (const auto & o : *nero_tr) {
        const bool k = !r79_safe(o);
        nero_keep.push_back(k ? 1 : 0);
        nero_n_kept += k ? 1 : 0;
      }
    } else {
      kept.reserve(nero_tr->size());
      for (const auto & o : *nero_tr) {
        if (!r79_safe(o)) kept.push_back(o);
      }
      nero_n_kept = kept.size();
    }
    const auto n0 = nero_tr->size();
    if (nero_n_kept < n0 && nero_lc_debug_every("r79", 1000)) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_R79] %zu of %zu car(s) behind in the target lane pass S_crit (a %.1f%s): RSS skipped for them",
        n0 - nero_n_kept, n0, a_r79, (nero_r79[0] > 0.0 && nero_r79[3] > 0.5) ? ", at the line" : "");
    }
    if (!nero_fast) {
      nero_tr_own = std::move(kept);
      nero_tr = &nero_tr_own;
    } else if (nero_n_kept < n0) {
      std::vector<ExtendedPredictedObject> k2;
      k2.reserve(nero_n_kept);
      for (size_t i = 0; i < n0; ++i) {
        if (nero_keep[i]) k2.push_back((*nero_tr)[i]);
      }
      nero_tr_own = std::move(k2);
      nero_tr = &nero_tr_own;
    }
  }

  // NERO_LC_GAP_AHEAD=<dv_min m/s>,<min_gap m>,<t_gap s>,<max_brake m/s2>,<side m>,<horizon s> (mainlane-7 2026-11-11, Ahmed ~20:2x:
  // "the lane changes are too stiff you should plan it before the car is beside so you are ready to execute when the car is beside you"):
  // a four-wheeled target-lane vehicle that will have passed the robot before the robot's footprint first leaves its lane is the car the
  // gap opens BEHIND and is left out of this path's RSS check (trailing while it comes, leading once it has passed), so the change is
  // chosen while it is still coming and the robot goes as it passes. Sim K1103 y (package, drivers v3): the change was accepted 1.5 s
  // AFTER the passer's tail passed (the RSS keeps a car ahead 3 m + 1 s x its speed = 10.9 m in front of the nose), the robot had stopped,
  // prepared ~3 s, then ~3 s sideways: 8.9 s from the gap opening to the line. "Passes" (Fable review research/gapahead/DESIGN.md):
  // - the leave = the first pose of each ego predicted path whose footprint is not within the current lanes, taken SPATIALLY (arc from
  //   ego) and timed from the robot's speed NOW at 1.0 m/s2 (the earliest it can be there: an approved frenet path's own clock froze);
  //   a path that never leaves the lane within its horizon (>= 2 s) does not conflict with a passer;
  // - the passer projected at its MEASURED speed and deceleration (~1 s of its history; braking harder than <max_brake> = not passing):
  //   its rear >= <min_gap> + v_robot x <t_gap> (+ 0.5 m per second of the leave time while choosing; the bare margin once approved)
  //   ahead of the robot's nose at the leave, and faster than the robot by >= <dv_min> then; the leave <= <horizon s> away while choosing;
  // - its footprint >= <side m> from the robot's lanes (no car riding the line, no two-wheeler: they stay in the check).
  // Every other object (the next car behind: R79 / RSS) as before; re-judged every cycle, the approved path's check included. Unset = the car.
  // v4 fields 7 / 8: <accept m per s of leave time> (default 0.25) and <a_leave m/s2> (the robot's acceleration that times the leave from
  // its speed now, the earliest it can be there; default 0.5 = the chassis' launch); K1103 y v3 (0.5 m/s, 1.0 m/s2): B taken 1 s later,
  // the robot slowed for its waiting stop meanwhile and the next car's S_crit grew past the gap (across 5.1 s after C instead of 2.0 s after B).
  // field 9 (mainlane-8, Fable research/preroll/REVIEW.md 2.6): 1 = the 'side' test only while the passer's rear is not yet past the robot's
  // nose (the stream runs 0.60-0.70 m from the current-lanes polygon and dips to 0.41-0.43 m at one spot near the end of 91174: for one
  // cycle a car already 8-15 m AHEAD went back into the strict RSS as a lead car (3 m + 1 s x 8 m/s) -> an approved change cancelled
  // (kstand2 1112-022706 39.4 s) / a one-cycle unsafe (1112-030232 40.65 s)); default 0 = the package
  static const std::array<double, 9> nero_ga = [] {
    std::array<double, 9> p{-1.0, 3.0, 0.5, 0.5, 0.5, 4.0, 0.25, 0.5, 0.0};
    if (const char * e = std::getenv("NERO_LC_GAP_AHEAD")) {
      std::sscanf(e, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &p[0], &p[1], &p[2], &p[3], &p[4], &p[5], &p[6], &p[7], &p[8]);
    }
    p[7] = std::max(0.1, p[7]);
    return p;
  }();
  std::vector<ExtendedPredictedObject> nero_ld_own;  // NERO_LC_WAIT_FAST: the leading objects in place (base: copied here)
  if (!nero_fast) nero_ld_own = collision_check_objects.leading;
  const auto & leading_to_check = nero_fast ? collision_check_objects.leading : nero_ld_own;
  std::vector<std::vector<ExtendedPredictedObject>> ga_trailing_pp, ga_leading_pp;
  std::vector<std::vector<const ExtendedPredictedObject *>> nero_tr_pp, nero_ld_pp;  // NERO_LC_WAIT_FAST: the same sets by pointer
  bool ga_pp_ready = false;
  std::vector<std::array<double, 3>> ga_leave_dbg;  // NERO_LC_DEBUG: per ego path (found, t, judgeable)
  bool ga_approved_dbg = false;
  if (nero_ga[0] > 0.0 && !ego_predicted_paths.empty() && (!(*nero_tr).empty() || !leading_to_check.empty())) {
    NCF_SEG(22, "is.ga");
    const auto & vi = common_data_ptr_->bpp_param_ptr->vehicle_info;
    const double stopped_th = lane_change_parameters_->safety.th_stopped_object_velocity;
    const double now_s = nero_tail_now(clock_);  // NERO_LC_TAIL_LAZY check mode: one reading per candidate pair; else the clock
    const bool approved_check = (&lane_change_path == &status_.lane_change_path);  // isApprovedPathSafe passes the approved path itself
    static std::unordered_map<std::string, std::deque<std::array<double, 2>>> ga_hist;  // time, measured speed
    if (ga_hist.size() > 200) {
      for (auto it = ga_hist.begin(); it != ga_hist.end();) {
        it = (it->second.empty() || now_s - it->second.back()[0] > 10.0) ? ga_hist.erase(it) : std::next(it);
      }
    }
    struct GaLeave
    {
      bool found{false};
      bool judgeable{true};
      double t{0.0}, s{0.0}, v{0.0};
    };
    std::vector<GaLeave> ga_leaves;
    const auto & lane_poly = common_data_ptr_->lanes_polygon_ptr->current;
    {
      NCF_SEG(27, "is.ga.leave");
      const auto & ego_pose = getEgoPose();
      const double v0 = std::max(0.0, getEgoVelocity());
      const double a_fast = nero_ga[7];
      const double c = std::cos(tf2::getYaw(ego_pose.orientation)), sn = std::sin(tf2::getYaw(ego_pose.orientation));
      for (const auto & path : ego_predicted_paths) {
        GaLeave lv;
        double s_e = 0.0, lon_max = -1e9;
        const geometry_msgs::msg::Pose * prev = nullptr;
        for (const auto & q : path) {
          const double lon = (q.pose.position.x - ego_pose.position.x) * c + (q.pose.position.y - ego_pose.position.y) * sn;
          if (lon < lon_max - 0.05) continue;  // a pose behind the furthest one taken (frenet restart)
          lon_max = std::max(lon_max, lon);
          if (prev != nullptr) s_e += autoware_utils::calc_distance2d(*prev, q.pose);
          prev = &q.pose;
          if (lane_poly.empty() || !nero_within(lane_poly, q.pose)) {
            lv.found = true;
            lv.s = s_e;
            lv.t = (-v0 + std::sqrt(v0 * v0 + 2.0 * a_fast * s_e)) / a_fast;  // the earliest it can be there
            lv.v = std::max(static_cast<double>(q.velocity), std::min(v0 + a_fast * lv.t, 6.0));
            break;
          }
        }
        if (!lv.found) lv.judgeable = !path.empty() && path.back().time >= 2.0;  // stays in its lane over >= 2 s: no conflict
        if (!lv.found && approved_check && nero_approved_pred_fix()) lv.judgeable = false;  // NERO_LC_APPROVED_PRED_FIX: keep them checked
        ga_leaves.push_back(lv);
      }
    }
    const auto four_wheeler = [](const ExtendedPredictedObject & o) {
      using L = autoware_perception_msgs::msg::ObjectClassification;
      const auto lb = o.classification.label;
      return lb == L::CAR || lb == L::TRUCK || lb == L::BUS || lb == L::TRAILER;
    };
    // the passer's path-independent tests (history, class, braking, side), then its gap at each path's leave
    struct GaObj
    {
      bool ok{false};
      double v_o{0.0}, a_eff{0.0}, rear_now{0.0}, front_now{0.0};
      std::string why;  // NERO_LC_DEBUG: the first test it failed
    };
    // per object and input the result is the same for every candidate of a cycle: cached (planner cost)
    struct GaCache
    {
      double x{0.0}, y{0.0}, v{0.0}, t{-1.0};
      GaObj g;
    };
    static std::unordered_map<std::string, GaCache> ga_cache;
    if (ga_cache.size() > 200) ga_cache.clear();
    const auto ga_prep = [&](const ExtendedPredictedObject & o) {
      NCF_SEG(28, "is.ga.prep");
      GaObj g;
      const double v_o = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
      const std::string uid = nero_cf_hex(o.uuid);
      auto & cc = ga_cache[uid];
      if (
        cc.t >= 0.0 && now_s - cc.t < 0.05 && cc.x == o.initial_pose.position.x && cc.y == o.initial_pose.position.y &&
        cc.v == v_o) {
        g = cc.g;
        g.rear_now = o.dist_from_ego - 0.5 * o.shape.dimensions.x;
        g.front_now = o.dist_from_ego + 0.5 * o.shape.dimensions.x;
        return g;
      }
      const auto remember = [&](const GaObj & r) {
        cc = {o.initial_pose.position.x, o.initial_pose.position.y, v_o, now_s, r};
        return r;
      };
      auto & hh = ga_hist[uid];
      if (!hh.empty() && now_s - hh.back()[0] > 0.5) hh.clear();  // a hole in its history: start again
      if (hh.empty() || now_s - hh.back()[0] >= 0.09) hh.push_back({now_s, v_o});
      while (!hh.empty() && now_s - hh.front()[0] > 1.6) hh.pop_front();
      if (!four_wheeler(o) || v_o <= stopped_th) {
        g.why = !four_wheeler(o) ? "not a four-wheeler" : "standing";
        return remember(g);
      }
      const std::array<double, 2> * old = nullptr;  // the newest sample at least 0.8 s old
      for (const auto & e : hh) {
        if (now_s - e[0] >= 0.8) old = &e;
      }
      if (old == nullptr) {  // too young a history: checked as before
        g.why = "history < 0.8 s";
        return remember(g);
      }
      const double a_m = (v_o - (*old)[1]) / (now_s - (*old)[0]);
      if (a_m < -nero_ga[3]) {  // braking: not a steady passer
        g.why = "braking " + std::to_string(a_m).substr(0, 5) + " m/s2";
        return remember(g);
      }
      const bool past_nose = nero_ga[8] > 0.5 &&
                             o.dist_from_ego - 0.5 * o.shape.dimensions.x > common_data_ptr_->bpp_param_ptr->vehicle_info.max_longitudinal_offset_m;
      if (!lane_poly.empty() && !past_nose) {        // no car riding the line: the robot drifts beside it before the leave
        const auto poly = autoware_utils::to_polygon2d(o.initial_pose, o.shape);
        lanelet::BasicPolygon2d lp;
        for (const auto & pt : poly.outer()) lp.emplace_back(pt.x(), pt.y());
        const double side = boost::geometry::distance(lp, lane_poly);
        if (side < nero_ga[4]) {
          g.why = "side " + std::to_string(side).substr(0, 4) + " m from the robot's lanes";
          return remember(g);
        }
      }
      g.ok = true;
      g.v_o = v_o;
      g.a_eff = std::min(a_m, 0.0);  // its measured slowing, never a credit for speeding up
      g.rear_now = o.dist_from_ego - 0.5 * o.shape.dimensions.x;  // along the current lanes, ego base_link = 0
      g.front_now = o.dist_from_ego + 0.5 * o.shape.dimensions.x;
      return remember(g);
    };
    // on ego predicted path k: true = it has passed ahead of the gap when the robot leaves its lane on that path
    const auto ga_on_path = [&](const GaObj & g, const size_t k, double & gap_out, double & need_out, double & t_out) {
      if (!g.ok || k >= ga_leaves.size()) return false;
      const auto & lv = ga_leaves[k];
      if (!lv.found) return lv.judgeable;  // the path stays in its lane >= 2 s: no merge conflict with him on it
      // NERO_LC_STAND_PASSER (3, s2): near a stand a passer already beside or ahead (front past the robot's rear) is judged without the
      // horizon: no knife edge is left (it is past and faster); a frenet leave from a stand lies ~7 s out at the 0.5 m/s2 launch, so the
      // horizon held the robot ~3 s after the car had passed (sim ls_wait 1127-011254: the RSS's lead-car minimum, 3 m + 1 s x 8 m/s)
      const bool nero_sp_beside = nero_stand_passer_v() > 0.0 && getEgoVelocity() < nero_stand_passer_v() &&
                                  g.front_now >= -vi.rear_overhang_m;
      if (!approved_check && lv.t > nero_ga[5] && !nero_sp_beside) return false;  // too far ahead to commit to (knife edges from a stand)
      if (!approved_check && lv.t > nero_ga[5] && nero_sp_beside && nero_lc_debug_every("stand_passer_beside", 1000)) {
        RCLCPP_INFO(logger_, "[NERO_LC_STAND_PASSER] passer beside / ahead at a near stand judged past the %.0f s horizon (leave in %.1f s, its "
          "front %.1f m ahead of the robot's rear, %.1f m/s)", nero_ga[5], lv.t, g.front_now + vi.rear_overhang_m, g.v_o);
      }
      // NERO_LC_STAND_PASSER (2): near a stand, not while its front is still behind the robot's rear (R79 / RSS judge it)
      if (
        !approved_check && nero_stand_passer_v() > 0.0 && getEgoVelocity() < nero_stand_passer_v() &&
        g.front_now < -vi.rear_overhang_m) {
        if (nero_lc_debug_every("stand_passer_ref", 1000)) {
          RCLCPP_INFO(logger_, "[NERO_LC_STAND_PASSER] no passer while still behind at a near stand: its front %.1f m behind the "
            "robot's rear, %.1f m/s (robot %.2f m/s): left to R79 / RSS", -g.front_now - vi.rear_overhang_m, g.v_o, getEgoVelocity());
        }
        return false;
      }
      const double t_stop = g.a_eff < -1e-3 ? -g.v_o / g.a_eff : 1e9;
      const double tt = std::min(lv.t, t_stop);
      const double x_rear = g.rear_now + g.v_o * tt + 0.5 * g.a_eff * tt * tt;
      const double v_at = std::max(0.0, g.v_o + g.a_eff * lv.t);
      gap_out = x_rear - (lv.s + vi.max_longitudinal_offset_m);
      need_out = nero_ga[1] + lv.v * nero_ga[2] + (approved_check ? 0.0 : nero_ga[6] * lv.t);
      t_out = lv.t;
      return v_at - lv.v >= nero_ga[0] && gap_out >= need_out;
    };
    const size_t n_paths = ego_predicted_paths.size();
    // NERO_LC_GAP_AHEAD_PACE (mainlane-9): candidates record their passers; the approved check paces the robot behind a planned passer
    const auto & pace_p = nero_pace_params();
    auto & planned = nero_planned_passers()[this];
    NeroPace pace_new;
    double s_lc_once = -1e9;
    const auto try_pace = [&](const ExtendedPredictedObject & o, const GaObj & g, const size_t k, const double need) {
      if (pace_p[0] < 0.0 || !approved_check || !g.ok || k >= ga_leaves.size() || !ga_leaves[k].found) return false;
      const auto & lv = ga_leaves[k];
      if (lv.s < 0.3) return false;  // the footprint is (about to be) out of its lane: the stock check / hold decide
      const std::string uid = nero_cf_hex(o.uuid).substr(0, 6);
      const auto pit = planned.find(uid);
      if (pit == planned.end() || now_s - pit->second > 30.0) return false;  // only a car the change was planned behind
      const double D = lv.s + vi.max_longitudinal_offset_m + need - g.rear_now;  // what its rear must gain on the robot's current nose
      double T = 0.0;
      if (D <= 0.0) return false;  // already ahead enough: the normal test passes it
      if (g.a_eff < -1e-3) {
        const double disc = g.v_o * g.v_o + 2.0 * g.a_eff * D;
        if (disc < 0.0) return false;  // it would stop before it gets ahead
        T = (g.v_o - std::sqrt(disc)) / (-g.a_eff);
      } else {
        T = D / std::max(0.1, g.v_o);
      }
      const double v0 = std::max(0.0, getEgoVelocity());
      const double v_cap = lv.s / std::max(0.1, T);
      if (T > pace_p[1] || v_cap < pace_p[0] || g.v_o + g.a_eff * T - v_cap < nero_ga[0]) return false;
      if (v0 > v_cap && (v0 * v0 - v_cap * v_cap) / (2.0 * std::max(0.1, pace_p[2])) > 0.6 * lv.s) return false;  // cannot slow in time
      // v2 (4th field): slow on the straight part, cross the sideways part at >= v_lat: less time near the line when a late car
      // appears (kstand2 h7_hidden 1112-044456: the uniform 1.4 m/s held the robot with its corner 0.18 m inside), a faster leave for R79
      double s_lc = 0.0, v1 = -1.0, v2 = -1.0;
      if (pace_p[3] > 0.0) {
        if (s_lc_once < -1e8) {  // once per check (copy-free): the arc from ego to the lane-changing start of the approved path
          s_lc_once = std::max(0.0, nero_mu::calcSignedArcLength(
                                      lane_change_path.path.points, getEgoPosition(), lane_change_path.info.lane_changing_start.position));
        }
        s_lc = std::min(s_lc_once, lv.s);
        v2 = std::max(v_cap, pace_p[3]);
        const double t1 = T - (lv.s - s_lc) / v2;
        if (s_lc > 0.5 && t1 > 0.2) {
          v1 = std::max(pace_p[0], s_lc / t1);
          if (v0 > v1 && (v0 * v0 - v1 * v1) / (2.0 * std::max(0.1, pace_p[2])) > 0.8 * s_lc) v1 = -1.0;  // cannot slow there: uniform
        }
        if (v1 < 0.0) v2 = -1.0;
      }
      if (pace_new.v_cap < 0.0 || v_cap < pace_new.v_cap) pace_new = NeroPace{now_s, v_cap, lv.s, s_lc, v1, v2, uid};
      if (nero_lc_debug_every("ga_pace_" + uid, 500)) {
        RCLCPP_INFO(logger_, "[NERO_LC_GAP_AHEAD] PACE behind %s (%.1f m/s, rear %.1f m): leave in >= %.1f s at <= %.2f m/s (%.1f m to the leave, "
          "earliest %.1f s, v %.2f; straight %.1f m at <= %.2f, sideways at <= %.2f)", uid.c_str(), g.v_o, g.rear_now, T, v_cap, lv.s, lv.t,
          v0, s_lc, v1, v2);
      }
      return true;
    };
    // the trailing objects BEFORE R79 when it ran per path, else after it (R79 off: nothing was removed)
    const auto & trail_src = r79_pp.empty() ? *nero_tr : *nero_ga_all;
    std::vector<GaObj> g_tr, g_ld;
    for (const auto & o : trail_src) g_tr.push_back(ga_prep(o));
    for (const auto & o : leading_to_check) g_ld.push_back(ga_prep(o));
    ga_trailing_pp.assign(n_paths, {});
    ga_leading_pp.assign(n_paths, {});
    nero_tr_pp.assign(n_paths, {});
    nero_ld_pp.assign(n_paths, {});
    bool picked = false;
    const auto log_pass = [&](const ExtendedPredictedObject & o, const char * which, const double gap, const double need, const double t) {
      if (nero_lc_debug_every("gap_ahead_" + nero_cf_hex(o.uuid).substr(0, 6), 1000)) {
        RCLCPP_INFO(
          logger_,
          "[NERO_LC_GAP_AHEAD] %s (%s, %.1f m/s) passes ahead of the gap: its rear %.1f m ahead of the robot's nose when the "
          "robot leaves its lane (in %.1f s; need %.1f m%s): left out of the RSS",
          nero_cf_hex(o.uuid).substr(0, 6).c_str(), which,
          std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y), gap, t, need, approved_check ? ", approved" : "");
      }
    };
    if (!approved_check) {  // NERO_LC_DEBUG: why a faster car coming from behind is NOT taken as the passer the gap opens behind
      NCF_SEG(29, "is.ga.dbg");
      for (size_t j = 0; j < trail_src.size(); ++j) {
        const auto & o = trail_src[j];
        const double v_o = std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y);
        if (v_o < std::max(0.0, getEgoVelocity()) + nero_ga[0] || o.dist_from_ego < -40.0) continue;
        std::string why = g_tr[j].why;
        if (g_tr[j].ok) {
          double gap = 0.0, need = 0.0, t = 0.0;
          for (size_t k = 0; k < n_paths && k < ga_leaves.size(); ++k) {
            if (!ga_on_path(g_tr[j], k, gap, need, t)) {
              char b[160];
              std::snprintf(b, sizeof(b), "path %zu: leave %s in %.1f s, its rear %.1f m vs need %.1f m", k,
                ga_leaves[k].found ? "found" : "not found", t, gap, need);
              why = b;
              break;
            }
          }
        }
        if (!why.empty() && nero_lc_debug_every("gap_ahead_no_" + nero_cf_hex(o.uuid).substr(0, 6), 1000)) {
          RCLCPP_INFO(logger_, "[NERO_LC_GAP_AHEAD] %s (behind %.1f m, %.1f m/s) not a passer: %s",
            nero_cf_hex(o.uuid).substr(0, 6).c_str(), -o.dist_from_ego, v_o, why.c_str());
        }
      }
    }
    for (size_t k = 0; k < n_paths; ++k) {
      NCF_SEG(31, "is.ga.main");
      for (size_t j = 0; j < trail_src.size(); ++j) {
        if (!r79_pp.empty() && r79_pp[k][j]) continue;  // R79 lets it out on this path
        double gap = 0.0, need = 0.0, t = 0.0;
        if (ga_on_path(g_tr[j], k, gap, need, t)) {
          if (!approved_check) picked = true;
          if (!approved_check && pace_p[0] >= 0.0) planned[nero_cf_hex(trail_src[j].uuid).substr(0, 6)] = now_s;
          if (ga_leaves[k].found) log_pass(trail_src[j], "behind", gap, need, t);
          continue;
        }
        if (try_pace(trail_src[j], g_tr[j], k, need)) continue;
        if (nero_fast) {
          nero_tr_pp[k].push_back(&trail_src[j]);
        } else {
          ga_trailing_pp[k].push_back(trail_src[j]);
        }
      }
      for (size_t j = 0; j < leading_to_check.size(); ++j) {
        double gap = 0.0, need = 0.0, t = 0.0;
        if (ga_on_path(g_ld[j], k, gap, need, t)) {
          // a passer that has just gone by (its rear within 10 m of the nose): the gap behind it is still the one being planned
          if (!approved_check && g_ld[j].rear_now - vi.max_longitudinal_offset_m < 10.0) picked = true;
          if (!approved_check && pace_p[0] >= 0.0) planned[nero_cf_hex(leading_to_check[j].uuid).substr(0, 6)] = now_s;
          if (ga_leaves[k].found) log_pass(leading_to_check[j], "ahead", gap, need, t);
          continue;
        }
        if (try_pace(leading_to_check[j], g_ld[j], k, need)) continue;
        if (nero_fast) {
          nero_ld_pp[k].push_back(&leading_to_check[j]);
        } else {
          ga_leading_pp[k].push_back(leading_to_check[j]);
        }
      }
    }
    if (picked) nero_ga_pick_times()[this] = now_s;  // a gap behind a passer is being planned (NormalLaneChange::nero_gap_picked)
    if (approved_check && pace_new.v_cap > 0.0) nero_pace_map()[this] = pace_new;
    for (const auto & lv : ga_leaves) ga_leave_dbg.push_back({lv.found ? 1.0 : 0.0, lv.t, lv.judgeable ? 1.0 : 0.0});
    ga_approved_dbg = approved_check;
    ga_pp_ready = true;
  }

  if (ga_pp_ready) {
    NCF_SEG(23, "is.tail");
    // NERO_LC_GAP_AHEAD: unsafe only if EVERY ego predicted path collides with ITS OWN object set (the stock check's semantics)
    const auto stopped_obj_vel_th = lane_change_parameters_->safety.th_stopped_object_velocity;
    const auto path_collides = [&](const size_t k, const auto & objs) {
      return ranges::any_of(objs, [&](const auto & object_e) {
        const ExtendedPredictedObject & object = nero_deref(object_e);
        const auto selected_rss_param = (use_parked_rss && object.initial_twist.linear.x <= stopped_obj_vel_th)  // 11360: no parked RSS once approved
                                          ? lane_change_parameters_->safety.rss_params_for_parked
                                          : rss_params;
        return is_colliding(
          lane_change_path, object, ego_predicted_paths[k], selected_rss_param, is_check_prepare_phase, debug_data);
      });
    };
    bool all_tr = true, all_ld = true;
    for (size_t k = 0; k < ego_predicted_paths.size(); ++k) {
      if (nero_fast) {
        if (!path_collides(k, nero_tr_pp[k])) all_tr = false;
        if (!path_collides(k, nero_ld_pp[k])) all_ld = false;
      } else {
        if (!path_collides(k, ga_trailing_pp[k])) all_tr = false;
        if (!path_collides(k, ga_leading_pp[k])) all_ld = false;
      }
    }
    // NERO_LC_DEBUG (mainlane-8, log only): which ego path collides with which object when every path does (kstand2 1112-022706: an
    // approved change cancelled for a target-lane car already 14.7 m ahead and pulling away)
    if ((all_tr || all_ld) && nero_lc_debug_every("ga_pp_unsafe", 300)) {
      for (size_t k = 0; k < ego_predicted_paths.size() && k < ga_leave_dbg.size(); ++k) {
        std::string ids;
        const auto add_ids = [&](const auto & objs, const char * tag) {
          for (const auto & o_e : objs) {
            const ExtendedPredictedObject & o = nero_deref(o_e);
            CollisionCheckDebugMap dd;
            const auto rp = (o.initial_twist.linear.x <= stopped_obj_vel_th) ? lane_change_parameters_->safety.rss_params_for_parked
                                                                            : rss_params;
            if (is_colliding(lane_change_path, o, ego_predicted_paths[k], rp, is_check_prepare_phase, dd)) {
              ids += std::string(" ") + tag + nero_cf_hex(o.uuid).substr(0, 6) + "(" + nero_first_unsafe(dd) + ")";
            }
          }
        };
        if (nero_fast) {
          add_ids(nero_tr_pp[k], "T:");
          add_ids(nero_ld_pp[k], "L:");
        } else {
          add_ids(ga_trailing_pp[k], "T:");
          add_ids(ga_leading_pp[k], "L:");
        }
        const auto & pk = ego_predicted_paths[k];
        RCLCPP_INFO(logger_, "[NERO_LC_GAP_AHEAD] unsafe %s %s, path %zu (%zu poses, end %.1f s, leave %s %.1f s, judgeable %d):%s",
          ga_approved_dbg ? "approved" : "candidate", lane_change_path.type == lane_change::PathType::FrenetPlanner ? "frenet" : "shift", k, pk.size(), pk.empty() ? 0.0 : pk.back().time,
          ga_leave_dbg[k][0] > 0.5 ? "found" : "none", ga_leave_dbg[k][1], ga_leave_dbg[k][2] > 0.5 ? 1 : 0, ids.empty() ? " -" : ids.c_str());
      }
    }
    // gapahead_1112u: NERO_LC_FIX_11342 inside the gap-ahead's per-path object sets: the trailing objects of the FIRST ego prediction's own
    // set (passers / R79-cleared cars left out as on every path) on that prediction only, every one of them, "object behind" only for a
    // moving one; the leading objects: every prediction must collide with its own set (as above). No prediction = safe (as 1111u).
    if (utils::lane_change::nero_lc_fix_11342()) {
      constexpr auto is_moving_object_behind_ego = true;
      if (ego_predicted_paths.empty()) {
        return {is_safe, !is_moving_object_behind_ego};
      }
      bool any_trailing_colliding = false;
      bool any_trailing_moving = false;
      std::vector<const ExtendedPredictedObject *> nero_front_tr;  // NERO_LC_WAIT_FAST: path 0's trailing set (base: the copies)
      if (nero_fast) {
        nero_front_tr = nero_tr_pp.front();
      } else {
        for (const auto & o : ga_trailing_pp.front()) nero_front_tr.push_back(&o);
      }
      for (const auto * nero_o : nero_front_tr) {
        const auto & object = *nero_o;
        const auto selected_rss_param =
          (use_parked_rss && object.initial_twist.linear.x <= stopped_obj_vel_th)
            ? lane_change_parameters_->safety.rss_params_for_parked
            : rss_params;
        if (!is_colliding(
              lane_change_path, object, ego_predicted_paths.front(), selected_rss_param, is_check_prepare_phase,
              debug_data)) {
          continue;
        }
        any_trailing_colliding = true;
        any_trailing_moving =
          any_trailing_moving || utils::lane_change::is_moving_object(common_data_ptr_, object);
      }
      if (any_trailing_colliding) {
        return {!is_safe, any_trailing_moving};
      }
      if (all_ld) {
        return {!is_safe, !is_moving_object_behind_ego};
      }
      return {is_safe, !is_moving_object_behind_ego};
    }
    if (all_tr) return {!is_safe, is_object_behind_ego};
    if (all_ld) return {!is_safe, !is_object_behind_ego};
    return {is_safe, !is_object_behind_ego};
  }
  // NERO_LC_FIX_11342=1: port of upstream #11342's isLaneChangePathSafe part, after the NERO_LC_R79_* block (which runs
  // the same with the switch set or not and still decides which trailing objects are left to this check):
  // - no ego prediction: safe (before: all_of over no path = "all collide" = unsafe with an object behind);
  // - the trailing objects are checked against the FIRST ego prediction only (the path's own lane-changing
  //   acceleration; the deceleration samples are not used for cars behind: braking only shortens the gap to them),
  //   every object on it (not the first hit), and "object behind" (isRequiredStop etc.) is set only when a colliding
  //   trailing object moves (initial_twist.linear.x > th_stopped_object_velocity; a stopped car beside ego, a target
  //   since this switch, makes the path unsafe without that);
  // - the leading objects: unchanged (all predictions must collide). Upstream's find_colliding_object_if_all_paths_collide
  //   counts an object only on the first prediction it collides on, so with >1 prediction (the car: deceleration_sampling_num
  //   5) a leading object colliding on all of them would no longer be "all collide"; with upstream launch #1653 (1 sample)
  //   both are the same: the old check is kept here.
  // Unset = the car.
  if (utils::lane_change::nero_lc_fix_11342()) {
    constexpr auto is_moving_object_behind_ego = true;
    if (ego_predicted_paths.empty()) {
      return {is_safe, !is_moving_object_behind_ego};
    }
    const auto stopped_obj_vel_th = lane_change_parameters_->safety.th_stopped_object_velocity;
    const auto & front_ego_path = ego_predicted_paths.front();
    bool any_trailing_colliding = false;
    bool any_trailing_moving = false;
    for (const auto & object : (*nero_tr)) {
      const auto selected_rss_param =
        (use_parked_rss && object.initial_twist.linear.x <= stopped_obj_vel_th)
          ? lane_change_parameters_->safety.rss_params_for_parked
          : rss_params;
      if (!is_colliding(
            lane_change_path, object, front_ego_path, selected_rss_param, is_check_prepare_phase,
            debug_data)) {
        continue;
      }
      any_trailing_colliding = true;
      any_trailing_moving =
        any_trailing_moving || utils::lane_change::is_moving_object(common_data_ptr_, object);
    }
    if (any_trailing_colliding) {
      return {!is_safe, any_trailing_moving};
    }

    if (all_paths_collide(collision_check_objects.leading)) {
      return {!is_safe, !is_moving_object_behind_ego};
    }

    return {is_safe, !is_moving_object_behind_ego};
  }

  if (all_paths_collide((*nero_tr))) {
    return {!is_safe, is_object_behind_ego};
  }

  if (all_paths_collide(leading_to_check)) {
    return {!is_safe, !is_object_behind_ego};
  }

  return {is_safe, !is_object_behind_ego};
}

bool NormalLaneChange::is_colliding(
  const LaneChangePath & lane_change_path, const ExtendedPredictedObject & obj,
  const std::vector<PoseWithVelocityStamped> & ego_predicted_path,
  const RSSparams & selected_rss_param, const bool check_prepare_phase,
  CollisionCheckDebugMap & debug_data) const
{
  // NERO_LC_WAIT_FAST: within one isLaneChangePathSafe call the same (path, object, prediction, RSS set, prepare check) gives the same
  // verdict and the same final debug entry (the body is deterministic and writes the object's entry last-wins): replayed
  if (auto * memo = nero_coll_memo(); memo != nullptr && !memo->busy) {
    NCF_SEG(0, "coll.outer");
    auto & rs = nero_wait_fast::rss_stats();
    ++rs.coll_calls;
    const NeroCollKey key = nero_coll_key(&lane_change_path, &obj, &ego_predicted_path, selected_rss_param, check_prepare_phase);
    const auto dkey = autoware_utils::to_boost_uuid(obj.uuid);
    const auto wk = std::make_pair(static_cast<const void *>(&debug_data), dkey);
    auto & vec = memo->by_obj[&obj];
    for (const auto & e : vec) {
      if (e.key == key && e.map == static_cast<const void *>(&debug_data)) {
        const auto w = memo->writes.find(wk);
        if (w != memo->writes.end() && w->second == e.seq && debug_data.count(dkey) > 0) {
          ++rs.coll_hits;
          return e.result;
        }
      }
    }
    memo->busy = true;
    const bool r = is_colliding(lane_change_path, obj, ego_predicted_path, selected_rss_param, check_prepare_phase, debug_data);
    memo->busy = false;
    const uint64_t seq = ++memo->writes[wk];
    vec.push_back({key, static_cast<const void *>(&debug_data), seq, r});
    return r;
  }
  constexpr auto is_colliding{true};
  NCF_SEG(1, "coll.body");

  if (lane_change_path.path.points.empty()) {
    return !is_colliding;
  }

  if (ego_predicted_path.empty()) {
    return !is_colliding;
  }

  const auto & lanes_polygon_ptr = common_data_ptr_->lanes_polygon_ptr;
  const auto & current_polygon = lanes_polygon_ptr->current;
  const auto & expanded_target_polygon = lanes_polygon_ptr->target;

  if (current_polygon.empty() || expanded_target_polygon.empty()) {
    return !is_colliding;
  }

  constexpr auto is_safe{true};
#ifdef NERO_LC_COLL_PROF
  auto current_debug_data = [&] {
    NCF_SEG(2, "coll.createObjectDebug");
    return utils::path_safety_checker::createObjectDebug(obj);
  }();
#else
  auto current_debug_data = utils::path_safety_checker::createObjectDebug(obj);
#endif
  constexpr auto hysteresis_factor{1.0};
  // NERO_LC_WAIT_FAST: the object's predicted paths read in place (the base copies them, polygons and all, for every candidate
  // and object); the same selection as getPredictedPathFromObj (all of them, or the first of the highest confidence)
  const bool nero_use_all = lane_change_parameters_->safety.collision_check.use_all_predicted_paths;
  std::vector<utils::path_safety_checker::PredictedPathWithPolygon> nero_obj_paths_copy;
  std::vector<const utils::path_safety_checker::PredictedPathWithPolygon *> obj_predicted_paths;
  if (nero_wait_fast::mode() > 0) {
    const auto & pps = obj.predicted_paths;
    if (!nero_use_all && !pps.empty()) {
      obj_predicted_paths.push_back(&*std::max_element(
        pps.begin(), pps.end(), [](const auto & a, const auto & b) { return a.confidence < b.confidence; }));
    } else {
      for (const auto & pp : pps) obj_predicted_paths.push_back(&pp);
    }
    if (nero_wait_fast::mode() == 2) {
      const auto ref = utils::path_safety_checker::getPredictedPathFromObj(obj, nero_use_all);
      bool same = ref.size() == obj_predicted_paths.size();
      for (size_t k = 0; same && k < ref.size(); ++k) {
        const auto & x = ref[k];
        const auto & y = *obj_predicted_paths[k];
        same = std::memcmp(&x.confidence, &y.confidence, sizeof(x.confidence)) == 0 && x.path.size() == y.path.size();
        for (size_t i = 0; same && i < x.path.size(); ++i) {
          const double u[4] = {x.path[i].time, x.path[i].velocity, x.path[i].pose.position.x, x.path[i].pose.position.y};
          const double w[4] = {y.path[i].time, y.path[i].velocity, y.path[i].pose.position.x, y.path[i].pose.position.y};
          same = std::memcmp(u, w, sizeof(u)) == 0 && x.path[i].poly.outer().size() == y.path[i].poly.outer().size();
        }
      }
      if (!same) ++nero_wait_fast::stats().obj_paths_mismatch;
      nero_wait_fast::maybe_print();
    }
  } else {
    nero_obj_paths_copy = utils::path_safety_checker::getPredictedPathFromObj(obj, nero_use_all);
    for (const auto & pp : nero_obj_paths_copy) obj_predicted_paths.push_back(&pp);
  }
  const auto safety_check_max_vel = get_max_velocity_for_safety_check();
  const auto & bpp_param = *common_data_ptr_->bpp_param_ptr;

  const double velocity_threshold = lane_change_parameters_->safety.th_stopped_object_velocity;
  // NERO_LC_APPROVED_PRED_FIX: the prepare time left in the rebuilt prediction of an approved frenet path (else the original)
  const double prepare_duration = nero_prep_override >= 0.0 ? nero_prep_override : lane_change_path.info.duration.prepare;
  const double start_time = check_prepare_phase ? 0.0 : prepare_duration;

  // NERO_LC_MULTI_STAND_PREPARE=1 (streamjoin job 2026-10-27): a change that starts from the robot standing at its waiting
  // stop with two or more changes due is checked as upstream #11307 checks every change: the predicted poses while ego is
  // still in its prepare phase (in its own lane, before the lane-changing start) with #11307's prepare-phase RSS (lateral
  // 0.5 m, longitudinal 1.0 m), the rest with the car's lane-changing RSS as before (the follower in the target lane
  // checked unchanged). The car checks the prepare phase with the lane-changing RSS (lateral 2.0 m, 3 m + 1.0 s x speed):
  // a car passing in the target lane one lane over blocked the robot from rolling in its own lane until that car was
  // ~10 m ahead plus 5 safe cycles, then the start latency (sim c28: first motion 4.4-4.9 s after the second stream car,
  // the operator 0.8 s: 10-26e #28 / #29 "s"). The prepare phase is split where ego's predicted path reaches the
  // lane-changing start (from a stand = the prepare duration; for the approved path the remaining part). In the
  // lane-changing phase a car AHEAD of ego is checked with ego as far along as a launch at the planner's normal maximum
  // acceleration takes it (the prediction's NERO_LC_PRED_LAUNCH_ACC 0.33 m/s2 launch is only conservative for cars
  // behind). Unset = the car.
  static const bool nero_stand_prepare = [] {
    const char * v = std::getenv("NERO_LC_MULTI_STAND_PREPARE");
    return v != nullptr && std::atoi(v) > 0;
  }();
  const double t_light = (nero_stand_prepare && nero_stand_start())
                           ? nero_time_to_lc_start(lane_change_path, ego_predicted_path, getEgoPosition())
                           : -1.0;
  const auto lead_shift = [&](const auto & entry) {
    // how much further ego is at entry.time with a launch at bpp max_acc (capped at the path's change speed) than in the
    // prediction, if the object is ahead of the predicted ego then; 0 otherwise
    auto out = entry;
    if (ego_predicted_path.empty()) return out;
    const auto it = std::min_element(
      ego_predicted_path.begin(), ego_predicted_path.end(),
      [&](const auto & a, const auto & b) {
        return std::abs(a.time - entry.time) < std::abs(b.time - entry.time);
      });
    if (autoware_utils::calc_longitudinal_deviation(it->pose, entry.pose.position) <= 0.0) return out;
    double s_pred = 0.0;
    for (auto jt = ego_predicted_path.begin() + 1; jt <= it; ++jt) {
      s_pred += autoware_utils::calc_distance2d((jt - 1)->pose, jt->pose);
    }
    const double v0 = std::max(0.0, common_data_ptr_->get_ego_speed());
    const double a_f = std::max(0.1, common_data_ptr_->bpp_param_ptr->max_acc);
    const double v_cap = std::max(
      {v0, lane_change_path.info.velocity.prepare, lane_change_path.info.velocity.lane_changing,
       lane_change_path.info.terminal_lane_changing_velocity});
    const double t = it->time;
    const double t_acc = std::clamp((v_cap - v0) / a_f, 0.0, t);
    const double s_fast = v0 * t_acc + 0.5 * a_f * t_acc * t_acc + v_cap * (t - t_acc);
    const double d = std::max(0.0, s_fast - s_pred);
    if (d < 1e-3) return out;
    const double yaw = tf2::getYaw(entry.pose.orientation);
    const double dx = -d * std::cos(yaw);
    const double dy = -d * std::sin(yaw);
    out.pose.position.x += dx;
    out.pose.position.y += dy;
    for (auto & p : out.poly.outer()) {
      p.x() += dx;
      p.y() += dy;
    }
    return out;
  };

  // NERO_LC_MULTI_FRONT_HEADWAY=1 (streamjoin job 2026-10-27, with NERO_LC_MULTI_STAND_PREPARE's split): in the
  // lane-changing phase of the change made from the waiting place, a target-lane car fully AHEAD of ego (every corner
  // past ego's nose) and faster than ego gets the velocity headway at ego's speed: the minimum gap is the car's
  // longitudinal_distance_min_threshold + longitudinal_velocity_delta_time x ego's speed instead of x the faster speed
  // (calc_minimum_longitudinal_length takes max(front, rear)). The RSS term for that car braking (expected front
  // deceleration, ego's reaction + margin) is unchanged, so is every car beside or behind ego (the follower). Sim c28:
  // d9d99b pulling away at 5.8-7 m/s held change 1 until it was 3 m + 5.8 m ahead in every predicted step (approval 3 s
  // after it passed the nose); the operator steered 12 m centre to centre behind it (10-26e #28 / #29). Ego's speed is the
  // larger of the prediction and the launch the object shift (lead_shift) assumes. Unset = NERO_LC_MULTI_STAND_PREPARE.
  static const bool nero_front_headway = [] {
    const char * v = std::getenv("NERO_LC_MULTI_FRONT_HEADWAY");
    return v != nullptr && std::atoi(v) > 0;
  }();
  // the velocity-headway time for an entry fully ahead of ego and faster than it; < 0: not such an entry
  const auto front_headway_dt = [&](const auto & entry) -> double {
    if (!nero_front_headway || ego_predicted_path.empty()) return -1.0;
    const auto it = std::min_element(
      ego_predicted_path.begin(), ego_predicted_path.end(),
      [&](const auto & a, const auto & b) {
        return std::abs(a.time - entry.time) < std::abs(b.time - entry.time);
      });
    const auto nose = autoware_utils::calc_offset_pose(
      it->pose, bpp_param.vehicle_info.max_longitudinal_offset_m, 0.0, 0.0);
    for (const auto & p : entry.poly.outer()) {
      if (autoware_utils::calc_longitudinal_deviation(nose, autoware_utils::create_point(p.x(), p.y(), 0.0)) <= 0.0) {
        return -1.0;
      }
    }
    const double v0 = std::max(0.0, common_data_ptr_->get_ego_speed());
    const double a_f = std::max(0.1, common_data_ptr_->bpp_param_ptr->max_acc);
    const double v_cap = std::max(
      {v0, lane_change_path.info.velocity.prepare, lane_change_path.info.velocity.lane_changing,
       lane_change_path.info.terminal_lane_changing_velocity});
    const double v_ego = std::max(static_cast<double>(it->velocity), std::min(v_cap, v0 + a_f * it->time));
    const double v_obj = entry.velocity;
    if (v_obj <= v_ego + 0.1) return -1.0;
    return selected_rss_param.longitudinal_velocity_delta_time * v_ego / v_obj;
  };

  for (const auto * nero_obj_path : obj_predicted_paths) {
    const auto & obj_path = *nero_obj_path;
    if (t_light > 0.0) {
      utils::path_safety_checker::PredictedPathWithPolygon prepare_part;
      utils::path_safety_checker::PredictedPathWithPolygon changing_part;
      prepare_part.confidence = changing_part.confidence = obj_path.confidence;
      std::vector<std::pair<utils::path_safety_checker::PoseWithVelocityAndPolygonStamped, double>> front_fast;
      for (const auto & entry : obj_path.path) {
        if (entry.time < t_light) {
          prepare_part.path.push_back(entry);
        } else {
          const auto shifted = lead_shift(entry);
          const double dt = front_headway_dt(shifted);
          if (dt >= 0.0) {
            front_fast.emplace_back(shifted, dt);
          } else {
            changing_part.path.push_back(shifted);
          }
        }
      }
      auto collided_polygons = nero_collided_polygons(
        lane_change_path.path, ego_predicted_path, obj, prepare_part, bpp_param.vehicle_info,
        nero_prepare_rss(), hysteresis_factor, safety_check_max_vel,
        common_data_ptr_->lc_param_ptr->safety.collision_check.th_yaw_diff, current_debug_data.second);
      const auto collided_changing = nero_collided_polygons(
        lane_change_path.path, ego_predicted_path, obj, changing_part, bpp_param.vehicle_info,
        selected_rss_param, hysteresis_factor, safety_check_max_vel,
        common_data_ptr_->lc_param_ptr->safety.collision_check.th_yaw_diff, current_debug_data.second);
      collided_polygons.insert(collided_polygons.end(), collided_changing.begin(), collided_changing.end());
      for (const auto & [entry, dt] : front_fast) {
        auto rss = selected_rss_param;
        rss.longitudinal_velocity_delta_time = dt;
        utils::path_safety_checker::PredictedPathWithPolygon one;
        one.confidence = obj_path.confidence;
        one.path.push_back(entry);
        const auto collided_front = nero_collided_polygons(
          lane_change_path.path, ego_predicted_path, obj, one, bpp_param.vehicle_info, rss, hysteresis_factor,
          safety_check_max_vel, common_data_ptr_->lc_param_ptr->safety.collision_check.th_yaw_diff,
          current_debug_data.second);
        collided_polygons.insert(collided_polygons.end(), collided_front.begin(), collided_front.end());
      }
      if (
        collided_polygons.empty() ||
        (!nero_cf_in_lanes(collided_polygons, current_polygon) &&
         !nero_cf_in_lanes(collided_polygons, expanded_target_polygon))) {
        utils::path_safety_checker::updateCollisionCheckDebugMap(debug_data, current_debug_data, is_safe);
        continue;
      }
      utils::path_safety_checker::updateCollisionCheckDebugMap(debug_data, current_debug_data, !is_safe);
      return is_colliding;
    }


    utils::path_safety_checker::PredictedPathWithPolygon predicted_obj_path;
    predicted_obj_path.confidence = obj_path.confidence;
    {
      NCF_SEG(4, "coll.filter_copy");
      std::copy_if(
        obj_path.path.begin(), obj_path.path.end(), std::back_inserter(predicted_obj_path.path),
        [&](const auto & entry) {
          return !(
            entry.time < start_time ||
            (entry.time < prepare_duration && entry.velocity < velocity_threshold));
        });
    }

    // NERO_LC_RSS_FAST=1: fewer copies of the same values: the filtered object path moved into the debug entry (the base copies it
    // there), a safe outcome on the LAST predicted path not written twice (the write after the loop writes the same entry), the
    // entry's last write moved in. Not in the check modes (=2, NERO_LC_WAIT_FAST's base body): there every copy is made as the base.
    const bool nero_rf_move =
      nero_rss_fast_mode() == 1 && !nero_wait_fast::rss_force_base() && selected_rss_param.extended_polygon_policy == "rectangle";
    const bool nero_last_path = nero_obj_path == obj_predicted_paths.back();
    NCF_SEG(5, "coll.get_collided+");
    // NERO_LC_COLL_FAST (3): the step loop stops at the first collided polygon in the current / target lanes (= the verdict below)
    NeroCfEarly nero_early{&current_polygon, &expanded_target_polygon, false};
    const auto collided_polygons =
      nero_rf_move
        ? nero_get_collided_polygons_fast(
            ego_predicted_path, obj, predicted_obj_path, bpp_param.vehicle_info, selected_rss_param, hysteresis_factor,
            safety_check_max_vel, common_data_ptr_->lc_param_ptr->safety.collision_check.th_yaw_diff, current_debug_data.second,
            &predicted_obj_path, &nero_early)
        : nero_collided_polygons(
            lane_change_path.path, ego_predicted_path, obj, predicted_obj_path, bpp_param.vehicle_info,
            selected_rss_param, hysteresis_factor, safety_check_max_vel,
            common_data_ptr_->lc_param_ptr->safety.collision_check.th_yaw_diff,
            current_debug_data.second);
    if (nero_rf_move) nero_rss_fast_maybe_print();
    if (nero_early.colliding) {  // NERO_LC_COLL_FAST (3), fast mode only: a collided polygon in the lanes = the unsafe branch below
      NCF_SEG(7, "coll.debug_update");
      nero_update_debug_map_move(debug_data, current_debug_data, !is_safe);
      return is_colliding;
    }

    if (collided_polygons.empty()) {
      if (!(nero_rf_move && nero_last_path)) {
        utils::path_safety_checker::updateCollisionCheckDebugMap(
          debug_data, current_debug_data, is_safe);
      }
      continue;
    }

    const auto collision_in_current_lanes = nero_cf_in_lanes(collided_polygons, current_polygon);  // NERO_LC_COLL_FAST (2)
    const auto collision_in_target_lanes = nero_cf_in_lanes(collided_polygons, expanded_target_polygon);

    if (!collision_in_current_lanes && !collision_in_target_lanes) {
      if (!(nero_rf_move && nero_last_path)) {
        utils::path_safety_checker::updateCollisionCheckDebugMap(
          debug_data, current_debug_data, is_safe);
      }
      continue;
    }

    if (nero_rf_move) {
      NCF_SEG(7, "coll.debug_update");
      nero_update_debug_map_move(debug_data, current_debug_data, !is_safe);
      return is_colliding;
    }
    utils::path_safety_checker::updateCollisionCheckDebugMap(
      debug_data, current_debug_data, !is_safe);
    return is_colliding;
  }
  if (nero_rss_fast_mode() == 1 && !nero_wait_fast::rss_force_base()) {
    NCF_SEG(7, "coll.debug_update");
    nero_update_debug_map_move(debug_data, current_debug_data, is_safe);
    return !is_colliding;
  }
  utils::path_safety_checker::updateCollisionCheckDebugMap(debug_data, current_debug_data, is_safe);
  return !is_colliding;
}

double NormalLaneChange::get_max_velocity_for_safety_check() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto external_velocity_limit_ptr = planner_data_->external_limit_max_velocity;
  if (external_velocity_limit_ptr) {
    return std::min(
      static_cast<double>(external_velocity_limit_ptr->max_velocity), getCommonParam().max_vel);
  }

  return getCommonParam().max_vel;
}

bool NormalLaneChange::is_ego_stuck() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & lc_param_ptr = common_data_ptr_->lc_param_ptr;

  if (std::abs(common_data_ptr_->get_ego_speed()) > lc_param_ptr->th_stop_velocity) {
    RCLCPP_DEBUG(logger_, "Ego is still moving, not in stuck");
    return false;
  }

  // Ego is just stopped, not sure it is in stuck yet.
  if (getStopTime() < lc_param_ptr->th_stop_time) {
    RCLCPP_DEBUG(logger_, "Ego is just stopped, counting for stuck judge... (%f)", getStopTime());
    return false;
  }

  // Check if any stationary object exist in obstacle_check_distance
  const auto & current_lanes_path = common_data_ptr_->current_lanes_path;
  const auto & ego_pose = common_data_ptr_->get_ego_pose();
  const auto rss_dist = calcRssDistance(
    0.0, lc_param_ptr->trajectory.min_lane_changing_velocity, lc_param_ptr->safety.rss_params);

  // It is difficult to define the detection range. If it is too short, the stuck will not be
  // determined, even though you are stuck by an obstacle. If it is too long,
  // the ego will be judged to be stuck by a distant vehicle, even though the ego is only
  // stopped at a traffic light. Essentially, the calculation should be based on the information of
  // the stop reason, but this is outside the scope of one module. I keep it as a TODO.
  constexpr auto detection_distance_margin = 10.0;
  const auto obstacle_check_distance = common_data_ptr_->transient_data.lane_changing_length.max +
                                       rss_dist + common_data_ptr_->bpp_param_ptr->base_link2front +
                                       detection_distance_margin;
  const auto has_object_blocking = std::any_of(
    filtered_objects_.current_lane.begin(), filtered_objects_.current_lane.end(),
    [&](const auto & object) {
      // Note: it needs chattering prevention.
      // NERO_LC_FIX_11342: upstream #11342 judges "moving" by the signed speed (is_moving_object); unset = the car (abs)
      if (
        utils::lane_change::nero_lc_fix_11342()
          ? utils::lane_change::is_moving_object(common_data_ptr_, object)
          : std::abs(object.initial_twist.linear.x) >
              lc_param_ptr->safety.th_stopped_object_velocity) {  // check if stationary
        return false;
      }

      const auto ego_to_obj_dist =
        calcSignedArcLength(
          current_lanes_path.points, ego_pose.position, object.initial_pose.position) -
        obstacle_check_distance;
      return ego_to_obj_dist < 0.0;
    });

  lane_change_debug_.is_stuck = has_object_blocking;
  return has_object_blocking;
}

// NERO_LC_MULTI_STOP_OFFSET=<m> (routelc job 2026-10-26): with two or more changes still due (the distance buffer is
// more than one change), the waiting stop sits <m> before the latest start of the first change instead of
// backward_length_buffer_for_end_of_lane (10 m on the car, chosen for the single change before the U-turn: an approval
// near that lane end cannot be cancelled). With two changes due the whole two-change gate (~32 m) is still ahead after
// the first one starts there. Field / sim: 93643 stood 43 m before the end (10-26e #28), the gap behind the stream came
// ~1 s later; 93795 stood 47 / 42 m before the end (#4, #37). Single changes keep the 10 m. Unset = the car.
double NormalLaneChange::nero_stop_offset() const
{
  const double stock = calculation::calc_stopping_distance(lane_change_parameters_);
  static const double multi = [] {
    const char * v = std::getenv("NERO_LC_MULTI_STOP_OFFSET");
    return v != nullptr ? std::atof(v) : -1.0;
  }();
  // NERO_LC_MULTI_STAND_OFFSET=<m> (streamjoin job 2026-10-27): with two or more changes due, a direction without the
  // rolling wait (NERO_LC_WAIT_DECEL / NERO_LC_SAUDI_DIR: on the car the right changes) stops and starts both changes from
  // a stand at its waiting stop; that stop sits <m> before the first change's latest start instead of
  // NERO_LC_MULTI_STOP_OFFSET. From a stand 2 m before the latest start the first change can only be planned at its
  // minimum length (<= 2 m prepare) and ends at the second change's waiting stop (the 10 m end-of-lane buffer between
  // the changes): the second change then always starts from a second stand (sim c28, 93643: 41986 s 40; field 10-26e #57).
  // With <m> = 10 the stand is where the operator stood (10-26e #28 / #29: 93643 s 19.2, 42.7 m before the end) and the
  // second change comes straight out of the first. The left changes' rolling waits (93795, 93699) keep the 2 m. Unset =
  // NERO_LC_MULTI_STOP_OFFSET for every direction.
  static const double stand = [] {
    const char * v = std::getenv("NERO_LC_MULTI_STAND_OFFSET");
    return v != nullptr ? std::atof(v) : -1.0;
  }();
  if ((multi < 0.0 && stand < 0.0) || !common_data_ptr_ || !nero_two_or_more_due()) {
    return stock;
  }
  // (streamjoin2: only while the change waits for a gap in a passing stream: nero_gap_wait)
  if (stand >= 0.0 && !nero_rolling_wait_dir() && nero_gap_wait()) {
    // NERO_LC_MULTI_ROLL: while a gap is being confirmed (NERO_LC_MIN_SAFE_CYCLES: safe, not yet approved) the robot
    // rolling into its waiting place keeps rolling: the stop moves up to NERO_LC_MULTI_STOP_OFFSET before the latest
    // start (sim c28: braked from 7 to 3.6 km/h during the 0.8 s confirmation, the change then started 2 s later). If
    // the confirmation fails the stop goes back (a stop behind / just ahead of the moving robot: NERO_LC_STOP_COMFORT).
    static const bool roll = [] {
      const char * v = std::getenv("NERO_LC_MULTI_ROLL");
      return v != nullptr && std::atoi(v) > 0;
    }();
    if (roll && multi >= 0.0 && nero_stand_start()) {
      const auto & sc = nero_safe_counts();
      const auto it = sc.find(this);
      if (it != sc.end() && it->second.n >= 1 &&
          std::chrono::steady_clock::now() - it->second.last < std::chrono::milliseconds(500)) {
        return std::min(stock, multi);
      }
    }
    return std::min(stock, stand);
  }
  return multi >= 0.0 ? std::min(stock, multi) : stock;
}


// the car's rolling wait (interface.cpp nero_cap_waiting_velocity) acts for this direction
bool NormalLaneChange::nero_rolling_wait_dir() const
{
  static const int saudi_dir = [] {
    const char * v = std::getenv("NERO_LC_SAUDI_DIR");
    return v != nullptr ? std::atoi(v) : 0;
  }();
  static const double decel = [] {
    const char * v = std::getenv("NERO_LC_WAIT_DECEL");
    return v != nullptr ? std::atof(v) : 0.0;
  }();
  if (decel <= 0.0) {
    return false;
  }
  return saudi_dir == 0 || (saudi_dir == 1 && direction_ == Direction::LEFT) ||
         (saudi_dir == 2 && direction_ == Direction::RIGHT);
}

void NormalLaneChange::nero_note_finished() const
{
  // keepright-3: <gap s> between two changes (NERO_LC_KEEP_RIGHT_GATE field 9) counts from the end of any finished change
  if (nero_kr::param().src == 1 && type_ == LaneChangeModuleType::NORMAL) {
    nero_kr::note_end();
    nero_kr::state(this) = nero_kr::State{};
    if (direction_ == Direction::RIGHT) {  // KRUTURN-1209: the next keep-right change in the window gets its own wait
      nero_kr::kru().wait_since = -1.0;
      nero_kr::kru().gave_back = false;
      nero_kr::kru().end_why.clear();  // ku4: and its own lamp-first request
      nero_kr::kru().late = false;
    }
  }
  // only a change made from the waiting place with two or more changes due is continued by the next one
  if (nero_stand_start()) {
    nero_finish_times()[static_cast<int>(direction_)] = NeroFinish{std::chrono::steady_clock::now(), this};
    if (nero_lc_debug_every("finish_note", 500)) {
      RCLCPP_INFO(logger_, "[NERO_LC_SIGNALLED_PREPARE] change from the waiting place finished (%s)",
        direction_ == Direction::LEFT ? "left" : "right");
    }
  }
}

bool NormalLaneChange::nero_continues_change() const
{
  const auto & m = nero_continuation_map();
  const auto it = m.find(this);
  return it != m.end() && it->second.continues;
}

double NormalLaneChange::nero_roll_arrival_cap(const double dist_to_stop) const
{
  // NERO_LC_MULTI_ROLL (streamjoin job 2026-10-27): while waiting with two or more changes due in a direction without the
  // car's rolling wait, arrive at the waiting stop when the passing target-lane cars (>= 0.5 m/s faster than ego, within
  // 40 m behind / alongside / just ahead) are the change's own front gap ahead of ego's nose there: the car's
  // lane-changing RSS minimum, longitudinal_distance_min_threshold + longitudinal_velocity_delta_time x its speed (3 m +
  // 1.0 s on the car = the operator's ~12 m centre to centre behind d9d99b at steering, 10-26e #28 / #29). The robot then
  // rolls in behind the last of them instead of braking to a stand at its stop (Ahmed 10-27: "without stops"). Every car
  // stays in the safety check; a car following too close behind still makes the robot wait at its stop.
  if (!nero_two_or_more_due() || nero_rolling_wait_dir() || dist_to_stop <= 0.5) {
    return -1.0;
  }
  // only while the change waits for its gap (no safe path, no safe cycle being counted): an approaching robot whose
  // change is already safe is never slowed (sim c56: capped from 15 to 5 km/h for cars the change was safe with, its
  // follower came within 0.28 m)
  {
    const auto & sc = nero_safe_counts();
    const auto it = sc.find(this);
    const bool counting = it != sc.end() && it->second.n >= 1 &&
                          std::chrono::steady_clock::now() - it->second.last < std::chrono::milliseconds(500);
    if (status_.is_safe || counting) {
      return -1.0;
    }
  }
  const double t_need = nero_passing_need(dist_to_stop);
  if (t_need <= 0.0) {
    return -1.0;
  }
  return dist_to_stop / t_need;
}

double NormalLaneChange::nero_passing_need(const double dist_to_stop) const
{
  const auto & rss = lane_change_parameters_->safety.rss_params;
  // a car "passes" when it is faster than the robot's crawl (not its current speed: a slowing robot would count more
  // and more cars as passing)
  static const double crawl = [] {
    const char * c = std::getenv("NERO_LC_MULTI_WAIT_CRAWL");
    return c != nullptr ? std::atof(c) : 0.0;
  }();
  const double v_ego = std::max({0.0, getEgoVelocity(), crawl});
  const double front = common_data_ptr_->bpp_param_ptr->base_link2front;
  double t_need = 0.0;
  const auto consider = [&](const auto & objs) {
    for (const auto & o : objs) {
      const double v = o.initial_twist.linear.x;
      if (v < v_ego + 0.5 || v < 1.0 || o.dist_from_ego < -40.0) continue;
      const double need = dist_to_stop + front + rss.longitudinal_distance_min_threshold +
                          rss.longitudinal_velocity_delta_time * v + 0.5 * o.shape.dimensions.x - o.dist_from_ego;
      if (need > 0.0) t_need = std::max(t_need, need / v);
    }
  };
  consider(filtered_objects_.target_lane_trailing);
  consider(filtered_objects_.target_lane_leading.moving);
  return t_need;
}

std::string NormalLaneChange::nero_passing_behind() const
{
  // the cars clearly passing (faster than max(ego, crawl) + 1.5 m/s, within 40 m behind) that are not yet fully past
  // ego's nose and pass it within 8 s; their id prefixes ("" = none). A car only slightly faster than the crawl is alongside, not passing: the
  // change's own check decides about it (sim c28 slow_alongside: a +0.5 margin held the robot behind a 3 m/s car for 12 s)
  static const double crawl = [] {
    const char * c = std::getenv("NERO_LC_MULTI_WAIT_CRAWL");
    return c != nullptr ? std::atof(c) : 0.0;
  }();
  const double v_ego = std::max({0.0, getEgoVelocity(), crawl});
  const double front = common_data_ptr_->bpp_param_ptr->base_link2front;
  std::string who;
  const auto consider = [&](const auto & objs) {
    for (const auto & o : objs) {
      const double v = o.initial_twist.linear.x;
      if (v < v_ego + 1.5 || o.dist_from_ego < -40.0) continue;
      if (nero_yield_likely_c() > 0.0 && common_data_ptr_->lanes_polygon_ptr) {  // NERO_LC_YIELD_LIKELY (unset: nothing)
        double c_in = 0.0;
        if (nero_trailing_unlikely(*common_data_ptr_->lanes_polygon_ptr, o, c_in)) {
          if (nero_lc_debug_every("yield_likely_roll", 1000)) {
            RCLCPP_INFO(
              logger_,
              "[NERO_LC_YIELD_LIKELY] %s left out of the passing hold: body outside the target lanes, its paths into them at "
              "confidence %.3f < %.2f",
              autoware_utils::to_hex_string(o.uuid).substr(0, 8).c_str(), c_in, nero_yield_likely_c());
          }
          continue;
        }
      }
      // its rear still has to pass ego's nose: only a car that does so within 8 s at the speed difference (sim c28
      // follower_35: c519ee 30 m back at 4.1 m/s held a crawling robot into a stand)
      const double to_pass = front - (o.dist_from_ego - 0.5 * o.shape.dimensions.x);
      if (to_pass <= 0.0 || to_pass / (v - v_ego) > 8.0) continue;
      if (!who.empty()) who += ",";
      std::string id;
      for (const auto b : o.uuid.uuid) {
        char h[3];
        std::snprintf(h, sizeof(h), "%02x", b);
        id += h;
        if (id.size() >= 6) break;
      }
      who += id;
    }
  };
  consider(filtered_objects_.target_lane_trailing);
  consider(filtered_objects_.target_lane_leading.moving);
  return who;
}

bool NormalLaneChange::nero_gap_wait() const
{
  const auto & m = nero_gap_wait_map();
  const auto it = m.find(this);
  return it != m.end() && it->second.seen;
}

bool NormalLaneChange::nero_stand_start() const
{
  const auto & m = nero_stand_start_map();
  const auto it = m.find(this);
  return it != m.end() && it->second;
}

bool NormalLaneChange::nero_two_or_more_due() const
{
  if (!common_data_ptr_) {
    return false;
  }
  const auto & td = common_data_ptr_->transient_data;
  return td.current_dist_buffer.min < 1e6 &&
         td.current_dist_buffer.min >
           td.lane_changing_length.min + lane_change_parameters_->lane_change_finish_judge_buffer + 1e-3;
}

// NERO_LC_STOP_COMFORT=<a m/s2>[,<latch 1>] (routelc job 2026-10-26): a lane-change terminal stop (no safe / no valid path, the
// next change's terminal) that would lie closer than v^2 / 2a ahead of the moving robot, or behind it, is placed at that
// distance instead (never past the hard end given). Field: change 2's waiting stop appeared 2.1 m ahead at 11.4 km/h
// (10-26e #6: -2.50 m/s2; sim o37 -2.65); after a re-engage past the stop it lay behind ego (#38: -2.60 / -3.40). The
// robot then stops comfortably within the 10 m buffer before the terminal start. Stops for objects are not touched.
// latch 1 (mainlc-11, 2026-12-08, Ahmed watching y2_60f la12 1208-185458: "notice it gav up on the uturn sfter the cancel of lane
// change"): the terminal stop of the current lanes, once placed ahead of the moving robot, keeps its place on the map (it was
// recomputed v^2 / 2a ahead of the robot every cycle, so the robot chased it, and it was dropped as soon as the module's own
// stop lay more than 10 m behind): after NERO_LC_ABORT_CLOSER's return near the U-turn the robot rolled past the change's
// terminal start (no candidate exists there) and on to the lanes' end, and stood there 22 s with the left lane free. The latch
// ends when the module's own stop is far enough ahead again, when the robot passes it by > 0.5 m (then a new one), or after 1 s
// unused. Unset field = the car.
// a_reach 3rd field (mainlc-13, 2026-12-08): for the LAST change before the lanes' end (no next change), a new latched stop is
// pulled back to the latest place NERO_LC_TERMINAL_OVERRUN's last-change borrow still reaches (terminal start + finish judge
// buffer - 0.5 - 0.3 m for the stop's overshoot) when the robot can stop there braking <= a_reach m/s2; else the comfort place.
// Why: y2_60f la14 repeat 1208-210339: the closer's return ended 0.7 m before the terminal start at 2.5 m/s, the comfort latch
// (1.0 m/s2) put the stop 3.0 m ahead = 2.1 m past it, beyond the borrow's 1.5 m: no candidate, stranded 30 s with the left lane
// free (Ahmed's U-turn remark again). Unset field = la14 exactly.
namespace
{
struct NeroComfortLatch
{
  bool on{false};
  geometry_msgs::msg::Point p;
  double t{-1.0e9};
};
std::unordered_map<const void *, NeroComfortLatch> & nero_comfort_latches()
{
  static std::unordered_map<const void *, NeroComfortLatch> m;
  return m;
}
}  // namespace

double NormalLaneChange::nero_comfort_stop_arc(
  const double arc_length_to_stop, const PathWithLaneId & path, const double arc_length_hard_end,
  const bool latch, const double arc_reach) const
{
  static const std::pair<double, bool> cfg = [] {
    double a = -1.0;
    int l = 0;
    if (const char * v = std::getenv("NERO_LC_STOP_COMFORT")) {
      std::sscanf(v, "%lf,%d", &a, &l);
    }
    return std::make_pair(a, l > 0);
  }();
  static const double a_reach = [] {
    double a = -1.0;
    int l = 0;
    double r = -1.0;
    if (const char * v = std::getenv("NERO_LC_STOP_COMFORT")) {
      std::sscanf(v, "%lf,%d,%lf", &a, &l, &r);
    }
    return r;
  }();
  const double a_c = cfg.first;
  if (a_c <= 0.0 || path.points.size() < 2) {
    return arc_length_to_stop;
  }
  const double s_ego =
    motion_utils::calcSignedArcLength(path.points, path.points.front().point.pose.position, getEgoPosition());
  const double v = std::max(0.0, getEgoVelocity());
  const double want = s_ego + v * v / (2.0 * a_c);
  const bool use_latch = cfg.second && latch;
  auto & lt = nero_comfort_latches()[this];
  const double now = nero_steady_s();
  if (use_latch && lt.on && now - lt.t > 1.0) {
    lt.on = false;
  }
  if (use_latch && std::isfinite(arc_length_to_stop) && arc_length_to_stop >= want) {
    lt.on = false;  // the module's own stop is far enough ahead again
  }
  // a latched stop still ahead of the robot (or passed by <= 0.5 m) holds, whatever the module's own stop does now
  if (use_latch && lt.on && !(std::isfinite(arc_length_to_stop) && arc_length_to_stop >= want)) {
    const double s_l =
      motion_utils::calcSignedArcLength(path.points, path.points.front().point.pose.position, lt.p);
    if (s_l >= s_ego - 0.5 && s_l <= arc_length_hard_end + 1e-3) {
      lt.t = now;
      if (nero_lc_debug_tick("comfort_latch")) {
        RCLCPP_INFO(
          logger_, "[NERO_LC_STOP_COMFORT] latched stop %.1f m ahead at %.2f m/s (the module's own %.1f m, hard end %.1f m)",
          s_l - s_ego, v, std::isfinite(arc_length_to_stop) ? arc_length_to_stop - s_ego : -999.0,
          arc_length_hard_end - s_ego);
      }
      return s_l;
    }
    lt.on = false;
  }
  // only a stop ahead of the robot or at most 10 m behind it (a re-engage past it, a few cm of creep): a module with no
  // lane change to make (no shift interval) puts its stop at -inf, which upstream leaves off the path
  constexpr double max_behind = 10.0;
  if (arc_length_to_stop >= want || !std::isfinite(arc_length_to_stop) || arc_length_to_stop < s_ego - max_behind) {
    return arc_length_to_stop;
  }
  double out = std::min(want, std::max(arc_length_to_stop, arc_length_hard_end));
  if (use_latch && a_reach > 0.0 && std::isfinite(arc_reach) && out > arc_reach && arc_reach > s_ego + 0.1) {
    const double a_need = v * v / (2.0 * (arc_reach - s_ego));
    if (a_need <= a_reach) {
      if (nero_lc_debug_tick("comfort_reach")) {
        RCLCPP_INFO(
          logger_,
          "[NERO_LC_STOP_COMFORT] last change: stop pulled back %.1f -> %.1f m ahead (the overrun borrow's reach) at %.2f m/s, "
          "braking %.2f m/s2 (<= %.2f)",
          out - s_ego, arc_reach - s_ego, v, a_need, a_reach);
      }
      out = arc_reach;
    } else if (nero_lc_debug_tick("comfort_reach_no")) {
      RCLCPP_INFO(
        logger_, "[NERO_LC_STOP_COMFORT] last change: the borrow's reach %.1f m ahead needs %.2f m/s2 (> %.2f) at %.2f m/s: kept %.1f m",
        arc_reach - s_ego, a_need, a_reach, v, out - s_ego);
    }
  } else if (
    use_latch && a_reach > 0.0 && std::isfinite(arc_reach) && out < arc_reach && arc_reach <= arc_length_hard_end &&
    now - nero_closer_reach_t() < 1.0) {
    // la17 (mainlc-14): right after a closer's return that stopped at this reach (4th field), the new latch keeps that place
    // instead of the nearer comfort place. Why: y2_60f la16 1208-215147: braking 0.2-0.3 m/s2 for the reach over the return, then
    // the latch put the stop 2.0 m ahead (2.6 m short of the reach) at 2.00 m/s -> -1.44 m/s2 over 1 s.
    // la21 (7th field short): the place that return's stop aimed at (short of the reach), or the comfort place where that lies
    // past it (a robot that stands past the aimed place keeps its stop where it stands); never past the reach
    const double aim = nero_closer_reach_aim();
    const double keep = aim > 0.0 ? std::max(out, arc_reach - aim) : arc_reach;
    if (nero_lc_debug_tick("comfort_reach_kept")) {
      RCLCPP_INFO(
        logger_,
        "[NERO_LC_STOP_COMFORT] last change after a closer return: stop kept at the reach %.1f m ahead (comfort place %.1f m) at "
        "%.2f m/s%s",
        keep - s_ego, out - s_ego, v, aim > 0.0 ? " (short: the return's stop place, before the reach)" : "");
    }
    out = keep;
  }
  if (use_latch && out >= s_ego) {
    if (const auto pt = motion_utils::calcLongitudinalOffsetPoint(path.points, 0, out)) {
      lt.on = true;
      lt.p = *pt;
      lt.t = now;
    }
  }
  if (nero_lc_debug_tick("comfort_stop")) {
    RCLCPP_INFO(
      logger_, "[NERO_LC_STOP_COMFORT] stop %.1f m ahead at %.2f m/s -> %.1f m (hard end %.1f m)%s",
      arc_length_to_stop - s_ego, v, out - s_ego, arc_length_hard_end - s_ego, use_latch && lt.on ? " latched" : "");
  }
  return out;
}

void NormalLaneChange::set_stop_pose(
  const double arc_length_to_stop_pose, PathWithLaneId & path, const std::string & reason)
{
  // NERO_LC_DEBUG (log only, routelc job): who puts a stop just ahead of the moving robot
  static const bool nero_debug = std::getenv("NERO_LC_DEBUG") != nullptr;
  if (nero_debug && path.points.size() >= 2 && getEgoVelocity() > 1.0) {
    const double s_ego =
      motion_utils::calcSignedArcLength(path.points, path.points.front().point.pose.position, getEgoPosition());
    const double ahead = arc_length_to_stop_pose - s_ego;
    if (ahead < 6.0 && ahead > -20.0) {
      RCLCPP_INFO(
        logger_, "[NERO_LC] stop '%s' %.2f m ahead at %.2f m/s (%s, valid %d safe %d)", reason.c_str(), ahead,
        getEgoVelocity(), direction_ == Direction::LEFT ? "left" : "right", status_.is_valid_path, status_.is_safe);
    }
  }
  const auto stop_point = utils::insertStopPoint(arc_length_to_stop_pose, path);
  lane_change_stop_pose_ = PoseWithDetailOpt(PoseWithDetail(stop_point.point.pose, reason));
}

void NormalLaneChange::updateStopTime()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto current_vel = getEgoVelocity();

  if (std::abs(current_vel) > lane_change_parameters_->th_stop_velocity) {
    stop_time_ = 0.0;
  } else {
    const double duration = stop_watch_.toc("stop_time");
    // clip stop time
    if (stop_time_ + duration * 0.001 > lane_change_parameters_->th_stop_time) {
      constexpr double eps = 0.1;
      stop_time_ = lane_change_parameters_->th_stop_time + eps;
    } else {
      stop_time_ += duration * 0.001;
    }
  }

  stop_watch_.tic("stop_time");
}

bool NormalLaneChange::check_prepare_phase() const
{
  const auto & route_handler = getRouteHandler();

  const auto check_in_general_lanes =
    lane_change_parameters_->safety.collision_check.enable_for_prepare_phase_in_general_lanes;

  lanelet::ConstLanelet current_lane;
  if (!route_handler->getClosestLaneletWithinRoute(getEgoPose(), &current_lane)) {
    RCLCPP_DEBUG(
      logger_, "Unable to get current lane. Default to %s.",
      (check_in_general_lanes ? "true" : "false"));
    return check_in_general_lanes;
  }

  const auto check_in_intersection =
    lane_change_parameters_->safety.collision_check.enable_for_prepare_phase_in_intersection &&
    common_data_ptr_->transient_data.in_intersection;

  const auto check_in_turns =
    lane_change_parameters_->safety.collision_check.enable_for_prepare_phase_in_turns &&
    common_data_ptr_->transient_data.in_turn_direction_lane;

  return check_in_intersection || check_in_turns || check_in_general_lanes;
}

void NormalLaneChange::update_dist_from_intersection()
{
  auto & transient_data = common_data_ptr_->transient_data;
  const auto & route_handler_ptr = common_data_ptr_->route_handler_ptr;

  if (
    transient_data.in_intersection && transient_data.in_turn_direction_lane &&
    path_after_intersection_.empty()) {
    auto path_after_intersection = route_handler_ptr->getCenterLinePath(
      common_data_ptr_->lanes_ptr->target_neighbor, 0.0, std::numeric_limits<double>::max());
    path_after_intersection_ = std::move(path_after_intersection.points);
    transient_data.dist_from_prev_intersection = 0.0;
    return;
  }

  if (
    transient_data.in_intersection || transient_data.in_turn_direction_lane ||
    path_after_intersection_.empty()) {
    return;
  }

  const auto & path_points = path_after_intersection_;
  const auto & front_point = path_points.front().point.pose.position;
  const auto & ego_position = common_data_ptr_->get_ego_pose().position;
  transient_data.dist_from_prev_intersection =
    calcSignedArcLength(path_points, front_point, ego_position);

  if (
    transient_data.dist_from_prev_intersection >= 0.0 &&
    transient_data.dist_from_prev_intersection <=
      common_data_ptr_->lc_param_ptr->backward_length_from_intersection) {
    return;
  }

  path_after_intersection_.clear();
  transient_data.dist_from_prev_intersection = std::numeric_limits<double>::max();
}

// NERO_LC_FIX_11599: port of upstream #11599 (called by LaneChangeInterface::check_transit_failure only when set).
bool NormalLaneChange::is_ego_in_current_or_target_lanes() const
{
  lanelet::ConstLanelet current_lane;
  if (!common_data_ptr_->route_handler_ptr->getClosestLaneletWithinRoute(
        common_data_ptr_->get_ego_pose(), &current_lane)) {
    return false;
  }

  const auto & current_lanes = get_current_lanes();
  const auto in_current =
    utils::lane_change::is_lanelet_in_lanelet_collections(current_lanes, current_lane);

  if (in_current) {
    return true;
  }

  const auto & target_lanes = get_target_lanes();
  const auto in_target =
    utils::lane_change::is_lanelet_in_lanelet_collections(target_lanes, current_lane);

  return in_target;
}

// NERO_LC_FIX_12280: port of upstream #12280 (enable_path_miss_detection is false unless the switch is set).
bool NormalLaneChange::hasMissedLaneChangePath() const
{
  if (!lane_change_parameters_->enable_path_miss_detection) {
    return false;
  }

  if (status_.lane_change_path.path.points.empty()) {
    return false;
  }

  const auto & current_pose = getEgoPose();
  const auto & path_points = status_.lane_change_path.path.points;

  // Check lateral deviation from planned path
  const auto lateral_deviation =
    autoware::motion_utils::calcLateralOffset(path_points, current_pose.position);

  const auto dynamic_lateral_threshold = [this]() -> double {
    const double ego_velocity = getEgoVelocity();

    const std::vector<double> velocity_points =
      lane_change_parameters_->path_miss_velocity_points;  // m/s
    const std::vector<double> lateral_thresholds =
      lane_change_parameters_->path_miss_lateral_thresholds;

    const double lateral_threshold = autoware::interpolation::lerp(
      velocity_points, lateral_thresholds,
      std::clamp(ego_velocity, velocity_points.front(), velocity_points.back()));

    return lateral_threshold;
  }();

  // Check if lateral deviation exceeds threshold
  if (std::abs(lateral_deviation) > dynamic_lateral_threshold) {
    RCLCPP_WARN(
      logger_, "Path miss detected: lateral deviation %.2f > threshold %.2f",
      std::abs(lateral_deviation), dynamic_lateral_threshold);
    return true;
  }

  // Check longitudinal deviation - if ego has passed the end but is not in target lane
  const auto dist_to_end = utils::getSignedDistance(
    current_pose, status_.lane_change_path.info.shift_line.end, get_target_lanes());

  if (dist_to_end < -lane_change_parameters_->path_miss_threshold_longitudinal) {
    // Passed end pose significantly
    const auto & target_lanes_poly = common_data_ptr_->lanes_polygon_ptr->target;

    const auto ego_footprint = utils::lane_change::get_ego_footprint(
      current_pose, common_data_ptr_->bpp_param_ptr->vehicle_info);
    const auto ego_in_target_lane = !boost::geometry::disjoint(target_lanes_poly, ego_footprint);

    if (!ego_in_target_lane) {
      RCLCPP_WARN(
        logger_, "Path miss detected: passed end pose by %.2f but ego footprint not in target lane",
        std::abs(dist_to_end));
      return true;
    }
  }

  return false;
}
}  // namespace autoware::behavior_path_planner
