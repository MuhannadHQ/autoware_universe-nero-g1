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

// keepright-2 (2026-12-08, KEEPRIGHT_DESIGN.md, Ahmed 29 Nov: "the safest thing where it check moment by moment and move slowly"):
// the REAR VIEW METER of the keep-right gate. See src/nero_kr.cpp for the rules.

#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_KR_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_KR_HPP_

#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <lanelet2_core/primitives/Lanelet.h>

#include <chrono>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner::nero_kr
{
// NERO_LC_KEEP_RIGHT_GATE="<min_end>,<lead_dv>,<lead_m>,<lead_t>[,<src>,<margin m>,<v_min m/s>,<lean s>,<gap s>,<steady s>,<request margin m>]" (fields 5-11 new;
// the first four parsed in scene.cpp as before). src 0 / unset = the fixed 40 m rear view (the car); 1 = the meter's view (+ the
// minimum speed, the drift before the line and the time between two changes); 2 = the meter is measured and logged, the gate
// keeps 40 m (log-only). <steady s> (src 1, keepright-4): the keep-right change is REQUESTED only after the gate passed without a
// break for that long (no lamp flicker from a view that comes and goes); once requested the per-cycle verdict still gives the drift
// back at once. <request margin m> (keepright-4): during that streak the view must also exceed S_crit by this much (one 2 m cell:
// a view on the knife edge, 28 <-> 32 m against 30.6 m from one cycle to the next, gave a 0.2 s lamp blip); the give-back
// keeps S_crit itself (hysteresis: harder to start than to keep).
// 12th field <junction fit 0|1> (KRUTURN ku4, kruturn/DESIGN.md section 9; unset / 0 = the car): the lean is taken only while it can
// still become a crossing before the next junction / crosswalk / traffic light, and a held lean is given back by its ramp the moment
// it no longer can (struct Fit below), instead of being held into the stock "near regulatory element" cancel, which dropped it at
// once (the gentle-cancel survey's "Dd": run 1209-203504, lean 0.81 m, path jump 0.76-0.91 m, command -3.09 m/s2). NERO_LC_KR_UTURN
// switches the same test on inside its window.
// 13th field <view hold s> (mainlc-38 KRVIEW-1210; unset / 0 = the car): a lean that is OUT, and its waiting change, are given back
// for a rear view (meter) block only once that block has lasted this long (run 1210-151312: ONE cycle of 24.0 m between 32.0 m
// readings gave the held lean back after a U-turn, the crossing then no longer fitted before the junction). A new lean, the request
// and the crossing (nero_kr_hold_approval) still read the gate every cycle: a short dip delays the crossing, it never starts one.
// NERO_LC_REAR_METER="<free max>,<occupied min>,<max grid age s>,<range m>,<cell m>,<edge m>,<markers 0|1>" (meter internals;
// unset = the defaults below).
struct Param
{
  int src{0};
  double margin{2.0};
  double v_min{4.5};
  double lean_s{3.0};
  double gap_s{3.0};
  double steady_s{1.0};
  double req_margin{2.0};
  int fit{0};
  double view_hold_s{0.0};  // 13th field (KRVIEW-1210)
  int free_max{5};
  int occ_min{65};
  double max_age{0.4};
  double range{60.0};
  double cell{2.0};
  double edge{0.25};
  int markers{0};
};
const Param & param();

// one sample of the strip (map frame) and what the meter made of it
enum class Cls : int {
  FREE = 0,        // grid value <= free_max: lidar evidence <= 1 frame old
  OBJECT = 1,      // an occupied cell inside a tracked object (the seen-car rules judge it)
  COVERED = 2,     // behind a tracked object in the target lane (a car there must pass it first)
  UNKNOWN = 3,     // no fresh evidence
  UNTRACKED = 4,   // an occupied cell with no tracked object: maybe a car not yet tracked
  SHADOW = 5,      // behind a tracked object outside the target lane (as seen from the top lidar)
  OFF = 6,         // off the grid, or no mapped lane behind
};
struct Sample
{
  double x, y;
  Cls c;
};
struct Result
{
  double view{0.0};           // [m] behind ego's rear along the target lane, margin applied (0 = none)
  double first_unseen{0.0};   // [m] where the first unseen 2 m cell starts (no margin)
  std::string why;            // what ended the view
  double grid_age{-1.0};      // [s]
  int cells_seen{0};
  int cells{0};
  int branches{0};
  std::vector<Sample> samples;  // for the markers (only when param().markers)
};

struct Obj
{
  geometry_msgs::msg::Pose pose;
  double lx, ly, h;  // box length / width / height
  double v;          // speed [m/s]
  std::string id;
};

// grid: the planner's occupancy grid (may be null); chains: the target lane behind ego, one forward-ordered lanelet sequence per
// branch, each ending with the target lanelet beside ego; ego: the base_link pose; rear: the rear overhang; now: the planner clock.
Result measure(
  const nav_msgs::msg::OccupancyGrid * grid, const rclcpp::Time & now, const std::vector<lanelet::ConstLanelets> & chains,
  const geometry_msgs::msg::Pose & ego, double rear_overhang, const std::vector<Obj> & objs);

// the time since the last keep-right change ended (finished or given back), seconds (large when none)
double since_last_end();
void note_end();

// per lane change instance: the drift before the line (src 1)
struct State
{
  bool kr{false};          // this instance is a keep-right change
  bool taken{false};       // the drift (hug) is taken
  bool returning{false};   // the view dropped: the drift is given back, the lamp is off, then the change is cancelled
  double ego_lat{0.0};     // ego's offset toward the target lane [m]
  double signal{0.0};      // the hug level [m]
  std::chrono::steady_clock::time_point taken_since{};
  std::chrono::steady_clock::time_point last{};
  std::string block_why;   // the gate's verdict this cycle ("" = passes)
  double view{0.0};        // the gate's rear view this cycle [m] (src 1: the meter's)
  double need{0.0};        // S_crit this cycle [m]
  bool lead_soon{false};   // rule (a) would hold at the crossing (the request waits)
  double lead_soon_d{-1.0};
  double reg_soon_d{-1.0};  // >= 0: a regulatory element this close comes before the drift and the crossing (the request waits)
  bool fit_ok{true};       // ku4 (junction fit; true when the test is off): a lean + crossing still fits before the next junction
  std::string fit_why;     // ku4: this change's lean was given back for the junction (why); cleared when a lean is taken
  std::string chains;      // the meter's lanes behind, nearest first, branches split by " | " (log)
};
State & state(const void * inst);

// KRUTURN-1209 (mainlc-30, kruturn/DESIGN.md; Ahmed 12-09 17:20: "after taking the uturn i want the vehicle to start to keep right right
// after taking the uturn"). NERO_LC_KR_UTURN="<on>,<win s>,<wait s>,<slow>" (unset / 0 = the car). For <win s> after the robot left a
// U-turn lanelet (turn_direction left / right whose centre line turns >= 120 deg) with its heading along its lane, the keep-right
// change (src 1) is requested LAMP FIRST: the right lamp goes on at the exit and the robot keeps its lane centre while the gate's
// verdict is a waiting kind (rear view, speed, a seen car behind) or a junction is near; the lean is taken only once the full gate
// passed <steady s>, and the crossing keeps every rule it has (the gate every cycle, the lean held <lean s>, not near a regulatory
// element). A wait ends after <wait s> (then the normal rules until the next U-turn), at once for a slower car ahead in the target
// lane (rule (a)). <slow> 1: below the keep-right minimum speed the gate passes only with the rear view >= S_crit + the request
// margin (0 = the floor as it is). No view is remembered or modelled: the crossing is judged on the live meter alone.
// ku4 / ku5 (kruturn/DESIGN.md section 9): NERO_LC_KR_UTURN="<on>,<win s>,<wait s>,<slow>,<fit s>,<far 0|1>".
// <fit s> (0; -2 .. 10) = the spare driving time of the junction test (struct Fit) when a lean is started (a held lean is kept with
// min(0.5 s, <fit s>)). A wait has ONE end (nero_kr_cancel_ready): the reason is latched, the lean goes back to the lane centre by
// its ramp with the lamp on, then the lamp goes off and the change is cancelled. <wait s> ends a wait only on an unseen-view kind
// of hold; while the gate passes, or holds for a SEEN car behind in the target lane that is closing (it is passing: the seen-car
// rule, or its shadow on the rear view; not the robot's own follower), and a lean + crossing still fits before the next junction,
// the wait goes on, at most to the window's end. One lamp-first request per U-turn exit (and per finished change): after a wait
// ended any other way, a request of the same window comes with the lean (the gate passed <lean s>, the fit of a new lean).
// <far> (1; ku5): in the window the held lean's "car beside" / "car closing behind" rules (NERO_LC_WAIT_STEADY) place a car that is
// behind the START of the target lanes where it is (the module's own distance along the robot's lanes) instead of at that start:
// lanelet arc coordinates clamp there, and the target lanes of a change start at the end of the junction just passed (run
// 1209-222528 33.19 s: a 40 km/h car 52 m behind, at the map's edge, read as 8 m behind -> "closing ... within 3 s of ego", the
// first lean given back). 0 = WAIT_STEADY's distance as on the car.
struct KruParam
{
  bool on{false};
  double win_s{45.0};
  double wait_s{20.0};
  bool slow{true};
  double fit_s{0.0};
  bool far{true};
};
// ku4: can the lean still become a crossing before the next regulatory element? need = lean + cross + v x <margin s>:
// lean = the way the lean still takes before the approval (a new lean: its ramp max(8 m, 1.5 e / tan <NERO_LC_WAIT_STEADY_DEG>)
// to the level, at least v x <lean s>; a taken one: v x the rest of <lean s>, or the ramp for what is missing beyond the 0.15 m
// the approval allows); cross = the shortest change the candidate search can build now (its own prepare and lane-changing metrics
// at this speed, from the lean level), at least the stock prepare length (inside it the approval is held anyway). At 5.56 m/s on
// a 3.5 m lane: 28.3 + 26.8 = 55.1 m for a new lean (run 1209-221526: the search's last candidate 29.2 m before the junction at
// 144.9 m, none at 25.9 m; run 1209-220859: the robot within 0.16 m of the lean level 26.7 m after "lean taken"). A taken lean's
// measured rest is read less 0.6 s of way for the robot's response (ku5, nero_kr_fit).
struct Fit
{
  bool ok{true};
  bool reg{false};      // a regulatory element is ahead (or the robot is in one) and the test applies
  double to_reg{0.0};   // [m] to it (negative inside it)
  double lean{0.0};
  double cross{0.0};
  double need{0.0};
};
const KruParam & kru_param();
// the robot's window after its last U-turn (one robot: global), times = the odometry stamp [s]
struct Kru
{
  double t_tick{-1.0};      // the last cycle looked at
  double t_in{-1.0};        // the last cycle inside a U-turn lanelet
  double t_exit{-1.0};      // the cycle the robot was out of it with its heading along its lane: the window opens
  long uturn_id{0};
  bool spent{false};        // a lamp-first wait ran out: the normal rules until the next U-turn
  double wait_since{-1.0};  // the lamp-first request standing now (-1: none)
  bool gave_back{false};    // a lean of this wait was given back: the next one needs the gate passing <lean s>, or the margin
  double wait_seen{-1.0};   // the last cycle that request stood (asked for, or its waiting change kept)
  int cont{0};              // re-created instances that went on with this wait at once (at most 5)
  bool close_logged{false};
  // ku4
  std::string end_why;      // the wait is ending (why): the lean goes back by its ramp with the lamp on, then lamp off + cancelled
  bool end_spent{false};    // ... and no lamp-first request again until the next U-turn
  bool late{false};         // a wait of this window ended without a change: a later request comes with the lean (not lamp first)
  double out_seen{-1.0};    // the last cycle the standing wait's robot was out of its lane centre (lean held, or coming back)
  double over_log{-1.0};
};
Kru & kru();
bool kru_open(double now);  // the window is open at odometry time <now>
// one lane change instance in the window: this cycle's verdict kind and the steady counters
struct KruInst
{
  double last{-1.0};        // the cycle these were written
  int kind{0};              // 0 the gate passes, 1 a waiting kind, 2 the time between two changes, 3 a slower car ahead (rule (a)),
                            // 4 (ku4 / ku5) a waiting kind too: a SEEN car behind in the target lane is closing inside its S_crit
                            // (it is passing; the seen-car rule or its shadow on the view): <wait s> does not end on it
  bool lead_soon{false};
  double a_since{-1.0};     // rule (a) and its look-ahead clear since
  double pass_since{-1.0};  // the full gate passing (the lean's conditions) since
};
KruInst & kru_inst(const void * inst);

rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr & marker_pub();
void publish_markers(
  const Result & r, const geometry_msgs::msg::Pose & ego, const rclcpp::Time & now, double need, const std::string & verdict,
  const State * st);
}  // namespace autoware::behavior_path_planner::nero_kr

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_KR_HPP_
