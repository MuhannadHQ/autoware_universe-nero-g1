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
  std::string chains;      // the meter's lanes behind, nearest first, branches split by " | " (log)
};
State & state(const void * inst);

rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr & marker_pub();
void publish_markers(
  const Result & r, const geometry_msgs::msg::Pose & ego, const rclcpp::Time & now, double need, const std::string & verdict,
  const State * st);
}  // namespace autoware::behavior_path_planner::nero_kr

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_KR_HPP_
