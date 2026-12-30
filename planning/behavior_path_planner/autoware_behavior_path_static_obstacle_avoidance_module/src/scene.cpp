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

#include "autoware/behavior_path_static_obstacle_avoidance_module/scene.hpp"
#include "autoware/behavior_path_planner_common/utils/nero_geom_fast.hpp"  // NERO_BPP_GEOM_FAST (trjrate-2)
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"  // NERO_BPP_PROJ_FAST

#include "nero_proj.hpp"
#include "nero_squeeze.hpp"  // NERO_SOA_SQUEEZE (mainlane-12)
#include "nero_room.hpp"  // NERO_SOA_TURN_ENTRY_HARD (turnenv)
#include "nero_side_fast.hpp"  // NERO_SOA_SIDE_FAST (sideperf_1117)

#include "autoware/behavior_path_planner_common/interface/scene_module_visitor.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/traffic_light_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/debug.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/utils.hpp"

#include <autoware/interpolation/spline_interpolation.hpp>
#include <autoware/motion_utils/trajectory/interpolation.hpp>
#include <autoware_lanelet2_extension/regulatory_elements/road_marking.hpp>
#include <autoware_lanelet2_extension/regulatory_elements/speed_bump.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <autoware_utils/math/unit_conversion.hpp>  // NERO_SOA_EGO_ANCHOR
#include <boost/geometry/algorithms/area.hpp>  // NERO_SOA_SIDE_LANE debug
#include <boost/geometry/algorithms/convex_hull.hpp>
#include <magic_enum.hpp>
#include <tf2/utils.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Lanelet.h>  // NERO_SOA_TURN_EXIT_ROOM
#include <boost/geometry/algorithms/correct.hpp>  // NERO_SOA_TURN_EXIT_ROOM
#include <boost/geometry/algorithms/envelope.hpp>
#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/geometry/algorithms/within.hpp>
#include <lanelet2_core/primitives/BasicRegulatoryElements.h>
#include <autoware_utils/system/time_keeper.hpp>

#include <algorithm>
#include <chrono>
#include <deque>  // NERO_SOA_SIDE_LANE
#include <map>  // NERO_SOA_FRAG_STAND
#include <mutex>  // NERO_SOA_FRAG_STAND
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>  // NERO_SOA_TURN_EXIT_ROOM memo
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace utils::static_obstacle_avoidance::nero_frag
{
// utils.cpp (NERO_SOA_AMBIGUOUS_FRAGMENT): the switch is set; false for a vehicle that carries an UNKNOWN fragment's
// standing history and whose approved shift does not keep its hard margin
bool on();
bool debug();
bool carried(const ObjectData & o);
bool keepApprovedShortcut(
  const ObjectData & o, const double approved_shift, const double vehicle_width,
  const std::shared_ptr<AvoidanceParameters> & parameters);
bool keepsHardMargin(
  const ObjectData & o, const double approved_shift, const double vehicle_width,
  const std::shared_ptr<AvoidanceParameters> & parameters);
}  // namespace utils::static_obstacle_avoidance::nero_frag

// nero soa-1: NERO_SOA_FRAG_STAND=<stand s>[,<debug>] (Area 2 fix 4, 11-15 B2): NERO_SOA_AMBIGUOUS_FRAGMENT's stop holds a
// carried vehicle until a registered line keeps its hard margin + approved_tol_m. Standing at that stop, the line that would add
// the missing centimetres is an opposite-direction candidate (from the robot's ~0 shift toward the registered shift), which stock
// isReady() holds until the robot has moved half-way onto the registered shift - it cannot move sideways while held: a stand for
// good (B2 with the envelope cap: approved 0.17 m, needs 0.22 m incl. the 0.1 m tolerance, stood 29.5 s). Once the robot has
// stood >= <stand s> at this stop AND the approved shift keeps the class hard margin without the tolerance, the stop releases
// (latched for that vehicle while the approved shift keeps the hard margin; the robot then drives the registered line and the
// generator's extra centimetres follow as it moves). A line that does not keep the hard margin keeps the stop. Unset = the car.
namespace nero_frag_stand
{
struct Cfg
{
  bool on{false};
  double stand_s{1.0};
  int debug{0};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg o;
    const char * e = std::getenv("NERO_SOA_FRAG_STAND");
    if (e == nullptr || *e == '\0') return o;
    double a = 0.0;
    int d = 0;
    const int n = std::sscanf(e, "%lf,%d", &a, &d);
    if (n < 1 || !(a >= 0.0)) return o;
    o.on = true;
    o.stand_s = a;
    if (n >= 2) o.debug = d;
    RCLCPP_INFO(
      rclcpp::get_logger("static_obstacle_avoidance"),
      "[NERO_SOA_FRAG_STAND] on: release the fragment stop after %.1f s standing when the approved line keeps the hard margin",
      o.stand_s);
    return o;
  }();
  return c;
}
std::mutex g_mtx;
std::map<const void *, double> g_stand_since;                         // per module instance: ego standing since (s)
std::map<const void *, std::set<std::string>> g_released;             // per module instance: released vehicle ids
std::map<const void *, std::set<std::string>> g_creep;                // per module instance: creeping toward the near end
}  // namespace nero_frag_stand
// the id the fragment loop of this cycle lets creep (set and read in the same cycle, same thread)
thread_local std::string nero_frag_creep_id;

// nero soa-2 (2026-11-16, Area 2 of the 11-15 drive, case B8: a waste container read PEDESTRIAN made a 1.5 m shift in a 3 m
// lane; the body went 0.41 m into the next lane in front of cars coming from behind at 50-63 km/h).
// NERO_SOA_SIDE_LANE=<x_out m>[,<in_lane 0|1>[,<pause 0|1>[,<t_hard s>[,<debug>]]]] (unset / x_out <= 0 = the car):
//  A  the shift-side safety check of a plan whose body LEAVES the lane uses lateral_distance_max_threshold >= x_out (upstream's
//     default 2.0; the car's 0.4 was tuned 10-18 for in-lane nudges) for every moving, not oncoming object that is not
//     entirely ahead of ego's front (the cars ego would move out in front of); front / oncoming / standing objects as stock.
//  B  (in_lane) a plan whose body stays in the lane judges those objects by time-matched bodies + the stock lateral margin
//     only (no RSS longitudinal distance: it protects a car ego cuts in front of; an in-lane nudge cuts in front of nobody,
//     and a fast car's ~100 m RSS box along its own heading swept into ego's lane: soa-1's f6 yield on a 0.5 m nudge).
//  C  (pause) once the move out has begun (isShifted) with the body still in its lane and A's object unsafe: hold the
//     shift at the in-lane limit (overtake v6's pause machinery), pass at it if it keeps every target's hard margin (max
//     over t_hard s: label flicker), else stop before the target (gently where possible, never above 2.5 m/s2: else stock);
//     resume after 1 s with no A-type unsafe object.
namespace nero_side
{
struct Cfg
{
  bool on{false};
  double x_out{2.0};
  bool in_lane{true};
  bool pause{true};
  double t_hard{3.0};
  int debug{0};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg o;
    const char * e = std::getenv("NERO_SOA_SIDE_LANE");
    if (e == nullptr || *e == '\0') return o;
    double x = 0.0, t = 3.0;
    int in = 1, pa = 1, d = 0;
    const int n = std::sscanf(e, "%lf,%d,%d,%lf,%d", &x, &in, &pa, &t, &d);
    if (n < 1 || !(x > 0.0)) return o;
    o.on = true;
    o.x_out = x;
    if (n >= 2) o.in_lane = in > 0;
    if (n >= 3) o.pause = pa > 0;
    if (n >= 4 && t >= 0.0) o.t_hard = t;
    if (n >= 5) o.debug = d;
    RCLCPP_INFO(
      rclcpp::get_logger("static_obstacle_avoidance"),
      "[NERO_SOA_SIDE] on: x_out %.2f m (plan leaving the lane, cars behind / alongside), in-lane plans without RSS's "
      "longitudinal terms %d, pause at the in-lane limit %d, hard margin kept %.1f s, debug %d",
      o.x_out, o.in_lane, o.pause, o.t_hard, o.debug);
    return o;
  }();
  return c;
}
std::mutex g_mtx;
// per module instance, per object id: (time, |hard-margin shift|) of the last t_hard s
std::map<const void *, std::map<std::string, std::deque<std::pair<double, double>>>> g_need;
}  // namespace nero_side

// nero soa-2 (Area 2 B5, 11-15 14:49:58): NERO_SOA_DEFICIT_STOP=<max deficit m>[,<debug>] (unset = the car). A NEED_DECELERATION
// stop target whose hard-margin deficit (the shift that keeps its class hard margin minus the shift the robot's line already
// has at it) is at most <max deficit> (0.2 = the vehicle hard margin 0.3 minus obstacle_stop's 0.1: the robot's line still
// clears what obstacle_stop guards) gets its stop where a nominal stop (-1.0 m/s2, 0.5 m/s3) ends, never harder than the
// module's hard constraints (-1.5 m/s2, 1.0 m/s3) and never past the target's near end - front - 1.0 m; stock ("reliable":
// the module's own stop line, comfort ignored) for bigger deficits or when even that does not fit. B5: a standing truck's
// FALSE-speed rows put its corner 0.13 m into the hard margin 8.7 m ahead -> stop at the module's line 1.2-2.1 m ahead,
// -2.9 / -4.0 m/s2.
namespace nero_deficit
{
struct Cfg
{
  bool on{false};
  double max_deficit{0.2};
  int debug{0};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg o;
    const char * e = std::getenv("NERO_SOA_DEFICIT_STOP");
    if (e == nullptr || *e == '\0') return o;
    double d = 0.0;
    int dbg = 0;
    const int n = std::sscanf(e, "%lf,%d", &d, &dbg);
    if (n < 1 || !(d > 0.0)) return o;
    o.on = true;
    o.max_deficit = d;
    if (n >= 2) o.debug = dbg;
    RCLCPP_INFO(
      rclcpp::get_logger("static_obstacle_avoidance"),
      "[NERO_SOA_DEFICIT] on: a NEED_DECELERATION stop for a hard-margin deficit <= %.2f m is placed where a nominal stop ends "
      "(<= the module's hard constraints, before the target), debug %d",
      o.max_deficit, o.debug);
    return o;
  }();
  return c;
}
}  // namespace nero_deficit

namespace
{
// NERO_SOA_AMBIGUOUS_FRAGMENT: the stop before a carried vehicle (see updateEgoBehavior), kept while that vehicle comes
// toward the robot (a car first seen as a fragment that pulls out toward it is no longer a static target)
struct NeroFragStop
{
  unique_identifier_msgs::msg::UUID id;
  geometry_msgs::msg::Point at;
};
std::optional<NeroFragStop> nero_frag_stop;

bool isDrivingSameLane(
  const lanelet::ConstLanelets & previous_lanes, const lanelet::ConstLanelets & current_lanes)
{
  std::multiset<lanelet::Id> prev_ids{};
  std::multiset<lanelet::Id> curr_ids{};
  std::multiset<lanelet::Id> same_ids{};

  std::for_each(
    previous_lanes.begin(), previous_lanes.end(), [&](const auto & l) { prev_ids.insert(l.id()); });
  std::for_each(
    current_lanes.begin(), current_lanes.end(), [&](const auto & l) { curr_ids.insert(l.id()); });

  std::set_intersection(
    prev_ids.begin(), prev_ids.end(), curr_ids.begin(), curr_ids.end(),
    std::inserter(same_ids, same_ids.end()));

  return !same_ids.empty();
}

// NERO_SOA_DRIVABLE_MERGE=1 (SOA14, mainlane-6 2026-11-11): the drivable lanes of this module combined with the previous
// module's. Stock combineDrivableLanes matches lanes by lanelet id AND bound ids. The lane change hands over EXPANDED copies of
// its lanes (drivable_area_left/right_bound_offset 0.2 / 0.1: new bound ids), so when this module runs on an approved lane
// change none of its lanes match: the lane change's lanes from its second element on are appended BEHIND this module's,
// e.g. [93795|93828,93834|93840] [140954|...|140951] [140436] [93795||93828] [140954||140953]. The manager's
// cutOverlappedLanes then finds 93795 / 93828 twice (two or more elements apart), keeps the elements before the second copy
// and cuts the path to the first ones it meets in order: only the path's piece on 140436, which ends where 93795 begins. With
// the robot standing at the start of 93795 (s 3.0-3.5, the G1 waiting place after the right turn) the path ended 3.0-5.2 m
// BEHIND it -> planning_validator "too far from ego in longitudinal direction" -> emergency-stop MRMs at standstill
// (11-01 15:55 x2, 11-03 14:30, 11-08 13:54-13:55 x6; reproduced in logsim w110802, mainlane-6). Upstream main the same.
// Acts only when the stock result would make that cut end the path less than 1 m ahead of the robot (emulated by lanelet
// id with the first split duplicate as the overlap index: the manager's polygon test never finds a later one); then the
// lanes are merged by lanelet id (an expanded copy is the same lanelet) and the previous module's elements before the
// first one this module shares are kept in front (road order). Every other cycle: the stock result (the car).
bool nero_soa_drivable_merge()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_SOA_DRIVABLE_MERGE");
    return v != nullptr && std::atoi(v) > 0;
  }();
  return on;
}

// NERO_SOA_DRIVABLE_MERGE_AHEAD=<m> (mainlane-17 2026-11-15, needs NERO_SOA_DRIVABLE_MERGE=1): the same merge also when the stock result
// would make the manager's cut drop path AHEAD of the robot within <m> (the cut end >= 1 m before the path's end). 11-08 13:57 KRS change 1
// (field window replay, 2 of 2 runs): lane_change_right approved 4.6 m before the 91174|93732 pair, static avoidance running on it ->
// the cut ended the path at the end of 148829, 4.9 m ahead, fixed in the map; SOA14's 1 m trigger let that stub live 0.9 s -> the velocity
// smoother stopped at its end: cmd -4.6 m/s2 at 4.3 m/s with no planning factor (and every module behind it saw a 5 m path). Unset (or
// <= 1) = the car (SOA14's 1 m trigger only).
double nero_soa_drivable_merge_ahead()
{
  static const double v = [] {
    const char * e = std::getenv("NERO_SOA_DRIVABLE_MERGE_AHEAD");
    return e ? std::max(1.0, std::atof(e)) : 1.0;
  }();
  return v;
}

std::vector<lanelet::Id> neroDrivableIds(const DrivableLanes & d)
{
  std::vector<lanelet::Id> ids{d.right_lane.id(), d.left_lane.id()};
  for (const auto & m : d.middle_lanes) ids.push_back(m.id());
  return ids;
}

bool neroSharesLanelet(const DrivableLanes & a, const DrivableLanes & b)
{
  const auto ia = neroDrivableIds(a);
  const auto ib = neroDrivableIds(b);
  return std::any_of(ia.begin(), ia.end(), [&ib](const auto id) {
    return std::find(ib.begin(), ib.end(), id) != ib.end();
  });
}

// true if one lanelet id is held by two elements at least two apart (what getOverlappedLaneletId always reports)
bool neroHasSplitDuplicate(const std::vector<DrivableLanes> & lanes)
{
  for (size_t i = 0; i + 2 < lanes.size(); ++i) {
    for (size_t j = i + 2; j < lanes.size(); ++j) {
      if (neroSharesLanelet(lanes.at(i), lanes.at(j))) return true;
    }
  }
  return false;
}

// the manager's cutOverlappedLanes (Step 1 / Step 2) emulated by lanelet id, with the first split duplicate as the overlap
// index; returns the index of the last path point it keeps (nullopt: nothing kept or no split duplicate)
std::optional<size_t> neroLastPointKeptByCut(
  const PathWithLaneId & path, const std::vector<DrivableLanes> & lanes, bool & has_dup)
{
  has_dup = false;
  size_t j_dup = lanes.size();
  for (size_t j = 2; j < lanes.size() && j_dup == lanes.size(); ++j) {
    for (size_t i = 0; i + 2 <= j; ++i) {
      if (neroSharesLanelet(lanes.at(i), lanes.at(j))) {
        j_dup = j;
        break;
      }
    }
  }
  if (j_dup == lanes.size()) return std::nullopt;
  has_dup = true;
  const auto in_lanes = [](const DrivableLanes & d, const auto & p) {
    const auto ids = neroDrivableIds(d);
    return std::any_of(p.lane_ids.begin(), p.lane_ids.end(), [&ids](const auto id) {
      return std::find(ids.begin(), ids.end(), id) != ids.end();
    });
  };
  size_t start = path.points.size();
  for (size_t i = 0; i < path.points.size() && start == path.points.size(); ++i) {
    for (size_t k = 0; k < j_dup; ++k) {
      if (in_lanes(lanes.at(k), path.points.at(i))) {
        start = i;
        break;
      }
    }
  }
  std::optional<size_t> last;
  std::set<size_t> kept;
  for (size_t k = 0; k < j_dup; ++k) {
    for (size_t i = start; i < path.points.size(); ++i) {
      if (in_lanes(lanes.at(k), path.points.at(i)) && kept.count(i) == 0) {
        kept.insert(i);
        last = i;
        continue;
      }
      start = i;
      break;
    }
  }
  return last;
}

// lateavoid (2026-11-26) NERO_SOA_TURN_EXIT_ROOM=<back_m>[,<min_cover>] (unset / 0 = stock): room at a turn's exit.
// A turn lanelet (turn_direction) has no neighbour lanelet, so static avoidance's drivable area there ends at its own bound: a car
// standing just inside the exit lane (23 Nov 14:58 #19: CAR 7d1a 3 m into 22034 after right turn 1444014) needs a shift that must
// begin inside the turn, and isValidShiftLine refused it every cycle ("bound 1.47 m < 1.50 at shift 1.19") until obstacle_stop
// stood the robot. Upstream's answer is the map's intersection_area polygon (#4206, use_intersection_areas); the Izdihar map has
// none. This gives the turn the same room from the map's own lanelets: when the exit lane E has a neighbour (opposite or
// same-direction lane) on a side where the turn T has none, T's edge on that side becomes T's bound up to a point P <back_m>
// before its end, then straight to the near corner Q of that neighbour's mouth (where its bound meets the junction). The room
// (the triangle P .. T's end .. Q) is used only if it lies beside T, is >= <min_cover> covered by other lanelets of the map
// (junction lanelets: it is road per the map), and the neighbour is not a lanelet the robot came from (U-turns). P moves toward
// the end until the room passes. Built from existing map points (their ids kept); the map is not changed. A map intersection_area
// on T takes precedence (T skipped). NERO_SOA_TURN_EXIT_DEBUG=1 logs every room given.
namespace nero_te
{
struct Cfg
{
  bool on{false};
  double back_m{8.0};
  double min_cover{0.95};
  double max_gap_m{6.0};
  bool debug{false};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg k;
    const char * v = std::getenv("NERO_SOA_TURN_EXIT_ROOM");
    if (v != nullptr && std::atof(v) > 0.0) {
      k.on = true;
      k.back_m = std::atof(v);
      const char * comma = std::strchr(v, ',');
      if (comma != nullptr && std::atof(comma + 1) > 0.0) k.min_cover = std::atof(comma + 1);
    }
    k.debug = std::getenv("NERO_SOA_TURN_EXIT_DEBUG") != nullptr;
    return k;
  }();
  return c;
}

// share of the room covered by lanelets of the map other than `self` (0.25 m grid)
double coveredShare(
  const autoware_utils::Polygon2d & room, const lanelet::LaneletMapConstPtr & map, const lanelet::Id self)
{
  autoware_utils::Box2d box;
  boost::geometry::envelope(room, box);
  const lanelet::BoundingBox2d bb(
    lanelet::BasicPoint2d(box.min_corner().x(), box.min_corner().y()),
    lanelet::BasicPoint2d(box.max_corner().x(), box.max_corner().y()));
  std::vector<lanelet::ConstLanelet> near;
  for (const auto & ll : map->laneletLayer.search(bb)) {
    if (ll.id() != self) near.push_back(ll);
  }
  int in = 0;
  int cov = 0;
  constexpr double step = 0.25;
  for (double x = box.min_corner().x() + 0.5 * step; x < box.max_corner().x(); x += step) {
    for (double y = box.min_corner().y() + 0.5 * step; y < box.max_corner().y(); y += step) {
      if (!boost::geometry::within(autoware_utils::Point2d(x, y), room)) continue;
      ++in;
      const lanelet::BasicPoint2d p(x, y);
      for (const auto & ll : near) {
        if (lanelet::geometry::inside(ll, p)) {
          ++cov;
          break;
        }
      }
    }
  }
  return in > 0 ? static_cast<double>(cov) / static_cast<double>(in) : 0.0;
}

lanelet::LineString3d copyLine(const lanelet::Id id, const std::vector<lanelet::ConstPoint3d> & pts)
{
  lanelet::Points3d out;
  for (const auto & p : pts) out.emplace_back(p.id(), p.x(), p.y(), p.z());
  return lanelet::LineString3d(id, out);
}

// lanes[i] is the drivable lanes of current[i] (both built from the module's current lanelets in order)
size_t expand(
  std::vector<DrivableLanes> & lanes, const lanelet::ConstLanelets & current,
  const std::shared_ptr<RouteHandler> & rh, const rclcpp::Logger & logger, rclcpp::Clock & clock)
{
  const auto & c = cfg();
  if (!c.on || lanes.size() != current.size() || current.size() < 2) return 0;
  const lanelet::LaneletMapConstPtr map = rh->getLaneletMapPtr();
  constexpr lanelet::Id kSynth = 9100000000000LL;
  size_t given = 0;
  for (size_t i = 0; i + 1 < current.size(); ++i) {
    const auto & T = current.at(i);
    const auto & E = current.at(i + 1);
    if (!T.hasAttribute("turn_direction") || T.hasAttribute("intersection_area")) continue;
    auto & dT = lanes.at(i);
    const auto & dE = lanes.at(i + 1);
    for (const bool left : {true, false}) {
      if ((left ? dT.left_lane : dT.right_lane).id() != T.id()) continue;  // T has a neighbour / room on this side
      const auto & edgeE = left ? dE.left_lane : dE.right_lane;
      if (edgeE.id() == E.id()) continue;  // the exit lane has none on this side either
      bool from_behind = false;  // a U-turn: the neighbour is a lanelet the robot came from (route-dependent: checked every cycle)
      for (size_t j = 0; j < i; ++j) from_behind = from_behind || current.at(j).id() == edgeE.id();
      if (from_behind) continue;
      // the room depends only on the map: worked out once per (turn, exit, neighbour, side) and kept (BPP's timer may run on any
      // executor thread: one mutex)
      static std::mutex memo_mtx;
      static std::map<std::tuple<lanelet::Id, lanelet::Id, lanelet::Id, bool>, std::optional<lanelet::Lanelet>> memo;
      const auto key = std::make_tuple(T.id(), E.id(), edgeE.id(), left);
      {
        std::lock_guard<std::mutex> lk(memo_mtx);
        const auto it = memo.find(key);
        if (it != memo.end()) {
          if (it->second) {
            (left ? dT.left_lane : dT.right_lane) = *it->second;
            if (dT.left_lane.id() != T.id() && dT.right_lane.id() != T.id()) dT.middle_lanes.push_back(T);
            ++given;
            if (c.debug) {
              RCLCPP_INFO_THROTTLE(
                logger, clock, 1000, "[NERO_SOA_TURN_EXIT] turn %ld -> exit %ld: room on the %s toward %ld (kept)", T.id(), E.id(),
                left ? "left" : "right", edgeE.id());
            }
          }
          continue;
        }
      }
      std::optional<lanelet::Lanelet> made;
      const auto remember = [&]() {
        std::lock_guard<std::mutex> lk(memo_mtx);
        memo[key] = made;
      };
      do {
      const auto tb = left ? T.leftBound3d() : T.rightBound3d();
      const auto eb_own = left ? E.leftBound3d() : E.rightBound3d();
      const auto eb = left ? edgeE.leftBound3d() : edgeE.rightBound3d();
      if (tb.size() < 3 || eb.empty() || eb_own.empty()) break;
      if (
        tb.back().id() != eb_own.front().id() &&
        lanelet::geometry::distance2d(tb.back(), eb_own.front()) > 0.05) {
        break;  // T does not hand over to E's bound on this side
      }
      const auto q = eb.front();
      const double gap = lanelet::geometry::distance2d(q, tb.back());
      if (gap < 0.5 || gap > c.max_gap_m) break;
      std::vector<double> to_end(tb.size(), 0.0);
      for (size_t k = tb.size() - 1; k > 0; --k) {
        to_end.at(k - 1) = to_end.at(k) + lanelet::geometry::distance2d(tb[k - 1], tb[k]);
      }
      const auto T_poly = lanelet::utils::to2D(T.polygon3d()).basicPolygon();
      autoware_utils::Polygon2d t_poly;
      for (const auto & p : T_poly) t_poly.outer().emplace_back(p.x(), p.y());
      boost::geometry::correct(t_poly);
      for (double back = c.back_m; back >= 2.0; back *= 0.75) {
        size_t k = 0;
        for (size_t j = 0; j + 1 < tb.size(); ++j) {
          if (to_end.at(j) >= back) k = j;
        }
        if (k == 0 && to_end.front() < back) break;  // T is shorter than that
        autoware_utils::Polygon2d room;
        for (size_t j = k; j < tb.size(); ++j) room.outer().emplace_back(tb[j].x(), tb[j].y());
        room.outer().emplace_back(q.x(), q.y());
        boost::geometry::correct(room);
        const double area = boost::geometry::area(room);
        if (!boost::geometry::is_valid(room) || area < 0.5) continue;
        std::vector<autoware_utils::Polygon2d> over;
        boost::geometry::intersection(room, t_poly, over);
        double over_area = 0.0;
        for (const auto & o : over) over_area += boost::geometry::area(o);
        if (over_area > 0.2 * area) continue;  // the chord cuts across T: no room beside it
        const double cover = coveredShare(room, map, T.id());
        if (cover < c.min_cover) continue;
        std::vector<lanelet::ConstPoint3d> pts(tb.begin(), tb.begin() + static_cast<long>(k) + 1);
        pts.push_back(q);
        const auto other = left ? T.rightBound3d() : T.leftBound3d();
        const auto side_ls = copyLine(kSynth + 4 * T.id() + (left ? 0 : 1), pts);
        const auto other_ls =
          copyLine(kSynth + 4 * T.id() + 2, std::vector<lanelet::ConstPoint3d>(other.begin(), other.end()));
        const lanelet::Lanelet room_ll(
          kSynth + 4 * T.id() + 3, left ? side_ls : other_ls, left ? other_ls : side_ls);
        made = room_ll;
        (left ? dT.left_lane : dT.right_lane) = room_ll;
        if (dT.left_lane.id() != T.id() && dT.right_lane.id() != T.id()) {
          dT.middle_lanes.push_back(T);  // room on both sides: T itself stays in the drivable lanes
        }
        ++given;
        if (c.debug) {
          RCLCPP_INFO_THROTTLE(
            logger, clock, 1000,
            "[NERO_SOA_TURN_EXIT] turn %ld (%s) -> exit %ld: room on the %s toward %ld's mouth corner (%.1f m from the turn's end), "
            "P %.1f m before the end, %.1f m2, %.0f %% covered by other lanelets",
            T.id(), T.attributeOr("turn_direction", "?"), E.id(), left ? "left" : "right", edgeE.id(), gap, back, area,
            100.0 * cover);
        }
        break;
      }
      } while (false);
      remember();
    }
  }
  return given;
}
}  // namespace nero_te

// turnentry (2026-11-26) NERO_SOA_TURN_ENTRY_ROOM=<width_m>[,<len_m>[,<taper_m>[,<min_cover>]]] (unset / 0 = the base): room at a
// turn's ENTRY. A turn lanelet has no neighbour, so static avoidance's bound in it is the turn's own: a car parked at the inner
// corner right after the stop line (26 Nov 16:04 #8: CAR 3f8b at the entry of right turn 1412239, its inner corner on the turn's
// centre line, 1.25 m from the outer bound) reads "shoulder" 0.3-0.5 m and is INSUFFICIENT_DRIVABLE_SPACE every cycle -> the robot
// stands at the stop line until taken over. The operator swung wide over the junction's own lanelets (the sibling left turn 1412432
// and the oncoming lane 1017589's mouth). NERO_SOA_TURN_EXIT_ROOM (lateavoid) opens a turn's EXIT toward the exit lane's
// neighbour; this is its mirror at the ENTRY: when the approach lane I has a neighbour on the turn's OUTER side (left of a right
// turn, right of a left turn; e.g. the opposite lane used by use_lane_type) and the turn T has none there, T's outer bound is moved
// outward by <width_m> over its first <len_m>, tapered back to T's own bound over the next <taper_m>, for the module's own bound
// and its output drivable lanes. Used only when that band is >= <min_cover> covered by other lanelets of the map (road per the
// map); worked out once per (turn, approach, neighbour, edge) and kept. A map intersection_area on T takes precedence (T skipped);
// a TURN_EXIT room on the same side is kept and only its first part (T's own points) is moved. The safety check is the stock one:
// the approach lane's neighbour and its previous / next lanelets (the traffic through that mouth) are its lanes already.
// NERO_SOA_TURN_ENTRY_DEBUG=1 logs every room given (and every refusal once).
namespace nero_tn
{
struct Cfg
{
  bool on{false};
  double w{1.2};
  double len{10.0};
  double taper{4.0};
  double min_cover{0.95};
  bool debug{false};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg k;
    const char * v = std::getenv("NERO_SOA_TURN_ENTRY_ROOM");
    if (v != nullptr && std::atof(v) > 0.0) {
      k.on = true;
      k.w = std::atof(v);
      const char * p = std::strchr(v, ',');
      if (p != nullptr && std::atof(p + 1) > 0.0) k.len = std::atof(p + 1);
      if (p != nullptr) p = std::strchr(p + 1, ',');
      if (p != nullptr && std::atof(p + 1) > 0.0) k.taper = std::atof(p + 1);
      if (p != nullptr) p = std::strchr(p + 1, ',');
      if (p != nullptr && std::atof(p + 1) > 0.0) k.min_cover = std::atof(p + 1);
    }
    k.debug = std::getenv("NERO_SOA_TURN_ENTRY_DEBUG") != nullptr;
    return k;
  }();
  return c;
}

bool isExitRoom(const lanelet::Id id)
{
  return id >= 9100000000000LL && id < 9200000000000LL;  // a NERO_SOA_TURN_EXIT_ROOM lanelet
}

// lanes[i] is the drivable lanes of current[i]; call after nero_te::expand
size_t expand(
  std::vector<DrivableLanes> & lanes, const lanelet::ConstLanelets & current,
  const std::shared_ptr<RouteHandler> & rh, const rclcpp::Logger & logger, rclcpp::Clock & clock)
{
  const auto & c = cfg();
  if (!c.on || lanes.size() != current.size() || current.size() < 2) return 0;
  const lanelet::LaneletMapConstPtr map = rh->getLaneletMapPtr();
  constexpr lanelet::Id kSynth = 9300000000000LL;
  size_t given = 0;
  for (size_t i = 1; i < current.size(); ++i) {
    const auto & T = current.at(i);
    const auto & I = current.at(i - 1);
    if (!T.hasAttribute("turn_direction") || T.hasAttribute("intersection_area")) continue;
    const std::string dir = T.attributeOr("turn_direction", "");
    if (dir != "right" && dir != "left") continue;
    const bool left = dir == "right";  // the turn's outer side
    auto & dT = lanes.at(i);
    const auto & dI = lanes.at(i - 1);
    const lanelet::ConstLanelet edgeT = left ? dT.left_lane : dT.right_lane;
    if (edgeT.id() != T.id() && !isExitRoom(edgeT.id())) continue;  // T has a neighbour / other room on its outer side
    const auto & edgeI = left ? dI.left_lane : dI.right_lane;
    if (edgeI.id() == I.id()) continue;  // no neighbour beside the approach lane: no mouth to open into
    static std::mutex memo_mtx;
    static std::map<std::tuple<lanelet::Id, lanelet::Id, lanelet::Id, lanelet::Id>, std::optional<lanelet::Lanelet>> memo;
    const auto key = std::make_tuple(T.id(), I.id(), edgeI.id(), edgeT.id());
    std::optional<lanelet::Lanelet> made;
    bool known = false;
    {
      std::lock_guard<std::mutex> lk(memo_mtx);
      const auto it = memo.find(key);
      if (it != memo.end()) {
        known = true;
        made = it->second;
      }
    }
    if (!known) {
      std::string why;
      do {
        const auto tb_own = left ? T.leftBound3d() : T.rightBound3d();
        const auto ib = left ? I.leftBound3d() : I.rightBound3d();
        if (tb_own.size() < 2 || ib.empty()) {
          why = "short bound";
          break;
        }
        if (
          tb_own.front().id() != ib.back().id() &&
          lanelet::geometry::distance2d(tb_own.front(), ib.back()) > 0.05) {
          why = "T does not continue I's bound";
          break;
        }
        const auto sb = left ? edgeT.leftBound3d() : edgeT.rightBound3d();  // T's own, or a TURN_EXIT room's (T's points, then Q)
        if (sb.size() < 2 || sb.size() > 240) {
          why = "bound size";
          break;
        }
        std::unordered_set<lanelet::Id> own;
        for (const auto & p : tb_own) own.insert(p.id());
        std::vector<double> s(sb.size(), 0.0);
        for (size_t k = 1; k < sb.size(); ++k) s.at(k) = s.at(k - 1) + lanelet::geometry::distance2d(sb[k - 1], sb[k]);
        lanelet::Points3d pts;
        std::vector<autoware_utils::Point2d> old_xy;
        std::vector<autoware_utils::Point2d> new_xy;
        for (size_t k = 0; k < sb.size(); ++k) {
          const auto & p = sb[k];
          double o = 0.0;
          if (own.count(p.id()) > 0 && s.at(k) < c.len + c.taper) {
            o = s.at(k) <= c.len ? c.w : c.w * (1.0 - (s.at(k) - c.len) / c.taper);
          }
          if (o <= 1e-3) {
            pts.emplace_back(p.id(), p.x(), p.y(), p.z());
            continue;
          }
          const auto & a = sb[k == 0 ? 0 : k - 1];
          const auto & b = sb[k + 1 < sb.size() ? k + 1 : k];
          double dx = b.x() - a.x();
          double dy = b.y() - a.y();
          const double n = std::hypot(dx, dy);
          if (n < 1e-6) {
            pts.emplace_back(p.id(), p.x(), p.y(), p.z());
            continue;
          }
          dx /= n;
          dy /= n;
          const double nx = left ? -dy : dy;  // outward normal
          const double ny = left ? dx : -dx;
          pts.emplace_back(kSynth + 256 * T.id() + static_cast<lanelet::Id>(k), p.x() + o * nx, p.y() + o * ny, p.z());
          old_xy.emplace_back(p.x(), p.y());
          new_xy.emplace_back(p.x() + o * nx, p.y() + o * ny);
        }
        if (old_xy.size() < 2) {
          why = "nothing to move";
          break;
        }
        // the band between T's bound and the moved one (plus one unmoved point at each end where there is one)
        autoware_utils::Polygon2d band;
        for (const auto & q : old_xy) band.outer().push_back(q);
        for (auto it = new_xy.rbegin(); it != new_xy.rend(); ++it) band.outer().push_back(*it);
        boost::geometry::correct(band);
        const double area = boost::geometry::area(band);
        if (!boost::geometry::is_valid(band) || area < 0.5) {
          why = "band not valid";
          break;
        }
        const double cover = nero_te::coveredShare(band, map, T.id());
        if (cover < c.min_cover) {
          why = "band " + std::to_string(static_cast<int>(100.0 * cover)) + " % covered";
          break;
        }
        const auto other = left ? edgeT.rightBound3d() : edgeT.leftBound3d();
        const lanelet::LineString3d side_ls(kSynth + 256 * T.id() + 250, pts);
        const auto other_ls = nero_te::copyLine(
          kSynth + 256 * T.id() + 251, std::vector<lanelet::ConstPoint3d>(other.begin(), other.end()));
        made = lanelet::Lanelet(kSynth + 256 * T.id() + 252, left ? side_ls : other_ls, left ? other_ls : side_ls);
        if (c.debug) {
          RCLCPP_INFO(
            logger,
            "[NERO_SOA_TURN_ENTRY] turn %ld (%s) after %ld: room on the %s beside %ld's mouth: %.2f m over %.1f m (+%.1f taper), "
            "band %.1f m2, %.0f %% covered by other lanelets%s",
            T.id(), dir.c_str(), I.id(), left ? "left" : "right", edgeI.id(), c.w, c.len, c.taper, area, 100.0 * cover,
            isExitRoom(edgeT.id()) ? " (on the TURN_EXIT room)" : "");
        }
      } while (false);
      if (!made && c.debug) {
        RCLCPP_INFO(
          logger, "[NERO_SOA_TURN_ENTRY] turn %ld after %ld: no room on the %s (%s)", T.id(), I.id(), left ? "left" : "right",
          why.c_str());
      }
      std::lock_guard<std::mutex> lk(memo_mtx);
      memo[key] = made;
    }
    if (!made) continue;
    (left ? dT.left_lane : dT.right_lane) = *made;
    const bool t_in_middle = std::any_of(
      dT.middle_lanes.begin(), dT.middle_lanes.end(), [&](const auto & l) { return l.id() == T.id(); });
    if (dT.left_lane.id() != T.id() && dT.right_lane.id() != T.id() && !t_in_middle) dT.middle_lanes.push_back(T);
    ++given;
    nero_room::add(T, left);  // NERO_SOA_TURN_ENTRY_HARD reads it (utils.cpp getAvoidMargin)
    if (c.debug) {
      RCLCPP_INFO_THROTTLE(
        logger, clock, 1000, "[NERO_SOA_TURN_ENTRY] turn %ld after %ld: room on the %s (kept)", T.id(), I.id(),
        left ? "left" : "right");
    }
  }
  return given;
}
}  // namespace nero_tn

// nero turnenv: NERO_SOA_STOP_SIGN_FIRST=<on>[,<debug>] (QUEUE TURNENV-1126 (b), 26 Nov 16:04 #8: the robot shifted for 3f8b, parked past the
// stop sign of right turn 1412239, from 13-14 m before the line, into the opposite lane 1017589's mouth, and stood at the line shifted;
// with a car coming out of that mouth it stood 1.1 m into it). The module plans every line for its nominal avoidance speed (5.56 m/s), so
// it starts the shift as if the robot drove through the line. With on = 1: while the robot is before a stop-sign stop line on its route
// (traffic_sign stop_sign ref_line; the robot always stops there) that it has not yet stopped at, and the first target that needs
// avoiding lies beyond that line with its from-rest avoidance start (the module's own calcDistanceToStopLine: min avoidance distance +
// constant + prepare + stop buffer before its near end) at or past where the robot's base stands at the line (- tol 0.5 m), the module is
// held "not ready" (as upstream's wait-and-see holds an ambiguous vehicle): no new line is executed, the robot drives its lane to the
// line. Once it has stood at the line (v < 0.1 m/s, front within 1.5 m of it) the line is released (kept per line position) and the
// module plans the shift from rest, the way it does from a start at the line (te_v1). A target before the line, a robot already shifted,
// or no start from rest at the line (with the close-distance policy: the target's near end less than 0.5 m beyond the robot's front
// at the line; with "ignore": its from-rest start before the robot's stand there): stock. Once held for a line, the hold stays until
// the robot has stood there. While held, the module's wait point is no nearer than the robot's stand at the line (short_m, default
// 1.4 m, before it when the target's near end is < 3 m beyond the line: the stop line module counts a stop within its
// hold_stop_margin_distance, 2.0 m on the car) and no prepare slow-down is inserted (the stop sign stops it); standing there releases
// it, and the stop counts as NERO_SOA_STILL_SHARP_S's dwell. NERO_SOA_STOP_SIGN_FIRST=<on>[,<debug>[,<short_m>]]. Unset / 0 = the car.
// debug 1: a line per change of the hold state.
namespace nero_ssf
{
struct Cfg
{
  bool on{false};
  int debug{0};
  double short_m{1.4};  // stop this far before the line when the target's near end is < 3 m beyond it (0 = at the line)
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg k;
    const char * v = std::getenv("NERO_SOA_STOP_SIGN_FIRST");
    if (v == nullptr || *v == '\0') return k;
    int on = 0, d = 0;
    double sh = 1.4;
    const int n = std::sscanf(v, "%d,%d,%lf", &on, &d, &sh);
    if (n < 1) return k;
    k.on = on > 0;
    k.debug = d;
    if (n >= 3) k.short_m = std::clamp(sh, 0.0, 1.8);
    return k;
  }();
  return c;
}
// this cycle's hold: true + where the robot's base stands with its front at the line (fillEgoStatus keeps the module's own wait point
// for the held target no nearer than that: it stops the robot where the stop sign stops it anyway, never short of the line)
struct Hold
{
  bool on{false};
  double base_at_line{0.0};
  bool at_line{false};  // last cycle: the robot stood at a stop-sign line it was held for (released)
};
Hold & hold()
{
  static Hold h;
  return h;
}
// the released stop-sign lines (the midpoint of each line the robot has stood at), process-wide: the module instance may be replaced
std::vector<std::pair<double, double>> & released()
{
  static std::vector<std::pair<double, double>> r;
  return r;
}
}  // namespace nero_ssf

// ---- nero (2026-11-27, holdreach): NERO_SOA_HOLD_IN_LANE's hold put its stop at the robot (n24_1301 sims; field 22 Nov 18:23:20,
// lane 22033: -3.4 .. -4.0 m/s2 at 7-10 km/h for a crossing car 34 m ahead).
//  NERO_SOA_HOLD_REACH=<on>[,<debug>]  the hold's stop is judged on the path it is placed on (the module's OUTPUT path, after
//      NERO_SOA_PATH_FROM_EGO; the hold's guard reads the candidate path, which can stay in the lane metres longer than the output
//      path starting at the robot's actual offset): placed only when the guard's own bar holds there (reachable at <= 1 m/s2 with
//      1.0 m to spare); once placed, kept while the hold lasts unless it would need > 2.0 m/s2. Not reachable = no stop (the stock
//      overwrite: the shift goes on). Unset = the base.
//  NERO_SOA_HOLD_CROSSING=<on>[,<debug>[,<min_deg>,<max_deg>]]  no hold when every object behind the unsafe verdict is ahead of the
//      robot, moving across its path (heading 35-145 deg to the path at the object) and its conflict is with the robot's body INSIDE
//      its lane: holding in the lane cannot remove that conflict (stop lines, intersection, crosswalk, obstacle_stop handle a car
//      crossing the robot's own lane). A car beside / behind / oncoming / along the lane the body moves into keeps the hold.
// <on> 0 with <debug> >= 1: the rule's line only (what it would do).
namespace nero_hreach
{
struct Cfg
{
  bool on{false};
  int debug{0};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg k;
    const char * v = std::getenv("NERO_SOA_HOLD_REACH");
    if (v == nullptr || *v == '\0') return k;
    int on = 0, d = 0;
    if (std::sscanf(v, "%d,%d", &on, &d) < 1) return k;
    k.on = on > 0;
    k.debug = d;
    return k;
  }();
  return c;
}
}  // namespace nero_hreach
// ---- nero (lclate-2 2026-11-30, QUEUE LCABORTSOA-1130, Fable research/fable_abort/DESIGN.md): NERO_BPP_ABORT_KEEP_SOA bit 8 "locked
// verdict" (bits 1 / 2 planner_manager.cpp, bit 4 lane_change scene.cpp). While another approved module drives on this module's
// output (a lane change approved after it: isOutputPathLocked) fillEgoStatus returns before every rule that decides what an unsafe
// verdict does once the shift is under way (the side pause, NERO_SOA_HOLD_IN_LANE + NERO_SOA_HOLD_REACH, the stock "unsafe. but
// could not transit yield status" overwrite): the raw verdict stays and insertStopPoint puts its stop at the last in-lane point of
// the path with no reach test. Masked by the lane change's frozen path on the car; once the module's speeds reach the trajectory
// during the abort (bit 4) that stop was AT the robot: sim 1130-113102 33.7 s (v 5.1, 9 m before 5823, body still in its lane) ->
// cmd -3.40, a stand 0.38 m over the line, the abort could not end, stuck 100 s.
// With the bit, locked + unsafe gets the unlocked rule's ending (path untouched: it is locked):
//   - hold (the verdict stays unsafe, insertStopPoint places the stop under NERO_SOA_HOLD_REACH's bar) only when the body is inside
//     its lane and the last in-lane point of the registered path is reachable at <= 1 m/s2 with 1.0 m to spare, or the robot is
//     (nearly) standing with the body inside its lane or <= 0.3 m over the line (it stays there until the car has gone);
//   - otherwise the verdict is overwritten to safe, as the unlocked module does: the registered shift goes on, no stop at the robot.
// Not weaker than the car: there the locked module's stop never reaches the trajectory. obstacle_stop / AEB / the lane change's
// own checks are untouched. Unset / bit clear = the car. Log: [NERO_BPP_ABORT_KEEP_SOA] locked + unsafe ...
namespace nero_lockv
{
bool on()
{
  static const bool b = [] {
    const char * v = std::getenv("NERO_BPP_ABORT_KEEP_SOA");
    if (v == nullptr || *v == '\0') return false;
    const bool r = (std::atoi(v) & 8) != 0;
    if (r) {
      std::fprintf(
        stderr, "[NERO_BPP_ABORT_KEEP_SOA] on (static_obstacle_avoidance): locked + unsafe -> hold only where reachable at 1 m/s2, "
        "else the registered shift goes on\n");
    }
    return r;
  }();
  return b;
}
}  // namespace nero_lockv
namespace nero_hcross
{
struct Cfg
{
  bool on{false};
  int debug{0};
  double min_deg{35.0};
  double max_deg{145.0};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg k;
    const char * v = std::getenv("NERO_SOA_HOLD_CROSSING");
    if (v == nullptr || *v == '\0') return k;
    int on = 0, d = 0;
    double a = 35.0, b = 145.0;
    const int n = std::sscanf(v, "%d,%d,%lf,%lf", &on, &d, &a, &b);
    if (n < 1) return k;
    k.on = on > 0;
    k.debug = d;
    if (n >= 4 && a > 0.0 && b < 180.0 && a < b) {
      k.min_deg = a;
      k.max_deg = b;
    }
    return k;
  }();
  return c;
}
bool any() { return cfg().on || cfg().debug > 0; }
}  // namespace nero_hcross

// stock combineDrivableLanes with the lanelet match by id only, plus the previous module's elements before the first
// shared one kept in front
std::vector<DrivableLanes> neroCombineDrivableLanesById(
  const std::vector<DrivableLanes> & original_drivable_lanes_vec,
  const std::vector<DrivableLanes> & new_drivable_lanes_vec)
{
  const auto has_same_lane =
    [](const lanelet::ConstLanelet & target_lane, const lanelet::ConstLanelets & lanes) {
      return std::find_if(lanes.begin(), lanes.end(), [&](const auto & ll) {
               return ll.id() == target_lane.id();
             }) != lanes.end();
    };
  const auto convert_to_lanes = [](const DrivableLanes & drivable_lanes) {
    auto lanes = drivable_lanes.middle_lanes;
    lanes.push_back(drivable_lanes.right_lane);
    lanes.push_back(drivable_lanes.left_lane);
    return lanes;
  };

  std::optional<size_t> first_new_idx;
  auto updated_drivable_lanes_vec = original_drivable_lanes_vec;
  size_t new_drivable_lanes_idx = 0;
  for (auto & updated_drivable_lanes : updated_drivable_lanes_vec) {
    const auto opt_new_drivable_lanes_idx = [&]() -> std::optional<size_t> {
      for (size_t n_idx = 0; n_idx < new_drivable_lanes_vec.size(); ++n_idx) {
        for (const auto & ll : convert_to_lanes(updated_drivable_lanes)) {
          if (has_same_lane(ll, convert_to_lanes(new_drivable_lanes_vec.at(n_idx)))) {
            return n_idx;
          }
        }
      }
      return std::nullopt;
    }();
    if (!opt_new_drivable_lanes_idx) {
      continue;
    }
    new_drivable_lanes_idx = *opt_new_drivable_lanes_idx;
    if (!first_new_idx) first_new_idx = new_drivable_lanes_idx;
    const auto & new_drivable_lanes = new_drivable_lanes_vec.at(new_drivable_lanes_idx);

    if (has_same_lane(updated_drivable_lanes.left_lane, convert_to_lanes(new_drivable_lanes))) {
      updated_drivable_lanes.left_lane = new_drivable_lanes.left_lane;
    }
    if (has_same_lane(updated_drivable_lanes.right_lane, convert_to_lanes(new_drivable_lanes))) {
      updated_drivable_lanes.right_lane = new_drivable_lanes.right_lane;
    }
    for (const auto & middle_lane : convert_to_lanes(new_drivable_lanes)) {
      if (!has_same_lane(middle_lane, convert_to_lanes(updated_drivable_lanes))) {
        updated_drivable_lanes.middle_lanes.push_back(middle_lane);
      }
    }
    auto & middle_lanes = updated_drivable_lanes.middle_lanes;
    const auto right_id = updated_drivable_lanes.right_lane.id();
    const auto left_id = updated_drivable_lanes.left_lane.id();
    middle_lanes.erase(
      std::remove_if(
        middle_lanes.begin(), middle_lanes.end(),
        [&](const auto & m) { return m.id() == right_id || m.id() == left_id; }),
      middle_lanes.end());
  }
  if (new_drivable_lanes_idx + 1 < new_drivable_lanes_vec.size()) {
    updated_drivable_lanes_vec.insert(
      updated_drivable_lanes_vec.end(), new_drivable_lanes_vec.begin() + new_drivable_lanes_idx + 1,
      new_drivable_lanes_vec.end());
  }
  if (first_new_idx && *first_new_idx > 0) {
    updated_drivable_lanes_vec.insert(
      updated_drivable_lanes_vec.begin(), new_drivable_lanes_vec.begin(),
      new_drivable_lanes_vec.begin() + *first_new_idx);
  }
  return updated_drivable_lanes_vec;
}

bool isBestEffort(const std::string & policy)
{
  return policy == "best_effort";
}

lanelet::BasicLineString3d toLineString3d(const std::vector<Point> & bound)
{
  lanelet::BasicLineString3d ret{};
  std::for_each(
    bound.begin(), bound.end(), [&](const auto & p) { ret.emplace_back(p.x, p.y, p.z); });
  return ret;
}
}  // namespace

// ---- nero (session 5, 2026-10-17): moving around objects with traffic in the lane next to ego. Every switch is read
// once from the environment; unset = stock 0.44.2.
//  NERO_SOA_FIX_10794=1   upstream #10794: insertPrepareVelocity's "ego too fast for the nominal shift" test was
//                         inverted, so a decel point to velocity_map[0] went in whenever ego was NOT much slower
//  NERO_SOA_EGO_PRED=1    the safety check predicts ego along its planned speed, capped at max_vel (stock: +0.5 m/s²
//                         without a cap, so ego "outruns" cars behind it and "catches" cars ahead of it)
//  NERO_SOA_APPROVAL_KEEPS_SAFETY=1  the operator's RTC approval of an ambiguous car authorises the move but does not
//                         override the traffic check (stock: an approval while unsafe = "force", no yield)
//  NERO_SOA_HOLD_IN_LANE=1  committed (shifting) but unsafe while the body is still in its lane: hold before the line
//                         (stock: the unsafe verdict is overwritten to safe once ego moved th_avoid_execution sideways)
//  NERO_SOA_START_SAFE_CYCLES=N  from (nearly) standstill the move needs N safe cycles in a row (stock: 3, and one
//                         flicker of "safe" between two cars started it)
//  NERO_SOA_STILL_SHARP_S=s  standing still behind the object for s seconds: a sharper move than max_jerk[0] is allowed
//  NERO_SOA_BUMP_V=v       ego predicted at v (m/s) on mapped speed bumps (and braking at 0.8 m/s² toward them)
//  NERO_SOA_GAP="a_dec,v_min,dv,up_cycles,safe_cycles"  gap timing (needs NERO_SOA_EGO_PRED): when the move around is
//                         unsafe at the current speed, search for the highest approach speed (steps of dv down to
//                         v_min) at which it is safe — a car in the next lane passes before ego reaches the shift —
//                         approve the move at that speed and ramp ego down to it at a_dec (no stop); raise it again one
//                         step per up_cycles safe cycles; claim safe only after safe_cycles consecutive safe cycles
namespace nero_soa
{
struct Env
{
  bool fix_10794{false};
  bool ego_pred{false};
  bool gap{false};
  double gap_a_dec{0.4};
  double gap_v_min{1.0};
  double gap_dv{0.25};
  int gap_up_cycles{10};
  int gap_safe_cycles{3};
  bool approval_keeps_safety{false};
  bool hold_in_lane{false};
  int start_safe_cycles{0};
  double still_sharp_s{0.0};
  double bump_v{0.0};
  bool gap_fast{false};
  bool return_away{false};
};

const Env & env()
{
  static const Env e = [] {
    Env r;
    auto on = [](const char * k) {
      const char * v = std::getenv(k);
      return v && std::atoi(v) > 0;
    };
    r.fix_10794 = on("NERO_SOA_FIX_10794");
    r.ego_pred = on("NERO_SOA_EGO_PRED");
    r.approval_keeps_safety = on("NERO_SOA_APPROVAL_KEEPS_SAFETY");
    r.hold_in_lane = on("NERO_SOA_HOLD_IN_LANE");
    if (const char * v = std::getenv("NERO_SOA_START_SAFE_CYCLES"); v) {
      r.start_safe_cycles = std::max(0, std::atoi(v));
    }
    if (const char * v = std::getenv("NERO_SOA_STILL_SHARP_S"); v) {
      r.still_sharp_s = std::max(0.0, std::atof(v));
    }
    if (const char * v = std::getenv("NERO_SOA_BUMP_V"); v) {
      r.bump_v = std::max(0.0, std::atof(v));
    }
    if (const char * v = std::getenv("NERO_SOA_GAP"); v && *v && std::string(v) != "0") {
      double a = 0.4, vmin = 1.0, dv = 0.25, up = 10, sc = 3;
      std::sscanf(v, "%lf,%lf,%lf,%lf,%lf", &a, &vmin, &dv, &up, &sc);
      r.gap = true;
      r.gap_a_dec = std::max(0.05, a);
      r.gap_v_min = std::max(0.0, vmin);
      r.gap_dv = std::max(0.05, dv);
      r.gap_up_cycles = std::max(1, static_cast<int>(up));
      r.gap_safe_cycles = std::max(1, static_cast<int>(sc));
      r.ego_pred = true;
    }
    r.gap_fast = on("NERO_SOA_GAP_FAST");
    if (r.gap_fast) {
      std::fprintf(stderr, "[NERO_SOA] gap_fast=1\n");
    }
    r.return_away = on("NERO_SOA_RETURN_AWAY");
    if (r.return_away) {
      std::fprintf(stderr, "[NERO_SOA] return_away=1\n");
    }
    std::fprintf(
      stderr,
      "[NERO_SOA] fix_10794=%d ego_pred=%d gap=%d (a_dec %.2f v_min %.2f dv %.2f up %d safe %d) "
      "approval_keeps_safety=%d hold_in_lane=%d start_safe_cycles=%d still_sharp_s=%.1f bump_v=%.2f\n",
      r.fix_10794, r.ego_pred, r.gap, r.gap_a_dec, r.gap_v_min, r.gap_dv, r.gap_up_cycles,
      r.gap_safe_cycles, r.approval_keeps_safety, r.hold_in_lane, r.start_safe_cycles, r.still_sharp_s,
      r.bump_v);
    return r;
  }();
  return e;
}
}  // namespace nero_soa

// ---- nero (2026-10-24, oncominglate job): an oncoming car that comes into view once ego is out in the oncoming
// lane passing a parked car. Every switch is read once from the environment; unset = overtake v4 exactly.
//  NERO_SOA_ONCOMING_DEBUG=1   log only: one line per cycle while ego moves sideways or a moving object is in the
//                              safety check: ego's shift, how far its body is over its lane's bound, the module's
//                              verdicts, and each moving safety-check object (speed, distance, safe / reason)
//  An "oncoming car" below: an object ahead on the shift side, heading against ego (> 135 deg), whose box reaches
//  into the strip ego's body uses while it is out, once it has (a) moved >= 0.5 m toward ego within 0.6 s on one
//  track id while reporting >= 1.0 m/s toward ego at both ends (49 field captures 10-18..10-22: never on 986
//  standing UNKNOWN / 376 standing CAR tracks, on all 5 real oncoming cars 0.35-0.41 s after they were first logged),
//  or (b) kept >= 1.0 m/s (vehicles) / >= 2.5 m/s (UNKNOWN: a standing UNKNOWN never read >= 2.0 m/s toward the
//  robot) for 0.3 s. Kept across track ids by place while it slows down.
//  NERO_SOA_ONCOMING_PAUSE=m   an oncoming car while ego's shift is under way and ego can still get its body back
//                              into its lane before the target: hold the shift m metres inside the lane and stop
//                              before the target; go on after 1 s without an oncoming car (port of the RC1 study's
//                              yield.pause_during_shifting, 2026-10-07/08; stock overwrites the unsafe verdict with
//                              safe once the shift is under way)
//  NERO_SOA_ONCOMING_COMMITTED=r,a  past that point (beside the target): judge the oncoming car from its motion every
//                              cycle (Ahmed 10-24: "in real life a car wont boldoze like that it will start slowing
//                              down as a signal for the robot to go through"). Go through while it slows down (>= 1 m/s
//                              below its speed of the last 2 s), once ego is past the targets, or when ego is back in
//                              its lane before it arrives; then return into the lane as soon as the rear has cleared the
//                              targets (sharpest lateral jerk, only over a way back clear of standing objects). Else
//                              (it keeps coming, ego beside the target): stop at once (2.5 m/s2, the planning limit)
//                              until it slows or has passed. r, a = a driver reacting in r s and braking at a m/s2:
//                              only the logged judgement "could it still stop for ego" (can_stop)
//  NERO_SOA_ONCOMING_CORRIDOR=1  ego's body leaves its lane only if the planned pass, where the body is over the line,
//                              keeps every standing object outside ego's lane (other than targets the path avoids)
//                              outside obstacle_stop's lateral margin (vehicles 0.1 m, others 0.3 m): else
//                              obstacle_stop strands ego in the
//                              oncoming lane (sim c08 dense: 29 s in the oncoming lane behind kerb debris, then a car
//                              drove into it); it waits before the line like the stock yield
//  NERO_SOA_ONCOMING_START_YIELD=1  (2026-10-25, passstart job) an object ahead makes the pass unsafe while ego has
//                              not started to move sideways (shift <= lateral_execution_threshold), but the shift line
//                              is already registered and starts within the minimum prepare distance: yield (the stock
//                              yield: the shift is dropped, the path is straight again and obstacle_stop holds ego
//                              before the target, where it was already stopping it), as when the same object is seen a
//                              moment earlier. Stock cannot yield there ("prevent sudden steering"), overwrites the
//                              verdict with safe and starts the shift; obstacle_stop then takes the approaching car as
//                              its stop target 15 m out and ego speeds up toward it (sim c06 oncoming: a car seen
//                              0.2 s before the shift start, ego 5 m before the parked car at 0.7 m/s -> contact).
//                              Ego has not moved sideways, so dropping the shift is no sudden steering. Objects behind
//                              ego are left to NERO_SOA_HOLD_IN_LANE / NERO_SOA_GAP
//  NERO_SOA_REAR_START_YIELD=1  (2026-10-26, yieldmrm job) the same yield for an object behind / beside ego (a car
//                              coming up the lane next to ego, the shift side): stock yields for it when it is seen a
//                              moment earlier (prepare distance enough), but within the prepare distance it refuses,
//                              NERO_SOA_HOLD_IN_LANE then holds nothing when the shift stays inside the lane (the stop
//                              before the line is the path end) and ego moves sideways toward the car (field 10-25
//                              20:47:50, lanelet 41746: "hold before the line" at 15 km/h, b627 9.4 m behind-left).
//                              Ego has not moved sideways: it waits in its lane behind the target, as in the stock yield
//  NERO_SOA_RETURN_AWAY=1      (2026-10-26, yieldmrm job) NERO_SOA_HOLD_IN_LANE's hold lets a return through: while
//                              ego is shifted and the pass is unsafe only for objects on the side ego is shifted to,
//                              new shift lines that only bring it back toward its lane centre go ahead (stock overwrites
//                              the verdict with safe there anyway; the hold kept the return waiting while the car came
//                              alongside: sim k15c, the car passed 0.23 m from a robot still shifted toward it)
//  NERO_SOA_GAP_FAST=1         (2026-10-26, yieldmrm job) NERO_SOA_GAP's speed search without the repeated work:
//                              the safety-check targets and the speed bumps of the cycle once (stock: per speed tried),
//                              and the descending search stops at the first unsafe speed below the lowest speed ego's
//                              predicted braking reaches before the shift (every lower speed gives the same predicted
//                              path, so the same verdict). Same decisions; at 15-20 km/h 4-5 checks instead of up to
//                              16 per cycle (field 10-25 20:29:20 / 20:47:51: the search ran while the pass was unsafe,
//                              the trajectory fell under 5 Hz -> MRM; sim at the car's load: 92-105 ms of 100-126)
//  NERO_SOA_ONCOMING_SIGHT_M=R[,V]  commit check: ego's body leaves its lane only if a car unseen beyond R m, coming
//                              at V m/s (default 5.56), could not reach ego before its body is back in its lane (the
//                              pass's remaining length at ego's speed, accelerating at 0.5 m/s2 up to 4.17 m/s); else it
//                              waits before the line like the stock yield. Independent of any seen traffic: it decides
//                              which passes are made at all. The debug line logs the sight each pass needs (need_sight)
namespace nero_ovl
{
struct Env
{
  bool debug{false};
  double pause_margin{-1.0};  // < 0: off
  bool committed{false};
  double driver_reaction_s{1.0};
  double driver_decel{3.0};
  double sight_m{-1.0};  // < 0: off
  double sight_v{5.56};
  bool corridor{false};
  bool start_yield{false};
  bool rear_start_yield{false};
};

const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_ONCOMING_DEBUG"); v) r.debug = std::atoi(v) > 0;
    if (const char * v = std::getenv("NERO_SOA_ONCOMING_PAUSE"); v && *v) r.pause_margin = std::atof(v);
    if (const char * v = std::getenv("NERO_SOA_ONCOMING_COMMITTED"); v && *v && std::string(v) != "0") {
      double rs = 1.0, a = 3.0;
      std::sscanf(v, "%lf,%lf", &rs, &a);
      r.committed = true;
      r.driver_reaction_s = std::max(0.0, rs);
      r.driver_decel = std::max(0.5, a);
    }
    if (const char * v = std::getenv("NERO_SOA_ONCOMING_CORRIDOR"); v) r.corridor = std::atoi(v) > 0;
    if (const char * v = std::getenv("NERO_SOA_ONCOMING_START_YIELD"); v) r.start_yield = std::atoi(v) > 0;
    if (const char * v = std::getenv("NERO_SOA_REAR_START_YIELD"); v) r.rear_start_yield = std::atoi(v) > 0;
    if (const char * v = std::getenv("NERO_SOA_ONCOMING_SIGHT_M"); v && *v && std::string(v) != "0") {
      double m = -1.0, vv = 5.56;
      std::sscanf(v, "%lf,%lf", &m, &vv);
      r.sight_m = m;
      r.sight_v = std::max(0.5, vv);
    }
    std::fprintf(
      stderr,
      "[NERO_SOA_OVL] debug=%d pause_margin=%.2f committed=%d (driver reaction %.1f s, decel %.1f) corridor=%d "
      "sight_m=%.1f (unseen car %.2f m/s) start_yield=%d\n",
      r.debug, r.pause_margin, r.committed, r.driver_reaction_s, r.driver_decel, r.corridor, r.sight_m, r.sight_v,
      r.start_yield);
    if (r.rear_start_yield) {
      std::fprintf(stderr, "[NERO_SOA_OVL] rear_start_yield=1\n");
    }
    return r;
  }();
  return e;
}
bool active()
{
  return env().pause_margin >= 0.0 || env().committed || env().sight_m > 0.0 || env().corridor;
}
// NERO_SOA_LANE_BLOCKED=1 (2026-10-26, returnshift job, QUEUE OLS, capture 10-25 #6): a pass whose path is still out of
// the lane where obstacle_stop will stop ego for a standing vehicle in ego's own lane that the module does not pass
// (not a target: traffic, a truck unloading 3 m before a junction) ends with ego standing in the oncoming lane (#6: 12 s
// beside the truck's tail lift, then the operator). Such a pass counts as blocked like overtake v6's corridor check: not
// yet moving sideways -> the stock yield (ego waits in its lane); moving sideways -> v6's pause, its stop before that
// vehicle, back inside the lane if the way back fits, else holding the shift ego has (never further out). Needs overtake
// v6's corridor check and pause switched on (the car since 10-25).
}  // namespace nero_ovl

namespace nero_bp
{
// NERO_SOA_BLOCKED_PASS=<over_m>,<v_pass>,<extra_m>,<range_m> (izparked-2 2026-11-22, Izdihar A1/A2 18:47, nose-in car 4ce6):
// NERO_SOA_ONCOMING_CORRIDOR's pause for a pass whose oncoming-lane corridor is blocked by a STANDING object far ahead (a
// junction car 22-26 m beyond the target, no oncoming car) held the body 0.5 m inside the line and stopped before the target
// although the target could be passed with its hard margin (+ extra_m) with the body at most over_m over the line: field
// -1.63 m/s2 then 9 s standing until the takeover, sim 29 s. With this switch such a pause (never one for a real oncoming car)
// holds the smallest shift that keeps the hard margin + extra_m of every target on that side within range_m, if that shift
// stays within the line + over_m, and passes at v_pass instead of stopping; otherwise the stock pause. No margin cut, no object
// dropped; obstacle_stop / the blocker ahead are untouched. Unset = the car.
struct Env
{
  bool on{false};
  double over{0.2};
  double v_pass{1.4};
  double extra{0.1};
  double range{30.0};
};
const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_BLOCKED_PASS")) {
      r.on = std::sscanf(v, "%lf,%lf,%lf,%lf", &r.over, &r.v_pass, &r.extra, &r.range) >= 1;
    }
    return r;
  }();
  return e;
}
}  // namespace nero_bp

namespace nero_ret
{
// NERO_SOA_RETURN_NO_NEED (shift_line_generator.cpp has the full note): here, a target that needs no shift is not the
// target a pause stops before
bool no_need()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_SOA_RETURN_NO_NEED");
    return v && std::atoi(v) > 0;
  }();
  return on;
}
}  // namespace nero_ret

namespace nero_rcl
{
// NERO_SOA_RETURN_CLEAR=1 (2026-10-26, narrowweave job, QUEUE RSB, captures 10-26 #7 "nice" / #8 "scenario", lanelet
// 44311): out in the oncoming lane beside a row of cars parked in ego's lane, the module planned a line back toward
// the lane (the return of a target it had passed, once the next car was "wait and see") straight into a car standing
// in the lane that is not a target (parked facing ego, "queued"); obstacle_stop stopped ego in the oncoming lane
// inside the gap between the rows and the line was never re-planned (field: 7 s, then the operator drove it through
// at 11.5 km/h; sim on the car: stands for good). Out of its lane, such a line is replaced by holding ego's shift past
// every standing object it ran into (where holding clears them by obstacle_stop's lateral margin) and a way back that
// clears every standing object, over before the next stop line / junction lanelet; if none fits, the module's plan
// stays. Upstream has no such check (avoid / return lines are checked against targets only).
bool on()
{
  static const bool r = [] {
    const char * v = std::getenv("NERO_SOA_RETURN_CLEAR");
    const bool b = v && std::atoi(v) > 0;
    std::fprintf(stderr, "[NERO_SOA] return_clear=%d\n", b);
    return b;
  }();
  return r;
}
constexpr double LAT_EXTRA = 0.15;    // path smoothing / tracking on top of obstacle_stop's lateral margin
constexpr double LON_MARGIN = 1.0;    // ego's rear past the object before the way back starts
constexpr double HORIZON = 40.0;      // how far ahead the module's plan is checked
constexpr double TOWARD_EPS = 0.05;   // a plan point counts as back toward the lane once this much nearer the centre
// NERO_SOA_RETURN_DEBUG=1 (log only): a line a second while out of the lane with the plan back clear, and the time
bool debug()
{
  static const bool r = [] {
    const char * v = std::getenv("NERO_SOA_RETURN_DEBUG");
    return v && std::atoi(v) > 0;
  }();
  return r;
}
// NERO_SOA_RETURN_CLEAR_PLACE="unseen_s,match_m,merge_v,partial,grow_m" (2026-10-31, kerbhold job, QUEUE RCLH, capture 10-27
// #7 "bad" 20:47:27, lanelet 41966): the hold above is decided from scratch every cycle against the objects of that
// cycle. Out of its lane past a parked car, it held for a kerb UNKNOWN (90eca0da) for one cycle; the module then made
// its own line for that object and for its new id at the same place (c5bde076), sized on the polygon of that moment, and
// the hold found it "clear"; back in the lane it no longer looked. The fragment's polygon flickered 0.2-0.45 m toward the
// path, the line passed it at 0.32 m and obstacle_stop stopped the robot at once at 18.6 km/h (operator took over).
// With the switch, every standing object the hold runs into is remembered as a PLACE: the convex hull of everything
// seen there (any id, any reported speed below merge_v, within match_m of the hull and PLACE_CENTRE_M of the first
// centre). A place stays while something is seen there (gone for unseen_s: dropped) until ego's rear is LON_MARGIN past
// it, and counts as a standing object every cycle, also with the body back in its lane: any plan point within
// obstacle_stop's margin + LAT_EXTRA of its hull is held, and a return toward the lane stops grow_m further from it (a
// fragment's polygon can still grow toward the path as ego nears: field 0.45 m of flicker, the S3 growth 0.4 m). With
// partial = 1 the hold eases toward the lane to that shift (at least the module's own lateral margin for the class, hard
// + soft + envelope buffer; never past the shift that keeps the body in its lane) instead of staying out at ego's shift
// (no longer in the next lane than needed; the whole profile is checked as before, else the full hold). A place that grew toward a shift already held gets a step out of at most STEP_OUT_MAX, only with no moving
// vehicle beside ego on that side (Ahmed 10-23: never a step toward a car alongside); otherwise the shift is held.
struct PlaceCfg
{
  bool on{false};
  double unseen_s{1.0};
  double match_m{1.0};
  double merge_v{2.0};
  bool partial{true};
  double grow_m{0.4};
};
const PlaceCfg & place_cfg()
{
  static const PlaceCfg c = [] {
    PlaceCfg r;
    const char * v = std::getenv("NERO_SOA_RETURN_CLEAR_PLACE");
    double a[5] = {r.unseen_s, r.match_m, r.merge_v, 1.0, r.grow_m};
    if (v && std::sscanf(v, "%lf,%lf,%lf,%lf,%lf", &a[0], &a[1], &a[2], &a[3], &a[4]) >= 1 && a[0] > 0.0) {
      r.on = true;
      r.unseen_s = a[0];
      r.match_m = a[1];
      r.merge_v = a[2];
      r.partial = a[3] > 0.0;
      r.grow_m = std::max(0.0, a[4]);
    }
    std::fprintf(
      stderr, "[NERO_SOA] return_clear_place=%d (%.2f,%.2f,%.2f,%d,%.2f)\n", r.on, r.unseen_s, r.match_m, r.merge_v,
      r.partial, r.grow_m);
    return r;
  }();
  return c;
}
constexpr double PLACE_CENTRE_M = 3.0;  // a place never wanders along a kerb: its objects stay this near its first centre
constexpr double STEP_OUT_MAX = 0.3;    // a place that grew toward the shift held: at most this much further out
constexpr double SIDE_LAT_M = 3.0;      // ... and only with no moving vehicle this near the body on that side
constexpr double SIDE_BACK_M = 15.0;    //     from this far behind ego
constexpr double SIDE_FRONT_M = 40.0;   //     to this far ahead (an oncoming car on that side too)
constexpr double SIDE_MIN_V = 1.0;      //     moving = from this speed
constexpr double PARTIAL_BUFFER = 0.05; // the eased shift keeps this much more than the module's own margin
constexpr double PARTIAL_STEP = 0.3;    // ... else once more this much further out, else the full hold
struct Place
{
  autoware_utils::Polygon2d hull;  // the convex hull of everything seen there (map frame)
  geometry_msgs::msg::Point c0;    // the centre of the object first held there
  double margin{0.0};              // obstacle_stop's lateral margin for the class + LAT_EXTRA (UNKNOWN wins)
  double keep{0.0};                // the module's own lateral margin for the class (largest seen)
  double last_seen{0.0};
  std::string ids;                 // every id seen there, in order
};
std::vector<Place> & places()
{
  static std::vector<Place> p;  // file scope: the manager replaces module instances
  return p;
}
double & places_t()
{
  static double t = -1.0;
  return t;
}
}  // namespace nero_rcl

namespace nero_cgw
{
// NERO_SOA_CORRIDOR_GIVEWAY="gap_m,park_s,side_m,decel" (2026-10-27, corridor job, QUEUE NWC, capture 10-26e #24 "what
// happened this is critical!!", lanelet 44311): a vehicle ahead that stands facing ego or comes toward it in the free
// width of a narrow street, its box reaching into ego's own lane (a car keeping to its own lane while ego is out is
// overtake v6's case) and within CONFLICT_M of ego's body on its planned path (#24: 0af3ae stood in the
// middle of the one-lane corridor between the parked rows; the robot drove on out in the oncoming lane, snapped back
// and stopped face to face, centred, leaving it no room; the operator took over). Ego keeps right: as far as the car
// needs (a coming car whose line clears ego's body by PASS_CLEAR_M: passed at most PASS_V, no stop; a standing one: its
// width + 2 side_m beside ego) and at least KEEP_RIGHT_M right of its lane centre, never past the rightmost lateral place
// on the way that keeps obstacle_stop's lateral margin + LAT_EXTRA from every standing object seen on its right (at most
// 0.15 m inside its lane's right bound), the rightmost itself only for a car running into ego. It stops with its front
// gap_m before the car (a moving car: before where it will be when ego stands), or earlier where the car has width +
// 2 side_m beside ego's body (a place of its own row it reaches going forward); approached at decel m/s2 where it can,
// harder only as needed. The plan is re-done every REPLAN_S. It holds until the car has passed / left ego's way for
// RELEASE_S (then back to the lane centre first if ego kept right of it), or both stood still park_s (a parked car:
// the module's own plan takes over). Giving way launches the module by itself.
// Ahmed 10-24: "it should keep right when it can"; 10-26 (FOLW): "maybe it should have gone right to dynamically let it
// pass instead of stopping fully in front of it". Upstream's dynamic avoidance shifts away from moving oncoming cars
// only and takes no standing car; nothing upstream gives way in a one-lane corridor.
struct Env
{
  bool on{false};
  double gap_m{6.0};
  double park_s{12.0};
  double side_m{0.3};
  double decel{1.0};
};
const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_CORRIDOR_GIVEWAY"); v && *v && std::string(v) != "0") {
      double g = 6.0, p = 12.0, sd = 0.3, d = 1.0;
      std::sscanf(v, "%lf,%lf,%lf,%lf", &g, &p, &sd, &d);
      r.on = true;
      r.gap_m = std::max(2.0, g);
      r.park_s = std::max(1.0, p);
      r.side_m = std::max(0.0, sd);
      r.decel = std::clamp(d, 0.3, 2.5);
    }
    std::fprintf(
      stderr, "[NERO_SOA] corridor_giveway=%d (gap %.1f m, park %.1f s, side %.2f m, decel %.2f)\n", r.on, r.gap_m,
      r.park_s, r.side_m, r.decel);
    return r;
  }();
  return e;
}
constexpr double HORIZON = 45.0;        // cars whose nearest point is within this far ahead
constexpr double CONFLICT_M = 0.5;      // a car's box within this of ego's body on its planned path is in ego's way
constexpr double CONFLICT_MOVING_M = 1.0;  // ... a coming car within this (it passes ego that close)
constexpr double SQUEEZE_M = 0.2;       // a coming car passes the standing objects on its side this close
constexpr double PASS_V = 1.5;          // a coming car that clears ego's keep-right body: ego passes it at most this fast
constexpr double PASS_CLEAR_M = 0.5;    // ... by at least this
constexpr double PASS_LOOK_M = 10.0;    // ... its keep-right line clears the standing objects this far past the meeting
constexpr double KEEP_TRACK_M = 1.5;    // while holding, the car is tracked until its box is this far beyond ego's lane
constexpr double REPLAN_S = 1.0;        // while holding, the keep-right line / wait place are re-planned this often
constexpr double STANDING_V = 0.5;      // standing objects (as RETURN_CLEAR / the corridor check)
constexpr double UNKNOWN_MIN_V = 2.0;   // a moving UNKNOWN counts from here (a standing one never read 2.0 toward ego)
constexpr double FACING_MIN_LAT = 0.25; // a standing car facing ego counts only with its centre this far left of ego's lane
                                        // centre (c08's 58b04f, parked facing ego at the right kerb: -0.18)
constexpr double LAT_EXTRA = 0.15;      // as RETURN_CLEAR: path smoothing / tracking on top of obstacle_stop's margin
constexpr double IN_LANE_M = 0.15;      // keep right at most this far inside the lane's right bound
constexpr double KEEP_RIGHT_M = 0.3;    // meeting a car ego keeps at least this far right of its lane centre where the
                                        // objects seen allow (Ahmed "keep right when it can"; not the rightmost: kerb
                                        // objects that show up only on the way, sim c24 early v7)
constexpr double RELEASE_S = 1.0;       // the car gone / out of the way for this long: the hold ends
constexpr double REACT_S = 1.0;         // a moving car advances this long more while ego stops
constexpr double BACK_S = 4.0;          // back to the lane centre after the car passed: the hold ends by then anyway
constexpr double BACK_PAST_S = 10.0;    // ... on until past the objects hidden from the module while holding: at most
constexpr double STOP_DECEL = 2.5;      // the planning limit (overtake v6's stop at once)
constexpr double STEP = 0.5;
// the path's segment nearest to p, stepped off a degenerate one (two equal points: the offsets divide by its length;
// sim c24 squeeze v16 gave a box 1.2e19 m ahead, v20 lost the kerb fragment 8866c2 that way)
template <class T>
size_t seg_of(const T & points, const geometry_msgs::msg::Point & p, const nero_proj::Proj<T> * proj = nullptr)
{
  // NERO_SOA_PROJ_FAST: the same segment without a path copy (nero_proj.hpp)
  const size_t i = proj ? proj->nearestSegment(p) : nero_mu::findNearestSegmentIndex(points, p);
  const auto ok = [&](const size_t k) {
    return k + 1 < points.size() && autoware_utils::calc_distance2d(points.at(k), points.at(k + 1)) >= 1.0e-3;
  };
  if (ok(i)) return i;
  for (size_t d = 1; d < 5; ++d) {
    if (ok(i + d)) return i + d;
    if (i >= d && ok(i - d)) return i - d;
  }
  return i;
}
}  // namespace nero_cgw

namespace nero_tw
{
// NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY="free_m,v_free,row_len,row_h,aim_m" (2026-10-29, twoway job, QUEUE CGWO; 10-28 #3 / #5 on the
// two-way street 42964 -> 42986, "cars scare it too much"): corridor_1027's give-way (NERO_SOA_CORRIDOR_GIVEWAY) held the
// robot at its pass speed 1.5 m/s for ordinary oncoming cars there: cars hugging the centre line (#5: 0.2-0.5 m over it,
// the direct test), and a car in its own lane taken as pushed over by low UNKNOWN fragments of the oncoming traffic (#3:
// 31b7 0.96 x 1.64 x 0.49 standing beside the moving fragment 0148: the parked-row prediction); the hold then ran on
// through every following car. With this switch:
// - the pass speed follows the room: a coming car whose line clears ego's keep-right body by free_m costs no slow-down
//   (keep right only); between PASS_CLEAR_M and free_m ego passes it at most PASS_V .. v_free (linear: the car's own
//   obstacle_slow_down for moving objects, 0.2 m -> 0.7 m/s .. 0.7 m -> 2.78 m/s, nothing beyond); closer: the wait /
//   stop as before. Between re-plans the cap only drops (a car moving in). The keep-right aims for the car's line aim_m
//   + 0.1 off ego's body where the standing objects on the right allow (Ahmed 10-24 "it should keep right when it can";
//   aim_m 1.1 = obstacle_slow_down's band for moving vehicles, obstacle_filtering.max_lat_margin: inside it that module
//   slows to 2.78 m/s, sim tws c50_9 v7 braked -3.1 for a 9 m/s car 0.8 m off). A car that runs into ego's way after
//   all stops it at once from PASS_CLEAR_M (corridor_1027: half of it; sim tws row_6 v7: a car's rear swinging back
//   round its parked car came 0.23 m close).
// - only on an ordinary two-way street: where they meet, the car has its own lane's room (from ego's lane's left bound to
//   the drivable area's left bound or the nearest real parked-row object on its side: its width + SQUEEZE_M). In the
//   one-lane corridor of #24 (its row leaves it less) corridor_1027's pass at PASS_V and its wait stay as they are.
// - a "parked row" pushing a coming car into ego's lane is a standing vehicle (or pedestrian / bicycle, as before), or a
//   standing UNKNOWN with a vehicle's length along the lane (>= row_len) or of a solid height (>= row_h) standing still
//   >= ROW_STILL_S; low short UNKNOWN fragments (a car's own front, a bump) are not, for this prediction only (every
//   other module still sees them; a fragment that really blocks the car's lane makes the car come over the line: the
//   direct test).
// - while holding, a car standing wholly in its own lane is not the car ego gives way to (as for a fresh one), and for
//   the same coming car the keep-right line never moves back left (only the standing objects on the right move it).
// Unset: corridor_1027 exactly. NERO_SOA_CORRIDOR_GIVEWAY_DEBUG=1: log only ([NERO_SOA_CGWD], every coming candidate).
struct Env
{
  bool on{false};
  double free_m{0.7};
  double v_free{2.78};
  double row_len{2.5};
  double row_h{0.8};
  double aim_m{1.1};
  bool debug{false};
};
const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY"); v && *v && std::string(v) != "0") {
      double fm = 0.7, vf = 2.78, rl = 2.5, rh = 0.8, am = 1.1;
      std::sscanf(v, "%lf,%lf,%lf,%lf,%lf", &fm, &vf, &rl, &rh, &am);
      r.on = true;
      r.free_m = std::max(nero_cgw::PASS_CLEAR_M + 0.05, fm);
      r.v_free = std::max(nero_cgw::PASS_V, vf);
      r.row_len = std::max(0.5, rl);
      r.row_h = std::max(0.3, rh);
      r.aim_m = std::max(r.free_m, am);
    }
    if (const char * v = std::getenv("NERO_SOA_CORRIDOR_GIVEWAY_DEBUG"); v && std::string(v) == "1") {
      r.debug = true;
    }
    std::fprintf(
      stderr,
      "[NERO_SOA] corridor_giveway_twoway=%d (free %.2f m, v_free %.2f m/s, row len %.1f m / h %.2f m, aim %.2f m) debug=%d\n",
      r.on, r.free_m, r.v_free, r.row_len, r.row_h, r.aim_m, r.debug);
    return r;
  }();
  return e;
}
constexpr double ROW_STILL_S = 1.0;  // a solid UNKNOWN counts in a parked row once it has stood this long ...
constexpr double ROW_STILL_M = 0.5;  // ... within this of where it was first seen standing
// how far right the keep-right line aims: the coming car's line this far off ego's body (+ 0.1)
double keep_clear(const bool street)
{
  return env().on && street ? env().aim_m : nero_cgw::PASS_CLEAR_M;
}
// where ego meets a coming car (arc length from ego): ego at least 1 m/s (a standing ego is about to move; if it stays,
// the car passes a standing ego)
double meet_s(const double s_near, const double v_ego, const double v_car)
{
  const double ve = std::max(v_ego, 1.0);
  return std::max(0.0, s_near * ve / std::max(ve + v_car, 0.1));
}
// the pass speed for a coming car whose line clears ego's keep-right body by gap (m): < 0 = no cap
double pass_cap(const double gap)
{
  const auto & e = env();
  if (gap >= e.free_m) return -1.0;
  const double r = std::clamp((gap - nero_cgw::PASS_CLEAR_M) / (e.free_m - nero_cgw::PASS_CLEAR_M), 0.0, 1.0);
  return nero_cgw::PASS_V + r * (e.v_free - nero_cgw::PASS_V);
}
}  // namespace nero_tw

namespace nero_cr
{
// NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED="late_s,clear_m,open_m,slow_s,start_s,no_move_m,linger_s,hyst_m,gate_deg,inlane"
// (2026-10-29, realsim job, then the weave job; Ahmed typed at the realsim drive: "fix the
// avoidance it should only be in very cramped spaces where it would go right and make way"): the give-way (keep right,
// wait / pass slowly) waited for a coming car whose line did not clear ego's keep-right body although the street left it
// 1.7 m more room than it needed beside ego (realsim car run: "9b83 ... room beside 4.15 m (needs 2.41)" -> 0.25 m/s; the
// set with twoway_1029 the same: its street rule only sets the pass speed of a car that already clears ego). With this
// switch a coming car whose line does not clear ego's body is waited for only where it is cramped: ego as far right as
// it can (the rightmost place clear of the standing objects on its right) leaves the car less than its width + 2 side_m
// + open_m beside ego around where they meet (the one-lane corridor of 10-26e #24 measured 2.42 m for 2.40 needed; the
// realsim streets 4.15-4.30 m for 2.41-2.46: open_m keeps every squeeze cramped). Elsewhere ego keeps
// right as far as the car's line needs (at most that rightmost place) and passes it at most twoway's v_free (the car's
// own obstacle_slow_down line for moving vehicles), none once the line leaves free_m: the driver has the room and moves
// over. Never neglected: within slow_s of meeting a line still less than PASS_CLEAR_M off ego's keep-right body = a slow
// close pass at PASS_V (as the corridor's); within late_s one still leaving less than clear_m stops ego (at OPEN_STOP_DECEL
// where it can, latched for that car: from then on the corridor rules for it). The traffic atlas (10-29): oncoming drivers
// make half their move over ~13 m before meeting the robot (v1 / v2 stopped 2.4 s = ~26 m out, -3.4, for a car about to
// move). Needs NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY.
// obstacle_stop / AEB untouched. Unset: the give-way exactly as before.
struct Env
{
  bool on{false};
  double late_s{1.5};
  double clear_m{0.3};
  double open_m{1.0};
  double slow_s{2.5};
  double start_s{3.0};  // v4: on an open street the give-way (keep right for the meeting) starts this long before it
  // v6 (Ahmed 10-29 on the car's two drives: "the static avoidance seems too strong" / "when there are cars on the oncoming
  // lane it moves away from one then returns to center then moves away again then returns this is bad"; the car's log:
  // 55 moves out in 2 drives, 77 of 112 oncoming cars' lines >= 1.0 m off the robot's body): no give-way at all for a
  // coming car whose line clears ego's body where it is by no_move_m (outside obstacle_slow_down's 1.1 m band for moving
  // vehicles: no move, no cap, whatever the street / corridor room says); and once kept right, no way back while
  // another oncoming car that would need a move from the lane centre is due within linger_s: one return after the last
  double no_move_m{-1.0};
  double linger_s{-1.0};
  // v7 (weave job, 2026-10-29; Ahmed on the car's drives: "when there are cars on the oncoming lane it moves away from one
  // then returns to center then moves away again then returns this is bad"; the car's log: 55 moves out in two drives,
  // 20 of 51 spells back at the centre < 5 s): every field below is one mechanism (<= 0: off = v6)
  // - linger_s (redefined, time): after the last oncoming car the robot kept right for has passed, it stays kept right
  //   linger_s (the clock starts again with every next car), then goes back once at the module's minimum lateral jerk;
  //   v6 stayed only while the next car was already within the 45 m horizon (~4 s at speed: the sim stream with 10 s
  //   between meetings went out / back / out 3 times like the field). Upstream: dynamic avoidance holds its avoidance
  //   duration_to_hold_avoidance 3 s after an overtaking object; obstacle_slow_down exits after 5 cycles. The linger ends
  //   early when the module has a target ahead that needs a shift (a parked car: its own plan, from the lane centre) or
  //   the kept-right line would run into a standing object on the right within the next 4 s.
  // - hyst_m: a car being passed stops ego ("runs into ego's way") only once its line comes PASS_CLEAR_M - hyst_m to
  //   ego's keep-right body: the pass was decided at PASS_CLEAR_M, so with the same bar one cycle of box jitter stopped
  //   ego at STOP_DECEL (field: 9 such stops, e.g. 950b / fe1a 0.1 s after "it clears ego: pass it slowly")
  // - gate_deg: a moving vehicle starts a give-way only when it heads within gate_deg of straight against the path where
  //   it is (moving UNKNOWNs: the heading of their own positions over >= 0.4 s); turning / crossing cars are the
  //   intersection module's and obstacle_stop's (field #3 17:06: a turning car's low fragment; 15:56 #4: a car turning
  //   across from a side road, the give-way kept right 0.84 and waited). Upstream dynamic avoidance: an oncoming object
  //   within max_oncoming_object_angle 0.523 rad (30 deg). Holding, the car keeps being tracked as before.
  // - inlane: while giving way, ego's keep-right / second line never leaves its own lane to the left: a standing object
  //   past the meeting that ego can only pass out in the oncoming lane is waited for before it (field #10 17:23:38.9: the
  //   second line round an object in ego's lane went to +2.52, into the oncoming stream -> "runs into ego's way: stop")
  // - far: a moving car more than start_s from the meeting starts no give-way yet (no keep right, no wait) wherever the
  //   comfortable stop for it is still ahead (its latest stop >= the comfortable stop + 0.3 s of driving + 1 m): the
  //   cramped test (room beside ego around the meeting) read a junction mouth as cramped (field #7 17:11:59.6: a car 29 m
  //   out at 1.5 m/s, "wait 6.9 m ahead", 12.8 -> 2.5 km/h; v4's deferral was for open places only)
  // - leave_v: a moving car whose box moves toward its own side at >= leave_v m/s (its lowest edge rising steadily over
  //   >= 0.5 s) is judged by where that edge will be when they meet (at most 1.5 s on): a car finishing a turn across
  //   ego's lane into the oncoming lane is leaving ego's way (field #3 17:06:07: 3531's box diagonal across the lane ->
  //   "wait 2.8 m ahead" at the hardest stop). Only for the start; a box moving toward ego gets no credit.
  double hyst_m{-1.0};
  double gate_deg{-1.0};
  bool inlane{false};
  bool far{false};
  double leave_v{-1.0};
};
constexpr double OPEN_STOP_DECEL = 1.5;  // the late stop on an open street, where the room allows (else STOP_DECEL)
const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED"); v && *v && std::string(v) != "0") {
      double ls = 1.5, cm = 0.3, om = 1.0, ss = 2.5, st = 3.0, nm = -1.0, lg = -1.0, hy = -1.0, gd = -1.0, il = 0.0,
             fa = 0.0, lv = -1.0;
      std::sscanf(
        v, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &ls, &cm, &om, &ss, &st, &nm, &lg, &hy, &gd, &il, &fa, &lv);
      r.on = true;
      r.late_s = std::clamp(ls, 1.0, 6.0);
      r.clear_m = std::clamp(cm, 0.0, 0.5);
      r.open_m = std::max(0.0, om);
      r.slow_s = std::max(r.late_s, ss);
      r.start_s = std::max(r.slow_s, st);
      r.no_move_m = nm;   // < 0: off (v5 and before)
      r.linger_s = lg;    // < 0: off
      r.hyst_m = hy > 0.0 ? std::min(hy, nero_cgw::PASS_CLEAR_M - 0.1) : -1.0;  // v7: the stop bar never below 0.1 m
      r.gate_deg = gd > 0.0 ? std::clamp(gd, 10.0, 45.0) : -1.0;
      r.inlane = il > 0.5;
      r.far = fa > 0.5;
      r.leave_v = lv > 0.0 ? std::max(lv, 0.3) : -1.0;
    }
    std::fprintf(
      stderr,
      "[NERO_SOA] corridor_giveway_cramped=%d (late %.1f s, clear %.2f m, open %.2f m, slow %.1f s, start %.1f s, no move %.2f m, "
      "linger %.1f s, hyst %.2f m, gate %.0f deg, inlane %d, far %d, leave %.2f m/s)\n", r.on, r.late_s, r.clear_m, r.open_m,
      r.slow_s, r.start_s, r.no_move_m, r.linger_s, r.hyst_m, r.gate_deg, r.inlane, r.far, r.leave_v);
    return r;
  }();
  return e;
}
// the pass speed of a coming car on an open street (not cramped), its line gap m off ego's keep-right body where they
// meet, ttm s before they meet: none once it leaves free_m; else v_free while it is still coming (it has the room to
// move over), corridor_1027's PASS_V within late_s while it leaves less than PASS_CLEAR_M (a slow close pass, as the
// corridor's)
double open_cap(const double gap, const double ttm)
{
  if (gap >= nero_tw::env().free_m) return -1.0;
  if (ttm < env().slow_s && gap < nero_cgw::PASS_CLEAR_M) return nero_cgw::PASS_V;
  return nero_tw::env().v_free;
}
// time until ego's front meets the coming car
double ttm(const double s_near, const double front, const double v_ego, const double v_car)
{
  return std::max(0.0, s_near - front) / std::max(v_ego + std::max(v_car, 0.0), 0.1);
}
}  // namespace nero_cr

namespace nero_pk
{
// NERO_SOA_CORRIDOR_GIVEWAY_PARKED=1 (2026-10-29, weave job, problem 2; 10-29 17:05 #2 "too close": keeping right -0.30 ..
// -0.44 for the oncoming fe1a / b797, the give-way passed the parked cars 5361 / 2962 at 0.30-0.38 / 0.47-0.54 m (box
// corners from the robot's body); #1 "nice" 17:05 passed its parked cars at 0.53-0.69 m): while the give-way keeps right,
// standing vehicles on the right get the module's OWN lateral margins for a parked vehicle instead of obstacle_stop's
// (0.1 m + LAT_EXTRA 0.15): never closer than envelope_buffer_margin + lateral_hard_margin_for_parked_vehicle (the car:
// 0.1 + 0.3), and the keep right for a coming car eats into the soft margin (+ lateral_soft_margin 0.35) only as far as the
// car's minimum pass clearance (PASS_CLEAR_M + 0.1) needs; its pass speed then follows the smaller gap (twoway's / the
// open-street cap). The module itself never passes a parked car closer than its hard margin either: the give-way's line
// replaced the module's own shift round it while holding. Objects past the meeting (the second line) and the linger
// keep the soft margin. Other standing objects keep obstacle_stop's margins. Unset: the give-way exactly as before.
struct Env
{
  bool on{false};
};
const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_CORRIDOR_GIVEWAY_PARKED"); v && *v && std::string(v) != "0") r.on = true;
    std::fprintf(stderr, "[NERO_SOA] corridor_giveway_parked=%d\n", r.on);
    return r;
  }();
  return e;
}
}  // namespace nero_pk

namespace nero_ovl
{
bool lane_blocked()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_SOA_LANE_BLOCKED");
    const bool r = v && std::atoi(v) > 0;
    std::fprintf(stderr, "[NERO_SOA] lane_blocked=%d\n", r);
    return r;
  }();
  return on;
}
constexpr double VEHICLE_MIN_V = 1.0;
constexpr double UNKNOWN_MIN_V = 2.5;
constexpr double SUSTAIN_S = 0.3;
constexpr double RESUME_SAFE_S = 1.0;
constexpr double SLOWING_DV = 1.0;
constexpr double SLOWING_WINDOW_S = 2.0;
constexpr double MIN_EASE_DISTANCE = 2.0;
constexpr double BESIDE_MARGIN = 1.0;
constexpr double STOP_DECEL = 2.5;
}  // namespace nero_ovl

namespace nero_ps
{
// NERO_SOA_PATHSTEP_DEBUG=1 (2026-10-28, pathstep job, QUEUE SPS; log only): one line per cycle with ego's real lateral
// place on the reference path, the shift the previous / new output path has at ego, the registered and new shift
// lines, the module's flags and the targets ahead ([NERO_SOA_PS]); a WARN line when the output path at ego moves
// more than 0.2 m in one cycle ([NERO_SOA_PS] STEP)
bool debug()
{
  static const bool r = [] {
    const char * v = std::getenv("NERO_SOA_PATHSTEP_DEBUG");
    return v && std::atoi(v) > 0;
  }();
  return r;
}
}  // namespace nero_ps

namespace nero_pfe
{
// NERO_SOA_PATH_FROM_EGO="tol_m,off_m" (car: "0.1,0.3"; 2026-10-28, pathstep job, QUEUE SPS, captures 10-26e #17 "why" (MRM) / #24 "what
// happened this is critical!!"): the planned path stepped sideways under the robot (#17: 1.83 m at 1.8 m/s, -0.36 rad,
// AEB -> MRM; #24: 0.76 m at 3.4 m/s, a 23 deg snap). The module's NERO freezes (overtake v6's pause incl.
// LANE_BLOCKED, RETURN_CLEAR, the corridor give-way: neroFreezeShift) drop the line ego is on and ease flat from ego,
// from the previous path's shift at ego and not the robot's place or sideways motion; when registered lines pass,
// the path at the robot is re-based. Sim on the car (c06s truck19: 0.57-0.83 m at 3.7 m/s, steer reversed to -0.23 rad;
// #17's placement: the pause pulled the plan into the truck beside the robot, stranded for good). Upstream #11627
// (isValidShiftLine: a new line's path within 0.1 m of ego's real position) guards new stock lines only.
// Each cycle the new plan is compared with the module's previous plan around the robot (S_BACK behind to S_FRONT
// ahead, exactly: the previous lines drawn over this reference): when it moved there by more than tol_m, it is blended in from the previous output (moved onto the robot's real place when
// that is more than off_m off it, and continued along the robot's heading) over the length the module's maximum lateral
// jerk allows at ego's speed, anchored on the map (a smooth S, slope-continuous at the robot). Stock lines start after
// the prepare distance (>= 1 m) and never trigger it. Overtake v6's pause (and LANE_BLOCKED's) also checks its way back into the lane
// against standing objects with obstacle_stop's margins: one it runs into that holding ego's shift clears makes it hold
// the shift (LANE_BLOCKED, never further out) or not pause (an oncoming car: v6 decides as when no way back fits).
struct Env
{
  bool on{false};
  double tol{0.1};  // a jump at the robot (m); a kink is SLOPE_TOL
  double off{0.3};  // the robot this far off the new plan: the blend starts from the robot's place (m)
};
const Env & env()
{
  static const Env e = [] {
    Env r;
    const char * v = std::getenv("NERO_SOA_PATH_FROM_EGO");
    if (v && *v && std::string(v) != "0") {
      r.on = true;
      double a = 0.0, b = 0.0;
      const int n = std::sscanf(v, "%lf,%lf", &a, &b);
      if (n >= 1 && a > 0.0) r.tol = a;
      if (n >= 2 && b > 0.0) r.off = b;
    }
    std::fprintf(stderr, "[NERO_SOA] path_from_ego=%d tol=%.2f off=%.2f\n", r.on, r.tol, r.off);
    return r;
  }();
  return e;
}
constexpr double S_BACK = 6.0;     // the stretch around ego checked for a change: from this far behind (the planned
                                   // trajectory starts ~5 m behind ego: a path re-based behind a lagging robot moves it
                                   // at the robot, e.g. RETURN_CLEAR's hold dropping the passed line) ...
constexpr double S_FRONT = 0.5;    // ... to this far ahead (stock lines start after the prepare distance, >= 1 m)
constexpr double S_FAR = 40.0;     // how far the start profile is kept
constexpr double MIN_LEN = 2.0;
constexpr double V_MIN = 1.0;      // the module's lowest speed in its jerk map
constexpr double MAX_DPSI = 0.3;   // the robot's heading against the reference, at most (rad)
constexpr double MAX_EXTRA = 0.2;  // its sideways rate against the profile it was led along, at most (m per m)
constexpr double ACC_SCALE = 1.5;  // the blend's lateral acceleration bound over the module's (comfort) maximum: a
                                   // give-way's keep-right that turns the robot back from moving out stays as prompt
                                   // as the module asks (corridor_1027's c24 late: 0.62 m instead of 0.79 at 1.0)
constexpr double SLOPE_TOL = 0.1;  // a kink at the robot in the plan (m per m, ~6 deg) the robot cannot follow
constexpr double CHANGED = 0.02;   // the plan changed in front of the robot (m): then a jump / kink / robot off decides
constexpr double MAX_S_H = 6.0;    // how far that sideways motion is carried on, at most (m)
}  // namespace nero_pfe

StaticObstacleAvoidanceModule::StaticObstacleAvoidanceModule(
  const std::string & name, rclcpp::Node & node, std::shared_ptr<AvoidanceParameters> parameters,
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> & rtc_interface_ptr_map,
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>> &
    objects_of_interest_marker_interface_ptr_map,
  const std::shared_ptr<PlanningFactorInterface> & planning_factor_interface)
: SceneModuleInterface{name, node, rtc_interface_ptr_map, objects_of_interest_marker_interface_ptr_map, planning_factor_interface},  // NOLINT
  helper_{std::make_shared<AvoidanceHelper>(parameters)},
  parameters_{parameters},
  generator_{parameters}
{
}

bool StaticObstacleAvoidanceModule::isExecutionRequested() const
{
  RCLCPP_DEBUG(getLogger(), "AVOIDANCE isExecutionRequested");

  // Check ego is in preferred lane
  updateInfoMarker(avoid_data_);
  updateDebugMarker(BehaviorModuleOutput{}, avoid_data_, path_shifter_, debug_data_);

  // there is object that should be avoid. return true.
  if (!!avoid_data_.stop_target_object) {
    return true;
  }

  // NERO_SOA_CORRIDOR_GIVEWAY: giving way launches the module by itself (its own targets may all be unavoidable, e.g.
  // a parked car registered only once ego moved: sim c24 late v9, where the keep-right line and the speed cap never
  // reached the path)
  if (nero_cgw_active_) {
    return true;
  }

  if (avoid_data_.new_shift_line.empty()) {
    return false;
  }

  // NERO_SOA_EGO_ANCHOR: a car a person left off its path (seeded shift beyond the execution threshold) asks for the module
  // with no target too: its return line brings the car back to the lane from where it is
  if (nero_anchor_on_ && helper_->isShifted()) {
    return true;
  }

  return std::any_of(
    avoid_data_.target_objects.begin(), avoid_data_.target_objects.end(),
    [this](const auto & o) { return !helper_->isAbsolutelyNotAvoidable(o); });
}

bool StaticObstacleAvoidanceModule::isExecutionReady() const
{
  RCLCPP_DEBUG_STREAM(getLogger(), "---Avoidance GO/NO-GO status---");
  RCLCPP_DEBUG_STREAM(getLogger(), std::boolalpha << "SAFE:" << avoid_data_.safe);
  RCLCPP_DEBUG_STREAM(getLogger(), std::boolalpha << "COMFORTABLE:" << avoid_data_.comfortable);
  RCLCPP_DEBUG_STREAM(getLogger(), std::boolalpha << "VALID:" << avoid_data_.valid);
  RCLCPP_DEBUG_STREAM(getLogger(), std::boolalpha << "READY:" << avoid_data_.ready);
  return avoid_data_.safe && avoid_data_.comfortable && avoid_data_.valid && avoid_data_.ready;
}

AvoidanceState StaticObstacleAvoidanceModule::getCurrentModuleState(
  const AvoidancePlanningData & data) const
{
  const bool has_avoidance_target = std::any_of(
    data.target_objects.begin(), data.target_objects.end(),
    [this](const auto & o) { return !helper_->isAbsolutelyNotAvoidable(o); });

  // NERO_SOA_SQUEEZE v7 (mainlane-14, with field 12 <hold_s>): in a recognised squeeze one cycle in which every target reads "absolutely not
  // avoidable" (a one-frame outline of the corner reaching -0.30 m) must not CANCEL the not-yet-started centring line: the re-plan needed a
  // new approval, ~0.3 s without an approved shift, obstacle_stop planned at the corner 9-10 m ahead (m14g run 4, m14j runs 1 / 3). The
  // registered plan stays through such a gap of up to hold_s; obstacle_stop / AEB still stop for anything really in the way
  static double nero_sq_avoidable_t = -1.0;
  const double nero_now = clock_->now().seconds();
  const auto & sqe = nero_squeeze::env();
  const bool nero_in_squeeze =
    sqe.on && sqe.hold > 0.0 && sqe.pair > 0.0 &&
    !nero_squeeze::squeezeVehicles(
       data.target_objects, data.other_objects, planner_data_->dynamic_object.get(), data.reference_path.points, getEgoPose(),
       planner_data_->parameters.base_link2front, planner_data_->parameters.base_link2rear, planner_data_->parameters.vehicle_width,
       parameters_->object_parameters.at(ObjectClassification::UNKNOWN).lateral_hard_margin)
       .empty();
  if (has_avoidance_target) {
    if (nero_in_squeeze) nero_sq_avoidable_t = nero_now;
    return AvoidanceState::RUNNING;
  }
  if (
    nero_in_squeeze && nero_sq_avoidable_t > 0.0 && nero_now >= nero_sq_avoidable_t && nero_now - nero_sq_avoidable_t <= sqe.hold &&
    !path_shifter_.getShiftLines().empty() && !helper_->isShifted()) {
    static rclcpp::Clock nero_sqc2_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(
      getLogger(), nero_sqc2_clock, 500,
      "[NERO_SOA_SQUEEZE] hold: no target avoidable this cycle (%.2f s after the last); the registered plan is kept, not cancelled",
      nero_now - nero_sq_avoidable_t);
    return AvoidanceState::RUNNING;
  }

  // NERO_SOA_SIDE_LANE: the side wait's target is still ahead (it may read INSUFFICIENT_* for a cycle): keep the module
  // (and its stop) instead of exiting and re-entering beside the target
  if (!nero_side_wait_id_.empty()) {
    for (const auto & o : data.target_objects) {
      if (to_hex_string(o.object.object_id) == nero_side_wait_id_ && o.longitudinal > 0.0) {
        return AvoidanceState::RUNNING;
      }
    }
  }

  // If the ego is on the shift line, keep RUNNING.
  {
    const size_t idx = planner_data_->findEgoIndex(path_shifter_.getReferencePath().points);
    const auto within = [](const auto & line, const size_t idx) {
      return line.start_idx < idx && idx < line.end_idx;
    };
    for (const auto & shift_line : path_shifter_.getShiftLines()) {
      if (within(shift_line, idx)) {
        return AvoidanceState::RUNNING;
      }
    }
  }

  const bool has_shift_point = !path_shifter_.getShiftLines().empty();
  const bool has_base_offset =
    std::abs(path_shifter_.getBaseOffset()) > parameters_->lateral_execution_threshold;

  if (has_base_offset) {
    return AvoidanceState::RUNNING;
  }

  // Nothing to do. -> EXIT.
  if (!has_shift_point) {
    return AvoidanceState::SUCCEEDED;
  }

  // Be able to canceling avoidance path. -> EXIT.
  if (!helper_->isShifted() && parameters_->enable_cancel_maneuver) {
    return AvoidanceState::CANCEL;
  }

  return AvoidanceState::RUNNING;
}

bool StaticObstacleAvoidanceModule::canTransitSuccessState()
{
  const auto & data = avoid_data_;

  // Change input lane. -> EXIT.
  if (!isDrivingSameLane(helper_->getPreviousDrivingLanes(), data.current_lanelets)) {
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 3000, "Previous module lane is updated. Exit.");
    return true;
  }

  helper_->setPreviousDrivingLanes(data.current_lanelets);

  // Reach input path end point. -> EXIT.
  {
    const auto idx = planner_data_->findEgoIndex(data.reference_path.points);
    if (idx == data.reference_path.points.size() - 1) {
      arrived_path_end_ = true;
    }

    constexpr double THRESHOLD = 1.0;
    const auto is_further_than_threshold =
      calc_distance2d(getEgoPose(), autoware_utils::get_pose(data.reference_path.points.back())) >
      THRESHOLD;
    if (is_further_than_threshold && arrived_path_end_) {
      RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 3000, "Reach path end point. Exit.");
      return true;
    }
  }

  return data.state == AvoidanceState::CANCEL || data.state == AvoidanceState::SUCCEEDED;
}

void StaticObstacleAvoidanceModule::fillFundamentalData(
  AvoidancePlanningData & data, DebugData & debug)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  if (getPreviousModuleOutput().reference_path.points.empty()) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 5000, "Previous module reference path is empty. Skip processing.");
    return;
  }

  // reference pose
  data.reference_pose =
    utils::getUnshiftedEgoPose(getEgoPose(), helper_->getPreviousSplineShiftPath());

  // lanelet info
  data.current_lanelets = utils::static_obstacle_avoidance::getCurrentLanesFromPath(
    getPreviousModuleOutput().reference_path, planner_data_);

  if (data.current_lanelets.empty()) {
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 5000, "Current lanelets is empty. Skip processing.");
    return;
  }

  data.extend_lanelets = utils::static_obstacle_avoidance::getExtendLanes(
    data.current_lanelets, getEgoPose(), planner_data_);

  lanelet::ConstLanelet closest_lanelet{};
  if (nero_geom_fast::getClosestLanelet(
        data.current_lanelets, getEgoPose(), &closest_lanelet))
    data.closest_lanelet = closest_lanelet;

  // expand drivable lanes
  const auto is_within_current_lane =
    utils::static_obstacle_avoidance::isWithinLanes(data.closest_lanelet, planner_data_);
  const auto red_signal_lane_itr = std::find_if(
    data.current_lanelets.begin(), data.current_lanelets.end(), [&](const auto & lanelet) {
      if (utils::traffic_light::isTrafficSignalStop({lanelet}, planner_data_)) {
        return true;
      }
      const auto next_lanes = planner_data_->route_handler->getNextLanelets(lanelet);
      return utils::traffic_light::isTrafficSignalStop(next_lanes, planner_data_);
    });
  const auto not_use_adjacent_lane =
    is_within_current_lane && red_signal_lane_itr != data.current_lanelets.end();

  std::for_each(
    data.current_lanelets.begin(), data.current_lanelets.end(), [&](const auto & lanelet) {
      if (!not_use_adjacent_lane || red_signal_lane_itr->id() != lanelet.id()) {
        data.drivable_lanes.push_back(
          utils::static_obstacle_avoidance::generateExpandedDrivableLanes(
            lanelet, planner_data_, parameters_));
      } else {
        data.drivable_lanes.push_back(
          utils::static_obstacle_avoidance::generateNotExpandedDrivableLanes(lanelet));
        data.red_signal_lane = lanelet;
      }
    });
  nero_te::expand(data.drivable_lanes, data.current_lanelets, planner_data_->route_handler, getLogger(), *clock_);
  nero_tn::expand(data.drivable_lanes, data.current_lanelets, planner_data_->route_handler, getLogger(), *clock_);

  // calc drivable bound
  auto tmp_path = getPreviousModuleOutput().path;
  const auto shorten_lanes = utils::cutOverlappedLanes(tmp_path, data.drivable_lanes);
  const auto use_left_side_hatched_road_marking_area = [&]() {
    if (!not_use_adjacent_lane) {
      return true;
    }
    return !planner_data_->route_handler->getRoutingGraphPtr()->left(*red_signal_lane_itr);
  }();
  const auto use_right_side_hatched_road_marking_area = [&]() {
    if (!not_use_adjacent_lane) {
      return true;
    }
    return !planner_data_->route_handler->getRoutingGraphPtr()->right(*red_signal_lane_itr);
  }();
  data.left_bound = utils::calcBound(
    getPreviousModuleOutput().path, planner_data_, shorten_lanes,
    use_left_side_hatched_road_marking_area, parameters_->use_intersection_areas,
    parameters_->use_freespace_areas, true);
  data.right_bound = utils::calcBound(
    getPreviousModuleOutput().path, planner_data_, shorten_lanes,
    use_right_side_hatched_road_marking_area, parameters_->use_intersection_areas,
    parameters_->use_freespace_areas, false);

  // reference path
  if (isDrivingSameLane(helper_->getPreviousDrivingLanes(), data.current_lanelets)) {
    data.reference_path_rough = extendBackwardLength(getPreviousModuleOutput().path);
  } else {
    data.reference_path_rough = getPreviousModuleOutput().path;
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 3000,
      "Previous module lane is updated. Don't use latest reference path.");
  }

  // resampled reference path
  data.reference_path = utils::resamplePathWithSpline(
    data.reference_path_rough, parameters_->resample_interval_for_planning);

  // closest index
  data.ego_closest_path_index = planner_data_->findEgoIndex(data.reference_path.points);

  // arclength from ego pose (used in many functions)
  ruler_ = std::make_shared<utils::static_obstacle_avoidance::LaneRuler>(data.reference_path, getEgoPosition());
  generator_.setRuler(ruler_);
  data.arclength_from_ego = utils::calcPathArcLengthArray(
    data.reference_path, 0, data.reference_path.points.size(),
    nero_mu::calcSignedArcLength(data.reference_path.points, getEgoPosition(), 0));

  data.is_allowed_goal_modification =
    utils::isAllowedGoalModification(planner_data_->route_handler);
  data.distance_to_red_traffic_light = utils::traffic_light::calcDistanceToRedTrafficLight(
    data.current_lanelets, data.reference_path_rough, planner_data_);

  data.to_return_point = utils::static_obstacle_avoidance::calcDistanceToReturnDeadLine(
    data.current_lanelets, data.reference_path_rough, planner_data_, parameters_,
    data.distance_to_red_traffic_light, data.is_allowed_goal_modification);

  data.to_start_point = utils::static_obstacle_avoidance::calcDistanceToAvoidStartLine(
    data.current_lanelets, parameters_, data.distance_to_red_traffic_light);

  // filter only for the latest detected objects.
  fillAvoidanceTargetObjects(data, debug);

  // compensate lost object which was avoidance target. if the time hasn't passed more than
  // threshold since perception module lost the target yet, this module keeps it as avoidance
  // target.
  // NERO_SOA_FIX_10669=1: port of upstream #10669: snapshot the latest detected targets, compensate from the stored
  // objects without touching them, and refresh the stored objects from the snapshot after its necessity is filled (below).
  // Unset = the car (the stored objects refreshed here, before the necessity is filled).
  const bool fix_10669 = utils::static_obstacle_avoidance::nero_fix_10669();
  ObjectDataArray current_target_objects_snapshot;
  if (fix_10669) {
    current_target_objects_snapshot = data.target_objects;
    utils::static_obstacle_avoidance::compensateLostTargetObjects(data, registered_objects_, planner_data_);
  } else {
    utils::static_obstacle_avoidance::compensateLostTargetObjects(
      registered_objects_, data, clock_->now(), planner_data_, parameters_);
  }

  // NERO_SOA_ROUTE_LC=<m> (lca job 2026-10-28): a target this module would pass by shifting toward the side the route's
  // own lane change goes (the route's preferred lane lies on that side of the object's lane), with less than <m> per
  // change still due between its far end and the end of the current lanes, is left to the lane change module: it is no
  // avoidance target here (other_objects, IS_NOT_TARGET_OBJECT). After avoid-and-return the changes need the return
  // (~11 m at the module's nominal speed), their own buffer (11.2 m for one, 32.4 m for two) and a window to find a gap
  // (~5 s at the 2.5 m/s two-change crawl): 28 m per change. Sim: a car parked 47.8 m before the end kept by this module
  // stood the robot for good past its terminal start (S1 park_s20 at 22 m per change); one 61.8 m before it (abl base, a
  // dense stream) handed over stood the robot behind it at the junction exit for good (at 80 m from the lane end). The lane change module keeps its waiting place behind such an object with room to change
  // (upstream #5236, "maintain distance to front object") and changes at the first safe gap; obstacle_stop still stops
  // for it. 10-27 #6 / 10-25 #29 / #30: the shift round a car parked near the end of 93795 made this module a waiting,
  // launch-locked candidate (exclusive in slot 2) for ~30 s, so lane_change_left was never asked until past its
  // terminal start; then the module returned the robot into the lane that ends (stuck there, the operator took over).
  // An object the module already shifts for (in its registered lines) is never handed over. Unset = the car.
  {
    static const double route_lc_m = [] {
      const char * v = std::getenv("NERO_SOA_ROUTE_LC");
      const double m = v != nullptr ? std::atof(v) : -1.0;
      if (m > 0.0) {
        std::fprintf(stderr, "[NERO_SOA] route_lc=%.1f\n", m);
      }
      return m;
    }();
    // NERO_SOA_ROUTE_LC_PASS=<P> (mainlane-18, 2026-11-15, LC19): hand an object over only when the lane change can PASS it,
    // i.e. its lateral motion can start >= P m before the object's near end. The lane change may start its lateral motion
    // only where the current lanes have a lane-changeable neighbour on the change side (prepares shorter than the distance to
    // the target lanes' start are skipped; "lane change start is behind target lanelet" throws), and its "room to change"
    // stop is clamped to that start. 11-04 15:09 (KRS start, 93787): a SUV standing at the right kerb where 93787's
    // lane-change zone begins (its near end 0.75-1.03 m past the zone start); 81349 / 79961 have only ADJACENT left
    // neighbours (solid line in the map), so no lane change could ever pass it: handed over, the robot stood 5 m behind it
    // for good (two field takeovers). Kept here, static avoidance passes it over the adjacent lane (sim lc19s, m18d) and the
    // route change follows from the shifted path. A kept object stays kept while it is seen (latched per id, the box
    // jitters). P = 12 m: the lane change's minimum lane-changing length at a crawl (~9.2 m, NERO_LC_ROUTE_GATE "rest 1")
    // + the robot's front overhang 1.25 m + margin. Unset = the hand-over as before (route_lc only).
    static const double route_lc_pass_m = [] {
      const char * v = std::getenv("NERO_SOA_ROUTE_LC_PASS");
      const double m = v != nullptr ? std::atof(v) : -1.0;
      if (m > 0.0) {
        std::fprintf(stderr, "[NERO_SOA] route_lc_pass=%.1f\n", m);
      }
      return m;
    }();
    // NERO_SOA_ROUTE_LC_SIDE=1 (mainlc-3, 2026-12-08, RLEAN-F2): the hand-over above also for a target on the CHANGE side of
    // its lane (this module would pass it by shifting AWAY from the route's own lane change), with less than <m> per change
    // still due between its far end and the end of the current lanes, while the change can still be made before it: its near
    // end is >= NERO_SOA_ROUTE_LC_PASS m (12 when that switch is unset) past the start of the change zone AND ahead of ego.
    // Latched per id (2 s unseen), so the hand-over holds as ego closes in while the change waits for a gap (the lane change
    // keeps its waiting place behind it with room to change; obstacle_stop still stops for it). Abbas W 12-04 16:39 (scene
    // mainlc/f2_1204, map e66): flat UNKNOWNs of the speed bump at the end of the middle lane, one on its LEFT half 37 m
    // ahead, a left change due 41 m before the lane ends: this module kept it, planned a 1.10 m shift to the RIGHT (the robot
    // stood with its nose 4 deg right: Ahmed "it also leans right ?!") and, a launch-locked candidate, kept lane_change_left
    // from starting for 10 s (34.3-44.7 s), so the robot ran up to the bump instead of changing. An object this module
    // already shifts for is never handed over. Unset = the car.
    static const bool route_lc_side = [] {
      const char * v = std::getenv("NERO_SOA_ROUTE_LC_SIDE");
      const bool on = v != nullptr && std::atoi(v) > 0;
      if (on) {
        std::fprintf(stderr, "[NERO_SOA] route_lc_side=1\n");
      }
      return on;
    }();
    if (route_lc_m > 0.0 && !data.target_objects.empty() && !data.current_lanelets.empty()) {
      const auto & rh = planner_data_->route_handler;
      const double dist_to_end = utils::getDistanceToEndOfLane(getEgoPose(), data.current_lanelets);
      const auto registered = generator_.getRawRegisteredShiftLine();
      static std::unordered_map<std::string, double> last_log;
      static std::unordered_map<std::string, double> pass_kept;  // id -> last time seen kept (NERO_SOA_ROUTE_LC_PASS latch)
      static std::unordered_map<std::string, double> side_given;  // id -> last time seen handed over (NERO_SOA_ROUTE_LC_SIDE latch)
      const double now_s = clock_->now().seconds();
      for (auto it = pass_kept.begin(); it != pass_kept.end();) {
        it = (now_s - it->second > 2.0) ? pass_kept.erase(it) : std::next(it);
      }
      for (auto it = side_given.begin(); it != side_given.end();) {
        it = (now_s - it->second > 2.0) ? side_given.erase(it) : std::next(it);
      }
      // room between the change zone's start and the object's near end, measured from the OBJECT's own lanelet backwards: the
      // zone = the run of consecutive current lanelets with a lane-changeable neighbour on the given side that ends in the
      // object's lanelet; < 0 when the object's lanelet has no such neighbour (no change can start before it there). It does
      // not depend on where ego is (a robot waiting within P m of an object in a lane changeable along its whole length keeps
      // handing it over: lca S1) and needs no closest-lanelet search for ego (gate m18l/m: one more upstream closest-lanelet
      // search per cycle - nero_geom_fast is off on the car - cost static avoidance ~+0.8 ms p50).
      const auto rg = rh->getRoutingGraphPtr();
      const auto room_before_zone = [&](const lanelet::ConstLanelet & olane, const ObjectData & obj, const bool left) {
        const auto has_nb = [&](const lanelet::ConstLanelet & ll) {
          return static_cast<bool>(left ? rg->left(ll) : rg->right(ll));
        };
        if (!has_nb(olane)) return -1.0;
        double room = lanelet::utils::getArcCoordinates({olane}, obj.getPose()).length - 0.5 * obj.length;
        const auto it = std::find_if(data.current_lanelets.begin(), data.current_lanelets.end(), [&](const auto & ll) {
          return ll.id() == olane.id();
        });
        for (auto j = it; j != data.current_lanelets.begin() && it != data.current_lanelets.end();) {
          --j;
          if (!has_nb(*j)) break;
          room += lanelet::utils::getLaneletLength2d(*j);
        }
        return room;
      };
      ObjectDataArray kept;
      for (auto & o : data.target_objects) {
        const bool shifting_for_it = std::any_of(registered.begin(), registered.end(), [&](const auto & al) {
          return al.object.object.object_id == o.object.object_id;
        });
        lanelet::ConstLanelet lane;
        const bool has_lane =
          nero_geom_fast::getClosestLanelet(data.current_lanelets, o.getPose(), &lane);
        const int num = has_lane ? rh->getNumLaneToPreferredLane(lane) : 0;
        const bool on_right = utils::static_obstacle_avoidance::isOnRight(o);
        const bool toward_route_lc = (num > 0 && on_right) || (num < 0 && !on_right);
        const double room_after = dist_to_end - (o.longitudinal + o.length);
        if (
          route_lc_side && num != 0 && !toward_route_lc && !shifting_for_it &&
          room_after < route_lc_m * std::abs(num)) {
          const auto id = to_hex_string(o.object.object_id).substr(0, 8);
          const double need = route_lc_pass_m > 0.0 ? route_lc_pass_m : 12.0;
          const double near_end = o.longitudinal - 0.5 * o.length;
          const bool latched = side_given.count(id) > 0;
          const double room_before = latched ? 0.0 : room_before_zone(lane, o, num > 0);
          if (latched || (room_before >= need && near_end >= need)) {
            side_given[id] = now_s;
            o.info = ObjectInfo::IS_NOT_TARGET_OBJECT;
            data.other_objects.push_back(o);
            static std::unordered_map<std::string, double> side_log;
            if (!latched || now_s - side_log[id] > 2.0) {
              side_log[id] = now_s;
              RCLCPP_INFO(
                getLogger(),
                "[NERO_SOA_ROUTE_LC_SIDE] %s left to the lane change module: on the change side, %d change(s) to the %s "
                "from lane %ld, its near end %.1f m ahead, %.1f m from its far end to the end of the current lanes "
                "(< %.1f)%s",
                id.c_str(), std::abs(num), num > 0 ? "left" : "right", lane.id(), near_end, room_after,
                route_lc_m * std::abs(num), latched ? " [latched]" : "");
            }
            continue;
          }
        }
        if (route_lc_pass_m > 0.0 && !shifting_for_it && toward_route_lc && room_after < route_lc_m * std::abs(num)) {
          const auto id = to_hex_string(o.object.object_id).substr(0, 8);
          const double room_before = room_before_zone(lane, o, num > 0);
          const double to_start = o.longitudinal - room_before;  // where the change zone starts, from ego (log only)
          const bool latched = pass_kept.count(id) > 0;
          if (latched || room_before < route_lc_pass_m) {
            pass_kept[id] = now_s;
            static std::unordered_map<std::string, double> pass_log;  // its own limiter: the first keep always prints
            if (!latched || now_s - pass_log[id] > 2.0) {
              pass_log[id] = now_s;
              RCLCPP_INFO(
                getLogger(),
                "[NERO_SOA_ROUTE_LC_PASS] %s kept for this module: no lane change can pass it (%d change(s) to the %s from "
                "lane %ld; the change zone starts %.1f m ahead, the object's near end is %.1f m ahead: %.1f < %.1f m)%s",
                id.c_str(), std::abs(num), num > 0 ? "left" : "right", lane.id(),
                to_start, o.longitudinal, room_before, route_lc_pass_m,
                latched ? " [latched]" : "");
            }
            kept.push_back(o);
            continue;
          }
        }
        if (!shifting_for_it && toward_route_lc && room_after < route_lc_m * std::abs(num)) {
          o.info = ObjectInfo::IS_NOT_TARGET_OBJECT;
          data.other_objects.push_back(o);
          const auto id = to_hex_string(o.object.object_id).substr(0, 8);
          const double now = clock_->now().seconds();
          if (now - last_log[id] > 2.0) {
            last_log[id] = now;
            RCLCPP_INFO(
              getLogger(),
              "[NERO_SOA_ROUTE_LC] %s left to the lane change module: %d change(s) to the %s from lane %ld, "
              "%.1f m ahead, %.1f m from its far end to the end of the current lanes (< %.1f)",
              id.c_str(), std::abs(num), num > 0 ? "left" : "right", lane.id(), o.longitudinal, room_after,
              route_lc_m * std::abs(num));
          }
          continue;
        }
        kept.push_back(o);
      }
      data.target_objects = kept;
    }
  }

  // NERO_SOA_ABLC_HANDOFF=<hold_s> (mainlane 2026-11-11): a target avoidance_by_lane_change requested a lane change for
  // within the last <hold_s> is left to it (other_objects, IS_NOT_TARGET_OBJECT), unless this module already shifts for
  // it (its registered lines). Both modules sit in slot 2; avoidance_by_lane_change comes first and is exclusive while it
  // requests, but any one cycle without its request (the cycle after a cancel by the lane change's strict hold: its lanes
  // are rebuilt; a path search that finds nothing for a cycle) launched this module for the object, and an approved static
  // avoidance never lets avoidance_by_lane_change start again (not simultaneous): it straddled round the object instead of
  // changing lanes (sim lc05 drv_yield 1111-0813: approved change cancelled at 0.2 s, this module took the wall at once).
  // Once avoidance_by_lane_change stops requesting for <hold_s> (object nearer than its minimum lengths, no lane, no path)
  // the object is this module's again: the late fallback as before. Unset = the car.
  // Only an APPROVED static avoidance keeps an object it has registered a line for: a waiting candidate registers its line
  // too, and as a candidate it locks new module launches in the slot (lockNewModuleLaunch), so avoidance_by_lane_change
  // could not even become a candidate (sim r24b: ABLC requested every cycle for 12 s while this module waited to shift).
  if (utils::static_obstacle_avoidance::nero_ablc_handoff_hold() > 0.0 && !data.target_objects.empty()) {
    const auto registered = generator_.getRawRegisteredShiftLine();
    const bool approved = getCurrentStatus() == ModuleStatus::RUNNING;
    const double now = clock_->now().seconds();
    static std::unordered_map<std::string, double> last_log;
    ObjectDataArray kept;
    for (auto & o : data.target_objects) {
      const auto id = to_hex_string(o.object.object_id);
      const bool shifting_for_it = approved && std::any_of(registered.begin(), registered.end(), [&](const auto & al) {
        return al.object.object.object_id == o.object.object_id;
      });
      if (!shifting_for_it && utils::static_obstacle_avoidance::nero_ablc_claimed(id, now)) {
        o.info = ObjectInfo::IS_NOT_TARGET_OBJECT;
        data.other_objects.push_back(o);
        const auto sid = id.substr(0, 8);
        if (now - last_log[sid] > 2.0) {
          last_log[sid] = now;
          RCLCPP_INFO(
            getLogger(), "[NERO_SOA_ABLC] %s left to avoidance_by_lane_change: %.1f m ahead", sid.c_str(),
            o.longitudinal);
        }
        continue;
      }
      kept.push_back(o);
    }
    data.target_objects = kept;
  }

  // once an object filtered for boundary clipping, this module keeps the information until the end
  // of execution.
  utils::static_obstacle_avoidance::updateClipObject(clip_objects_, data);

  // calculate various data for each target objects.
  fillAvoidanceTargetData(data.target_objects);
  // NERO_SOA_SQUEEZE (nero_squeeze.hpp (5), field 9): in a squeeze, still barrier pieces within the gate ask for the centre of the
  // room left to the squeeze's bound (never less than stock) and need avoiding: the robot centres in the gap early
  if (nero_squeeze::env().on && nero_squeeze::env().centre > 0.0) {
    const double vw = planner_data_->parameters.vehicle_width;
    const double hard_unknown = parameters_->object_parameters.at(ObjectClassification::UNKNOWN).lateral_hard_margin;
    const auto sqv = nero_squeeze::squeezeVehicles(
      data.target_objects, data.other_objects, planner_data_->dynamic_object.get(), data.reference_path.points, getEgoPose(),
      planner_data_->parameters.base_link2front, planner_data_->parameters.base_link2rear, vw, hard_unknown);
    if (!sqv.empty()) {
      static rclcpp::Clock nero_sqc_clock(RCL_STEADY_TIME);
      for (auto & o : data.target_objects) {
        if (!nero_squeeze::inGate(o, vw) || !o.avoid_margin.has_value()) continue;
        const double ovh = o.overhang_points.front().first;  // signed (left +)
        const bool right = utils::static_obstacle_avoidance::isOnRight(o);
        const auto side = nero_squeeze::vehicleSide(sqv, planner_data_->dynamic_object.get(), data.reference_path.points, right);
        if (!side) continue;
        const double gap = *side + std::abs(ovh) * (right == (ovh < 0.0) ? 1.0 : -1.0);  // barrier edge -> the vehicles' near side
        const double min_m = hard_unknown * o.distance_factor + 0.5 * vw;
        const double max_m = std::min(
          o.to_road_shoulder_distance - parameters_->hard_drivable_bound_margin - 0.5 * vw, gap - 0.5 * vw - nero_squeeze::env().veh_clear);
        if (max_m < min_m) continue;
        const double centre = std::clamp(0.5 * gap, min_m, max_m);
        const double before = o.avoid_margin.value();
        // v3 (mainlane-14): never MORE than keeps veh_clear to the squeeze's vehicles either: stock's own margin (e.g. on a
        // one-pose box that jumped toward the lane centre) made a candidate pass a queued car within 0.3 m -> "unsafe" ->
        // overtake v6's start-yield dropped the shift -> obstacle_stop at the corner for good (m14a run 2); such a margin
        // is lowered to the centre (still >= the stock hard margin to the barrier)
        const bool too_close = before > max_m + 1.0e-3;
        double m_final = too_close ? centre : std::max(before, centre);
        // v6 (mainlane-14): hold the target SHIFT per barrier piece within 0.10 m (the module quantises shifts to 0.1 m): the corner's
        // outline flickers a few cm a frame, the centring target hovered at the rounding boundary (0.14 / 0.17 m), the rounded line
        // flipped 0.1 / 0.2 before the shift had started and the registered line was replaced -> ~0.3 s without an approved shift ->
        // obstacle_stop planned at the corner 9-10 m ahead (m14g run 4, m14j run 1). The held target stays inside [min_m, max_m]
        // (the hard margin to the barrier, veh_clear to the queued vehicles); a real change of the gap (>= 0.10 m) moves it
        {
          static std::map<std::array<uint8_t, 16>, std::pair<double, double>> nero_sqh;  // id -> (target shift, last seen)
          const double now = clock_->now().seconds();
          for (auto it = nero_sqh.begin(); it != nero_sqh.end();) {
            it = (now - it->second.second > 5.0 || now < it->second.second) ? nero_sqh.erase(it) : std::next(it);
          }
          const double s_new = right ? ovh + m_final : ovh - m_final;
          auto it = nero_sqh.find(o.object.object_id.uuid);
          if (it != nero_sqh.end() && std::abs(s_new - it->second.first) < 0.10) {
            m_final = std::clamp(right ? it->second.first - ovh : ovh - it->second.first, min_m, max_m);
            it->second.second = now;
          } else {
            nero_sqh[o.object.object_id.uuid] = {s_new, now};
          }
        }
        if (o.avoid_required && std::abs(m_final - before) < 1.0e-3) continue;
        o.avoid_margin = m_final;
        const bool was = o.avoid_required;
        o.avoid_required = true;
        RCLCPP_INFO_THROTTLE(
          getLogger(), nero_sqc_clock, 500,
          "[NERO_SOA_SQUEEZE] centre %02x%02x: overhang %.2f, vehicles' side %.2f (gap %.2f), shoulder %.2f, margin %.2f -> %.2f "
          "(needed %d -> 1)",
          o.object.object_id.uuid[0], o.object.object_id.uuid[1], ovh, *side, gap, o.to_road_shoulder_distance, before,
          o.avoid_margin.value(), was ? 1 : 0);
      }
    }
  }
  if (fix_10669) {
    fillAvoidanceTargetData(current_target_objects_snapshot);
    utils::static_obstacle_avoidance::updateStoredObjects(
      registered_objects_, current_target_objects_snapshot, clock_->now(), parameters_);
  }

  // sort object order by longitudinal distance
  std::sort(data.target_objects.begin(), data.target_objects.end(), [](auto a, auto b) {
    return a.longitudinal < b.longitudinal;
  });

  // set base path
  path_shifter_.setPath(data.reference_path);
}

void StaticObstacleAvoidanceModule::fillAvoidanceTargetObjects(
  AvoidancePlanningData & data, DebugData & debug) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  using utils::static_obstacle_avoidance::filterTargetObjects;
  using utils::static_obstacle_avoidance::separateObjectsByPath;
  using utils::static_obstacle_avoidance::updateRoadShoulderDistance;

  // Separate dynamic objects based on whether they are inside or outside of the expanded lanelets.
  constexpr double MARGIN = 10.0;
  const auto forward_detection_range = [&]() {
    if (!data.distance_to_red_traffic_light.has_value()) {
      return helper_->getForwardDetectionRange(data.closest_lanelet);
    }
    return std::min(
      helper_->getForwardDetectionRange(data.closest_lanelet),
      data.distance_to_red_traffic_light.value());
  }();

  const auto [object_within_target_lane, object_outside_target_lane] = separateObjectsByPath(
    helper_->getPreviousReferencePath(), helper_->getPreviousSplineShiftPath().path, planner_data_,
    data, parameters_, forward_detection_range + MARGIN, debug);

  for (const auto & object : object_outside_target_lane.objects) {
    ObjectData other_object = createObjectData(data, object);
    other_object.info = ObjectInfo::OUT_OF_TARGET_AREA;
    data.other_objects.push_back(other_object);
  }

  ObjectDataArray objects;
  for (const auto & object : object_within_target_lane.objects) {
    objects.push_back(createObjectData(data, object));
  }

  // Filter out the objects to determine the ones to be avoided.
  filterTargetObjects(objects, data, forward_detection_range, planner_data_, parameters_);
  passed_along_ = utils::static_obstacle_avoidance::passTogether(
    data, *ruler_, getEgoPosition(), [this](const auto & p) { return helper_->getShift(p); }, planner_data_, parameters_);
  gone_round_ = utils::static_obstacle_avoidance::getGoneRound(gone_round_ids_, passed_along_, data, *ruler_, planner_data_);
  updateRoadShoulderDistance(data, planner_data_, parameters_);

  // debug
  {
    std::vector<AvoidanceDebugMsg> debug_info_array;
    const auto append = [&](const auto & o) {
      AvoidanceDebugMsg debug_info;
      debug_info.object_id = to_hex_string(o.object.object_id);
      debug_info.longitudinal_distance = o.longitudinal;
      debug_info.lateral_distance_from_centerline = o.to_centerline;
      debug_info_array.push_back(debug_info);
    };

    std::for_each(objects.begin(), objects.end(), [&](const auto & o) { append(o); });

    updateAvoidanceDebugData(debug_info_array);
  }
}

void StaticObstacleAvoidanceModule::fillAvoidanceTargetData(ObjectDataArray & objects) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  using utils::static_obstacle_avoidance::fillAvoidanceNecessity;
  using utils::static_obstacle_avoidance::fillObjectStoppableJudge;

  // Calculate the distance needed to safely decelerate the ego vehicle to a stop line.
  const auto & vehicle_width = planner_data_->parameters.vehicle_width;
  const auto feasible_stop_distance = helper_->getFeasibleDecelDistance(0.0, false);
  std::for_each(objects.begin(), objects.end(), [&, this](auto & o) {
    fillAvoidanceNecessity(o, registered_objects_, vehicle_width, parameters_);
    o.to_stop_line = calcDistanceToStopLine(o);
    fillObjectStoppableJudge(o, registered_objects_, feasible_stop_distance, parameters_);
  });
}

ObjectData StaticObstacleAvoidanceModule::createObjectData(
  const AvoidancePlanningData & data, const PredictedObject & object) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  using boost::geometry::return_centroid;

  const auto & path_points = data.reference_path.points;
  const auto & object_pose = object.kinematics.initial_pose_with_covariance.pose;
  const auto object_closest_index =
    autoware::motion_utils::findNearestIndex(path_points, object_pose.position);
  const auto object_closest_pose = path_points.at(object_closest_index).point.pose;
  const auto object_type = utils::getHighestProbLabel(object.classification);
  const auto object_parameter = parameters_->object_parameters.at(object_type);

  ObjectData object_data{};

  object_data.object = object;

  const auto lower = parameters_->lower_distance_for_polygon_expansion;
  const auto upper = parameters_->upper_distance_for_polygon_expansion;
  const auto clamp =
    std::clamp(calc_distance2d(getEgoPose(), object_pose) - lower, 0.0, upper) / upper;
  object_data.distance_factor = object_parameter.max_expand_ratio * clamp + 1.0;

  // Calc envelop polygon.
  utils::static_obstacle_avoidance::fillObjectEnvelopePolygon(
    object_data, registered_objects_, object_closest_pose, parameters_);

  // calc object centroid.
  object_data.centroid = return_centroid<Point2d>(object_data.envelope_poly);

  // Calc moving time.
  utils::static_obstacle_avoidance::fillObjectMovingTime(
    object_data, stopped_objects_, parameters_);

  // Calc lateral deviation from path to target object.
  object_data.direction = calc_lateral_deviation(object_closest_pose, object_pose.position) > 0.0
                            ? Direction::LEFT
                            : Direction::RIGHT;
  const autoware_utils::Point2d ego(getEgoPosition().x, getEgoPosition().y);
  const auto & p = planner_data_->parameters;
  if (
    boost::geometry::distance(ego, object_data.envelope_poly) <
    p.base_link2front + p.vehicle_width) {
    const auto ego_l = calc_lateral_deviation(
      path_points.at(autoware::motion_utils::findNearestIndex(path_points, getEgoPosition())).point.pose,
      getEgoPosition());
    const auto side = utils::static_obstacle_avoidance::getSideBeside(
      ruler_->outline(object),
      ego_l, p);
    if (side.has_value()) object_data.direction = side.value();
  }

  return object_data;
}

bool StaticObstacleAvoidanceModule::canYieldManeuver(const AvoidancePlanningData & data) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  // transit yield maneuver only when the avoidance maneuver is not initiated.
  if (helper_->isShifted()) {
    RCLCPP_DEBUG(getLogger(), "avoidance maneuver already initiated.");
    return false;
  }

  // prevent sudden steering.
  const auto registered_lines = path_shifter_.getShiftLines();
  if (!registered_lines.empty()) {
    const size_t idx = planner_data_->findEgoIndex(path_shifter_.getReferencePath().points);
    const auto prepare_distance = nero_mu::calcSignedArcLength(
      path_shifter_.getReferencePath().points, idx, registered_lines.front().start_idx);
    if (!helper_->isEnoughPrepareDistance(prepare_distance)) {
      // NERO_SOA_ONCOMING_START_YIELD: ego has not moved sideways yet (isShifted() above), so dropping the shift is no
      // sudden steering: an object ahead that makes the pass unsafe is waited for in the lane
      const auto who = nero_ovl::env().start_yield || nero_ovl::env().rear_start_yield
                         ? neroStartYieldObject(nero_ovl::env().start_yield, nero_ovl::env().rear_start_yield)
                         : std::string{};
      if (who.empty()) {
        if (nero_ovl::env().debug) {  // NERO_SOA_ONCOMING_DEBUG (log only)
          RCLCPP_INFO_THROTTLE(
            getLogger(), *clock_, 500,
            "[NERO_SOA_OVL] no yield: the registered shift starts in %.2f m (< %.2f m), ego shift %.3f",
            prepare_distance,
            std::max(getEgoSpeed() * parameters_->min_prepare_time, parameters_->min_prepare_distance),
            helper_->getEgoShift());
        }
        RCLCPP_DEBUG(
          getLogger(),
          "Distance to shift start point is less than minimum prepare distance. The distance is not "
          "enough.");
        return false;
      }
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 500,
        "[NERO_SOA_OVL] %s makes the pass unsafe before the shift has started (it starts in %.2f m, ego shift %.3f, "
        "v %.2f): yield in the lane",
        who.c_str(), prepare_distance, helper_->getEgoShift(), getEgoSpeed());
    }
  }

  if (!data.stop_target_object) {
    RCLCPP_DEBUG(getLogger(), "can pass by the object safely without avoidance maneuver.");
    return true;
  }

  constexpr double TH_STOP_SPEED = 0.01;
  constexpr double TH_STOP_POSITION = 0.5;

  const auto stopped_for_the_object =
    getEgoSpeed() < TH_STOP_SPEED && std::abs(data.to_stop_line) < TH_STOP_POSITION;

  const auto id = data.stop_target_object.value().object.object_id;
  const auto same_id_obj = std::find_if(
    ego_stopped_objects_.begin(), ego_stopped_objects_.end(),
    [&id](const auto & o) { return o.object.object_id == id; });

  // if the ego already started avoiding for the object, never transit yield maneuver again.
  if (same_id_obj != ego_stopped_objects_.end()) {
    return stopped_for_the_object;
  }

  // registered objects whom the ego stopped for at the moment of stopping.
  if (stopped_for_the_object) {
    ego_stopped_objects_.push_back(data.stop_target_object.value());
  }

  return true;
}

// NERO_SOA_STOP_SIGN_FIRST (turnenv): true = hold the module "not ready" this cycle (see nero_ssf above)
bool StaticObstacleAvoidanceModule::neroStopSignHold(const AvoidancePlanningData & data) const
{
  nero_ssf::hold().on = false;
  nero_ssf::hold().at_line = false;
  const auto & ref = data.reference_path.points;
  if (ref.size() < 2 || data.target_objects.empty() || helper_->isShifted()) return false;
  const double base2front = planner_data_->parameters.base_link2front;
  // the nearest stop-sign line ahead of the robot's front (or up to 0.5 m behind it)
  double d_line = std::numeric_limits<double>::infinity();
  std::pair<double, double> mid{0.0, 0.0};
  for (const auto * lls : {&data.current_lanelets, &data.extend_lanelets}) {
    for (const auto & llt : *lls) {
      for (const auto & ts : llt.regulatoryElementsAs<lanelet::TrafficSign>()) {
        if (ts->type().find("stop") == std::string::npos) continue;
        for (const auto & l : ts->refLines()) {
          if (l.empty()) continue;
          const double x = 0.5 * (l.front().x() + l.back().x()), y = 0.5 * (l.front().y() + l.back().y());
          // only a line within 60 m of the robot is projected (the route's stop signs: usually none or one per cycle)
          if (std::hypot(x - getEgoPosition().x, y - getEgoPosition().y) > 60.0) continue;
          const double s = nero_mu::calcSignedArcLength(ref, getEgoPosition(), autoware_utils::create_point(x, y, 0.0));
          if (s - base2front > -0.5 && s < d_line && s < 60.0) {
            d_line = s;
            mid = {x, y};
          }
        }
      }
    }
  }
  static rclcpp::Clock dbg_clock(RCL_STEADY_TIME);
  static int last_state = -1;  // 0 none, 1 hold, 2 released, 3 stock (start before the line)
  const auto say = [&](const int st, const std::string & msg) {
    if (nero_ssf::cfg().debug > 0 && st != last_state) {
      RCLCPP_INFO(getLogger(), "[NERO_SOA_STOP_SIGN_FIRST] %s", msg.c_str());
    }
    last_state = st;
  };
  if (!std::isfinite(d_line)) {
    say(0, "no stop-sign line ahead");
    return false;
  }
  auto & rel = nero_ssf::released();
  const auto is_released = [&]() {
    return std::any_of(rel.begin(), rel.end(), [&](const auto & q) {
      return std::hypot(q.first - mid.first, q.second - mid.second) < 0.5;
    });
  };
  const double front_to_line = d_line - base2front;
  const double release_m = std::max(1.5, nero_ssf::cfg().short_m + 0.5);  // standing this near the line = the stop at it
  if (getEgoSpeed() < 0.1 && front_to_line < release_m && !is_released()) {
    rel.push_back(mid);
    if (rel.size() > 16) rel.erase(rel.begin());
  }
  if (is_released()) {
    nero_ssf::hold().at_line = getEgoSpeed() < 0.1 && front_to_line < release_m;
    char b[160];
    std::snprintf(b, sizeof(b), "released: the robot has stood at the stop-sign line (%.1f m ahead of its front)", front_to_line);
    say(2, b);
    return false;
  }
  const ObjectData * o = nullptr;
  for (const auto & t : data.target_objects) {
    if (t.avoid_required && t.longitudinal > 0.0) {
      o = &t;
      break;
    }
  }
  if (o == nullptr || o->longitudinal <= d_line) {
    say(0, "no target beyond the stop-sign line");
    return false;
  }
  const double base_at_line = d_line - base2front;  // where the base stands with the front at the line
  char b[320];
  // once held for this line, the hold stays until the robot has stood there (the from-line test below reads distances that move by
  // +-0.1 m with the path's resampling; a flip back to stock near the line planned the shift from 1 m before it, sim 1127-042624)
  static std::pair<double, double> held_mid{1e18, 1e18};
  const bool was_held = std::hypot(held_mid.first - mid.first, held_mid.second - mid.second) < 0.5;
  // can the module start this target's shift from rest at the line? With a close-distance policy (NERO_SOA_CLOSE_VEHICLE_POLICY, on the
  // car "auto") it plans a stopped robot's line over the whole distance to the near end (te_v1: 1.2-1.5 m from the line past 3f8b), so
  // the near end must lie at least 1 m beyond the front at the line; with "ignore" the module's own from-rest start must be past it
  const bool close_ok = parameters_->policy_close_distance_avoidance != "ignore";
  const bool from_line =
    was_held || (close_ok ? o->longitudinal - base_at_line >= base2front + 0.5 : o->to_stop_line >= base_at_line - 0.5);
  if (!from_line) {
    std::snprintf(
      b, sizeof(b), "%s: no start from rest at the stop-sign line (near end %.1f m, from-rest start %.1f m, the robot's stand %.1f m, "
      "close-distance policy %s): stock (the shift may start before the line)", to_hex_string(o->object.object_id).substr(0, 4).c_str(),
      o->longitudinal, o->to_stop_line, base_at_line, parameters_->policy_close_distance_avoidance.c_str());
    say(3, b);
    return false;
  }
  nero_ssf::hold().on = true;
  // a target whose near end lies < 3 m beyond the line: the robot stops short_m before the line (within the stop line module's
  // hold_stop_margin_distance, 2.0 m on the car, so the stop line counts it as its stop): the from-rest line then has short_m more
  // room (sim 1127-043552: from the line itself 1.1 m over 1.5 m, a 0.3 m overshoot to 1.50; te_v1, 1.4 m before the line: 1.11, clean)
  const bool tight = o->longitudinal - d_line < 3.0;
  nero_ssf::hold().base_at_line = tight ? base_at_line - nero_ssf::cfg().short_m : base_at_line;
  held_mid = mid;
  std::snprintf(
    b, sizeof(b), "%s: hold the shift until the stop at the stop-sign line %.1f m ahead of the front (its near end %.1f m, from-rest "
    "start %.1f m >= the stand at the line %.1f m; v %.2f)", to_hex_string(o->object.object_id).substr(0, 4).c_str(), front_to_line,
    o->longitudinal, o->to_stop_line, base_at_line, getEgoSpeed());
  say(1, b);
  if (nero_ssf::cfg().debug >= 2) {
    RCLCPP_INFO_THROTTLE(getLogger(), dbg_clock, 1000, "[NERO_SOA_STOP_SIGN_FIRST] %s", b);
  }
  return true;
}

void StaticObstacleAvoidanceModule::fillShiftLine(
  AvoidancePlanningData & data, DebugData & debug) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  auto path_shifter = path_shifter_;

  /**
   * STEP1: Create candidate shift lines.
   * Merge rough shift lines, and extract new shift lines.
   */
  data.new_shift_line = generator_.generate(data, debug);
  if (utils::static_obstacle_avoidance::nero_ra::cfg().on) {
    // NERO_SOA_REPLAN_ANCHOR: the generator returned its whole fresh plan (it differs from the registered one) or nothing; the plan is
    // joined to the robot's state here, and the lines below are what replaces the registered lines
    neroAnchorResolve(data);
  }

  /**
   * Step2: Validate new shift lines.
   * Output new shift lines only when the avoidance path which is generated from them doesn't have
   * huge offset from ego.
   */
  data.valid = isValidShiftLine(data.new_shift_line, path_shifter);
  // NERO_SOA_ANCHOR_BOUND (anchorfrag a8): the anchor's joined plan refused by this check (read by the next cycle's neroAnchorResolve)
  nero_ab_prev_refused_ = nero_ra_.mode != 0 && !data.new_shift_line.empty() && !data.valid;
  const auto found_new_sl = data.new_shift_line.size() > 0;
  const auto registered = path_shifter.getShiftLines().size() > 0;
  data.found_avoidance_path = found_new_sl || registered;

  /**
   * STEP3: Set new shift lines.
   * If there are new shift points, these shift points are registered in path_shifter in order to
   * generate candidate avoidance path.
   */
  if (!data.new_shift_line.empty()) {
    addNewShiftLines(path_shifter, data.new_shift_line);
  }

  /**
   * STEP4: Generate avoidance path.
   */
  ShiftedPath spline_shift_path =
    utils::static_obstacle_avoidance::toShiftedPath(data.reference_path);
  const auto success_spline_path_generation =
    path_shifter.generate(&spline_shift_path, true, SHIFT_TYPE::SPLINE);
  data.candidate_path = success_spline_path_generation
                          ? spline_shift_path
                          : utils::static_obstacle_avoidance::toShiftedPath(data.reference_path);

  /**
   * STEP5: Check avoidance path safety.
   * For each target objects and the objects in adjacent lanes,
   * check that there is a certain amount of margin in the lateral and longitudinal direction.
   */
  data.comfortable = helper_->isComfortable(data.new_shift_line);
  if (utils::static_obstacle_avoidance::nero_ra::cfg().on && nero_ra_.mode != 0 && !data.new_shift_line.empty()) {
    data.comfortable = nero_ra_.comfortable;  // NERO_SOA_REPLAN_ANCHOR: the lines the re-plan made / changed (neroAnchorResolve)
  }
  // NERO_SOA_COMF_FROM_PATH=1 (ownlane-2 2026-11-25, QUEUE SOAFRAG-SIM, the 24 Nov 13:01 c4df chain): the comfort check measures the
  // first new line's lateral change from the shift the REGISTERED path has at its start (what the path shifter executes: it ramps from
  // there to the line's end), not from the generator's start value. The trim step can concatenate the fill-gap line from ego with the
  // lines after it and keep ego's shift as the start of a line that begins metres ahead (sim 1125-181305 27.57 s: trimmed
  // [3.80>13.10 1.59>0.80] while the registered path is at 1.30 at 3.80 m): a 0.79 m change read where the path makes 0.50 m (gentler
  // than the registered return it replaces) -> "not comfortable" for 2 s, no new line executed (c4df's level among them), the module
  // slowed 5.0 -> 2.6 m/s and obstacle_stop / the fragment rule stopped before c4df until its line registered. Unset = the car.
  static const bool nero_comf_from_path = [] {
    const char * v = std::getenv("NERO_SOA_COMF_FROM_PATH");
    return v != nullptr && std::atoi(v) > 0;
  }();
  // (not with NERO_SOA_REPLAN_ANCHOR: its lines start from the path's own shift and rate at ego, exactly)
  if (
    nero_comf_from_path && !utils::static_obstacle_avoidance::nero_ra::cfg().on && !data.comfortable &&
    !data.new_shift_line.empty()) {
    auto lines = data.new_shift_line;
    const double gen_start = lines.front().start_shift_length;
    lines.front().start_shift_length = helper_->getLinearShift(lines.front().start.position);
    if (helper_->isComfortable(lines)) {
      data.comfortable = true;
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 500,
        "[NERO_SOA_COMF_FROM_PATH] new line %.1f>%.1f m to %.2f: comfortable from the registered path's %.2f at its start "
        "(the generator's start %.2f read it as not comfortable)",
        lines.front().start_longitudinal, lines.front().end_longitudinal, lines.front().end_shift_length,
        lines.front().start_shift_length, gen_start);
    }
  }
  // NERO_SOA_STILL_SHARP_S: standing still behind the object for this long, the move may be sharper than the jerk
  // limit at standstill (lateral max_jerk[0]) — ego that stopped a little closer than the stop point (a hold for a
  // passing car) could otherwise never start again: safe, valid and ready, but "not comfortable" (60+ s deadlock)
  if (nero_soa::env().still_sharp_s > 0.0) {
    const double now = clock_->now().seconds();
    if (getEgoSpeed() > 0.1 || data.target_objects.empty()) {
      nero_still_since_ = -1.0;
    } else if (nero_still_since_ < 0.0) {
      nero_still_since_ = now;
    } else if (!data.comfortable && now - nero_still_since_ > nero_soa::env().still_sharp_s) {
      data.comfortable = true;
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 2000, "[NERO_SOA] standing still behind the object: sharper move allowed");
    }
  }
  // NERO_SOA_STOP_SIGN_FIRST: standing at the stop-sign line the shift waited for, the stop sign's own stop is that dwell: the from-rest
  // line may be as sharp as after STILL_SHARP's wait at once (the stop line still holds the robot until its own release). Without it
  // the robot stood 4.7 s at the line, 2.8 s beyond the stop line's own stop (sim 1127-043552).
  if (nero_ssf::cfg().on && nero_ssf::hold().at_line && !data.comfortable && getEgoSpeed() < 0.1 && !data.target_objects.empty()) {
    data.comfortable = true;
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 2000, "[NERO_SOA_STOP_SIGN_FIRST] standing at the stop-sign line it waited for: the from-rest line is allowed");
  }
  data.safe = isSafePath(data.candidate_path, debug);
  // NERO_SOA_HOLD_CROSSING: the unsafe streak's objects (safe_ = the previous cycle's final verdict; a streak runs while it is unsafe,
  // the safety check's hysteresis can keep it unsafe with no object failing: those cycles keep the streak's objects)
  if (nero_hcross::any()) {
    if (data.safe) {
      nero_streak_crossing_ = false;
      nero_streak_who_.clear();
    } else if (!nero_unsafe_id_.empty()) {
      const bool fresh = safe_ || nero_streak_who_.empty();
      nero_streak_crossing_ = (fresh || nero_streak_crossing_) && nero_unsafe_crossing_;
      nero_streak_who_ = fresh ? nero_unsafe_why_ : nero_streak_who_ + " + " + nero_unsafe_why_;
      if (nero_streak_who_.size() > 600) nero_streak_who_ = nero_streak_who_.substr(nero_streak_who_.size() - 600);
    }
  }
  // NERO_SOA_SQUEEZE field 13 (mainlane-14): in a squeeze, new lines that would pass a standing squeeze vehicle under veh_clear (one cycle's
  // candidate, e.g. a second centre line added on a registered one still rising: 0.49 m at the queued car, m14d) give way to the
  // REGISTERED plan when that plan alone keeps the clearance: no yield to a car that will not move, the plan re-judged next cycle
  if (
    !data.safe && nero_squeeze::env().on && nero_squeeze::env().keep > 0.0 && nero_squeeze::lastUnsafeWasSqueeze() &&
    !data.new_shift_line.empty()) {
    ShiftedPath reg = utils::static_obstacle_avoidance::toShiftedPath(data.reference_path);
    auto reg_shifter = path_shifter_;
    if (reg_shifter.generate(&reg, true, SHIFT_TYPE::SPLINE)) {
      DebugData reg_debug;
      if (isSafePath(reg, reg_debug)) {
        static rclcpp::Clock nero_sqk_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(
          getLogger(), nero_sqk_clock, 500,
          "[NERO_SOA_SQUEEZE] keep: %zu new line(s) would pass a queued vehicle under %.2f m; the registered plan (%zu line(s)) keeps it",
          data.new_shift_line.size(), nero_squeeze::env().veh_clear, path_shifter_.getShiftLines().size());
        data.new_shift_line.clear();
        data.candidate_path = reg;
        data.safe = true;
      }
    }
  }
  // NERO_SOA_TARGET_DEBUG=1 (mainlane-12 2026-11-14, LOG ONLY): every 0.5 s each target's side / overhang /
  // road-shoulder distance / avoid margin / verdict / desired shift, the candidate path's shift range, and each object
  // the safety check finds unsafe with its body-to-body clearance at the expected poses (work-zone squeeze 80325).
  {
    static const bool nero_tdbg = [] {
      const char * v = std::getenv("NERO_SOA_TARGET_DEBUG");
      return v != nullptr && std::strcmp(v, "1") == 0;
    }();
    static double nero_tdbg_last = -1.0;
    const double now = clock_->now().seconds();
    if (nero_tdbg && (nero_tdbg_last < 0.0 || now - nero_tdbg_last >= 0.5 || now < nero_tdbg_last)) {
      nero_tdbg_last = now;
      double s_max = 0.0;
      double s_min = 0.0;
      for (const auto s : data.candidate_path.shift_length) {
        s_max = std::max(s_max, s);
        s_min = std::min(s_min, s);
      }
      const auto & e = getEgoPosition();
      RCLCPP_INFO(
        getLogger(),
        "[NERO_SOA_TDBG] v %.2f safe %d valid %d targets %zu other %zu new_sl %zu shift [%.2f, %.2f] ego (%.2f, %.2f)",
        getEgoSpeed(), data.safe ? 1 : 0, data.valid ? 1 : 0, data.target_objects.size(),
        data.other_objects.size(), data.new_shift_line.size(), s_min, s_max, e.x, e.y);
      for (const auto & sl : data.new_shift_line) {
        RCLCPP_INFO(
          getLogger(), "[NERO_SOA_TDBG]  sl len %.2f start %.2f end %.2f", sl.end_shift_length,
          sl.start_longitudinal, sl.end_longitudinal);
      }
      int n = 0;
      for (const auto & o : data.target_objects) {
        if (++n > 16) {
          break;
        }
        const auto & p = o.getPosition();
        const bool on_right = utils::static_obstacle_avoidance::isOnRight(o);
        const double ovh = o.overhang_points.empty() ? 0.0 : o.overhang_points.front().first;
        const double desire =
          o.avoid_margin.has_value() ? helper_->getShiftLength(o, on_right, o.avoid_margin.value()) : -99.0;
        const auto & u = o.object.object_id.uuid;
        double nx = 0.0;
        double ny = 0.0;
        if (o.narrowest_place.has_value()) {
          nx = o.narrowest_place->second.x;
          ny = o.narrowest_place->second.y;
        }
        RCLCPP_INFO(
          getLogger(),
          "[NERO_SOA_TDBG]  obj %02x%02x (%.2f, %.2f) lon %.2f %s ovh %.2f shoulder %.2f bound_at (%.2f, %.2f) margin %.2f "
          "desire %.2f req %d avoidable %d info %s",
          u[0], u[1], p.x, p.y, o.longitudinal, on_right ? "R" : "L", ovh, o.to_road_shoulder_distance, nx, ny,
          o.avoid_margin.value_or(-99.0), desire, o.avoid_required ? 1 : 0, o.is_avoidable ? 1 : 0,
          std::string(magic_enum::enum_name(o.info)).c_str());
      }
      for (const auto & [id, c] : debug.collision_check) {
        if (c.is_safe) {
          continue;
        }
        const auto & ep = c.expected_ego_pose.position;
        const auto & op = c.expected_obj_pose.position;
        const double yaw = tf2::getYaw(c.expected_ego_pose.orientation);
        const double dx = op.x - ep.x;
        const double dy = op.y - ep.y;
        const double lon = std::cos(yaw) * dx + std::sin(yaw) * dy;
        const double lat = -std::sin(yaw) * dx + std::cos(yaw) * dy;
        const double clear = std::abs(lat) - 0.5 * planner_data_->parameters.vehicle_width -
                             0.5 * c.obj_shape.dimensions.y;
        RCLCPP_INFO(
          getLogger(),
          "[NERO_SOA_TDBG]  unsafe %s obj (%.2f, %.2f) at ego (%.2f, %.2f): lon %.2f lat %.2f clear %.2f size %.2fx%.2f "
          "%s rss %.2f ext_lat %.2f fwd %.2f",
          c.is_front ? "front" : "rear", op.x, op.y, ep.x, ep.y, lon, lat, clear, c.obj_shape.dimensions.x,
          c.obj_shape.dimensions.y, c.unsafe_reason.c_str(), c.rss_longitudinal, c.lat_offset,
          c.forward_lon_offset);
      }
    }
  }
  if (nero_soa::env().gap) {
    neroGapTiming(data, debug);  // NERO_SOA_GAP: unsafe now may be safe at a lower approach speed
  }
  auto avoidance_ready = helper_->isReady(data.target_objects);
  nero_ssf::hold().on = false;
  if (!avoidance_ready.first) nero_ssf::hold().at_line = false;
  if (nero_ssf::cfg().on && avoidance_ready.first && neroStopSignHold(data)) {
    avoidance_ready.first = false;  // NERO_SOA_STOP_SIGN_FIRST: the shift waits for the stop at the stop sign
  }
  data.ready = helper_->isReady(data.new_shift_line, path_shifter_.getLastShiftLength()) &&
               avoidance_ready.first;
  data.request_operator = avoidance_ready.second;
  // NERO_SOA_REPLAN_ANCHOR: the new lines are the whole manoeuvre re-planned from the robot's state (its return included), in place of
  // the registered lines. The stock wait for a return's approval (ratio_for_return_shift_approval: ego must have covered half of the
  // LAST registered line's shift before a line the other way is taken) would hold a re-plan back against a line it replaces
  // (mk_great s1, sim 1125-202202: 1.8 s, the robot out to 1.6 m). The object-based readiness (ambiguous / wait-and-see) stays.
  if (
    utils::static_obstacle_avoidance::nero_ra::cfg().on && !data.ready && avoidance_ready.first &&
    !data.new_shift_line.empty()) {
    data.ready = true;
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 500,
      "[NERO_SOA_ANCHOR] ready: the re-plan (first line %.1f>%.1f m to %.2f) replaces the registered lines, it does not wait for the "
      "return approval against the last registered %.2f",
      data.new_shift_line.front().start_longitudinal, data.new_shift_line.front().end_longitudinal,
      data.new_shift_line.front().end_shift_length, path_shifter_.getLastShiftLength());
  }
  // NERO_SOA_REPLAN_HORIZON (ownlane-3, shift_line_generator.cpp): new lines that replace only registered lines that have not started
  // (they start beyond ego + the nominal prepare distance) are a re-plan, not a return after a target: the stock wait for the return
  // approval (ratio_for_return_shift_approval: ego must have covered half of the last registered shift) is measured against the level
  // the COMMITTED lines end at. mk_great s1 (sim 1125-202202) 15.4-17.2 s: the lower plan [1.16>17.36 0.70>0.70] (valid, safe,
  // comfortable) waited on the not-started pedestrian line [5.97>16.53 0.70>1.60] ("ego 0.70 of 1.60"), which then started: out to 1.6 m.
  {
    static const bool nero_replan = [] {
      const char * v = std::getenv("NERO_SOA_REPLAN_HORIZON");
      return v != nullptr && std::atof(v) > 0.0 && !utils::static_obstacle_avoidance::nero_ra::cfg().on;
    }();
    if (nero_replan && !data.ready && avoidance_ready.first && !data.new_shift_line.empty() && !data.arclength_from_ego.empty()) {
      const double horizon = helper_->getNominalPrepareDistance();
      const auto & arc = data.arclength_from_ego;
      const auto arc_at = [&arc](const size_t i) { return arc.at(std::min(i, arc.size() - 1)); };
      size_t min_start_idx = std::numeric_limits<size_t>::max();
      for (const auto & sl : data.new_shift_line) {
        min_start_idx = std::min(min_start_idx, sl.start_idx);
      }
      bool replaces_unstarted = false;
      bool replaces_started = false;
      std::optional<ShiftLine> committed_last;
      for (const auto & sl : path_shifter_.getShiftLines()) {
        const bool started = arc_at(sl.start_idx) <= horizon;
        if (started && (!committed_last || sl.end_idx > committed_last->end_idx)) {
          committed_last = sl;
        }
        if (sl.start_idx >= min_start_idx || (sl.end_idx > min_start_idx && arc_at(min_start_idx) > horizon)) {
          (started ? replaces_started : replaces_unstarted) = true;
        }
      }
      const double committed_level =
        committed_last ? committed_last->end_shift_length : path_shifter_.getBaseOffset();
      if (replaces_unstarted && !replaces_started && helper_->isReady(data.new_shift_line, committed_level)) {
        data.ready = true;
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 500,
          "[NERO_SOA_REPLAN] new line %.1f>%.1f m to %.2f replaces not-started lines: return approval read from the committed %.2f "
          "(stock: the last registered %.2f)",
          data.new_shift_line.front().start_longitudinal, data.new_shift_line.front().end_longitudinal,
          data.new_shift_line.front().end_shift_length, committed_level, path_shifter_.getLastShiftLength());
      }
    }
  }

  // NERO_SOA_APPROVAL_KEEPS_SAFETY: an object the operator already approved is not asked about again
  if (nero_soa::env().approval_keeps_safety && data.request_operator && !data.target_objects.empty()) {
    const auto & u = data.target_objects.front().object.object_id.uuid;
    const auto it = nero_approved_.find(std::string(u.begin(), u.end()));
    const double now = clock_->now().seconds();
    if (it != nero_approved_.end() && now - it->second < 30.0) {
      it->second = now;
      data.request_operator = false;
      data.ready = helper_->isReady(data.new_shift_line, path_shifter_.getLastShiftLength());
    }
  }
}

void StaticObstacleAvoidanceModule::fillEgoStatus(
  AvoidancePlanningData & data, [[maybe_unused]] DebugData & debug) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  data.state = getCurrentModuleState(data);
  nero_hold_now_ = false;
  nero_hold_moving_ = false;    // NERO_SOA_HOLD_REACH: set below when the hold is taken while moving
  nero_forced_unsafe_ = false;  // NERO_SOA_HOLD_CROSSING
  if (nero_side::cfg().on && nero_side::cfg().pause) {
    neroSideNeedHard(data, true);  // NERO_SOA_SIDE_LANE: the targets' hard-margin history, every cycle
  }

  /**
   * Find the nearest object that should be avoid. When the ego follows reference path,
   * if the both of following two conditions are satisfied, the module surely avoid the object.
   * Condition1: there is risk to collide with object without avoidance.
   * Condition2: there is enough space to avoid.
   * In NEED_DECELERATION condition, it is possible to avoid object by deceleration even if the flag
   * is_avoidable is FALSE. So, the module inserts stop point for such a object.
   */
  for (const auto & o : data.target_objects) {
    if (o.avoid_required && !helper_->isAbsolutelyNotAvoidable(o)) {
      data.avoid_required = true;
      data.stop_target_object = o;
      data.to_stop_line = o.to_stop_line;
      // NERO_SOA_STOP_SIGN_FIRST: while the shift waits for the stop at the stop sign, the module's wait point is no nearer than the
      // robot's stand at that line (where the stop sign stops it anyway)
      if (nero_ssf::cfg().on && nero_ssf::hold().on && data.to_stop_line < nero_ssf::hold().base_at_line) {
        data.to_stop_line = nero_ssf::hold().base_at_line;
      }
      break;
    }
  }

  const auto can_yield_maneuver = canYieldManeuver(data);

  /**
   * If the output path is locked by outside of this module, don't update output path.
   */
  if (isOutputPathLocked()) {
    data.safe_shift_line.clear();
    data.candidate_path = helper_->getPreviousSplineShiftPath();
    RCLCPP_DEBUG_THROTTLE(
      getLogger(), *clock_, 500, "this module is locked now. keep current path.");
    // NERO_BPP_ABORT_KEEP_SOA bit 8 (see nero_lockv): the unlocked rule's ending for an unsafe verdict, the path untouched (also
    // when the shift has not started: a locked module can neither yield nor drop its lines, and its stop has no reach test)
    if (nero_lockv::on() && !data.safe) {
      const double v = getEgoSpeed();
      const bool reachable = neroHoldReachable(data);
      const bool slow = v < 0.6;
      const bool in_lane =
        utils::isEgoWithinOriginalLane(data.current_lanelets, getEgoPose(), planner_data_->parameters);
      const auto overhang_ok = [&]() {
        lanelet::ConstLanelet ll;
        if (!nero_geom_fast::getClosestLanelet(data.current_lanelets, getEgoPose(), &ll)) {
          return false;
        }
        const lanelet::BasicPoint2d p{getEgoPosition().x, getEgoPosition().y};
        const auto l = lanelet::geometry::project(ll.leftBound2d(), p);
        const auto r = lanelet::geometry::project(ll.rightBound2d(), p);
        const double half = 0.5 * std::hypot(l.x() - r.x(), l.y() - r.y());
        return std::abs(helper_->getEgoShift()) + 0.5 * planner_data_->parameters.vehicle_width < half + 0.3;
      };
      if ((in_lane && reachable) || (slow && (in_lane || overhang_ok()))) {
        nero_hold_now_ = slow;
        nero_hold_moving_ = !slow;  // NERO_SOA_HOLD_REACH: insertStopPoint places this hold's stop
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 1000,
          "[NERO_BPP_ABORT_KEEP_SOA] locked + unsafe (v %.2f, body in lane %d, on the registered path for at least %.1f m): %s",
          v, in_lane ? 1 : 0, nero_hold_cand_m_, slow ? "stays where it is until the car has gone" : "hold before the line (reachable at 1 m/s2)");
      } else {
        data.safe = true;  // as the unlocked module: "unsafe. but could not transit yield status"
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 1000,
          "[NERO_BPP_ABORT_KEEP_SOA] locked + unsafe (v %.2f, body in lane %d, on the registered path for at least %.1f m): no "
          "hold is reachable at 1 m/s2, the registered shift goes on (no stop at the robot)",
          v, in_lane ? 1 : 0, nero_hold_cand_m_);
      }
    }
    return;
  }

  const auto registered_sl_force_deactivated =
    [&](const std::string & direction, const RegisteredShiftLineArray & shift_line_array) {
      return std::any_of(
        shift_line_array.begin(), shift_line_array.end(), [&](const auto & shift_line) {
          return rtc_interface_ptr_map_.at(direction)->isForceDeactivated(shift_line.uuid);
        });
    };

  const auto is_force_deactivated = registered_sl_force_deactivated("left", left_shift_array_) ||
                                    registered_sl_force_deactivated("right", right_shift_array_);
  if (is_force_deactivated && can_yield_maneuver) {
    data.yield_required = true;
    data.safe_shift_line = data.new_shift_line;
    data.force_deactivated = true;
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 3000, "this module is force deactivated. wait until reactivation");
    return;
  }

  // NERO_SOA_CORRIDOR_GIVEWAY: a car against ego in its way in a narrow street: keep right, wait where it can pass
  if (nero_cgw::env().on && neroCorridorGiveway(data)) {
    if (nero_cgw_start_) {
      nero_paused_ = false;  // the give-way plan replaces overtake v6's pause
      nero_pause_pass_ = false;
    }
    // the module keeps running while it gives way (else, with nothing left to avoid, it hands back the lane centre and
    // exits: the keep-right line and the wait were dropped once the robot had passed its last target)
    data.state = AvoidanceState::RUNNING;
    data.yield_required = false;
    data.safe_shift_line.clear();
    return;
  }

  // NERO_SOA_ONCOMING_PAUSE / _COMMITTED: an oncoming car while the shift is under way (stock: the unsafe verdict is
  // overwritten with safe below once ego has started to move sideways)
  if (nero_ovl::active()) {
    if (nero_ovl::env().sight_m > 0.0) {
      const auto need = neroPassSightNeeded(data);
      if (need && need.value() > nero_ovl::env().sight_m) {
        RCLCPP_WARN_THROTTLE(
          getLogger(), *clock_, 2000,
          "[NERO_SOA_OVL] the pass needs %.1f m of oncoming lane in sight, have %.1f m: wait before the line",
          need.value(), nero_ovl::env().sight_m);
        data.safe = false;  // the stock yield (not yet moving sideways) / NERO_SOA_HOLD_IN_LANE (inside the lane)
        nero_forced_unsafe_ = true;  // NERO_SOA_HOLD_CROSSING: not the safety check's verdict
      }
    }
    nero_corridor_blocker_ = nero_ovl::env().corridor ? neroCorridorBlocker(data) : "";
    if (nero_ovl::env().corridor) neroBlockedPassLatch(data);  // NERO_SOA_BLOCKED_PASS: no-op unless it closed the lane
    nero_lane_block_.reset();
    if (nero_ovl::lane_blocked()) {
      neroUpdateLaneLatch(data);
    }
    if (nero_ovl::lane_blocked() && nero_corridor_blocker_.empty()) {
      nero_lane_block_ = neroLaneBlocker(data);
      if (nero_lane_block_) {
        nero_corridor_blocker_ = "own lane " + nero_lane_block_->first;
        RCLCPP_WARN_THROTTLE(
          getLogger(), *clock_, 2000,
          "[NERO_SOA_LANE] the pass ends before %s %.1f m ahead (not passed: traffic): %s", nero_lane_block_->first.c_str(),
          nero_lane_block_->second, helper_->isShifted() ? "pause / hold, stop before it" : "wait in the lane");
      }
    }
    if (!nero_corridor_blocker_.empty()) {
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 2000,
        "[NERO_SOA_OVL] the pass in the oncoming lane is blocked (%s within obstacle_stop's margin): %s",
        nero_corridor_blocker_.c_str(), helper_->isShifted() ? "pause inside the lane" : "wait before the line");
      bool nero_bp_go = false;
      if (nero_bp::env().on && !helper_->isShifted() && nero_corridor_blocker_.rfind("own lane", 0) != 0) {
        // NERO_SOA_BLOCKED_PASS: not moving sideways yet; if the targets can be passed on their hard margins within line + over,
        // the shift starts (the pause above it then holds that shift and passes slowly) instead of waiting before the line
        double desired = 0.0;
        const auto & cp = data.candidate_path;
        if (cp.shift_length.size() == cp.path.points.size() && !cp.path.points.empty()) {
          const auto idx = planner_data_->findEgoIndex(cp.path.points);
          double sacc = 0.0;
          for (size_t i = idx; i < cp.path.points.size() && sacc < 50.0; ++i) {
            if (i > idx) sacc += autoware_utils::calc_distance2d(cp.path.points.at(i - 1), cp.path.points.at(i));
            if (std::abs(cp.shift_length.at(i)) > std::abs(desired)) desired = cp.shift_length.at(i);
          }
        }
        int n = 0;
        const auto closes = std::abs(desired) >= 0.1 ? neroBlockerClosesLane(data, desired > 0.0) : std::nullopt;
        if (closes) {
          // izparked-3 05:2x (Ahmed: "it stopped for 13 seconds before doing the go around ??"): the targets are still
          // passed; the stop goes before the blocker that closes the lane (neroInsertBlockerStop)
          RCLCPP_WARN_THROTTLE(
            getLogger(), *clock_, 2000, "[NERO_SOA_BLOCKED_PASS] %s: the targets are passed, the stop is before it",
            closes->c_str());
        }
        if (std::abs(desired) >= 0.1 && neroBlockedPassShift(data, desired > 0.0, &n)) {
          nero_bp_go = true;
          RCLCPP_WARN_THROTTLE(
            getLogger(), *clock_, 2000,
            "[NERO_SOA_BLOCKED_PASS] %s: %d target(s) fit on their hard margins within line + %.2f: the shift starts (no wait)",
            nero_corridor_blocker_.c_str(), n, nero_bp::env().over);
        }
      }
      if (nero_bp::env().on && helper_->isShifted() && nero_corridor_blocker_.rfind("own lane", 0) != 0) {
        // NERO_SOA_BLOCKED_PASS: every target of the shift is already passed (none ahead): no hold before the line for a
        // blocker far ahead (the pause is refused with its target behind and NERO_SOA_HOLD_IN_LANE's stop landed at the robot:
        // -2.3 / -3.4 m/s2 at B3 just after 6ec2, sims 1122-005217, 1122-020439)
        const auto td = neroPauseTargetDistance(data);
        if (!td || td.value() <= 0.0) {
          nero_bp_go = true;
          RCLCPP_WARN_THROTTLE(
            getLogger(), *clock_, 2000, "[NERO_SOA_BLOCKED_PASS] %s: every target already passed (%.1f m): no hold",
            nero_corridor_blocker_.c_str(), td ? td.value() : -99.0);
        }
      }
      if (!nero_bp_go) {
        data.safe = false;  // not moving sideways yet: the stock yield; already moving sideways: the pause below
        nero_forced_unsafe_ = true;  // NERO_SOA_HOLD_CROSSING: not the safety check's verdict
      }
    }
    nero_onc_ = neroFindOncoming(data);
    if (neroOncomingPause(data)) {
      data.yield_required = false;
      data.safe_shift_line.clear();
      return;
    }
    neroOncomingCommitted(data);
    if (nero_ovl::env().committed && (nero_returning_ || (nero_onc_ && helper_->isShifted()))) {
      // the go-through / stop decision is made (nero_stop_now_); the shift itself is kept, or the quick return
      data.safe = true;
      data.yield_required = false;
      if (nero_returning_) {
        data.safe_shift_line.clear();
      } else {
        data.safe_shift_line = data.new_shift_line;
      }
      return;
    }
  }

  // NERO_SOA_SIDE_LANE (C): the move out has begun, the body is still in its lane, and a car behind / alongside makes the
  // out-of-lane plan unsafe: hold at the in-lane limit (stock: overwritten with "safe" below, the body leaves the lane in
  // front of the car; NERO_SOA_HOLD_IN_LANE only when a stop before the line is reachable at <= 1 m/s2)
  if (nero_side::cfg().on && nero_side::cfg().pause && neroSidePause(data)) {
    data.yield_required = false;
    data.safe_shift_line.clear();
    return;
  }

  /**
   * If the avoidance path is safe, use unapproved_new_sl for avoidance path generation.
   */
  if (data.safe) {
    data.yield_required = false;
    data.safe_shift_line = data.new_shift_line;
    return;
  }

  /**
   * If the yield maneuver is disabled, use unapproved_new_sl for avoidance path generation even if
   * the shift line is unsafe.
   */
  if (!parameters_->enable_yield_maneuver) {
    data.yield_required = false;
    data.safe_shift_line = data.new_shift_line;
    return;
  }

  /**
   * TODO(Satoshi OTA) Think yield maneuver in the middle of avoidance.
   * Even if it is determined that a yield is necessary, the yield maneuver is not executed
   * if the avoidance has already been initiated.
   */
  if (!can_yield_maneuver) {
    // NERO_SOA_HOLD_IN_LANE: already moving sideways (or within the commit window) but the body is still inside its
    // own lane: keep the "unsafe" verdict, so that insertStopPoint (yield.enable_during_shifting) holds ego before it
    // leaves the lane until the car beside / behind has gone (stock: overwritten to safe, ego swings out in front of it)
    // ... and only if the stop before the line is reachable at <= 1 m/s² (with policy "reliable" insertStopPoint puts
    // it in regardless: at 18 km/h a few metres before the line that was a 3.4 m/s² stop and an MRM)
    // (nearly) standing: holding means stopping where ego is — allowed while its body is inside the lane or at most
    // 0.3 m over the line (it crept to the line and the old test let go there: into a 46 km/h car)
    const bool nero_slow = getEgoSpeed() < 0.6;
    const auto nero_overhang_ok = [&]() {
      lanelet::ConstLanelet ll;
      if (!nero_geom_fast::getClosestLanelet(data.current_lanelets, getEgoPose(), &ll)) {
        return false;
      }
      const lanelet::BasicPoint2d p{getEgoPosition().x, getEgoPosition().y};
      const auto l = lanelet::geometry::project(ll.leftBound2d(), p);
      const auto r = lanelet::geometry::project(ll.rightBound2d(), p);
      const double half = 0.5 * std::hypot(l.x() - r.x(), l.y() - r.y());
      return std::abs(helper_->getEgoShift()) + 0.5 * planner_data_->parameters.vehicle_width <
             half + 0.3;
    };
    const bool nero_in_lane =
      utils::isEgoWithinOriginalLane(data.current_lanelets, getEgoPose(), planner_data_->parameters);
    nero_hold_cand_m_ = -1.0;
    const bool nero_hold_cond =
      nero_soa::env().hold_in_lane &&
      ((nero_in_lane && neroHoldReachable(data)) || (nero_slow && (nero_in_lane || nero_overhang_ok())));
    // NERO_SOA_HOLD_CROSSING: the unsafe verdict is only for cars crossing ahead with their conflict inside the lane: no hold
    bool nero_hc_skip = false;
    if (nero_hold_cond && nero_hcross::any()) {
      const bool would = !nero_streak_who_.empty() && nero_streak_crossing_ && !nero_forced_unsafe_ && !nero_onc_ &&
                         nero_corridor_blocker_.empty();
      nero_hc_skip = nero_hcross::cfg().on && would;
      if (would || nero_hcross::cfg().debug >= 1) {
        RCLCPP_WARN_THROTTLE(
          getLogger(), *clock_, 500, "[NERO_SOA_HOLD_CROSSING] %s: %s (forced %d oncoming %d corridor '%s') -> %s",
          would ? "unsafe only for a car crossing ahead" : "unsafe streak", nero_streak_who_.c_str(),
          nero_forced_unsafe_ ? 1 : 0, nero_onc_ ? 1 : 0, nero_corridor_blocker_.c_str(),
          nero_hc_skip ? "no hold (the shift goes on, as stock)"
                       : (would ? "would not hold (rule off)" : "the hold stays"));
      }
    }
    if (nero_hold_cond && !nero_hc_skip) {
      nero_hold_now_ = nero_slow;
      nero_hold_moving_ = !nero_slow;  // NERO_SOA_HOLD_REACH: insertStopPoint places this hold's stop
      data.yield_required = false;
      data.safe_shift_line = data.new_shift_line;
      if (nero_soa::env().return_away && neroReturnAwayOnly(data)) {
        // NERO_SOA_RETURN_AWAY: back toward the lane centre, away from the car that makes the pass unsafe
        nero_hold_now_ = false;
        data.safe = true;
        RCLCPP_WARN_THROTTLE(
          getLogger(), *clock_, 1000,
          "[NERO_SOA] unsafe for a car on the side ego is shifted to: the return to the lane centre goes ahead");
        return;
      }
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 1000, "[NERO_SOA] unsafe while still in the lane: hold before the line");
      if (nero_hreach::cfg().debug >= 1 || nero_hcross::cfg().debug >= 1) {
        RCLCPP_INFO(
          getLogger(), "[NERO_SOA_HOLD_DBG] hold: v %.2f in_lane %d slow %d guard (candidate path) in the lane for at least %.1f m | %s",
          getEgoSpeed(), nero_in_lane ? 1 : 0, nero_slow ? 1 : 0, nero_hold_cand_m_,
          nero_streak_who_.empty() ? (nero_forced_unsafe_ ? "forced unsafe" : "no object") : nero_streak_who_.c_str());
      }
      return;
    }
    data.safe = true;  // overwrite safety judge.
    data.yield_required = false;
    data.safe_shift_line = data.new_shift_line;
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 500, "unsafe. but could not transit yield status.");
    return;
  }

  auto candidate_sl_force_activated = [&](const std::string & direction) {
    // If statement to avoid unnecessary warning occurring from isForceActivated function
    if (candidate_uuid_ == uuid_map_.at(direction)) {
      if (rtc_interface_ptr_map_.at(direction)->isForceActivated(candidate_uuid_)) {
        return true;
      }
    }
    return false;
  };

  auto registered_sl_force_activated =
    [&](const std::string & direction, const RegisteredShiftLineArray & shift_line_array) {
      return std::any_of(
        shift_line_array.begin(), shift_line_array.end(), [&](const auto & shift_line) {
          return rtc_interface_ptr_map_.at(direction)->isForceActivated(shift_line.uuid);
        });
    };

  /**
   * Check if the candidate avoidance path is force activated
   * NERO_SOA_APPROVAL_KEEPS_SAFETY: the operator's approval ("Approve overtake" on the dashboard) authorises the move
   * around an ambiguous car; it does not switch off the module's own check of the traffic next to ego — the move is
   * still timed (gap timing / yield) instead of starting in front of a car that is passing
   */
  if (nero_soa::env().approval_keeps_safety) {
    // fall through to the yield maneuver below
  } else if (candidate_sl_force_activated("left") || candidate_sl_force_activated("right")) {
    data.yield_required = false;
    data.safe_shift_line = data.new_shift_line;
    return;
  }

  /**
   * Check if any registered shift line is force activated
   */
  if (
    !nero_soa::env().approval_keeps_safety &&
    (registered_sl_force_activated("left", left_shift_array_) ||
     registered_sl_force_activated("right", right_shift_array_))) {
    data.yield_required = false;
    data.safe_shift_line = data.new_shift_line;
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 5000, "unsafe but force executed");
    return;
  }

  /**
   * Transit yield maneuver. Clear shift lines and output yield path.
   */
  {
    data.yield_required = true;
    data.safe_shift_line = data.new_shift_line;
  }

  /**
   * Even if data.avoid_required is false, the module cancels registered shift point when the
   * approved avoidance path is not safe.
   */
  const auto approved_path_exist = !path_shifter_.getShiftLines().empty();
  if (approved_path_exist) {
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 5000, "unsafe. canceling approved path...");
    return;
  }

  /**
   * If the avoidance path is not safe in situation where the ego should avoid object, the ego
   * stops in front of the front object with the necessary distance to avoid the object.
   */
  {
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 5000, "unsafe. transit yield maneuver...");
  }
}

void StaticObstacleAvoidanceModule::fillDebugData(
  const AvoidancePlanningData & data, [[maybe_unused]] DebugData & debug) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (!data.stop_target_object) {
    return;
  }

  if (helper_->isShifted()) {
    return;
  }

  if (data.new_shift_line.empty()) {
    return;
  }

  const auto o_front = data.stop_target_object.value();
  const auto object_type = utils::getHighestProbLabel(o_front.object.classification);
  const auto object_parameter = parameters_->object_parameters.at(object_type);
  const auto constant_distance = helper_->getFrontConstantDistance(o_front);
  const auto & vehicle_width = planner_data_->parameters.vehicle_width;

  const auto lateral_hard_margin = o_front.is_parked
                                     ? object_parameter.lateral_hard_margin_for_parked_vehicle
                                     : object_parameter.lateral_hard_margin;
  const auto max_avoid_margin = lateral_hard_margin * o_front.distance_factor +
                                object_parameter.lateral_soft_margin + 0.5 * vehicle_width;

  const auto avoidance_distance = helper_->getSharpAvoidanceDistance(helper_->getShiftLength(
    o_front, utils::static_obstacle_avoidance::isOnRight(o_front), max_avoid_margin));
  const auto prepare_distance = helper_->getNominalPrepareDistance();
  const auto total_avoid_distance = prepare_distance + avoidance_distance + constant_distance;

  const auto dead_pose_opt = nero_mu::calcLongitudinalOffsetPose(
    data.reference_path.points, getEgoPosition(), o_front.longitudinal - total_avoid_distance);
  dead_pose_ = dead_pose_opt.has_value()
                 ? PoseWithDetail(dead_pose_opt.value())
                 : PoseWithDetail(autoware_utils::get_pose(data.reference_path.points.front()));
}

void StaticObstacleAvoidanceModule::updateEgoBehavior(
  const AvoidancePlanningData & data, ShiftedPath & path)
{
  if (parameters_->path_generation_method == "optimization_base") {
    return;
  }

  insertPrepareVelocity(path);
  insertAvoidanceVelocity(path);
  neroInsertGapVelocity(path);  // NERO_SOA_GAP (no-op without a plan)

  // NERO_SOA_CROSSWISE v_pass (parkrow, utils.cpp nero_cross): the path speed is capped from 8 m before each crosswise vehicle to
  // its far end (the velocity planner decelerates to it with its own comfort limits), also for 3 s after it last qualified when it
  // has started to move (then it is MOVING_OBJECT, no longer a target: the moment a car reverses out of the row). No-op unset / 0.
  {
    const double now_s = clock_->now().seconds();
    const auto ego_idx = planner_data_->findEgoIndex(path.path.points);
    std::vector<double> arc;  // arc length from ego's index to each later point, built once (only when a crosswise object is near)
    const auto arc_at = [&](const size_t i) {
      if (arc.empty()) {
        arc.assign(path.path.points.size(), 0.0);
        for (size_t k = ego_idx + 1; k < path.path.points.size(); ++k) {
          arc[k] = arc[k - 1] + autoware_utils::calc_distance2d(path.path.points.at(k - 1), path.path.points.at(k));
        }
      }
      return arc[i];
    };
    std::vector<const ObjectData *> cand;
    for (const auto & o : data.target_objects) cand.push_back(&o);
    for (const auto & o : data.other_objects) cand.push_back(&o);
    for (const auto * op : cand) {
      const auto & o = *op;
      double v_pass = 0.0, hold_m = 0.0;
      if (!utils::static_obstacle_avoidance::neroCrossTarget(o, now_s, v_pass, hold_m) || v_pass <= 0.0) continue;
      const bool is_target = op >= data.target_objects.data() && op < data.target_objects.data() + data.target_objects.size();
      double lon = o.longitudinal, len = std::max(o.length - hold_m, 0.0);
      if (!is_target) {  // a moving object is dropped before the module measures it: its footprint along the path
        double mn = std::numeric_limits<double>::max(), mx = std::numeric_limits<double>::lowest();
        for (const auto & q : autoware_utils::to_polygon2d(o.object).outer()) {
          const double d = nero_mu::calcSignedArcLength(
            path.path.points, getEgoPosition(), autoware_utils::create_point(q.x(), q.y(), 0.0));
          mn = std::min(mn, d);
          mx = std::max(mx, d);
        }
        lon = mn;
        len = mx - mn;
      }
      const double s0 = lon - 8.0, s1 = lon + len;
      // never more than the planner's comfort deceleration (1.0 m/s2) from the robot's speed now: a crosswise car that qualifies
      // close ahead (the next car of a row, shown late) gets the pass speed only as far as it can be reached gently
      const double v_now = std::max(0.0, getEgoSpeed());
      if (s1 < 0.0) continue;
      for (size_t i = ego_idx; i < path.path.points.size(); ++i) {
        const double d = arc_at(i);
        if (d > s1) break;
        if (d < s0) continue;
        auto & vel = path.path.points.at(i).point.longitudinal_velocity_mps;
        const double v_gentle = std::sqrt(std::max(0.0, v_now * v_now - 2.0 * 1.0 * std::max(d, 0.0)));
        vel = std::min(vel, static_cast<float>(std::max(v_pass, v_gentle)));
      }
    }
  }

  // NERO_SOA_SQUEEZE (nero_squeeze.hpp (3)): the squeeze speed where the robot's footprint along THIS module's output path comes
  // within band of BOTH a still UNKNOWN target and a standing vehicle (a cap only, reached at decel before it)
  const auto nero_sq_veh = nero_squeeze::env().on
                             ? nero_squeeze::squeezeVehicles(
                                 avoid_data_.target_objects, avoid_data_.other_objects, planner_data_->dynamic_object.get(),
                                 avoid_data_.reference_path.points, getEgoPose(), planner_data_->parameters.base_link2front,
                                 planner_data_->parameters.base_link2rear, planner_data_->parameters.vehicle_width,
                                 parameters_->object_parameters.at(ObjectClassification::UNKNOWN).lateral_hard_margin)
                             : std::vector<unique_identifier_msgs::msg::UUID>{};
  if (!nero_sq_veh.empty() && path.path.points.size() > 1) {
    const auto & sq = nero_squeeze::env();
    const auto & vp = planner_data_->parameters;
    auto & pts = path.path.points;
    struct Bx
    {
      double x0, y0, x1, y1;
      static Bx of(const autoware_utils::Polygon2d & g)
      {
        Bx b{1e18, 1e18, -1e18, -1e18};
        for (const auto & q : g.outer()) {
          b.x0 = std::min(b.x0, q.x());
          b.y0 = std::min(b.y0, q.y());
          b.x1 = std::max(b.x1, q.x());
          b.y1 = std::max(b.y1, q.y());
        }
        return b;
      }
      bool apart(const Bx & o, const double m) const
      {
        return o.x0 > x1 + m || x0 > o.x1 + m || o.y0 > y1 + m || y0 > o.y1 + m;
      }
    };
    std::vector<std::pair<autoware_utils::Polygon2d, Bx>> barriers;
    std::vector<std::pair<autoware_utils::Polygon2d, Bx>> vehicles;
    for (const auto & o : avoid_data_.target_objects) {
      if (utils::getHighestProbLabel(o.object.classification) != ObjectClassification::UNKNOWN) continue;
      if (o.longitudinal < -10.0 || o.longitudinal > sq.range) continue;
      const auto g = autoware_utils::to_polygon2d(o.object);
      barriers.emplace_back(g, Bx::of(g));
    }
    for (const auto & o : planner_data_->dynamic_object->objects) {
      if (!nero_squeeze::contains(nero_sq_veh, o.object_id)) continue;  // the squeeze's standing vehicles only
      const auto & op = o.kinematics.initial_pose_with_covariance.pose;
      const auto g = autoware_utils::to_polygon2d(op, o.shape);
      vehicles.emplace_back(g, Bx::of(g));
    }
    if (!barriers.empty() && !vehicles.empty()) {
      const size_t ego_idx = planner_data_->findEgoIndex(pts);
      double s = 0.0;
      double s_near = -1.0;
      double s_far = -1.0;
      double c_b = 1e9;
      double c_v = 1e9;
      std::vector<double> arc(pts.size(), 0.0);
      // the output path's points are a few metres apart: the footprint is sampled every 0.5 m between them (pose
      // interpolated), and the cap holds through the first point after the squeeze (the smoother interpolates between)
      const auto sample = [&](const geometry_msgs::msg::Pose & pose, const double s_at) {
        const auto fp = autoware_utils::to_footprint(pose, vp.base_link2front, vp.base_link2rear, vp.vehicle_width);
        const auto fb = Bx::of(fp);
        double db = 1e9;
        for (const auto & [g, b] : barriers) {
          if (!fb.apart(b, sq.band)) db = std::min(db, boost::geometry::distance(fp, g));
        }
        // field 10 (mainlane-14): the recognised squeeze already pairs these vehicles with the barrier; the barrier's long side beside them is
        // seen only 10-16 m ahead, so requiring it at the same footprint put the cap 4.7 m ahead at 3.1 m/s (-1.9, m14e run 1): cap where the
        // body passes within band of a squeeze vehicle
        if (db >= sq.band && sq.pair <= 0.0) return;
        double dv = 1e9;
        for (const auto & [g, b] : vehicles) {
          if (!fb.apart(b, sq.band)) dv = std::min(dv, boost::geometry::distance(fp, g));
        }
        if (dv >= sq.band) return;
        if (s_near < 0.0) s_near = s_at;
        s_far = s_at;
        c_b = std::min(c_b, db);
        c_v = std::min(c_v, dv);
      };
      for (size_t i = ego_idx; i < pts.size() && s <= sq.range; ++i) {
        if (i > ego_idx) {
          const auto & pa = pts.at(i - 1).point.pose;
          const auto & pb = pts.at(i).point.pose;
          const double len = autoware_utils::calc_distance2d(pa, pb);
          const int k = std::max(1, static_cast<int>(std::ceil(len / 0.5)));
          const double ya = tf2::getYaw(pa.orientation);
          const double dyaw = autoware_utils::normalize_radian(tf2::getYaw(pb.orientation) - ya);
          for (int j = 1; j < k; ++j) {
            const double r = static_cast<double>(j) / k;
            geometry_msgs::msg::Pose q;
            q.position.x = pa.position.x + r * (pb.position.x - pa.position.x);
            q.position.y = pa.position.y + r * (pb.position.y - pa.position.y);
            q.position.z = pa.position.z;
            q.orientation = autoware_utils::create_quaternion_from_yaw(ya + r * dyaw);
            sample(q, s + r * len);
          }
          s += len;
        }
        arc.at(i) = s;
        sample(pts.at(i).point.pose, s);
      }
      if (s_near >= 0.0) {
        size_t i_end = ego_idx;
        while (i_end + 1 < pts.size() && arc.at(i_end) < s_far) ++i_end;  // the first point at / after the squeeze end
        for (size_t i = ego_idx; i <= i_end && i < pts.size(); ++i) {
          const double d_to = std::max(0.0, s_near - arc.at(i));
          const double v_allow = std::sqrt(sq.v * sq.v + 2.0 * sq.dec * d_to);
          auto & v = pts.at(i).point.longitudinal_velocity_mps;
          v = std::min(v, static_cast<float>(v_allow));
        }
        static rclcpp::Clock nero_sqv_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(
          getLogger(), nero_sqv_clock, 500,
          "[NERO_SOA_SQUEEZE] squeeze %.1f..%.1f m ahead (body %.2f m from the barrier, %.2f m from a standing vehicle): "
          "cap %.2f m/s (ego %.2f)",
          s_near, s_far, c_b, c_v, sq.v, getEgoSpeed());
      }
    }
  }

  const auto insert_velocity = [this, &data, &path]() {
    neroInsertBlockerStop(path);  // NERO_SOA_BLOCKED_PASS: a stop before a blocker that closes the lane (no-op otherwise)
    if (nero_paused_) {  // NERO_SOA_ONCOMING_PAUSE: stop before the target, the body held inside the lane
      neroInsertPauseStop(path);
      return;
    }

    // NERO_SOA_SIDE_LANE: the latched side wait (stock's own wait point while it is still ahead of ego)
    if (!nero_side_wait_id_.empty() && neroInsertSideWait(data, path)) {
      return;
    }

    if (data.yield_required) {
      insertWaitPoint(isBestEffort(parameters_->policy_deceleration), path);
      return;
    }

    // NERO_SOA_AMBIGUOUS_FRAGMENT (utils.cpp nero_frag): a vehicle first avoided as its fragment needs more shift than
    // the registered line gives (it does not keep the hard margin). Stock stops for an unavoidable target only when no
    // line is registered, treats INSUFFICIENT_LONGITUDINAL_DISTANCE as never avoidable, and an avoidable target whose
    // new line is not executed (not comfortable / not valid) gets nothing: the robot passed it on the fragment's line
    // (sim 0.16 m). Stop before it until a line that keeps the hard margin is registered: at the module's own stop line
    // for it (room to shift from standstill; standing, the module avoids it, CLOSE_DISTANCE_AVOIDANCE), not nearer than
    // its near end, never nearer than the module's hard-constraint stop distance.
    for (const auto & o : data.target_objects) {
      if (!utils::static_obstacle_avoidance::nero_frag::on()) break;
      if (
        o.longitudinal < 0.0 || !o.avoid_required ||
        !utils::static_obstacle_avoidance::nero_frag::carried(o)) {
        continue;
      }
      // avoidable but its line not executed yet, or not avoidable only for lack of distance; a vehicle with no room
      // (INSUFFICIENT_DRIVABLE_SPACE ...) stays as stock (obstacle_stop / the give-way)
      if (
        !o.is_avoidable && o.info != ObjectInfo::NEED_DECELERATION &&
        o.info != ObjectInfo::INSUFFICIENT_LONGITUDINAL_DISTANCE) {
        continue;
      }
      if (utils::static_obstacle_avoidance::nero_frag::keepApprovedShortcut(
            o, helper_->getShift(o.getPosition()), planner_data_->parameters.vehicle_width, parameters_)) {
        continue;
      }
      if (nero_frag_stand::cfg().on) {  // NERO_SOA_FRAG_STAND (soa-1)
        const auto id = to_hex_string(o.object.object_id);
        const double approved = helper_->getShift(o.getPosition());
        const bool keeps_hard = utils::static_obstacle_avoidance::nero_frag::keepsHardMargin(
          o, approved, planner_data_->parameters.vehicle_width, parameters_);
        const double now = clock_->now().seconds();
        std::lock_guard<std::mutex> lk(nero_frag_stand::g_mtx);
        auto & rel = nero_frag_stand::g_released[this];
        if (rel.count(id) > 0) {
          if (keeps_hard) continue;  // released and still keeping the hard margin
          rel.erase(id);
        }
        auto & creep = nero_frag_stand::g_creep[this];
        auto since_it = nero_frag_stand::g_stand_since.find(this);
        if (since_it == nero_frag_stand::g_stand_since.end()) {
          since_it = nero_frag_stand::g_stand_since.emplace(this, -1.0).first;  // not standing yet (a default 0.0 read as "since t=0")
        }
        auto & since = since_it->second;
        if (getEgoSpeed() < 0.1) {
          if (since < 0.0) since = now;
        } else {
          since = -1.0;
        }
        if (keeps_hard && since >= 0.0 && now - since >= nero_frag_stand::cfg().stand_s) {
          rel.insert(id);
          RCLCPP_INFO(
            getLogger(),
            "[NERO_SOA_FRAG_STAND] %s: stood %.1f s at the fragment stop, the approved shift %.2f m keeps the hard margin: "
            "released",
            id.substr(0, 8).c_str(), now - since, approved);
          creep.erase(id);
          continue;
        }
        if (since >= 0.0 && now - since >= nero_frag_stand::cfg().stand_s && creep.count(id) == 0) {
          // standing held: the module's bigger line can only become ready / grow while ego moves forward: let ego creep
          // toward the vehicle's near end (the stop moves there) along the registered line; the stop releases as stock
          // once a line keeps the margin, else ego stops before the vehicle
          creep.insert(id);
          RCLCPP_INFO(
            getLogger(), "[NERO_SOA_FRAG_STAND] %s: stood %.1f s, approved %.2f m < hard margin: creep toward its near end",
            id.substr(0, 8).c_str(), now - since, approved);
        }
        nero_frag_creep_id = creep.count(id) > 0 ? id : std::string();
        if (nero_frag_stand::cfg().debug > 0) {
          RCLCPP_INFO_THROTTLE(
            getLogger(), *clock_, 1000, "[NERO_SOA_FRAG_STAND] %s: hold (stood %.1f s, approved %.2f m, keeps hard %d)",
            id.substr(0, 8).c_str(), since >= 0.0 ? now - since : 0.0, approved, static_cast<int>(keeps_hard));
        }
      }
      // firm, not hard: when the module's own stop line is already inside its max_deceleration (-1.5) stopping
      // distance, stop at -2.0 m/s2 / 2.0 m/s3 (the robot otherwise reached the car's near end at 2.4 m/s when it was
      // classified 10 m out at 16 km/h); a hard brake is <= -2.5
      constexpr double FIRM_DECEL = -2.0;
      constexpr double FIRM_JERK = 2.0;
      const double to_near =
        o.longitudinal - planner_data_->parameters.base_link2front - parameters_->stop_buffer;
      const auto firm = autoware::motion_utils::calcDecelDistWithJerkAndAccConstraints(
        getEgoSpeed(), 0.0, planner_data_->self_acceleration->accel.accel.linear.x, FIRM_DECEL, FIRM_JERK,
        -FIRM_JERK);
      double stop_distance = std::max(
        std::min(o.to_stop_line, to_near),
        firm ? firm.value() : helper_->getFeasibleDecelDistance(0.0, true));
      // turnentry (2026-11-26) NERO_SOA_FRAG_COMFORT=<decel>,<jerk> (unset = the base): the firm stop above lands at the robot
      // whenever the module's own stop line is already behind it, i.e. every time a carried vehicle that was avoidable is
      // re-rated while the robot moves (its need grew on a box move / envelope growth: 26 Nov 16:05:09 3abf, 8.4 -> 0.3 km/h in
      // 2 s; 15:49:31 de6d, cmd -3.40). When the robot can stop before the vehicle's near end (less the stop buffer) within
      // <decel> / <jerk>, the stop is put no nearer than that comfortable distance: the robot slows comfortably, the module
      // re-plans the bigger line at the lower speed (or avoids from the stop, CLOSE_DISTANCE_AVOIDANCE) and the stop goes when a
      // line keeps the margin. When it cannot, the firm stop stays. obstacle_stop / AEB are untouched.
      {
        static const std::pair<double, double> nero_fc = [] {
          const char * v = std::getenv("NERO_SOA_FRAG_COMFORT");
          double d = -1.0;
          double j = 1.0;
          if (v != nullptr && *v) {
            d = std::atof(v);
            const char * c = std::strchr(v, ',');
            if (c != nullptr && std::atof(c + 1) > 0.0) j = std::atof(c + 1);
          }
          return std::make_pair(d, j);
        }();
        if (nero_fc.first > 0.0 && getEgoSpeed() > 0.3) {
          const auto comf = autoware::motion_utils::calcDecelDistWithJerkAndAccConstraints(
            getEgoSpeed(), 0.0, planner_data_->self_acceleration->accel.accel.linear.x, -nero_fc.first, nero_fc.second,
            -nero_fc.second);
          if (comf && comf.value() <= to_near && comf.value() > stop_distance) {
            RCLCPP_INFO_THROTTLE(
              getLogger(), *clock_, 500,
              "[NERO_SOA_FRAG_COMFORT] %s: stop %.1f m ahead (comfortable at -%.1f / %.1f) instead of %.1f m, its near end %.1f m, "
              "info %s, v %.2f",
              to_hex_string(o.object.object_id).substr(0, 8).c_str(), comf.value(), nero_fc.first, nero_fc.second,
              stop_distance, o.longitudinal, magic_enum::enum_name(o.info).data(), getEgoSpeed());
            stop_distance = comf.value();
          }
        }
      }
      if (nero_frag_stand::cfg().on && !nero_frag_creep_id.empty() &&
          nero_frag_creep_id == to_hex_string(o.object.object_id)) {
        // NERO_SOA_FRAG_STAND: creeping: the robot's front may reach the vehicle's near end (without the stop buffer: a
        // forward segment of <= ~1 m never starts on this robot; obstacle_stop / AEB still guard the last metre)
        stop_distance = std::max(to_near + parameters_->stop_buffer, 0.0);
      }
      utils::static_obstacle_avoidance::insertDecelPoint(
        getEgoPosition(), stop_distance, 0.0, path.path, stop_pose_);
      if (stop_pose_) nero_frag_stop = NeroFragStop{o.object.object_id, stop_pose_->pose.position};
      nero_ab_frag_t_ = clock_->now().seconds();  // NERO_SOA_ANCHOR_BOUND (anchorfrag a6): the fragment stop holds the robot
      nero_ab_frag_id_ = o.object.object_id;       // ... for this target (a9: the cut must release it)
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 1000,
        "[NERO_SOA_FRAG] stop %.1f m ahead before the vehicle (its near end %.1f m, info %s, v %.2f)",
        stop_distance, o.longitudinal, magic_enum::enum_name(o.info).data(), getEgoSpeed());
      return;
    }
    // the vehicle left the target list (it moves): keep the stop while it comes toward the robot
    if (nero_frag_stop && utils::static_obstacle_avoidance::nero_frag::on()) {
      const auto & objs = planner_data_->dynamic_object->objects;
      const auto it = std::find_if(objs.begin(), objs.end(), [](const auto & ob) {
        return ob.object_id == nero_frag_stop->id;
      });
      bool keep = false;
      if (it != objs.end()) {
        const auto & op = it->kinematics.initial_pose_with_covariance.pose;
        const auto & tw = it->kinematics.initial_twist_with_covariance.twist;
        const auto ego = getEgoPose();
        const double yaw = tf2::getYaw(op.orientation);
        const double vx = std::cos(yaw) * tw.linear.x - std::sin(yaw) * tw.linear.y;
        const double vy = std::sin(yaw) * tw.linear.x + std::cos(yaw) * tw.linear.y;
        const double dx = op.position.x - ego.position.x;
        const double dy = op.position.y - ego.position.y;
        const double ego_yaw = tf2::getYaw(ego.orientation);
        const bool ahead = std::cos(ego_yaw) * dx + std::sin(ego_yaw) * dy > 0.0;
        const double toward = -(vx * dx + vy * dy) / std::max(std::hypot(dx, dy), 0.1);
        keep = ahead && toward > 0.2;
      }
      if (keep) {
        // the place kept, and obstacle_stop's 5 m stop margin to the vehicle's near end as it comes; never firmer than
        // -2.0 m/s2 / 2.0 m/s3 from this rule (obstacle_stop brakes as it does for anything in the trajectory)
        constexpr double STOP_MARGIN = 5.0;
        const auto & pts = path.path.points;
        const double d_kept = nero_mu::calcSignedArcLength(pts, getEgoPosition(), nero_frag_stop->at);
        const double d_near = nero_mu::calcSignedArcLength(
                                pts, getEgoPosition(), it->kinematics.initial_pose_with_covariance.pose.position) -
                              0.5 * it->shape.dimensions.x - planner_data_->parameters.base_link2front;
        const auto firm = autoware::motion_utils::calcDecelDistWithJerkAndAccConstraints(
          getEgoSpeed(), 0.0, planner_data_->self_acceleration->accel.accel.linear.x, -2.0, 2.0, -2.0);
        const double d =
          std::max(std::min(d_kept, d_near - STOP_MARGIN), firm ? firm.value() : 0.0);
        utils::static_obstacle_avoidance::insertDecelPoint(
          getEgoPosition(), std::max(d, 0.0), 0.0, path.path, stop_pose_);
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 1000,
          "[NERO_SOA_FRAG] stop kept %.1f m ahead: the vehicle comes toward the robot (its near end %.1f m)", d, d_near);
        return;
      }
      nero_frag_stop.reset();
    }

    if (!data.avoid_required) {
      return;
    }

    // NERO_SOA_DEFICIT_STOP: a small hard-margin deficit gets a stop that ends before the target, not a firm one at the line
    if (
      nero_deficit::cfg().on && data.stop_target_object &&
      data.stop_target_object->info == ObjectInfo::NEED_DECELERATION &&
      !data.stop_target_object->overhang_points.empty()) {
      const auto & o = data.stop_target_object.value();
      const auto & op = parameters_->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
      const double hard = o.is_parked ? op.lateral_hard_margin_for_parked_vehicle : op.lateral_hard_margin;
      const double need = utils::static_obstacle_avoidance::calcShiftLength(
        utils::static_obstacle_avoidance::isOnRight(o), o.overhang_points.front().first,
        0.5 * planner_data_->parameters.vehicle_width + hard);
      const double sg = need >= 0.0 ? 1.0 : -1.0;
      const double has = std::max(0.0, sg * helper_->getShift(o.getPosition()));
      const double deficit = std::abs(need) - has;
      const double d_max = o.longitudinal - planner_data_->parameters.base_link2front - nero_ovl::BESIDE_MARGIN;
      if (deficit <= nero_deficit::cfg().max_deficit && d_max > 0.0) {
        const double d_hard = helper_->getFeasibleDecelDistance(0.0, true);
        if (d_hard <= d_max) {
          const double line = data.to_stop_line < 1e6 ? data.to_stop_line : -1.0;
          const double d = std::clamp(std::max(line, helper_->getFeasibleDecelDistance(0.0, false)), d_hard, d_max);
          utils::static_obstacle_avoidance::insertDecelPoint(getEgoPosition(), d, 0.0, path.path, stop_pose_);
          RCLCPP_INFO_THROTTLE(
            getLogger(), *clock_, 500,
            "[NERO_SOA_DEFICIT] %s needs %.2f m for its hard margin, the line has %.2f (deficit %.2f <= %.2f): stop %.1f m ahead "
            "(module's line %.1f, its near end %.1f, v %.2f)",
            to_hex_string(o.object.object_id).substr(0, 4).c_str(), std::abs(need), has, deficit,
            nero_deficit::cfg().max_deficit, d, line, o.longitudinal, getEgoSpeed());
          return;
        }
      }
      if (nero_deficit::cfg().debug >= 1) {
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 500, "[NERO_SOA_DEFICIT] %s deficit %.2f m (max %.2f), room %.1f m: stock stop",
          to_hex_string(o.object.object_id).substr(0, 4).c_str(), deficit, nero_deficit::cfg().max_deficit, d_max);
      }
    }

    if (!data.found_avoidance_path) {
      insertWaitPoint(isBestEffort(parameters_->policy_deceleration), path);
      return;
    }

    if (isWaitingApproval() && path_shifter_.getShiftLines().empty()) {
      insertWaitPoint(isBestEffort(parameters_->policy_deceleration), path);
      return;
    }

    insertStopPoint(isBestEffort(parameters_->policy_deceleration), path);
  };

  insert_velocity();
  if (!nero_hold_moving_) nero_hold_latched_ = false;  // NERO_SOA_HOLD_REACH: the hold ended

  if (nero_cgw_active_) {
    neroInsertCgwStop(path);  // NERO_SOA_CORRIDOR_GIVEWAY: the wait place
  }

  if (nero_lane_stop_) {
    // NERO_SOA_LANE_BLOCKED: the latched vehicle in ego's lane: stop where obstacle_stop does, approached smoothly
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), nero_lane_stop_.value(), 0.0, path.path, stop_pose_);
  }

  if (nero_hold_now_) {
    // NERO_SOA_HOLD_IN_LANE at standstill / creeping: stay where ego is until the car has gone
    utils::static_obstacle_avoidance::insertDecelPoint(getEgoPosition(), 0.3, 0.0, path.path, stop_pose_);
  }

  if (nero_stop_now_) {
    // NERO_SOA_ONCOMING_COMMITTED: an oncoming car keeps coming and ego cannot be back in its lane in time: stop at
    // once (the planning limit's deceleration)
    const double v = getEgoSpeed();
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), std::max(0.3, v * v / (2.0 * nero_ovl::STOP_DECEL)), 0.0, path.path, stop_pose_);
  }

  insertReturnDeadLine(isBestEffort(parameters_->policy_deceleration), path);

  set_longitudinal_planning_factor(path.path);
}

double StaticObstacleAvoidanceModule::neroBodyOverLaneBound() const
{
  lanelet::ConstLanelet ll;
  if (!nero_geom_fast::getClosestLanelet(avoid_data_.current_lanelets, getEgoPose(), &ll)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const lanelet::BasicPoint2d p{getEgoPosition().x, getEgoPosition().y};
  const auto l = lanelet::geometry::project(ll.leftBound2d(), p);
  const auto r = lanelet::geometry::project(ll.rightBound2d(), p);
  const double half = 0.5 * std::hypot(l.x() - r.x(), l.y() - r.y());
  return std::abs(helper_->getEgoShift()) + 0.5 * planner_data_->parameters.vehicle_width - half;
}

bool StaticObstacleAvoidanceModule::neroReturnAwayOnly(const AvoidancePlanningData & data) const
{
  // NERO_SOA_RETURN_AWAY: ego is at its widest (nowhere ahead does the candidate path shift further out than ego is
  // now: the outward move is over, a hold before a lane line is not skipped), every new line only brings ego back
  // toward its lane centre (it ends between the centre and ego's shift now), and every object this cycle's safety check
  // found unsafe is on the side ego is shifted to
  if (data.new_shift_line.empty()) {
    return false;
  }
  const double ego_shift = helper_->getEgoShift();
  if (std::abs(ego_shift) <= parameters_->lateral_execution_threshold) {
    return false;
  }
  const double sign = ego_shift > 0.0 ? 1.0 : -1.0;
  const auto & cp = data.candidate_path;
  if (!cp.path.points.empty() && cp.shift_length.size() == cp.path.points.size()) {
    for (size_t i = planner_data_->findEgoIndex(cp.path.points); i < cp.shift_length.size(); ++i) {
      if (sign * cp.shift_length.at(i) > sign * ego_shift + 0.05) {
        return false;
      }
    }
  }
  for (const auto & l : data.new_shift_line) {
    const double end = sign * l.end_shift_length;
    if (end > sign * ego_shift + 0.05 || end < -0.05) {
      return false;
    }
  }
  bool any_unsafe = false;
  for (const auto & [id, c] : debug_data_.collision_check) {
    if (c.is_safe) {
      continue;
    }
    any_unsafe = true;
    const double lat =
      nero_mu::calcLateralOffset(data.reference_path.points, c.current_obj_pose.position);
    if (sign * lat <= 0.0) {
      return false;
    }
  }
  return any_unsafe;
}

std::string StaticObstacleAvoidanceModule::neroStartYieldObject(const bool front, const bool rear) const
{
  // this cycle's safety check (isSafePath stops at its first unsafe object)
  for (const auto & [id, c] : debug_data_.collision_check) {
    if (c.is_safe || (c.is_front && !front) || (!c.is_front && !rear)) {
      continue;
    }
    const auto & q = c.current_obj_pose.position;
    const auto & e = getEgoPosition();
    char buf[96];
    std::snprintf(
      buf, sizeof(buf), "object %.1f m %s (%.1f m/s, %s)", std::hypot(q.x - e.x, q.y - e.y),
      c.is_front ? "ahead" : "behind",
      std::hypot(c.current_twist.linear.x, c.current_twist.linear.y), c.unsafe_reason.c_str());
    return buf;
  }
  return "";
}

void StaticObstacleAvoidanceModule::neroOncomingDebugLog() const
{
  const auto & d = avoid_data_;
  const auto & ego = getEgoPosition();
  std::string objs;
  for (const auto & [uuid, c] : debug_data_.collision_check) {
    const double v = std::hypot(c.current_twist.linear.x, c.current_twist.linear.y);
    if (v < 0.5) continue;
    char buf[200];
    std::snprintf(
      buf, sizeof(buf), " | obj %02x%02x v %.2f d %.1f %s%s%s", uuid.data[0], uuid.data[1], v,
      std::hypot(c.current_obj_pose.position.x - ego.x, c.current_obj_pose.position.y - ego.y),
      c.is_safe ? "safe" : "UNSAFE", c.is_safe ? "" : " ", c.is_safe ? "" : c.unsafe_reason.c_str());
    objs += buf;
  }
  if (!helper_->isShifted() && objs.empty() && !nero_onc_ && !neroPassSightNeeded(d)) return;
  const auto need = neroPassSightNeeded(d);
  char onc[200] = "";
  if (need) std::snprintf(onc, sizeof(onc), " need_sight %.1f", need.value());
  if (nero_onc_) {
    const auto n = std::strlen(onc);
    std::snprintf(
      onc + n, sizeof(onc) - n, " | ONC %s v %.2f max %.2f gap %.1f slowing %d can_stop %d", nero_onc_->id.c_str(),
      nero_onc_->v, nero_onc_->v_recent_max, nero_onc_->gap, nero_onc_->slowing, nero_onc_->can_stop);
  }
  RCLCPP_INFO(
    getLogger(),
    "[NERO_SOA_OVL] v %.2f shift %.2f over %.2f shifted %d safe %d yield %d avoid_req %d stop_line %.1f paused %d "
    "stop_now %d%s%s",
    getEgoSpeed(), helper_->getEgoShift(), neroBodyOverLaneBound(), helper_->isShifted(), d.safe,
    d.yield_required, d.avoid_required, d.to_stop_line < 1e6 ? d.to_stop_line : -1.0, nero_paused_,
    nero_stop_now_, onc, objs.c_str());
}

std::optional<double> StaticObstacleAvoidanceModule::neroInLaneShiftLimit(
  const AvoidancePlanningData & data, const bool left, const double margin) const
{
  lanelet::ConstLanelet ll;
  if (
    data.reference_path.points.empty() ||
    !nero_geom_fast::getClosestLanelet(data.current_lanelets, getEgoPose(), &ll)) {
    return std::nullopt;
  }
  const auto bound = left ? ll.leftBound2d() : ll.rightBound2d();
  if (bound.size() < 2) {
    return std::nullopt;
  }
  const auto & pose = data.reference_path.points.at(data.ego_closest_path_index).point.pose;
  const lanelet::BasicPoint2d point{pose.position.x, pose.position.y};
  const auto distance = boost::geometry::distance(point, bound.basicLineString());
  return std::max(0.0, distance - 0.5 * planner_data_->parameters.vehicle_width - margin);
}

std::optional<StaticObstacleAvoidanceModule::NeroOncoming>
StaticObstacleAvoidanceModule::neroFindOncoming(const AvoidancePlanningData & data) const
{
  const auto & points = data.reference_path.points;
  if (points.size() < 2 || !planner_data_->dynamic_object) {
    return std::nullopt;
  }
  const double now = clock_->now().seconds();
  const auto & vp = planner_data_->parameters;

  // the strip ego's body uses while it is out: up to its largest planned shift in the next 50 m (while paused, the
  // shift it was heading for)
  double max_shift = 0.0;
  {
    const auto & sp = helper_->getPreviousSplineShiftPath();
    if (!sp.path.points.empty() && sp.shift_length.size() == sp.path.points.size()) {
      const auto idx = planner_data_->findEgoIndex(sp.path.points);
      double s = 0.0;
      for (size_t i = idx; i < sp.path.points.size() && s < 50.0; ++i) {
        if (i > idx) s += autoware_utils::calc_distance2d(sp.path.points.at(i - 1), sp.path.points.at(i));
        if (std::abs(sp.shift_length.at(i)) > std::abs(max_shift)) max_shift = sp.shift_length.at(i);
      }
    }
    if (nero_paused_ && std::abs(nero_pause_desired_) > std::abs(max_shift)) {
      max_shift = nero_pause_desired_;
    }
  }

  std::optional<NeroOncoming> best;
  double best_lon = std::numeric_limits<double>::max();
  std::set<std::string> seen;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto label = utils::getHighestProbLabel(o.classification);
    const bool vehicle = label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
                         label == ObjectClassification::BUS || label == ObjectClassification::TRAILER ||
                         label == ObjectClassification::MOTORCYCLE ||
                         label == ObjectClassification::BICYCLE;
    if (!vehicle && label != ObjectClassification::UNKNOWN) continue;
    const auto & pose = o.kinematics.initial_pose_with_covariance.pose;
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist;
    const double v = std::hypot(tw.linear.x, tw.linear.y);
    const double lon = nero_mu::calcSignedArcLength(points, getEgoPosition(), pose.position);
    if (lon < 0.0 || lon > 80.0) continue;
    const double lat = nero_mu::calcLateralOffset(points, pose.position);
    const auto near_idx = autoware::motion_utils::findNearestIndex(points, pose.position);
    const double path_yaw = tf2::getYaw(points.at(near_idx).point.pose.orientation);
    const double motion_yaw = tf2::getYaw(pose.orientation) + std::atan2(tw.linear.y, tw.linear.x);
    const bool against = std::abs(autoware_utils::normalize_radian(motion_yaw - path_yaw)) > 0.75 * M_PI;

    // speed history by place (the tracker re-creates ids; the low UNKNOWN fragment becomes a CAR)
    const auto & u = o.object_id.uuid;
    const std::string id(u.begin(), u.end());
    auto it = nero_onc_hist_.find(id);
    if (it == nero_onc_hist_.end()) {
      for (auto h = nero_onc_hist_.begin(); h != nero_onc_hist_.end(); ++h) {
        if (
          !seen.count(h->first) && now - h->second.last < 0.6 &&
          std::hypot(h->second.x - pose.position.x, h->second.y - pose.position.y) < 4.0) {
          auto moved = h->second;
          moved.pos.clear();  // the position trigger uses one track id only (a hand-over jumps the box)
          nero_onc_hist_.erase(h);
          it = nero_onc_hist_.emplace(id, moved).first;
          break;
        }
      }
      if (it == nero_onc_hist_.end()) {
        it = nero_onc_hist_.emplace(id, NeroHist{0.0, 0.0, now, {}, -1.0, {}, false}).first;
      }
    }
    seen.insert(id);
    auto & h = it->second;
    h.x = pose.position.x;
    h.y = pose.position.y;
    h.last = now;
    h.v.emplace_back(now, v);
    while (!h.v.empty() && now - h.v.front().first > nero_ovl::SLOWING_WINDOW_S) h.v.pop_front();
    // (a) position trigger on this track id
    {
      const double path_yaw_c = std::cos(path_yaw), path_yaw_s = std::sin(path_yaw);
      const double v_toward = against ? v : -v;
      h.pos.push_back({now, pose.position.x, pose.position.y, v_toward});
      while (!h.pos.empty() && now - h.pos.front()[0] > 0.6) h.pos.pop_front();
      for (const auto & q : h.pos) {
        const double moved = -((pose.position.x - q[1]) * path_yaw_c + (pose.position.y - q[2]) * path_yaw_s);
        if (now - q[0] > 1.0e-3 && moved >= 0.5 && q[3] >= 1.0 && v_toward >= 1.0) {
          if (!h.latched) h.since = now - nero_ovl::SUSTAIN_S;
          h.latched = true;
          break;
        }
      }
    }
    // (b) sustained speed
    const double v_min = vehicle ? nero_ovl::VEHICLE_MIN_V : nero_ovl::UNKNOWN_MIN_V;
    if (against && v >= v_min) {
      if (h.since < 0.0) h.since = now;
      if (now - h.since >= nero_ovl::SUSTAIN_S) h.latched = true;
    } else if (!against && !h.latched) {
      h.since = -1.0;
    }
    double v_recent_max = v;
    for (const auto & [t, vv] : h.v) v_recent_max = std::max(v_recent_max, vv);
    const bool slowing = v_recent_max - v >= nero_ovl::SLOWING_DV;
    // a car judged oncoming stays one while it slows down (else it would vanish below the speed threshold)
    if (!h.latched || !against) continue;
    if (v < 0.3) continue;  // stopped: no longer coming (obstacle_stop / avoidance see a standing car)

    // its box reaches into the strip of ego's body at the largest shift (shift side only)
    const double side = max_shift >= 0.0 ? 1.0 : -1.0;
    const double reach = side * lat - 0.5 * o.shape.dimensions.y;
    if (std::abs(max_shift) < 0.1 || side * lat < 0.0 ||
        reach > std::abs(max_shift) + 0.5 * vp.vehicle_width + 0.3) {
      continue;
    }
    if (lon < best_lon) {
      best_lon = lon;
      NeroOncoming r;
      char buf[8];
      std::snprintf(buf, sizeof(buf), "%02x%02x", u[0], u[1]);
      r.id = buf;
      r.v = v;
      r.v_recent_max = v_recent_max;
      r.gap = lon - 0.5 * o.shape.dimensions.x - vp.base_link2front;
      r.slowing = slowing;
      const auto & e = nero_ovl::env();
      r.can_stop = r.gap >= v * e.driver_reaction_s + v * v / (2.0 * e.driver_decel) + 1.0;
      r.vehicle = vehicle;
      best = r;
    }
  }
  for (auto h = nero_onc_hist_.begin(); h != nero_onc_hist_.end();) {
    h = now - h->second.last > 2.0 ? nero_onc_hist_.erase(h) : std::next(h);
  }
  return best;
}

std::optional<double> StaticObstacleAvoidanceModule::neroPauseTargetDistance(const AvoidancePlanningData & data) const
{
  // the target the shift is for: the module's stop target, else the nearest target ahead (a shift may start before
  // the target "requires" avoidance, e.g. at 4-5 m/s 20 m before it)
  if (nero_lane_block_) return nero_lane_block_->second;  // NERO_SOA_LANE_BLOCKED: stop before the vehicle in the lane
  if (data.stop_target_object) return data.stop_target_object.value().longitudinal;
  std::optional<double> d;
  for (const auto & o : data.target_objects) {
    // NERO_SOA_RETURN_NO_NEED: a target that needs no shift at all (a kerb object) is not what a shift is for: a pause
    // that stops before it would leave ego standing out on its way back (sim: hit by a car that never slows)
    if (nero_ret::no_need() && o.info == ObjectInfo::SAME_DIRECTION_SHIFT) continue;
    if (o.longitudinal > 0.0 && (!d || o.longitudinal < d.value())) d = o.longitudinal;
  }
  return d;
}

bool StaticObstacleAvoidanceModule::neroOncomingPause(AvoidancePlanningData & data) const
{
  const auto & e = nero_ovl::env();
  if (e.pause_margin < 0.0) {
    return false;
  }
  if (nero_side_pause_) {
    return false;  // NERO_SOA_SIDE_LANE's pause (same machinery): neroSidePause keeps / ends it
  }
  const double now = clock_->now().seconds();
  if (nero_paused_ && nero_pause_pass_ && nero_onc_) {
    // NERO_SOA_BLOCKED_PASS: a real oncoming car ends the slow pass; the stock pause decides again below
    RCLCPP_WARN(getLogger(), "[NERO_SOA_BLOCKED_PASS] oncoming %s: the slow pass ends, stock pause", nero_onc_->id.c_str());
    nero_paused_ = false;
    nero_pause_pass_ = false;
  }
  if (nero_paused_) {
    if (!neroPauseTargetDistance(data)) {
      RCLCPP_WARN(getLogger(), "[NERO_SOA_OVL] pause ends: no target ahead");
      nero_paused_ = false;
      nero_pause_pass_ = false;
      return false;
    }
    if (nero_onc_ || !nero_corridor_blocker_.empty()) {
      nero_pause_clear_since_ = -1.0;
      return true;
    }
    if (nero_pause_clear_since_ < 0.0) nero_pause_clear_since_ = now;
    if (now - nero_pause_clear_since_ < nero_ovl::RESUME_SAFE_S) return true;
    RCLCPP_WARN(
      getLogger(), "[NERO_SOA_OVL] no oncoming car and a free pass for %.1f s: the pass goes on",
      nero_ovl::RESUME_SAFE_S);
    nero_paused_ = false;
    nero_pause_pass_ = false;
    return false;
  }
  const auto target_distance = neroPauseTargetDistance(data);
  if ((!nero_onc_ && nero_corridor_blocker_.empty()) || !helper_->isShifted() || !target_distance) {
    return false;
  }
  const std::string why = nero_onc_ ? "oncoming " + nero_onc_->id : "pass blocked by " + nero_corridor_blocker_;

  // the shift ego is heading for (largest planned in the next 50 m)
  double desired = 0.0;
  const auto & sp = helper_->getPreviousSplineShiftPath();
  if (!sp.path.points.empty() && sp.shift_length.size() == sp.path.points.size()) {
    const auto idx = planner_data_->findEgoIndex(sp.path.points);
    double s = 0.0;
    for (size_t i = idx; i < sp.path.points.size() && s < 50.0; ++i) {
      if (i > idx) s += autoware_utils::calc_distance2d(sp.path.points.at(i - 1), sp.path.points.at(i));
      if (std::abs(sp.shift_length.at(i)) > std::abs(desired)) desired = sp.shift_length.at(i);
    }
  }
  if (std::abs(desired) < 0.1) return false;
  const double sign = desired > 0.0 ? 1.0 : -1.0;
  const bool left = desired > 0.0;
  const double actual =
    sign * nero_mu::calcLateralOffset(data.reference_path.points, getEgoPosition());
  const double v = getEgoSpeed();
  const double room = target_distance.value();
  // NERO_SOA_BLOCKED_PASS: a corridor blocker (no oncoming car): pass on the hard margins when that fits within line + over
  nero_pause_pass_ = false;
  const auto nero_closes =
    nero_bp::env().on && !nero_onc_ && !nero_corridor_blocker_.empty() && nero_corridor_blocker_.rfind("own lane", 0) != 0
      ? neroBlockerClosesLane(data, left)
      : std::nullopt;
  if (nero_closes) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000, "[NERO_SOA_BLOCKED_PASS] %s: the targets are passed, the stop is before it",
      nero_closes->c_str());
  }
  if (
    nero_bp::env().on && !nero_onc_ && !nero_corridor_blocker_.empty() &&
    nero_corridor_blocker_.rfind("own lane", 0) != 0) {
    const auto & be = nero_bp::env();
    int n = 0;
    const auto fit = neroBlockedPassShift(data, left, &n);
    const double need = fit ? fit.value() : -1.0;
    const auto lim = neroInLaneShiftLimit(data, left, -be.over);
    if (fit && lim) {
      const double hold = std::max(need, std::min(actual, lim.value()));
      nero_pause_shift_ = sign * hold;
      // ease to the hold at the module's sharpest lateral jerk at ego's speed (never a sideways step)
      nero_pause_ease_ = std::max(
        nero_ovl::MIN_EASE_DISTANCE, autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                       std::abs(hold - actual), parameters_->lateral_max_jerk_map.back(), std::max(v, 1.0)));
      nero_pause_desired_ = desired;
      nero_pause_start_ = true;
      nero_paused_ = true;
      nero_pause_pass_ = true;
      nero_pause_clear_since_ = -1.0;
      RCLCPP_WARN(
        getLogger(),
        "[NERO_SOA_BLOCKED_PASS] %s: %d target(s) passed on the hard margin (+%.2f): holding %.2f m (ego %.2f, line + %.2f "
        "= %.2f m), at <= %.2f m/s, no stop",
        why.c_str(), n, be.extra, nero_pause_shift_, sign * actual, be.over, lim.value(), be.v_pass);
      return true;
    }
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000, "[NERO_SOA_BLOCKED_PASS] %s: hard-margin shift %.2f m > line + %.2f = %.2f m: stock pause",
      why.c_str(), need, be.over, lim ? lim.value() : -1.0);
  }
  // the hold e.pause_margin inside the lane if the way back to it fits before the target, else 0.1 m inside
  // (the RC1 study's over_line_margin); the way back at ego's own speed and the module's sharpest lateral jerk
  std::optional<double> hold;
  double back = 0.0, needed = 0.0;
  for (const double margin : {e.pause_margin, std::min(e.pause_margin, 0.1)}) {
    const auto h = neroInLaneShiftLimit(data, left, margin);
    if (!h) return false;
    if (sign * desired <= h.value() + 0.02) return false;  // the shift stays inside the lane anyway
    back = actual > h.value() ? std::max(
                                  nero_ovl::MIN_EASE_DISTANCE,
                                  autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                    actual - h.value(), parameters_->lateral_max_jerk_map.back(), std::max(v, 1.0)))
                              : nero_ovl::MIN_EASE_DISTANCE;
    needed = std::max(back, v * v / (2.0 * nero_ovl::STOP_DECEL)) + planner_data_->parameters.base_link2front +
             nero_ovl::BESIDE_MARGIN;
    if (room >= needed) {
      hold = h;
      break;
    }
  }
  // NERO_SOA_PATH_FROM_EGO: a way back into the lane that runs into a standing object beside / ahead (the truck ego is
  // passing: #17's placement) which holding ego's shift clears is no way back
  if (hold && nero_pfe::env().on) {
    const auto & ref = data.reference_path.points;
    std::vector<geometry_msgs::msg::Pose> back_poses, hold_poses;
    for (size_t i = data.ego_closest_path_index; i < ref.size() && i < data.arclength_from_ego.size(); ++i) {
      const double s = data.arclength_from_ego.at(i);
      if (s > back + planner_data_->parameters.base_link2front) break;
      const double x = std::clamp(s / std::max(back, 0.1), 0.0, 1.0);
      const double lat = actual + (hold.value() - actual) * x * x * (3.0 - 2.0 * x);
      back_poses.push_back(autoware_utils::calc_offset_pose(ref.at(i).point.pose, 0.0, sign * lat, 0.0));
      hold_poses.push_back(autoware_utils::calc_offset_pose(ref.at(i).point.pose, 0.0, sign * actual, 0.0));
    }
    const auto blocker = neroBlocker(back_poses, data, false);
    if (!blocker.empty() && neroBlocker(hold_poses, data, false).empty()) {
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 500,
        "[NERO_SOA_PFE] %s: the way back into the lane (%.2f -> %.2f m over %.1f m) runs into the standing %s beside: no "
        "way back",
        why.c_str(), actual, hold.value(), back, blocker.c_str());
      hold.reset();
    }
  }
  if (!hold && nero_lane_block_ && !nero_onc_ && room > planner_data_->parameters.base_link2front) {
    // NERO_SOA_LANE_BLOCKED: no way back before the vehicle: hold the shift ego has (never further out), stop before it
    hold = std::max(0.0, actual);
    back = nero_ovl::MIN_EASE_DISTANCE;
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 500,
      "[NERO_SOA_LANE] %s: no way back into the lane before it (needs %.1f m, has %.1f m): holding %.2f m", why.c_str(),
      needed, room, hold.value());
  }
  if (!hold) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 500,
      "[NERO_SOA_OVL] %s: no way back into the lane before the target (needs %.1f m, has %.1f m)", why.c_str(),
      needed, room);
    return false;
  }
  // ... and only if ego is back in the lane before a car that keeps coming arrives (else: stop at once, below)
  if (nero_onc_) {
    const auto & o = nero_onc_.value();
    const double t_ret = needed / std::max(v, 1.0);
    if (!o.slowing && o.gap - (o.v + v) * t_ret < 1.0) {
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 500,
        "[NERO_SOA_OVL] oncoming %s %.1f m/s, gap %.1f m: it arrives before ego is back in the lane (%.1f s)",
        o.id.c_str(), o.v, o.gap, t_ret);
      return false;
    }
  }
  const double target = actual < hold.value() ? std::max(0.0, std::min(actual + 0.05, hold.value())) : hold.value();
  nero_pause_shift_ = sign * target;
  nero_pause_ease_ = back;
  nero_pause_desired_ = desired;
  nero_pause_start_ = true;
  nero_paused_ = true;
  nero_pause_clear_since_ = -1.0;
  RCLCPP_WARN(
    getLogger(),
    "[NERO_SOA_OVL] %s, during the shift: holding %.2f m (ego %.2f m, heading for %.2f m) within %.1f m, stop before "
    "the target %.1f m ahead",
    why.c_str(), nero_pause_shift_, sign * actual, desired, back, room);
  return true;
}

void StaticObstacleAvoidanceModule::neroOncomingCommitted(const AvoidancePlanningData & data) const
{
  nero_go_through_ = false;
  if (!nero_ovl::env().committed || !nero_onc_ || !helper_->isShifted()) {
    if (nero_stop_now_) {
      RCLCPP_WARN(getLogger(), "[NERO_SOA_OVL] stop released: no oncoming car any more");
    }
    nero_stop_now_ = false;
    return;
  }
  const auto & o = nero_onc_.value();
  const auto & vp = planner_data_->parameters;
  // the quick return's geometry: the rear clears every target that needed the shift (+1 m), then back into the lane
  // at the module's sharpest lateral jerk at ego's speed
  double clear = 0.0;
  bool target_ahead = false;
  for (const auto & t : data.target_objects) {
    if (!t.avoid_required) continue;
    if (t.longitudinal > vp.base_link2front) target_ahead = true;
    const auto poly = autoware_utils::to_polygon2d(t.object.kinematics.initial_pose_with_covariance.pose, t.object.shape);
    for (const auto & q : poly.outer()) {
      clear = std::max(
        clear, nero_mu::calcSignedArcLength(
                 data.reference_path.points, getEgoPosition(), autoware_utils::create_point(q.x(), q.y(), 0.0)) +
                 vp.base_link2rear + nero_ovl::BESIDE_MARGIN);
    }
  }
  const double v = std::max(getEgoSpeed(), 1.0);
  const double s_back = clear + autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                  std::abs(helper_->getEgoShift()), parameters_->lateral_max_jerk_map.back(), v);
  const double t_clear = s_back / v;
  const bool finish_ok = o.gap - o.v * t_clear > s_back + 2.0;
  const bool past = !target_ahead && clear < 0.5 &&
                    neroReturnBlocker(
                      data, helper_->getEgoShift(), clear,
                      autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                        std::abs(helper_->getEgoShift()), parameters_->lateral_max_jerk_map.back(), v))
                      .empty();
  // it slows down (Ahmed 10-24: "it will start slowing down as a signal for the robot to go through"), or ego is
  // already past the targets (going on takes it out of the car's way sooner than standing), or ego is back in its
  // lane before the car arrives: go through, with the quick return. Else, beside the target with a car that keeps
  // coming: stop at once (a robot standing in the car's lane, the least harm if it does not stop)
  const char * why = o.slowing ? "it slows down" : past ? "ego is past the targets"
                     : finish_ok ? "ego is back in its lane before it arrives" : nullptr;
  if (why) {
    if (nero_stop_now_ || !nero_returning_) {
      RCLCPP_WARN_THROTTLE(
        getLogger(), *clock_, 1000, "[NERO_SOA_OVL] oncoming %s %.1f m/s (was %.1f), gap %.1f m: %s, going through",
        o.id.c_str(), o.v, o.v_recent_max, o.gap, why);
    }
    nero_stop_now_ = false;
    nero_go_through_ = true;
    return;
  }
  if (!nero_stop_now_) {
    RCLCPP_WARN(
      getLogger(),
      "[NERO_SOA_OVL] oncoming %s %.1f m/s keeps coming, gap %.1f m, ego back in its lane only in %.1f m (%.1f s): "
      "stop now",
      o.id.c_str(), o.v, o.gap, s_back, t_clear);
  }
  nero_stop_now_ = true;
}

std::string StaticObstacleAvoidanceModule::neroBlocker(
  const std::vector<geometry_msgs::msg::Pose> & body_poses, const AvoidancePlanningData & data,
  const bool skip_targets) const
{
  if (!planner_data_->dynamic_object || body_poses.empty()) return "";
  const auto & vp = planner_data_->parameters;
  std::vector<autoware_utils::Polygon2d> fps;
  for (const auto & p : body_poses) {
    fps.push_back(autoware_utils::to_footprint(p, vp.base_link2front, vp.base_link2rear, vp.vehicle_width));
  }
  // NERO_BPP_GEOM_FAST (k): a footprint / object pair whose boxes are apart by more than the margin (+1 um) cannot be
  // closer than the margin: its distance is not computed (2 = check: computed and compared)
  const int nero_geom_mode = nero_geom_fast::mode();
  std::vector<nero_geom_fast::Box> fp_boxes;
  if (nero_geom_mode != 0) {
    for (const auto & fp : fps) fp_boxes.push_back(nero_geom_fast::Box::of(fp.outer()));
  }
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(tw.x, tw.y) >= 0.5) continue;  // standing objects only
    if (skip_targets) {
      // the corridor check: only objects outside ego's own lane (in the oncoming lane), and not the targets the
      // planned path avoids (it keeps their margins by design); a target the module cannot avoid counts
      if (std::any_of(data.target_objects.begin(), data.target_objects.end(), [&](const auto & t) {
            return t.is_avoidable && t.object.object_id == o.object_id;
          })) {
        continue;
      }
      const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
      const lanelet::BasicPoint2d cp{c.x, c.y};
      if (std::any_of(data.current_lanelets.begin(), data.current_lanelets.end(), [&](const auto & ll) {
            return nero_geom_fast::withinLanelet(cp, ll);  // NERO_BPP_GEOM_FAST (k): kept polygons
          })) {
        continue;
      }
    }
    const auto label = utils::getHighestProbLabel(o.classification);
    const bool vehicle = label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
                         label == ObjectClassification::BUS || label == ObjectClassification::TRAILER ||
                         label == ObjectClassification::MOTORCYCLE;
    const double margin = vehicle ? 0.1 : 0.3;  // obstacle_stop's lateral margins on the car
    const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    const auto poly_box = nero_geom_mode != 0 ? nero_geom_fast::Box::of(poly.outer()) : nero_geom_fast::Box{};
    for (size_t fi = 0; fi < fps.size(); ++fi) {
      const auto & fp = fps[fi];
      if (nero_geom_mode != 0 && fp_boxes[fi].apart(poly_box, margin + 1.0e-6)) {
        if (nero_geom_mode == 1) continue;
        if (boost::geometry::distance(fp, poly) < margin) nero_geom_fast::stats().wi_mismatch++;  // check mode
      }
      if (boost::geometry::distance(fp, poly) < margin) {
        char buf[48];
        std::snprintf(
          buf, sizeof(buf), "%s %02x%02x", vehicle ? "vehicle" : "object", o.object_id.uuid[0], o.object_id.uuid[1]);
        return buf;
      }
    }
  }
  return "";
}

std::string StaticObstacleAvoidanceModule::neroCorridorBlocker(const AvoidancePlanningData & data) const
{
  // the planned pass (the candidate path: also while waiting before the line) where the body is over the line, before
  // the body has left the lane
  const auto & sp = data.candidate_path.path.points.empty() ? helper_->getPreviousSplineShiftPath() : data.candidate_path;
  if (sp.path.points.empty() || sp.shift_length.size() != sp.path.points.size()) return "";
  const auto idx = planner_data_->findEgoIndex(sp.path.points);
  double max_shift = 0.0;
  for (size_t i = idx; i < sp.path.points.size(); ++i) {
    if (std::abs(sp.shift_length.at(i)) > std::abs(max_shift)) max_shift = sp.shift_length.at(i);
  }
  const auto room = neroInLaneShiftLimit(data, max_shift > 0.0, 0.0);
  if (!room || std::abs(max_shift) <= room.value() || std::abs(helper_->getEgoShift()) > room.value()) return "";
  std::vector<geometry_msgs::msg::Pose> poses;
  double s = 0.0;
  for (size_t i = idx; i < sp.path.points.size() && s < 40.0; ++i) {
    if (i > idx) s += autoware_utils::calc_distance2d(sp.path.points.at(i - 1), sp.path.points.at(i));
    if (std::abs(sp.shift_length.at(i)) > room.value()) poses.push_back(sp.path.points.at(i).point.pose);
  }
  return neroBlocker(poses, data, true);
}

std::optional<std::pair<std::string, double>> StaticObstacleAvoidanceModule::neroLaneBlocker(
  const AvoidancePlanningData & data) const
{
  // the planned pass (the candidate path: also while waiting / paused) and how far the body is out of the lane along it
  const auto & sp = data.candidate_path.path.points.empty() ? helper_->getPreviousSplineShiftPath() : data.candidate_path;
  if (
    !planner_data_->dynamic_object || sp.path.points.empty() ||
    sp.shift_length.size() != sp.path.points.size() || data.reference_path.points.size() < 2) {
    return std::nullopt;
  }
  const auto idx = planner_data_->findEgoIndex(sp.path.points);
  std::vector<std::pair<double, double>> plan;  // (arc length from ego, shift)
  double max_shift = 0.0, s = 0.0;
  for (size_t i = idx; i < sp.path.points.size() && s < 60.0; ++i) {
    if (i > idx) s += autoware_utils::calc_distance2d(sp.path.points.at(i - 1), sp.path.points.at(i));
    plan.emplace_back(s, sp.shift_length.at(i));
    if (std::abs(sp.shift_length.at(i)) > std::abs(max_shift)) max_shift = sp.shift_length.at(i);
  }
  const auto room = neroInLaneShiftLimit(data, max_shift > 0.0, 0.0);
  if (!room || std::abs(max_shift) <= room.value()) return std::nullopt;  // the pass stays in the lane
  const auto & vp = planner_data_->parameters;
  constexpr double OBSTACLE_STOP_MARGIN = 5.0;  // obstacle_stop's stop margin on the car
  std::optional<std::pair<std::string, double>> best;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto label = utils::getHighestProbLabel(o.classification);
    const bool vehicle = label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
                         label == ObjectClassification::BUS || label == ObjectClassification::TRAILER ||
                         label == ObjectClassification::MOTORCYCLE;
    if (!vehicle) continue;
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(tw.x, tw.y) >= 0.5) continue;  // standing only
    if (!neroNeverPassed(data, o)) continue;  // only a vehicle the module has judged traffic (never avoided)
    const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
    const lanelet::BasicPoint2d cp{c.x, c.y};
    if (!std::any_of(data.current_lanelets.begin(), data.current_lanelets.end(), [&](const auto & ll) {
          return boost::geometry::within(cp, ll.polygon2d().basicPolygon());
        })) {
      continue;  // not in ego's own lane
    }
    double s_near = 1e9, s_far = -1e9;
    const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    if (std::any_of(data.target_objects.begin(), data.target_objects.end(), [&](const auto & t) {
          return t.is_avoidable && boost::geometry::intersects(t.envelope_poly, poly);
        })) {
      continue;  // the place of a target the module passes (e.g. the vehicle's own low fragment): not a blocker
    }
    for (const auto & q : poly.outer()) {
      const double sq = nero_mu::calcSignedArcLength(
        data.reference_path.points, getEgoPosition(), autoware_utils::create_point(q.x(), q.y(), 0.0));
      s_near = std::min(s_near, sq);
      s_far = std::max(s_far, sq);
    }
    if (s_near < vp.base_link2front || s_near > 60.0) continue;  // already beside ego (passed by now), or far
    // the body out of the lane anywhere from where obstacle_stop stops ego for it to its far end: ego would stand out
    const double from = std::max(0.0, s_near - vp.base_link2front - OBSTACLE_STOP_MARGIN);
    const bool out = std::any_of(plan.begin(), plan.end(), [&](const auto & p) {
      return p.first >= from && p.first <= s_far && std::abs(p.second) > room.value();
    });
    if (!out || (best && best->second <= s_near)) continue;
    nero_lane_latch_ = std::string(o.object_id.uuid.begin(), o.object_id.uuid.end());
    char buf[48];
    std::snprintf(
      buf, sizeof(buf), "vehicle %02x%02x%02x%02x", o.object_id.uuid[0], o.object_id.uuid[1], o.object_id.uuid[2],
      o.object_id.uuid[3]);
    best = std::make_pair(std::string(buf), s_near);
  }
  return best;
}

bool StaticObstacleAvoidanceModule::neroNeverPassed(
  const AvoidancePlanningData & data, const PredictedObject & o) const
{
  // not a target, and judged "not a parked object" (traffic: near a stop line / junction, queued, not parked): the
  // module never avoids it. A stopped vehicle it waits and sees about (ambiguous) may still be passed: not counted.
  if (std::any_of(data.target_objects.begin(), data.target_objects.end(), [&](const auto & t) {
        return t.object.object_id == o.object_id;
      })) {
    return false;
  }
  const auto it = std::find_if(data.other_objects.begin(), data.other_objects.end(), [&](const auto & t) {
    return t.object.object_id == o.object_id && t.info == ObjectInfo::IS_NOT_PARKING_OBJECT;
  });
  // narrowweave (10-26 #7 / #8, 44311): a row of cars parked in the lane is "queued" by the queue rule; only a vehicle
  // that waits for something is traffic (else ego waited behind the parked row for good)
  return it != data.other_objects.end() && neroWaiting(data, *it);
}

std::vector<double> StaticObstacleAvoidanceModule::neroStopsAhead(const AvoidancePlanningData & data) const
{
  std::vector<double> out;
  const auto & ref = data.reference_path.points;
  if (ref.size() < 2) return out;
  const auto add = [&](const double x, const double y) {
    out.push_back(
      nero_mu::calcSignedArcLength(ref, getEgoPosition(), autoware_utils::create_point(x, y, 0.0)));
  };
  for (const auto * lls : {&data.current_lanelets, &data.extend_lanelets}) {
    for (const auto & llt : *lls) {
      if (llt.hasAttribute("turn_direction") && !llt.centerline().empty()) {
        add(llt.centerline().front().x(), llt.centerline().front().y());
      }
      for (const auto & ts : llt.regulatoryElementsAs<lanelet::TrafficSign>()) {
        for (const auto & l : ts->refLines()) {
          if (!l.empty()) add(0.5 * (l.front().x() + l.back().x()), 0.5 * (l.front().y() + l.back().y()));
        }
      }
      for (const auto & rm : llt.regulatoryElementsAs<lanelet::autoware::RoadMarking>()) {
        const auto l = rm->roadMarking();
        if (l.attributeOr(lanelet::AttributeName::Type, "") == std::string("stop_line") && !l.empty()) {
          add(0.5 * (l.front().x() + l.back().x()), 0.5 * (l.front().y() + l.back().y()));
        }
      }
    }
  }
  return out;
}

bool StaticObstacleAvoidanceModule::neroWaiting(const AvoidancePlanningData & data, const ObjectData & od) const
{
  static const double stop_line_m = [] {
    const char * v = std::getenv("NERO_SOA_AMBIGUOUS_STOP_LINE_M");
    return v ? std::atof(v) : 20.0;
  }();
  static const double queue_m = [] {
    const char * v = std::getenv("NERO_SOA_AMBIGUOUS_QUEUE_M");
    return v ? std::atof(v) : 15.0;
  }();
  const auto & ref = data.reference_path.points;
  if (ref.size() < 2 || data.arclength_from_ego.size() != ref.size() || !planner_data_->dynamic_object) return true;
  const auto stops = neroStopsAhead(data);
  // the standing / slow vehicles near ego's lane, each projected once: (s of its centre, half length, speed, id)
  struct Veh
  {
    double s, half, v;
    unique_identifier_msgs::msg::UUID id;
  };
  std::vector<Veh> vehs;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto label = utils::getHighestProbLabel(o.classification);
    if (
      label != ObjectClassification::CAR && label != ObjectClassification::TRUCK &&
      label != ObjectClassification::BUS && label != ObjectClassification::TRAILER &&
      label != ObjectClassification::MOTORCYCLE) {
      continue;
    }
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    const double v = std::hypot(tw.x, tw.y);
    if (v > 2.0) continue;
    const auto & p = o.kinematics.initial_pose_with_covariance.pose.position;
    const size_t seg = nero_mu::findNearestSegmentIndex(ref, p);
    if (std::abs(nero_mu::calcLateralOffset(ref, p, seg)) > 1.5) continue;
    vehs.push_back(
      {data.arclength_from_ego.at(seg) + nero_mu::calcLongitudinalOffsetToSegment(ref, seg, p),
       0.5 * o.shape.dimensions.x, v, o.object_id});
  }
  const auto stop_factor = [&](const unique_identifier_msgs::msg::UUID & id) {  // the module's own distance, if judged
    for (const auto * lst : {&data.target_objects, &data.other_objects}) {
      for (const auto & t : *lst) {
        if (t.object.object_id == id) return t.to_stop_factor_distance;
      }
    }
    return std::numeric_limits<double>::infinity();
  };
  const auto it0 = std::find_if(vehs.begin(), vehs.end(), [&](const auto & q) { return q.id == od.object.object_id; });
  if (it0 == vehs.end()) return true;  // not near ego's lane: as before
  const Veh * cur = &(*it0);
  for (int k = 0; k < 12; ++k) {
    if (k > 0 && cur->v >= 0.5) return true;  // a vehicle ahead in the row moves: a queue in traffic
    const double s_front = cur->s + cur->half;
    if (stop_factor(cur->id) < stop_line_m) return true;
    for (const double l : stops) {
      if (l >= s_front - 1.0 && l - s_front < stop_line_m) return true;  // waiting before a stop line / junction
    }
    const Veh * next = nullptr;  // the next vehicle ahead in ego's lane within the queue gap
    for (const auto & q : vehs) {
      if (q.id == cur->id || q.s <= cur->s || q.s - q.half - s_front > queue_m) continue;
      if (!next || q.s < next->s) next = &q;
    }
    if (!next) return false;  // the head of the row waits for nothing: parked
    cur = next;
  }
  return true;
}

void StaticObstacleAvoidanceModule::neroUpdateLaneLatch(const AvoidancePlanningData & data) const
{
  nero_lane_stop_.reset();
  if (nero_lane_latch_.empty() || !planner_data_->dynamic_object || data.reference_path.points.size() < 2) {
    nero_lane_latch_.clear();
    return;
  }
  const auto & vp = planner_data_->parameters;
  constexpr double OBSTACLE_STOP_MARGIN = 5.0;  // obstacle_stop's stop margin on the car
  for (const auto & o : planner_data_->dynamic_object->objects) {
    if (std::string(o.object_id.uuid.begin(), o.object_id.uuid.end()) != nero_lane_latch_) continue;
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
    const lanelet::BasicPoint2d cp{c.x, c.y};
    const bool in_lane = std::any_of(data.current_lanelets.begin(), data.current_lanelets.end(), [&](const auto & ll) {
      return boost::geometry::within(cp, ll.polygon2d().basicPolygon());
    });
    double s_near = 1e9;
    const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    for (const auto & q : poly.outer()) {
      s_near = std::min(
        s_near, nero_mu::calcSignedArcLength(
                  data.reference_path.points, getEgoPosition(), autoware_utils::create_point(q.x(), q.y(), 0.0)));
    }
    if (std::hypot(tw.x, tw.y) < 0.5 && in_lane && s_near >= vp.base_link2front && neroNeverPassed(data, o)) {
      nero_lane_stop_ = std::max(0.0, s_near - vp.base_link2front - OBSTACLE_STOP_MARGIN);
      return;
    }
    break;
  }
  nero_lane_latch_.clear();  // gone, moving, out of the lane or beside ego: released
}

std::optional<double> StaticObstacleAvoidanceModule::neroPassSightNeeded(const AvoidancePlanningData & data) const
{
  // only before the body leaves the lane, while the planned path (the candidate: also while waiting) leaves it
  const auto & sp = data.candidate_path.path.points.empty() ? helper_->getPreviousSplineShiftPath() : data.candidate_path;
  if (sp.path.points.empty() || sp.shift_length.size() != sp.path.points.size()) return std::nullopt;
  const auto idx = planner_data_->findEgoIndex(sp.path.points);
  double s = 0.0, max_shift = 0.0;
  size_t i_max = idx;
  for (size_t i = idx; i < sp.path.points.size() && s < 60.0; ++i) {
    if (i > idx) s += autoware_utils::calc_distance2d(sp.path.points.at(i - 1), sp.path.points.at(i));
    if (std::abs(sp.shift_length.at(i)) > std::abs(max_shift)) {
      max_shift = sp.shift_length.at(i);
      i_max = i;
    }
  }
  const auto room = neroInLaneShiftLimit(data, max_shift > 0.0, 0.0);
  if (!room || std::abs(max_shift) <= room.value() || std::abs(helper_->getEgoShift()) > room.value()) {
    return std::nullopt;
  }
  double s_back = -1.0;
  for (size_t i = i_max; i < sp.path.points.size(); ++i) {
    if (std::abs(sp.shift_length.at(i)) <= room.value()) {
      s_back = nero_mu::calcSignedArcLength(sp.path.points, idx, i);
      break;
    }
  }
  if (s_back < 0.0) {
    // the return is not planned yet (it is approved half-way through the shift): the rear clears the farthest target
    // that needs the shift (+ its longitudinal margin), then the return at the nominal distance
    const auto & vp = planner_data_->parameters;
    double clear = -1.0;
    for (const auto & o : data.target_objects) {
      if (!o.avoid_required) continue;
      const auto poly =
        autoware_utils::to_polygon2d(o.object.kinematics.initial_pose_with_covariance.pose, o.object.shape);
      for (const auto & q : poly.outer()) {
        clear = std::max(
          clear, nero_mu::calcSignedArcLength(
                   data.reference_path.points, getEgoPosition(), autoware_utils::create_point(q.x(), q.y(), 0.0)) +
                   vp.base_link2rear + 1.0);
      }
    }
    if (clear < 0.0) return std::numeric_limits<double>::infinity();
    s_back = clear + helper_->getNominalAvoidanceDistance(std::abs(max_shift) - room.value());
  }
  // time to get there: ego's speed, +0.5 m/s2 (the module's max_acceleration) up to 4.17 m/s
  const double v0 = std::max(getEgoSpeed(), 0.3), a = 0.5, vmax = std::max(v0, 4.17);
  const double s_acc = (vmax * vmax - v0 * v0) / (2.0 * a);
  const double t_back = s_back <= s_acc ? (std::sqrt(v0 * v0 + 2.0 * a * s_back) - v0) / a
                                        : (vmax - v0) / a + (s_back - s_acc) / vmax;
  // the unseen car's centre R m ahead of ego's front: its front must still be 2 m short of where ego's front is then
  return s_back + nero_ovl::env().sight_v * t_back + 2.3 + 2.0;
}

void StaticObstacleAvoidanceModule::neroFreezeShift(
  const AvoidancePlanningData & data, const double target_shift, const double ease_distance,
  const double return_start, const double return_length, const double return_to)
{
  // port of the RC1 study's freezeShift (rc1-cancel-during-shift): drop every registered line, make the shift at ego
  // the base offset, and ease from it to target_shift over ease_distance
  const auto & points = data.reference_path.points;
  const auto ego_idx = data.ego_closest_path_index;
  if (ego_idx + 2 >= points.size()) {
    return;
  }
  const auto ego_shift = helper_->getEgoShift();
  const auto end_idx =
    utils::static_obstacle_avoidance::findPathIndexFromArclength(data.arclength_from_ego, ease_distance);
  {
    ShiftLine passed;
    passed.start = points.at(ego_idx > 0 ? ego_idx - 1 : 0).point.pose;
    passed.end = points.at(ego_idx).point.pose;
    passed.start_shift_length = ego_shift;
    passed.end_shift_length = ego_shift;
    path_shifter_.setShiftLines(ShiftLineArray{passed});
    path_shifter_.removeBehindShiftLineAndSetBaseOffset(ego_idx);
  }
  ShiftLineArray lines;
  if (std::abs(target_shift - ego_shift) > 1.0e-2 && end_idx > ego_idx + 1) {
    ShiftLine line;
    line.start = points.at(ego_idx).point.pose;
    line.end = points.at(end_idx).point.pose;
    line.start_shift_length = ego_shift;
    line.end_shift_length = target_shift;
    lines.push_back(line);
  }
  if (return_start >= 0.0 && return_length > 0.0 && std::abs(target_shift - return_to) > 1.0e-2) {
    const auto start_idx = std::max(
      ego_idx, utils::static_obstacle_avoidance::findPathIndexFromArclength(data.arclength_from_ego, return_start));
    const auto back_idx = utils::static_obstacle_avoidance::findPathIndexFromArclength(
      data.arclength_from_ego, return_start + return_length);
    if (back_idx > start_idx + 1) {
      ShiftLine back;
      back.start = points.at(start_idx).point.pose;
      back.end = points.at(back_idx).point.pose;
      back.start_shift_length = target_shift;
      back.end_shift_length = return_to;
      lines.push_back(back);
    }
  }
  path_shifter_.setShiftLines(lines);
  generator_.reset();
}

// ---- NERO_SOA_SIDE_LANE (soa-2; namespace nero_side above) ----
bool StaticObstacleAvoidanceModule::neroPlanLeavesLane(const ShiftedPath & shifted_path, const bool update) const
{
  // the planned body leaves ego's lanes somewhere ahead: the vehicle footprint at every shifted path point (with its yaw)
  // against the current lanes' polygon (the narrowest place counts, not the width at ego); `update` (isSafePath, once a
  // cycle) keeps a plan "out" until its largest shift is 0.1 m inside the in-lane limit at ego (hysteresis at the line)
  const auto & pts = shifted_path.path.points;
  if (pts.empty() || shifted_path.shift_length.size() != pts.size()) return false;
  const auto ego_idx = planner_data_->findEgoIndex(pts);
  double max_l = 0.0, max_r = 0.0;
  for (size_t i = ego_idx; i < pts.size(); ++i) {
    max_l = std::max(max_l, shifted_path.shift_length.at(i));
    max_r = std::max(max_r, -shifted_path.shift_length.at(i));
  }
  bool out = false;
  const double th = parameters_->lateral_execution_threshold;
  if ((max_l > th || max_r > th) && !avoid_data_.current_lanelets.empty()) {
    // the combined polygon of the current lanes, rebuilt only when the lane set changes (map geometry is fixed: same ids =
    // the same polygon; the rebuild cost several ms a cycle at junctions with many lanelets)
    std::vector<lanelet::Id> ids;
    ids.reserve(avoid_data_.current_lanelets.size());
    for (const auto & ll : avoid_data_.current_lanelets) ids.push_back(ll.id());
    if (ids != nero_side_poly_ids_) {
      nero_side_poly_ = lanelet::utils::combineLaneletsShape(avoid_data_.current_lanelets).polygon2d().basicPolygon();
      nero_side_poly_ids_ = ids;
    }
    const auto & lane_polygon = nero_side_poly_;
    // NERO_SOA_SIDE_FAST (sideperf_1117, nero_side_fast.hpp): the same answer per point from a band index of the polygon
    const int nero_sf = nero_side_fast::mode();
    const auto nero_ix = nero_sf > 0 ? nero_side_fast::index(lane_polygon, nero_side_poly_ids_) : nullptr;
    if (nero_sf > 0) nero_side_fast::maybe_print();
    for (size_t i = ego_idx; i < pts.size() && !out; ++i) {
      if (std::abs(shifted_path.shift_length.at(i)) <= th) continue;
      if (!nero_ix) {
        out = !utils::isEgoWithinOriginalLane(
          lane_polygon, pts.at(i).point.pose, planner_data_->parameters, 0.0);
        continue;
      }
      const bool fast_in =
        nero_side_fast::within_lane(*nero_ix, lane_polygon, pts.at(i).point.pose, planner_data_->parameters);
      out = !fast_in;
      if (nero_sf == 2) {
        const bool ref_in = utils::isEgoWithinOriginalLane(
          lane_polygon, pts.at(i).point.pose, planner_data_->parameters, 0.0);
        if (ref_in != fast_in) {
          nero_side_fast::stats().mismatch++;
          RCLCPP_WARN(
            getLogger(), "[NERO_SOA_SIDE_FAST] mismatch at (%.3f, %.3f): fast %d original %d",
            pts.at(i).point.pose.position.x, pts.at(i).point.pose.position.y, fast_in, ref_in);
        }
        out = !ref_in;
      }
    }
  }
  if (update) {
    const auto lim_l = neroInLaneShiftLimit(avoid_data_, true, 0.0);
    const auto lim_r = neroInLaneShiftLimit(avoid_data_, false, 0.0);
    if (
      !out && nero_side_plan_out_ && lim_l && lim_r &&
      (max_l > lim_l.value() - 0.1 || max_r > lim_r.value() - 0.1)) {
      out = true;
    }
    nero_side_plan_out_ = out;
  }
  return out;
}

const utils::path_safety_checker::RSSparams & StaticObstacleAvoidanceModule::neroSideRss(
  const utils::path_safety_checker::ExtendedPredictedObject & object, const bool plan_out, int & kind) const
{
  kind = 0;
  const auto & stock = parameters_->rss_params;
  const auto & c = nero_side::cfg();
  if (!c.on) return stock;
  const double v = std::hypot(object.initial_twist.linear.x, object.initial_twist.linear.y);
  const auto & op = parameters_->object_parameters.at(object.classification.label);
  if (v <= op.moving_speed_threshold) return stock;  // standing / slow: stock
  if (utils::path_safety_checker::isTargetObjectOncoming(getEgoPose(), object.initial_pose)) return stock;
  // entirely ahead of ego's front (a car ego follows or moves in behind): stock
  const auto poly = autoware_utils::to_polygon2d(object.initial_pose, object.shape);
  const auto front = autoware_utils::calc_offset_pose(
    getEgoPose(), planner_data_->parameters.vehicle_info.max_longitudinal_offset_m, 0.0, 0.0);
  bool all_ahead = true;
  for (const auto & q : poly.outer()) {
    if (autoware_utils::calc_longitudinal_deviation(front, autoware_utils::create_point(q.x(), q.y(), 0.0)) <= 0.0) {
      all_ahead = false;
      break;
    }
  }
  if (all_ahead) return stock;
  if (plan_out) {  // A
    if (!nero_rss_out_) {
      nero_rss_out_ = stock;
      nero_rss_out_->lateral_distance_max_threshold = std::max(stock.lateral_distance_max_threshold, c.x_out);
    }
    kind = 1;
    return nero_rss_out_.value();
  }
  // B: motor vehicles only (people / bicycles / UNKNOWN keep the car's check)
  const auto label = object.classification.label;
  const bool motor = label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
                     label == ObjectClassification::BUS || label == ObjectClassification::TRAILER ||
                     label == ObjectClassification::MOTORCYCLE;
  if (c.in_lane && motor) {
    if (!nero_rss_in_) {
      // no RSS reaction / braking distance (ego cuts in front of nobody), but the box still reaches 3.0 m + 0.5 s of its
      // speed ahead along its heading: the check samples every 0.5 s, a fast car must not step over ego between samples
      auto r = stock;
      r.rear_vehicle_reaction_time = 0.0;
      r.rear_vehicle_safety_time_margin = 0.0;
      r.rear_vehicle_deceleration = -1.0e6;
      r.longitudinal_distance_min_threshold = std::max(stock.longitudinal_distance_min_threshold, 3.0);
      r.longitudinal_velocity_delta_time = std::max(stock.longitudinal_velocity_delta_time, 0.5);
      nero_rss_in_ = r;
    }
    kind = 2;
    return nero_rss_in_.value();
  }
  return stock;
}

double StaticObstacleAvoidanceModule::neroSideNeedHard(const AvoidancePlanningData & data, const bool left) const
{
  // per target not yet passed: the signed shift that keeps its class HARD margin (keepsHardMargin's formula), remembered
  // t_hard s; returns the largest toward `left` (left > 0) over the targets and their last t_hard s
  const auto & c = nero_side::cfg();
  const double now = clock_->now().seconds();
  const double w = planner_data_->parameters.vehicle_width;
  std::lock_guard<std::mutex> lk(nero_side::g_mtx);
  auto & H = nero_side::g_need[this];
  for (const auto & o : data.target_objects) {
    if (o.overhang_points.empty() || o.longitudinal + o.length < 0.0) continue;
    const auto & op = parameters_->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
    const double hard = o.is_parked ? op.lateral_hard_margin_for_parked_vehicle : op.lateral_hard_margin;
    const double n = utils::static_obstacle_avoidance::calcShiftLength(
      utils::static_obstacle_avoidance::isOnRight(o), o.overhang_points.front().first, 0.5 * w + hard);
    auto & q = H[to_hex_string(o.object.object_id)];
    if (q.empty() || now - q.back().first > 1.0e-3) q.emplace_back(now, n);
  }
  double need = 0.0;
  for (auto it = H.begin(); it != H.end();) {
    auto & q = it->second;
    while (!q.empty() && now - q.front().first > c.t_hard) q.pop_front();
    if (q.empty()) {
      it = H.erase(it);
      continue;
    }
    for (const auto & tn : q) need = std::max(need, left ? tn.second : -tn.second);
    ++it;
  }
  return need;
}

bool StaticObstacleAvoidanceModule::neroSidePause(AvoidancePlanningData & data) const
{
  const auto & c = nero_side::cfg();
  if (!c.on || !c.pause) return false;
  if (nero_paused_ && !nero_side_pause_) return false;  // overtake v6's pause owns the path
  const double now = clock_->now().seconds();
  const double front = planner_data_->parameters.base_link2front;
  const double v = getEgoSpeed();
  const auto set_stop = [&](const double room) {
    // the stop before the target (its near end - front - 1.0 m): at the module's own stop line for it when that is
    // reachable at <= 1.5 m/s2 (room to shift from standstill), else the nearest point a 1.0 m/s2 stop reaches; never if
    // it needs > 2.5 m/s2 (overtake v6's STOP_DECEL; then stock)
    const double d_max = room - front - nero_ovl::BESIDE_MARGIN;
    const double line = data.stop_target_object && data.to_stop_line < 1e6 ? data.to_stop_line : -1.0;
    const auto dd = neroSideStopDistance(line, d_max);
    if (!dd) return false;
    const double d = dd.value();
    const auto idx = utils::static_obstacle_avoidance::findPathIndexFromArclength(data.arclength_from_ego, d);
    if (idx >= data.reference_path.points.size()) return false;
    nero_side_stop_ = data.reference_path.points.at(idx).point.pose.position;
    return true;
  };

  if (nero_side_pause_) {
    if (!nero_paused_) {  // ended elsewhere (a module reset)
      nero_side_pause_ = false;
      nero_side_stop_.reset();
      return false;
    }
    const auto td = neroPauseTargetDistance(data);
    if (!td) {  // a target can drop out for a cycle (a CAR row of a container): end only after 1 s without one
      if (nero_side_notgt_since_ < 0.0) nero_side_notgt_since_ = now;
      if (now - nero_side_notgt_since_ < 1.0) return true;
      RCLCPP_WARN(getLogger(), "[NERO_SOA_SIDE] pause ends: no target ahead for 1 s");
      nero_paused_ = false;
    nero_pause_pass_ = false;
      nero_side_pause_ = false;
      nero_side_stop_.reset();
      return false;
    }
    nero_side_notgt_since_ = -1.0;
    // pass / stop re-decided each cycle (the hard need is a max over t_hard s: a label change takes t_hard to lower it)
    const bool left = nero_pause_shift_ > 0.0;
    const double need = neroSideNeedHard(data, left);
    // pass while the hold keeps the hard margin; a stop only once the need exceeds the hold by 5 cm (no 1 cm knife edge)
    const bool pass_now = nero_side_pass_ ? std::abs(nero_pause_shift_) >= need - 0.05 : std::abs(nero_pause_shift_) >= need - 1.0e-3;
    if (pass_now && !nero_side_pass_) {
      nero_side_pass_ = true;
      nero_side_stop_.reset();
      RCLCPP_WARN(
        getLogger(), "[NERO_SOA_SIDE] the hold %.2f m now keeps every target's hard margin (need %.2f): pass at it",
        nero_pause_shift_, need);
    } else if (!pass_now && nero_side_pass_) {
      if (set_stop(td.value())) {
        nero_side_pass_ = false;
        RCLCPP_WARN(
          getLogger(), "[NERO_SOA_SIDE] the hold %.2f m no longer keeps the hard margin (need %.2f): stop before the target",
          nero_pause_shift_, need);
      } else {
        RCLCPP_WARN_THROTTLE(
          getLogger(), *clock_, 500,
          "[NERO_SOA_SIDE] the hold %.2f m no longer keeps the hard margin (need %.2f) but no stop <= %.1f m/s2 fits "
          "before the target (%.1f m, v %.2f): passing at the hold",
          nero_pause_shift_, need, nero_ovl::STOP_DECEL, td.value(), v);
      }
    }
    // the pause ends after 1 s in which no car behind / alongside made the plan unsafe: an out-of-lane candidate must be
    // safe on those cycles, an in-lane one (the target reads e.g. BICYCLE now) needs nothing more (B judges it once the
    // module has the path back); the plan may flick between the two from cycle to cycle (label rows)
    const bool free_now = !nero_side_unsafe_ && !nero_onc_ && nero_corridor_blocker_.empty() && (!nero_side_plan_out_ || data.safe);
    if (!free_now) {
      nero_side_clear_since_ = -1.0;
      if (c.debug >= 1) {
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 1000, "[NERO_SOA_SIDE] paused: hold %.2f m, %s, target %.1f m, need %.2f, %s",
          nero_pause_shift_, nero_side_pass_ ? "pass at the hold" : "stop before it", td.value(), need,
          nero_side_unsafe_ ? nero_side_who_.c_str() : (nero_onc_ ? "oncoming" : (!nero_corridor_blocker_.empty() ? "corridor" : "out-of-lane plan not safe yet")));
      }
      return true;
    }
    if (nero_side_clear_since_ < 0.0) nero_side_clear_since_ = now;
    if (now - nero_side_clear_since_ < nero_ovl::RESUME_SAFE_S) return true;
    RCLCPP_WARN(
      getLogger(), "[NERO_SOA_SIDE] no car behind / alongside makes the plan unsafe for %.1f s (plan %s): the pause ends (ego shift %.2f, v %.2f)",
      nero_ovl::RESUME_SAFE_S, nero_side_plan_out_ ? "out of the lane" : "in the lane", helper_->getEgoShift(), v);
    nero_paused_ = false;
    nero_pause_pass_ = false;
    nero_side_pause_ = false;
    nero_side_stop_.reset();
    return false;
  }

  // trigger
  if (!nero_side_unsafe_ || !helper_->isShifted() || nero_cgw_active_) return false;
  const auto td = neroPauseTargetDistance(data);
  if (!td) return false;
  // the shift the plan is heading for (largest in the next 50 m of this cycle's candidate path)
  double desired = 0.0;
  {
    const auto & sp = data.candidate_path;
    if (!sp.path.points.empty() && sp.shift_length.size() == sp.path.points.size()) {
      const auto idx = planner_data_->findEgoIndex(sp.path.points);
      double s = 0.0;
      for (size_t i = idx; i < sp.path.points.size() && s < 50.0; ++i) {
        if (i > idx) s += autoware_utils::calc_distance2d(sp.path.points.at(i - 1), sp.path.points.at(i));
        if (std::abs(sp.shift_length.at(i)) > std::abs(desired)) desired = sp.shift_length.at(i);
      }
    }
  }
  if (std::abs(desired) < 0.1) return false;
  const double sign = desired > 0.0 ? 1.0 : -1.0;
  const bool left = desired > 0.0;
  const auto lim0 = neroInLaneShiftLimit(data, left, 0.0);
  if (!lim0 || !nero_side_plan_out_) return false;  // the plan stays in the lane: B's business
  const double actual = sign * nero_mu::calcLateralOffset(data.reference_path.points, getEgoPosition());
  // ego's front corner on that side with its yaw against the lane (a robot turning out reaches the line with the corner)
  const auto & rp = data.reference_path.points.at(data.ego_closest_path_index).point.pose;
  const double dyaw = autoware_utils::normalize_radian(tf2::getYaw(getEgoPose().orientation) - tf2::getYaw(rp.orientation));
  const double corner = actual + std::abs(std::sin(dyaw)) * front - (1.0 - std::cos(dyaw)) * 0.5 * planner_data_->parameters.vehicle_width;
  if (!(corner < lim0.value())) return false;  // the body is already over the line: stock
  const double room = td.value();
  const double pm = nero_ovl::env().pause_margin >= 0.0 ? nero_ovl::env().pause_margin : 0.5;
  const double need = neroSideNeedHard(data, left);
  std::optional<double> hold;
  double target = 0.0, ease = nero_ovl::MIN_EASE_DISTANCE;
  bool pass = false;
  for (const double margin : {pm, std::min(pm, 0.1)}) {
    const auto h = neroInLaneShiftLimit(data, left, margin);
    if (!h) return false;
    const double lim = std::min(h.value(), sign * desired);
    pass = lim >= need - 1.0e-3;
    // passing: move to the hold; stopping anyway: no further out than now (+0.05), back to the hold if beyond it
    const double tg = pass ? lim : (actual < lim ? std::min(actual + 0.05, lim) : lim);
    ease = std::max(
      nero_ovl::MIN_EASE_DISTANCE, autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                     std::abs(tg - actual), helper_->getLateralMaxJerkLimit(), std::max(v, 1.0)));
    if (room >= ease + front + nero_ovl::BESIDE_MARGIN) {
      hold = h;
      target = tg;
      break;
    }
  }
  if (!hold) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 500, "[NERO_SOA_SIDE] %s unsafe for the move out, but no hold fits before the target (%.1f m): stock",
      nero_side_who_.c_str(), room);
    return false;
  }
  // NERO_SOA_INLANE_HARD (soacrawl 2026-12-03, QUEUE OUTLINESTUCK-1202): a target capped at its hard margin with the body 0.0-0.1 m
  // inside the lane line (NERO_SOA_INLANE_HARD / NERO_SOA_INLANE_HOLD's held cap) never passes at the holds above (0.5 / 0.1 m off the
  // line), so a car behind in the next lane stopped the robot before it, and with cars coming the stop lasted to the end (sim
  // 1203-172927, S5's 5823: plan 1.20 after a cap back, hold 0.30, hard need 1.16, in-lane limit at ego 1.21). With the switch,
  // when no hold above keeps the hard margin, a hold at the hard need (+ <= 0.05 m, never past the lane line at ego) is tried: the
  // body stays inside its lane (an in-lane pass, as B judges in-lane plans; the field passed 5823 this way at 3.2-3.8 km/h with
  // cars beside), obstacle_slow_down slows it by its table. Nothing else changes: same trigger, same room / jerk test, the stop
  // before the target when even this does not keep the hard margin or fit. Unset = the car.
  static const bool nero_hold_at_need = [] {
    const char * v = std::getenv("NERO_SOA_INLANE_HARD");
    return v != nullptr && *v != '\0';
  }();
  if (!pass && nero_hold_at_need) {
    const auto h0 = neroInLaneShiftLimit(data, left, 0.0);
    if (h0 && std::min(h0.value(), sign * desired) >= need - 1.0e-3) {
      const double tg = std::max(need, std::min({h0.value(), sign * desired, need + 0.05}));
      const double e = std::max(
        nero_ovl::MIN_EASE_DISTANCE, autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                       std::abs(tg - actual), helper_->getLateralMaxJerkLimit(), std::max(v, 1.0)));
      if (room >= e + front + nero_ovl::BESIDE_MARGIN) {
        RCLCPP_WARN(
          getLogger(),
          "[NERO_SOA_INLANE_HARD] %s unsafe for the move out: no hold 0.1+ m off the line keeps the hard margin (hold "
          "limit %.2f, need %.2f): pass in the lane at %.2f m (in-lane limit at ego %.2f, within %.1f m)",
          nero_side_who_.c_str(), hold.value(), need, tg, h0.value(), e);
        hold = h0;
        target = tg;
        ease = e;
        pass = true;
      }
    }
  }
  if (!pass && !set_stop(room)) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 500,
      "[NERO_SOA_SIDE] %s unsafe for the move out; the hold %.2f m does not keep the hard margin (need %.2f) and no stop <= "
      "%.1f m/s2 fits before the target (%.1f m, v %.2f): stock",
      nero_side_who_.c_str(), target, need, nero_ovl::STOP_DECEL, room, v);
    return false;
  }
  nero_pause_shift_ = sign * target;
  nero_pause_ease_ = ease;
  nero_pause_desired_ = desired;
  nero_pause_start_ = true;
  nero_paused_ = true;
  nero_pause_clear_since_ = -1.0;
  nero_side_pause_ = true;
  nero_side_pass_ = pass;
  nero_side_clear_since_ = -1.0;
  nero_side_notgt_since_ = -1.0;
  nero_side_inlane_since_ = -1.0;
  if (pass) nero_side_stop_.reset();
  RCLCPP_WARN(
    getLogger(),
    "[NERO_SOA_SIDE] %s unsafe for the move out (plan %.2f m, ego %.2f m, corner %.2f m < line %.2f, v %.2f): hold %.2f m "
    "within %.1f m; hard need %.2f -> %s (target %.1f m ahead%s)",
    nero_side_who_.c_str(), desired, sign * actual, corner, lim0.value(), v, nero_pause_shift_, ease, need,
    pass ? "pass at the hold" : "stop before the target", room,
    pass ? "" : (", stop " + std::to_string(nero_mu::calcSignedArcLength(
                                 data.reference_path.points, getEgoPosition(), nero_side_stop_.value())).substr(0, 5) +
                 " m")
                  .c_str());
  return true;
}

std::optional<double> StaticObstacleAvoidanceModule::neroSideStopDistance(const double line, const double d_max) const
{
  // the earliest point a stop within the module's hard constraints reaches from ego's current speed AND acceleration
  // (max_deceleration / max_jerk: -1.5 m/s2, 1.0 m/s3; a robot still accelerating needs more room than v^2 / 2a), no
  // nearer than the module's own stop line (room to shift from standstill) or, without one, a nominal stop (-1.0 m/s2,
  // 0.5 m/s3); never past d_max; if only a firm stop (overtake v6's 2.5 m/s2, 2.5 m/s3) fits, at d_max; else none
  if (d_max <= 0.0) return std::nullopt;
  const double d_hard = helper_->getFeasibleDecelDistance(0.0, true);
  if (d_hard <= d_max) {
    const double base = line > 0.0 ? line : helper_->getFeasibleDecelDistance(0.0, false);
    return std::clamp(base, d_hard, d_max);
  }
  const auto firm = autoware::motion_utils::calcDecelDistWithJerkAndAccConstraints(
    getEgoSpeed(), 0.0, planner_data_->self_acceleration->accel.accel.linear.x, -nero_ovl::STOP_DECEL,
    nero_ovl::STOP_DECEL, -nero_ovl::STOP_DECEL);
  if (firm && firm.value() <= d_max) return d_max;
  return std::nullopt;
}

namespace
{
// NERO_SOA_SIDE_RELEASE=<s> (mainlane-20 2026-11-16, the 15 Nov B3 fork pole replayed with the drive's timing: soa2_1116's side wait
// latched before the island pole 5bfc because a car 27 m behind made the out-of-lane pass unsafe; the pole then turned
// SAME_DIRECTION_SHIFT (it needs no shift: the robot passes it where it is), so no shift ever started and the wait never ended:
// the robot stood for good, sim 1116-134005 / -134317). The latch also ends once its target has needed no shift for <s> seconds
// without a break (one flicker cannot end it; a target that needs a shift again resets the clock, and a car behind re-arms the
// latch as before). obstacle_stop stays the safety for a real intrusion. Unset / <= 0 = soa2_1116 as delivered.
double nero_side_release_s()
{
  static const double v = [] {
    const char * e = std::getenv("NERO_SOA_SIDE_RELEASE");
    const double s = (e != nullptr && *e != '\0') ? std::atof(e) : 0.0;
    if (s > 0.0) {
      RCLCPP_INFO(
        rclcpp::get_logger("static_obstacle_avoidance"),
        "[NERO_SOA_SIDE] release on: the side wait also ends after its target needs no shift (SAME_DIRECTION_SHIFT) for %.1f s", s);
    }
    return s;
  }();
  return v;
}
}  // namespace

void StaticObstacleAvoidanceModule::neroSideWaitUpdate(const AvoidancePlanningData & data) const
{
  const double now = clock_->now().seconds();
  if (nero_side_wait_id_.empty()) {
    // latch: this cycle yields (not yet moving sideways) because a car behind / alongside makes the out-of-lane pass unsafe
    if (data.yield_required && nero_side_unsafe_ && data.stop_target_object) {
      nero_side_wait_id_ = to_hex_string(data.stop_target_object->object.object_id);
      nero_side_wait_since_ = now;
      nero_side_wait_log_ = now;
      nero_side_noshift_since_ = -1.0;
      RCLCPP_WARN(
        getLogger(),
        "[NERO_SOA_SIDE] wait before %s: its pass is unsafe for %s %s (stop line %.1f m, v %.2f); kept until ego "
        "has started its shift or passed it",
        nero_side_wait_id_.substr(0, 4).c_str(), nero_side_who_.c_str(),
        nero_side_plan_out_ ? "(out of the lane)" : "(in the lane)", data.to_stop_line, getEgoSpeed());
    }
    return;
  }
  const ObjectData * t = nullptr;
  for (const auto & o : data.target_objects) {
    if (to_hex_string(o.object.object_id) == nero_side_wait_id_) {
      t = &o;
      break;
    }
  }
  const char * why = nullptr;
  if (t == nullptr) {
    why = "no longer a target";
  } else if (t->longitudinal <= 0.0) {
    why = "ego is beside it";
  } else if (helper_->isShifted() && !path_shifter_.getShiftLines().empty()) {
    why = "ego has started its shift";
  } else if (nero_paused_) {
    why = "a pause owns the path";
  }
  // NERO_SOA_SIDE_RELEASE: a latched target that needs no shift any more (continuously, <s> seconds)
  if (why == nullptr && t != nullptr && nero_side_release_s() > 0.0) {
    if (t->info == ObjectInfo::SAME_DIRECTION_SHIFT) {
      if (nero_side_noshift_since_ < 0.0) nero_side_noshift_since_ = now;
      if (now - nero_side_noshift_since_ >= nero_side_release_s()) {
        why = "it needs no shift any more (SAME_DIRECTION_SHIFT, NERO_SOA_SIDE_RELEASE)";
      }
    } else {
      nero_side_noshift_since_ = -1.0;
    }
  }
  if (why != nullptr) {
    nero_side_noshift_since_ = -1.0;
    RCLCPP_WARN(
      getLogger(), "[NERO_SOA_SIDE] wait before %s ends after %.1f s: %s (v %.2f, ego shift %.2f)",
      nero_side_wait_id_.substr(0, 4).c_str(), now - nero_side_wait_since_, why, getEgoSpeed(), helper_->getEgoShift());
    nero_side_wait_id_.clear();
    nero_side_wait_since_ = -1.0;
  } else if (now - nero_side_wait_log_ > 5.0) {
    nero_side_wait_log_ = now;
    RCLCPP_WARN(
      getLogger(), "[NERO_SOA_SIDE] still waiting before %s (%.0f s; %s)", nero_side_wait_id_.substr(0, 4).c_str(),
      now - nero_side_wait_since_, nero_side_unsafe_ ? nero_side_who_.c_str() : magic_enum::enum_name(t->info).data());
  }
}

bool StaticObstacleAvoidanceModule::neroInsertSideWait(
  const AvoidancePlanningData & data, ShiftedPath & shifted_path) const
{
  // a stop before the latched target's near end (front + 1.0 m): at the module's own stop line when that is reachable at
  // <= 1.5 m/s2, else where a 1.0 m/s2 stop ends; never if it needs > 2.5 m/s2 (then nothing here). Suspended while an
  // approved line is registered and safe (ego must move forward to move sideways); back the cycle that line is lost.
  if (data.safe && !data.yield_required && !path_shifter_.getShiftLines().empty()) return false;
  const ObjectData * t = nullptr;
  for (const auto & o : data.target_objects) {
    if (to_hex_string(o.object.object_id) == nero_side_wait_id_) {
      t = &o;
      break;
    }
  }
  if (t == nullptr) return false;
  const double v = getEgoSpeed();
  const double d_max = t->longitudinal - planner_data_->parameters.base_link2front - nero_ovl::BESIDE_MARGIN;
  const bool same = data.stop_target_object && to_hex_string(data.stop_target_object->object.object_id) == nero_side_wait_id_;
  double line = same && data.to_stop_line < 1e6 ? data.to_stop_line : -1.0;
  // NERO_SOA_SIDE_FIT=<v release m/s>[,<debug>] (mainpass 2026-12-14, row M2, capture #11 16:56:53-16:57:10): the module's stop line
  // (calcDistanceToStopLine) leaves room for the sharpest shift at the map's lowest speed (max lateral jerk, the shortest prepare). The
  // side wait for a car pacing alongside held the robot at that line while it crept up to it (21.8 -> 1.4 m in 12 s); when the car
  // cleared, the robot sped up to 2.4 m/s before the shift was approved, the shift no longer fitted (INSUFFICIENT_LONGITUDINAL_
  // DISTANCE, its near end 5.3 m), it stood beside the row and the next fast car (7.8 m/s) kept it there -> takeover. Here the side
  // wait's stop is no nearer the target than where a shift begun at <v release> (prepare at that speed + the nominal-jerk shift at
  // that speed + the class's front margin + stop_buffer) still fits: the robot waits a little farther back and can move out at a
  // normal pace once the side is clear. Reached within the same hard constraints as before (neroSideStopDistance clamps a nearer
  // stop to where those constraints end: never a harder stop). Unset = the car.
  {
    static const std::pair<double, int> fit = [] {
      const char * e = std::getenv("NERO_SOA_SIDE_FIT");
      double vr = 0.0;
      int dbg = 1;
      if (e != nullptr && *e != '\0') std::sscanf(e, "%lf,%d", &vr, &dbg);
      if (vr > 0.0) {
        RCLCPP_INFO(
          rclcpp::get_logger("static_obstacle_avoidance"),
          "[NERO_SOA_SIDE_FIT] on: the side wait's stop is no nearer its target than a shift begun at %.2f m/s needs", vr);
      }
      return std::make_pair(vr, dbg);
    }();
    if (fit.first > 0.0) {
      const auto & p = parameters_;
      const auto object_type = utils::getHighestProbLabel(t->object.classification);
      const auto & op = p->object_parameters.at(object_type);
      const double hard = t->is_parked ? op.lateral_hard_margin_for_parked_vehicle : op.lateral_hard_margin;
      const double margin = hard * t->distance_factor + op.lateral_soft_margin + 0.5 * planner_data_->parameters.vehicle_width;
      const double shift =
        std::abs(helper_->getShiftLength(*t, utils::static_obstacle_avoidance::isOnRight(*t), margin));
      const double vr = fit.first;
      const double jerk = p->lateral_min_jerk_map.at(helper_->getConstraintsMapIndex(vr, p->velocity_map));
      const double d_shift = autoware::motion_utils::calc_longitudinal_dist_from_jerk(shift, jerk, vr);
      const double need = helper_->getNominalPrepareDistance(vr) + d_shift + helper_->getFrontConstantDistance(*t) + p->stop_buffer;
      // no nearer than a nominal stop (-1.0 m/s2, 0.5 m/s3) reaches from the robot's speed: never a firmer stop than before
      const double d_fit = std::max(t->longitudinal - need, helper_->getFeasibleDecelDistance(0.0, false));
      const double line0 = line;
      if (d_fit > 0.0 && (line <= 0.0 || d_fit < line)) line = d_fit;
      if (fit.second >= 1) {
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 1000,
          "[NERO_SOA_SIDE_FIT] wait before %s: a shift of %.2f m begun at %.2f m/s needs %.1f m (prepare + %.1f m shift + margin) before "
          "its near end %.1f m -> stop line %.1f m (the module's %.1f m)",
          nero_side_wait_id_.substr(0, 4).c_str(), shift, vr, need, d_shift, t->longitudinal, line, line0);
      }
    }
  }
  const auto dd = neroSideStopDistance(line, d_max);
  if (!dd) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000, "[NERO_SOA_SIDE] wait before %s: no stop <= %.1f m/s2 fits (%.1f m, v %.2f)",
      nero_side_wait_id_.substr(0, 4).c_str(), nero_ovl::STOP_DECEL, d_max, v);
    return false;
  }
  const double d = dd.value();
  utils::static_obstacle_avoidance::insertDecelPoint(getEgoPosition(), std::max(d, 0.0), 0.0, shifted_path.path, stop_pose_);
  if (nero_side::cfg().debug >= 1) {
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 1000, "[NERO_SOA_SIDE] wait before %s: stop %.1f m ahead (its near end %.1f m, %s, v %.2f)",
      nero_side_wait_id_.substr(0, 4).c_str(), d, t->longitudinal, magic_enum::enum_name(t->info).data(), v);
  }
  return true;
}

std::string StaticObstacleAvoidanceModule::neroReturnBlocker(
  const AvoidancePlanningData & data, const double shift, const double start, const double length) const
{
  // the body along the reference path: at `shift` up to `start`, then linearly back to the centre over `length`
  const auto & points = data.reference_path.points;
  std::vector<geometry_msgs::msg::Pose> poses;
  for (size_t i = data.ego_closest_path_index; i < points.size() && i < data.arclength_from_ego.size(); ++i) {
    const double s = data.arclength_from_ego.at(i);
    if (s > start + length + 1.0) break;
    const double r = s <= start ? 1.0 : std::max(0.0, 1.0 - (s - start) / std::max(length, 0.1));
    poses.push_back(autoware_utils::calc_offset_pose(points.at(i).point.pose, 0.0, shift * r, 0.0));
  }
  return neroBlocker(poses, data, false);
}

void StaticObstacleAvoidanceModule::neroOncomingReturn(AvoidancePlanningData & data)
{
  if (!nero_ovl::env().committed) {
    nero_returning_ = false;
    return;
  }
  const auto ego_shift = helper_->getEgoShift();
  const auto left = ego_shift > 0.0;
  const auto lane_room = neroInLaneShiftLimit(data, left, 0.0);
  if (!helper_->isShifted() || !lane_room || std::abs(ego_shift) <= lane_room.value()) {
    nero_returning_ = false;  // back in the lane
    return;
  }
  if (nero_returning_ || nero_paused_ || nero_cgw_active_ || !nero_onc_ || !nero_go_through_) {
    return;
  }
  // no target ahead still needs the shift
  const auto & vp = planner_data_->parameters;
  const auto & points = data.reference_path.points;
  double clear = 0.0;
  for (const auto & o : data.target_objects) {
    if (!o.avoid_required) continue;
    if (o.longitudinal > vp.base_link2front) return;
    // where the rear clears it: its farthest point along the path + rear overhang + 1 m
    const auto poly = autoware_utils::to_polygon2d(o.object.kinematics.initial_pose_with_covariance.pose, o.object.shape);
    for (const auto & q : poly.outer()) {
      const double s = nero_mu::calcSignedArcLength(
        points, getEgoPosition(), autoware_utils::create_point(q.x(), q.y(), 0.0));
      clear = std::max(clear, s + vp.base_link2rear + nero_ovl::BESIDE_MARGIN);
    }
  }
  const double v = std::max(getEgoSpeed(), 1.0);
  const double length = neroAnchorReturnLength(ego_shift, std::max(
    nero_ovl::MIN_EASE_DISTANCE, autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                   std::abs(ego_shift), parameters_->lateral_max_jerk_map.back(), v)));
  const auto blocker = neroReturnBlocker(data, ego_shift, clear, length);
  if (!blocker.empty()) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000, "[NERO_SOA_OVL] the way back into the lane is blocked (%s): no quick return",
      blocker.c_str());
    return;
  }
  neroFreezeShift(data, ego_shift, 0.0, clear, length);
  data.new_shift_line.clear();
  data.safe_shift_line.clear();
  nero_returning_ = true;
  RCLCPP_WARN(
    getLogger(),
    "[NERO_SOA_OVL] oncoming %s %.1f m/s, gap %.1f m, beside / past the targets: back into the lane from %.1f m "
    "ahead over %.1f m (shift %.2f m)",
    nero_onc_->id.c_str(), nero_onc_->v, nero_onc_->gap, clear, length, ego_shift);
}

void StaticObstacleAvoidanceModule::neroReturnClear(AvoidancePlanningData & data)
{
  const auto ego_shift = helper_->getEgoShift();
  const auto room = neroInLaneShiftLimit(data, ego_shift > 0.0, 0.0);
  const auto & sp = data.candidate_path;
  const auto & ref = data.reference_path.points;
  const bool valid =
    ref.size() >= 2 && sp.path.points.size() == ref.size() && sp.shift_length.size() == ref.size() &&
    data.arclength_from_ego.size() == ref.size() && planner_data_->dynamic_object;
  const auto t_start = std::chrono::steady_clock::now();
  const auto & vp = planner_data_->parameters;
  const double half_w = 0.5 * vp.vehicle_width;
  const auto stop_margin = [](const uint8_t label) {
    return (label == ObjectClassification::UNKNOWN ? 0.3 : 0.1) + nero_rcl::LAT_EXTRA;
  };
  const auto keep_margin = [&](const uint8_t label) {  // the module's own lateral margin for the class
    const auto it = parameters_->object_parameters.find(label);
    if (it == parameters_->object_parameters.end()) return stop_margin(label);
    const auto & op = it->second;
    return std::max(stop_margin(label), op.lateral_hard_margin + op.lateral_soft_margin + op.envelope_buffer_margin);
  };
  const auto uuid_id = [](const unique_identifier_msgs::msg::UUID & u) {
    char id[8];
    std::snprintf(id, sizeof(id), "%02x%02x", u.uuid[0], u.uuid[1]);
    return std::string(id);
  };

  // NERO_SOA_RETURN_CLEAR_PLACE: the places held before, joined by what is seen there now, dropped when gone or passed
  const auto & pc = nero_rcl::place_cfg();
  auto & places = nero_rcl::places();
  struct PlaceAt
  {
    size_t k;
    double s_near, s_far, l_lo, l_hi;
  };
  std::vector<PlaceAt> place_at;
  std::optional<nero_proj::Proj<std::decay_t<decltype(ref)>>> proj;
  const auto sl_of = [&](const double x, const double y) {  // arc length from ego / lateral (+ left) along the path
    const auto q = autoware_utils::create_point(x, y, 0.0);
    const size_t seg = nero_cgw::seg_of(ref, q, &proj.value());
    return std::make_pair(
      data.arclength_from_ego.at(seg) + proj->lonToSegment(seg, q), proj->lateral(q, seg));
  };
  const double now = clock_->now().seconds();
  if (pc.on && valid) {
    if (now < nero_rcl::places_t() - 1.0) places.clear();  // the clock went back: another run
    nero_rcl::places_t() = now;
    proj.emplace(ref);
    for (const auto & o : planner_data_->dynamic_object->objects) {
      if (places.empty()) break;
      const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
      if (std::hypot(tw.x, tw.y) >= pc.merge_v) continue;  // a passing car never joins a place
      const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
      std::optional<autoware_utils::Polygon2d> poly;
      for (auto & pl : places) {
        if (std::hypot(c.x - pl.c0.x, c.y - pl.c0.y) > nero_rcl::PLACE_CENTRE_M) continue;
        if (!poly) poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
        if (boost::geometry::distance(poly.value(), pl.hull) > pc.match_m) continue;
        autoware_utils::Polygon2d all = pl.hull;
        for (const auto & q : poly->outer()) all.outer().push_back(q);
        autoware_utils::Polygon2d hull;
        boost::geometry::convex_hull(all, hull);
        pl.hull = hull;
        pl.last_seen = now;
        const auto label = utils::getHighestProbLabel(o.classification);
        pl.margin = std::max(pl.margin, stop_margin(label));
        pl.keep = std::max(pl.keep, keep_margin(label));
        const auto id = uuid_id(o.object_id);
        if (pl.ids.find(id) == std::string::npos) {
          pl.ids += ">" + id;
          RCLCPP_WARN(
            getLogger(), "[NERO_SOA_RCL] place %s: %s seen there now (v %.2f): the hold carries on with the place",
            pl.ids.c_str(), id.c_str(), std::hypot(tw.x, tw.y));
        }
        break;
      }
    }
    for (size_t k = 0; k < places.size();) {
      PlaceAt at{k, 1e9, -1e9, 1e9, -1e9};
      for (const auto & q : places.at(k).hull.outer()) {
        const auto [s_q, l_q] = sl_of(q.x(), q.y());
        if (!std::isfinite(s_q) || !std::isfinite(l_q)) continue;
        at.s_near = std::min(at.s_near, s_q);
        at.s_far = std::max(at.s_far, s_q);
        at.l_lo = std::min(at.l_lo, l_q);
        at.l_hi = std::max(at.l_hi, l_q);
      }
      const bool gone = now - places.at(k).last_seen > pc.unseen_s;
      const bool passed = at.s_far < -vp.base_link2rear - nero_rcl::LON_MARGIN;
      if (gone || passed || at.s_near > nero_rcl::HORIZON + 30.0) {
        RCLCPP_INFO(
          getLogger(), "[NERO_SOA_RCL] place %s released: %s", places.at(k).ids.c_str(),
          gone ? "nothing seen there" : (passed ? "ego's rear is past it" : "far away"));
        places.erase(places.begin() + static_cast<std::ptrdiff_t>(k));
        continue;
      }
      place_at.push_back(at);
      ++k;
    }
  }
  if (
    !room || (std::abs(ego_shift) <= room.value() && place_at.empty()) || nero_paused_ || nero_returning_ ||
    nero_cgw_active_) {
    nero_rcl_holding_ = false;  // the body is in its lane, or overtake v6's pause / quick return / the give-way has it
    return;
  }
  if (!valid) {
    return;
  }
  struct Standing
  {
    autoware_utils::Polygon2d poly;
    double margin;        // obstacle_stop's lateral margin for the class (UNKNOWN 0.3, others 0.1) + LAT_EXTRA
    double s_near, s_far; // its nearest / farthest point along the reference path from ego
    std::string id;
    double keep{0.0};     // NERO_SOA_RETURN_CLEAR_PLACE: the module's own lateral margin for the class
    int place{-1};        // ... a remembered place (index into places), not an object of this cycle
    double l_lo{0.0}, l_hi{0.0};
    bool l_ok{false};
    geometry_msgs::msg::Point c;
  };
  // standing objects near enough to matter: along the next HORIZON m, laterally between the lane centre and ego's
  // shift (plus the body and the margin)
  const double band_lo = std::min(0.0, ego_shift) - half_w - 1.0;
  const double band_hi = std::max(0.0, ego_shift) + half_w + 1.0;
  std::vector<Standing> objs;
  // NERO_SOA_BLOCKED_PASS (izparked-3 05:3x): with a stop before a blocker that closes the lane, nothing beyond where ego's
  // front stops is reached: the way back is not held for it (sim 1122-052412: the shift held for the junction car's nose
  // kept ego over the line, the oncoming truck 620b then made the stock pause stop at once)
  double nero_bp_stop_s = 1e9;
  if (nero_bp::env().on && nero_bp_stop_pt_) {
    nero_bp_stop_s = nero_mu::calcSignedArcLength(ref, getEgoPosition(), nero_bp_stop_pt_.value()) - 4.0;
  }
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(tw.x, tw.y) >= 0.5) continue;  // standing objects only
    // its centre's place along / beside the reference path and its half diagonal: a conservative extent (one
    // projection per object; the exact far end only for the objects the plan runs into)
    const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(c.x - getEgoPosition().x, c.y - getEgoPosition().y) > nero_rcl::HORIZON + 30.0) continue;
    const double r = 0.5 * std::hypot(o.shape.dimensions.x, o.shape.dimensions.y);
    const size_t seg = nero_mu::findNearestSegmentIndex(ref, c);
    const double s_c = data.arclength_from_ego.at(seg) + nero_mu::calcLongitudinalOffsetToSegment(ref, seg, c);
    const double l_c = nero_mu::calcLateralOffset(ref, c, seg);
    Standing st;
    st.margin =
      (utils::getHighestProbLabel(o.classification) == ObjectClassification::UNKNOWN ? 0.3 : 0.1) +
      nero_rcl::LAT_EXTRA;
    if (pc.on) {
      st.keep = keep_margin(utils::getHighestProbLabel(o.classification));
      st.c = c;
    }
    st.s_near = s_c - r;
    st.s_far = s_c + r;
    if (st.s_far < -vp.base_link2rear || st.s_near > nero_rcl::HORIZON + 30.0) continue;  // behind ego / far ahead
    if (st.s_near > nero_bp_stop_s) continue;  // NERO_SOA_BLOCKED_PASS: beyond the stop
    if (l_c + r < band_lo - st.margin || l_c - r > band_hi + st.margin) continue;         // off to the side
    st.poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    char id[8];
    std::snprintf(id, sizeof(id), "%02x%02x", o.object_id.uuid[0], o.object_id.uuid[1]);
    st.id = id;
    objs.push_back(st);
  }
  const size_t n_cur = objs.size();  // NERO_SOA_RETURN_CLEAR_PLACE: the remembered places follow the objects of now
  for (const auto & at : place_at) {
    if (at.s_near > nero_bp_stop_s) continue;  // NERO_SOA_BLOCKED_PASS: beyond the stop
    const auto & pl = places.at(at.k);
    Standing st;
    st.poly = pl.hull;
    st.margin = pl.margin;
    st.keep = pl.keep;
    st.s_near = at.s_near;
    st.s_far = at.s_far;
    st.id = "@" + pl.ids.substr(1);
    st.place = static_cast<int>(at.k);
    st.l_lo = at.l_lo;
    st.l_hi = at.l_hi;
    st.l_ok = true;
    st.c = pl.c0;
    objs.push_back(st);
  }
  const bool any_place = objs.size() > n_cur;
  const auto footprint = [&](const geometry_msgs::msg::Pose & p) {
    return autoware_utils::to_footprint(p, vp.base_link2front, vp.base_link2rear, vp.vehicle_width);
  };
  // the body at path arc length s can only come near objects overlapping [s - rear, s + front] (+ 0.5 m)
  const auto near_s = [&](const Standing & o, const double s) {
    return o.s_near <= s + vp.base_link2front + 0.5 && o.s_far >= s - vp.base_link2rear - 0.5;
  };
  const auto ego_idx = data.ego_closest_path_index;
  constexpr double STEP = 0.5;  // body poses every 0.5 m

  // the module's plan where it brings the body back toward the lane: the standing objects it runs into there that a
  // body holding ego's shift at the same place clears
  std::vector<size_t> hit;
  std::vector<size_t> grown;  // NERO_SOA_RETURN_CLEAR_PLACE: places the shift held itself comes too near (they grew)
  double last_s = -1e9;
  for (size_t i = ego_idx; i < ref.size(); ++i) {
    const double s = data.arclength_from_ego.at(i);
    if (s > nero_rcl::HORIZON) break;
    // a remembered place counts wherever the plan passes it, not only where the plan comes back toward the lane
    const bool back = std::abs(sp.shift_length.at(i)) <= std::abs(ego_shift) - nero_rcl::TOWARD_EPS;
    if (s < 0.0 || (!back && !any_place)) continue;
    if (s - last_s < STEP) continue;
    last_s = s;
    std::optional<autoware_utils::Polygon2d> f_plan;
    for (size_t k = 0; k < objs.size(); ++k) {
      if (!back && objs.at(k).place < 0) continue;
      if (!near_s(objs.at(k), s) || std::find(hit.begin(), hit.end(), k) != hit.end()) continue;
      if (!f_plan) f_plan = footprint(sp.path.points.at(i).point.pose);
      // a return toward the lane stops grow_m further from a place (it never pushes ego out)
      const double m_hit = objs.at(k).margin + (back && objs.at(k).place >= 0 ? pc.grow_m : 0.0);
      if (boost::geometry::distance(f_plan.value(), objs.at(k).poly) >= m_hit) continue;
      const auto f_hold = footprint(autoware_utils::calc_offset_pose(ref.at(i).point.pose, 0.0, ego_shift, 0.0));
      if (boost::geometry::distance(f_hold, objs.at(k).poly) < objs.at(k).margin) {  // in the way out there too
        if (objs.at(k).place >= 0 && std::find(grown.begin(), grown.end(), k) == grown.end()) grown.push_back(k);
        continue;
      }
      hit.push_back(k);
    }
  }
  const auto elapsed_ms = [&] {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
  };
  // NERO_SOA_RETURN_CLEAR_PLACE: the shift to hold (target) and the distance over which the body eases to it from ego
  double target = ego_shift;
  double ease = 0.0;
  bool reduce = false;           // eases toward the lane: the module's own margins to everything on the way
  std::string how;
  std::vector<size_t> held = hit;
  std::vector<size_t> unheld;    // places that grew where no step out is allowed: held as close as ego is, not checked
  if (pc.on && (!hit.empty() || !grown.empty())) {
    const auto extent = [&](Standing & o) {
      if (o.l_ok) return;
      o.l_lo = 1e9;
      o.l_hi = -1e9;
      for (const auto & q : o.poly.outer()) {
        const double l_q = sl_of(q.x(), q.y()).second;
        if (!std::isfinite(l_q)) continue;
        o.l_lo = std::min(o.l_lo, l_q);
        o.l_hi = std::max(o.l_hi, l_q);
      }
      o.l_ok = o.l_lo <= o.l_hi;
    };
    double l_mid = 0.0;
    for (const auto & ks : {hit, grown}) {
      for (const auto k : ks) {
        extent(objs.at(k));
        l_mid += objs.at(k).l_lo + objs.at(k).l_hi;
      }
    }
    // ego keeps to its shift's side, or (in its lane) away from what it holds for
    const double sgn = std::abs(ego_shift) > 1.0e-3 ? (ego_shift > 0.0 ? 1.0 : -1.0) : (l_mid <= 0.0 ? 1.0 : -1.0);
    const double u_e = sgn * ego_shift;
    double need_keep = 0.0;  // the smallest shift (toward sgn) that keeps the module's own margin from them
    double need_stop = 0.0;  // ... obstacle_stop's margin + LAT_EXTRA
    double need_grow = 0.0;  // ... that margin + grow_m (room for the polygon to grow)
    const auto need = [&](const std::vector<size_t> & ks) {
      for (const auto k : ks) {
        const auto & o = objs.at(k);
        if (!o.l_ok || sgn * 0.5 * (o.l_lo + o.l_hi) >= u_e) continue;  // only what lies on the lane side of ego
        const double u_edge = sgn > 0.0 ? o.l_hi : -o.l_lo;  // its edge toward ego's side
        need_keep = std::max(need_keep, u_edge + half_w + std::max(o.keep, o.margin));
        need_stop = std::max(need_stop, u_edge + half_w + o.margin);
        need_grow = std::max(need_grow, u_edge + half_w + std::max(o.keep, o.margin + pc.grow_m));
      }
    };
    need(hit);
    need(grown);
    // a step out toward sgn only with no moving vehicle beside ego on that side (from SIDE_BACK_M behind to
    // SIDE_FRONT_M ahead, within SIDE_LAT_M of the body)
    const auto side_free = [&] {
      for (const auto & o : planner_data_->dynamic_object->objects) {
        const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
        if (std::hypot(tw.x, tw.y) < nero_rcl::SIDE_MIN_V) continue;
        const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
        if (std::hypot(c.x - getEgoPosition().x, c.y - getEgoPosition().y) > nero_rcl::SIDE_BACK_M + 10.0) continue;
        const auto [s_c, l_c] = sl_of(c.x, c.y);
        const double r = 0.5 * std::hypot(o.shape.dimensions.x, o.shape.dimensions.y);
        if (!std::isfinite(s_c) || s_c + r < -nero_rcl::SIDE_BACK_M || s_c - r > nero_rcl::SIDE_FRONT_M) continue;
        const double body = u_e + half_w;
        if (sgn * l_c + r < body) continue;  // not beside ego on that side
        if (sgn * l_c - r - body > nero_rcl::SIDE_LAT_M) continue;
        return std::string("a moving object beside ego on that side (") + uuid_id(o.object_id) + ")";
      }
      return std::string();
    };
    if (!grown.empty() && need_stop > u_e + 0.02) {
      const double step = need_stop - u_e;
      const auto beside = step <= nero_rcl::STEP_OUT_MAX ? side_free() : std::string("more than the step allowed");
      if (beside.empty()) {
        target = sgn * need_stop;
        ease = std::max(nero_ovl::MIN_EASE_DISTANCE, helper_->getSharpAvoidanceDistance(step));
        how = "steps out";
        held.insert(held.end(), grown.begin(), grown.end());
      } else {
        how = "no step out: " + beside;
        unheld = grown;
      }
    } else if (!grown.empty()) {
      held.insert(held.end(), grown.begin(), grown.end());
    }
    // + PARTIAL_BUFFER: the analytic need (lateral offsets) and the footprint check differ by mm on a curved path
    // toward the lane down to the growth allowance, but not further out than the body in its lane needs
    const double eased = std::max(need_keep, std::min(need_grow, room.value()));
    if (pc.partial && how.empty() && !hit.empty() && eased + nero_rcl::PARTIAL_BUFFER < u_e - 0.05) {
      target = sgn * std::max(0.0, eased + nero_rcl::PARTIAL_BUFFER);
      ease = helper_->getNominalAvoidanceDistance(u_e - std::abs(target));
      reduce = true;
      how = "eases toward the lane";
    }
  }
  if (held.empty()) {
    nero_rcl_holding_ = false;
    if (nero_rcl::debug()) {
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 1000, "[NERO_SOA_RCL] out (shift %.2f): the plan back is clear (%zu objects, %.2f ms)",
        ego_shift, objs.size(), elapsed_ms());
    }
    if (!how.empty()) {
      RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 1000, "[NERO_SOA_RCL] shift %.2f kept: %s", ego_shift, how.c_str());
    }
    return;
  }

  // the next stop line or junction lanelet ahead: the way back must be over before the front reaches it
  double limit = data.arclength_from_ego.back() - vp.base_link2front;
  for (const double d : neroStopsAhead(data)) {
    if (d > 0.0) limit = std::min(limit, d - vp.base_link2front - 0.5);
  }

  // hold ego's shift until the rear is past those objects, then back to the centre (smooth S); every standing object
  // in the way back pushes the start past it; the hold itself must be clear
  double start = 0.0;
  std::string who;
  for (const auto k : held) {
    auto & o = objs.at(k);
    if (o.place >= 0) {  // NERO_SOA_RETURN_CLEAR_PLACE: a place's far end is exact already
      start = std::max(start, o.s_far + vp.base_link2rear + nero_rcl::LON_MARGIN);
      who += (who.empty() ? "" : ",") + o.id;
      continue;
    }
    o.s_far = -1e9;  // the exact far end of the objects the plan ran into
    for (const auto & q : o.poly.outer()) {
      o.s_far = std::max(
        o.s_far, nero_mu::calcSignedArcLength(
                   ref, getEgoPosition(), autoware_utils::create_point(q.x(), q.y(), 0.0)));
    }
    start = std::max(start, o.s_far + vp.base_link2rear + nero_rcl::LON_MARGIN);
    who += (who.empty() ? "" : ",") + objs.at(k).id;
  }
  const double v = std::max(getEgoSpeed(), 1.0);
  struct Attempt
  {
    double target, ease;
    bool reduce;
  };
  double ease_start = 0.0;  // the ease toward the target starts here (past whatever it would come too near)
  std::vector<Attempt> attempts{{target, ease, reduce}};
  if (reduce && std::abs(target) + nero_rcl::PARTIAL_STEP < std::abs(ego_shift) - 0.05) {
    // a little further out before the full hold (a standing object on the way back that needs a bit more room)
    const double t2 = target + (ego_shift > 0.0 ? 1.0 : -1.0) * nero_rcl::PARTIAL_STEP;
    attempts.push_back({t2, helper_->getNominalAvoidanceDistance(std::abs(ego_shift - t2)), true});
  }
  if (std::abs(target - ego_shift) > 1.0e-3 && how != "steps out") attempts.push_back({ego_shift, 0.0, false});
  std::string why = "no way back before the stop line / junction";
  for (const auto & at : attempts) {
    target = at.target;
    ease = at.ease;
    ease_start = 0.0;
    const double len_nominal = helper_->getNominalAvoidanceDistance(std::abs(target));
    const double len_sharp = std::max(
      nero_ovl::MIN_EASE_DISTANCE, autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                     std::abs(target), parameters_->lateral_max_jerk_map.back(), v));
    const auto y = [&](const double s, const double st, const double len) {
      double h = target;
      if (ease > 0.0 && s < ease_start + ease) {
        const double x = std::max(s - ease_start, 0.0) / ease;
        h = ego_shift + (target - ego_shift) * x * x * (3.0 - 2.0 * x);
      }
      if (s <= st) return h;
      if (s >= st + len) return 0.0;
      const double x = (s - st) / std::max(len, 0.1);
      return target * (1.0 - x * x * (3.0 - 2.0 * x));
    };
    for (const double len : {len_nominal, len_sharp}) {
      double st = std::max(start, ease_start + ease);
      for (int iter = 0; iter < 20 && st + len <= limit; ++iter) {
        double far = -1e9;
        std::string blocker;
        bool hold_blocked = false;
        double blocker_far = -1e9;
        double last = -1e9;
        for (size_t i = ego_idx; i < ref.size(); ++i) {
          const double s = data.arclength_from_ego.at(i);
          if (s > st + len + vp.base_link2front) break;
          if (s < 0.0 || s - last < STEP) continue;
          last = s;
          std::optional<autoware_utils::Polygon2d> f;
          for (size_t k = 0; k < objs.size(); ++k) {
            const auto & o = objs.at(k);
            if (!near_s(o, s) || std::find(unheld.begin(), unheld.end(), k) != unheld.end()) continue;
            if (!f) f = footprint(autoware_utils::calc_offset_pose(ref.at(i).point.pose, 0.0, y(s, st, len), 0.0));
            // easing toward the lane keeps the module's own margins to everything on the way
            const double m = at.reduce && s >= ease_start && s <= st ? std::max(o.margin, o.keep) : o.margin;
            if (boost::geometry::distance(f.value(), o.poly) >= m) continue;
            if (s <= st) {
              hold_blocked = true;
              blocker = o.id;
              blocker_far = std::max(blocker_far, o.s_far);
            } else if (o.s_far > far) {
              far = o.s_far;
              blocker = o.id;
            }
          }
          if (hold_blocked) break;
        }
        if (hold_blocked) {
          // easing toward the lane: start the ease once the body is past what it came too near, if it still fits
          const double later = blocker_far + vp.base_link2rear + 0.5;
          if (at.reduce && later > ease_start && later + ease <= start) {
            ease_start = later;
            st = std::max(start, ease_start + ease);
            continue;
          }
          why = "holding the shift runs into " + blocker;
          break;
        }
        if (far < -1e8) {
          if (std::abs(target - ego_shift) <= 1.0e-3) {
            neroFreezeShift(data, ego_shift, 0.0, st, len);
          } else {
            // NERO_SOA_RETURN_CLEAR_PLACE: ego's shift up to ease_start, eased to the target, held to st, back to the
            // centre over len
            neroFreezeShift(data, ego_shift, 0.0, ease_start, ease, target);
            const auto & pts = data.reference_path.points;
            const auto i0 = std::max(
              ego_idx, utils::static_obstacle_avoidance::findPathIndexFromArclength(data.arclength_from_ego, st));
            const auto i1 =
              utils::static_obstacle_avoidance::findPathIndexFromArclength(data.arclength_from_ego, st + len);
            if (i1 > i0 + 1 && std::abs(target) > 1.0e-2) {
              ShiftLine back;
              back.start = pts.at(i0).point.pose;
              back.end = pts.at(i1).point.pose;
              back.start_shift_length = target;
              back.end_shift_length = 0.0;
              path_shifter_.addShiftLine(back);
            }
          }
          data.new_shift_line.clear();
          data.safe_shift_line.clear();
          if (!pc.on) {
            RCLCPP_WARN_THROTTLE(
              getLogger(), *clock_, 1000,
              "[NERO_SOA_RCL] the way back toward the lane ran into %s: shift %.2f held, back from %.1f m over %.1f m "
              "(stop line / junction %.1f m; %zu objects, %.2f ms)",
              who.c_str(), ego_shift, st, len, limit, objs.size(), elapsed_ms());
          } else {
            RCLCPP_WARN_THROTTLE(
              getLogger(), *clock_, 1000,
              "[NERO_SOA_RCL] the way back toward the lane ran into %s: shift %.2f -> %.2f held (%s from %.1f m over "
              "%.1f m), back from %.1f m over %.1f m (stop line / junction %.1f m; %zu objects, %zu places, %.2f ms)",
              who.c_str(), ego_shift, target, how.empty() ? "kept" : how.c_str(), ease_start, ease, st, len, limit,
              objs.size(), places.size(), elapsed_ms());
            // every object of this cycle it held for is a place from now on (or joins the one it is at)
            for (const auto k : held) {
              const auto & o = objs.at(k);
              if (o.place >= 0) continue;
              bool known = false;
              for (const auto & pl : places) {
                if (
                  std::hypot(o.c.x - pl.c0.x, o.c.y - pl.c0.y) <= nero_rcl::PLACE_CENTRE_M &&
                  boost::geometry::distance(o.poly, pl.hull) <= pc.match_m) {
                  known = true;
                  break;
                }
              }
              if (known) continue;
              nero_rcl::Place pl;
              boost::geometry::convex_hull(o.poly, pl.hull);
              pl.c0 = o.c;
              pl.margin = o.margin;
              pl.keep = std::max(o.keep, o.margin);
              pl.last_seen = now;
              pl.ids = ">" + o.id;
              places.push_back(pl);
              RCLCPP_WARN(
                getLogger(), "[NERO_SOA_RCL] place %s held: kept until ego's rear is %.1f m past it",
                o.id.c_str(), nero_rcl::LON_MARGIN);
            }
          }
          nero_rcl_holding_ = true;
          return;
        }
        st = std::max(st, far + vp.base_link2rear + nero_rcl::LON_MARGIN);
        why = "way back blocked up to " + blocker;
      }
    }
  }
  nero_rcl_holding_ = false;
  RCLCPP_WARN_THROTTLE(
    getLogger(), *clock_, 1000, "[NERO_SOA_RCL] the way back toward the lane ran into %s, no hold: %s (%.2f ms)",
    who.c_str(), why.c_str(), elapsed_ms());
}

std::optional<StaticObstacleAvoidanceModule::NeroCgwCar> StaticObstacleAvoidanceModule::neroCgwFindCar(
  const AvoidancePlanningData & data, const bool beside) const
{
  // NERO_SOA_CORRIDOR_GIVEWAY: the nearest vehicle ahead standing facing ego, or coming toward it, whose box reaches into
  // ego's own lane (now, or ahead where the standing objects on its side push it there) and comes within CONFLICT_M
  // (standing) / CONFLICT_MOVING_M (coming) of ego's body on its planned path (the previous cycle's path up to the car)
  const auto & ref = data.reference_path.points;
  if (ref.size() < 2 || data.arclength_from_ego.size() != ref.size() || !planner_data_->dynamic_object) {
    return std::nullopt;
  }
  const auto & vp = planner_data_->parameters;
  const double half_w = 0.5 * vp.vehicle_width;
  const double now = clock_->now().seconds();
  const auto & sp = helper_->getPreviousSplineShiftPath();
  const bool sp_ok = !sp.path.points.empty() && sp.shift_length.size() == sp.path.points.size();
  const size_t sp_ego = sp_ok ? planner_data_->findEgoIndex(sp.path.points) : 0;
  const double ego_shift = helper_->getEgoShift();
  const double ego_yaw = tf2::getYaw(getEgoPose().orientation);
  if (nero_tw::env().on) {
    neroTwStillUpdate();  // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: solid UNKNOWNs standing still
  }
  // ego's lane's left bound (from the reference path at ego): a car whose box stays beyond it all the way keeps to its
  // own lane, and a pass against it while ego is out is overtake v6's (NERO_SOA_ONCOMING_PAUSE / _COMMITTED)
  const auto left_room = neroInLaneShiftLimit(data, true, 0.0);
  if (!left_room) {
    return std::nullopt;
  }
  const double lane_left = left_room.value() + half_w;
  // NERO_SOA_PROJ_FAST: the same projections without a path copy per call (nero_proj.hpp)
  std::optional<nero_proj::Proj<std::decay_t<decltype(ref)>>> proj;
  if (nero_proj::fast()) proj.emplace(ref);
  const auto * pj = proj ? &proj.value() : nullptr;
  // an object's extent in the reference path's frame (corners projected on its centre's segment)
  struct Ext
  {
    double s_near, s_far, lo, hi;
  };
  const auto extent = [&](const autoware_perception_msgs::msg::PredictedObject & o, const size_t seg) {
    const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    Ext x{1e9, -1e9, 1e9, -1e9};
    for (const auto & q : poly.outer()) {
      const auto p = autoware_utils::create_point(q.x(), q.y(), 0.0);
      const double s =
        data.arclength_from_ego.at(seg) +
        (pj ? pj->lonToSegment(seg, p) : nero_mu::calcLongitudinalOffsetToSegment(ref, seg, p));
      const double l = pj ? pj->lateral(p, seg) : nero_mu::calcLateralOffset(ref, p, seg);
      x.s_near = std::min(x.s_near, s);
      x.s_far = std::max(x.s_far, s);
      x.lo = std::min(x.lo, l);
      x.hi = std::max(x.hi, l);
    }
    return x;
  };
  std::set<std::string> seen;
  std::optional<NeroCgwCar> best;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto label = utils::getHighestProbLabel(o.classification);
    const bool vehicle = label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
                         label == ObjectClassification::BUS || label == ObjectClassification::TRAILER ||
                         label == ObjectClassification::MOTORCYCLE;
    if (!vehicle && label != ObjectClassification::UNKNOWN) continue;
    const auto & pose = o.kinematics.initial_pose_with_covariance.pose;
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    const double v = std::hypot(tw.x, tw.y);
    const auto & c = pose.position;
    if (std::hypot(c.x - getEgoPosition().x, c.y - getEgoPosition().y) > nero_cgw::HORIZON + 10.0) continue;
    // cheap first: against ego's heading (a parked row along the lane is skipped before any path search)
    const double box_yaw = tf2::getYaw(pose.orientation);
    const bool moving = v >= nero_cgw::STANDING_V;
    const double yaw_obj = moving ? box_yaw + std::atan2(tw.y, tw.x) : box_yaw;
    if (std::abs(autoware_utils::normalize_radian(yaw_obj - ego_yaw)) <= 0.5 * M_PI) continue;
    if (!moving && !vehicle) continue;
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%02x%02x", o.object_id.uuid[0], o.object_id.uuid[1]);
    const std::string id(buf);
    const size_t seg = nero_cgw::seg_of(ref, c, pj);
    const double s_c =
      data.arclength_from_ego.at(seg) +
      (pj ? pj->lonToSegment(seg, c) : nero_mu::calcLongitudinalOffsetToSegment(ref, seg, c));
    if (s_c < (beside ? -6.0 : 0.0)) continue;
    // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v7 leave_v: the box's lowest edge over the last second (every moving candidate,
    // before the heading tests: a turning car is followed while it turns)
    const std::string uuid(o.object_id.uuid.begin(), o.object_id.uuid.end());
    if (nero_cr::env().on && nero_cr::env().leave_v > 0.0 && moving) {
      auto & lh = nero_cr_lo_hist_[uuid];
      lh.push_back({now, extent(o, seg).lo});
      while (!lh.empty() && now - lh.front().first > 1.0) lh.pop_front();
    }
    const double path_yaw = tf2::getYaw(ref.at(seg).point.pose.orientation);
    if (std::abs(autoware_utils::normalize_radian(yaw_obj - path_yaw)) <= 0.75 * M_PI) continue;
    // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v7 gate_deg: a moving car starts a give-way only heading within gate_deg of
    // straight against the path where it is (a turning / crossing car is the intersection module's / obstacle_stop's)
    const double gate =
      nero_cr::env().on && nero_cr::env().gate_deg > 0.0 && !beside && moving ? M_PI - nero_cr::env().gate_deg * M_PI / 180.0
                                                                             : -1.0;
    if (gate > 0.0 && vehicle && std::abs(autoware_utils::normalize_radian(yaw_obj - path_yaw)) < gate) continue;
    double v_pos = 0.0;  // a moving UNKNOWN's speed toward ego from its own positions (its tracked speed ramps up late)
    if (moving && !vehicle) {
      // a moving UNKNOWN below 2 m/s (a car's first fragment, its tracked speed still ramping): only once its own
      // positions show it coming (>= 0.5 m toward ego within 0.6 s at >= 1 m/s at both ends: overtake v5's trigger, never
      // on 986 standing UNKNOWN tracks of 49 field captures)
      // (its own displacement along the path, not its distance from the moving ego)
      auto & h = nero_cgw_hist_[std::string(o.object_id.uuid.begin(), o.object_id.uuid.end())];
      h.push_back({now, c.x, c.y, v});
      while (!h.empty() && now - h.front()[0] > 0.6) h.pop_front();
      const double py_c = std::cos(path_yaw), py_s = std::sin(path_yaw);
      const auto toward = [&](const std::array<double, 4> & q) { return -((c.x - q[1]) * py_c + (c.y - q[2]) * py_s); };
      bool came = false;
      for (const auto & q : h) {
        if (now - q[0] > 1.0e-3 && toward(q) >= 0.5 && q[3] >= 1.0 && v >= 1.0) came = true;
      }
      if (now - h.front()[0] >= 0.2) v_pos = std::max(0.0, toward(h.front()) / (now - h.front()[0]));
      seen.insert(std::string(o.object_id.uuid.begin(), o.object_id.uuid.end()));
      if (v < nero_cgw::UNKNOWN_MIN_V && !came) continue;
      if (gate > 0.0) {
        // v7 gate_deg: a moving UNKNOWN by the heading of its own positions over >= 0.4 s (a fragment's tracked heading
        // is its box's: field #3's cea8 read "coming" while the car it belonged to turned across)
        const auto & q0 = h.front();
        const double dx = c.x - q0[1], dy = c.y - q0[2];
        if (now - q0[0] < 0.4 || std::hypot(dx, dy) < 0.4) continue;
        if (std::abs(autoware_utils::normalize_radian(std::atan2(dy, dx) - path_yaw)) < gate) continue;
      }
    }
    const auto x = extent(o, seg);
    // beside / behind ego (while holding: only once fully behind its rear), or far
    if ((!beside && x.s_near < vp.base_link2front) || x.s_far < -vp.base_link2rear - 0.5 || x.s_near > nero_cgw::HORIZON) {
      continue;
    }
    const double lat_c = 0.5 * (x.lo + x.hi);
    if (lat_c <= ego_shift) continue;                                     // on ego's right: not an oncoming car's side
    if (!moving && lat_c < nero_cgw::FACING_MIN_LAT) continue;            // parked facing ego at the right kerb of its lane
    // ego's body on its planned path up to the car: its leftmost edge
    double e_hi = ego_shift + half_w;
    if (sp_ok) {
      double s = 0.0;
      for (size_t i = sp_ego; i < sp.path.points.size() && s <= x.s_near; ++i) {
        if (i > sp_ego) s += autoware_utils::calc_distance2d(sp.path.points.at(i - 1), sp.path.points.at(i));
        e_hi = std::max(e_hi, sp.shift_length.at(i) + half_w);
      }
    }
    if (nero_tw::env().debug) {
      neroTwDebugCand(data, o, id, x.s_near, x.lo, x.hi, moving ? std::max(v, v_pos) : 0.0, lane_left, e_hi, beside);
    }
    // a coming car in its own lane is pushed into ego's lane ahead by the standing objects on its side (its parked row)
    double lo_pred = x.lo;
    if (beside) {
      // holding: the car stays the one ego gives way to until it has passed ego or keeps well off ego's lane
      if (x.lo >= lane_left + nero_cgw::KEEP_TRACK_M) continue;
      // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: ... but a car standing wholly in its own lane is in nobody's way (a car parked
      // facing ego in the oncoming lane, a queue: sim tws row_6 v2 stopped hard and stood 13 s for one after the hold)
      if (nero_tw::env().on && !moving && x.lo >= lane_left) continue;
    } else if (moving && x.lo >= lane_left) {
      for (const auto & q : planner_data_->dynamic_object->objects) {
        if (nero_tw::env().on && !neroTwRowObject(q)) continue;  // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: a real parked row
        const auto & qt = q.kinematics.initial_twist_with_covariance.twist.linear;
        if (std::hypot(qt.x, qt.y) >= nero_cgw::STANDING_V) continue;
        const auto & qc = q.kinematics.initial_pose_with_covariance.pose.position;
        if (std::hypot(qc.x - getEgoPosition().x, qc.y - getEgoPosition().y) > x.s_near + 10.0) continue;
        const auto qx = extent(q, nero_cgw::seg_of(ref, qc, pj));
        // [nero 2026-11-01 cgwside] NERO_SOA_CORRIDOR_GIVEWAY_ROWSIDE=1: a standing object pushes the coming car toward
        // ego's lane only if it reaches into the car's line (from its kerb side, or overlapping it). One that stands
        // wholly BETWEEN the car and ego's lane (its left edge right of the car's right edge) is not in the car's way;
        // the car keeps its line. Without this a parked car 26 m to the side of the path at a turn exit (w31 20:48:03,
        // 337578, recognised far out by CenterPoint with the shuffle fix, tracker noise 1.4 m/s) was "pushed" by the
        // parked cars at the corner to 0.35 m off ego and the plan kept right 27.65 m (off the lanes). Unset = the car.
        static const bool nero_rowside = [] {
          const char * s = std::getenv("NERO_SOA_CORRIDOR_GIVEWAY_ROWSIDE");
          const bool on = s != nullptr && std::string(s) == "1";
          if (on) {
            RCLCPP_INFO(
              rclcpp::get_logger("static_obstacle_avoidance"),
              "[NERO_SOA_CGW] NERO_SOA_CORRIDOR_GIVEWAY_ROWSIDE=1: only objects reaching into a coming car's line push it");
          }
          return on;
        }();
        if (
          nero_rowside && qx.hi <= x.lo && 0.5 * (qx.lo + qx.hi) > lane_left && qx.s_far >= 0.0 &&
          qx.s_near <= x.s_near) {
          if (qx.lo - o.shape.dimensions.y - nero_cgw::SQUEEZE_M < lane_left) {
            RCLCPP_WARN_THROTTLE(
              getLogger(), *clock_, 1000,
              "[NERO_SOA_CGW] %s rowside: no push from a standing object between it and ego's lane (car lat %.2f..%.2f, "
              "object %.2f..%.2f, %.1f m ahead)",
              id.c_str(), x.lo, x.hi, qx.lo, qx.hi, qx.s_near);
          }
          continue;
        }
        if (0.5 * (qx.lo + qx.hi) <= lane_left || qx.s_far < 0.0 || qx.s_near > x.s_near) continue;
        lo_pred = std::min(lo_pred, qx.lo - o.shape.dimensions.y - nero_cgw::SQUEEZE_M);
      }
      if (lo_pred >= lane_left) continue;  // its side leaves it room: it keeps to its own lane (overtake v6's case)
    } else if (x.lo >= lane_left) {
      continue;
    }
    // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v7 leave_v: a box moving steadily toward its own side counts where it will be
    double lo_start = lo_pred;
    if (!beside && nero_cr::env().on && nero_cr::env().leave_v > 0.0 && moving) {
      const auto it = nero_cr_lo_hist_.find(uuid);
      if (it != nero_cr_lo_hist_.end() && it->second.size() >= 3 && now - it->second.front().first >= 0.5) {
        const auto & q = it->second;
        bool steady = true;
        for (size_t k = 1; k < q.size(); ++k) steady = steady && q[k].second >= q[k - 1].second - 0.05;
        const double lv = (q.back().second - q.front().second) / std::max(q.back().first - q.front().first, 0.1);
        if (steady && lv >= nero_cr::env().leave_v) {
          const double ttm = std::max(0.0, x.s_near - vp.base_link2front) / std::max(getEgoSpeed() + std::max(v, v_pos), 0.1);
          lo_start = lo_pred + lv * std::min(ttm, 1.5);
          if (nero_tw::env().debug) {
            RCLCPP_WARN(
              getLogger(), "[NERO_SOA_CGWD] %s leaving ego's way: its edge %.2f moves %.2f m/s toward its side, %.2f when "
              "they meet (%.1f s)", id.c_str(), lo_pred, lv, lo_start, ttm);
          }
        }
      }
    }
    if (!beside && lo_start > e_hi + (moving ? nero_cgw::CONFLICT_MOVING_M : nero_cgw::CONFLICT_M)) continue;  // clear of ego
    if (best && best->s_near <= x.s_near) continue;
    NeroCgwCar r;
    r.id = id;
    r.s_near = x.s_near;
    r.lat_lo = x.lo;
    r.lat_hi = x.hi;
    r.lo_pred = lo_pred;
    r.v = moving ? std::max(v, v_pos) : 0.0;
    r.width = std::max(o.shape.dimensions.y, 1.0);
    best = r;
  }
  for (auto h = nero_cgw_hist_.begin(); h != nero_cgw_hist_.end();) {
    h = !h->second.empty() && now - h->second.back()[0] > 2.0 ? nero_cgw_hist_.erase(h) : std::next(h);
  }
  for (auto h = nero_cr_lo_hist_.begin(); h != nero_cr_lo_hist_.end();) {
    h = h->second.empty() || now - h->second.back().first > 2.0 ? nero_cr_lo_hist_.erase(h) : std::next(h);
  }
  (void)seen;
  return best;
}

std::string StaticObstacleAvoidanceModule::neroCrLingerBlocked(const AvoidancePlanningData & data, const double shift) const
{
  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v7: why ego kept right at `shift` must not linger there: a target of the module ahead
  // that needs a shift (its own plan from the lane centre takes over), or a standing object on the right that the kept-right
  // line runs into within the next 4 s (obstacle_stop's lateral margin + LAT_EXTRA, as the give-way's own plan)
  const auto & vp = planner_data_->parameters;
  const double half_w = 0.5 * vp.vehicle_width;
  const double look = std::max(15.0, getEgoSpeed() * 4.0 + vp.base_link2front);
  char buf[96];
  for (const auto & o : data.target_objects) {
    if (o.avoid_required && o.longitudinal > 0.0 && o.longitudinal < look) {
      std::snprintf(
        buf, sizeof(buf), "target %02x%02x %.1f m ahead needs a shift", o.object.object_id.uuid[0], o.object.object_id.uuid[1],
        o.longitudinal);
      return buf;
    }
  }
  const auto & ref = data.reference_path.points;
  const auto & arc = data.arclength_from_ego;
  if (!planner_data_->dynamic_object || ref.size() < 2 || arc.size() != ref.size()) return "";
  // NERO_SOA_PROJ_FAST: neroCgwBox's numbers without a path copy per corner (it runs every cycle while lingering)
  std::optional<nero_proj::Proj<std::decay_t<decltype(ref)>>> proj;
  if (nero_proj::fast()) proj.emplace(ref);
  const auto * pj = proj ? &proj.value() : nullptr;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(tw.x, tw.y) >= nero_cgw::STANDING_V) continue;
    const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(c.x - getEgoPosition().x, c.y - getEgoPosition().y) > look + 10.0) continue;
    const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    std::vector<geometry_msgs::msg::Point> cs;
    for (const auto & q : poly.outer()) cs.push_back(autoware_utils::create_point(q.x(), q.y(), 0.0));
    std::array<double, 4> b{1e9, -1e9, 1e9, -1e9};  // s0, s1, lo, hi (as neroCgwBox: every corner on the centre's segment)
    if (!pj) {
      b = neroCgwBox(data, cs);
    } else {
      const size_t seg = nero_cgw::seg_of(ref, c, pj);
      bool ok = true;
      for (const auto & p : cs) {
        const double s = arc.at(seg) + pj->lonToSegment(seg, p);
        const double l = pj->lateral(p, seg);
        if (!std::isfinite(s) || !std::isfinite(l) || std::abs(s) > 1.0e4 || std::abs(l) > 1.0e3) ok = false;
        b[0] = std::min(b[0], s);
        b[1] = std::max(b[1], s);
        b[2] = std::min(b[2], l);
        b[3] = std::max(b[3], l);
      }
      if (!ok) continue;
    }
    if (b[1] < -vp.base_link2rear || b[0] > look || 0.5 * (b[2] + b[3]) >= shift) continue;  // on the right of ego's line
    const auto lb = utils::getHighestProbLabel(o.classification);
    double margin = (lb == ObjectClassification::UNKNOWN ? 0.3 : 0.1) + nero_cgw::LAT_EXTRA;
    if (nero_pk::env().on && lb != ObjectClassification::UNKNOWN && lb != ObjectClassification::PEDESTRIAN &&
        lb != ObjectClassification::BICYCLE && parameters_->object_parameters.count(lb)) {
      // NERO_SOA_CORRIDOR_GIVEWAY_PARKED: a parked vehicle keeps the module's own margins (with the soft one)
      const auto & op = parameters_->object_parameters.at(lb);
      margin = std::max(margin, op.envelope_buffer_margin + op.lateral_hard_margin_for_parked_vehicle + op.lateral_soft_margin);
    }
    if (b[3] + margin + half_w > shift + 0.05) {
      std::snprintf(
        buf, sizeof(buf), "standing %02x%02x on the right %.1f m ahead needs ego at %.2f", o.object_id.uuid[0],
        o.object_id.uuid[1], b[0], b[3] + margin + half_w);
      return buf;
    }
  }
  return "";
}

bool StaticObstacleAvoidanceModule::neroCorridorGiveway(AvoidancePlanningData & data) const
{
  const auto & e = nero_cgw::env();
  const double now = clock_->now().seconds();
  const auto car = neroCgwFindCar(data, nero_cgw_active_);
  const auto & vp = planner_data_->parameters;
  const double v_ego = getEgoSpeed();
  if (nero_cgw_active_ && nero_cgw_back_) {
    // the car has passed: back to the lane centre first, then the hold ends (another car: a new plan)
    if (!car || car->id == nero_cgw_id_) {
      // ... and never waits there: standing 1.5 s into it (obstacle_stop for an object the module's own plan would go
      // round) hands over at once (sim c24 squeeze v11 stood 10 s at s 39 before the kerb fragments its plan avoids)
      const double ego_shift = helper_->getEgoShift();
      if (nero_cgw_back_past_) {
        // objects hidden from the module while holding: keep the line until ego's rear is past them
        const double left = neroCgwBox(data, nero_cgw_back_past_.value())[1] + vp.base_link2rear + 0.5;
        if (left > 0.0 && now < nero_cgw_back_until_) {
          return true;
        }
      } else {
        const bool stood = v_ego < 0.1 && now - (nero_cgw_back_until_ - nero_cgw::BACK_S) > 1.5;
        if (std::abs(ego_shift - nero_cgw_shift_) > 0.05 && now < nero_cgw_back_until_ && !stood) {
          return true;
        }
      }
      RCLCPP_WARN(getLogger(), "[NERO_SOA_CGW] %s back at %.2f: the hold ends", nero_cgw_id_.c_str(), ego_shift);
      nero_cgw_active_ = false;
      nero_cr_open_ = false;  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED
      nero_cgw_back_ = false;
      nero_cgw_back_past_.reset();
      nero_cgw_seen_.clear();
      nero_cgw_gone_since_ = nero_cgw_still_since_ = -1.0;
      return false;
    }
    nero_cgw_back_ = false;
    nero_cgw_gone_since_ = nero_cgw_still_since_ = -1.0;
    nero_cgw_plan_t_ = -1.0;
  }
  if (nero_cgw_active_) {
    if (now - nero_cgw_seen_t_ >= 0.2) {
      neroCgwRemember(data);
      nero_cgw_seen_t_ = now;
    }
    bool release = false;
    bool parked = false;
    std::string why;
    if (!car) {
      if (nero_cgw_gone_since_ < 0.0) nero_cgw_gone_since_ = now;
      if (now - nero_cgw_gone_since_ >= nero_cgw::RELEASE_S) {
        release = true;
        why = "the car has passed / left ego's way";
      }
    } else {
      nero_cgw_gone_since_ = -1.0;
      nero_cgw_id_ = car->id;
      nero_cr_linger_until_ = -1.0;  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v7: the linger clock starts again after this car
      nero_cr_lingering_ = false;
      if (car->v < 0.3 && v_ego < 0.1) {
        if (nero_cgw_still_since_ < 0.0) nero_cgw_still_since_ = now;
        if (now - nero_cgw_still_since_ >= e.park_s) {
          release = true;
          parked = true;
          why = "the car stood still as long as ego (parked)";
          nero_cgw_released_id_ = car->id;
          nero_cgw_until_ = now + 60.0;
        }
      } else {
        nero_cgw_still_since_ = -1.0;
      }
      // passing a coming car slowly, but its line now runs into ego's keep-right body: stop at once (it re-plans next cycle)
      // (NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED: passing on an open street a car whose line was in ego's way from the start:
      // only while it still runs into ego's keep-right body + clear_m late_s before they meet; latched for that car)
      const double cr_ttm = nero_cr::ttm(car->s_near, vp.base_link2front, v_ego, car->v);
      const bool cr_late = nero_cr_open_ && car->v > 0.0 && cr_ttm < nero_cr::env().late_s &&
                           car->lo_pred < nero_cgw_shift_ + 0.5 * vp.vehicle_width + nero_cr::env().clear_m;
      if (
        !release && nero_cgw_pass_ &&
        (nero_cr_open_ ? cr_late
                       : car->lo_pred < nero_cgw_shift_ + 0.5 * vp.vehicle_width +
                                          (nero_tw::env().on ? 1.0 : 0.5) * nero_cgw::PASS_CLEAR_M -
                                          (nero_cr::env().on && nero_cr::env().hyst_m > 0.0 ? nero_cr::env().hyst_m : 0.0))) {
        if (nero_cr_open_) {
          RCLCPP_WARN(
            getLogger(), "[NERO_SOA_CGW] %s cramped: its line still leaves only %.2f m to ego's body %.1f s before they meet: "
            "stop", car->id.c_str(), car->lo_pred - (nero_cgw_shift_ + 0.5 * vp.vehicle_width), cr_ttm);
          nero_cr_late_id_ = car->id;
          nero_cr_open_ = false;
          // where the room allows, the stop at OPEN_STOP_DECEL (before where they meet, ego's front 1 m short of it)
          const double s_meet_now = nero_tw::meet_s(car->s_near, v_ego, car->v);
          const double d_soft = v_ego * v_ego / (2.0 * nero_cr::OPEN_STOP_DECEL);
          const double d_hard = v_ego * v_ego / (2.0 * nero_cgw::STOP_DECEL);
          nero_cr_stop_d_ = d_soft <= s_meet_now - vp.base_link2front - 1.0 ? d_soft : d_hard;
        } else {
          nero_cr_stop_d_ = -1.0;
        }
        RCLCPP_WARN(getLogger(), "[NERO_SOA_CGW] %s runs into ego's way after all: stop", car->id.c_str());
        nero_cgw_pass_ = false;
        const auto p = nero_mu::calcLongitudinalOffsetPose(
          data.reference_path.points, getEgoPosition(),
          nero_cr_stop_d_ > 0.0 ? nero_cr_stop_d_ : v_ego * v_ego / (2.0 * nero_cgw::STOP_DECEL));
        if (p) nero_cgw_stop_pose_ = p.value();
      }
      // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: passing, the car's line came closer to ego's keep-right body: a lower pass speed
      // at once (it only rises at a re-plan)
      // (from 0.3 s after a plan: the previous path then holds the keep-right line the plan installed; sim tws c50_9 v2
      // read it one cycle after the plan, without the line, and dropped to 1.5 m/s for a car 0.8 m off)
      if (!release && nero_cgw_pass_ && !nero_cr_open_ && nero_tw::env().on && nero_tw_street_ && now - nero_cgw_plan_t_ >= 0.3) {
        // ego's body where they meet: the planned shift there (the keep-right line may still be under way)
        const double s_meet = nero_tw::meet_s(car->s_near, v_ego, car->v);
        const double gap = car->lo_pred - (neroTwShiftAt(s_meet) + 0.5 * vp.vehicle_width);
        const double cap = nero_tw::pass_cap(gap);
        if (cap >= 0.0 && (nero_tw_cap_ < 0.0 || cap < nero_tw_cap_ - 0.05)) {
          RCLCPP_WARN(
            getLogger(), "[NERO_SOA_CGW] %s twoway: its line %.2f m off ego's body where they meet (%.1f m): pass at most "
            "%.2f m/s (was %.2f)", car->id.c_str(), gap, s_meet, cap, nero_tw_cap_);
          nero_tw_cap_ = cap;
        }
      }
      // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED: passing on an open street, the cap from the room its line leaves and the time to
      // meet, each cycle (only lower between plans; from 0.3 s after a plan, as twoway's rule above)
      if (!release && nero_cgw_pass_ && nero_cr_open_ && now - nero_cgw_plan_t_ >= 0.3) {
        const double s_meet = nero_tw::meet_s(car->s_near, v_ego, car->v);
        const double gap = car->lo_pred - (neroTwShiftAt(s_meet) + 0.5 * vp.vehicle_width);
        const double cap = nero_cr::open_cap(gap, cr_ttm);
        if (cap >= 0.0 && (nero_tw_cap_ < 0.0 || cap < nero_tw_cap_ - 0.05)) {
          RCLCPP_WARN(
            getLogger(), "[NERO_SOA_CGW] %s cramped: no; its line %.2f m off ego's body where they meet, %.1f s before: "
            "pass at most %.2f m/s (was %.2f)", car->id.c_str(), gap, cr_ttm, cap, nero_tw_cap_);
          nero_tw_cap_ = cap;
        }
      }
      // a car coming closer: the wait place only ever moves back toward ego
      if (!release && !nero_cgw_pass_ && car->v > 0.0 && nero_cgw_stop_pose_) {
        const double s_stop = nero_mu::calcSignedArcLength(
          data.reference_path.points, getEgoPosition(), nero_cgw_stop_pose_->position);
        const double latest = car->s_near - e.gap_m - vp.base_link2front - car->v * (v_ego / e.decel + nero_cgw::REACT_S);
        if (latest < s_stop) {
          const double s_min = v_ego * v_ego / (2.0 * nero_cgw::STOP_DECEL);
          const auto p = nero_mu::calcLongitudinalOffsetPose(
            data.reference_path.points, getEgoPosition(), std::max(latest, s_min));
          if (p) nero_cgw_stop_pose_ = p.value();
        }
      }
    }
    if (release) {
      nero_cgw_pass_ = false;
      nero_cgw_stop_pose_.reset();
      const double ego_shift = helper_->getEgoShift();
      // v7 linger_s: kept right for a car that has passed, stay kept right linger_s (no cap, no stop; any next oncoming car
      // takes the hold over, never back left for it), then the one way back; ended early by a target ahead that needs a
      // shift or a standing object on the right the kept-right line would run into
      if (nero_cr::env().on && nero_cr::env().linger_s > 0.0 && !parked && ego_shift < -0.1) {
        if (nero_cr_linger_until_ < 0.0) nero_cr_linger_until_ = now + nero_cr::env().linger_s;
        const std::string blocked = now < nero_cr_linger_until_ ? neroCrLingerBlocked(data, ego_shift) : "time";
        if (blocked.empty()) {
          if (!nero_cr_lingering_) {
            RCLCPP_WARN(
              getLogger(), "[NERO_SOA_CGW] %s passed: stay kept right (%.2f) up to %.1f s for the next oncoming car",
              nero_cgw_id_.c_str(), ego_shift, nero_cr::env().linger_s);
          }
          nero_cr_lingering_ = true;
          return true;
        }
        if (nero_cr_lingering_) {
          RCLCPP_WARN(getLogger(), "[NERO_SOA_CGW] %s linger ends (%s)", nero_cgw_id_.c_str(), blocked.c_str());
        }
      }
      nero_cr_lingering_ = false;
      nero_cr_linger_until_ = -1.0;
      // standing objects on the right seen while holding and no longer published: the module never planned a line for
      // them (sim c24 stop v13: the kerb fragment 8866c2, published only while ego held 16-19 m before it, hit at
      // 1.9 m/s after the hand-back; the car's stack registers its line while it is seen and keeps it). The way back
      // clears them and every standing object on the right over the same stretch, and holds until ego is past them.
      const auto & ref = data.reference_path.points;
      const auto & arc = data.arclength_from_ego;
      const double half_w = 0.5 * vp.vehicle_width;
      double back = 0.0;
      double far = -1e9;
      double need_s = 1e9;  // where the first object that needs the way back begins (ego's front there)
      if (!parked && planner_data_->dynamic_object && arc.size() == ref.size() && ref.size() > 1) {
        std::unordered_set<std::string> shown;
        for (const auto & o : planner_data_->dynamic_object->objects) {
          shown.insert(std::string(o.object_id.uuid.begin(), o.object_id.uuid.end()));
        }
        struct Box
        {
          double s0, s1, hi, margin;
        };
        const auto box_of = [&](const std::vector<geometry_msgs::msg::Point> & cs, const double margin) {
          const auto b = neroCgwBox(data, cs);
          return Box{b[0], b[1], b[3], margin};
        };
        for (const auto & [k, m] : nero_cgw_seen_) {
          const auto b = box_of(m.corners, m.margin);
          if (b.s1 < -vp.base_link2rear - 0.5 || b.s0 > nero_cgw::HORIZON || shown.count(k)) continue;
          if (b.s1 > far) {
            far = b.s1;
            nero_cgw_back_past_ = m.corners;  // the way back holds until ego's rear is past this box
          }
        }
        if (far > -1e8) {
          neroCgwRemember(data);  // the ones still shown at their poses now
          for (const auto & [k, m] : nero_cgw_seen_) {
            const auto b = box_of(m.corners, m.margin);
            if (b.s1 < -vp.base_link2rear - 0.5 || b.s0 > far + vp.base_link2front) continue;
            const double need = b.hi + b.margin + half_w;
            back = std::max(back, need);
            // only one still ahead of ego's front sets how soon (one beside / behind is already cleared where ego is)
            if (need > ego_shift + 0.05 && b.s0 > vp.base_link2front) {
              need_s = std::min(need_s, b.s0 - vp.base_link2front - 0.5);
            }
          }
          const auto left_room = neroInLaneShiftLimit(data, true, nero_cgw::IN_LANE_M);
          if (left_room) back = std::min(back, left_room.value());
        }
      }
      if (!parked && (ego_shift < -0.1 || nero_cgw_back_past_)) {
        // kept right of the lane centre: back to it before the module's own plan takes over (from where ego kept right
        // its plan for the next objects starts later: sim c24 late v10 passed the kerb fragment 8866c2 at 0.0 m)
        nero_cgw_back_ = true;
        nero_cgw_on_ = -1e9;
        nero_cgw_back_until_ = now + (nero_cgw_back_past_ ? nero_cgw::BACK_PAST_S : nero_cgw::BACK_S);
        nero_cgw_shift_ = back;
        // at the module's nominal (minimum) lateral jerk at ego's own speed (not its nominal speed: 11 m at < 1 m/s, the
        // next objects come first), sharper only as the first object that needs it requires, never above its maximum
        // jerk (sim c24 squeeze_plag v14: 1.0 m within 2.5 m at the maximum jerk = a snap)
        const double d = std::abs(back - ego_shift);
        const double v_ref = std::max(v_ego, 1.0);
        const double soft =
          autoware::motion_utils::calc_longitudinal_dist_from_jerk(d, parameters_->lateral_min_jerk_map.front(), v_ref);
        const double sharp =
          autoware::motion_utils::calc_longitudinal_dist_from_jerk(d, parameters_->lateral_max_jerk_map.back(), v_ref);
        nero_cgw_ease_ = std::max({nero_ovl::MIN_EASE_DISTANCE, sharp, std::min(soft, need_s)});
        nero_cgw_start_ = true;
        RCLCPP_WARN(
          getLogger(), "[NERO_SOA_CGW] %s %s: back to %.2f (ego %.2f) within %.1f m%s (far %.1f, need %.1f)",
          nero_cgw_id_.c_str(), why.c_str(), back, ego_shift, nero_cgw_ease_,
          nero_cgw_back_past_ ? " and on until past the objects seen while holding" : "", far, need_s);
        return true;
      }
      nero_cgw_seen_.clear();
      RCLCPP_WARN(getLogger(), "[NERO_SOA_CGW] %s %s: the hold ends", nero_cgw_id_.c_str(), why.c_str());
      nero_cgw_active_ = false;
      nero_cr_open_ = false;  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED
      nero_cgw_gone_since_ = nero_cgw_still_since_ = -1.0;
      return false;
    }
    if (!car || now - nero_cgw_plan_t_ < nero_cgw::REPLAN_S) {
      return true;
    }
    // re-plan below: objects seen since (the keep-right target), the car's progress (the wait place / pass)
  } else if (!car || (car->id == nero_cgw_released_id_ && now < nero_cgw_until_)) {
    return false;
  } else if (nero_cr::env().on && car->id == nero_cr_defer_id_ && now < nero_cr_defer_until_) {
    return false;  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v4: an open-street meeting still more than start_s away
  }
  const bool replan = nero_cgw_active_;

  // ---- the plan: where ego waits and how far right it keeps
  const auto & ref = data.reference_path.points;
  const auto & arc = data.arclength_from_ego;
  const double half_w = 0.5 * vp.vehicle_width;
  const double ego_shift = helper_->getEgoShift();
  // latest stop of ego's base_link: its front gap_m before the car (a moving car: before where it is once ego stands)
  const double t_stop = v_ego / e.decel;
  double s_stop =
    car->s_near - e.gap_m - vp.base_link2front - (car->v > 0.0 ? car->v * (t_stop + nero_cgw::REACT_S) : 0.0);
  const double s_min = v_ego * v_ego / (2.0 * nero_cgw::STOP_DECEL);
  const double s_cmf = v_ego * v_ego / (2.0 * e.decel);
  if (car->v > 0.0 && s_stop < s_cmf &&
      car->s_near - car->v * (t_stop + nero_cgw::REACT_S) - s_cmf - vp.base_link2front >= 1.0) {
    s_stop = s_cmf;  // a moving car passes: no need to keep gap_m from where it is now, only not to brake hard
  }
  s_stop = std::max(s_stop, s_min);
  // standing objects along the way (not the car): their extent along / beside the reference path
  struct Obj
  {
    double s0, s1, lo, hi, margin;
    bool row{true};  // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: a real parked-row object (neroTwRowObject)
    double soft{0.0};  // NERO_SOA_CORRIDOR_GIVEWAY_PARKED: the module's own margin with the soft one (= margin when off)
  };
  std::vector<Obj> objs;
  // a coming car: also the stretch ego drives at its keep-right line while the car goes by (PASS_LOOK_M past where they
  // meet: until the hold ends; sim c24 squeeze_plag v17 kept -0.30 into the kerb fragment bf50aa there, obstacle_stop
  // braked -2.94)
  const double s_meet0 = car->v > 0.0 ? std::max(0.0, car->s_near * v_ego / std::max(v_ego + car->v, 0.1)) : 0.0;
  const double s_end = std::max(s_stop + vp.base_link2front + 6.0,
                                car->v > 0.0 ? s_meet0 + vp.base_link2front + nero_cgw::PASS_LOOK_M : 0.0);
  // NERO_SOA_PROJ_FAST: the same projections without a path copy per call (nero_proj.hpp)
  std::optional<nero_proj::Proj<std::decay_t<decltype(ref)>>> proj;
  if (nero_proj::fast()) proj.emplace(ref);
  const auto * pj = proj ? &proj.value() : nullptr;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(tw.x, tw.y) >= nero_cgw::STANDING_V) continue;
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%02x%02x", o.object_id.uuid[0], o.object_id.uuid[1]);
    if (car->id == buf) continue;
    const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(c.x - getEgoPosition().x, c.y - getEgoPosition().y) > s_end + 10.0) continue;
    const size_t seg = nero_cgw::seg_of(ref, c, pj);
    const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    Obj b{1e9, -1e9, 1e9, -1e9, 0.0};
    for (const auto & q : poly.outer()) {
      const auto p = autoware_utils::create_point(q.x(), q.y(), 0.0);
      const double s =
        arc.at(seg) + (pj ? pj->lonToSegment(seg, p) : nero_mu::calcLongitudinalOffsetToSegment(ref, seg, p));
      const double l = pj ? pj->lateral(p, seg) : nero_mu::calcLateralOffset(ref, p, seg);
      b.s0 = std::min(b.s0, s);
      b.s1 = std::max(b.s1, s);
      b.lo = std::min(b.lo, l);
      b.hi = std::max(b.hi, l);
    }
    if (b.s1 < -vp.base_link2rear - 1.0 || b.s0 > s_end) continue;
    b.margin = (utils::getHighestProbLabel(o.classification) == ObjectClassification::UNKNOWN ? 0.3 : 0.1) +
               nero_cgw::LAT_EXTRA;
    b.soft = b.margin;
    if (nero_pk::env().on) {
      // NERO_SOA_CORRIDOR_GIVEWAY_PARKED: a standing vehicle: the module's own margins for a parked vehicle
      const auto lb = utils::getHighestProbLabel(o.classification);
      const bool veh = lb == ObjectClassification::CAR || lb == ObjectClassification::TRUCK || lb == ObjectClassification::BUS ||
                       lb == ObjectClassification::TRAILER || lb == ObjectClassification::MOTORCYCLE;
      if (veh && parameters_->object_parameters.count(lb)) {
        const auto & op = parameters_->object_parameters.at(lb);
        b.margin = std::max(b.margin, op.envelope_buffer_margin + op.lateral_hard_margin_for_parked_vehicle);
        b.soft = std::max(b.margin, b.margin + op.lateral_soft_margin);
      }
    }
    b.row = !nero_tw::env().on || neroTwRowObject(o);
    objs.push_back(b);
  }
  // the rightmost centre allowed at arc length s: clear of every standing object on the right (its centre right of the
  // car's lane side: below the car's lowest edge) by its margin, at most IN_LANE_M inside the lane's right bound
  const auto right_room = neroInLaneShiftLimit(data, false, nero_cgw::IN_LANE_M);
  const double floor_c = right_room ? -right_room.value() : ego_shift;
  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v7 inlane: an object ego could only pass out of its own lane is not passed while the
  // car comes (obstacle_stop holds ego before it; the module's own plan after the car)
  std::optional<double> cr_lane_max;
  if (nero_cr::env().on && nero_cr::env().inlane) cr_lane_max = neroInLaneShiftLimit(data, true, nero_cgw::IN_LANE_M);
  const auto req = [&](const double s, const bool soft = false) {
    double r = floor_c;
    for (const auto & b : objs) {
      if (0.5 * (b.lo + b.hi) >= car->lat_lo || b.s1 < s - vp.base_link2rear - 0.3 || b.s0 > s + vp.base_link2front + 0.3) {
        continue;
      }
      if (cr_lane_max && b.hi + b.margin + half_w > cr_lane_max.value()) continue;
      r = std::max(r, b.hi + (soft ? b.soft : b.margin) + half_w);
    }
    return r;
  };
  // the room the car has beside ego's body (keeping right) at arc length s: to the nearest standing object on the
  // other side along the car's length, or the drivable area's left bound
  // NERO_SOA_PROJ_FAST (realsim 2026-10-29, QUEUE CGWR): the bound's lateral offset only for the nearest bound point (the
  // loop below called the path-copying calcLateralOffset at every new minimum: ~6 ms per call, 14-24 calls per plan at the
  // 59808 junction = 72-145 ms CPU / 288-398 ms at the car's load -> MRMs, realsim set / candidate) and once per place per
  // plan: the same numbers (the first bound point at the smallest distance, as the strict < kept it)
  std::unordered_map<int64_t, double> nero_le_memo;
  const auto left_edge = [&](const double s) {
    int64_t mkey = 0;
    if (nero_proj::fast()) {
      std::memcpy(&mkey, &s, sizeof(mkey));
      const auto it = nero_le_memo.find(mkey);
      if (it != nero_le_memo.end()) return it->second;
    }
    double best = 1e9;
    if (!data.left_bound.empty()) {
      const auto p = nero_mu::calcLongitudinalOffsetPose(ref, getEgoPosition(), std::max(0.0, s));
      if (p) {
        double dmin = 1e9;
        if (nero_proj::fast()) {
          const geometry_msgs::msg::Point * qmin = nullptr;
          for (const auto & q : data.left_bound) {
            const double d = autoware_utils::calc_distance2d(p->position, q);
            if (d < dmin) {
              dmin = d;
              qmin = &q;
            }
          }
          if (qmin) best = nero_mu::calcLateralOffset(ref, *qmin);
        } else {
          for (const auto & q : data.left_bound) {
            const double d = autoware_utils::calc_distance2d(p->position, q);
            if (d < dmin) {
              dmin = d;
              best = nero_mu::calcLateralOffset(ref, q);
            }
          }
        }
      }
    }
    for (const auto & b : objs) {
      if (0.5 * (b.lo + b.hi) < car->lat_lo || b.s1 < s - vp.base_link2rear - 2.5 || b.s0 > s + vp.base_link2front + 2.5) {
        continue;
      }
      best = std::min(best, b.lo);
    }
    if (nero_proj::fast()) nero_le_memo.emplace(mkey, best);
    return best;
  };
  double tgt = floor_c;
  for (double s = 0.0; s <= s_stop + vp.base_link2front; s += nero_cgw::STEP) tgt = std::max(tgt, req(s));
  const double need = car->width + 2.0 * e.side_m;
  const auto room_at = [&](const double s) { return left_edge(s) - (tgt + half_w); };
  double s_wait = s_stop;
  double room = room_at(s_wait);
  if (room < need) {
    // a place of its own row ego reaches going forward, before the latest stop, where the car has the room (never one
    // that needs more than the comfortable decel: no hard brake to find room)
    for (double s = s_stop - nero_cgw::STEP; s >= std::max(s_min, s_cmf); s -= nero_cgw::STEP) {
      double t = floor_c;
      for (double k = 0.0; k <= s + vp.base_link2front; k += nero_cgw::STEP) t = std::max(t, req(k));
      const double r = left_edge(s) - (t + half_w);
      if (r >= need) {
        s_wait = s;
        room = r;
        tgt = t;
        break;
      }
    }
  }
  // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: an ordinary two-way street or the one-lane corridor of a narrow street (#24)? The room
  // the coming car has in its own lane where it meets ego: from ego's lane's left bound to the drivable area's left bound
  // (the oncoming lane's far side) or the nearest real parked-row object on its side along it there
  bool tw_street = false;
  double tw_room = -1.0;
  if (nero_tw::env().on && car->v > 0.0) {
    const auto lr = neroInLaneShiftLimit(data, true, 0.0);
    const double s_m = nero_tw::meet_s(car->s_near, v_ego, car->v);
    double edge = -1e9;
    std::string edge_by = "bound";
    if (lr && data.left_bound.size() > 1) {
      // the drivable area's left bound where they meet: along the path's left normal there (the nearest bound vertex
      // can lie metres away on a sparse bound)
      const auto p = nero_mu::calcLongitudinalOffsetPose(ref, getEgoPosition(), s_m);
      if (p) {
        const double yaw = tf2::getYaw(p->orientation);
        const double nx = -std::sin(yaw), ny = std::cos(yaw), tx = std::cos(yaw), ty = std::sin(yaw);
        double best = 1e9;
        for (size_t i = 0; i + 1 < data.left_bound.size(); ++i) {
          const auto & a = data.left_bound.at(i);
          const auto & b = data.left_bound.at(i + 1);
          // a + u (b - a) on the normal line p + l n: tangential offset 0
          const double ta = (a.x - p->position.x) * tx + (a.y - p->position.y) * ty;
          const double tb = (b.x - p->position.x) * tx + (b.y - p->position.y) * ty;
          if ((ta > 0.0) == (tb > 0.0) || std::abs(ta - tb) < 1e-9) continue;
          const double u = ta / (ta - tb);
          const double l = (a.x + u * (b.x - a.x) - p->position.x) * nx + (a.y + u * (b.y - a.y) - p->position.y) * ny;
          if (l > 0.0 && l < best) best = l;
        }
        if (best < 1e8) edge = best;
      }
    }
    if (edge > -1e8) {
      const double lane_left = lr.value() + half_w;
      for (const auto & b : objs) {
        // around where they meet (the estimate moves with both speeds; a car swinging back from round its parked row
        // meets ego a few metres past it: sim tws row_6)
        if (!b.row || 0.5 * (b.lo + b.hi) <= lane_left || b.s1 < s_m - 8.0 || b.s0 > s_m + 10.0) {
          continue;
        }
        if (b.lo < edge) {
          edge = b.lo;
          char buf[64];
          std::snprintf(buf, sizeof(buf), "row s %.1f..%.1f lat %.2f..%.2f", b.s0, b.s1, b.lo, b.hi);
          edge_by = buf;
        }
      }
      tw_room = edge - lane_left;
      tw_street = tw_room >= car->width + nero_cgw::SQUEEZE_M;
      if (nero_tw::env().debug) {
        RCLCPP_WARN(
          getLogger(), "[NERO_SOA_CGWD] %s room %.2f (edge %.2f by %s, lane_left %.2f, meet %.1f m)", car->id.c_str(),
          tw_room, edge, edge_by.c_str(), lane_left, s_m);
      }
    }
  }
  // a coming car whose line (where it meets ego) clears ego's keep-right body by PASS_CLEAR_M: keep right and pass it at
  // most PASS_V, no stop (the keep-right line over the way to where they meet)
  bool pass = false;
  double on_need = -1.0;    // passing: where (arc length of ego's base_link) a standing object past the meeting first
  double on_shift = -1e9;   // needs ego further left, and how far
  double on_shift_hard = -1e9;  // NERO_SOA_CORRIDOR_GIVEWAY_PARKED: the same with the hard margins (a line merged into the
                                // first one runs while the car still comes: never with the soft margin; sim knife v7c)
  if (car->v > 0.0) {
    const double s_meet = std::max(0.0, car->s_near * v_ego / std::max(v_ego + car->v, 0.1));
    double t = floor_c;
    double t_soft = floor_c;  // NERO_SOA_CORRIDOR_GIVEWAY_PARKED: the same with the module's soft margin to parked vehicles
    for (double s = 0.0; s <= std::max(s_meet, s_stop) + vp.base_link2front; s += nero_cgw::STEP) {
      t = std::max(t, req(s));
      t_soft = std::max(t_soft, req(s, true));
    }
    if (car->lo_pred >= t + half_w + nero_cgw::PASS_CLEAR_M) {
      pass = true;
      // as far right as the car needs (its line PASS_CLEAR_M + 0.1 off ego's body), at least KEEP_RIGHT_M, never left of
      // where ego is
      tgt = std::max(
        t, std::min({ego_shift, car->lo_pred - half_w - nero_tw::keep_clear(tw_street) - 0.1, -nero_cgw::KEEP_RIGHT_M}));
      // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: the same car still coming: the line never moves back left for it (holding, the
      // car search does not predict its parked row again: sim tws crazy_rowA v6 relaxed -0.61 -> -0.30 and the car
      // swinging round its parked car met the robot there); only the right side (t) moves it left
      if (
        nero_tw::env().on && replan &&
        (car->id == nero_tw_plan_id_ || (nero_cr::env().on && nero_cr::env().linger_s > 0.0))) {
        tgt = std::max(t, std::min(tgt, nero_cgw_shift_));  // (v6: for the next car of a stream too: one way back, at the end)
      }
      // NERO_SOA_CORRIDOR_GIVEWAY_PARKED: into the parked vehicles' soft margin only as far as the car's minimum pass
      // clearance needs (never past their hard margin: t)
      if (nero_pk::env().on) {
        tgt = std::max(tgt, std::min(t_soft, std::max(t, car->lo_pred - half_w - nero_cgw::PASS_CLEAR_M - 0.1)));
      }
      // ... and ego drives that line on while the car goes by, until the hold ends: standing objects PASS_LOOK_M past
      // the meeting that need ego further left (sim c24 squeeze_plag v17: the kerb fragment bf50aa, obstacle_stop
      // braked -2.94) are cleared just in time by a second line that ends where the first of them begins, not while
      // the car still comes (v18 moved 0.2 m left at the meeting for fragments 6-10 m past it)
      // (NERO_SOA_CORRIDOR_GIVEWAY_PARKED: with the soft margin: the car is gone there)
      const bool pk = nero_pk::env().on;
      const double s_from = std::max(s_meet, s_stop) + vp.base_link2front;
      for (double s = s_from; s <= s_from + nero_cgw::PASS_LOOK_M; s += nero_cgw::STEP) {
        if (req(s, pk) > tgt + 0.05) {
          if (on_need < 0.0) on_need = s;
          on_shift = std::max(on_shift, req(s, pk));
          on_shift_hard = std::max(on_shift_hard, req(s));
        }
      }
    }
  }
  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED: a coming car that does not clear ego's keep-right body is waited for only where it
  // is cramped (ego as far right as it can leaves it less than its width + 2 side_m beside ego around the meeting)
  // v6 (a): a coming car whose line clears ego's body where it is by no_move_m: no give-way for it (no move, no cap)
  if (
    nero_cr::env().on && nero_cr::env().no_move_m > 0.0 && !replan && car->v > 0.0 &&
    car->lo_pred - (ego_shift + half_w) >= nero_cr::env().no_move_m) {
    nero_cr_defer_id_ = car->id;
    nero_cr_defer_until_ = now + 0.3;
    return false;
  }
  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v7 far, a STANDING car (facing ego) beyond a stop line / junction lanelet that ego
  // reaches first and can still stop at comfortably: ego stops there anyway, the give-way waits until ego is past it or
  // slower than 2 m/s (field #7 replayed: c695 standing 30.5 m out at a junction mouth, the stop line ~22 m ahead ->
  // "wait 7.3 m ahead", 23 m before it). Never for a car before the next stop (#24's corridor: its stop line lies 80 m
  // on; a deferral there by time alone stood the robot for good once obstacle_stop had stopped it, sim c24 stop v7d).
  if (nero_cr::env().on && nero_cr::env().far && !replan && car->v <= 0.0 && v_ego >= 2.0) {
    for (const double d : neroStopsAhead(data)) {
      if (d > 0.0 && d < car->s_near - 1.0 && d - vp.base_link2front >= s_cmf) {
        nero_cr_defer_id_ = car->id;
        nero_cr_defer_until_ = now + 0.3;
        return false;
      }
    }
  }
  bool cr_open = false;
  double cr_room = -1.0;
  if (nero_cr::env().on && nero_tw::env().on && car->v > 0.0 && car->id != nero_cr_late_id_) {
    const double s_m = nero_tw::meet_s(car->s_near, v_ego, car->v);
    double t_r = floor_c;
    double t_r_soft = floor_c;  // NERO_SOA_CORRIDOR_GIVEWAY_PARKED
    for (double s = 0.0; s <= s_m + vp.base_link2front + nero_cgw::STEP; s += nero_cgw::STEP) {
      t_r = std::max(t_r, req(s));
      t_r_soft = std::max(t_r_soft, req(s, true));
    }
    cr_room = 1e9;
    for (double s = std::max(0.0, s_m - 3.0); s <= s_m + 3.0; s += nero_cgw::STEP) {
      cr_room = std::min(cr_room, left_edge(s) - (t_r + half_w));
    }
    // v4 (Ahmed at the realsim drive: "it held the right for a long time"): on an open street the give-way starts only
    // start_s before they meet (the keep-right line + its pass cap for the meeting itself, then back): v3 kept right
    // from first sight 26-34 m out, ~10 s per oncoming car. Re-checked every 0.3 s until then.
    const double cr_ttm0 = nero_cr::ttm(car->s_near, vp.base_link2front, v_ego, car->v);
    if (nero_tw::env().debug) {
      RCLCPP_WARN(
        getLogger(), "[NERO_SOA_CGWD] %s cramped test: room beside ego %.2f m around the meeting (needs %.2f + %.2f), %.1f s "
        "before it%s", car->id.c_str(), cr_room, need, nero_cr::env().open_m, cr_ttm0, replan ? " (re-plan)" : "");
    }
    // v7 far: wherever the comfortable stop for the car is still ahead (cramped or not), no give-way before start_s
    const bool cr_far = nero_cr::env().far && cr_ttm0 > nero_cr::env().start_s &&
                        s_stop >= s_cmf + v_ego * 0.3 + 1.0;
    if (!replan && ((cr_room >= need + nero_cr::env().open_m && cr_ttm0 > nero_cr::env().start_s) || cr_far)) {
      nero_cr_defer_id_ = car->id;
      nero_cr_defer_until_ = now + 0.3;
      return false;
    }
    if (!pass && cr_room >= need + nero_cr::env().open_m) {
      cr_open = true;
      pass = true;
      tgt = std::max(
        t_r, std::min({ego_shift, car->lo_pred - half_w - nero_tw::keep_clear(tw_street) - 0.1, -nero_cgw::KEEP_RIGHT_M}));
      if (replan && (car->id == nero_tw_plan_id_ || nero_cr::env().linger_s > 0.0)) {
        tgt = std::max(t_r, std::min(tgt, nero_cgw_shift_));  // as twoway: never back left for the same car (v6: nor the next)
      }
      if (nero_pk::env().on) {  // NERO_SOA_CORRIDOR_GIVEWAY_PARKED (as the pass above)
        tgt = std::max(tgt, std::min(t_r_soft, std::max(t_r, car->lo_pred - half_w - nero_cgw::PASS_CLEAR_M - 0.1)));
      }
      // ... and as a pass: standing objects PASS_LOOK_M past the meeting that need ego further left get the second line
      const bool pk = nero_pk::env().on;
      const double s_from = std::max(s_m, s_stop) + vp.base_link2front;
      for (double s = s_from; s <= s_from + nero_cgw::PASS_LOOK_M; s += nero_cgw::STEP) {
        if (req(s, pk) > tgt + 0.05) {
          if (on_need < 0.0) on_need = s;
          on_shift = std::max(on_shift, req(s, pk));
          on_shift_hard = std::max(on_shift_hard, req(s));
        }
      }
    }
  }
  // NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED v7 inlane: a standing object past the meeting that ego could only pass out of its
  // own lane (into the oncoming lane the car comes down) gets no second line: ego keeps right and passes the car, the
  // object stays in its path, and obstacle_stop's own stop before it (known from far: soft) holds ego there; after the
  // car the module's own plan takes over (the linger ends for a target that needs a shift). A wait of the give-way's own
  // at the car's latest stop braked -3.4 (sim park10 v7a).
  if (nero_cr::env().on && nero_cr::env().inlane && pass && on_need >= 0.0) {
    const auto lr = neroInLaneShiftLimit(data, true, nero_cgw::IN_LANE_M);
    if (lr && on_shift > lr.value()) {
      RCLCPP_WARN(
        getLogger(), "[NERO_SOA_CGW] %s inlane: a standing object %.1f m ahead needs ego at %.2f, out of its lane (max %.2f): "
        "no second line (obstacle_stop's stop before it)", car->id.c_str(), on_need, on_shift, lr.value());
      on_need = -1.0;
      on_shift = -1e9;
    }
  }
  if (!pass && car->v <= 0.0) {
    // a standing car: as far right as gives it its width + 2 side_m beside ego at the wait place (+ 0.1), at least
    // KEEP_RIGHT_M, never left of where ego is: the rightmost place runs the body toward kerb objects that may only show
    // up on the way (sim c24 early: one seen 2 m before it stranded the robot inside obstacle_stop's margin for good)
    tgt = std::max(tgt, std::min({ego_shift, left_edge(s_wait) - half_w - need - 0.1, -nero_cgw::KEEP_RIGHT_M}));
    room = left_edge(s_wait) - (tgt + half_w);
  }
  const auto stop_pose = nero_mu::calcLongitudinalOffsetPose(ref, getEgoPosition(), s_wait);
  if (!stop_pose) {
    return replan;  // holding: keep the plan there is
  }
  const double d = std::abs(tgt - ego_shift);
  double ease = std::max(nero_ovl::MIN_EASE_DISTANCE, helper_->getNominalAvoidanceDistance(d));
  if (ease > s_wait) {
    ease = std::max(
      nero_ovl::MIN_EASE_DISTANCE, autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                     d, parameters_->lateral_max_jerk_map.back(), std::max(v_ego, 1.0)));
  }
  if (!pass) {
    // the keep-right line ends 1 m before the wait place: a line still under way when ego stands stays undone (sim c24
    // stop v10: planned -0.30 over 4.2 m, stood after 3.3 m at -0.10)
    ease = std::max(nero_ovl::MIN_EASE_DISTANCE, std::min(ease, s_wait - 1.0));
  }
  // the second line (passing): from the keep-right target to on_shift, ending where it is needed, at the module's
  // nominal lateral jerk, shorter only as the room after the first line requires, never above its maximum jerk (sim c24
  // squeeze_plag v19: 9 m at the nominal jerk did not fit before the kerb fragment bf50aa); if even that does not fit,
  // one line to the farther-left target (as v18)
  double on = -1e9, on_start = -1.0, on_len = 0.0;
  if (pass && on_need >= 0.0) {
    const double d_on = std::abs(on_shift - tgt);
    const double soft = autoware::motion_utils::calc_longitudinal_dist_from_jerk(
      d_on, parameters_->lateral_min_jerk_map.front(), std::max(v_ego, 1.0));
    const double sharp = autoware::motion_utils::calc_longitudinal_dist_from_jerk(
      d_on, parameters_->lateral_max_jerk_map.back(), std::max(v_ego, 1.0));
    const double len = std::max({nero_ovl::MIN_EASE_DISTANCE, sharp, std::min(soft, on_need - ease)});
    if (on_need - len >= ease) {
      on = on_shift;
      on_start = on_need - len;
      on_len = len;
    } else {
      tgt = std::max(tgt, nero_pk::env().on ? on_shift_hard : on_shift);
      ease = std::max(nero_ovl::MIN_EASE_DISTANCE, helper_->getNominalAvoidanceDistance(std::abs(tgt - ego_shift)));
      ease = std::min(ease, std::max(nero_ovl::MIN_EASE_DISTANCE, on_need));
    }
  }
  nero_cgw_plan_t_ = now;
  if (nero_tw::env().on) {
    // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: on a street the pass speed from the room the car's line leaves ego's keep-right
    // body; in a corridor corridor_1027's PASS_V
    // ego's body where they meet: a line installed now goes from ego's shift to tgt over ease (else the previous path
    // holds it)
    const double s_m = nero_tw::meet_s(car->s_near, v_ego, car->v);
    const bool new_line = !replan || std::abs(tgt - nero_cgw_shift_) > 0.1 || std::abs(on - nero_cgw_on_) > 0.1;
    const double sh_meet =
      new_line ? ego_shift + (tgt - ego_shift) * std::min(1.0, s_m / std::max(ease, 0.1)) : neroTwShiftAt(s_m);
    const double cap = !pass                                         ? -1.0
                       : cr_open ? nero_cr::open_cap(
                                     car->lo_pred - (sh_meet + half_w),
                                     nero_cr::ttm(car->s_near, vp.base_link2front, v_ego, car->v))
                       : tw_street ? nero_tw::pass_cap(car->lo_pred - (sh_meet + half_w))
                                   : nero_cgw::PASS_V;
    if (cr_open && (!nero_cr_open_ || std::abs(cap - nero_tw_cap_) > 0.05 || !replan)) {
      RCLCPP_WARN(
        getLogger(), "[NERO_SOA_CGW] %s cramped: no (room beside ego %.2f m where they meet, needs %.2f + %.2f): keep right "
        "%.2f, no wait, its line %.2f m off ego's body: %s %.2f m/s", car->id.c_str(), cr_room, need, nero_cr::env().open_m, tgt,
        car->lo_pred - (sh_meet + half_w), cap < 0.0 ? "no slow-down" : "pass at most", cap);
    }
    nero_cr_open_ = cr_open;
    if (!cr_open && pass && (std::abs(cap - nero_tw_cap_) > 0.05 || tw_street != nero_tw_street_ || !nero_cgw_pass_ || !replan)) {
      RCLCPP_WARN(
        getLogger(), "[NERO_SOA_CGW] %s twoway: %s (its lane's room %.2f m, needs %.2f), its line %.2f m off ego's "
        "body where they meet (%.2f, keep right %.2f): %s %.2f m/s", car->id.c_str(), tw_street ? "a street" : "a corridor",
        tw_room, car->width + nero_cgw::SQUEEZE_M, car->lo_pred - (sh_meet + half_w), sh_meet, tgt,
        cap < 0.0 ? "no slow-down, keep right only" : "pass at most", cap);
    }
    nero_tw_cap_ = cap;
    nero_tw_street_ = tw_street;
    nero_tw_plan_id_ = car->id;
  }
  if (replan) {
    // the line only when the target moved; the wait place only ever back toward ego (or a switch to / from passing)
    const bool moved = std::abs(tgt - nero_cgw_shift_) > 0.1 || std::abs(on - nero_cgw_on_) > 0.1;
    if (moved) {
      nero_cgw_start_ = true;
      nero_cgw_shift_ = tgt;
      nero_cgw_ease_ = ease;
      nero_cgw_on_ = on;
      nero_cgw_on_start_ = on_start;
      nero_cgw_on_len_ = on_len;
    }
    const double s_old = nero_cgw_stop_pose_ ? nero_mu::calcSignedArcLength(
                                                 ref, getEgoPosition(), nero_cgw_stop_pose_->position)
                                             : 1e9;
    if (pass != nero_cgw_pass_ || (!pass && s_wait < s_old)) {
      nero_cgw_stop_pose_ = stop_pose.value();
    }
    if (moved || pass != nero_cgw_pass_) {
      RCLCPP_WARN(
        getLogger(), "[NERO_SOA_CGW] %s re-plan: keep right %.2f m (ego %.2f) within %.1f m, %s %.1f m ahead; v %.2f",
        car->id.c_str(), tgt, ego_shift, ease, pass ? "pass slowly from" : "wait", s_wait, v_ego);
    }
    nero_cgw_pass_ = pass;
    return true;
  }
  nero_cgw_active_ = true;
  nero_cgw_start_ = true;
  nero_cgw_pass_ = pass;
  nero_cgw_shift_ = tgt;
  nero_cgw_ease_ = ease;
  nero_cgw_on_ = on;
  nero_cgw_on_start_ = on_start;
  nero_cgw_on_len_ = on_len;
  nero_cgw_stop_pose_ = stop_pose.value();
  nero_cgw_id_ = car->id;
  nero_cgw_gone_since_ = nero_cgw_still_since_ = -1.0;
  nero_cgw_seen_.clear();
  nero_cgw_seen_t_ = -1.0;
  nero_cgw_back_past_.reset();
  RCLCPP_WARN(
    getLogger(),
    "[NERO_SOA_CGW] %s %s %.1f m ahead (lat %.2f..%.2f, meets ego at %.2f, %.1f m/s toward ego): keep right %.2f m (ego "
    "%.2f) within %.1f m, %s %.1f m ahead (latest %.1f), room beside %.2f m (needs %.2f); v %.2f",
    car->id.c_str(), car->v > 0.0 ? "coming" : "standing", car->s_near, car->lat_lo, car->lat_hi, car->lo_pred, car->v,
    tgt, ego_shift, ease, pass ? "it clears ego: pass it slowly, no stop, from" : "wait", s_wait, s_stop, room, need,
    v_ego);
  return true;
}

std::array<double, 4> StaticObstacleAvoidanceModule::neroCgwBox(
  const AvoidancePlanningData & data, const std::vector<geometry_msgs::msg::Point> & corners) const
{
  // every corner on the segment of the box's centre (as the plan's own objects): a corner's own nearest segment can lie
  // on a far part of a path that comes back near it (sim c24 stop v15: a remembered box ended 84706.9 m ahead)
  const auto & ref = data.reference_path.points;
  const auto & arc = data.arclength_from_ego;
  std::array<double, 4> b{1e9, -1e9, 1e9, -1e9};
  if (corners.empty() || ref.size() < 2 || arc.size() != ref.size()) return b;
  geometry_msgs::msg::Point c0;
  for (const auto & p : corners) {
    c0.x += p.x / corners.size();
    c0.y += p.y / corners.size();
  }
  const size_t seg = nero_cgw::seg_of(ref, c0);
  for (const auto & p : corners) {
    const double s = arc.at(seg) + nero_mu::calcLongitudinalOffsetToSegment(ref, seg, p);
    const double l = nero_mu::calcLateralOffset(ref, p, seg);
    // a degenerate segment (two equal points: the offset divides by its length) gives nonsense (sim c24 squeeze v16:
    // far 1.2e19 held the way back 20 s): such a box counts as out of reach
    if (!std::isfinite(s) || !std::isfinite(l) || std::abs(s) > 1.0e4 || std::abs(l) > 1.0e3) {
      return {1e9, -1e9, 1e9, -1e9};
    }
    b[0] = std::min(b[0], s);
    b[1] = std::max(b[1], s);
    b[2] = std::min(b[2], l);
    b[3] = std::max(b[3], l);
  }
  return b;
}

void StaticObstacleAvoidanceModule::neroCgwRemember(const AvoidancePlanningData & data) const
{
  // NERO_SOA_CORRIDOR_GIVEWAY: while it holds the module plans no line of its own, so a standing object on ego's right
  // that is published only now (sim c24: the kerb fragment 8866c2, seen 3 times from 16-19 m) would be gone from the
  // module's plan at the hand-back; keep its box (map frame) until the hold ends
  const auto & ref = data.reference_path.points;
  const auto & arc = data.arclength_from_ego;
  if (ref.size() < 2 || arc.size() != ref.size() || !planner_data_->dynamic_object) return;
  const auto & vp = planner_data_->parameters;
  // NERO_SOA_PROJ_FAST: the same projections without a path copy per call (nero_proj.hpp)
  std::optional<nero_proj::Proj<std::decay_t<decltype(ref)>>> proj;
  if (nero_proj::fast()) proj.emplace(ref);
  const auto * pj = proj ? &proj.value() : nullptr;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(tw.x, tw.y) >= nero_cgw::STANDING_V) continue;
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%02x%02x", o.object_id.uuid[0], o.object_id.uuid[1]);
    if (nero_cgw_id_ == buf) continue;
    const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(c.x - getEgoPosition().x, c.y - getEgoPosition().y) > nero_cgw::HORIZON) continue;
    const size_t seg = nero_cgw::seg_of(ref, c, pj);
    const double lat_c = pj ? pj->lateral(c, seg) : nero_mu::calcLateralOffset(ref, c, seg);
    const double s_c =
      arc.at(seg) + (pj ? pj->lonToSegment(seg, c) : nero_mu::calcLongitudinalOffsetToSegment(ref, seg, c));
    if (lat_c >= 0.0 || s_c < -vp.base_link2rear) continue;
    NeroCgwSeen m;
    // the polygon held in a variable: a range-for over .outer() of the temporary read freed memory (the corners were
    // garbage: the hand-back lost the kerb fragment 8866c2, sim c24 squeeze v20)
    const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    for (const auto & q : poly.outer()) {
      m.corners.push_back(autoware_utils::create_point(q.x(), q.y(), 0.0));
    }
    m.margin = (utils::getHighestProbLabel(o.classification) == ObjectClassification::UNKNOWN ? 0.3 : 0.1) +
               nero_cgw::LAT_EXTRA;
    nero_cgw_seen_[std::string(o.object_id.uuid.begin(), o.object_id.uuid.end())] = m;
  }
}

void StaticObstacleAvoidanceModule::neroTwStillUpdate() const
{
  // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: standing UNKNOWNs of a solid height near ego: since when they stand still where
  // first seen standing (a car's own front fragment comes and goes, or moves along with it)
  const double now = clock_->now().seconds();
  const auto & e = nero_tw::env();
  for (const auto & q : planner_data_->dynamic_object->objects) {
    if (utils::getHighestProbLabel(q.classification) != ObjectClassification::UNKNOWN || q.shape.dimensions.z < e.row_h) {
      continue;
    }
    const auto & qt = q.kinematics.initial_twist_with_covariance.twist.linear;
    const auto & qc = q.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(qc.x - getEgoPosition().x, qc.y - getEgoPosition().y) > nero_cgw::HORIZON + 10.0) continue;
    const std::string k(q.object_id.uuid.begin(), q.object_id.uuid.end());
    if (std::hypot(qt.x, qt.y) >= nero_cgw::STANDING_V) {
      nero_tw_still_[k] = {1e18, qc.x, qc.y, now};  // moving: not standing still
      continue;
    }
    auto it = nero_tw_still_.find(k);
    if (
      it == nero_tw_still_.end() || it->second[0] > 1e17 ||
      std::hypot(qc.x - it->second[1], qc.y - it->second[2]) > nero_tw::ROW_STILL_M) {
      nero_tw_still_[k] = {now, qc.x, qc.y, now};
    } else {
      it->second[3] = now;
    }
  }
  for (auto it = nero_tw_still_.begin(); it != nero_tw_still_.end();) {
    it = now - it->second[3] > 2.0 ? nero_tw_still_.erase(it) : std::next(it);
  }
}

double StaticObstacleAvoidanceModule::neroTwShiftAt(const double s) const
{
  const auto & sp = helper_->getPreviousSplineShiftPath();
  if (sp.path.points.empty() || sp.shift_length.size() != sp.path.points.size()) {
    return nero_cgw_shift_;
  }
  const size_t i0 = planner_data_->findEgoIndex(sp.path.points);
  double d = 0.0;
  for (size_t i = i0 + 1; i < sp.path.points.size(); ++i) {
    d += autoware_utils::calc_distance2d(sp.path.points.at(i - 1), sp.path.points.at(i));
    if (d >= s) return sp.shift_length.at(i);
  }
  return sp.shift_length.back();
}

bool StaticObstacleAvoidanceModule::neroTwRowObject(const autoware_perception_msgs::msg::PredictedObject & q) const
{
  // NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: may this standing object push a coming car into ego's lane (its parked row)?
  if (utils::getHighestProbLabel(q.classification) != ObjectClassification::UNKNOWN) {
    return true;  // vehicles (and pedestrians / bicycles) as before
  }
  const auto & e = nero_tw::env();
  // its length along ego's heading (the street here): a parked vehicle's box, not a car's front face or a bump
  const double d = tf2::getYaw(q.kinematics.initial_pose_with_covariance.pose.orientation) -
                   tf2::getYaw(getEgoPose().orientation);
  const double len = std::abs(q.shape.dimensions.x * std::cos(d)) + std::abs(q.shape.dimensions.y * std::sin(d));
  if (len >= e.row_len) {
    return true;
  }
  if (q.shape.dimensions.z < e.row_h) {
    return false;
  }
  const auto it = nero_tw_still_.find(std::string(q.object_id.uuid.begin(), q.object_id.uuid.end()));
  return it != nero_tw_still_.end() && clock_->now().seconds() - it->second[0] >= nero_tw::ROW_STILL_S;
}

void StaticObstacleAvoidanceModule::neroTwDebugCand(
  const AvoidancePlanningData & data, const autoware_perception_msgs::msg::PredictedObject & o, const std::string & id,
  const double s_near, const double lo, const double hi, const double v, const double lane_left, const double e_hi,
  const bool beside) const
{
  // NERO_SOA_CORRIDOR_GIVEWAY_DEBUG=1 (log only): a coming candidate, and the standing object on its side the parked-row
  // prediction takes (corridor_1027's rule / the twoway rule) with the car's predicted lowest edge
  double lo_car = lo, lo_tw = lo;
  std::string row_car = "-", row_tw = "-";
  for (const auto & q : planner_data_->dynamic_object->objects) {
    const auto & qt = q.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(qt.x, qt.y) >= nero_cgw::STANDING_V) continue;
    const auto & qc = q.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(qc.x - getEgoPosition().x, qc.y - getEgoPosition().y) > s_near + 10.0) continue;
    const auto poly = autoware_utils::to_polygon2d(q.kinematics.initial_pose_with_covariance.pose, q.shape);
    std::vector<geometry_msgs::msg::Point> cs;
    for (const auto & p : poly.outer()) cs.push_back(autoware_utils::create_point(p.x(), p.y(), 0.0));
    const auto b = neroCgwBox(data, cs);
    if (0.5 * (b[2] + b[3]) <= lane_left || b[1] < 0.0 || b[0] > s_near) continue;
    const double p = b[2] - o.shape.dimensions.y - nero_cgw::SQUEEZE_M;
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%02x%02x", q.object_id.uuid[0], q.object_id.uuid[1]);
    if (p < lo_car) {
      lo_car = p;
      row_car = buf;
    }
    if (p < lo_tw && neroTwRowObject(q)) {
      lo_tw = p;
      row_tw = buf;
    }
  }
  RCLCPP_WARN(
    getLogger(),
    "[NERO_SOA_CGWD] %s label %d v %.2f s %.1f lat %.2f..%.2f lane_left %.2f e_hi %.2f beside %d | row %s -> %.2f, "
    "twoway %s -> %.2f",
    id.c_str(), static_cast<int>(utils::getHighestProbLabel(o.classification)), v, s_near, lo, hi, lane_left, e_hi,
    beside, row_car.c_str(), lo_car, row_tw.c_str(), lo_tw);
}

void StaticObstacleAvoidanceModule::neroInsertCgwStop(ShiftedPath & shifted_path) const
{
  const double v = getEgoSpeed();
  if (nero_cgw_pass_) {
    // a coming car that clears ego's keep-right body: at most PASS_V while it comes, reached at the comfortable decel
    // (NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY: at most the cap from the room it leaves; none: keep right only)
    const double v_pass = nero_tw::env().on ? nero_tw_cap_ : nero_cgw::PASS_V;
    if (v_pass < 0.0) {
      return;
    }
    PoseWithDetailOpt unused;
    const double d = std::max(0.5, (v * v - v_pass * v_pass) / (2.0 * nero_cgw::env().decel));
    utils::static_obstacle_avoidance::insertDecelPoint(getEgoPosition(), d, v_pass, shifted_path.path, unused);
    return;
  }
  if (!nero_cgw_stop_pose_) {
    return;
  }
  double dist = nero_mu::calcSignedArcLength(
    shifted_path.path.points, getEgoPosition(), nero_cgw_stop_pose_->position);
  dist = std::max(dist, std::max(0.3, v * v / (2.0 * nero_cgw::STOP_DECEL)));
  utils::static_obstacle_avoidance::insertDecelPoint(getEgoPosition(), dist, 0.0, shifted_path.path, stop_pose_);
}

std::optional<double> StaticObstacleAvoidanceModule::neroBlockedPassShift(
  const AvoidancePlanningData & data, const bool left, int * n_out) const
{
  const auto & be = nero_bp::env();
  const double half_w = 0.5 * planner_data_->parameters.vehicle_width;
  const double sign = left ? 1.0 : -1.0;
  double need = 0.0;
  int n = 0;
  for (const auto & t : data.target_objects) {
    if (!t.avoid_required || t.overhang_points.empty()) continue;
    if (t.longitudinal > be.range || t.longitudinal + t.length < -planner_data_->parameters.base_link2rear) continue;
    if (utils::static_obstacle_avoidance::isOnRight(t) != left) continue;  // an object on the right is passed on the left
    const auto & op = parameters_->object_parameters.at(utils::getHighestProbLabel(t.object.classification));
    const double hard = t.is_parked ? op.lateral_hard_margin_for_parked_vehicle : op.lateral_hard_margin;
    const double sh = helper_->getShiftLength(t, utils::static_obstacle_avoidance::isOnRight(t), half_w + hard + be.extra);
    need = std::max(need, sign * sh);
    ++n;
  }
  if (n_out) *n_out = n;
  const auto lim = neroInLaneShiftLimit(data, left, -be.over);
  if (n == 0 || !lim || need <= 0.0 || need > lim.value()) return std::nullopt;
  return need;
}

std::optional<std::string> StaticObstacleAvoidanceModule::neroBlockerClosesLane(
  const AvoidancePlanningData & data, const bool left) const
{
  // izparked-3 2026-11-22 (A1 run 1122-023613): the junction car (one car, field ids 6bfc > 1001 > 1b06 > b207 > 2809, waiting
  // in a side-road mouth on the right with its nose in the robot's 2.6 m lane, 0.41-0.90 m left to the centre line) was the
  // corridor blocker; the slow pass took the robot past the nose-in target and on to it, where it crept by at 0.157 m (the
  // RCL hold, obstacle_stop's 0.1 m) and the car then pulled out into it. A blocker that leaves no room in the lane (body at
  // most `over` past the line) with its own hard margin + extra truly blocks the way: the stock wait (field: the robot waited
  // at the target, the car pulled out after 12 s).
  const auto & ref = data.reference_path.points;
  if (nero_bp_latched_) {
    return nero_corridor_blocker_ + " is still at the place of the blocker that closed the lane";
  }
  if (!planner_data_->dynamic_object || ref.size() < 2) return std::nullopt;
  const auto sp = nero_corridor_blocker_.rfind(' ');
  unsigned b0 = 0, b1 = 0;
  if (sp == std::string::npos || std::sscanf(nero_corridor_blocker_.c_str() + sp + 1, "%2x%2x", &b0, &b1) != 2) {
    return std::nullopt;
  }
  const auto & be = nero_bp::env();
  const double hw = 0.5 * planner_data_->parameters.vehicle_width;
  const double sign = left ? 1.0 : -1.0;
  const PredictedObject * found = nullptr;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    if (o.object_id.uuid[0] == b0 && o.object_id.uuid[1] == b1) {
      found = &o;
      break;
    }
  }
  if (found) {
    const auto & o = *found;
    // its lateral extent, + toward the pass side, in the frame of the reference pose nearest to it (one path scan per
    // cycle, no path helper per polygon point: nero_lint)
    const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
    const auto idx = autoware::motion_utils::findNearestIndex(ref, c);
    const auto & rp = ref.at(idx).point.pose;
    const double ryaw = tf2::getYaw(rp.orientation);
    const double cy = std::cos(ryaw), sy = std::sin(ryaw);
    const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
    double lo = 1e9, hi = -1e9;
    for (const auto & q : poly.outer()) {
      const double l = sign * (-sy * (q.x() - rp.position.x) + cy * (q.y() - rp.position.y));
      lo = std::min(lo, l);
      hi = std::max(hi, l);
    }
    lanelet::ConstLanelet ll;
    if (!nero_geom_fast::getClosestLanelet(data.current_lanelets, rp, &ll)) return std::nullopt;
    const auto bp = left ? ll.leftBound2d() : ll.rightBound2d();
    const auto bo = left ? ll.rightBound2d() : ll.leftBound2d();
    if (bp.size() < 2 || bo.size() < 2) return std::nullopt;
    const lanelet::BasicPoint2d p{rp.position.x, rp.position.y};
    const double d_pass = boost::geometry::distance(p, bp.basicLineString());
    const double d_other = boost::geometry::distance(p, bo.basicLineString());
    const auto & op = parameters_->object_parameters.at(utils::getHighestProbLabel(o.classification));
    const double m = op.lateral_hard_margin + be.extra;
    const double a = -(d_other - hw);      // ego's centre: furthest to the other side, body inside the lane
    const double b = d_pass + be.over - hw;  // ... furthest to the pass side, body at most `over` past the line
    if (a <= lo - hw - m || b >= hi + hw + m) return std::nullopt;  // a way past it on one side or the other
    nero_bp_place_ = c;  // the latch: neroBlockedPassLatch keeps the wait while a vehicle is still here
    nero_bp_place_t_ = clock_->now().seconds();
    nero_bp_clear_since_ = -1.0;
    // the stop before it (neroInsertBlockerStop): its corner nearest along the path
    if (!nero_bp_stop_pt_) {
      RCLCPP_WARN(getLogger(), "[NERO_SOA_BLOCKED_PASS] %s closes the lane: the stop goes before it", nero_corridor_blocker_.c_str());
    }
    nero_bp_stop_pt_ = neroNearCorner(rp, poly);
    nero_bp_stop_place_ = c;
    nero_bp_stop_left_ = left;
    nero_bp_stop_clear_since_ = -1.0;
    char buf[160];
    std::snprintf(
      buf, sizeof(buf), "%s closes the lane: past it on the pass side needs %.2f m, line + %.2f gives %.2f m",
      nero_corridor_blocker_.c_str(), hi + hw + m, be.over, b);
    return std::string(buf);
  }
  return std::nullopt;
}

void StaticObstacleAvoidanceModule::neroBlockedPassLatch(const AvoidancePlanningData & data) const
{
  // izparked-3 (A1 sim 1122-031459 t 19-24): the robot set off the moment the car that closed the lane started to pull out
  // (a moving car is no corridor blocker); that car came toward it, the oncoming pause cut the shift and obstacle_stop
  // braked on the nose-in target's corner (-1.66, 1 s -1.06). The wait now holds while a vehicle is still within PLACE_M of
  // the place of the blocker that closed the lane (at most LATCH_S after it last did), if the pass still needs the line.
  constexpr double LATCH_S = 30.0;
  constexpr double PLACE_M = 6.0;
  nero_bp_latched_ = false;
  if (!nero_bp::env().on || !nero_bp_place_) return;
  const double now = clock_->now().seconds();
  if (now - nero_bp_place_t_ > LATCH_S) {
    RCLCPP_WARN(getLogger(), "[NERO_SOA_BLOCKED_PASS] latch released: %.0f s since the lane was closed", LATCH_S);
    nero_bp_place_.reset();
    nero_bp_clear_since_ = -1.0;
    return;
  }
  if (!nero_corridor_blocker_.empty() || !planner_data_->dynamic_object) return;  // a blocker this cycle: judged as such
  const auto & ref = data.reference_path.points;
  if (ref.size() < 2 || nero_mu::calcSignedArcLength(ref, getEgoPosition(), nero_bp_place_.value()) < 0.0) {
    nero_bp_place_.reset();  // the place is behind the robot
    nero_bp_clear_since_ = -1.0;
    return;
  }
  // only while the planned pass still takes the body over the line (as neroCorridorBlocker)
  const auto & sp = data.candidate_path.path.points.empty() ? helper_->getPreviousSplineShiftPath() : data.candidate_path;
  if (sp.path.points.empty() || sp.shift_length.size() != sp.path.points.size()) return;
  double max_shift = 0.0;
  for (size_t i = planner_data_->findEgoIndex(sp.path.points); i < sp.path.points.size(); ++i) {
    if (std::abs(sp.shift_length.at(i)) > std::abs(max_shift)) max_shift = sp.shift_length.at(i);
  }
  const auto room = neroInLaneShiftLimit(data, max_shift > 0.0, 0.0);
  if (!room || std::abs(max_shift) <= room.value()) return;
  const auto & pl = nero_bp_place_.value();
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto label = utils::getHighestProbLabel(o.classification);
    if (
      label != ObjectClassification::CAR && label != ObjectClassification::TRUCK && label != ObjectClassification::BUS &&
      label != ObjectClassification::TRAILER && label != ObjectClassification::MOTORCYCLE) {
      continue;
    }
    const auto & p = o.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(p.x - pl.x, p.y - pl.y) > PLACE_M) continue;
    char buf[48];
    std::snprintf(buf, sizeof(buf), "vehicle %02x%02x", o.object_id.uuid[0], o.object_id.uuid[1]);
    nero_corridor_blocker_ = buf;
    nero_bp_latched_ = true;
    nero_bp_clear_since_ = -1.0;
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000,
      "[NERO_SOA_BLOCKED_PASS] %s (v %.1f) is still at the place of the blocker that closed the lane %.1f s ago: wait",
      buf, std::hypot(tw.x, tw.y), now - nero_bp_place_t_);
    return;
  }
  // released once the place has been clear for CLEAR_S (a track id switch leaves the place empty for up to 1.2 s: capture A1
  // 18:47, 6bfc > 1001 > 1b06 > b207 > 2809)
  constexpr double CLEAR_S = 1.5;
  if (nero_bp_clear_since_ < 0.0) nero_bp_clear_since_ = now;
  if (now - nero_bp_clear_since_ < CLEAR_S) {
    nero_corridor_blocker_ = "place clear for < 1.5 s";
    nero_bp_latched_ = true;
    return;
  }
  RCLCPP_WARN(
    getLogger(), "[NERO_SOA_BLOCKED_PASS] the place of the blocker that closed the lane is clear for %.1f s: released",
    CLEAR_S);
  nero_bp_place_.reset();
  nero_bp_clear_since_ = -1.0;
}

geometry_msgs::msg::Point StaticObstacleAvoidanceModule::neroNearCorner(
  const geometry_msgs::msg::Pose & ref_pose, const autoware_utils::Polygon2d & poly) const
{
  // the polygon point nearest along the reference pose's heading
  const double yaw = tf2::getYaw(ref_pose.orientation);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  double best = 1e18;
  geometry_msgs::msg::Point out = ref_pose.position;
  for (const auto & q : poly.outer()) {
    const double s = cy * (q.x() - ref_pose.position.x) + sy * (q.y() - ref_pose.position.y);
    if (s < best) {
      best = s;
      out = autoware_utils::create_point(q.x(), q.y(), ref_pose.position.z);
    }
  }
  return out;
}

bool StaticObstacleAvoidanceModule::neroObjClosesLane(
  const AvoidancePlanningData & data, const PredictedObject & o, const bool left,
  geometry_msgs::msg::Point * near_pt) const
{
  // the same test as neroBlockerClosesLane, for one object
  const auto & ref = data.reference_path.points;
  if (ref.size() < 2) return false;
  const auto & be = nero_bp::env();
  const double hw = 0.5 * planner_data_->parameters.vehicle_width;
  const double sign = left ? 1.0 : -1.0;
  const auto & c = o.kinematics.initial_pose_with_covariance.pose.position;
  const auto idx = autoware::motion_utils::findNearestIndex(ref, c);
  const auto & rp = ref.at(idx).point.pose;
  const double ryaw = tf2::getYaw(rp.orientation);
  const double cy = std::cos(ryaw), sy = std::sin(ryaw);
  const auto poly = autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape);
  double lo = 1e9, hi = -1e9;
  for (const auto & q : poly.outer()) {
    const double l = sign * (-sy * (q.x() - rp.position.x) + cy * (q.y() - rp.position.y));
    lo = std::min(lo, l);
    hi = std::max(hi, l);
  }
  lanelet::ConstLanelet ll;
  if (!nero_geom_fast::getClosestLanelet(data.current_lanelets, rp, &ll)) return false;
  const auto bp = left ? ll.leftBound2d() : ll.rightBound2d();
  const auto bo = left ? ll.rightBound2d() : ll.leftBound2d();
  if (bp.size() < 2 || bo.size() < 2) return false;
  const lanelet::BasicPoint2d p{rp.position.x, rp.position.y};
  const double d_pass = boost::geometry::distance(p, bp.basicLineString());
  const double d_other = boost::geometry::distance(p, bo.basicLineString());
  const auto & op = parameters_->object_parameters.at(utils::getHighestProbLabel(o.classification));
  const double m = op.lateral_hard_margin + be.extra;
  if (-(d_other - hw) <= lo - hw - m || d_pass + be.over - hw >= hi + hw + m) return false;
  if (near_pt) *near_pt = neroNearCorner(rp, poly);
  return true;
}

void StaticObstacleAvoidanceModule::neroInsertBlockerStop(ShiftedPath & shifted_path) const
{
  // izparked-3 05:2x (Ahmed on the A1 sim: "it stopped for 13 seconds before doing the go around ??"; his default: wait
  // rather than pass a standing vehicle closer than 0.4 m): the targets are passed slowly as before, and the robot stops
  // STOP_GAP before the blocker that closes the lane (it cannot be passed within line + over with its hard margin + extra),
  // in its lane, while a vehicle is still at that place (a standing one that closes the lane, or one pulling out), and goes
  // once the place has been clear for CLEAR_S (or what stands there no longer closes the lane).
  constexpr double PLACE_M = 6.0;
  constexpr double CLEAR_S = 1.5;
  constexpr double STOP_GAP = 4.0;  // 2.0: a car pulling out of that place toward ego met it at 1.4 m/s (sim 1122-053537: -1.07)
  if (!nero_bp::env().on || !nero_bp_stop_pt_ || !nero_bp_stop_place_ || !planner_data_->dynamic_object) return;
  const auto & data = avoid_data_;
  const auto & pts = shifted_path.path.points;
  if (pts.size() < 2) return;
  const double now = clock_->now().seconds();
  const auto release = [&](const char * why) {
    RCLCPP_WARN(getLogger(), "[NERO_SOA_BLOCKED_PASS] the stop before the blocker that closed the lane is released: %s", why);
    nero_bp_stop_pt_.reset();
    nero_bp_stop_place_.reset();
    nero_bp_stop_clear_since_ = -1.0;
  };
  const double d_pt = nero_mu::calcSignedArcLength(pts, getEgoPosition(), nero_bp_stop_pt_.value());
  if (d_pt < planner_data_->parameters.base_link2front) {
    release("ego is at / past it");
    return;
  }
  const auto & pl = nero_bp_stop_place_.value();
  // the path's heading at the stop corner: a corner nearer along the path is one behind it in that heading (no path helper
  // per object: nero_lint)
  const auto & sp0 = pts.at(autoware::motion_utils::findNearestIndex(pts, nero_bp_stop_pt_.value())).point.pose;
  const double hy = tf2::getYaw(sp0.orientation);
  const double hc = std::cos(hy), hs = std::sin(hy);
  bool moving = false, closing = false, standing_open = false;
  std::string who;
  for (const auto & o : planner_data_->dynamic_object->objects) {
    const auto label = utils::getHighestProbLabel(o.classification);
    if (
      label != ObjectClassification::CAR && label != ObjectClassification::TRUCK && label != ObjectClassification::BUS &&
      label != ObjectClassification::TRAILER && label != ObjectClassification::MOTORCYCLE) {
      continue;
    }
    const auto & p = o.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(p.x - pl.x, p.y - pl.y) > PLACE_M) continue;
    char buf[48];
    std::snprintf(buf, sizeof(buf), "vehicle %02x%02x", o.object_id.uuid[0], o.object_id.uuid[1]);
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(tw.x, tw.y) >= 0.5) {
      moving = true;
      who = buf;
      continue;
    }
    geometry_msgs::msg::Point np;
    if (neroObjClosesLane(data, o, nero_bp_stop_left_, &np)) {
      closing = true;
      who = buf;
      // the nearest corner along the path of what closes the lane now
      const auto & cur = nero_bp_stop_pt_.value();
      if (hc * (np.x - cur.x) + hs * (np.y - cur.y) < 0.0) nero_bp_stop_pt_ = np;
    } else {
      standing_open = true;
    }
  }
  if (moving || closing) {
    nero_bp_stop_clear_since_ = -1.0;
  } else if (standing_open) {
    release("what stands there no longer closes the lane");
    return;
  } else {
    if (nero_bp_stop_clear_since_ < 0.0) nero_bp_stop_clear_since_ = now;
    if (now - nero_bp_stop_clear_since_ >= CLEAR_S) {
      release("the place is clear for 1.5 s");
      return;
    }
    who = "place clear < 1.5 s";
  }
  const double d_new = nero_mu::calcSignedArcLength(pts, getEgoPosition(), nero_bp_stop_pt_.value());
  const double d_stop = std::max(0.0, d_new - planner_data_->parameters.base_link2front - STOP_GAP);
  utils::static_obstacle_avoidance::insertDecelPoint(getEgoPosition(), d_stop, 0.0, shifted_path.path, stop_pose_);
  RCLCPP_WARN_THROTTLE(
    getLogger(), *clock_, 1000, "[NERO_SOA_BLOCKED_PASS] stop %.1f m ahead before %s (%s): wait", d_stop, who.c_str(),
    moving ? "pulling out / moving at the place" : (closing ? "it closes the lane" : "just left"));
}

void StaticObstacleAvoidanceModule::neroInsertPauseStop(ShiftedPath & shifted_path) const
{
  const auto & data = avoid_data_;
  const auto target_distance = neroPauseTargetDistance(data);
  if (!target_distance) {
    return;
  }
  if (nero_pause_pass_ && !nero_side_pause_) {  // NERO_SOA_BLOCKED_PASS: no stop, v_pass from where the stop would have been
    // izparked-3: never sooner than a 0.8 m/s2 slow-down from ego's speed (route 1122-025244 t 31.1: the pass decided with the
    // target beside ego put v_pass at the robot: 3.6 -> 1.4 m/s at -2.5 m/s2)
    const double v = getEgoSpeed();
    const double vp = nero_bp::env().v_pass;
    const double d_soft = v > vp ? (v * v - vp * vp) / (2.0 * 0.8) : 0.0;
    const double d_slow = std::max(
      d_soft,
      std::max(0.0, target_distance.value() - planner_data_->parameters.base_link2front - nero_ovl::BESIDE_MARGIN));
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), d_slow, nero_bp::env().v_pass, shifted_path.path, stop_pose_);
    return;
  }
  if (nero_side_pause_) {  // NERO_SOA_SIDE_LANE: no stop while the hold keeps the hard margin, else at its stop point
    if (nero_side_pass_ || !nero_side_stop_) {
      return;
    }
    const double d_max =
      target_distance.value() - planner_data_->parameters.base_link2front - nero_ovl::BESIDE_MARGIN;
    const double d_pt =
      nero_mu::calcSignedArcLength(shifted_path.path.points, getEgoPosition(), nero_side_stop_.value());
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), std::max(0.0, std::min(d_pt, d_max)), 0.0, shifted_path.path, stop_pose_);
    return;
  }
  const auto stop_distance =
    std::max(0.0, target_distance.value() - planner_data_->parameters.base_link2front - nero_ovl::BESIDE_MARGIN);
  utils::static_obstacle_avoidance::insertDecelPoint(
    getEgoPosition(), stop_distance, 0.0, shifted_path.path, stop_pose_);
}

bool StaticObstacleAvoidanceModule::keepsRoomToWhoStands(const ShiftedPath & way) const
{
  if (gone_round_.empty() || !ruler_) return true;
  // [m] the way is laid on levels rounded to 0.1 m (quantize_size), up to half of that short, and the edge of who stands moves by 0.04 to
  // 0.06 m from one list to the next (95 %, the block at the wall's end, 28 Dec 2026, 14:52 and 16:45, 310 lists)
  constexpr double TOLERANCE = 0.05 + 0.05;
  if (utils::static_obstacle_avoidance::keepsRoomToWhoStands(
        way.shift_length, avoid_data_.arclength_from_ego, avoid_data_.ego_closest_path_index, gone_round_, *ruler_,
        planner_data_->parameters, parameters_, TOLERANCE)) {
    return true;
  }
  RCLCPP_INFO_THROTTLE(getLogger(), *clock_, 500, "unsafe: the way has less than the least room to somebody who stands beside it");
  return false;
}

bool StaticObstacleAvoidanceModule::isSafePath(
  ShiftedPath & shifted_path, [[maybe_unused]] DebugData & debug) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & p = planner_data_->parameters;
  nero_side_unsafe_ = false;  // NERO_SOA_SIDE_LANE: set below when A's object fails
  nero_unsafe_id_.clear();    // NERO_SOA_HOLD_CROSSING: set below when an object fails
  nero_unsafe_crossing_ = false;

  if (force_deactivated_) {
    return false;
  }

  if (!parameters_->enable_safety_check) {
    return true;  // if safety check is disabled, it always return safe.
  }

  const auto ego_idx = planner_data_->findEgoIndex(shifted_path.path.points);

  const auto has_left_shift = [&]() {
    for (size_t i = ego_idx; i < shifted_path.shift_length.size(); i++) {
      const auto length = shifted_path.shift_length.at(i);

      if (parameters_->lateral_execution_threshold < length) {
        return true;
      }
    }

    return false;
  }();

  const auto has_right_shift = [&]() {
    for (size_t i = ego_idx; i < shifted_path.shift_length.size(); i++) {
      const auto length = shifted_path.shift_length.at(i);

      if (parameters_->lateral_execution_threshold < -1.0 * length) {
        return true;
      }
    }

    return false;
  }();

  // NERO_SOA_SIDE_LANE: where the planned body goes decides the side check (A / B); known before any early return
  const bool nero_side_on = nero_side::cfg().on;
  if (nero_side_on && !has_left_shift && !has_right_shift) {
    nero_side_plan_out_ = false;
  }
  const bool nero_plan_out =
    nero_side_on && (has_left_shift || has_right_shift) && neroPlanLeavesLane(shifted_path, true);

  if (!has_left_shift && !has_right_shift) {
    return true;
  }

  if (!keepsRoomToWhoStands(shifted_path)) {
    safe_count_ = 0;
    return false;
  }

  const auto hysteresis_factor = safe_ ? 1.0 : parameters_->hysteresis_factor_expand_rate;

  const auto safety_check_target_objects =
    utils::static_obstacle_avoidance::getSafetyCheckTargetObjects(
      avoid_data_, planner_data_, parameters_, has_left_shift, has_right_shift, debug, passed_along_, gone_round_);

  if (safety_check_target_objects.empty()) {
    return true;
  }

  const bool limit_to_max_velocity = false;
  const auto ego_predicted_path_params =
    std::make_shared<utils::path_safety_checker::EgoPredictedPathParams>(
      parameters_->ego_predicted_path_params);
  const size_t ego_seg_idx = planner_data_->findEgoSegmentIndex(shifted_path.path.points);
  // NERO_SOA_EGO_PRED: ego predicted along its planned speed, capped at max_vel
  const bool nero_pred = nero_soa::env().ego_pred;
  const auto ego_predicted_path_for_front_object =
    nero_pred ? neroEgoPredictedPath(shifted_path, true, planner_data_->parameters.max_vel, 0.0)
              : utils::path_safety_checker::createPredictedPath(
                  ego_predicted_path_params, shifted_path.path.points, getEgoPose(), getEgoSpeed(),
                  ego_seg_idx, true, limit_to_max_velocity);
  const auto ego_predicted_path_for_rear_object =
    nero_pred ? neroEgoPredictedPath(shifted_path, false, planner_data_->parameters.max_vel, 0.0)
              : utils::path_safety_checker::createPredictedPath(
                  ego_predicted_path_params, shifted_path.path.points, getEgoPose(), getEgoSpeed(),
                  ego_seg_idx, false, limit_to_max_velocity);

  // NERO_SOA_SQUEEZE (nero_squeeze.hpp (2)): the planned body's footprints along this candidate path, built on first use
  nero_squeeze::lastUnsafeWasSqueeze() = false;
  const auto nero_sq_veh = nero_squeeze::squeezeVehicles(
    avoid_data_.target_objects, avoid_data_.other_objects, planner_data_->dynamic_object.get(), avoid_data_.reference_path.points,
    getEgoPose(),
    p.base_link2front, p.base_link2rear, p.vehicle_width,
    parameters_->object_parameters.at(ObjectClassification::UNKNOWN).lateral_hard_margin);
  std::vector<autoware_utils::Polygon2d> nero_sq_fps;

  const double nero_now = clock_->now().seconds();
  if (nero_side_on && !nero_plan_out && nero_now - nero_side_out_last_ > 1.0) {
    nero_side_out_safe_ = false;  // no out-of-lane candidate for 1 s: its safe state is stale
    nero_side_out_count_ = 0;
  }
  if (nero_plan_out) nero_side_out_last_ = nero_now;
  // A's objects after the first unsafe one (isSafePath stops there): is any of them unsafe too (the side pause's trigger)
  const auto nero_scan_rest = [&](const size_t from) {
    for (size_t k = from; k < safety_check_target_objects.size() && !nero_side_unsafe_; ++k) {
      const auto & ob = safety_check_target_objects.at(k);
      int kk = 0;
      const auto & rr = neroSideRss(ob, true, kk);
      if (kk != 1) continue;
      const auto op = autoware_utils::to_polygon2d(ob.initial_pose, ob.shape);
      const bool fr = utils::path_safety_checker::isTargetObjectFront(getEgoPose(), op, p.vehicle_info.max_longitudinal_offset_m);
      const auto & ep = fr ? ego_predicted_path_for_front_object : ego_predicted_path_for_rear_object;
      for (const auto & opth : utils::path_safety_checker::getPredictedPathFromObj(ob, parameters_->check_all_predicted_path)) {
        utils::path_safety_checker::CollisionCheckDebug dd;
        if (!utils::path_safety_checker::checkCollision(
              shifted_path.path, ep, ob, opth, p, rr, hysteresis_factor, parameters_->collision_check_yaw_diff_threshold, dd)) {
          nero_side_unsafe_ = true;
          const auto & q = ob.initial_pose.position;
          char buf[128];
          std::snprintf(
            buf, sizeof(buf), "%s %.1f m %s %.1f m/s", to_hex_string(ob.uuid).substr(0, 4).c_str(),
            std::hypot(q.x - getEgoPosition().x, q.y - getEgoPosition().y), fr ? "alongside" : "behind",
            std::hypot(ob.initial_twist.linear.x, ob.initial_twist.linear.y));
          nero_side_who_ = buf;
          break;
        }
      }
    }
  };
  // NERO_SOA_HOLD_CROSSING: the failing object, and whether it crosses the robot's path ahead with its conflict inside the lane
  const auto nero_note_unsafe = [&](
                                  const utils::path_safety_checker::ExtendedPredictedObject & ob,
                                  const utils::path_safety_checker::CollisionCheckDebug & dd) {
    if (!nero_hcross::any()) return;
    nero_unsafe_id_ = to_hex_string(ob.uuid).substr(0, 4);
    nero_unsafe_crossing_ = false;
    const auto & rp = avoid_data_.reference_path.points;
    if (rp.size() < 2) return;
    const auto & q = ob.initial_pose.position;
    const double v = std::hypot(ob.initial_twist.linear.x, ob.initial_twist.linear.y);
    const auto & ego = getEgoPose();
    const double eyaw = tf2::getYaw(ego.orientation);
    const double lon = std::cos(eyaw) * (q.x - ego.position.x) + std::sin(eyaw) * (q.y - ego.position.y);
    const size_t seg = nero_mu::findNearestSegmentIndex(rp, q);
    const double pyaw = tf2::getYaw(rp.at(seg).point.pose.orientation);
    const double rel =
      std::abs(autoware_utils::normalize_radian(tf2::getYaw(ob.initial_pose.orientation) - pyaw)) * 180.0 / M_PI;
    const bool ahead = lon - 0.5 * ob.shape.dimensions.x > p.base_link2front;
    const bool across = v > 0.5 && rel >= nero_hcross::cfg().min_deg && rel <= nero_hcross::cfg().max_deg;
    const bool conflict_in_lane =
      utils::isEgoWithinOriginalLane(avoid_data_.current_lanelets, dd.expected_ego_pose, planner_data_->parameters);
    nero_unsafe_crossing_ = ahead && across && conflict_in_lane;
    char buf[200];
    std::snprintf(
      buf, sizeof(buf), "%s %.1f m ahead %.1f m/s heading %.0f deg to the path (%s), conflict (%.1f, %.1f) %s the lane, %s",
      nero_unsafe_id_.c_str(), lon, v, rel, across ? "across" : "along", dd.expected_ego_pose.position.x,
      dd.expected_ego_pose.position.y, conflict_in_lane ? "inside" : "outside", dd.unsafe_reason.c_str());
    nero_unsafe_why_ = buf;
  };
  size_t nero_idx = 0;
  for (const auto & object : safety_check_target_objects) {
    ++nero_idx;
    auto current_debug_data = utils::path_safety_checker::createObjectDebug(object);

    const auto obj_polygon = autoware_utils::to_polygon2d(object.initial_pose, object.shape);

    const auto is_object_front = utils::path_safety_checker::isTargetObjectFront(
      getEgoPose(), obj_polygon, p.vehicle_info.max_longitudinal_offset_m);

    const auto & object_twist = object.initial_twist;
    const auto v_norm = std::hypot(object_twist.linear.x, object_twist.linear.y);
    const auto object_type = object.classification;
    const auto object_parameter = parameters_->object_parameters.at(object_type.label);
    const auto is_object_moving = v_norm > object_parameter.moving_speed_threshold;

    const auto is_object_oncoming =
      is_object_moving &&
      utils::path_safety_checker::isTargetObjectOncoming(getEgoPose(), object.initial_pose);

    const auto obj_predicted_paths = utils::path_safety_checker::getPredictedPathFromObj(
      object, parameters_->check_all_predicted_path);

    const auto & ego_predicted_path = is_object_front && !is_object_oncoming
                                        ? ego_predicted_path_for_front_object
                                        : ego_predicted_path_for_rear_object;

    // NERO_SOA_SQUEEZE (nero_squeeze.hpp (2)): a standing same-way vehicle beside a squeeze is judged by the planned body's
    // clearance to its box (>= veh_clear), not by RSS's lateral band; moving / oncoming vehicles keep the stock check below
    if (v_norm < 0.3 && nero_squeeze::contains(nero_sq_veh, object.uuid)) {
      // the footprints along this candidate path (NERO_SOA_GAP calls isSafePath once per speed step with the same path)
      thread_local size_t nero_sq_fp_n = 0;
      thread_local double nero_sq_fp_k[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      thread_local std::vector<autoware_utils::Polygon2d> nero_sq_fp_cache;
      const auto & sp = shifted_path.path.points;
      double sl_sum = 0.0;  // the shift profile too: two candidates on the same reference path share size and ends (mainlane-14)
      for (size_t q = 0; q < shifted_path.shift_length.size(); ++q) sl_sum += shifted_path.shift_length[q] * static_cast<double>(q + 1);
      const double fk[6] = {
        sp.front().point.pose.position.x, sp.front().point.pose.position.y, sp.back().point.pose.position.x,
        sp.back().point.pose.position.y, static_cast<double>(ego_idx), sl_sum};
      const bool fp_same = nero_sq_fp_n == sp.size() && std::equal(fk, fk + 6, nero_sq_fp_k);
      if (nero_sq_fps.empty() && fp_same) {
        nero_sq_fps = nero_sq_fp_cache;
      }
      if (nero_sq_fps.empty()) {
        const auto & vp = planner_data_->parameters;
        double s = 0.0;
        for (size_t i = ego_idx; i < shifted_path.path.points.size() && s <= nero_squeeze::env().range; ++i) {
          if (i > ego_idx) {
            s += autoware_utils::calc_distance2d(shifted_path.path.points.at(i - 1), shifted_path.path.points.at(i));
          }
          nero_sq_fps.push_back(autoware_utils::to_footprint(
            shifted_path.path.points.at(i).point.pose, vp.base_link2front, vp.base_link2rear, vp.vehicle_width));
        }
        nero_sq_fp_cache = nero_sq_fps;
        nero_sq_fp_n = sp.size();
        std::copy(fk, fk + 6, nero_sq_fp_k);
      }
      double c = std::numeric_limits<double>::max();
      for (const auto & fp : nero_sq_fps) {
        c = std::min(c, boost::geometry::distance(fp, obj_polygon));
      }
      const bool ok = c >= nero_squeeze::env().veh_clear;
      static rclcpp::Clock nero_sq_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(
        getLogger(), nero_sq_clock, 1000,
        "[NERO_SOA_SQUEEZE] standing vehicle %02x%02x %s: planned body %.2f m from it (>= %.2f: %s; RSS band not used)",
        object.uuid.uuid.at(0), object.uuid.uuid.at(1), is_object_front ? "ahead" : "beside / behind", c,
        nero_squeeze::env().veh_clear, ok ? "safe" : "unsafe");
      utils::path_safety_checker::updateCollisionCheckDebugMap(debug.collision_check, current_debug_data, ok);
      if (!ok) {
        nero_squeeze::lastUnsafeWasSqueeze() = true;  // field 13: this path failed only on a squeeze vehicle's clearance
        if (nero_plan_out) nero_scan_rest(nero_idx);  // NERO_SOA_SIDE_LANE: a car behind may be unsafe too
        nero_note_unsafe(object, current_debug_data.second);  // NERO_SOA_HOLD_CROSSING (a standing vehicle: never "across")
        safe_count_ = 0;
        return false;
      }
      continue;
    }

    int nero_kind = 0;
    const auto & nero_rss =
      nero_side_on ? neroSideRss(object, nero_plan_out, nero_kind) : parameters_->rss_params;
    // NERO_SOA_SIDE_LANE debug: would the car's check (stock rss) give another verdict for this object?
    const auto nero_stock_safe = [&]() {
      for (const auto & op : obj_predicted_paths) {
        utils::path_safety_checker::CollisionCheckDebug dd;
        if (!utils::path_safety_checker::checkCollision(
              shifted_path.path, ego_predicted_path, object, op, p, parameters_->rss_params, hysteresis_factor,
              parameters_->collision_check_yaw_diff_threshold, dd)) {
          return false;
        }
      }
      return true;
    };
    for (const auto & obj_path : obj_predicted_paths) {
      if (!utils::path_safety_checker::checkCollision(
            shifted_path.path, ego_predicted_path, object, obj_path, p, nero_rss,
            hysteresis_factor, parameters_->collision_check_yaw_diff_threshold,
            current_debug_data.second)) {
        utils::path_safety_checker::updateCollisionCheckDebugMap(
          debug.collision_check, current_debug_data, false);
        if (nero_kind == 1 || nero_kind == 2) {  // a car behind / alongside (A: plan out of the lane, B: in the lane)
          nero_side_unsafe_ = true;
          const auto & q = object.initial_pose.position;
          char buf[128];
          std::snprintf(
            buf, sizeof(buf), "%s %.1f m %s %.1f m/s", to_hex_string(object.uuid).substr(0, 4).c_str(),
            std::hypot(q.x - getEgoPosition().x, q.y - getEgoPosition().y), is_object_front ? "alongside" : "behind",
            v_norm);
          nero_side_who_ = buf;
          if (nero_kind == 1 && nero_side::cfg().debug >= 1 && nero_stock_safe()) {
            RCLCPP_INFO_THROTTLE(
              getLogger(), *clock_, 500,
              "[NERO_SOA_SIDE] the plan leaves the lane: %s within %.1f m of it (%s) -> unsafe (the car's %.1f m: safe)",
              nero_side_who_.c_str(), nero_rss.lateral_distance_max_threshold * hysteresis_factor,
              current_debug_data.second.unsafe_reason.c_str(), parameters_->rss_params.lateral_distance_max_threshold);
          }
        }
        if (nero_plan_out) {
          nero_scan_rest(nero_idx);
          nero_side_out_safe_ = false;
          nero_side_out_count_ = 0;
        }
        nero_note_unsafe(object, current_debug_data.second);  // NERO_SOA_HOLD_CROSSING

        safe_count_ = 0;
        return false;
      }
    }
    if (nero_kind == 2 && nero_side::cfg().debug >= 1 && nero_now - nero_side_inlog_t_ > 0.5 && !nero_stock_safe()) {
      nero_side_inlog_t_ = nero_now;  // the extra stock check runs only when its line would print (<= 2 Hz)
      RCLCPP_INFO(
        getLogger(),
        "[NERO_SOA_SIDE] in-lane plan: %s (%.1f m/s, %s) unsafe only by RSS's longitudinal box (the car: yield), its body "
        "stays %.2f m+ from ego's: kept",
        to_hex_string(object.uuid).substr(0, 4).c_str(), v_norm, is_object_front ? "alongside" : "behind",
        nero_rss.lateral_distance_max_threshold * hysteresis_factor);
    }
    utils::path_safety_checker::updateCollisionCheckDebugMap(
      debug.collision_check, current_debug_data, true);
  }

  safe_count_++;

  // NERO_SOA_SIDE_LANE: an out-of-lane plan needs its own safe cycles (in-lane "safe" cycles must not carry it)
  if (nero_plan_out && !nero_side_out_safe_) {
    if (++nero_side_out_count_ <= parameters_->hysteresis_factor_safe_count) {
      return false;
    }
    nero_side_out_safe_ = true;
  }

  // NERO_SOA_START_SAFE_CYCLES: from (nearly) standstill the move starts only after N safe cycles in a row (one cycle
  // of "safe" between two cars was enough to start it, the next cycle was unsafe again)
  if (nero_soa::env().start_safe_cycles > 0 && !safe_ && getEgoSpeed() < 0.6) {
    return safe_count_ > static_cast<size_t>(nero_soa::env().start_safe_cycles);
  }

  return safe_ || safe_count_ > parameters_->hysteresis_factor_safe_count;
}

std::vector<std::pair<double, double>> StaticObstacleAvoidanceModule::neroBumpsOnPath(
  const ShiftedPath & shifted_path) const
{
  const auto & points = shifted_path.path.points;
  std::vector<std::pair<double, double>> bumps;  // [start, end] arc length from ego
  if (points.empty()) {
    return bumps;
  }
  const double s0 = nero_mu::calcSignedArcLength(points, 0, getEgoPosition());
  // speed bumps on the path (the vehicle crosses them at ~1 m/s, behavior_velocity_planner's speed_bump): ego is
  // predicted that slow there and braking toward it — a move that ends on a bump keeps ego beside the line longer
  // (av_x_two_field:1: back over the bump at 2.4 km/h while straddling, the car behind braked 7 m/s²)
  if (nero_soa::env().bump_v > 0.0) {
    std::set<lanelet::Id> seen_ids;
    for (const auto & pt : points) {
      for (const auto id : pt.lane_ids) {
        if (!seen_ids.insert(id).second) {
          continue;
        }
        const auto ll = planner_data_->route_handler->getLaneletsFromId(id);
        for (const auto & reg : ll.regulatoryElementsAs<lanelet::autoware::SpeedBump>()) {
          double lo = std::numeric_limits<double>::max();
          double hi = std::numeric_limits<double>::lowest();
          for (const auto & q : reg->speedBump()) {
            geometry_msgs::msg::Point g;
            g.x = q.x();
            g.y = q.y();
            g.z = q.z();
            const double sq = nero_mu::calcSignedArcLength(points, 0, g) - s0;
            lo = std::min(lo, sq);
            hi = std::max(hi, sq);
          }
          if (hi > 0.0 && lo < 200.0) {
            bumps.emplace_back(lo - 1.3, hi);  // speed_bump slow_start_margin
          }
        }
      }
    }
  }
  return bumps;
}

std::vector<utils::path_safety_checker::PoseWithVelocityStamped>
StaticObstacleAvoidanceModule::neroEgoPredictedPath(
  const ShiftedPath & shifted_path, const bool for_front_object, const double v_hold,
  const double s_hold, const std::vector<std::pair<double, double>> * bumps_in) const
{
  std::vector<utils::path_safety_checker::PoseWithVelocityStamped> out;
  const auto & points = shifted_path.path.points;
  if (points.empty()) {
    return out;
  }
  const auto & pp = parameters_->ego_predicted_path_params;
  const double horizon =
    for_front_object ? pp.time_horizon_for_front_object : pp.time_horizon_for_rear_object;
  const double dt = std::max(0.1, pp.time_resolution);
  const double v_cap = planner_data_->parameters.max_vel;
  const double a_acc = std::max(0.1, pp.acceleration);
  const double a_dec = nero_soa::env().gap_a_dec;
  const double s0 = nero_mu::calcSignedArcLength(points, 0, getEgoPosition());
  // NERO_SOA_GAP_FAST: the caller's bumps (the same path within one cycle)
  std::vector<std::pair<double, double>> own_bumps;
  if (!bumps_in) {
    own_bumps = neroBumpsOnPath(shifted_path);
  }
  const auto & bumps = bumps_in ? *bumps_in : own_bumps;
  const auto bump_cap = [&](const double sq) {
    double c = std::numeric_limits<double>::max();
    for (const auto & [lo, hi] : bumps) {
      const double vb = nero_soa::env().bump_v;
      if (sq >= lo && sq <= hi) {
        c = std::min(c, vb);
      } else if (sq < lo) {
        c = std::min(c, std::sqrt(vb * vb + 2.0 * 0.8 * (lo - sq)));
      }
    }
    return c;
  };
  double v = getEgoSpeed();
  double s = 0.0;
  for (double t = 0.0; t < horizon; t += dt) {
    out.emplace_back(t, autoware::motion_utils::calcInterpolatedPose(points, s0 + s), v);
    const double target = std::min(v_cap, s < s_hold ? v_hold : v_cap);
    double v_next =
      v > target ? std::max(target, v - a_dec * dt) : std::min(target, v + a_acc * dt);
    v_next = std::min(v_next, std::max(bump_cap(s), 0.0));
    s += 0.5 * (v + v_next) * dt;
    v = v_next;
  }
  return out;
}

bool StaticObstacleAvoidanceModule::neroIsSafeRaw(
  const ShiftedPath & shifted_path, const double v_hold, const double s_hold, DebugData & debug,
  const NeroGapCtx * ctx) const
{
  const auto & p = planner_data_->parameters;
  bool has_left_shift = false;
  bool has_right_shift = false;
  if (ctx) {  // NERO_SOA_GAP_FAST: shift sides, targets and bumps of this cycle's candidate path, computed once
    has_left_shift = ctx->has_left_shift;
    has_right_shift = ctx->has_right_shift;
  } else {
    const auto ego_idx = planner_data_->findEgoIndex(shifted_path.path.points);
    for (size_t i = ego_idx; i < shifted_path.shift_length.size(); i++) {
      const auto length = shifted_path.shift_length.at(i);
      has_left_shift |= parameters_->lateral_execution_threshold < length;
      has_right_shift |= parameters_->lateral_execution_threshold < -1.0 * length;
    }
  }
  if (!has_left_shift && !has_right_shift) {
    return true;
  }
  if (!keepsRoomToWhoStands(shifted_path)) return false;
  const auto hysteresis_factor = safe_ ? 1.0 : parameters_->hysteresis_factor_expand_rate;
  std::vector<utils::path_safety_checker::ExtendedPredictedObject> own_targets;
  if (!ctx) {
    own_targets = utils::static_obstacle_avoidance::getSafetyCheckTargetObjects(
      avoid_data_, planner_data_, parameters_, has_left_shift, has_right_shift, debug, passed_along_, gone_round_);
  }
  const auto & targets = ctx ? ctx->targets : own_targets;
  if (targets.empty()) {
    return true;
  }
  const auto * bumps = ctx ? &ctx->bumps : nullptr;
  const auto ego_front = neroEgoPredictedPath(shifted_path, true, v_hold, s_hold, bumps);
  const auto ego_rear = neroEgoPredictedPath(shifted_path, false, v_hold, s_hold, bumps);
  // NERO_SOA_SIDE_LANE: the same side check as isSafePath (A / B), or the gap timing approves what isSafePath rejects
  const bool nero_side_on = nero_side::cfg().on;
  const bool nero_plan_out =
    nero_side_on && (ctx ? ctx->side_plan_out : neroPlanLeavesLane(shifted_path));
  for (const auto & object : targets) {
    auto dbg = utils::path_safety_checker::createObjectDebug(object);
    const auto obj_polygon = autoware_utils::to_polygon2d(object.initial_pose, object.shape);
    const auto is_object_front = utils::path_safety_checker::isTargetObjectFront(
      getEgoPose(), obj_polygon, p.vehicle_info.max_longitudinal_offset_m);
    const auto v_norm = std::hypot(object.initial_twist.linear.x, object.initial_twist.linear.y);
    const auto object_parameter = parameters_->object_parameters.at(object.classification.label);
    const auto is_object_oncoming =
      v_norm > object_parameter.moving_speed_threshold &&
      utils::path_safety_checker::isTargetObjectOncoming(getEgoPose(), object.initial_pose);
    const auto obj_predicted_paths = utils::path_safety_checker::getPredictedPathFromObj(
      object, parameters_->check_all_predicted_path);
    const auto & ego_path = is_object_front && !is_object_oncoming ? ego_front : ego_rear;
    int nero_kind = 0;
    const auto & nero_rss =
      nero_side_on ? neroSideRss(object, nero_plan_out, nero_kind) : parameters_->rss_params;
    for (const auto & obj_path : obj_predicted_paths) {
      if (!utils::path_safety_checker::checkCollision(
            shifted_path.path, ego_path, object, obj_path, p, nero_rss,
            hysteresis_factor, parameters_->collision_check_yaw_diff_threshold, dbg.second)) {
        return false;
      }
    }
  }
  return true;
}

double StaticObstacleAvoidanceModule::neroGapFloor(
  const ShiftedPath & shifted_path, const double s_hold,
  const std::vector<std::pair<double, double>> & bumps) const
{
  // NERO_SOA_GAP_FAST: neroEgoPredictedPath brakes toward v_hold at a_dec while s < s_hold. A v_hold below every speed
  // this braking (with the bump caps) reaches before s_hold is never reached there: the braking never stops at it, the
  // predicted path is the same for every such v_hold, and so is the verdict. The lowest of those speeds = the floor
  // (the longer of the two horizons: the front object's path is a prefix of it)
  const auto & points = shifted_path.path.points;
  if (points.empty()) {
    return 0.0;
  }
  const auto & pp = parameters_->ego_predicted_path_params;
  const double horizon = std::max(pp.time_horizon_for_front_object, pp.time_horizon_for_rear_object);
  const double dt = std::max(0.1, pp.time_resolution);
  const double a_dec = nero_soa::env().gap_a_dec;
  const double vb = nero_soa::env().bump_v;
  const auto bump_cap = [&](const double sq) {  // as in neroEgoPredictedPath
    double c = std::numeric_limits<double>::max();
    for (const auto & [lo, hi] : bumps) {
      if (sq >= lo && sq <= hi) {
        c = std::min(c, vb);
      } else if (sq < lo) {
        c = std::min(c, std::sqrt(vb * vb + 2.0 * 0.8 * (lo - sq)));
      }
    }
    return c;
  };
  double v = getEgoSpeed();
  double s = 0.0;
  double floor_v = v;
  for (double t = 0.0; t < horizon && s < s_hold; t += dt) {
    double v_next = std::max(0.0, v - a_dec * dt);
    v_next = std::min(v_next, std::max(bump_cap(s), 0.0));
    floor_v = std::min(floor_v, v_next);
    s += 0.5 * (v + v_next) * dt;
    v = v_next;
  }
  return floor_v;
}

double StaticObstacleAvoidanceModule::neroShiftStartDistance(const ShiftedPath & shifted_path) const
{
  const auto & pts = shifted_path.path.points;
  if (pts.empty() || shifted_path.shift_length.size() != pts.size()) {
    return -1.0;
  }
  const auto ego_idx = planner_data_->findEgoIndex(pts);
  const double base = shifted_path.shift_length.at(ego_idx);
  const double th = std::max(0.05, parameters_->lateral_execution_threshold);
  for (size_t i = ego_idx; i < pts.size(); ++i) {
    if (std::abs(shifted_path.shift_length.at(i) - base) > th) {
      return nero_mu::calcSignedArcLength(pts, getEgoPosition(), i);
    }
  }
  return -1.0;
}

void StaticObstacleAvoidanceModule::neroGapTiming(
  AvoidancePlanningData & data, [[maybe_unused]] DebugData & debug) const
{
  const auto & E = nero_soa::env();
  const auto reset = [this]() {
    nero_gap_v_ = -1.0;
    nero_gap_safe_n_ = 0;
    nero_gap_up_n_ = 0;
    nero_cruise_safe_n_ = 0;
  };
  if (!E.gap || !parameters_->enable_safety_check || helper_->isShifted() || !data.valid) {
    reset();
    return;
  }
  const double s_hold = neroShiftStartDistance(data.candidate_path);
  if (s_hold < 0.0) {
    reset();
    return;
  }
  const double v_cap = planner_data_->parameters.max_vel;
  const double v_ego = getEgoSpeed();
  if (!data.safe) {
    // which object fails the stock check (debug: "what it thinks")
    for (const auto & [id, c] : debug.collision_check) {
      if (c.is_safe) {
        continue;
      }
      const auto & q = c.current_obj_pose.position;
      const auto & e = getEgoPosition();
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 1000,
        "[NERO_SOA_GAP] unsafe: object at %.1f m (dx %.1f dy %.1f) v %.1f m/s %s, %s, rss %.1f, lat %.2f",
        std::hypot(q.x - e.x, q.y - e.y), q.x - e.x, q.y - e.y,
        std::hypot(c.object_twist.linear.x, c.object_twist.linear.y), c.is_front ? "front" : "rear",
        c.unsafe_reason.c_str(), c.rss_longitudinal, c.lat_offset);
      break;
    }
  }
  if (data.safe) {
    // safe at the current speed (stock verdict with the capped prediction): no plan needed; an active plan is let go
    // after up_cycles such cycles in a row (no flicker between the two)
    if (nero_gap_v_ < 0.0 || ++nero_cruise_safe_n_ >= E.gap_up_cycles) {
      reset();
      return;
    }
  } else {
    nero_cruise_safe_n_ = 0;
  }
  DebugData tmp;
  // NERO_SOA_GAP_FAST: what every check below shares, once (none of it depends on the speed tried)
  std::optional<NeroGapCtx> ctx;
  double floor_v = -1.0;
  if (E.gap_fast) {
    const auto & sp = data.candidate_path;
    ctx.emplace();
    const auto ego_idx = planner_data_->findEgoIndex(sp.path.points);
    for (size_t i = ego_idx; i < sp.shift_length.size(); i++) {
      const auto length = sp.shift_length.at(i);
      ctx->has_left_shift |= parameters_->lateral_execution_threshold < length;
      ctx->has_right_shift |= parameters_->lateral_execution_threshold < -1.0 * length;
    }
    if (ctx->has_left_shift || ctx->has_right_shift) {
      ctx->targets = utils::static_obstacle_avoidance::getSafetyCheckTargetObjects(
        avoid_data_, planner_data_, parameters_, ctx->has_left_shift, ctx->has_right_shift, tmp, passed_along_, gone_round_);
    }
    ctx->bumps = neroBumpsOnPath(sp);
    ctx->side_plan_out = nero_side::cfg().on && nero_side_plan_out_;  // NERO_SOA_SIDE_LANE (isSafePath's, same candidate)
    floor_v = neroGapFloor(sp, s_hold, ctx->bumps);
  }
  const NeroGapCtx * c = ctx ? &ctx.value() : nullptr;
  if (nero_gap_v_ >= 0.0 && neroIsSafeRaw(data.candidate_path, nero_gap_v_, s_hold, tmp, c)) {
    // the plan still works; one step up after up_cycles cycles in which that step also worked
    const double up = std::min(v_cap, nero_gap_v_ + E.gap_dv);
    if (up > nero_gap_v_ + 1e-3 && neroIsSafeRaw(data.candidate_path, up, s_hold, tmp, c)) {
      if (++nero_gap_up_n_ >= E.gap_up_cycles) {
        nero_gap_v_ = up;
        nero_gap_up_n_ = 0;
      }
    } else {
      nero_gap_up_n_ = 0;
    }
    ++nero_gap_safe_n_;
  } else {
    double found = -1.0;
    const double start =
      (nero_gap_v_ >= 0.0 ? nero_gap_v_ : std::min(v_ego, v_cap)) - E.gap_dv;
    for (double v = start; v > E.gap_v_min - E.gap_dv + 1e-6; v -= E.gap_dv) {
      const double vv = std::max(v, E.gap_v_min);
      if (neroIsSafeRaw(data.candidate_path, vv, s_hold, tmp, c)) {
        found = vv;
        break;
      }
      if (c && vv < floor_v - 1e-9) {
        break;  // NERO_SOA_GAP_FAST: every lower speed gives this same predicted path (below the floor): unsafe too
      }
    }
    if (found < 0.0) {
      // no approach speed down to v_min gets ego there after the gap opens: the stock yield takes over
      if (nero_gap_v_ >= 0.0) {
        RCLCPP_INFO(getLogger(), "[NERO_SOA_GAP] no approach speed works any more: stock yield");
      }
      reset();
      return;
    }
    if (nero_gap_v_ < 0.0) {
      nero_gap_safe_n_ = 0;
    }
    nero_gap_v_ = found;
    nero_gap_up_n_ = 0;
    ++nero_gap_safe_n_;
  }
  nero_gap_s_hold_ = s_hold;
  if (nero_gap_safe_n_ >= E.gap_safe_cycles) {
    data.safe = true;  // safe at the planned approach speed: the move is approved, ego eases off to it
  }
  RCLCPP_INFO_THROTTLE(
    getLogger(), *clock_, 1000,
    "[NERO_SOA_GAP] approach at %.2f m/s (ego %.2f), the shift starts in %.1f m, safe cycles %d%s",
    nero_gap_v_, v_ego, s_hold, nero_gap_safe_n_, data.safe ? " -> approved" : "");
}

void StaticObstacleAvoidanceModule::neroInsertGapVelocity(ShiftedPath & shifted_path) const
{
  auto & pts = shifted_path.path.points;
  if (pts.size() < 2 || !nero_soa::env().gap) {
    return;
  }
  // no approach speed works (a stream with no usable gap): the stock yield stops ego before the object; make that
  // stop gentle and early — v <= sqrt(2 a_dec (d_stop - s)) — so ego rolls toward the stop while the gap search keeps
  // looking (from the lower speed a gap often works and ego never stops). Only if that ramp is still reachable.
  const auto & data = avoid_data_;
  if (
    nero_gap_v_ < 0.0 && data.yield_required && !helper_->isShifted() && data.to_stop_line > 0.5 &&
    data.to_stop_line < 200.0) {
    const double a_dec = nero_soa::env().gap_a_dec;
    const double v0 = getEgoSpeed();
    if (v0 * v0 <= 2.0 * a_dec * data.to_stop_line + 1.0) {
      const auto ego_idx = planner_data_->findEgoIndex(pts);
      double s = nero_mu::calcSignedArcLength(pts, getEgoPosition(), ego_idx);
      for (size_t i = ego_idx; i < pts.size(); ++i) {
        if (i > ego_idx) {
          s += autoware_utils::calc_distance2d(pts.at(i - 1), pts.at(i));
        }
        const double rest = data.to_stop_line - std::max(0.0, s);
        auto & v = pts.at(i).point.longitudinal_velocity_mps;
        v = std::min(v, static_cast<float>(std::sqrt(2.0 * a_dec * std::max(0.0, rest))));
        if (rest <= 0.0) {
          break;
        }
      }
    }
    return;
  }
  if (nero_gap_v_ < 0.0) {
    return;
  }
  const double a_dec = nero_soa::env().gap_a_dec;
  const double a_acc = std::max(0.1, parameters_->ego_predicted_path_params.acceleration);
  const double v0 = getEgoSpeed();
  const auto ego_idx = planner_data_->findEgoIndex(pts);
  double s = nero_mu::calcSignedArcLength(pts, getEgoPosition(), ego_idx);
  for (size_t i = ego_idx; i < pts.size(); ++i) {
    if (i > ego_idx) {
      s += autoware_utils::calc_distance2d(pts.at(i - 1), pts.at(i));
    }
    const double d = std::max(0.0, s);
    const double v_lim =
      d < nero_gap_s_hold_
        ? std::max(nero_gap_v_, std::sqrt(std::max(0.0, v0 * v0 - 2.0 * a_dec * d)))
        : std::sqrt(nero_gap_v_ * nero_gap_v_ + 2.0 * a_acc * (d - nero_gap_s_hold_));
    auto & v = pts.at(i).point.longitudinal_velocity_mps;
    v = std::min(v, static_cast<float>(v_lim));
  }
}

PathWithLaneId StaticObstacleAvoidanceModule::extendBackwardLength(
  const PathWithLaneId & original_path) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto previous_path = helper_->getPreviousReferencePath();

  const auto longest_dist_to_shift_point = [&]() {
    double max_dist = 0.0;
    auto lines = path_shifter_.getShiftLines();
    if (lines.empty()) {
      return max_dist;
    }
    std::sort(lines.begin(), lines.end(), [](const auto & a, const auto & b) {
      return a.start_idx < b.start_idx;
    });
    return std::max(
      max_dist, nero_mu::calcSignedArcLength(
                  previous_path.points, lines.front().start.position, getEgoPosition()));
  }();

  const auto extra_margin = 10.0;  // Since distance does not consider arclength, but just line.
  const auto backward_length = std::max(
    planner_data_->parameters.backward_path_length, longest_dist_to_shift_point + extra_margin);

  const size_t orig_ego_idx = planner_data_->findEgoIndex(original_path.points);
  const auto prev_ego_idx = nero_mu::findNearestSegmentIndex(
    previous_path.points, autoware_utils::get_pose(original_path.points.at(orig_ego_idx)),
    std::numeric_limits<double>::max(), planner_data_->parameters.ego_nearest_yaw_threshold);
  if (!prev_ego_idx) {
    return original_path;
  }

  size_t clip_idx = 0;
  double accumulated_length = 0.0;
  for (size_t i = prev_ego_idx.value(); i > 0; i--) {
    accumulated_length +=
      autoware_utils::calc_distance2d(previous_path.points.at(i - 1), previous_path.points.at(i));
    if (accumulated_length > backward_length) {
      clip_idx = i;
      break;
    }
  }

  PathWithLaneId extended_path{};
  {
    extended_path.points.insert(
      extended_path.points.end(), previous_path.points.begin() + clip_idx,
      previous_path.points.begin() + *prev_ego_idx);
  }

  // overwrite backward path velocity by latest one.
  std::for_each(extended_path.points.begin(), extended_path.points.end(), [&](auto & p) {
    p.point.longitudinal_velocity_mps =
      original_path.points.at(orig_ego_idx).point.longitudinal_velocity_mps;
  });

  {
    extended_path.points.insert(
      extended_path.points.end(), original_path.points.begin() + orig_ego_idx,
      original_path.points.end());
  }

  return extended_path;
}

auto StaticObstacleAvoidanceModule::getTurnSignal(
  const ShiftedPath & spline_shift_path, const ShiftedPath & linear_shift_path) -> TurnSignalInfo
{
  using nero_mu::calcSignedArcLength;  // NERO_BPP_PROJ_FAST (nero_mu.hpp)

  const auto is_ignore_signal = [this](const UUID & uuid) {
    return ignore_signal_ids_.find(to_hex_string(uuid)) != ignore_signal_ids_.end();
  };

  const auto update_ignore_signal = [this](const UUID & uuid, const bool is_ignore) {
    if (is_ignore) {
      ignore_signal_ids_.insert(to_hex_string(uuid));
    }
  };

  const auto is_large_deviation = [this](const auto & path) {
    constexpr double threshold = 1.0;
    const auto current_seg_idx = planner_data_->findEgoSegmentIndex(path.points);
    const auto lateral_deviation =
      nero_mu::calcLateralOffset(path.points, getEgoPosition(), current_seg_idx);
    return std::abs(lateral_deviation) > threshold;
  };

  auto shift_lines = path_shifter_.getShiftLines();
  if (shift_lines.empty()) {
    return getPreviousModuleOutput().turn_signal_info;
  }

  if (is_large_deviation(spline_shift_path.path)) {
    return getPreviousModuleOutput().turn_signal_info;
  }

  const auto target_shift_line = [&]() {
    const auto & s1 = shift_lines.front();

    for (size_t i = 1; i < shift_lines.size(); i++) {
      const auto & s2 = shift_lines.at(i);

      const auto s1_relative_length = s1.start_shift_length - s1.end_shift_length;
      const auto s2_relative_length = s2.start_shift_length - s2.end_shift_length;

      // same side shift
      if (s1_relative_length > 0.0 && s2_relative_length > 0.0) {
        continue;
      }

      // same side shift
      if (s1_relative_length < 0.0 && s2_relative_length < 0.0) {
        continue;
      }

      // different side shift
      const auto & points = path_shifter_.getReferencePath().points;
      const size_t idx = planner_data_->findEgoIndex(points);

      // output turn signal for near shift line.
      if (calcSignedArcLength(points, idx, s1.start_idx) > 0.0) {
        return s1;
      }

      // output turn signal for far shift line.
      if (
        calcSignedArcLength(points, idx, s2.start_idx) <
        getEgoSpeed() * parameters_->max_prepare_time) {
        return s2;
      }

      // output turn signal for near shift line.
      return s1;
    }

    return s1;
  }();

  if (is_ignore_signal(target_shift_line.id)) {
    return getPreviousModuleOutput().turn_signal_info;
  }

  const auto original_signal = getPreviousModuleOutput().turn_signal_info;

  constexpr bool is_driving_forward = true;
  constexpr bool egos_lane_is_shifted = true;

  const auto [new_signal, is_ignore] = planner_data_->getBehaviorTurnSignalInfo(
    linear_shift_path, target_shift_line, avoid_data_.current_lanelets, helper_->getEgoShift(),
    is_driving_forward, egos_lane_is_shifted);

  update_ignore_signal(target_shift_line.id, is_ignore);

  const auto current_seg_idx = planner_data_->findEgoSegmentIndex(spline_shift_path.path.points);
  return planner_data_->turn_signal_decider.overwrite_turn_signal(
    spline_shift_path.path, getEgoPose(), current_seg_idx, original_signal, new_signal,
    planner_data_->parameters.ego_nearest_dist_threshold,
    planner_data_->parameters.ego_nearest_yaw_threshold);
}

BehaviorModuleOutput StaticObstacleAvoidanceModule::plan()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & data = avoid_data_;

  resetPathCandidate();
  resetPathReference();

  updatePathShifter(data.safe_shift_line);

  if (data.state == AvoidanceState::SUCCEEDED) {
    removeRegisteredShiftLines(State::SUCCEEDED);
    return getPreviousModuleOutput();
  }

  if (data.state == AvoidanceState::CANCEL) {
    removeRegisteredShiftLines(State::FAILED);
    return getPreviousModuleOutput();
  }

  if (data.yield_required) {
    removeRegisteredShiftLines(State::FAILED);
  }

  // generate path with shift points that have been inserted.
  ShiftedPath linear_shift_path =
    utils::static_obstacle_avoidance::toShiftedPath(data.reference_path);
  ShiftedPath spline_shift_path =
    utils::static_obstacle_avoidance::toShiftedPath(data.reference_path);
  const auto success_spline_path_generation =
    path_shifter_.generate(&spline_shift_path, true, SHIFT_TYPE::SPLINE);
  const auto success_linear_path_generation =
    path_shifter_.generate(&linear_shift_path, true, SHIFT_TYPE::LINEAR);

  if (nero_ps::debug() && success_spline_path_generation && !spline_shift_path.path.points.empty()) {
    const auto & pts = spline_shift_path.path.points;
    const auto ego_pos = getEgoPosition();
    const size_t i_ego = planner_data_->findEgoIndex(pts);
    const double out_shift = spline_shift_path.shift_length.at(i_ego);
    const double prev_shift = helper_->getEgoShift();
    const double ego_lat = nero_mu::calcLateralOffset(data.reference_path.points, ego_pos);
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(2) << "[NERO_SOA_PS] v " << getEgoSpeed() << " ego_lat " << ego_lat
       << " prev " << prev_shift << " out " << out_shift << " base " << path_shifter_.getBaseOffset() << " state "
       << static_cast<int>(data.state) << " valid " << data.valid << " safe " << data.safe << " comf "
       << data.comfortable << " yield " << data.yield_required << " act " << isActivated() << " | reg:";
    for (const auto & sl : path_shifter_.getShiftLines()) {
      ss << " [" << nero_mu::calcSignedArcLength(pts, ego_pos, sl.start.position) << ">"
         << nero_mu::calcSignedArcLength(pts, ego_pos, sl.end.position) << " " << sl.start_shift_length
         << ">" << sl.end_shift_length << "]";
    }
    ss << " | new:";
    for (const auto & sl : data.new_shift_line) {
      ss << " [" << sl.start_longitudinal << ">" << sl.end_longitudinal << " " << sl.start_shift_length << ">"
         << sl.end_shift_length << "]";
    }
    ss << " | safe_sl " << data.safe_shift_line.size() << " | tg:";
    int n = 0;
    for (const auto & o : data.target_objects) {
      if (++n > 5) break;
      ss << " " << std::hex << static_cast<int>(o.object.object_id.uuid[0]) << static_cast<int>(o.object.object_id.uuid[1])
         << std::dec << ":" << magic_enum::enum_name(o.info) << (o.is_avoidable ? ":A" : ":a") << ":lon "
         << o.longitudinal << ":m " << (o.avoid_margin ? o.avoid_margin.value() : -1.0);
    }
    RCLCPP_INFO(getLogger(), "%s", ss.str().c_str());
    static bool nero_ps_first = true;  // the first cycle has no previous output path
    if (!nero_ps_first && std::abs(out_shift - prev_shift) > 0.2) {
      RCLCPP_WARN(
        getLogger(), "[NERO_SOA_PS] STEP the output path at ego moved %.2f m in one cycle (prev %.2f -> %.2f, ego %.2f)",
        out_shift - prev_shift, prev_shift, out_shift, ego_lat);
    }
    nero_ps_first = false;
  }

  // set previous data
  if (success_spline_path_generation && success_linear_path_generation) {
    helper_->setPreviousLinearShiftPath(linear_shift_path);
    helper_->setPreviousSplineShiftPath(spline_shift_path);
    helper_->setPreviousReferencePath(path_shifter_.getReferencePath());
  } else {
    spline_shift_path = helper_->getPreviousSplineShiftPath();
  }

  // NERO_SOA_PATH_FROM_EGO: the output only; the module keeps its own plan as its previous path (its decisions, e.g.
  // RETURN_CLEAR's hold of the shift at ego, stay on its plan)
  if (nero_pfe::env().on && success_spline_path_generation && success_linear_path_generation) {
    neroPathFromEgo(data, spline_shift_path);
  }

  BehaviorModuleOutput output;

  // turn signal
  {
    output.turn_signal_info = getTurnSignal(spline_shift_path, linear_shift_path);
  }

  // sparse resampling for computational cost
  {
    spline_shift_path.path = utils::resamplePathWithSpline(
      spline_shift_path.path, parameters_->resample_interval_for_output);
  }

  // update output data
  {
    updateEgoBehavior(data, spline_shift_path);
    updateInfoMarker(avoid_data_);
    updateDebugMarker(output, avoid_data_, path_shifter_, debug_data_);
  }

  if (isDrivingSameLane(helper_->getPreviousDrivingLanes(), data.current_lanelets)) {
    output.path = spline_shift_path.path;
  } else {
    output.path = getPreviousModuleOutput().path;
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 3000, "Previous module lane is updated. Do nothing.");
  }

  output.reference_path = getPreviousModuleOutput().reference_path;
  path_reference_ = std::make_shared<PathWithLaneId>(getPreviousModuleOutput().reference_path);

  const size_t ego_idx = planner_data_->findEgoIndex(output.path.points);
  utils::clipPathLength(
    output.path, ego_idx, planner_data_->parameters.forward_path_length,
    planner_data_->parameters.backward_path_length);

  // Drivable area generation.
  {
    DrivableAreaInfo current_drivable_area_info;
    // generate drivable lanes
    std::for_each(
      data.current_lanelets.begin(), data.current_lanelets.end(), [&](const auto & lanelet) {
        current_drivable_area_info.drivable_lanes.push_back(
          utils::static_obstacle_avoidance::generateExpandedDrivableLanes(
            lanelet, planner_data_, parameters_));
      });
    nero_te::expand(
      current_drivable_area_info.drivable_lanes, data.current_lanelets, planner_data_->route_handler, getLogger(), *clock_);
    nero_tn::expand(
      current_drivable_area_info.drivable_lanes, data.current_lanelets, planner_data_->route_handler, getLogger(), *clock_);
    // expand hatched road markings
    current_drivable_area_info.enable_expanding_hatched_road_markings =
      parameters_->use_hatched_road_markings;
    // expand intersection areas
    current_drivable_area_info.enable_expanding_intersection_areas =
      parameters_->use_intersection_areas;
    // expand freespace areas
    current_drivable_area_info.enable_expanding_freespace_areas = parameters_->use_freespace_areas;
    // generate obstacle polygons
    current_drivable_area_info.obstacles.clear();

    if (
      parameters_->path_generation_method == "optimization_base" ||
      parameters_->path_generation_method == "both") {
      current_drivable_area_info.obstacles =
        utils::static_obstacle_avoidance::generateObstaclePolygonsForDrivableArea(
          clip_objects_, parameters_, planner_data_->parameters.vehicle_width / 2.0);
    }

    output.drivable_area_info = utils::combineDrivableAreaInfo(
      current_drivable_area_info, getPreviousModuleOutput().drivable_area_info);
    // NERO_SOA_DRIVABLE_MERGE=1 (SOA14): see neroCombineDrivableLanesById above
    bool nero_dup = false;
    const auto nero_cut_end =
      nero_soa_drivable_merge()
        ? neroLastPointKeptByCut(output.path, output.drivable_area_info.drivable_lanes, nero_dup)
        : std::nullopt;
    const bool nero_chopped =
      nero_dup && (!nero_cut_end || output.path.points.size() < 2 ||
                   nero_mu::calcSignedArcLength(
                     output.path.points, getEgoPosition(), *nero_cut_end) < 1.0);
    // NERO_SOA_DRIVABLE_MERGE_AHEAD (see nero_soa_drivable_merge_ahead): also a cut that drops >= 1 m of path and ends < <m> ahead
    const bool nero_chopped_ahead =
      !nero_chopped && nero_dup && nero_cut_end && nero_soa_drivable_merge_ahead() > 1.0 &&
      output.path.points.size() >= 2 && *nero_cut_end + 1 < output.path.points.size() &&
      autoware::motion_utils::calcSignedArcLength(output.path.points, *nero_cut_end, output.path.points.size() - 1) >= 1.0 &&
      nero_mu::calcSignedArcLength(output.path.points, getEgoPosition(), *nero_cut_end) <
        nero_soa_drivable_merge_ahead();
    if (nero_chopped || nero_chopped_ahead) {
      const auto merged = neroCombineDrivableLanesById(
        current_drivable_area_info.drivable_lanes,
        getPreviousModuleOutput().drivable_area_info.drivable_lanes);
      static double nero_merge_last_log = 0.0;
      const double now = clock_->now().seconds();
      if (now - nero_merge_last_log > 1.0) {
        nero_merge_last_log = now;
        const std::string cut_str =
          nero_cut_end ? std::to_string(nero_mu::calcSignedArcLength(
                                          output.path.points, getEgoPosition(), *nero_cut_end)) +
                           " m from ego"
                       : std::string("with no point");
        const auto dl = [](const std::vector<DrivableLanes> & v) {
          std::string str;
          for (const auto & d : v) {
            str += "[" + std::to_string(d.right_lane.id()) + "|";
            for (const auto & m : d.middle_lanes) str += std::to_string(m.id()) + ",";
            str += "|" + std::to_string(d.left_lane.id()) + "] ";
          }
          return str;
        };
        RCLCPP_INFO(
          getLogger(), "[NERO_SOA_DA_MERGE] stock %s(cut would end the path %s%s) -> merged %s(dup %d)",
          dl(output.drivable_area_info.drivable_lanes).c_str(), cut_str.c_str(),
          nero_chopped_ahead ? ", AHEAD rule" : "", dl(merged).c_str(),
          static_cast<int>(neroHasSplitDuplicate(merged)));
      }
      output.drivable_area_info.drivable_lanes = merged;
    }

    setDrivableLanes(output.drivable_area_info.drivable_lanes);
  }

  return output;
}

void StaticObstacleAvoidanceModule::neroPathFromEgo(
  const AvoidancePlanningData & data, ShiftedPath & shifted_path)
{
  const auto & ref = data.reference_path.points;
  const auto & prev = helper_->getPreviousSplineShiftPath();
  const auto & arc = data.arclength_from_ego;
  const ShiftedPath raw = shifted_path;  // the module's own plan this cycle
  const bool usable = ref.size() >= 2 && shifted_path.path.points.size() == ref.size() &&
                      shifted_path.shift_length.size() == ref.size() && arc.size() == ref.size() &&
                      prev.path.points.size() >= 2;
  // the module's plan unchanged since the previous cycle (the same lines and base offset): nothing moved (most cycles)
  const auto same_plan = [&] {
    const auto & a = nero_pfe_shifter_.getShiftLines();
    const auto & b = path_shifter_.getShiftLines();
    if (!nero_pfe_have_ || a.size() != b.size() ||
        std::abs(nero_pfe_shifter_.getBaseOffset() - path_shifter_.getBaseOffset()) > 1.0e-4) {
      return false;
    }
    for (size_t k = 0; k < a.size(); ++k) {
      if (
        autoware_utils::calc_distance2d(a.at(k).start, b.at(k).start) > 1.0e-3 ||
        autoware_utils::calc_distance2d(a.at(k).end, b.at(k).end) > 1.0e-3 ||
        std::abs(a.at(k).end_shift_length - b.at(k).end_shift_length) > 1.0e-4) {
        return false;
      }
    }
    return true;
  }();
  // the previous cycle's plan (its lines and base offset) drawn over this cycle's reference path: exact, no geometry
  // (drawn over the previous cycle's own reference, which it was output on: a line starting before this cycle's
  // reference would be squeezed into its first point), read at this cycle's reference points along the lane; NaN where
  // that reference did not reach
  std::optional<std::vector<double>> old;
  if (usable && nero_pfe_have_ && same_plan) {
    old = raw.shift_length;  // the same plan: no move (only an active blend is applied below)
  } else if (usable && nero_pfe_have_) {
    auto sh = nero_pfe_shifter_;
    const auto & op = sh.getReferencePath().points;
    ShiftedPath o = utils::static_obstacle_avoidance::toShiftedPath(sh.getReferencePath());
    if (op.size() >= 2 && sh.generate(&o, true, SHIFT_TYPE::SPLINE) && o.shift_length.size() == op.size()) {
      std::vector<double> v(ref.size(), std::numeric_limits<double>::quiet_NaN());
      // NERO_SOA_PROJ_FAST: the same projections without a path copy per point (nero_proj.hpp)
      std::optional<nero_proj::Proj<std::decay_t<decltype(op)>>> proj;
      if (nero_proj::fast()) proj.emplace(op);
      for (size_t i = 0; i < ref.size(); ++i) {
        if (arc.at(i) < -nero_pfe::S_BACK - 1.0) continue;
        if (arc.at(i) > nero_pfe::S_FAR) break;
        const auto & p = ref.at(i).point.pose.position;
        const size_t seg = proj ? proj->nearestSegment(p) : nero_mu::findNearestSegmentIndex(op, p);
        const double len = autoware_utils::calc_distance2d(op.at(seg), op.at(seg + 1));
        if (len < 1.0e-3) continue;
        const double lon =
          proj ? proj->lonToSegment(seg, p) : nero_mu::calcLongitudinalOffsetToSegment(op, seg, p);
        if ((seg == 0 && lon < -0.05) || (seg + 2 == op.size() && lon > len + 0.05)) continue;
        const double lat_p = proj ? proj->lateral(p, seg) : nero_mu::calcLateralOffset(op, p, seg);
        if (std::abs(lat_p) > 0.3) continue;  // not the same line
        const double r = std::clamp(lon / len, 0.0, 1.0);
        v.at(i) = o.shift_length.at(seg) + r * (o.shift_length.at(seg + 1) - o.shift_length.at(seg));
      }
      old = v;
    }
  }
  nero_pfe_shifter_ = path_shifter_;
  nero_pfe_have_ = true;
  if (!usable || !old) {
    nero_pfe_active_ = false;
    return;
  }
  const auto & e = nero_pfe::env();
  const auto ego = getEgoPosition();
  const double v = std::max(getEgoSpeed(), nero_pfe::V_MIN);
  const double jerk = std::max(helper_->getLateralMaxJerkLimit(), 0.1);
  const auto smooth = [](const double x) {
    const double c = std::clamp(x, 0.0, 1.0);
    return c * c * (3.0 - 2.0 * c);
  };
  const auto from_at = [&](const double s) {  // the stored start profile at arc length s from the blend start
    const auto & fs = nero_pfe_fs_;
    if (fs.empty()) return 0.0;
    if (s <= fs.front()) return nero_pfe_fv_.front();
    if (s >= fs.back()) return nero_pfe_fv_.back();
    const size_t k = std::upper_bound(fs.begin(), fs.end(), s) - fs.begin();
    const double r = (s - fs.at(k - 1)) / std::max(fs.at(k) - fs.at(k - 1), 1.0e-6);
    return nero_pfe_fv_.at(k - 1) + r * (nero_pfe_fv_.at(k) - nero_pfe_fv_.at(k - 1));
  };
  // what the robot was led along last cycle at reference point i: the old plan, blended as the active blend did
  const double s_bs = nero_pfe_active_ ? nero_mu::calcSignedArcLength(ref, ego, nero_pfe_start_) : 0.0;
  const auto led = [&](const size_t i) {
    const double p_old = std::isfinite(old->at(i)) ? old->at(i) : raw.shift_length.at(i);
    if (!nero_pfe_active_) return p_old;
    const double s_rel = arc.at(i) - s_bs;
    if (s_rel >= nero_pfe_length_) return p_old;
    const double f = from_at(s_rel);
    return f + (p_old - f) * smooth(s_rel / nero_pfe_length_);
  };
  // the module's plan moved around the robot (against its own plan of the previous cycle)
  const size_t i0 = data.ego_closest_path_index;
  double moved = 0.0, moved_behind = 0.0;  // at / in front of the robot; behind it only
  for (size_t i = 0; i < ref.size(); ++i) {
    if (arc.at(i) < -nero_pfe::S_BACK) continue;
    if (arc.at(i) > nero_pfe::S_FRONT) break;
    if (!std::isfinite(old->at(i))) continue;
    const double d = std::abs(raw.shift_length.at(i) - old->at(i));
    if (arc.at(i) < 0.0) {
      moved_behind = std::max(moved_behind, d);
    } else {
      moved = std::max(moved, d);
    }
  }
  // at the robot: the new plan against what it was led along (value and slope), and the robot against the new plan
  const size_t j = std::min(i0, ref.size() - 2);
  const double ds = std::max(arc.at(j + 1) - arc.at(j), 1.0e-3);
  const double r_ego = std::clamp(-arc.at(j) / ds, 0.0, 1.0);
  const double led_ego = led(j) + (led(j + 1) - led(j)) * r_ego;
  const double led_slope = (led(j + 1) - led(j)) / ds;
  const double raw_ego = raw.shift_length.at(j) + (raw.shift_length.at(j + 1) - raw.shift_length.at(j)) * r_ego;
  const double raw_slope = (raw.shift_length.at(j + 1) - raw.shift_length.at(j)) / ds;
  const double e_real = nero_mu::calcLateralOffset(ref, ego);
  // a change the robot can follow (it starts at the robot's place and direction: a stock line ahead, a freeze easing
  // flat from where a robot driving straight is) is the module's own; a jump, a kink, or a robot off the new plan is not
  const bool jump = std::abs(raw_ego - led_ego) > e.tol || std::abs(raw_slope - led_slope) > nero_pfe::SLOPE_TOL ||
                    (std::isfinite(e_real) && std::abs(e_real - raw_ego) > e.off);
  if (!jump || moved <= nero_pfe::CHANGED) {
    moved = 0.0;  // nothing to blend in front of the robot (behind it: below)
  }
  if (moved <= nero_pfe::CHANGED && moved_behind > e.tol) {
    // the plan was re-based only behind the robot (passed lines dropped, a freeze's flat start from the plan's own shift
    // at ego): keep what the robot was led along behind it, the module's plan from the robot on; during a blend, the
    // blend goes on from where it has led the robot (else the robot, still on the blend, would be off the plan at once)
    const double rem = nero_pfe_active_ ? nero_pfe_length_ + s_bs : 0.0;  // the active blend's length still ahead
    const double s_keep = rem > 0.0 ? nero_pfe::S_FAR : nero_pfe::S_FRONT;
    std::vector<double> fs, fv;
    for (size_t i = 0; i < ref.size(); ++i) {
      if (arc.at(i) < -nero_pfe::S_BACK - 1.0) continue;
      if (arc.at(i) > s_keep) break;
      fs.push_back(arc.at(i) - arc.at(i0));
      fv.push_back(led(i));
    }
    if (fs.size() >= 2) {
      nero_pfe_fs_ = fs;
      nero_pfe_fv_ = fv;
      nero_pfe_length_ = rem > 0.0 ? std::max(nero_pfe::MIN_LEN, rem) : 0.01;
      nero_pfe_start_ = ref.at(i0).point.pose.position;
      nero_pfe_active_ = true;
      RCLCPP_INFO(
        getLogger(), "[NERO_SOA_PFE] the plan moved %.2f m behind the robot only (v %.2f): the old part kept behind it",
        moved_behind, getEgoSpeed());
    }
  } else if (moved > nero_pfe::CHANGED) {
    // the profile the robot was led along, moved onto the robot when it is more than off_m off it, and continued along
    // the robot's heading against the reference (slope-continuous with its sideways motion)
    const double c = std::isfinite(e_real) && std::abs(e_real - led_ego) > e.off ? e_real - led_ego : 0.0;
    const double ref_yaw = tf2::getYaw(ref.at(j).point.pose.orientation);
    const double dpsi = std::clamp(
      autoware_utils::normalize_radian(tf2::getYaw(getEgoPose().orientation) - ref_yaw), -nero_pfe::MAX_DPSI,
      nero_pfe::MAX_DPSI);
    // the robot's sideways rate beyond the profile's (per metre); it carries on only as far as the module's maximum
    // lateral acceleration needs to cancel it: h(s) = extra s (1 - s / 2 s_h) up to s_h = |extra| v^2 / a, then flat
    double extra = std::clamp(std::tan(dpsi) - led_slope, -nero_pfe::MAX_EXTRA, nero_pfe::MAX_EXTRA);
    if (std::abs(extra) < 0.03) extra = 0.0;
    const double s_h = std::min(
      nero_pfe::MAX_S_H, std::abs(extra) * v * v / std::max(helper_->getLateralMaxAccelLimit(), 0.1));
    const auto carry = [&](const double s) {
      if (s <= 0.0 || s_h < 1.0e-3) return 0.0;
      const double q = std::min(s, s_h);
      return extra * q * (1.0 - q / (2.0 * s_h));
    };
    std::vector<double> fs, fv;
    for (size_t i = 0; i < ref.size(); ++i) {
      if (arc.at(i) < -nero_pfe::S_BACK - 1.0) continue;
      if (arc.at(i) > nero_pfe::S_FAR) break;
      fs.push_back(arc.at(i) - arc.at(i0));
      fv.push_back(led(i) + c + carry(arc.at(i)));
    }
    if (fs.size() >= 2) {
      nero_pfe_fs_ = fs;
      nero_pfe_fv_ = fv;
      // the blend length: a smooth S (w = 3x^2 - 2x^3) whose lateral jerk dmax * 12 v^3 / L^3 and lateral acceleration
      // v^2 (dmax * 6 / L^2 + sigma * 3 / L) stay within the module's maxima at ego's speed; dmax = the largest change
      // over it, sigma = the slope the robot must turn away from at its start (its sideways motion against the plan)
      const double acc = nero_pfe::ACC_SCALE * std::max(helper_->getLateralMaxAccelLimit(), 0.1);
      const size_t k = std::min(i0 + 1, ref.size() - 1);
      const double dk = std::max(arc.at(k) - arc.at(i0), 1.0e-3);
      const double sigma = std::abs(
        ((raw.shift_length.at(k) - from_at(arc.at(k) - arc.at(i0))) -
         (raw.shift_length.at(i0) - from_at(0.0))) / dk);
      double len = nero_pfe::MIN_LEN, dmax = 0.0;
      for (int it = 0; it < 6; ++it) {
        dmax = 0.0;
        for (size_t i = i0; i < ref.size(); ++i) {
          const double s_rel = arc.at(i) - arc.at(i0);
          if (s_rel > len) break;
          dmax = std::max(dmax, std::abs(raw.shift_length.at(i) - from_at(s_rel)));
        }
        const double by_jerk = v * std::cbrt(12.0 * dmax / jerk);
        const double b = 3.0 * sigma * v * v;
        const double by_acc = (b + std::sqrt(b * b + 24.0 * acc * dmax * v * v)) / (2.0 * acc);
        len = std::max({len, by_jerk, by_acc});
      }
      nero_pfe_length_ = len;
      nero_pfe_start_ = ref.at(i0).point.pose.position;
      nero_pfe_active_ = true;
      RCLCPP_WARN(
        getLogger(),
        "[NERO_SOA_PFE] the plan moved %.2f m around the robot (v %.2f): blended in from %s (robot %.2f m off it, "
        "%.2f sideways) over %.1f m (largest change %.2f m, slope %.2f, jerk %.2f, acc %.2f)",
        moved, getEgoSpeed(), std::abs(c) > 0.0 ? "the robot's place" : "where the robot was led", e_real - led_ego,
        extra, nero_pfe_length_, dmax, sigma, jerk, acc);
    }
  }
  if (!nero_pfe_active_) return;
  const double s_start = nero_mu::calcSignedArcLength(ref, ego, nero_pfe_start_);  // < 0: behind ego
  if (-s_start > nero_pfe_length_ + nero_pfe::S_BACK) {
    nero_pfe_active_ = false;  // ego is past the blend by the trajectory's backward reach: the module's plan as it is
    return;
  }
  bool changed = false;
  for (size_t i = 0; i < ref.size(); ++i) {
    const double s_rel = arc.at(i) - s_start;
    if (s_rel >= nero_pfe_length_) break;
    if (s_rel < -nero_pfe::S_BACK - 1.0) continue;
    const double f = from_at(s_rel);
    const double out = f + (raw.shift_length.at(i) - f) * smooth(s_rel / nero_pfe_length_);
    shifted_path.shift_length.at(i) = out;
    shifted_path.path.points.at(i).point.pose = autoware_utils::calc_offset_pose(ref.at(i).point.pose, 0.0, out, 0.0);
    changed = true;
  }
  if (changed) {
    autoware::motion_utils::insertOrientation(shifted_path.path.points, true);
  }
}

CandidateOutput StaticObstacleAvoidanceModule::planCandidate() const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & data = avoid_data_;

  CandidateOutput output;

  auto shifted_path = data.candidate_path;

  // NERO_SOA_FIX_13008=1: port of upstream #13008:
  // In rare cases, updateData() returns early (e.g. after a modified goal),
  // so fillShiftLine() is skipped and shifted_path remains empty.
  // planWaitingApproval() may still call planCandidate(). Without this guard,
  // findEgoIndex(shifted_path) would call validateNonEmpty() and throw
  // std::invalid_argument. Unset = the car.
  static const bool fix_13008 = [] {
    const char * v = std::getenv("NERO_SOA_FIX_13008");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (fix_13008 && shifted_path.path.points.empty()) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 5000, "Candidate path is empty. Skip planning candidate.");
    return output;
  }

  if (data.safe_shift_line.empty()) {
    const size_t ego_idx = planner_data_->findEgoIndex(shifted_path.path.points);
    utils::clipPathLength(
      shifted_path.path, ego_idx, planner_data_->parameters.forward_path_length,
      planner_data_->parameters.backward_path_length);

    output.path_candidate = shifted_path.path;
    return output;
  }

  const auto sl = helper_->getMainShiftLine(data.safe_shift_line);
  const auto sl_front = data.safe_shift_line.front();
  const auto sl_back = data.safe_shift_line.back();

  utils::clipPathLength(
    shifted_path.path, sl_front.start_idx, std::numeric_limits<double>::max(), 0.0);

  output.lateral_shift = helper_->getRelativeShiftToPath(sl);
  output.start_distance_to_path_change = sl_front.start_longitudinal;
  output.finish_distance_to_path_change = sl_back.end_longitudinal;

  const uint16_t planning_factor_direction = std::invoke([&output]() {
    return output.lateral_shift > 0.0 ? PlanningFactor::SHIFT_LEFT : PlanningFactor::SHIFT_RIGHT;
  });

  planning_factor_interface_->add(
    output.start_distance_to_path_change, output.finish_distance_to_path_change, sl_front.start,
    sl_back.end, planning_factor_direction,
    utils::path_safety_checker::to_safety_factor_array(debug_data_.collision_check), true, 0.0,
    output.lateral_shift);

  output.path_candidate = shifted_path.path;
  return output;
}

BehaviorModuleOutput StaticObstacleAvoidanceModule::planWaitingApproval()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  BehaviorModuleOutput out = plan();

  if (path_shifter_.getShiftLines().empty()) {
    out.turn_signal_info = getPreviousModuleOutput().turn_signal_info;
  }

  path_candidate_ = std::make_shared<PathWithLaneId>(planCandidate().path_candidate);
  path_reference_ = std::make_shared<PathWithLaneId>(getPreviousModuleOutput().reference_path);

  return out;
}

void StaticObstacleAvoidanceModule::updatePathShifter(const AvoidLineArray & shift_lines)
{
  if (parameters_->path_generation_method == "optimization_base") {
    return;
  }

  if (shift_lines.empty()) {
    return;
  }

  if (!isActivated()) {
    return;
  }

  if (
    nero_soa::env().approval_keeps_safety && avoid_data_.request_operator &&
    !avoid_data_.target_objects.empty()) {
    const auto & u = avoid_data_.target_objects.front().object.object_id.uuid;
    nero_approved_[std::string(u.begin(), u.end())] = clock_->now().seconds();
    RCLCPP_INFO(
      getLogger(), "[NERO_SOA] the operator approved moving around this object: not asked again");
  }

  const bool nero_anchor = utils::static_obstacle_avoidance::nero_ra::cfg().on;
  if (nero_anchor) {
    // NERO_SOA_REPLAN_ANCHOR: the re-plan was joined to the registered plan of fillShiftLine; if that plan was replaced since (a
    // pause / give-way / return freeze of this cycle), the re-plan is not registered: next cycle plans from the new state
    const auto now_lines = path_shifter_.getShiftLines();
    bool same = nero_ra_.mode != 0 && now_lines.size() == nero_ra_.stamp_ids.size() &&
                std::abs(path_shifter_.getBaseOffset() - nero_ra_.stamp_base) < 1.0e-6;
    for (size_t k = 0; same && k < now_lines.size(); ++k) {
      same = now_lines.at(k).id == nero_ra_.stamp_ids.at(k);
    }
    if (!same) {
      RCLCPP_INFO(
        getLogger(), "[NERO_SOA_ANCHOR_REG] not registered: the registered plan changed since the re-plan was joined (mode %d)",
        nero_ra_.mode);
      return;
    }
  }

  addNewShiftLines(path_shifter_, shift_lines);

  if (nero_anchor) {
    generator_.neroAnchorSetMemory(
      shift_lines, avoid_data_, nero_ra_.mode == 1 ? nero_ra_.keep_until_lon : -1.0e9, nero_ra_.n_chord);
    if (nero_ra_.mode != 1) {
      // every registered line was replaced: so are their RTC statuses (one status for the re-planned manoeuvre, below)
      for (const auto & left_shift : left_shift_array_) {
        if (rtc_interface_ptr_map_.at("left")->isRegistered(left_shift.uuid)) {
          rtc_interface_ptr_map_.at("left")->updateCooperateStatus(
            left_shift.uuid, true, State::SUCCEEDED, std::numeric_limits<double>::lowest(),
            std::numeric_limits<double>::lowest(), clock_->now());
        }
      }
      for (const auto & right_shift : right_shift_array_) {
        if (rtc_interface_ptr_map_.at("right")->isRegistered(right_shift.uuid)) {
          rtc_interface_ptr_map_.at("right")->updateCooperateStatus(
            right_shift.uuid, true, State::SUCCEEDED, std::numeric_limits<double>::lowest(),
            std::numeric_limits<double>::lowest(), clock_->now());
        }
      }
      left_shift_array_.clear();
      right_shift_array_.clear();
    }
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(2);
    for (const auto & sl : path_shifter_.getShiftLines()) {
      const auto at = [this](const size_t i) {
        const auto & a = avoid_data_.arclength_from_ego;
        return a.empty() ? 0.0 : a.at(std::min(i, a.size() - 1));
      };
      ss << " [" << at(sl.start_idx) << ">" << at(sl.end_idx) << " " << sl.start_shift_length << ">" << sl.end_shift_length << "]";
    }
    RCLCPP_INFO(
      getLogger(), "[NERO_SOA_ANCHOR_REG] registered (mode %d, base %.2f, %zu line(s) made by the anchor):%s", nero_ra_.mode,
      path_shifter_.getBaseOffset(), nero_ra_.n_chord, ss.str().c_str());
    nero_ra_.mode = 0;
  } else {
    generator_.setRawRegisteredShiftLine(shift_lines, avoid_data_);
  }

  const auto sl = helper_->getMainShiftLine(shift_lines);
  const auto & sl_front = shift_lines.front();
  const auto & sl_back = shift_lines.back();
  const auto relative_longitudinal = sl_back.end_longitudinal - sl_front.start_longitudinal;

  if (helper_->getRelativeShiftToPath(sl) > 0.0) {
    left_shift_array_.push_back(
      {uuid_map_.at("left"), sl_front.start, sl_back.end, relative_longitudinal});
  } else if (helper_->getRelativeShiftToPath(sl) < 0.0) {
    right_shift_array_.push_back(
      {uuid_map_.at("right"), sl_front.start, sl_back.end, relative_longitudinal});
  }

  uuid_map_.at("left") = generate_uuid();
  uuid_map_.at("right") = generate_uuid();
  candidate_uuid_ = generate_uuid();

  lockNewModuleLaunch();
}

/**
 * set new shift points. remove old shift points if it has a conflict.
 */
void StaticObstacleAvoidanceModule::addNewShiftLines(
  PathShifter & path_shifter, const AvoidLineArray & new_shift_lines) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (utils::static_obstacle_avoidance::nero_ra::cfg().on) {
    // NERO_SOA_REPLAN_ANCHOR: the new lines are a whole plan already joined to the robot's state (neroAnchorResolve): they replace
    // the registered lines; nothing is stacked on a line in progress and none is removed from under the robot
    neroAnchorApply(path_shifter, new_shift_lines);
    return;
  }
  ShiftLineArray future = utils::static_obstacle_avoidance::toShiftLineArray(new_shift_lines);

  size_t min_start_idx = std::numeric_limits<size_t>::max();
  for (const auto & sl : new_shift_lines) {
    min_start_idx = std::min(min_start_idx, sl.start_idx);
  }

  const auto current_shift_lines = path_shifter.getShiftLines();
  const auto front_new_shift_line = new_shift_lines.front();
  const auto new_shift_length = front_new_shift_line.end_shift_length;
  const auto new_shift_end_idx = front_new_shift_line.end_idx;

  RCLCPP_DEBUG(getLogger(), "min_start_idx = %lu", min_start_idx);

  // Remove shift points that starts later than the new_shift_line from path_shifter.
  //
  // Why? Because shifter sorts by start position and applies shift points, so if there is a
  // shift point that starts after the one you are going to put in, new one will be affected
  // by the old one.
  //
  // Is it ok? This is a situation where the vehicle was originally going to avoid at the farther
  // point, but decided to avoid it at a closer point. In this case, it is reasonable to cancel the
  // farther avoidance.
  // NERO_SOA_AMBIGUOUS_FRAGMENT (utils.cpp nero_frag): while a vehicle first avoided as its fragment is a target ahead
  // whose approved shift does not keep the hard margin, a registered line in progress across the new line's start is
  // kept up to that start and the new line takes over there (stock removed it when it ended later with a smaller shift:
  // the proposed path then had no shift between ego and the new line -> "HUGE OFFSET", every new line invalid while
  // the robot was part-way through the fragment's line; or kept it whole, overlapping the new line)
  const bool keep_in_progress =
    utils::static_obstacle_avoidance::nero_frag::on() &&
    std::any_of(avoid_data_.target_objects.begin(), avoid_data_.target_objects.end(), [this](const auto & o) {
      return o.longitudinal > 0.0 && utils::static_obstacle_avoidance::nero_frag::carried(o) &&
             !utils::static_obstacle_avoidance::nero_frag::keepApprovedShortcut(
               o, helper_->getShift(o.getPosition()), planner_data_->parameters.vehicle_width, parameters_);
    });
  // the junction at the first new line's start takes the current path's shift there (the generator starts a line
  // from the linear shift: 0.56 m beside a standing robot whose path was at 0.73 m -> "offset at ego 0.15", for good)
  double junction_shift = 0.0;
  if (keep_in_progress) {
    for (auto & sl : future) {
      if (sl.start_idx != min_start_idx) continue;
      junction_shift = helper_->getShift(sl.start.position);
      sl.start_shift_length = junction_shift;
    }
  }
  const auto cut_at_new_start = [&](ShiftLine sl) {
    sl.end_idx = min_start_idx;
    sl.end = path_shifter.getReferencePath().points.at(sl.end_idx).point.pose;
    sl.end_shift_length = junction_shift;
    future.push_back(sl);
  };

  // NERO_SOA_REPLAN_HORIZON (ownlane-3, shift_line_generator.cpp): a registered line that has not started (it starts beyond ego + the
  // nominal prepare distance) and reaches across the new lines' start is re-planned with them (stock kept it, overlapping the new line)
  static const bool nero_replan = [] {
    const char * v = std::getenv("NERO_SOA_REPLAN_HORIZON");
    return v != nullptr && std::atof(v) > 0.0;  // (not reached with NERO_SOA_REPLAN_ANCHOR)
  }();
  const double nero_rh_horizon = nero_replan ? helper_->getNominalPrepareDistance() : 0.0;
  const auto & nero_arc = avoid_data_.arclength_from_ego;
  const auto nero_arc_at = [&nero_arc](const size_t idx) {
    return nero_arc.empty() ? 0.0 : nero_arc.at(std::min(idx, nero_arc.size() - 1));
  };
  size_t nero_rh_removed = 0;

  for (const auto & sl : current_shift_lines) {
    if (sl.start_idx >= min_start_idx) {
      RCLCPP_DEBUG(
        getLogger(), "sl.start_idx = %lu, this sl starts after new proposal. remove this one.",
        sl.start_idx);
      continue;
    }

    if (
      nero_replan && sl.end_idx > min_start_idx && nero_arc_at(sl.start_idx) > nero_rh_horizon &&
      nero_arc_at(min_start_idx) > nero_rh_horizon) {
      ++nero_rh_removed;
      continue;
    }

    // NERO_SOA_AMBIGUOUS_FRAGMENT: a line in progress across the new line's start hands over to it there
    if (keep_in_progress && sl.end_idx > min_start_idx) {
      cut_at_new_start(sl);
      continue;
    }

    if (sl.end_idx > new_shift_end_idx) {
      if (
        sl.end_shift_length > -1e-3 && new_shift_length > -1e-3 &&
        sl.end_shift_length < new_shift_length) {
        continue;
      }

      if (
        sl.end_shift_length < 1e-3 && new_shift_length < 1e-3 &&
        sl.end_shift_length > new_shift_length) {
        continue;
      }
    }

    RCLCPP_DEBUG(getLogger(), "sl.start_idx = %lu, no conflict. keep this one.", sl.start_idx);
    future.push_back(sl);
  }

  const double road_velocity = avoid_data_.reference_path.points.at(front_new_shift_line.start_idx)
                                 .point.longitudinal_velocity_mps;
  const double shift_time = autoware::motion_utils::calc_shift_time_from_jerk(
    front_new_shift_line.getRelativeLength(), helper_->getLateralMaxJerkLimit(),
    helper_->getLateralMaxAccelLimit());
  const double longitudinal_acc =
    std::clamp(road_velocity / shift_time, 0.0, parameters_->max_acceleration);

  if (nero_rh_removed > 0 && &path_shifter == &path_shifter_) {
    RCLCPP_INFO(
      getLogger(), "[NERO_SOA_REPLAN] new lines from %.1f m replace %zu not-started registered line(s) reaching across it (horizon %.1f m)",
      nero_arc_at(min_start_idx), nero_rh_removed, nero_rh_horizon);
  }
  path_shifter.setShiftLines(future);
  path_shifter.setVelocity(getEgoSpeed());
  path_shifter.setLongitudinalAcceleration(longitudinal_acc);
  path_shifter.setLateralAccelerationLimit(helper_->getLateralMaxAccelLimit());
}

// ---------------------------------------------------------------------------------------------------------------------------------
// NERO_SOA_REPLAN_ANCHOR (shift_line_generator.hpp): the fresh plan of this cycle (complete from ego, linear between its line ends)
// is joined to the robot's state = the registered path's shift y0 and lateral rate y0' (per metre) at ego, and replaces the
// registered lines. The path shifter draws one S-curve per line with zero lateral slope at both ends, so a line that starts at ego
// cannot carry a rate; a line that starts BEHIND ego can. The join is therefore one of:
//  1 keep     the one registered line in progress (or about to start) still ends on the fresh plan: it stays as it is (same curve,
//             same path at ego); the fresh lines beyond its end replace every other registered line.
//  2 rest     no lateral motion (|y0'| < RATE_EPS): the base offset becomes y0 and the fresh lines follow, the first one no earlier
//             than the minimum prepare distance.
//  3 carrier  in motion: ONE line from a path point behind ego to the fresh plan's first line end, chosen so that its S-curve passes
//             through y0 at ego with the rate y0' (the start point is searched along the path, the start level follows; the path
//             shifter itself is the model, so its own curve is matched). It replaces every line in progress. Exists when the plan's
//             first level lies ahead in the direction of the motion and far enough (|level - y0| >= |y0'| x distance / 3).
//  4 stop     else: a carrier symmetric about ego (its steepest point at ego) that ends the lateral motion over
//             e = 2 v sqrt(|y0'| v / jerk_max) at y0 + y0' e / 2 (the robot cannot be anywhere else: the floor that is physical),
//             then the fresh lines from there.
// A line back toward the lane centre that would be sharper than the module's jerk limit after the join is lengthened to its
// sharpest comfortable length (the robot comes back as fast as comfort allows, later than the fresh plan asked); a line away from
// the centre is never relaxed (the stock comfort check judges it). Lines beyond the first uncomfortable one that is not part of the
// change are left for a later cycle, as the stock module registers them.
// The result at ego: the path shifter's output with the new lines equals the registered path at ego's path point and the next one
// (checked below with the real path shifter: more than 0.03 m off and nothing is re-planned this cycle).
// ---------------------------------------------------------------------------------------------------------------------------------
void StaticObstacleAvoidanceModule::neroAnchorConfigure(PathShifter & path_shifter) const
{
  // the curve of every line of a re-plan: symmetric along the path (no longitudinal acceleration assumed), so the join found with it
  // is the join that is drawn
  path_shifter.setVelocity(getEgoSpeed());
  path_shifter.setLongitudinalAcceleration(0.0);
  path_shifter.setLateralAccelerationLimit(helper_->getLateralMaxAccelLimit());
}

void StaticObstacleAvoidanceModule::neroAnchorSetBase(PathShifter & path_shifter, const double base) const
{
  const auto & pts = avoid_data_.reference_path.points;
  if (pts.size() < 2) {
    return;
  }
  ShiftLine passed;  // the path shifter takes its base offset from a line it removes as passed (as neroFreezeShift does)
  passed.start = pts.at(0).point.pose;
  passed.end = pts.at(1).point.pose;
  passed.start_shift_length = base;
  passed.end_shift_length = base;
  path_shifter.setShiftLines(ShiftLineArray{passed});
  path_shifter.removeBehindShiftLineAndSetBaseOffset(pts.size() - 1);
}

bool StaticObstacleAvoidanceModule::neroAnchorApply(PathShifter & path_shifter, const AvoidLineArray & lines) const
{
  if (lines.empty() || nero_ra_.mode == 0) {
    return false;
  }
  ShiftLineArray future;
  if (nero_ra_.mode == 1) {
    for (const auto & sl : path_shifter.getShiftLines()) {
      if (std::any_of(nero_ra_.keep_ids.begin(), nero_ra_.keep_ids.end(), [&sl](const auto & id) { return id == sl.id; })) {
        future.push_back(sl);
      }
    }
    if (future.size() != nero_ra_.keep_ids.size()) {
      return false;
    }
  } else {
    neroAnchorConfigure(path_shifter);
    neroAnchorSetBase(path_shifter, nero_ra_.base);
  }
  for (const auto & l : lines) {
    future.push_back(l);
  }
  path_shifter.setShiftLines(future);
  return true;
}

void StaticObstacleAvoidanceModule::neroAnchorResolve(AvoidancePlanningData & data) const
{
  using utils::static_obstacle_avoidance::findPathIndexFromArclength;
  constexpr double RATE_EPS = 0.004;  // [m/m] lateral rate of the path at ego below which the robot is not moving sideways
  constexpr double PIN_MIN = 1.5;     // [m] a fresh line end nearer than this is not a place the plan can still be changed for
  nero_ra_ = NeroAnchor{};
  const auto & ref = data.reference_path.points;
  const auto & arc = data.arclength_from_ego;
  const size_t N = ref.size();
  const size_t i0 = data.ego_closest_path_index;
  const auto plan = data.new_shift_line;  // the fresh plan (empty: it does not differ from the registered one)
  const auto reg = path_shifter_.getShiftLines();
  const std::string why = generator_.neroAnchorWhy();
  const double ego_lat = N >= 2 ? nero_mu::calcLateralOffset(ref, getEgoPosition()) : 0.0;
  const auto line_str = [](const AvoidLineArray & ls, const size_t n) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(2);
    for (size_t k = 0; k < std::min(n, ls.size()); ++k) {
      ss << " [" << ls.at(k).start_longitudinal << ">" << ls.at(k).end_longitudinal << " " << ls.at(k).start_shift_length << ">"
         << ls.at(k).end_shift_length << "]";
    }
    if (ls.size() > n) ss << " +" << ls.size() - n;
    return ss.str();
  };
  if (plan.empty() || N < 8 || arc.size() != N || i0 + 4 >= N) {
    data.new_shift_line.clear();
    double y = 0.0, r = 0.0;
    if (N >= 8 && arc.size() == N && i0 + 1 < N && helper_->isInitialized()) {
      y = helper_->getEgoShift();
      r = (helper_->getShift(ref.at(i0 + 1).point.pose.position) - helper_->getShift(ref.at(i0).point.pose.position)) /
          std::max(arc.at(i0 + 1) - arc.at(i0), 1.0e-3);
    }
    RCLCPP_INFO(
      getLogger(), "[NERO_SOA_ANCHOR] ego shift %.2f rate %.3f/m (%.2f m/s) lat %.2f | reg %zu line(s) base %.2f | plan kept", y, r,
      r * getEgoSpeed(), ego_lat, reg.size(), path_shifter_.getBaseOffset());
    return;
  }
  // the registered plan on this cycle's reference path: the state at ego
  ShiftedPath cur;
  const size_t i1 = i0 + 1;
  const double ds = std::max(arc.at(i1) - arc.at(i0), 1.0e-3);
  const auto fail = [&](const std::string & what, const double y, const double r) {
    data.new_shift_line.clear();
    nero_ra_ = NeroAnchor{};
    RCLCPP_INFO(
      getLogger(),
      "[NERO_SOA_ANCHOR] ego shift %.2f rate %.3f/m (%.2f m/s) lat %.2f | reg %zu line(s) base %.2f | re-plan (%s) NOT joined: %s; "
      "the registered plan stays | fresh:%s",
      y, r, r * getEgoSpeed(), ego_lat, reg.size(), path_shifter_.getBaseOffset(), why.c_str(), what.c_str(),
      line_str(plan, 3).c_str());
  };
  if (!path_shifter_.generate(&cur, true, SHIFT_TYPE::SPLINE) || cur.shift_length.size() != N) {
    fail("the registered path cannot be drawn", 0.0, 0.0);
    return;
  }
  const double y0 = cur.shift_length.at(i0);
  const double y1 = cur.shift_length.at(i1);
  const double rate = (y1 - y0) / ds;
  const double th = std::max(parameters_->lateral_execution_threshold, 0.5 * parameters_->quantize_size) + 0.005;
  const double ego_lin = helper_->getEgoLinearShift();
  const auto level_at = [&plan, ego_lin](const double lon) {  // the fresh plan at a distance from ego
    double level = ego_lin;
    for (const auto & l : plan) {
      if (lon <= l.start_longitudinal) return level;
      if (lon < l.end_longitudinal) {
        const double len = std::max(l.end_longitudinal - l.start_longitudinal, 1.0e-3);
        return level + (l.end_shift_length - level) * (lon - l.start_longitudinal) / len;
      }
      level = l.end_shift_length;
    }
    return level;
  };
  const auto set_start = [&](AvoidLine & l, const size_t idx) {
    l.start_idx = idx;
    l.start = ref.at(idx).point.pose;
    l.start_longitudinal = arc.at(idx);
  };
  const auto set_end = [&](AvoidLine & l, const size_t idx) {
    l.end_idx = idx;
    l.end = ref.at(idx).point.pose;
    l.end_longitudinal = arc.at(idx);
  };
  const auto hold_line = [&](const size_t from_idx, const double level) -> std::optional<AvoidLine> {
    const size_t to_idx = findPathIndexFromArclength(arc, arc.at(from_idx) + 3.0);
    if (to_idx < from_idx + 3 || to_idx >= N) return std::nullopt;
    AvoidLine h;
    set_start(h, from_idx);
    set_end(h, to_idx);
    h.start_shift_length = level;
    h.end_shift_length = level;
    return h;
  };
  // one line from path point ia to ie ending at amp, drawn by the path shifter as the re-plan will be: its shift per unit at ego's
  // path point and the next one
  // (fb18: the path shifter's own curve evaluated at the two points, PathShifter::calc_base_lengths with no longitudinal
  // acceleration + its spline through the base points, instead of a path shifter copy and a whole path drawn per step of the
  // search below. The result of the join is still proven with the real path shifter, once, further down)
  const double unit_v = std::abs(getEgoSpeed());
  const double unit_acc = helper_->getLateralMaxAccelLimit();
  const auto unit = [&](const size_t ia, const size_t ie, const double amp, double & f0, double & f1) {
    if (std::abs(amp) < 1.0e-4 || ie < ia + 3 || ia >= i0 || ie <= i1) return false;
    const double S = arc.at(ie) - arc.at(ia);
    const double L = std::abs(amp);
    if (S < 1.0e-3) return false;
    std::vector<double> lon{0.0, 0.25 * S, 0.75 * S, S};
    std::vector<double> lat{0.0, amp / 12.0, 11.0 * amp / 12.0, amp};
    if (unit_v >= 1.0e-5) {
      const double T = S / unit_v;
      if (8.0 * L / (T * T) >= unit_acc) {
        const double tj = T / 2.0 - 2.0 * L / (unit_acc * T);
        const double ta = 4.0 * L / (unit_acc * T) - T / 2.0;
        const double jerk = (2.0 * unit_acc * unit_acc * T) / (unit_acc * T * T - 4.0 * L);
        if (!(tj < 0.0 || ta < 0.0 || jerk < 0.0 || tj / T < 0.1)) {
          const double sg = amp > 0.0 ? 1.0 : -1.0;
          const double tj3 = tj * tj * tj, ta2_tj = ta * ta * tj, ta_tj2 = ta * tj * tj;
          const double s1 = std::min(tj * unit_v, S);
          const double s2 = std::min(s1 + ta * unit_v, S);
          const double s3 = std::min(s2 + tj * unit_v, S);
          const double s5 = std::min(s3 + tj * unit_v, S);
          const double s6 = std::min(s5 + ta * unit_v, S);
          const double s7 = std::min(s6 + tj * unit_v, S);
          lon = {0.0, s1, s2, s3, s5, s6, s7};
          lat = {
            0.0,
            sg * (1.0 / 6.0 * jerk * tj3),
            sg * (1.0 / 6.0 * jerk * tj3 + 0.5 * jerk * ta_tj2 + 0.5 * jerk * ta2_tj),
            sg * (jerk * tj3 + 1.5 * jerk * ta_tj2 + 0.5 * jerk * ta2_tj),
            sg * (11.0 / 6.0 * jerk * tj3 + 2.5 * jerk * ta_tj2 + 0.5 * jerk * ta2_tj),
            sg * (11.0 / 6.0 * jerk * tj3 + 3.0 * jerk * ta_tj2 + jerk * ta2_tj),
            sg * (2.0 * jerk * tj3 + 3.0 * jerk * ta_tj2 + jerk * ta2_tj)};
        }
      }
    }
    for (size_t n = 1; n < lon.size(); ++n) {
      if (lon.at(n) <= lon.at(n - 1) + 1.0e-6) return false;  // (the path shifter's spline needs increasing base points)
    }
    const std::vector<double> query{arc.at(i0) - arc.at(ia), arc.at(i1) - arc.at(ia)};
    const auto got = autoware::interpolation::spline(lon, lat, query);
    if (got.size() != 2) return false;
    f0 = got.at(0) / amp;
    f1 = got.at(1) / amp;
    return std::isfinite(f0) && std::isfinite(f1);
  };

  AvoidLineArray lines;
  std::string how;
  size_t carrier_relaxed = 0;
  // a way out goes to its full level in one curve where that clears what is asked on the way. A level between is often only the place
  // where an older way out ended: at the wall (sim 1230-232039, 12 to 19 s) 2.70 m at 5.7 m, then 3.10 at 6.9 m: too sharp a last bit,
  // the whole plan refused, cycle after cycle, and the robot came to the wall's end 0.5 m too low and stood there for 5 s
  const auto rises_until = [th](const AvoidLineArray & ls, const size_t first, const double from_level) {
    const double out = ls.at(first).end_shift_length > 0.0 ? 1.0 : -1.0;
    if (out * (ls.at(first).end_shift_length - from_level) < th) return first;
    size_t last = first;
    while (last + 1 < ls.size() &&
           out * (ls.at(last + 1).end_shift_length - ls.at(last).end_shift_length) > 0.02) {
      ++last;
    }
    return last;
  };
  const double s_p = std::max(getEgoSpeed() * parameters_->min_prepare_time, parameters_->min_prepare_distance);
  const size_t idx_p = std::max(findPathIndexFromArclength(arc, s_p + 0.05), i0 + 1);

  // 1 keep: the registered lines before the first place the plans differ (one after the other, nothing stacked on them) that still
  // end on this cycle's needs stay as they are, started or not; the fresh lines beyond the last of them replace the rest
  {
    const double diff_lon = generator_.neroAnchorDiffLon();
    std::vector<ShiftLine> kept;
    for (const auto & k : reg) {  // (in the order of their starts)
      if (k.end_idx <= i0) continue;
      if (k.end_idx >= N || (!kept.empty() && k.start_idx < kept.back().end_idx)) break;
      const double lon_k = arc.at(k.end_idx);
      // the change lies on this line, or at its end (fb16: n24 sim 1125-223906, 31.04-31.84 s, "the fresh plan is at 1.00 at
      // 8.66 m, the registered path at 0.90": the registered rise [.. 0.58>0.90] ending at 8.67 m was kept (0.90 within 0.1 of the
      // merged needs 0.99 there), the fresh line after it was started at its 0.90, and the re-plan was the registered plan again:
      // nine cycles of re-plans that changed nothing, c4df's 1.00 never registered)
      // (and from its end the need at the change can still be reached in comfort. At the wall (sim 1230-230521, 17.4 s) 3.20 m was needed
      // at 3.6 m, the registered way out ended 2.80 m aside at 3.0 m and was kept, the fresh line to 3.20 left out as too short, plan
      // after plan: the robot passed the wall's end 0.28 m from it)
      const double to_need = std::abs(level_at(diff_lon) - k.end_shift_length);
      const double room = to_need < th ? 0.5 : std::max(1.0, helper_->getSharpAvoidanceDistance(to_need));
      if (lon_k >= diff_lon - room) break;
      const double level = cur.shift_length.at(k.end_idx);  // what the path really has at its end
      // (fb18: on a steep line one path step is worth slope x 0.3 m of level, as in the generator's comparison)
      const double k_slope = k.end_idx > k.start_idx && k.start_idx < N
                               ? std::abs(k.end_shift_length - k.start_shift_length) /
                                   std::max(arc.at(k.end_idx) - arc.at(k.start_idx), 0.3)
                               : 0.0;
      const double k_steep = std::max(0.0, k_slope - 0.2) * 0.6;
      // (on the fresh plan's lines, or on the merged needs they were trimmed from: the trim combines lines within 0.5 m)
      if (
        std::abs(level - k.end_shift_length) >= 0.02 ||
        (std::abs(level - level_at(lon_k)) >= th + k_steep &&
         std::abs(level - generator_.neroAnchorEnvelope(k.end_idx, level_at(lon_k))) >= std::max(th, 0.1) + k_steep)) {
        break;
      }
      kept.push_back(k);
    }
    while (!kept.empty()) {
      const auto & last = kept.back();
      const double lon_k = arc.at(last.end_idx);
      // nothing else registered reaches into the kept span
      const bool overlap = std::any_of(reg.begin(), reg.end(), [&](const auto & sl) {
        const bool is_kept =
          std::any_of(kept.begin(), kept.end(), [&sl](const auto & k) { return k.id == sl.id; });
        return !is_kept && sl.start_idx < last.end_idx && sl.end_idx > i0;
      });
      if (overlap) {
        kept.pop_back();
        continue;
      }
      for (const auto & l : plan) {
        if (l.end_longitudinal > lon_k + 1.0) lines.push_back(l);
      }
      if (!lines.empty() && lines.front().start_idx < last.end_idx) set_start(lines.front(), last.end_idx);
      if (!lines.empty()) {  // too sharp after it: it is not kept
        auto next = lines.front();
        next.start_shift_length = last.end_shift_length;
        if (
          std::abs(next.end_shift_length) > std::abs(next.start_shift_length) &&
          !helper_->isComfortable(AvoidLineArray{next})) {
          lines.clear();
          kept.pop_back();
          continue;
        }
      }
      if (lines.empty()) {
        if (const auto h = hold_line(last.end_idx, last.end_shift_length)) lines.push_back(h.value());
      }
      if (!lines.empty()) {
        lines.front().start_shift_length = last.end_shift_length;
        nero_ra_.mode = 1;
        for (const auto & k : kept) nero_ra_.keep_ids.push_back(k.id);
        nero_ra_.keep_until_lon = lon_k;
        nero_ra_.n_chord = 0;
        how = "the registered line(s) before the change stay";
      }
      break;
    }
  }
  // 2 rest. fb18: a robot that stands (v < 0.3 m/s, helper isVehicleStopped) on a gentle slope of its path has no lateral
  // speed either (rate x v): it joins from rest too. c02 sim 1126-105036, 63.29 s: v 0.00, "rate 0.041 /m" (the registered line
  // started 0.03 m ahead, the path already rose between ego's two path points), read as lateral motion: a carrier from behind
  // the standing robot, then stop-carriers, a new plan every second. Up to 0.09 /m: the path at the next point (0.3 m) is then
  // within the 0.03 m of the proof below.
  const bool standing = helper_->isVehicleStopped() && std::abs(rate) <= 0.09;
  const bool at_rest = std::abs(rate) < RATE_EPS || standing;
  if (nero_ra_.mode == 0 && at_rest) {
    bool altered = false;  // the fresh plan's lines were changed for the join (else they are registered as the generator made them)
    for (const auto & l : plan) {
      if (l.end_longitudinal > 1.0) {
        lines.push_back(l);
      } else if (std::abs(l.end_shift_length - y0) >= 0.02) {
        altered = true;
      }
    }
    while (!lines.empty()) {
      auto & f = lines.front();
      if (helper_->isEnoughPrepareDistance(f.start_longitudinal)) break;
      // fb18 (mk_n23_1425_rear sim 1126-104413, 8.93 s): a first line that would START a move away from the lane centre within
      // the minimum prepare distance while the robot moves is not made to fit (its start pushed to the minimum prepare
      // distance, 4.5 m for 1.8 m at 0.96 m/s): it is not registered, as the stock trim drops it ("prevent sudden steering").
      // The robot goes on along its registered path, obstacle_stop slows it for what is in the way, and the line is planned
      // once it has room (v above ~1 m/s: the outline starts at v x max_prepare_time) or the robot stands (close-distance
      // avoidance; isEnoughPrepareDistance is true for a stopped robot). There the early start moved the robot 0.7 m out at
      // 0.6-1.0 m/s before the car in the next lane (c3b7) was near enough for NERO_SOA_SIDE to hold it inside its lane; the car
      // stood inside and waited. A line toward the centre, a hold, or a line that only replaces a registered move out
      // (the registered path is not under it at its end) is fitted as before.
      {
        const double reg_end = helper_->getLinearShift(f.end.position);
        const double out = std::abs(f.end_shift_length) - std::abs(y0);
        const double under_reg = f.end_shift_length * reg_end > 0.0
                                   ? std::abs(f.end_shift_length) - std::abs(reg_end)
                                   : std::abs(f.end_shift_length);
        if (out >= th && under_reg >= th) {
          char b[240];
          std::snprintf(
            b, sizeof(b),
            "the first line [%.2f>%.2f %.2f>%.2f] would start a move away from the centre within the minimum prepare "
            "distance while the robot moves (v %.2f): not registered (stock: prevent sudden steering), it is planned with "
            "room or from a stand",
            f.start_longitudinal, f.end_longitudinal, y0, f.end_shift_length, getEgoSpeed());
          fail(std::string(b), y0, rate);
          return;
        }
      }
      if (f.end_longitudinal >= arc.at(idx_p) + 1.0 && f.end_idx >= idx_p + 3) {
        set_start(f, idx_p);  // "prevent sudden steering": no earlier than the minimum prepare distance
        altered = true;
        break;
      }
      if (std::abs(f.end_shift_length - y0) < th) {
        lines.erase(lines.begin());  // a hold that near: nothing to do there
        altered = true;
        continue;
      }
      if (f.start_idx <= i0) {
        set_start(f, i0 + 1);  // a level change that near: the comfort check below judges it
        altered = true;
      }
      break;
    }
    if (lines.empty()) {
      if (const auto h = hold_line(idx_p, y0)) lines.push_back(h.value());
      altered = true;
    }
    if (!lines.empty()) {
      if (std::abs(lines.front().start_shift_length - y0) >= 0.02) altered = true;
      lines.front().start_shift_length = y0;
      for (size_t k = rises_until(lines, 0, y0); k > 0; --k) {
        auto way = lines.front();
        set_end(way, lines.at(k).end_idx);
        way.end_shift_length = lines.at(k).end_shift_length;
        if (!helper_->isComfortable(AvoidLineArray{way}) || !utils::static_obstacle_avoidance::meetsLevels(way, lines, 0, k)) continue;
        for (size_t m = 1; m <= k; ++m) {
          way.parent_ids = utils::static_obstacle_avoidance::concatParentIds(way.parent_ids, lines.at(m).parent_ids);
        }
        lines.erase(lines.begin(), lines.begin() + static_cast<std::ptrdiff_t>(k));
        lines.front() = way;
        altered = true;
        break;
      }
      nero_ra_.mode = 2;
      nero_ra_.base = y0;
      // fb18: lines registered as the generator made them keep the stock memory (their raw parents); a chord only for a first
      // line the join changed. c02 62.89 s / mk_s19_turn sim 1126-104033, 18.62 s: the unchanged first line [0.82>4.42
      // 0.00>2.50] got a chord, its raw parents were capped under it, the next cycle's merged needs read 2.29 at 4.42 m against
      // the registered 2.50, and the plan was registered again every cycle of the stand (2.50 -> 2.30 -> 2.10 -> 2.50 ...)
      nero_ra_.n_chord = altered ? 1 : 0;
      how = standing && std::abs(rate) >= RATE_EPS ? "from rest (the robot stands)" : "from rest";
    }
  }
  // 3 / 4 in motion: a carrier through ego's shift and rate
  if (nero_ra_.mode == 0 && !at_rest) {
    if (i0 < 4) {
      fail("no path behind the robot for a carrier", y0, rate);
      return;
    }
    // the first place ahead where the fresh plan needs a level (the end of the fill from ego is none: the linear plan holds ego's
    // linear level for the prepare distance there, which a robot in motion is not at)
    size_t pin = plan.size();
    for (size_t k = 0; k < plan.size(); ++k) {
      if (plan.at(k).end_longitudinal >= PIN_MIN && plan.at(k).end_idx > i1 + 3 && generator_.neroAnchorIsNeed(plan.at(k))) {
        pin = k;
        break;
      }
    }
    const size_t back_min = std::max<size_t>(2, findPathIndexFromArclength(arc, -25.0));
    // 3 carrier to the fresh plan's first needed level
    if (pin < plan.size() && back_min + 1 < i0) {
      // the S-curve from a path point behind ego, through ego's shift and rate, to the level `target` at path point ie
      const auto carrier_to = [&](const size_t ie, const double target, AvoidLine & c) {
        const double dy = target - y0;
        if (ie + 1 >= N || ie <= i1 + 3 || dy * rate <= 0.0 || std::abs(dy) < 0.02) return false;
        // its slope at ego when it starts at path point ia: it grows as ia goes back along the path
        const auto slope = [&](const size_t ia, const double amp, double & full) {
          double f0 = 0.0, f1 = 0.0;
          if (!unit(ia, ie, amp, f0, f1)) return std::numeric_limits<double>::quiet_NaN();
          if (f0 > 0.9) return std::copysign(1.0e6, dy);  // ego at the very end of such a line: past the steepest it can be
          full = dy / (1.0 - f0);
          return full * (f1 - f0) / ds;
        };
        size_t far = back_min, nearest = i0 - 1;
        double d_far = 0.0, d_near = 0.0;
        const double s_near = slope(nearest, dy, d_near);
        const double s_far = slope(far, dy, d_far);
        if (!std::isfinite(s_near) || !std::isfinite(s_far) || std::abs(s_far) < std::abs(rate)) return false;
        size_t best = nearest;
        if (std::abs(s_near) < std::abs(rate)) {
          while (nearest - far > 1) {
            const size_t mid = (far + nearest) / 2;
            double d_mid = 0.0;
            const double s_mid = slope(mid, dy, d_mid);
            if (!std::isfinite(s_mid) || std::abs(s_mid) >= std::abs(rate)) {
              far = mid;
            } else {
              nearest = mid;
            }
          }
          double d_a = 0.0, d_b = 0.0;
          const double s_a = slope(far, dy, d_a);
          const double s_b = slope(nearest, dy, d_b);
          best = (std::isfinite(s_a) && std::abs(s_a - rate) < std::abs(s_b - rate)) ? far : nearest;
        }
        double full = 0.0;
        double s_best = slope(best, dy, full);
        if (std::isfinite(s_best)) s_best = slope(best, full, full);  // the curve of the real size
        if (
          !std::isfinite(s_best) || std::abs(full) > 5.0 ||
          std::abs(s_best - rate) > std::max(RATE_EPS, 0.15 * std::abs(rate))) {
          return false;
        }
        set_start(c, best);
        set_end(c, ie);
        c.start_shift_length = target - full;
        c.end_shift_length = target;
        return true;
      };
      for (size_t k = rises_until(plan, pin, y0); k > pin; --k) {
        AvoidLine way = plan.at(k);
        if (
          carrier_to(plan.at(k).end_idx, plan.at(k).end_shift_length, way) &&
          helper_->isComfortable(AvoidLineArray{way}) && utils::static_obstacle_avoidance::meetsLevels(way, plan, pin, k)) {
          pin = k;
          break;
        }
      }
      size_t ie = plan.at(pin).end_idx;
      double target = plan.at(pin).end_shift_length;
      // an S-curve that ends at a level dy further on has, at a distance e before its end, at most the slope 3 dy / e (its last
      // quarter): the level is reached with the rate y0' only up to e = 3 |dy| / |y0'|. A nearer level than the place asks is
      // reached there (the lateral motion ends at the level, on the level's side of the place; the plan holds it from there)
      bool tail = false;
      {
        const double dy = target - y0;
        const double e_lim = 3.0 * std::abs(dy) / (1.03 * std::abs(rate));
        if (dy * rate > 0.0 && arc.at(ie) > e_lim) {
          const size_t it = findPathIndexFromArclength(arc, e_lim);
          ie = (e_lim >= PIN_MIN && it > i1 + 4) ? it - 1 : N;
          tail = true;
        }
      }
      AvoidLine c = plan.at(pin);
      bool ok = ie < N && carrier_to(ie, target, c);
      // back toward the centre and sharper than the jerk limit: the carrier ends further on, where the sharpest comfortable one
      // ends, on the fresh plan's level there (the jerk-limited return from the robot's shift and rate, no slower)
      for (int it = 0; ok && !tail && it < 4; ++it) {
        const bool toward = c.end_shift_length * y0 >= -1.0e-6 && std::abs(c.end_shift_length) < std::abs(y0) - 0.02;
        if (!toward || helper_->isComfortable(AvoidLineArray{c})) break;
        const double span = c.end_longitudinal - c.start_longitudinal;
        const double need =
          helper_->getSharpAvoidanceDistance(std::abs(c.end_shift_length - c.start_shift_length)) * 1.05 + 0.3;
        const double e_new = c.end_longitudinal + std::max(need - span, 1.0);
        if (e_new > arc.back() - 1.0) break;
        const size_t ie_new = findPathIndexFromArclength(arc, e_new);
        const double lv = level_at(arc.at(ie_new));
        const double target_new = (lv * y0 >= -1.0e-6 && std::abs(lv) < std::abs(y0) - 0.02) ? lv : target;
        AvoidLine c2 = plan.at(pin);
        if (!carrier_to(ie_new, target_new, c2)) break;
        c = c2;
        ++carrier_relaxed;
      }
      if (ok) {
        c.id = generate_uuid();
        c.parent_ids.clear();
        for (const auto & l : plan) {
          if (l.end_longitudinal <= c.end_longitudinal + 1.0) {
            c.parent_ids = utils::static_obstacle_avoidance::concatParentIds(c.parent_ids, l.parent_ids);
          }
        }
        lines.push_back(c);
        for (const auto & l : plan) {
          if (l.end_longitudinal > c.end_longitudinal + 1.0) lines.push_back(l);
        }
        nero_ra_.mode = 3;
        nero_ra_.base = c.start_shift_length;
        nero_ra_.n_chord = 1;
        how = tail ? "carrier to the plan's level (reached before its place)" : "carrier to the plan";
      }
    }
    // 4 carrier to a stop of the lateral motion
    if (nero_ra_.mode == 0) {
      const double v = std::max(helper_->getAvoidanceEgoSpeed(), 0.5);
      const double jerk = std::max(helper_->getLateralMaxJerkLimit(), 0.1);
      // (+ 8 % and one path step: the ends fall on path points, and the comfort check must still read it as within the jerk limit)
      double e_c = std::clamp(2.0 * v * std::sqrt(std::abs(rate) * v / jerk) * 1.08 + 0.3, 2.0, 15.0);
      e_c = std::min({e_c, -arc.at(2) - 0.1, arc.at(N - 3) - 0.1});
      size_t ia = e_c > 1.0 ? findPathIndexFromArclength(arc, -e_c) : i0;
      size_t ie = e_c > 1.0 ? findPathIndexFromArclength(arc, e_c) : i0;
      if (ia + 2 > i0) ia = i0 - 2;
      if (ie < i1 + 3) ie = i1 + 3;
      double f0 = 0.0, f1 = 0.0, full = rate * std::max(e_c, 1.0);
      bool ok = e_c > 1.0 && ie + 1 < N && unit(ia, ie, full, f0, f1) && std::abs(f1 - f0) > 1.0e-6;
      if (ok) {
        full = rate * ds / (f1 - f0);
        ok = unit(ia, ie, full, f0, f1) && std::abs(f1 - f0) > 1.0e-6;  // the curve of the real size
      }
      if (ok) {
        full = rate * ds / (f1 - f0);
        AvoidLine c;
        set_start(c, ia);
        set_end(c, ie);
        c.start_shift_length = y0 - full * f0;
        c.end_shift_length = c.start_shift_length + full;
        const double lon_c = arc.at(ie);
        for (const auto & l : plan) {
          if (l.end_longitudinal > lon_c + 1.0) {
            lines.push_back(l);
          } else {
            c.parent_ids = utils::static_obstacle_avoidance::concatParentIds(c.parent_ids, l.parent_ids);
          }
        }
        lines.insert(lines.begin(), c);
        nero_ra_.mode = 4;
        nero_ra_.base = c.start_shift_length;
        nero_ra_.n_chord = std::min<size_t>(2, lines.size());
        how = "carrier to a stop";
      }
    }
  }
  if (nero_ra_.mode == 0 || lines.empty()) {
    fail("no join through the robot's shift and rate", y0, rate);
    return;
  }
  // the lines in sequence: each starts where the one before ends, at its level
  for (size_t k = 1; k < lines.size();) {
    auto & l = lines.at(k);
    const auto & b = lines.at(k - 1);
    if (l.start_idx < b.end_idx) set_start(l, b.end_idx);
    l.start_shift_length = b.end_shift_length;
    if (l.end_idx < l.start_idx + 3) {
      lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(k));
      continue;
    }
    ++k;
  }
  // a line back toward the centre sharper than the jerk limit: as sharp as comfort allows, to the fresh plan's level there
  size_t relaxed = carrier_relaxed;
  for (size_t k = (nero_ra_.mode >= 3 ? 1 : 0); k < lines.size(); ++k) {
    auto & l = lines.at(k);
    const bool toward = l.start_shift_length * l.end_shift_length >= -1.0e-6 &&
                        std::abs(l.end_shift_length) < std::abs(l.start_shift_length) - 0.02;
    if (!toward || helper_->isComfortable(AvoidLineArray{l})) continue;
    double end_lon = l.end_longitudinal;
    double level = l.end_shift_length;
    for (int it = 0; it < 3; ++it) {
      const double need = helper_->getSharpAvoidanceDistance(std::abs(level - l.start_shift_length)) * 1.05 + 0.3;
      if (l.start_longitudinal + need <= end_lon) break;
      end_lon = l.start_longitudinal + need;
      const double lv = level_at(end_lon);
      if (lv * l.start_shift_length >= -1.0e-6 && std::abs(lv) < std::abs(l.start_shift_length)) level = lv;
    }
    if (end_lon > arc.back() - 1.0) continue;  // no room on the path: the comfort check judges it
    set_end(l, findPathIndexFromArclength(arc, end_lon));
    l.end_shift_length = level;
    while (k + 1 < lines.size() && lines.at(k + 1).end_longitudinal <= l.end_longitudinal + 1.0) {
      l.parent_ids = utils::static_obstacle_avoidance::concatParentIds(l.parent_ids, lines.at(k + 1).parent_ids);
      lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(k + 1));
    }
    if (k + 1 < lines.size()) {
      if (lines.at(k + 1).start_idx < l.end_idx) set_start(lines.at(k + 1), l.end_idx);
      lines.at(k + 1).start_shift_length = l.end_shift_length;
    }
    nero_ra_.n_chord = std::max(nero_ra_.n_chord, k + 1);
    ++relaxed;
  }
  // a line that brings the robot back to the lane centre is never shorter than the module's nominal return from its level
  // (getMaxAvoidanceDistance, what every outline's own return has), up to the return dead line. The max of a hold and of the tail
  // of a nearer target's return gives a short late return; at low speed it is "comfortable" and the robot comes back sooner
  // than the car does, beside parked cars that are not targets (mk_great s1 sim 1125-220152: an 8 m return at 1 m/s, d7d5 passed
  // at 0.20 m; the car's return there is 15 m)
  for (size_t k = (nero_ra_.mode >= 3 ? 1 : 0); k < lines.size(); ++k) {
    auto & l = lines.at(k);
    if (std::abs(l.end_shift_length) >= 0.1 || std::abs(l.start_shift_length) < 0.2) continue;
    // (and before what stands on the side it comes from)
    const double nominal = helper_->getMaxAvoidanceDistance(std::abs(l.start_shift_length));
    const double end_max = std::min(arc.back() - 1.0, data.to_return_point);
    const double end_lon = generator_.getReturnEnd(
      l.start_longitudinal, l.start_shift_length, std::min(l.start_longitudinal + nominal, end_max));
    if (end_lon <= l.end_longitudinal + 0.5) continue;
    set_end(l, findPathIndexFromArclength(arc, end_lon));
    while (k + 1 < lines.size() && lines.at(k + 1).end_longitudinal <= l.end_longitudinal + 1.0) {
      l.parent_ids = utils::static_obstacle_avoidance::concatParentIds(l.parent_ids, lines.at(k + 1).parent_ids);
      lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(k + 1));
    }
    if (k + 1 < lines.size()) {
      if (lines.at(k + 1).start_idx < l.end_idx) set_start(lines.at(k + 1), l.end_idx);
      lines.at(k + 1).start_shift_length = l.end_shift_length;
    }
    nero_ra_.n_chord = std::max(nero_ra_.n_chord, k + 1);
    ++relaxed;
  }
  // The whole joined plan is registered, or nothing (fb12). fb7-fb11 left the lines beyond the first uncomfortable one "for a
  // later cycle" while every registered line was replaced: n24 s1 (sim 1125-222241) 21.41 s registered "[0.15>6.15 0.10>0.00]"
  // alone, a4d5's registered avoidance [1.22>19.95 0.10>1.90] was gone, a4d5 fell to NEED_DECELERATION and the module braked to
  // a stand (-2.02 m/s2). Now a line the re-plan made that is not comfortable makes the whole re-plan not comfortable (below):
  // the registered plan stays.
  const size_t cut = 0;
  for (const auto & l : lines) {
    if (l.end_idx < l.start_idx + 3 || l.end_idx >= N) {
      fail("a line of the joined plan is too short for the path shifter", y0, rate);
      return;
    }
  }
  // which lines the re-plan made or changed: the anchor's own and everything from the first place the plans differ. The lines
  // between are registered lines re-registered at their levels: like the stock module, the comfort and drivable-bound checks judge
  // the new ones only (a registered line is not judged again at another speed)
  {
    const double diff_lon = generator_.neroAnchorDiffLon();
    bool from_diff = false;
    nero_ra_.comfortable = true;
    for (size_t k = 0; k < lines.size(); ++k) {
      from_diff = from_diff || lines.at(k).end_longitudinal >= diff_lon - 0.5;
      const bool made = k < nero_ra_.n_chord || from_diff;
      nero_ra_.made.push_back(made ? 1 : 0);
      if (made && !helper_->isComfortable(AvoidLineArray{lines.at(k)})) nero_ra_.comfortable = false;
    }
  }
  // NERO_SOA_ANCHOR_BOUND=<on>[,<debug>] (anchorfrag 2026-11-27, ANCHORFRAG-1126; unset / 0 = the base exactly): the joined plan is judged by
  // isValidShiftLine's drivable-bound check as a whole, so ONE line that leaves the drivable area refuses every line of it, cycle after
  // cycle, and nothing is ever registered. sr_1549 (sim 1127-082507, 19.74 s on): 757a's 1.50 m plateau runs past its far end into the
  // corner where lane 8344 + its oncoming lane (3.75 m of drivable area left of the path) end and junction lanelet 194202 (2.5 m, no
  // neighbour) begins (`invalid: bound 1.67 m < 1.81 at shift 1.50`); the pause hold at 0.34 stayed registered, NERO_SOA_FRAG stopped
  // the robot before 757a (approved 0.34 < its hard margin 1.23) and it stood for good. The stock module registers line by line, only
  // the valid ones, and never judges a return: 8778's line to 1.34 alone at 21.0 s (sim 1127-082712), its return later.
  // Here, when the joined plan fails the check: the plan up to a line, then that line's level held (judged by the bound like any line)
  // up to where the plan's own return starts, but ended at its last point inside the drivable area if it leaves it there, then the
  // plan's own return from that level (isValidShiftLine never judges a return; stock's return is not judged either). The drawn cut
  // plan must keep the hard margin of every target it passes at the target's near end, centre and far end + rear overhang (a3 refused
  // a hold that ENDED beside 757a's far end, sim 1127-085116, though the S-curve return after it keeps ~100 % of its level for its
  // first metre: "1.30 ends at 32.2 m beside 757a (far end + rear 32.9)"). The LOWEST such plan that passes is registered (keep right: stock held 8778's 1.34 here, the soft 1.50 would enter the junction
  // ~0.65 m over its line); the dropped lines' targets are the
  // hold's parents (their needs stay in the memory). The proof below judges it as it judges any join; a cut plan that is the registered
  // plan is not registered again. a1 held the level to the end of the dropped lines without ending it inside (failed by 0.01 m at the
  // corner, fell back to 0.36: obstacle_stop stand at 8778, sim 1127-083633); a2 held it 3 m with no return (the anchor re-plans on a
  // fresh plan further out or on registered line ends only: the robot drove on at 1.50 to the goal, sim 1127-084135).
  // a5: NERO_SOA_ANCHOR_BOUND=<persist_s>[,<debug>]: it acts only once the bound has refused the joined plan for persist_s without a break
  // (a refusal gap > 0.3 s restarts the count; a joined plan that passes ends it): a refusal of a cycle or two is left to the base (the next
  // cycle's plan usually fits: route_b2 s2 87.83 s, mk_n23 5.90 s on a4); sr_1549's lasted 28 s.
  static const std::pair<double, int> nero_ab_cfg = [] {
    const char * v = std::getenv("NERO_SOA_ANCHOR_BOUND");
    double persist = v != nullptr ? std::atof(v) : 0.0;
    int dbg = 0;
    if (persist > 0.0) {
      const char * c = std::strchr(v, ',');
      if (c != nullptr) dbg = std::atoi(c + 1);
    }
    return std::make_pair(persist, dbg);
  }();
  const std::pair<bool, int> nero_ab{nero_ab_cfg.first > 0.0, nero_ab_cfg.second};
  size_t bound_cut = 0;
  bool nero_ab_act = false;
  if (nero_ab.first && lines.size() >= 2) {
    // a6: only while NERO_SOA_FRAG holds the robot (its stop put in within the last 1 s): the lock this rule is for. a5 acted where
    // no fragment stop held anything and the refusal was the only thing keeping the robot inside its lane: mk_n23_1425_rear (sim
    // 1127-100638, 5.89 s) moved out at 1.4 m/s from 1.33 m ahead, 0.69 m over the line at 10.4-11.2 s with c3b7 4.6-5.7 m away;
    // the base (1127-101329) waits inside until c3b7 has passed and moves out at 19.7 s (fb18's case).
    // a8: the refusal time is read from fillShiftLine's own isValidShiftLine verdict of the previous cycles (nero_ab_prev_refused_);
    // this code judges the plan itself only on the cycle it acts, so with the rule silent the switch on costs nothing (a4 / a7 judged
    // joined plans themselves: c02 168.4 / 168.5 s with the rule never acting, base 166.2-166.6).
    const double now = clock_->now().seconds();
    const bool frag_holds = nero_ab_frag_t_ >= 0.0 && now - nero_ab_frag_t_ <= 1.0;
    if (!frag_holds || !nero_ab_prev_refused_) {
      nero_ab_since_ = -1.0;
    } else {
      if (nero_ab_since_ < 0.0 || now - nero_ab_last_ > 0.3) nero_ab_since_ = now;
      nero_ab_last_ = now;
      nero_ab_act = now - nero_ab_since_ >= nero_ab_cfg.first && !isValidShiftLine(lines, path_shifter_);
      if (!nero_ab_act && nero_ab.second > 0) {
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 1000,
          "[NERO_SOA_ANCHOR_BOUND] the fragment stop holds the robot and the joined plan leaves the drivable area (refused for %.1f s, "
          "needs %.1f s: the base goes on)",
          now - nero_ab_since_, nero_ab_cfg.first);
      }
    }
  }
  if (nero_ab_act) {
    const auto full = lines;
    const auto full_made = nero_ra_.made;
    const double small = parameters_->lateral_small_shift_threshold;
    const auto is_return = [small](const AvoidLine & l) {
      return std::abs(l.start_shift_length) > small && std::abs(l.end_shift_length) < small;
    };
    const double min_dist = 0.5 * planner_data_->parameters.vehicle_width + parameters_->hard_drivable_bound_margin -
                            parameters_->max_deviation_from_lane;
    const auto lb = lanelet::utils::to2D(toLineString3d(data.left_bound));
    const auto rb = lanelet::utils::to2D(toLineString3d(data.right_bound));
    // the first path point of [from, to] where the level leaves the drivable area (N if none)
    const auto first_out = [&](const size_t from, const size_t to, const double level) {
      for (size_t i = from; i <= to && i < N; ++i) {
        const auto & q = ref.at(i).point.pose.position;
        const lanelet::BasicPoint2d bp{q.x, q.y};
        if (boost::geometry::distance(bp, level > 0.0 ? lb : rb) < min_dist + std::abs(level)) return i;
      }
      return N;
    };
    const double rear = planner_data_->parameters.base_link2rear;
    PathShifter tf = path_shifter_;
    ShiftedPath sp_full;
    const bool full_drawn =
      neroAnchorApply(tf, full) && tf.generate(&sp_full, true, SHIFT_TYPE::SPLINE) && sp_full.shift_length.size() == N;
    bool found = false;
    std::string tried;
    for (size_t k = 1; k < full.size() && !found; ++k) {  // the lowest cut first: the least level that keeps the hard margins
      AvoidLineArray cand(full.begin(), full.begin() + static_cast<std::ptrdiff_t>(k));
      std::vector<char> cmade(full_made.begin(), full_made.begin() + static_cast<std::ptrdiff_t>(k));
      const double level = cand.back().end_shift_length;
      size_t r = k;
      while (r < full.size() && !is_return(full.at(r))) ++r;
      if (std::abs(level) < small || r == k) continue;  // the prefix ends at the centre, or the cut would only drop returns
      std::vector<UUID> parents;
      for (size_t j = k; j < r; ++j) parents = utils::static_obstacle_avoidance::concatParentIds(parents, full.at(j).parent_ids);
      const size_t h0 = cand.back().end_idx;
      size_t h1 = r < full.size() ? full.at(r).start_idx : full.at(r - 1).end_idx;
      const size_t out = first_out(std::max(h0, i0), std::min(h1, N - 1), level);
      if (out < N) h1 = out > 0 ? out - 1 : 0;
      char note[120];
      bool ok = h1 >= h0 + 3 && h1 < N;
      if (!ok) {
        std::snprintf(note, sizeof(note), " k%zu: %.2f no room (%zu>%zu)", k, level, h0, h1);
        tried += note;
      }
      if (ok) {
        AvoidLine h;
        set_start(h, h0);
        set_end(h, h1);
        h.start_shift_length = level;
        h.end_shift_length = level;
        h.parent_ids = parents;
        cand.push_back(h);
        cmade.push_back(1);
        for (size_t j = r; j < full.size(); ++j) {
          auto l = full.at(j);
          // a5: the return starts where the hold ends (a4 kept its own later start: the path held the level across the gap, unjudged;
          // route_b2 s2 sim 1127-092016 87.83 s held 1.40 from 45.5 to 78.8 m for a cycle)
          if (j == r || l.start_idx < cand.back().end_idx) set_start(l, cand.back().end_idx);
          l.start_shift_length = cand.back().end_shift_length;
          if (l.end_idx < l.start_idx + 3) {
            ok = false;
            break;
          }
          cand.push_back(l);
          cmade.push_back(1);
        }
      }
      if (ok && full_drawn) {
        // beside every target the plan passes (front at its near end, base at its centre, rear past its far end), the cut plan keeps
        // the target's hard margin, or is no lower than the full plan there (never a pass closer than the plan it replaces would make
        // where that plan itself keeps no hard margin)
        PathShifter tc = path_shifter_;
        ShiftedPath sc;
        if (!(neroAnchorApply(tc, cand) && tc.generate(&sc, true, SHIFT_TYPE::SPLINE) && sc.shift_length.size() == N)) {
          ok = false;
          std::snprintf(note, sizeof(note), " k%zu: not drawn", k);
          tried += note;
        }
        // a9: the cut must release the fragment stop: its target is passed by the hold and checked below (move97 sim 1127-103747: the
        // stop was for cbe3 34-39 m ahead, beyond the 22 m hold; the cut released nothing and only lowered the plan in front of it)
        bool frag_target_passed = false;
        for (const auto & o : data.target_objects) {
          if (!ok) break;
          if (!o.avoid_required || o.longitudinal + o.length + rear < arc.at(std::max(i0, h0))) continue;
          // (a target that starts after the hold ends is not passed by it: a later cycle plans it, NERO_SOA_FRAG guards it)
          if (o.longitudinal - planner_data_->parameters.base_link2front > arc.at(h1)) continue;
          if (o.object.object_id == nero_ab_frag_id_) frag_target_passed = true;
          for (const double lon :
               {o.longitudinal - planner_data_->parameters.base_link2front, o.longitudinal + 0.5 * o.length,
                o.longitudinal + o.length + rear}) {
            if (lon < arc.at(i0)) continue;
            const size_t i = std::min(findPathIndexFromArclength(arc, lon), N - 1);
            const double got = sc.shift_length.at(i);
            if (
              !utils::static_obstacle_avoidance::nero_frag::keepsHardMargin(o, got, planner_data_->parameters.vehicle_width, parameters_) &&
              std::abs(got) < std::abs(sp_full.shift_length.at(i)) - 0.02) {
              ok = false;
              std::snprintf(
                note, sizeof(note), " k%zu: %.2f gives %.2f at %.1f m beside %s (no hard margin, full plan %.2f)", k, level, got, lon,
                to_hex_string(o.object.object_id).substr(0, 4).c_str(), sp_full.shift_length.at(i));
              tried += note;
              break;
            }
          }
        }
        if (ok && !frag_target_passed) {
          ok = false;
          std::snprintf(note, sizeof(note), " k%zu: %.2f does not pass the fragment stop's target", k, level);
          tried += note;
        }
      }
      if (ok) {
        nero_ra_.made = cmade;
        if (isValidShiftLine(cand, path_shifter_)) {
          bound_cut = full.size() - k;
          if (nero_ab.second > 0) {
            RCLCPP_INFO(
              getLogger(),
              "[NERO_SOA_ANCHOR_BOUND] the joined plan leaves the drivable area:%s -> its first %zu line(s), %.2f held to %.1f m%s, "
              "then its return:%s%s",
              line_str(full, 6).c_str(), k, level, arc.at(h1), out < N ? " (its last point inside)" : "", line_str(cand, 6).c_str(),
              tried.c_str());
          }
          lines = cand;
          found = true;
        } else {
          std::snprintf(note, sizeof(note), " k%zu: %.2f still invalid", k, level);
          tried += note;
        }
      }
    }
    if (!found) {
      nero_ra_.made = full_made;
      if (nero_ab.second > 0) {
        RCLCPP_INFO_THROTTLE(
          getLogger(), *clock_, 1000, "[NERO_SOA_ANCHOR_BOUND] the joined plan leaves the drivable area and no cut of it fits:%s |%s",
          line_str(full, 6).c_str(), tried.c_str());
      }
    } else {
      nero_ra_.comfortable = true;
      for (size_t k = 0; k < lines.size(); ++k) {
        if (nero_ra_.made.at(k) && !helper_->isComfortable(AvoidLineArray{lines.at(k)})) nero_ra_.comfortable = false;
      }
    }
  }
  // the proof: the path shifter with the joined plan gives the registered path's shift at ego's path point and the next one
  {
    const auto keep = nero_ra_;
    PathShifter t = path_shifter_;
    ShiftedPath sp;
    const bool drawn = neroAnchorApply(t, lines) && t.generate(&sp, true, SHIFT_TYPE::SPLINE) && sp.shift_length.size() == N;
    const double e0 = drawn ? sp.shift_length.at(i0) - y0 : 0.0;
    const double e1 = drawn ? sp.shift_length.at(i1) - y1 : 0.0;
    if (!drawn || std::abs(e0) > 0.03 || std::abs(e1) > 0.03) {
      char b[160];
      std::snprintf(
        b, sizeof(b), "the joined plan (%s) is %.3f / %.3f m off the registered path at ego", how.c_str(), e0, e1);
      fail(drawn ? std::string(b) : std::string("the joined plan cannot be drawn"), y0, rate);
      return;
    }
    // the last question, asked of the finished path: is there a place where it is nearer to something than allowed? If neither it nor the
    // registered path clears everything, the one that is short later or less is driven. (Asked before at the place the plan was made for
    // and at the ends of the registered lines: between them a plan got through that had 0.6 m less room beside the wall 7 m ahead, and
    // 0.5 s later the one that had the room was refused for being further aside 17 m ahead; the robot stood there. Sim 1230-235448)
    {
      using utils::static_obstacle_avoidance::getShortfall;
      const auto & flanks = generator_.getFlanks();
      const auto planned = getShortfall(sp.shift_length, arc, i0, flanks, planner_data_->parameters);
      const auto registered = getShortfall(cur.shift_length, arc, i0, flanks, planner_data_->parameters);
      if (utils::static_obstacle_avoidance::isWorseWay(planned, registered, 0.5 * parameters_->quantize_size)) {
        const auto most = [&arc](const std::vector<double> & v) {
          const auto it = std::max_element(v.begin(), v.end());
          return std::make_pair(it == v.end() ? 0.0 : *it, it == v.end() ? 0.0 : arc.at(it - v.begin()));
        };
        const auto [p, p_at] = most(planned.hard);
        const auto [r, r_at] = most(registered.hard);
        char b[240];
        std::snprintf(
          b, sizeof(b), "the joined plan (%s) is nearer: up to %.2f m short of the hard margin (at %.1f m), the registered path %.2f m (at %.1f m)",
          how.c_str(), p, p_at, r, r_at);
        fail(std::string(b), y0, rate);
        return;
      }
    }
    if (bound_cut > 0) {
      // NERO_SOA_ANCHOR_BOUND: a cut plan that is the registered plan (ahead of the robot) is not registered again (no new ids every cycle)
      double dmax = 0.0;
      for (size_t i = i0; i < N; ++i) dmax = std::max(dmax, std::abs(sp.shift_length.at(i) - cur.shift_length.at(i)));
      if (dmax < 0.02) {
        data.new_shift_line.clear();
        nero_ra_ = NeroAnchor{};
        if (nero_ab.second > 0) {
          RCLCPP_INFO_THROTTLE(
            getLogger(), *clock_, 1000,
            "[NERO_SOA_ANCHOR_BOUND] the plan cut before the drivable bound is the registered plan (%.3f m): plan kept", dmax);
        }
        return;
      }
    }
    nero_ra_ = keep;
    nero_ra_.stamp_base = path_shifter_.getBaseOffset();
    for (const auto & sl : reg) nero_ra_.stamp_ids.push_back(sl.id);
    RCLCPP_INFO(
      getLogger(),
      "[NERO_SOA_ANCHOR] ego shift %.2f rate %.3f/m (%.2f m/s) lat %.2f | reg %zu line(s) base %.2f | re-plan (%s) mode %d %s: base "
      "%.2f, at ego %+.3f / %+.3f m, lines:%s | relaxed %zu cut %zu | fresh:%s",
      y0, rate, rate * getEgoSpeed(), ego_lat, reg.size(), path_shifter_.getBaseOffset(), why.c_str(), nero_ra_.mode, how.c_str(),
      nero_ra_.mode == 1 ? path_shifter_.getBaseOffset() : nero_ra_.base, e0, e1, line_str(lines, 4).c_str(), relaxed, cut + bound_cut,
      line_str(plan, 3).c_str());
  }
  data.new_shift_line = lines;
}

bool StaticObstacleAvoidanceModule::isValidShiftLine(
  const AvoidLineArray & shift_lines, const PathShifter & shifter) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  if (shift_lines.empty()) {
    return true;
  }

  auto shifter_for_validate = shifter;

  addNewShiftLines(shifter_for_validate, shift_lines);

  ShiftedPath proposed_shift_path;
  shifter_for_validate.generate(&proposed_shift_path);

  debug_data_.proposed_spline_shift = proposed_shift_path.shift_length;

  // check offset between new shift path and ego position.
  {
    const auto new_idx = planner_data_->findEgoIndex(proposed_shift_path.path.points);
    const auto new_shift_length = proposed_shift_path.shift_length.at(new_idx);

    constexpr double THRESHOLD = 0.1;
    const auto offset = std::abs(new_shift_length - helper_->getEgoShift());
    if (offset > THRESHOLD && utils::static_obstacle_avoidance::nero_frag::debug()) {
      RCLCPP_INFO(
        getLogger(), "[NERO_SOA_VALID] invalid: offset at ego %.2f (new path %.2f, ego %.2f), lines kept %zu",
        offset, new_shift_length, helper_->getEgoShift(), shifter_for_validate.getShiftLines().size());
    }
    if (offset > THRESHOLD) {
      RCLCPP_DEBUG_THROTTLE(
        getLogger(), *clock_, 1000, "new shift line is invalid. [HUGE OFFSET (%.2f)]", offset);
      return false;
    }
  }

  const auto is_return_shift =
    [](const double start_shift_length, const double end_shift_length, const double threshold) {
      return std::abs(start_shift_length) > threshold && std::abs(end_shift_length) < threshold;
    };

  // check if the vehicle is in road. (yaw angle is not considered)
  {
    const auto minimum_distance = 0.5 * planner_data_->parameters.vehicle_width +
                                  parameters_->hard_drivable_bound_margin -
                                  parameters_->max_deviation_from_lane;

    size_t nero_k = 0;
    for (const auto & shift_line : shift_lines) {
      // NERO_SOA_REPLAN_ANCHOR: a registered line re-registered as it was is not judged again; a carrier starts behind the robot
      // (that part is its own past: only what lies ahead is judged)
      const bool nero_anchor = utils::static_obstacle_avoidance::nero_ra::cfg().on && nero_ra_.mode != 0;
      const size_t nero_i = nero_k++;
      if (nero_anchor && nero_i < nero_ra_.made.size() && nero_ra_.made.at(nero_i) == 0) {
        continue;
      }
      const size_t start_idx =
        nero_anchor ? std::max(shift_line.start_idx, avoid_data_.ego_closest_path_index) : shift_line.start_idx;
      const size_t end_idx = shift_line.end_idx;

      if (is_return_shift(
            shift_line.start_shift_length, shift_line.end_shift_length,
            parameters_->lateral_small_shift_threshold)) {
        continue;
      }

      const auto path = shifter_for_validate.getReferencePath();
      const auto left_bound = lanelet::utils::to2D(toLineString3d(avoid_data_.left_bound));
      const auto right_bound = lanelet::utils::to2D(toLineString3d(avoid_data_.right_bound));
      for (size_t i = start_idx; i <= end_idx; ++i) {
        const auto p = get_point(path.points.at(i));
        lanelet::BasicPoint2d basic_point{p.x, p.y};

        const auto shift_length = proposed_shift_path.shift_length.at(i);
        const auto THRESHOLD = minimum_distance + std::abs(shift_length);

        if (
          utils::static_obstacle_avoidance::nero_frag::debug() &&
          boost::geometry::distance(basic_point, (shift_length > 0.0 ? left_bound : right_bound)) <
            THRESHOLD) {
          RCLCPP_INFO(
            getLogger(), "[NERO_SOA_VALID] invalid: bound %.2f m < %.2f at shift %.2f (point %zu of %zu..%zu)",
            boost::geometry::distance(basic_point, (shift_length > 0.0 ? left_bound : right_bound)), THRESHOLD,
            shift_length, i, start_idx, end_idx);
        }
        if (
          boost::geometry::distance(basic_point, (shift_length > 0.0 ? left_bound : right_bound)) <
          THRESHOLD) {
          RCLCPP_DEBUG_THROTTLE(
            getLogger(), *clock_, 1000,
            "following latest new shift line may cause deviation from drivable area.");
          return false;
        }
      }
    }
  }

  return true;  // valid shift line.
}

// ---- NERO_SOA_EGO_ANCHOR (hopass, 2026-12-09) ----
// Field 12-09 08:55 / 09:15: a person drove part-way round a parked car (or a little into the opposite lane) and pressed
// Autonomous; the module's shift state was its own previous plan (getEgoShift() = the plan at ego, 0 for a fresh module or
// after a new route), so every check (INSUFFICIENT_LONGITUDINAL_DISTANCE, CLOSE_DISTANCE_AVOIDANCE, isShifted, the wait point
// at ego) asked for the whole shift from the lane centre in the metres left, and the path went back to the centre line through
// the parked car's margin (obstacle_stop held the car). While a person drives (Remote, Local, or the chassis taken from
// Autoware = the hand-held; never STOP: nobody drives in STOP) and for after_s after it, a module whose plan is more than tol from
// where the car is takes the car's real lateral offset as its shift at ego (Apollo's lane borrow starts every path at the
// vehicle's l the same way). Value: <tol m>[~<max m>~<max yaw deg>~<after s>~<every>~<slope>]; unset / 0 = off (the car as
// before). The defaults: tol 0.3, max 2.5, yaw 30, after 10, every 1, slope 0.75 (Cfg below).
// max: how far off the reference a car is still anchored (5.0 covers a car about 1.5 m into the opposite lane of e72's 6.9 m home
// lane). every (default 1): while a person drives and the car or the plan is tol off the reference, the plan is made again from
// the car every cycle, not only once the car is tol off the kept plan: a kept return bends away from a car driving straight (its
// S-curve passes 15-20 deg within ~1 m, before the car is tol off it) and the switch then reads "turned" (hopass-4, ol2 runs).
namespace nero_anchor
{
struct Cfg
{
  bool on{false};
  double tol{0.3};
  double max{2.5};
  double yaw_deg{30.0};
  double after_s{10.0};
  bool every{true};
  // the steepest path slope (lateral m per m along) of a quick return from a seeded offset: the jerk-sized return of
  // NERO_SOA_ONCOMING_COMMITTED / neroAnchorReturn at the car's speed (>= 1 m/s) put 4.37 m into 6.0 m (slope 1.46, 56 deg) on
  // the bench (ol2c13-b3): the robot lagged it by 2 m and lane_departure_checker's trajectory deviation raised an MRM. The
  // module's own return of the same offset (slope 0.99) was followed within 0.1 m. 0 = off (the jerk length alone)
  double slope{0.75};
};
inline const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg r;
    const char * v = std::getenv("NERO_SOA_EGO_ANCHOR");
    if (v && *v) {
      std::string t(v);
      for (auto & ch : t) {
        if (ch == '~' || ch == ',') ch = ' ';
      }
      double a = 0.0, b = r.max, y = r.yaw_deg, s = r.after_s, e = 1.0, k = r.slope;
      const int n = std::sscanf(t.c_str(), "%lf %lf %lf %lf %lf %lf", &a, &b, &y, &s, &e, &k);
      if (n >= 1 && a > 0.0) {
        r.on = true;
        r.tol = a;
        if (n >= 2) r.max = b;
        if (n >= 3) r.yaw_deg = y;
        if (n >= 4) r.after_s = s;
        if (n >= 5) r.every = e > 0.5;
        if (n >= 6) r.slope = std::max(k, 0.0);
      }
    }
    std::fprintf(
      stderr, "[NERO_SOA] ego_anchor=%d tol %.2f max %.2f yaw %.0f after %.1f every %d slope %.2f\n", r.on, r.tol, r.max,
      r.yaw_deg, r.after_s, r.every, r.slope);
    return r;
  }();
  return c;
}
// the last time (s, ROS clock) the car was not driven by Autoware: one value per planner process
inline double & last_manual_s()
{
  static double t = -1.0e9;
  return t;
}
}  // namespace nero_anchor

double StaticObstacleAvoidanceModule::neroAnchorReturnLength(const double shift, const double length) const
{
  // a seeded instance (NERO_SOA_EGO_ANCHOR): a quick return no steeper than cfg().slope. A jerk-limited shift's steepest slope
  // is 2 x shift / length (the path shifter's four equal jerk phases)
  const auto & c = nero_anchor::cfg();
  if (!nero_anchor_on_ || c.slope <= 0.0) {
    return length;
  }
  return std::max(length, 2.0 * std::abs(shift) / c.slope);
}

bool StaticObstacleAvoidanceModule::neroEgoAnchorSeed()
{
  using utils::static_obstacle_avoidance::toShiftedPath;
  const auto & c = nero_anchor::cfg();
  nero_anchor_now_ = false;
  if (!c.on) {
    return false;
  }
  const double now = clock_->now().seconds();
  const auto & om = planner_data_->operation_mode;
  using OMS = autoware_adapi_v1_msgs::msg::OperationModeState;
  const bool autoware_drives = om && om->mode == OMS::AUTONOMOUS && om->is_autoware_control_enabled;
  // a person drives: Remote, Local, or the chassis taken from Autoware (the hand-held). STOP is nobody: a car that stood in STOP
  // (placed, or after a cancel) keeps the stock plan (bench c1-b5: a seed of the robot standing 2.10 m off the route lane in STOP
  // ran static avoidance in start_planner's place and the robot never left the dead-end strip)
  const bool person =
    om && (!om->is_autoware_control_enabled || om->mode == OMS::REMOTE || om->mode == OMS::LOCAL);
  if (person) {
    nero_anchor::last_manual_s() = now;
  }
  const bool recent = now - nero_anchor::last_manual_s() < c.after_s;
  const bool idle = getCurrentStatus() == ModuleStatus::IDLE;
  // seed while a person drives; after the switch only a module that has not planned since (fresh, or the idle instance)
  const bool may_seed = person || (autoware_drives && recent && (!helper_->isInitialized() || idle));
  const auto drop = [&](const char * why) {
    // an idle instance still holding a seed once Autoware drives (beyond after_s): back to the stock state, so a stale seed
    // never launches the module with a phantom shift
    if (!nero_anchor_on_ || !idle) return;
    helper_->setPreviousSplineShiftPath(toShiftedPath(getPreviousModuleOutput().path));
    helper_->setPreviousLinearShiftPath(toShiftedPath(getPreviousModuleOutput().path));
    helper_->setPreviousReferencePath(getPreviousModuleOutput().path);
    path_shifter_ = PathShifter{};
    generator_.reset();
    nero_anchor_on_ = false;
    RCLCPP_INFO(getLogger(), "[NERO_SOA_EGO_ANCHOR] dropped the seed of the idle instance (%s)", why);
  };
  if (!may_seed) {
    drop(autoware_drives ? "Autoware drives" : "nobody drives (STOP)");
    return false;
  }
  const auto ref = helper_->getPreviousReferencePath();
  if (ref.points.size() < 2) {
    return false;
  }
  const auto & ego = getEgoPose();
  const double lat = nero_mu::calcLateralOffset(ref.points, ego.position);
  const size_t idx = planner_data_->findEgoIndex(ref.points);
  const double dyaw = autoware_utils::normalize_radian(
    tf2::getYaw(ego.orientation) - tf2::getYaw(ref.points.at(idx).point.pose.orientation));
  if (std::abs(lat) > c.max || std::abs(dyaw) > autoware_utils::deg2rad(c.yaw_deg)) {
    drop("the car is off the reference beyond the anchor's reach");
    return false;
  }
  const double planned = helper_->getEgoShift();
  // while a person drives: again from the car every cycle once the car or the plan is off the reference (Cfg::every)
  const bool each_cycle =
    c.every && person && (std::abs(lat) >= c.tol || std::abs(planned) >= c.tol);
  if (!each_cycle && std::abs(lat - planned) < c.tol) {
    return false;
  }
  // flat profile = the car's offset everywhere: this cycle's lines are generated from it (the path shifter gets the same
  // base offset in neroEgoAnchorBase); the next cycle's previous paths are this cycle's output as usual
  ShiftedPath sp;
  sp.path = ref;
  sp.shift_length.assign(ref.points.size(), lat);
  for (auto & p : sp.path.points) {
    p.point.pose = autoware_utils::calc_offset_pose(p.point.pose, 0.0, lat, 0.0);
  }
  helper_->setPreviousSplineShiftPath(sp);
  helper_->setPreviousLinearShiftPath(sp);
  nero_anchor_on_ = true;
  nero_anchor_now_ = true;
  nero_anchor_lat_ = lat;
  // the seed replaces the shift state (neroEgoAnchorBase drops the registered lines): a quick return frozen into them while
  // a person drove (NERO_SOA_ONCOMING_COMMITTED) is gone with them, so its flag must not hold back the return after the
  // switch (hopass bench ol2c-b3: nero_returning_ left set at the person's drive kept neroAnchorReturn off, +4.4 m for 10 s)
  nero_returning_ = false;
  RCLCPP_INFO_THROTTLE(
    getLogger(), *clock_, 500,
    "[NERO_SOA_EGO_ANCHOR] seed: the car %.2f m from the reference (the plan had %.2f), yaw %.0f deg, %s, %s",
    lat, planned, autoware_utils::rad2deg(dyaw), autoware_drives ? "just switched to Autoware" : "a person drives",
    idle ? "idle instance" : (helper_->isInitialized() ? "running" : "fresh"));
  return true;
}

void StaticObstacleAvoidanceModule::neroAnchorReturn(AvoidancePlanningData & data)
{
  // After the switch a seeded offset is re-planned every cycle while nothing is registered (a manoeuvre that changes every
  // cycle is never activated, so updatePathShifter registers nothing): its return starts a prepare distance ahead and recedes
  // as the car speeds up (hopass bench ol2c: 10 s at +4.4 m in the opposite lane up to 20 km/h, then contact with a car that
  // did not brake). Once Autoware drives, with nothing registered and no target ahead needing the shift, the return is frozen
  // in place as NERO_SOA_ONCOMING_COMMITTED's quick return does: from the car's offset back to the lane centre, starting where
  // the rear clears a passed target, over the max-jerk distance at the car's speed (>= 1 m/s), unless the way back is blocked.
  const auto & om = planner_data_->operation_mode;
  const bool autoware_drives =
    om && om->mode == autoware_adapi_v1_msgs::msg::OperationModeState::AUTONOMOUS && om->is_autoware_control_enabled;
  if (!autoware_drives) {
    return;
  }
  if (!path_shifter_.getShiftLines().empty()) {
    return;  // something is registered: the module's own flow carries it
  }
  const auto ego_shift = helper_->getEgoShift();
  if (std::abs(ego_shift) < nero_anchor::cfg().tol) {
    return;
  }
  if (nero_returning_ || nero_paused_ || nero_cgw_active_) {
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 1000, "[NERO_SOA_EGO_ANCHOR] the seeded offset (%.2f m) is left to %s", ego_shift,
      nero_returning_ ? "the oncoming quick return" : (nero_paused_ ? "the oncoming pause" : "the give-way"));
    return;
  }
  const auto & vp = planner_data_->parameters;
  const auto & points = data.reference_path.points;
  double clear = 0.0;
  for (const auto & o : data.target_objects) {
    if (!o.avoid_required) continue;
    if (o.longitudinal > vp.base_link2front) return;  // a target ahead still needs the shift
    const auto poly = autoware_utils::to_polygon2d(o.object.kinematics.initial_pose_with_covariance.pose, o.object.shape);
    for (const auto & q : poly.outer()) {
      const double s = nero_mu::calcSignedArcLength(
        points, getEgoPosition(), autoware_utils::create_point(q.x(), q.y(), 0.0));
      clear = std::max(clear, s + vp.base_link2rear + nero_ovl::BESIDE_MARGIN);
    }
  }
  const double v = std::max(getEgoSpeed(), 1.0);
  const double length = neroAnchorReturnLength(ego_shift, std::max(
    nero_ovl::MIN_EASE_DISTANCE, autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                                   std::abs(ego_shift), parameters_->lateral_max_jerk_map.back(), v)));
  const auto blocker = neroReturnBlocker(data, ego_shift, clear, length);
  if (!blocker.empty()) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 1000, "[NERO_SOA_EGO_ANCHOR] the way back into the lane is blocked (%s): the offset is held",
      blocker.c_str());
    return;
  }
  neroFreezeShift(data, ego_shift, 0.0, clear, length);
  data.new_shift_line.clear();
  data.safe_shift_line.clear();
  RCLCPP_WARN(
    getLogger(), "[NERO_SOA_EGO_ANCHOR] Autoware drives the seeded offset: back into the lane from %.1f m ahead over %.1f m "
    "(shift %.2f m, v %.2f)", clear, length, ego_shift, getEgoSpeed());
}

void StaticObstacleAvoidanceModule::neroEgoAnchorBase(const AvoidancePlanningData & data)
{
  const auto & points = data.reference_path.points;
  const auto ego_idx = data.ego_closest_path_index;
  if (points.size() < 3 || ego_idx + 2 >= points.size()) {
    return;
  }
  ShiftLine passed;
  passed.start = points.at(ego_idx > 0 ? ego_idx - 1 : 0).point.pose;
  passed.end = points.at(ego_idx).point.pose;
  passed.start_shift_length = nero_anchor_lat_;
  passed.end_shift_length = nero_anchor_lat_;
  path_shifter_.setShiftLines(ShiftLineArray{passed});
  path_shifter_.removeBehindShiftLineAndSetBaseOffset(ego_idx);
  path_shifter_.setShiftLines(ShiftLineArray{});
  generator_.reset();
}

void StaticObstacleAvoidanceModule::updateData()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  using utils::static_obstacle_avoidance::toShiftedPath;

  helper_->setData(planner_data_);

  if (!helper_->isInitialized()) {
    helper_->setPreviousSplineShiftPath(toShiftedPath(getPreviousModuleOutput().path));
    helper_->setPreviousLinearShiftPath(toShiftedPath(getPreviousModuleOutput().path));
    helper_->setPreviousReferencePath(getPreviousModuleOutput().path);
    helper_->setPreviousDrivingLanes(utils::static_obstacle_avoidance::getCurrentLanesFromPath(
      getPreviousModuleOutput().reference_path, planner_data_));
  }

  // NERO_SOA_EGO_ANCHOR (hopass): the shift state from where the car is (see neroEgoAnchorSeed)
  neroEgoAnchorSeed();

  debug_data_ = DebugData();
  avoid_data_ = AvoidancePlanningData();

  // update base path and target objects.
  fillFundamentalData(avoid_data_, debug_data_);
  if (nero_anchor_now_) {
    neroEgoAnchorBase(avoid_data_);
  }

  // NERO_SOA_ABLC_HANDOFF (mainlane): a static avoidance that is not approved yet (a waiting candidate) holds the slot's
  // new-launch lock from the moment it registers a line (updatePathShifter -> lockNewModuleLaunch) until it exits, and the
  // manager then drops every other request in the slot: avoidance_by_lane_change requested a change past a wall for 6 s while
  // this module waited to nudge past kerb-parked cars, and the robot stood 5 m before the wall (sim S4 r32). While avoidance by
  // lane change claims an object, release the lock: it comes first in the slot and takes over; this module's nudges come back
  // once it stops claiming. An approved static avoidance keeps its lock (it already moves).
  if (
    utils::static_obstacle_avoidance::nero_ablc_handoff_hold() > 0.0 && isLockedNewModuleLaunch() &&
    getCurrentStatus() != ModuleStatus::RUNNING &&
    utils::static_obstacle_avoidance::nero_ablc_claim_any(clock_->now().seconds())) {
    unlockNewModuleLaunch();
    static double last_log = 0.0;
    const double now = clock_->now().seconds();
    if (now - last_log > 2.0) {
      last_log = now;
      RCLCPP_INFO(getLogger(), "[NERO_SOA_ABLC] waiting candidate released its launch lock: avoidance by lane change claims");
    }
  }

  // an empty path will kill further processing
  if (avoid_data_.reference_path.points.empty()) {
    return;
  }

  // update shift line generator.
  generator_.setData(planner_data_);
  generator_.setPathShifter(path_shifter_);
  generator_.setHelper(helper_);
  // NERO_SOA_EGO_ANCHOR: a seeded instance with nothing registered takes its first fresh plan (the return from the car's offset
  // among it) as a module that made the shift itself has it registered (neroAnchorCandidates). false with the switch unset.
  generator_.neroEgoAnchorSeeded(nero_anchor_on_);
  generator_.update(avoid_data_, debug_data_);

  // update shift line and check path safety.
  fillShiftLine(avoid_data_, debug_data_);

  // update ego behavior.
  fillEgoStatus(avoid_data_, debug_data_);

  if (nero_soa::env().gap && !avoid_data_.target_objects.empty()) {
    const auto & d = avoid_data_;
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 500,
      "[NERO_SOA_STATE] v %.2f safe %d valid %d ready %d comf %d avoid_req %d yield %d shifted %d req_op %d "
      "gap_v %.2f s_hold %.1f stop_line %.1f targets %zu",
      getEgoSpeed(), d.safe, d.valid, d.ready, d.comfortable, d.avoid_required, d.yield_required,
      helper_->isShifted(), d.request_operator, nero_gap_v_, nero_gap_s_hold_,
      d.to_stop_line < 1e6 ? d.to_stop_line : -1.0, d.target_objects.size());
  }

  if (nero_side::cfg().on) {
    neroSideWaitUpdate(avoid_data_);  // NERO_SOA_SIDE_LANE: latch / release the side wait
  }

  if (nero_side::cfg().on && nero_side::cfg().debug >= 2) {
    // NERO_SOA_SIDE_LANE debug 2 (log only): every target every cycle (soa-1's [NERO_SOA_TGT] format) + the side state
    for (const auto & o : avoid_data_.target_objects) {
      const double ov = o.overhang_points.empty() ? std::numeric_limits<double>::quiet_NaN() : o.overhang_points.front().first;
      const double m = o.avoid_margin ? o.avoid_margin.value() : std::numeric_limits<double>::quiet_NaN();
      const double req = (o.overhang_points.empty() || !o.avoid_margin)
                           ? std::numeric_limits<double>::quiet_NaN()
                           : helper_->getShiftLength(o, utils::static_obstacle_avoidance::isOnRight(o), m);
      RCLCPP_INFO(
        getLogger(), "[NERO_SOA_TGT] %s cls %d info %s req_av %d lon %.1f len %.1f overhang %.2f margin %.2f desired %.2f env %.1f m2 plan %.2f",
        to_hex_string(o.object.object_id).substr(0, 8).c_str(),
        static_cast<int>(utils::getHighestProbLabel(o.object.classification)), magic_enum::enum_name(o.info).data(),
        static_cast<int>(o.avoid_required), o.longitudinal, o.length, ov, m, req, boost::geometry::area(o.envelope_poly),
        helper_->getShift(o.getPosition()));
    }
    const auto & d = avoid_data_;
    RCLCPP_INFO(
      getLogger(),
      "[NERO_SOA_SIDEDBG] v %.2f ego_shift %.2f over %.2f shifted %d plan_out %d safe %d yield %d side_unsafe %d (%s) paused %d "
      "side %d pass %d stop %.1f stop_line %.1f wait %s",
      getEgoSpeed(), helper_->getEgoShift(), neroBodyOverLaneBound(), helper_->isShifted(),
      nero_side_plan_out_, d.safe, d.yield_required, nero_side_unsafe_,
      nero_side_unsafe_ ? nero_side_who_.c_str() : "-", nero_paused_, nero_side_pause_, nero_side_pass_,
      nero_side_stop_ ? nero_mu::calcSignedArcLength(d.reference_path.points, getEgoPosition(), nero_side_stop_.value())
                      : -1.0,
      d.to_stop_line < 1e6 ? d.to_stop_line : -1.0,
      nero_side_wait_id_.empty() ? "-" : nero_side_wait_id_.substr(0, 4).c_str());
  }

  if (nero_pause_start_) {  // NERO_SOA_ONCOMING_PAUSE: the pause starts this cycle
    neroFreezeShift(avoid_data_, nero_pause_shift_, nero_pause_ease_);
    nero_pause_start_ = false;
  }
  if (nero_cgw_start_) {  // NERO_SOA_CORRIDOR_GIVEWAY: the keep-right line from ego's shift
    if (nero_cgw_on_ > -1e8 && !nero_cgw_back_) {
      neroFreezeShift(avoid_data_, nero_cgw_shift_, nero_cgw_ease_, nero_cgw_on_start_, nero_cgw_on_len_, nero_cgw_on_);
    } else {
      neroFreezeShift(avoid_data_, nero_cgw_shift_, nero_cgw_ease_);
    }
    avoid_data_.new_shift_line.clear();
    avoid_data_.safe_shift_line.clear();
    nero_cgw_start_ = false;
  }
  if (nero_ovl::active()) {
    neroOncomingReturn(avoid_data_);  // NERO_SOA_ONCOMING_COMMITTED
  }
  if (nero_rcl::on()) {
    neroReturnClear(avoid_data_);  // NERO_SOA_RETURN_CLEAR
  }
  if (nero_anchor_on_) {
    neroAnchorReturn(avoid_data_);  // NERO_SOA_EGO_ANCHOR: the seeded offset's return, frozen once Autoware drives
  }

  if (nero_ovl::env().debug) {
    neroOncomingDebugLog();  // NERO_SOA_ONCOMING_DEBUG (log only)
  }

  // update debug data.
  fillDebugData(avoid_data_, debug_data_);

  // update rtc status.
  updateRTCData();

  // update interest objects data
  for (const auto & [uuid, data] : debug_data_.collision_check) {
    const auto color = data.is_safe ? ColorName::GREEN : ColorName::RED;
    setObjectsOfInterestData(data.current_obj_pose, data.obj_shape, color);
  }

  safe_ = avoid_data_.safe;

  if (!force_deactivated_) {
    last_deactivation_triggered_time_ = clock_->now();
    force_deactivated_ = avoid_data_.force_deactivated;
    return;
  }

  if (
    (clock_->now() - last_deactivation_triggered_time_).seconds() >
    parameters_->force_deactivate_duration_time) {
    RCLCPP_INFO_THROTTLE(getLogger(), *clock_, 3000, "The force deactivation is released");
    force_deactivated_ = false;
  }
}

void StaticObstacleAvoidanceModule::processOnEntry()
{
  initVariables();
  if (nero_cgw_active_) {
    nero_cgw_start_ = true;  // NERO_SOA_CORRIDOR_GIVEWAY launched the module: the keep-right line again (path_shifter_ reset)
  }
}

void StaticObstacleAvoidanceModule::processOnExit()
{
  initVariables();
  initRTCStatus();
}

void StaticObstacleAvoidanceModule::initVariables()
{
  helper_->reset();
  generator_.reset();
  path_shifter_ = PathShifter{};
  gone_round_ids_.clear();
  gone_round_.clear();
  nero_anchor_on_ = false;  // NERO_SOA_EGO_ANCHOR
  nero_anchor_now_ = false;
  debug_data_ = DebugData();
  debug_marker_.markers.clear();
  resetPathCandidate();
  resetPathReference();
  arrived_path_end_ = false;
  ignore_signal_ids_.clear();
  nero_paused_ = false;
    nero_pause_pass_ = false;
  nero_pause_start_ = false;
  nero_side_pause_ = false;  // NERO_SOA_SIDE_LANE
  nero_side_pass_ = false;
  nero_side_wait_id_.clear();
  nero_side_noshift_since_ = -1.0;
  nero_side_stop_.reset();
  nero_stop_now_ = false;
  nero_returning_ = false;
  nero_onc_.reset();
  nero_lane_latch_.clear();
  nero_lane_stop_.reset();
}

void StaticObstacleAvoidanceModule::initRTCStatus()
{
  left_shift_array_.clear();
  right_shift_array_.clear();
  uuid_map_.at("left") = generate_uuid();
  uuid_map_.at("right") = generate_uuid();
  candidate_uuid_ = generate_uuid();
}

void StaticObstacleAvoidanceModule::updateRTCData()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & data = avoid_data_;

  updateRegisteredRTCStatus(helper_->getPreviousSplineShiftPath().path);

  const auto candidates = data.safe ? data.safe_shift_line : data.new_shift_line;

  if (candidates.empty()) {
    removeCandidateRTCStatus();
    return;
  }

  const auto shift_line = helper_->getMainShiftLine(candidates);
  double relative_shift = helper_->getRelativeShiftToPath(shift_line);
  // NERO_SOA_REPLAN_ANCHOR fb16: a re-plan whose every line ends on the registered path (a new shape to the same levels) has no
  // relative shift; stock then registers no candidate status ("Direction is UNKNOWN") and the module is never activated for it, a
  // wait that only the next change of the needs ends (n24 sim 1125-223906, 31.04-31.84 s). Its direction is that of its largest
  // lateral change; the status carries the same isExecutionReady() (safe, comfortable, valid, ready) as any other.
  if (
    utils::static_obstacle_avoidance::nero_ra::cfg().on && nero_ra_.mode != 0 && std::abs(relative_shift) < 1.0e-6) {
    double largest = 0.0;
    for (const auto & l : candidates) {
      const double d = l.end_shift_length - l.start_shift_length;
      if (std::abs(d) > std::abs(largest)) largest = d;
    }
    if (std::abs(largest) > 1.0e-6) {
      relative_shift = std::copysign(1.0e-3, largest);
      RCLCPP_INFO_THROTTLE(
        getLogger(), *clock_, 1000,
        "[NERO_SOA_ANCHOR] RTC: the re-plan ends on the registered path everywhere; its candidate status takes the direction of "
        "its largest change (%+.2f m)",
        largest);
    }
  }
  if (relative_shift > 0.0) {
    removePreviousRTCStatusRight();
  } else if (relative_shift < 0.0) {
    removePreviousRTCStatusLeft();
  } else {
    RCLCPP_WARN_STREAM(getLogger(), "Direction is UNKNOWN");
  }

  CandidateOutput output;

  const auto & sl_front = candidates.front();
  const auto & sl_back = candidates.back();

  output.path_candidate = data.candidate_path.path;
  output.lateral_shift = relative_shift;
  output.start_distance_to_path_change = sl_front.start_longitudinal;
  output.finish_distance_to_path_change = sl_back.end_longitudinal;

  updateCandidateRTCStatus(output);
}

void StaticObstacleAvoidanceModule::updateInfoMarker(const AvoidancePlanningData & data) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  using utils::static_obstacle_avoidance::createAmbiguousObjectsMarkerArray;
  using utils::static_obstacle_avoidance::createStopTargetObjectMarkerArray;
  using utils::static_obstacle_avoidance::createTargetObjectsMarkerArray;

  info_marker_.markers.clear();
  append_marker_array(
    createTargetObjectsMarkerArray(data.target_objects, "target_objects"), &info_marker_);
  append_marker_array(createStopTargetObjectMarkerArray(data), &info_marker_);
  append_marker_array(
    createAmbiguousObjectsMarkerArray(
      data.target_objects, getEgoPose(), parameters_->policy_ambiguous_vehicle),
    &info_marker_);
}

void StaticObstacleAvoidanceModule::updateDebugMarker(
  const BehaviorModuleOutput & output, const AvoidancePlanningData & data,
  const PathShifter & shifter, const DebugData & debug) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  debug_marker_.markers.clear();
  debug_marker_ = utils::static_obstacle_avoidance::createDebugMarkerArray(
    output, data, shifter, debug, parameters_);
}

void StaticObstacleAvoidanceModule::updateAvoidanceDebugData(
  std::vector<AvoidanceDebugMsg> & avoidance_debug_msg_array) const
{
  debug_data_.avoidance_debug_msg_array.avoidance_info.clear();
  auto & debug_data_avoidance = debug_data_.avoidance_debug_msg_array.avoidance_info;
  debug_data_avoidance = avoidance_debug_msg_array;
  if (!debug_avoidance_initializer_for_shift_line_.empty()) {
    const bool is_info_old_ =
      (clock_->now() - debug_avoidance_initializer_for_shift_line_time_).seconds() > 0.1;
    if (!is_info_old_) {
      debug_data_avoidance.insert(
        debug_data_avoidance.end(), debug_avoidance_initializer_for_shift_line_.begin(),
        debug_avoidance_initializer_for_shift_line_.end());
    }
  }
}

double StaticObstacleAvoidanceModule::calcDistanceToStopLine(const ObjectData & object) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & p = parameters_;
  const auto & vehicle_width = planner_data_->parameters.vehicle_width;

  //         D5
  //      |<---->|                               D4
  //      |<----------------------------------------------------------------------->|
  // +-----------+            D1                 D2                      D3         +-----------+
  // |           |        |<------->|<------------------------->|<----------------->|           |
  // |    ego    |======= x ======= x ========================= x ==================|    obj    |
  // |           |    stop_point  avoid                       avoid                 |           |
  // +-----------+                start                        end                  +-----------+
  //
  // D1: p.min_prepare_distance
  // D2: min_avoid_distance
  // D3: longitudinal_avoid_margin_front (margin + D5)
  // D4: o_front.longitudinal
  // D5: additional_buffer_longitudinal (base_link2front or 0 depending on the
  // use_conservative_buffer_longitudinal)

  const auto object_type = utils::getHighestProbLabel(object.object.classification);
  const auto object_parameter = parameters_->object_parameters.at(object_type);

  const auto lateral_hard_margin = object.is_parked
                                     ? object_parameter.lateral_hard_margin_for_parked_vehicle
                                     : object_parameter.lateral_hard_margin;
  const auto avoid_margin = lateral_hard_margin * object.distance_factor +
                            object_parameter.lateral_soft_margin + 0.5 * vehicle_width;
  const auto avoidance_distance = helper_->getMinAvoidanceDistance(helper_->getShiftLength(
    object, utils::static_obstacle_avoidance::isOnRight(object), avoid_margin));
  const auto constant_distance = helper_->getFrontConstantDistance(object);
  const auto prepare_distance = helper_->getNominalPrepareDistance(0.0);

  return object.longitudinal -
         std::min(
           avoidance_distance + constant_distance + prepare_distance + p->stop_buffer,
           p->stop_max_distance);
}

void StaticObstacleAvoidanceModule::insertReturnDeadLine(
  const bool use_constraints_for_decel, ShiftedPath & shifted_path) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & data = avoid_data_;

  if (data.to_return_point > planner_data_->parameters.forward_path_length) {
    RCLCPP_DEBUG(getLogger(), "return dead line is far enough.");
    return;
  }

  const auto shift_length = path_shifter_.getLastShiftLength();

  if (std::abs(shift_length) < 1e-3) {
    RCLCPP_DEBUG(getLogger(), "don't have to consider return shift.");
    return;
  }

  if (data.new_shift_line.empty()) {
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 3000, "module doesn't have return shift line.");
    return;
  }

  if (!helper_->isFeasible(data.new_shift_line)) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 3000, "return shift line is not feasible. do nothing..");
    return;
  }

  // Consider the difference in path length between the shifted path and original path (the path
  // that is shifted inward has a shorter distance to the end of the path than the other one.)
  const auto & to_reference_path_end = data.arclength_from_ego.back();
  const auto to_shifted_path_end = nero_mu::calcSignedArcLength(
    shifted_path.path.points, getEgoPosition(), shifted_path.path.points.size() - 1);
  const auto buffer = std::max(0.0, to_shifted_path_end - to_reference_path_end);

  const auto min_return_distance =
    helper_->getMinAvoidanceDistance(shift_length) + helper_->getNominalPrepareDistance(0.0);
  const auto to_stop_line = data.to_return_point - min_return_distance - buffer;
  if (to_stop_line < -1.0 * parameters_->stop_buffer) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 3000, "ego overran return shift dead line. do nothing.");
    return;
  }

  // If we don't need to consider deceleration constraints, insert a deceleration point
  // and return immediately
  if (!use_constraints_for_decel) {
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), to_stop_line - parameters_->stop_buffer, 0.0, shifted_path.path,
      stop_pose_);
    return;
  }

  // If the stop distance is not enough for comfortable stop, don't insert wait point.
  const auto is_comfortable_stop = helper_->getFeasibleDecelDistance(0.0) < to_stop_line;
  if (!is_comfortable_stop) {
    RCLCPP_DEBUG(getLogger(), "stop distance is not enough.");
    return;
  }

  utils::static_obstacle_avoidance::insertDecelPoint(
    getEgoPosition(), to_stop_line - parameters_->stop_buffer, 0.0, shifted_path.path, stop_pose_);

  // insert slow down speed.
  const double current_target_velocity = autoware::motion_utils::calc_feasible_velocity_from_jerk(
    shift_length, helper_->getLateralMinJerkLimit(), to_stop_line);
  if (current_target_velocity < getEgoSpeed()) {
    RCLCPP_DEBUG(getLogger(), "current velocity exceeds target slow down speed.");
    return;
  }

  const auto start_idx = planner_data_->findEgoIndex(shifted_path.path.points);
  for (size_t i = start_idx; i < shifted_path.path.points.size(); ++i) {
    const auto distance_from_ego =
      nero_mu::calcSignedArcLength(shifted_path.path.points, start_idx, i);

    // slow down speed is inserted only in front of the object.
    const auto shift_longitudinal_distance = to_stop_line - distance_from_ego;
    if (shift_longitudinal_distance < 0.0) {
      break;
    }

    // target speed with nominal jerk limits.
    const double v_target = autoware::motion_utils::calc_feasible_velocity_from_jerk(
      shift_length, helper_->getLateralMinJerkLimit(), shift_longitudinal_distance);
    const double v_original = shifted_path.path.points.at(i).point.longitudinal_velocity_mps;
    const double v_insert =
      std::max(v_target - parameters_->buf_slow_down_speed, parameters_->min_slow_down_speed);

    shifted_path.path.points.at(i).point.longitudinal_velocity_mps = std::min(v_original, v_insert);
  }
}

void StaticObstacleAvoidanceModule::insertWaitPoint(
  const bool use_constraints_for_decel, ShiftedPath & shifted_path) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & data = avoid_data_;

  // If avoidance path is NOT valid, don't insert any stop points.
  if (!data.valid) {
    return;
  }

  if (!data.stop_target_object) {
    return;
  }

  if (helper_->isShifted()) {
    return;
  }

  if (data.stop_target_object.value().info == ObjectInfo::CLOSE_DISTANCE_AVOIDANCE) {
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), 0.0, 0.0, shifted_path.path, stop_pose_);
    return;
  }

  if (data.to_stop_line < -1.0 * parameters_->stop_buffer) {
    RCLCPP_WARN_THROTTLE(
      getLogger(), *clock_, 3000, "ego overran avoidance dead line. do nothing.");
    return;
  }

  // If we don't need to consider deceleration constraints, insert a deceleration point
  // and return immediately
  if (!use_constraints_for_decel) {
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), data.to_stop_line, 0.0, shifted_path.path, stop_pose_);
    return;
  }

  // If the stop distance is not enough for comfortable stop, don't insert wait point.
  const auto is_comfortable_stop = helper_->getFeasibleDecelDistance(0.0) < data.to_stop_line;
  const auto is_slow_speed = getEgoSpeed() < parameters_->min_slow_down_speed;
  if (!is_comfortable_stop && !is_slow_speed) {
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 3000, "not execute uncomfortable deceleration.");
    return;
  }

  // If target object can be stopped for, insert a deceleration point and return
  if (data.stop_target_object.value().is_stoppable) {
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), data.to_stop_line, 0.0, shifted_path.path, stop_pose_);
    return;
  }

  // If the object cannot be stopped for, calculate a "mild" deceleration distance
  // and insert a deceleration point at that distance
  const auto stop_distance = helper_->getFeasibleDecelDistance(0.0, false);
  utils::static_obstacle_avoidance::insertDecelPoint(
    getEgoPosition(), stop_distance, 0.0, shifted_path.path, stop_pose_);
}

bool StaticObstacleAvoidanceModule::neroHoldReachable(const AvoidancePlanningData & data) const
{
  const auto & points = data.candidate_path.path.points;
  if (points.empty()) {
    nero_hold_cand_m_ = -1.0;
    return false;
  }

  constexpr double margin = 1.0;        // [m] before the last point inside
  constexpr double deceleration = 1.0;  // [m/s2]
  const double v = getEgoSpeed();
  nero_hold_cand_m_ = utils::static_obstacle_avoidance::calcDistanceInsideLanes(
    points, getEgoPosition(), planner_data_->findEgoIndex(points), margin + v * v / (2.0 * deceleration),
    data.current_lanelets, planner_data_->parameters);
  const double distance = nero_hold_cand_m_ - margin;
  return distance > 0.0 && v * v <= 2.0 * deceleration * distance;
}

void StaticObstacleAvoidanceModule::insertStopPoint(
  const bool use_constraints_for_decel, ShiftedPath & shifted_path) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & data = avoid_data_;

  if (data.safe) {
    return;
  }

  if (!parameters_->enable_yield_maneuver_during_shifting) {
    return;
  }

  const auto stop_idx = [&]() {
    const auto ego_idx = planner_data_->findEgoIndex(shifted_path.path.points);
    const auto num_points = shifted_path.path.points.size();
    const auto out_idx = utils::static_obstacle_avoidance::findFirstPointOutOfLanes(
      shifted_path.path.points, ego_idx, num_points, data.current_lanelets, planner_data_->parameters);
    // NERO (2026-12-09 13:47 car abort): when the path starts at ego (a route set from where the car stands) and its
    // first point is already outside the lane, idx - 1 wrapped round to SIZE_MAX and calcSignedArcLength threw
    // std::out_of_range, killing behavior_planning_container. Stop at the path's first point instead (= ego).
    return std::max(out_idx.value_or(num_points), size_t{1}) - 1;
  }();

  const auto stop_distance = nero_mu::calcSignedArcLength(
    shifted_path.path.points, getEgoPosition(), stop_idx);

  // NERO_SOA_HOLD_REACH: NERO_SOA_HOLD_IN_LANE's stop (moving) only where its own bar holds on THIS path: reachable at <= 1 m/s2 with
  // the guard's 1.0 m margin (v^2 <= 2 * 1.0 * (d - 1.0)); once placed, kept while the hold lasts unless it would need more than
  // 2.0 m/s2 (v^2 > 2 * 2.0 * d: the output path's stop jumped to the robot); the end of a stop it is meeting never trips that
  if (nero_hold_moving_ && (nero_hreach::cfg().on || nero_hreach::cfg().debug >= 1)) {
    const double v = getEgoSpeed();
    const double need = 1.0 + v * v / (2.0 * 1.0);
    const double need_kept = v * v / (2.0 * 2.0);
    const bool ok = stop_distance >= need || (nero_hold_latched_ && stop_distance >= need_kept);
    if (!ok || nero_hreach::cfg().debug >= 1) {
      RCLCPP_WARN(
        getLogger(),
        "[NERO_SOA_HOLD_REACH] the hold's stop %.1f m ahead on the output path (the guard read at least %.1f m on the candidate), v %.2f a %.2f: "
        "needs %.1f m (%.1f m once placed)%s -> %s",
        stop_distance, nero_hold_cand_m_, v, planner_data_->self_acceleration->accel.accel.linear.x, need, need_kept,
        nero_hold_latched_ ? " (placed before)" : "",
        ok ? "placed" : (nero_hreach::cfg().on ? "no stop (the shift goes on, as stock)" : "placed (rule off)"));
    }
    if (nero_hreach::cfg().on) {
      nero_hold_latched_ = ok;
      if (!ok) return;
    }
  }

  // If we don't need to consider deceleration constraints, insert a deceleration point
  // and return immediately
  if (!use_constraints_for_decel) {
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), stop_distance, 0.0, shifted_path.path, stop_pose_);
    return;
  }

  // Otherwise, consider deceleration constraints before inserting deceleration point
  const auto decel_distance = helper_->getFeasibleDecelDistance(0.0, false);
  if (stop_distance < decel_distance) {
    return;
  }

  constexpr double MARGIN = 1.0;
  utils::static_obstacle_avoidance::insertDecelPoint(
    getEgoPosition(), stop_distance - MARGIN, 0.0, shifted_path.path, stop_pose_);
}

void StaticObstacleAvoidanceModule::insertPrepareVelocity(ShiftedPath & shifted_path) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & data = avoid_data_;

  // If avoidance path is NOT safe, don't insert any slow down sections.
  if (!data.safe && !data.stop_target_object) {
    return;
  }

  // If avoidance path is NOT safe, don't insert any slow down sections.
  if (!data.valid) {
    return;
  }

  // do nothing if there is no avoidance target.
  if (data.target_objects.empty()) {
    return;
  }

  // insert slow down speed only when the avoidance maneuver is not initiated.
  if (helper_->isShifted()) {
    return;
  }

  // insert slow down speed only when no shift line is approved.
  if (!path_shifter_.getShiftLines().empty()) {
    return;
  }

  // NERO_SOA_STOP_SIGN_FIRST: while the shift waits for the stop at a stop sign, the stop sign brings the robot to rest before the
  // target; the prepare slow-down (velocity_map's lowest speed before the target) only made a -2.3 m/s2 brake and a 7 s crawl to the
  // line (sim 1127-042624)
  if (nero_ssf::cfg().on && nero_ssf::hold().on) {
    return;
  }

  const auto itr = std::find_if(
    data.target_objects.begin(), data.target_objects.end(),
    [](const auto & o) { return o.avoid_required; });

  const auto object = [&]() -> std::optional<ObjectData> {
    if (!data.yield_required) {
      return data.target_objects.front();
    }

    if (itr == data.target_objects.end()) {
      return std::nullopt;
    }

    return *itr;
  }();

  // do nothing if it can't avoid at the moment and avoidance is NOT definitely necessary.
  if (!object.has_value()) {
    return;
  }

  if (helper_->isAbsolutelyNotAvoidable(object.value())) {
    return;
  }

  // calculate shift length for front object.
  const auto & vehicle_width = planner_data_->parameters.vehicle_width;
  const auto object_type = utils::getHighestProbLabel(object.value().object.classification);
  const auto object_parameter = parameters_->object_parameters.at(object_type);
  const auto lateral_hard_margin = object.value().is_parked
                                     ? object_parameter.lateral_hard_margin_for_parked_vehicle
                                     : object_parameter.lateral_hard_margin;
  const auto avoid_margin = lateral_hard_margin * object.value().distance_factor +
                            object_parameter.lateral_soft_margin + 0.5 * vehicle_width;
  const auto shift_length = helper_->getShiftLength(
    object.value(), utils::static_obstacle_avoidance::isOnRight(object.value()), avoid_margin);

  // check slow down feasibility
  const auto min_avoid_distance = helper_->getMinAvoidanceDistance(shift_length);
  const auto distance_to_object = object.value().longitudinal;
  const auto remaining_distance = distance_to_object - min_avoid_distance;
  const auto decel_distance = helper_->getFeasibleDecelDistance(parameters_->velocity_map.front());
  if (remaining_distance < decel_distance) {
    return;
  }

  // decide slow down lower limit.
  const auto lower_speed = object.value().avoid_required ? 0.0 : parameters_->min_slow_down_speed;

  // insert slow down speed.
  const double current_target_velocity = autoware::motion_utils::calc_feasible_velocity_from_jerk(
    shift_length, helper_->getLateralMinJerkLimit(), distance_to_object);
  // NERO_SOA_FIX_10794 (upstream #10794): the stock test is inverted
  const bool too_fast_for_nominal_shift =
    nero_soa::env().fix_10794
      ? current_target_velocity + parameters_->buf_slow_down_speed < getEgoSpeed()
      : current_target_velocity < getEgoSpeed() + parameters_->buf_slow_down_speed;
  if (too_fast_for_nominal_shift) {
    utils::static_obstacle_avoidance::insertDecelPoint(
      getEgoPosition(), decel_distance, parameters_->velocity_map.front(), shifted_path.path,
      slow_pose_);
    return;
  }

  const auto start_idx = planner_data_->findEgoIndex(shifted_path.path.points);
  for (size_t i = start_idx; i < shifted_path.path.points.size(); ++i) {
    const auto distance_from_ego =
      nero_mu::calcSignedArcLength(shifted_path.path.points, start_idx, i);

    // slow down speed is inserted only in front of the object.
    const auto shift_longitudinal_distance = distance_to_object - distance_from_ego;
    if (shift_longitudinal_distance < min_avoid_distance) {
      break;
    }

    // target speed with nominal jerk limits.
    const double v_target = autoware::motion_utils::calc_feasible_velocity_from_jerk(
      shift_length, helper_->getLateralMinJerkLimit(), shift_longitudinal_distance);
    const double v_original = shifted_path.path.points.at(i).point.longitudinal_velocity_mps;
    const double v_insert = std::max(v_target - parameters_->buf_slow_down_speed, lower_speed);

    shifted_path.path.points.at(i).point.longitudinal_velocity_mps = std::min(v_original, v_insert);
  }

  const auto slow_pose_opt = nero_mu::calcLongitudinalOffsetPose(
    shifted_path.path.points, start_idx, distance_to_object);
  slow_pose_ = slow_pose_opt.has_value() ? PoseWithDetailOpt(PoseWithDetail(slow_pose_opt.value()))
                                         : std::nullopt;
}

void StaticObstacleAvoidanceModule::insertAvoidanceVelocity(ShiftedPath & shifted_path) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);
  const auto & data = avoid_data_;

  // do nothing if no shift line is approved.
  if (path_shifter_.getShiftLines().empty()) {
    return;
  }

  // do nothing if there is no avoidance target.
  if (data.target_objects.empty()) {
    return;
  }

  const auto [distance_to_accel_end_point, v_max] =
    helper_->getDistanceToAccelEndPoint(shifted_path.path);
  if (distance_to_accel_end_point < 1e-3) {
    return;
  }

  const auto start_idx = planner_data_->findEgoIndex(shifted_path.path.points);
  for (size_t i = start_idx; i < shifted_path.path.points.size(); ++i) {
    const auto distance_from_ego =
      nero_mu::calcSignedArcLength(shifted_path.path.points, start_idx, i);

    // slow down speed is inserted only in front of the object.
    const auto accel_distance = distance_to_accel_end_point - distance_from_ego;
    if (accel_distance < 0.0) {
      break;
    }

    const double v_target_square =
      v_max * v_max - 2.0 * parameters_->max_acceleration * accel_distance;
    if (v_target_square < 1e-3) {
      break;
    }

    // target speed with nominal jerk limits.
    const double v_target = std::max(getEgoSpeed(), std::sqrt(v_target_square));
    const double v_original = shifted_path.path.points.at(i).point.longitudinal_velocity_mps;
    shifted_path.path.points.at(i).point.longitudinal_velocity_mps = std::min(v_original, v_target);
  }

  const auto slow_pose_opt = nero_mu::calcLongitudinalOffsetPose(
    shifted_path.path.points, start_idx, distance_to_accel_end_point);
  slow_pose_ = slow_pose_opt.has_value() ? PoseWithDetailOpt(PoseWithDetail(slow_pose_opt.value()))
                                         : std::nullopt;
}

std::shared_ptr<AvoidanceDebugMsgArray> StaticObstacleAvoidanceModule::get_debug_msg_array() const
{
  debug_data_.avoidance_debug_msg_array.header.stamp = clock_->now();
  return std::make_shared<AvoidanceDebugMsgArray>(debug_data_.avoidance_debug_msg_array);
}

void StaticObstacleAvoidanceModule::acceptVisitor(
  const std::shared_ptr<SceneModuleVisitor> & visitor) const
{
  if (visitor) {
    visitor->visitAvoidanceModule(this);
  }
}

void SceneModuleVisitor::visitAvoidanceModule(const StaticObstacleAvoidanceModule * module) const
{
  avoidance_visitor_ = module->get_debug_msg_array();
}
}  // namespace autoware::behavior_path_planner
