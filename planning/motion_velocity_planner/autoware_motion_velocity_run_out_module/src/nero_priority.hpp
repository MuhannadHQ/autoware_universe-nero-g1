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

// NERO rule NERO_MVRO_PRIORITY_UNSIGNED=1[,<log>] (mvropp 2026-12-01, QUEUE MVROOPP-1201; not upstream).
// The port into mv_run_out of the intersection module's NERO_IX_PRIORITY_UNSIGNED (ixbehind_1130), judged with the SAME
// evidence that module uses (NERO_IX_PRIORITY_EVIDENCE / _SWING / _TURN / _TURN_EARLY / CAN_STOP's launch clause; their
// thresholds are read from the same switches, so the two modules cannot disagree on what "started its turn" means).
// Ahmed 11-05 (PREDLEFT-READY (c)): "if he didnt turn then dont stop also be dynamic if he starts going in our lane then
// start braking". 29 Nov 19:25:49 drive C #1 "stop": at the unsigned 4-way of e40 the robot turns right (1576527); the
// oncoming car 5d0c, braking ~50 m out in its own lane, is predicted (among its paths) to turn LEFT into the robot's exit
// (1572877 -> 1032974). mv_run_out took that path as a collision: a 0.25 s slow-down or a stop (its 0.3 s on-time buffer
// against NERO_MVRO_BRAKE_STOP's braking test), and the slowed robot then met crosser 6310 for real: a 12-13 s stand.
// With this switch: at a junction where the robot's lane ahead is a RIGHT turn without traffic light and NO lane (the
// robot's own and its entries, the conflicting lanes, their entries and those entries' other lanes) carries a stop line
// / stop sign, a LEFT turn conflicting with it whose every entry heads against the robot's approach (> 150 deg) and whose
// entries also go straight on (< 20 deg, no stop line) yields to the robot. A VEHICLE's collision computed on a predicted
// path that runs through that left turn (within 2.5 m of its centre line at 1/2 and 3/4 of its length, entering it at its
// start or starting inside it) is no collision
// while the car, judged every cycle from its own motion as the intersection module judges it, has not started that turn:
//   - it is on the turn's approach (its entries and their predecessors up to 150 m, 0.75 m margin), heading that lane's
//     way (attention_area_angle_threshold), not turning off it toward the turn (> 12 deg in its own positions at >= 1 m/s),
//     or on the straight on beside the turn at >= 2 m/s, or inside the turn but still running along its start (< TURN's
//     <dev_deg> at >= 2 m/s);
//   - and its own positions do not show the turn (TURN: over <win_s>, >= <dev_deg> toward it, 2 messages, settled gate,
//     held <hold_s>; TURN_EARLY: over its window within <near_m> of the turn's start), its tracker heading does not swing
//     toward it (SWING, confirmed by its positions), and it does not pull away from a stand (>= 2 m/s2 after standing).
// Anything else (inside the turn and not running straight = committed, slow inside the junction, not on the approach,
// wrong way, a turn shown, a launch) is a normal collision with today's stop timing and strength from that cycle on; a
// stop that was started keeps its own keep-stop rules. Other paths of the same car (straight on, right turn), every
// non-vehicle object (UNKNOWN never dropped) and every other junction are untouched. Needs NERO_IX_PRIORITY_UNSIGNED >= 1,
// NERO_IX_PRIORITY_EVIDENCE with right_turn = 1 and evidence_only = 1, NERO_IX_PRIORITY_SWING > 0, NERO_IX_PRIORITY_CAN_STOP
// >= 0 and NERO_IX_PRIORITY_TURN (the car's switches); otherwise it stays off and says why. <log> 1 (default) = one line per
// junction classified and one per car whose verdict changes. Unset / 0 = as shipped.

#ifndef NERO_PRIORITY_HPP_
#define NERO_PRIORITY_HPP_

#include "types.hpp"

#include <autoware/motion_velocity_planner_common/planner_data.hpp>
#include <autoware/route_handler/route_handler.hpp>
#include <autoware/universe_utils/ros/uuid_helper.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_planning_msgs/msg/trajectory_point.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/BoundingBox.h>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Point.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <boost/geometry/algorithms/intersects.hpp>
#include <tf2/utils.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::motion_velocity_planner::run_out::nero_priority
{
inline double norm_rad(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

inline std::vector<double> split_doubles(const char * v)
{
  std::vector<double> f;
  if (v == nullptr) return f;
  std::stringstream ss(v);
  std::string item;
  while (std::getline(ss, item, ',')) f.push_back(std::atof(item.c_str()));
  return f;
}

struct Params
{
  bool on{false};
  bool log{true};
  std::string why_off;
  // NERO_IX_PRIORITY_EVIDENCE <pos_s>,<move_m>
  double pos_s{0.5};
  double move_m{1.0};
  // NERO_IX_PRIORITY_SWING <deg>
  double swing_deg{12.0};
  // NERO_IX_PRIORITY_CAN_STOP <horizon s> (its launch clause)
  double can_stop_horizon{1.5};
  // NERO_IX_PRIORITY_TURN <win_s>,<dev_deg>,<lat_m>[,<n_cycles>[,<hold_s>[,<gate_tol_deg>[,<gate_s>]]]]
  double win_s{1.0};
  double dev_deg{6.0};
  double lat_m{0.25};
  int n_cycles{2};
  double hold_s{1.5};
  double gate_tol_deg{4.0};
  double gate_s{1.5};
  // NERO_IX_PRIORITY_TURN_EARLY <win_s>,<dev_deg>,<move_m>,<near_m>[,<n_cycles>[,<census_gate>]]
  bool early{false};
  double e_win_s{0.7};
  double e_dev_deg{6.0};
  double e_move_m{2.0};
  double e_near_m{15.0};
  int e_n_cycles{2};
  bool census_gate{true};
  // the intersection module's constants / parameters (scene_intersection_collision.cpp, intersection.param.yaml)
  double angle_thr{0.785};      // attention_area_angle_threshold
  double margin{0.75};          // attention_area_margin
  double approach_m{150.0};     // how far back along the turn's entries a car is "on its approach"
  double path_tol_m{2.5};       // a predicted path "runs through the turn": within this of its centre line at 1/2 and 3/4 (a straight / right path is ~7 m off a 90 deg turn's midpoint)
};

inline Params read_from_env()
{
  Params p;
  const char * e = std::getenv("NERO_MVRO_PRIORITY_UNSIGNED");
  if (e == nullptr || e[0] == '\0') return p;
  const auto f0 = split_doubles(e);
  if (f0.empty() || f0.at(0) < 0.5) return p;
  p.log = f0.size() < 2 || f0.at(1) > 0.5;
  auto off = [&](const std::string & why) {
    if (p.why_off.empty()) p.why_off = why;
  };
  const auto fu = split_doubles(std::getenv("NERO_IX_PRIORITY_UNSIGNED"));
  if (fu.empty() || fu.at(0) < 0.5) off("NERO_IX_PRIORITY_UNSIGNED not on (the intersection module's rule this ports)");
  const auto fe = split_doubles(std::getenv("NERO_IX_PRIORITY_EVIDENCE"));
  if (fe.size() < 3 || fe.at(0) <= 0.0 || fe.at(1) <= 0.0 || fe.at(2) < 0.5 || (fe.size() > 3 && fe.at(3) < 0.5)) {
    off("NERO_IX_PRIORITY_EVIDENCE needs <pos_s>,<move_m>,1[,1]");
  } else {
    p.pos_s = fe.at(0);
    p.move_m = fe.at(1);
  }
  const auto fs = split_doubles(std::getenv("NERO_IX_PRIORITY_SWING"));
  if (fs.empty() || fs.at(0) <= 0.0) off("NERO_IX_PRIORITY_SWING not on"); else p.swing_deg = fs.at(0);
  const auto fc = split_doubles(std::getenv("NERO_IX_PRIORITY_CAN_STOP"));
  if (fc.empty() || fc.at(0) < 0.0) off("NERO_IX_PRIORITY_CAN_STOP not on"); else p.can_stop_horizon = fc.at(0);
  const auto ft = split_doubles(std::getenv("NERO_IX_PRIORITY_TURN"));
  if (ft.size() < 3 || ft.at(0) <= 0.0 || ft.at(1) <= 0.0 || ft.at(2) < 0.0) {
    off("NERO_IX_PRIORITY_TURN not on (no turn evidence to judge by)");
  } else {
    p.win_s = ft.at(0);
    p.dev_deg = ft.at(1);
    p.lat_m = ft.at(2);
    if (ft.size() > 3 && ft.at(3) >= 1.0) p.n_cycles = static_cast<int>(ft.at(3) + 0.5);
    if (ft.size() > 4 && ft.at(4) >= 0.0) p.hold_s = ft.at(4);
    if (ft.size() > 5 && ft.at(5) > 0.0) p.gate_tol_deg = ft.at(5);
    if (ft.size() > 6 && ft.at(6) >= 0.0) p.gate_s = ft.at(6);
  }
  const auto fte = split_doubles(std::getenv("NERO_IX_PRIORITY_TURN_EARLY"));
  if (fte.size() >= 4 && fte.at(0) > 0.0 && fte.at(1) > 0.0 && fte.at(2) >= 1.0 && fte.at(3) >= 0.0) {
    p.early = true;
    p.e_win_s = fte.at(0);
    p.e_dev_deg = fte.at(1);
    p.e_move_m = fte.at(2);
    p.e_near_m = fte.at(3);
    if (fte.size() > 4 && fte.at(4) >= 1.0) p.e_n_cycles = static_cast<int>(fte.at(4) + 0.5);
    if (fte.size() > 5) p.census_gate = fte.at(5) > 0.5;
  }
  p.on = p.why_off.empty();
  return p;
}

/// the intersection module's nero_stop_lines(): stop lines of road markings and of stop-sign traffic signs
inline bool has_stop_line(const lanelet::ConstLanelet & ll)
{
  for (const auto & reg : ll.regulatoryElements()) {
    const std::string subtype = reg->attributeOr(lanelet::AttributeName::Subtype, "none");
    if (subtype == "road_marking") {
      for (const auto & ls : reg->getParameters<lanelet::ConstLineString3d>("refers")) {
        if (std::string(ls.attributeOr(lanelet::AttributeName::Type, "none")) == "stop_line") return true;
      }
    } else if (subtype == "traffic_sign") {
      bool stop_sign = false;
      for (const auto & ls : reg->getParameters<lanelet::ConstLineString3d>("refers")) {
        if (std::string(ls.attributeOr(lanelet::AttributeName::Subtype, "none")) == "stop_sign") stop_sign = true;
      }
      if (stop_sign) return true;
    }
  }
  return false;
}

inline bool has_traffic_light(const lanelet::ConstLanelet & ll)
{
  for (const auto & reg : ll.regulatoryElements()) {
    if (std::string(reg->attributeOr(lanelet::AttributeName::Subtype, "none")) == "traffic_light") return true;
  }
  return false;
}

inline std::string turn_direction(const lanelet::ConstLanelet & ll)
{
  return ll.attributeOr("turn_direction", "else");
}

/// heading of the first / last centre-line segment, and start -> end
inline double start_yaw(const lanelet::ConstLanelet & ll)
{
  const auto c = ll.centerline2d();
  return c.size() < 2 ? 0.0 : std::atan2(c[1].y() - c[0].y(), c[1].x() - c[0].x());
}
inline double end_yaw(const lanelet::ConstLanelet & ll)
{
  const auto c = ll.centerline2d();
  const auto n = c.size();
  return n < 2 ? 0.0 : std::atan2(c[n - 1].y() - c[n - 2].y(), c[n - 1].x() - c[n - 2].x());
}
inline double chord_yaw(const lanelet::ConstLanelet & ll)
{
  const auto c = ll.centerline2d();
  return c.empty() ? 0.0 : std::atan2(c.back().y() - c.front().y(), c.back().x() - c.front().x());
}

/// direction of the centre-line segment nearest to p (the intersection module's getLaneletAngle)
inline double lane_angle_at(const lanelet::ConstLanelet & ll, const double x, const double y)
{
  const auto c = ll.centerline2d();
  double best = std::numeric_limits<double>::max();
  double ang = 0.0;
  for (size_t i = 0; i + 1 < c.size(); ++i) {
    const double ax = c[i].x(), ay = c[i].y(), bx = c[i + 1].x(), by = c[i + 1].y();
    const double dx = bx - ax, dy = by - ay;
    const double l2 = dx * dx + dy * dy;
    double t = l2 > 1e-9 ? ((x - ax) * dx + (y - ay) * dy) / l2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    const double d = std::hypot(ax + t * dx - x, ay + t * dy - y);
    if (d < best) {
      best = d;
      ang = std::atan2(dy, dx);
    }
  }
  return ang;
}

inline bool within(const lanelet::ConstLanelet & ll, const double x, const double y, const double margin)
{
  const lanelet::BasicPoint2d p(x, y);
  if (lanelet::geometry::inside(ll, p)) return true;
  return margin > 0.0 && lanelet::geometry::distance2d(ll, p) <= margin;
}

struct LeftTurn
{
  lanelet::ConstLanelet ll;
  double h_start{0.0};
  double v_turn_max{1e9};  // sqrt(6 m/s2 x length / turn angle): faster cannot take it (the module's kTurnLatAcc)
  std::array<double, 2> start{};
  std::array<double, 2> mid{};
  std::array<double, 2> q3{};
  std::vector<lanelet::ConstLanelet> approach;  // its entries and their predecessors up to approach_m
  std::vector<lanelet::ConstLanelet> siblings;  // the other lanes out of its entries not conflicting with R (straight on, ...)
  std::vector<std::array<double, 4>> approach_bb;  // bounding boxes of approach (min x, min y, max x, max y)
};

struct Junction
{
  lanelet::Id ego_id{lanelet::InvalId};
  bool in_scope{false};
  std::string why;
  std::vector<LeftTurn> lefts;
  std::vector<lanelet::ConstLanelet> merging;  // the other lanes into R's exit (previous of R's following, minus R)
};

struct Sample
{
  double t;
  double x;
  double y;
  double v;
  double yaw;
};

struct Record
{
  bool vehicle{true};
  std::deque<Sample> s;  // one per objects message, the last ~4.5 s
};

struct Verdict
{
  bool yielding{false};
  std::string why;
};

class Rule
{
public:
  Params params;

  /// keep every object's own positions / speeds / headings (one sample per objects message), as the intersection module
  void update(const PlannerData & pd)
  {
    const double t = rclcpp::Time(pd.predicted_objects_header.stamp).seconds();
    for (const auto & o : pd.objects) {
      const auto & po = o->predicted_object;
      const std::string key = universe_utils::toHexString(po.object_id);
      auto & r = recs_[key];
      const auto & k = po.kinematics;
      const auto & p = k.initial_pose_with_covariance.pose.position;
      const auto & tw = k.initial_twist_with_covariance.twist.linear;
      const double v = std::hypot(tw.x, tw.y);
      const double yaw = tf2::getYaw(k.initial_pose_with_covariance.pose.orientation);
      const bool vehicle = !po.classification.empty() &&
                           po.classification.front().label !=
                             autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
      bool reset = !r.s.empty() && r.vehicle != vehicle;  // a hand-over (UNKNOWN <-> vehicle)
      r.vehicle = vehicle;
      if (!reset && !r.s.empty()) {
        const auto & q = r.s.back();
        const double dt = t - q.t;
        if (dt > 1e-3 && std::hypot(p.x - q.x, p.y - q.y) > 1.0 + (v + 2.0) * dt) reset = true;  // a jump
      }
      if (reset) r.s.clear();
      if (!r.s.empty() && t <= r.s.back().t + 1e-3) continue;  // the same message seen by a second cycle
      r.s.push_back({t, p.x, p.y, v, yaw});
      while (!r.s.empty() && r.s.front().t < t - 4.5) r.s.pop_front();
    }
    for (auto it = recs_.begin(); it != recs_.end();) {
      if (it->second.s.empty() || t - it->second.s.back().t > 2.0) {
        it = recs_.erase(it);
      } else {
        ++it;
      }
    }
    // per car + turn state of cars no longer seen (a long drive must not grow these)
    auto gone = [&](const std::string & k) { return recs_.count(k.substr(0, k.find('#'))) == 0; };
    for (auto it = shown_at_.begin(); it != shown_at_.end();) {
      it = (gone(it->first) && t - it->second > params.hold_s) ? shown_at_.erase(it) : std::next(it);
    }
    for (auto it = last_sproj_.begin(); it != last_sproj_.end();) {
      it = (gone(it->first) || t - it->second.second > 5.0) ? last_sproj_.erase(it) : std::next(it);
    }
    for (auto it = last_verdict_.begin(); it != last_verdict_.end();) {
      it = gone(it->first) ? last_verdict_.erase(it) : std::next(it);
    }
    stamp_ = t;
  }

  /// the in-scope junctions ahead: right-turn lanelets ego's trajectory runs through to their end (motion_velocity_planner's
  /// route handler holds the map only, no route), each classified once
  std::vector<const Junction *> junctions_ahead(
    const PlannerData & pd, const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & traj,
    const rclcpp::Logger & logger)
  {
    std::vector<const Junction *> out;
    const auto & rh = pd.route_handler;
    if (!rh || traj.empty()) return out;
    const auto map = rh->getLaneletMapPtr();
    const auto rg = rh->getRoutingGraphPtr();
    if (!map || !rg) return out;
    if (map.get() != map_seen_) {  // every right-turn lanelet of the map, once per map
      map_seen_ = map.get();
      rights_.clear();
      cache_.clear();
      for (const auto & ll : map->laneletLayer) {
        if (turn_direction(ll) != "right") continue;
        const auto c = ll.centerline2d();
        if (c.size() < 2) continue;
        RightTurn r;
        r.ll = ll;
        r.start = {c.front().x(), c.front().y()};
        r.end = {c.back().x(), c.back().y()};
        r.start_yaw = start_yaw(ll);
        r.end_yaw = end_yaw(ll);
        const auto bb = lanelet::geometry::boundingBox2d(ll);
        r.min = {bb.min().x(), bb.min().y()};
        r.max = {bb.max().x(), bb.max().y()};
        rights_.push_back(r);
      }
    }
    if (rights_.empty()) return out;
    // ego's trajectory over its first 150 m, one point per ~1 m (x, y, yaw)
    std::vector<std::array<double, 3>> pts;
    double s = 0.0, last_s = -1e9;
    double xmin = 1e18, ymin = 1e18, xmax = -1e18, ymax = -1e18;
    for (size_t i = 0; i < traj.size(); ++i) {
      if (i > 0) {
        s += std::hypot(
          traj[i].pose.position.x - traj[i - 1].pose.position.x,
          traj[i].pose.position.y - traj[i - 1].pose.position.y);
      }
      if (s > 150.0) break;
      if (s - last_s >= 1.0 || i == 0) {
        const double x = traj[i].pose.position.x, y = traj[i].pose.position.y;
        pts.push_back({x, y, tf2::getYaw(traj[i].pose.orientation)});
        last_s = s;
        xmin = std::min(xmin, x), ymin = std::min(ymin, y), xmax = std::max(xmax, x), ymax = std::max(ymax, y);
      }
    }
    // ego takes the right turn R: its trajectory passes R's start heading along R (or ego is already inside R, heading along
    // it, and not inside that junction's left turn: R and the left turn share their tail into the exit) and leaves by R's end
    // heading along it. Through the end alone is also met by a robot driving the junction's left turn, or going straight
    // from the cross street into the same exit (the mvropp reach screen: all 343 right turns of e40 for the left turn, 90
    // for the straight): there the "oncoming left turn" would be the robot's own lane or a crosser from its left.
    constexpr double kAlignRad = 30.0 / 180.0 * M_PI;
    constexpr double kTol = 1.5;  // [m] the trajectory passes this close to R's start / end
    for (const auto & r : rights_) {
      if (r.max[0] < xmin || r.min[0] > xmax || r.max[1] < ymin || r.min[1] > ymax) continue;
      bool through_start = false, through_end = false;
      std::array<double, 2> start_pt{};
      for (const auto & q : pts) {
        if (
          !through_start && std::hypot(q[0] - r.start[0], q[1] - r.start[1]) <= kTol &&
          std::fabs(norm_rad(q[2] - r.start_yaw)) < kAlignRad) {
          through_start = true;
          start_pt = {q[0], q[1]};
        }
        if (
          !through_end && std::hypot(q[0] - r.end[0], q[1] - r.end[1]) <= kTol &&
          std::fabs(norm_rad(q[2] - r.end_yaw)) < kAlignRad) {
          through_end = true;
        }
        if (through_start && through_end) break;
      }
      bool ego_inside = false;
      if (!through_start && !pts.empty()) {
        const auto & q = pts.front();
        ego_inside = lanelet::geometry::inside(r.ll, lanelet::BasicPoint2d(q[0], q[1])) &&
                     std::fabs(norm_rad(q[2] - lane_angle_at(r.ll, q[0], q[1]))) < kAlignRad;
      }
      if (!(through_start || ego_inside) || !through_end) continue;
      auto it = cache_.find(r.ll.id());
      if (it == cache_.end()) {
        it = cache_.emplace(r.ll.id(), build(r.ll, *rg)).first;
        const auto & j = it->second;
        if (params.log) {
          std::string ids;
          for (const auto & l : j.lefts) ids += (ids.empty() ? "" : ", ") + std::to_string(l.ll.id());
          RCLCPP_INFO(
            logger, "[NERO_MVRO] priority_unsigned: right turn %ld %s%s%s%s", r.ll.id(),
            j.in_scope ? "unsigned junction: oncoming left turn(s) yield to ego until they show their turn: "
                       : "not in scope: ",
            j.in_scope ? (ids.empty() ? "none" : ids.c_str()) : j.why.c_str(),
            (j.in_scope && !j.why.empty()) ? " | " : "", (j.in_scope && !j.why.empty()) ? j.why.c_str() : "");
        }
      }
      if (!it->second.in_scope || it->second.lefts.empty()) continue;
      // inside another lane merging into R's exit (the junction's left turn, the straight on from the cross street): that
      // point is not provably on R (the shared tail; or a left turn that sweeps past R's start): the rule stays off there
      const auto & j = it->second;
      auto in_other = [&](const std::array<double, 2> & q) {
        const lanelet::BasicPoint2d b(q[0], q[1]);
        const bool in_left = std::any_of(
          j.lefts.begin(), j.lefts.end(), [&](const auto & l) { return lanelet::geometry::inside(l.ll, b); });
        const bool in_merging = std::any_of(
          j.merging.begin(), j.merging.end(), [&](const auto & l) { return lanelet::geometry::inside(l, b); });
        return in_left || in_merging;
      };
      if (through_start && in_other(start_pt)) continue;
      if (ego_inside && in_other({pts.front()[0], pts.front()[1]})) continue;
      out.push_back(&it->second);
    }
    return out;
  }

  /// the left turn of the junctions ahead a predicted path runs through (nullptr: none)
  const LeftTurn * left_turn_of_path(
    const std::vector<const Junction *> & js, const ObjectPredictedPathFootprint & fp) const
  {
    const auto & fl = fp.predicted_path_footprint.corner_linestrings[front_left];
    const auto & rr = fp.predicted_path_footprint.corner_linestrings[rear_right];
    const size_t n = std::min(fl.size(), rr.size());
    if (n < 2) return nullptr;
    auto near = [&](const std::array<double, 2> & q) {
      for (size_t i = 0; i < n; ++i) {
        const double x = 0.5 * (fl[i].x() + rr[i].x()), y = 0.5 * (fl[i].y() + rr[i].y());
        if (std::hypot(x - q[0], y - q[1]) <= params.path_tol_m) return true;
      }
      return false;
    };
    // the path enters the turn: it passes the turn's start, or it begins inside the turn (a car already in it)
    auto enters = [&](const LeftTurn & l) {
      if (near(l.start)) return true;
      const double x0 = 0.5 * (fl[0].x() + rr[0].x()), y0 = 0.5 * (fl[0].y() + rr[0].y());
      return within(l.ll, x0, y0, params.margin);
    };
    for (const auto * j : js) {
      for (const auto & l : j->lefts) {
        if (near(l.mid) && near(l.q3) && enters(l)) return &l;
      }
    }
    return nullptr;
  }

  /// debug: the path's nearest distance to each left turn's 1/2 and 3/4 points, and its length
  std::string path_miss_str(const std::vector<const Junction *> & js, const ObjectPredictedPathFootprint & fp) const
  {
    const auto & fl = fp.predicted_path_footprint.corner_linestrings[front_left];
    const auto & rr = fp.predicted_path_footprint.corner_linestrings[rear_right];
    const size_t n = std::min(fl.size(), rr.size());
    std::ostringstream o;
    o.setf(std::ios::fixed);
    o.precision(1);
    o << "n " << n;
    for (const auto * j : js) {
      for (const auto & l : j->lefts) {
        double dm = 1e9, d3 = 1e9;
        for (size_t i = 0; i < n; ++i) {
          const double x = 0.5 * (fl[i].x() + rr[i].x()), y = 0.5 * (fl[i].y() + rr[i].y());
          dm = std::min(dm, std::hypot(x - l.mid[0], y - l.mid[1]));
          d3 = std::min(d3, std::hypot(x - l.q3[0], y - l.q3[1]));
        }
        o << " turn " << l.ll.id() << " mid " << dm << " q3 " << d3;
      }
    }
    if (n > 0) o << " end (" << 0.5 * (fl[n - 1].x() + rr[n - 1].x()) << ", " << 0.5 * (fl[n - 1].y() + rr[n - 1].y()) << ")";
    return o.str();
  }

  /// is the car still yielding to ego for turn L (has not started it)? Judged as the intersection module judges it.
  Verdict judge(const autoware_perception_msgs::msg::PredictedObject & po, const LeftTurn & L)
  {
    Verdict vd;
    constexpr double kTurnDeg = 12.0;          // straight driving: tracker heading within ~4 deg of the lane
    constexpr double kTurnMinSpeed = 1.0;      // [m/s] below this the heading is not reliable
    constexpr double kStraightMinSpeed = 2.0;  // [m/s] past the line, slower = creeping
    constexpr double kPullAwayAcc = 2.0;       // [m/s2] speeding up at least this much = pulling away
    const std::string key = universe_utils::toHexString(po.object_id);
    const auto rit = recs_.find(key);
    if (rit == recs_.end() || rit->second.s.empty()) {
      vd.why = "no record";
      return vd;
    }
    const auto & h = rit->second.s;
    const auto & k = po.kinematics;
    const auto & pos = k.initial_pose_with_covariance.pose.position;
    const auto & tw = k.initial_twist_with_covariance.twist.linear;
    const double speed = std::hypot(tw.x, tw.y);
    const double lateral = tw.x < 0.0 ? -tw.y : tw.y;
    double motion = tf2::getYaw(k.initial_pose_with_covariance.pose.orientation) + (tw.x < 0.0 ? M_PI : 0.0) +
                    std::atan2(lateral, std::fabs(tw.x));  // the module's object direction is flipped when reversing
    // NERO_IX_PRIORITY_EVIDENCE: direction of motion from its own positions (>= pos_s of them, moved >= move_m)
    bool from_pos = false;
    {
      const auto & last = h.back();
      const Sample * ref = nullptr;
      for (const auto & q : h) {
        if (q.t < last.t - 1.0 - 1e-3) continue;
        ref = &q;
        break;
      }
      if (ref == nullptr || last.t - ref->t < params.pos_s - 1e-3) {
        ref = nullptr;
        for (auto it = h.rbegin(); it != h.rend(); ++it) {
          if (last.t - it->t >= params.pos_s - 1e-3) {
            ref = &(*it);
            break;
          }
        }
      }
      if (ref != nullptr && std::hypot(last.x - ref->x, last.y - ref->y) >= params.move_m) {
        motion = std::atan2(last.y - ref->y, last.x - ref->x);
        from_pos = true;
      }
    }
    // its speed slope over the last 0.4 s (least squares) and its acceleration since it last stood (<= 0.3 m/s within 1.5 s),
    // as the module's a_obs / a_launch; whether its positions stood (< 0.3 m over >= 0.5 s) within 1.5 s / 3 s
    double a_up = 0.0;
    bool stood = false, stood_3s = false;
    {
      double n = 0.0, st = 0.0, sv = 0.0, stt = 0.0, stv = 0.0, t_first = h.back().t;
      for (const auto & q : h) {
        if (q.t < h.back().t - 0.4 - 1e-3) continue;
        const double dt = q.t - h.back().t;
        n += 1.0, st += dt, sv += q.v, stt += dt * dt, stv += dt * q.v;
        t_first = std::min(t_first, q.t);
      }
      const double den = n * stt - st * st;
      const double a_obs = (n >= 3.0 && h.back().t - t_first >= 0.2 && den > 1e-9) ? -(n * stv - st * sv) / den : 0.0;
      double a_launch = 0.0;
      for (auto it = h.rbegin(); it != h.rend(); ++it) {
        if (it->t < h.back().t - 1.5 - 1e-6) break;
        if (it->v > 0.3) continue;
        if (h.back().v > 0.5 && h.back().t - it->t >= 0.15) a_launch = (h.back().v - it->v) / (h.back().t - it->t);
        break;
      }
      a_up = std::max(-a_obs, a_launch);
      for (size_t a = 0; a < h.size() && !stood; ++a) {
        if (h[a].t < h.back().t - 3.0 - 1e-6) continue;
        for (size_t b = a + 1; b < h.size(); ++b) {
          if (h[b].t - h[a].t < 0.5 - 1e-3) continue;
          if (std::hypot(h[b].x - h[a].x, h[b].y - h[a].y) < 0.3) {
            stood_3s = true;
            if (h[a].t >= h.back().t - 1.5 - 1e-6) stood = true;
          }
          break;
        }
      }
    }
    // where it is, as the intersection module's lane loop: its approach (APPROACH_PRIORITY), the turn (YIELD_PRIORITY_ROAD,
    // its "line" = the turn's start), the other lanes out of its entries (SIBLING); a lane counts only when the car heads
    // its way (attention_area_angle_threshold)
    std::ostringstream w;
    w.setf(std::ios::fixed);
    w.precision(1);
    w << "v " << speed << (from_pos ? " pos" : " yaw") << " mot " << motion * 180.0 / M_PI;
    auto along = [&](const lanelet::ConstLanelet & ll, double & diff) {
      diff = norm_rad(lane_angle_at(ll, pos.x, pos.y) - motion);
      return std::fabs(diff) < params.angle_thr;
    };
    // turning off a straight lane toward the turn (a left turn: the motion left of the lane), from its own positions
    auto turning_in = [&](const double diff) {
      return from_pos && speed >= kTurnMinSpeed && std::fabs(diff) > kTurnDeg / 180.0 * M_PI && diff < 0.0;
    };
    // where it is along the turn's start direction, remembered on every judgement: the cycle it crosses the turn's start
    // (before it last message, past it now) counts as CAN_STOP's "at the line" cycle (at 7 m/s the module's 0.75 m window
    // before the start lasts ~0.1 s and can fall between two objects messages here; left_fast 072528)
    const double s_proj = (pos.x - L.start[0]) * std::cos(L.h_start) + (pos.y - L.start[1]) * std::sin(L.h_start);
    const std::string ck = key + "#" + std::to_string(L.ll.id());
    const auto lit = last_sproj_.find(ck);
    const bool crossed =
      lit != last_sproj_.end() && lit->second.first <= 0.0 && s_proj > 0.0 && stamp_ - lit->second.second < 0.5;
    last_sproj_[ck] = {s_proj, stamp_};
    bool exempt = false, watched = false, committed = false, straight_on = false;
    std::vector<std::pair<double, double>> refs;  // (TURN's reference direction, distance to the turn's start)
    std::string where;
    for (const auto & a : L.approach) {
      double diff = 0.0;
      if (!within(a, pos.x, pos.y, params.margin) || !along(a, diff)) continue;
      if (turning_in(diff)) {
        watched = true;
        where += " approach " + std::to_string(a.id()) + " turning off it toward the turn";
        continue;
      }
      exempt = true;
      const double d = std::hypot(pos.x - L.start[0], pos.y - L.start[1]);
      refs.emplace_back(lane_angle_at(a, pos.x, pos.y), d);
      where += " approach " + std::to_string(a.id());
    }
    {
      double diff = 0.0;
      if (within(L.ll, pos.x, pos.y, params.margin) && along(L.ll, diff)) {
        const double s_obj =
          lanelet::geometry::toArcCoordinates(L.ll.centerline2d(), lanelet::BasicPoint2d(pos.x, pos.y)).length;
        const bool past_straight = from_pos && speed >= kStraightMinSpeed &&
                                   std::fabs(norm_rad(motion - L.h_start)) < params.dev_deg / 180.0 * M_PI;
        if (crossed && speed > 0.5 && speed <= L.v_turn_max) {
          vd.why = w.str() + where + " crossed its turn's start at " + std::to_string(speed).substr(0, 4) +
                   " m/s: could not stop at its line (CAN_STOP)";
          return vd;
        }
        if ((s_proj > 0.0 || s_obj > 0.05) && !past_straight) {
          committed = true;
          where += " in turn (s " + std::to_string(s_obj).substr(0, 5) + ") not straight";
        } else if (s_proj <= 0.0 && ((speed > 0.5 && speed <= L.v_turn_max) || a_up >= kPullAwayAcc)) {
          // CAN_STOP's clause at the line (distance 0): reaching the turn's start at a speed it cannot stop from there is a
          // potential violator (the module checks its turn paths from here; ixbehind left_fast 15.60 s "d 0.0 -> CANNOT stop")
          vd.why = w.str() + where + " at its turn's start at " + std::to_string(speed).substr(0, 4) +
                   " m/s: cannot stop at its line (CAN_STOP)";
          return vd;
        } else {
          exempt = true;
          refs.emplace_back(L.h_start, -s_obj);
          where += past_straight ? " in turn, straight" : " at turn start";
        }
      }
    }
    for (const auto & a : L.siblings) {
      double diff = 0.0;
      if (!within(a, pos.x, pos.y, params.margin) || !along(a, diff)) continue;
      if (turning_in(diff)) {
        watched = true;
        where += " beside " + std::to_string(a.id()) + " turning toward the turn";
        continue;
      }
      if (speed >= kStraightMinSpeed && within(a, pos.x, pos.y, 0.0)) {
        straight_on = true;
        where += " straight on " + std::to_string(a.id());
      }
    }
    w << where;
    if (watched) {
      vd.why = w.str() + ": watched";
      return vd;
    }
    if (committed && (speed <= L.v_turn_max || !straight_on)) {
      vd.why = w.str() + ": committed to its turn " + std::to_string(L.ll.id());
      return vd;
    }
    if (!exempt && !straight_on) {
      vd.why = w.str() + ": not on the turn's approach (watched)";
      return vd;
    }
    if (stood_3s && speed >= 0.5) {
      // the module's NERO_IX_YIELD_REVOKE checks a car that yielded and drives on for 3 s whatever its priority verdict: a car
      // whose own positions stood within the last 3 s and that moves again (>= 0.5 m/s) is a collision (stricter: any stand)
      vd.why = w.str() + ": moves again after standing (YIELD_REVOKE)";
      return vd;
    }
    if (refs.empty()) {  // only on the straight on beside its turn: yielding (the module checks no turn evidence there)
      vd.yielding = true;
      vd.why = w.str() + ": driving straight on beside its turn " + std::to_string(L.ll.id()) + " (yielding)";
      return vd;
    }
    // NERO_IX_PRIORITY_SWING: its tracker heading over the last 0.25 s against 1.0-0.6 s ago, on at swing_deg, off below
    // half (walked over its record), counted only when its positions also point >= 6 deg toward the turn
    {
      bool swinging = false;
      double last_swing = 0.0;
      size_t first = 0;  // a heading flip (> 90 deg) restarts its heading record (NERO_IX_PRIORITY_EVIDENCE)
      for (size_t i = 1; i < h.size(); ++i) {
        if (std::fabs(norm_rad(h[i].yaw - h[i - 1].yaw)) > M_PI / 2.0) first = i;
      }
      for (size_t i = first; i < h.size(); ++i) {
        const double t = h[i].t;
        if (t < h.back().t - 1.5 - 1e-6) continue;
        double n_now = 0.0, s_now = 0.0, n_ref = 0.0, s_ref = 0.0;
        for (size_t j = first; j <= i; ++j) {
          if (h[j].t < t - 1.5 - 1e-3) continue;
          const double d = norm_rad(h[j].yaw - h[i].yaw);
          if (h[j].t >= t - 0.25 - 1e-3) {
            n_now += 1.0, s_now += d;
          } else if (h[j].t >= t - 1.0 - 1e-3 && h[j].t <= t - 0.6 + 1e-3) {
            n_ref += 1.0, s_ref += d;
          }
        }
        if (n_now < 2.0 || n_ref < 2.0) continue;
        last_swing = (s_now / n_now - s_ref / n_ref) * 180.0 / M_PI;  // + = to the left = toward the turn
        if (last_swing >= params.swing_deg) {
          swinging = true;
        } else if (last_swing < 0.5 * params.swing_deg) {
          swinging = false;
        }
      }
      if (swinging && from_pos && norm_rad(motion - L.h_start) * 180.0 / M_PI < 0.5 * kTurnDeg) swinging = false;
      if (swinging) {
        vd.why = w.str() + ": SWING toward its turn " + std::to_string(last_swing) + " deg";
        return vd;
      }
    }
    // NERO_IX_PRIORITY_TURN / _TURN_EARLY: its own positions toward the turn (lazily over its record: the values at each
    // objects message, the settled gate, 2 consecutive messages, held hold_s)
    {
      for (const auto & [ref_angle, dist_to_line] : refs) {
        const auto ts = turn_shown(h, ref_angle, dist_to_line, L);  // per-sample reference inside
        if (!ts.empty()) {
          vd.why = w.str() + ": TURN SHOWS (" + ts + ")";
          return vd;
        }
      }
    }
    // CAN_STOP's launch clause: pulls away from a stand toward its turn (>= 2 m/s2 after standing in its positions)
    if (params.can_stop_horizon > 0.0 && a_up >= kPullAwayAcc && stood) {
      vd.why = w.str() + ": pulls away from a stand toward its turn (LAUNCH)";
      return vd;
    }
    vd.yielding = true;
    vd.why = w.str() + ": has not started its turn " + std::to_string(L.ll.id()) + " (yielding)";
    return vd;
  }

  /// a car that showed its turn (any evidence: committed, watched, TURN, SWING, launch) stays a collision for TURN's hold_s
  /// after the last cycle that showed it (a car part-way into its turn whose positions run straight for a moment is not let
  /// go: the stop's on-time buffer needs consecutive collisions)
  void apply_hold(const std::string & uuid, const LeftTurn & L, Verdict & v)
  {
    const std::string k = uuid + "#" + std::to_string(L.ll.id());
    if (!v.yielding) {
      shown_at_[k] = stamp_;
      return;
    }
    const auto it = shown_at_.find(k);
    if (it != shown_at_.end() && stamp_ - it->second <= params.hold_s + 1e-6) {
      v.yielding = false;
      v.why += " [held: showed its turn " + std::to_string(stamp_ - it->second).substr(0, 4) + " s ago]";
    }
  }

  /// log a car's verdict when it changes (one line per change)
  void log_change(
    const rclcpp::Logger & logger, const std::string & uuid, const LeftTurn & L, const Verdict & v)
  {
    if (!params.log) return;
    const std::string k = uuid + "#" + std::to_string(L.ll.id());
    auto & prev = last_verdict_[k];
    const int now = v.yielding ? 1 : 2;
    if (prev == now) return;
    prev = now;
    RCLCPP_INFO(
      logger, "[NERO_MVRO] priority_unsigned: obj=%s turn %ld: %s -> %s", uuid.substr(0, 8).c_str(), L.ll.id(),
      v.why.c_str(), v.yielding ? "no collision on that path" : "collision counts");
  }

private:
  std::unordered_map<std::string, Record> recs_;
  struct RightTurn
  {
    lanelet::ConstLanelet ll;
    std::array<double, 2> start{};
    std::array<double, 2> end{};
    double start_yaw{0.0};
    double end_yaw{0.0};
    std::array<double, 2> min{};
    std::array<double, 2> max{};
  };
  const void * map_seen_{nullptr};
  std::vector<RightTurn> rights_;
  std::unordered_map<lanelet::Id, Junction> cache_;
  std::unordered_map<std::string, int> last_verdict_;
  std::unordered_map<std::string, double> shown_at_;  // objects stamp of the last cycle a car showed its turn
  std::unordered_map<std::string, std::pair<double, double>> last_sproj_;  // (s along the turn's start, stamp) per car+turn
  double stamp_{0.0};

  Junction build(const lanelet::ConstLanelet & R, const lanelet::routing::RoutingGraph & rg) const
  {
    Junction j;
    j.ego_id = R.id();
    if (has_traffic_light(R)) {
      j.why = "traffic light";
      return j;
    }
    if (has_stop_line(R)) {
      j.why = "own stop line / stop sign";
      return j;
    }
    auto contains = [](const std::vector<lanelet::ConstLanelet> & v, const lanelet::ConstLanelet & l) {
      return std::any_of(v.begin(), v.end(), [&](const auto & x) { return x.id() == l.id(); });
    };
    std::vector<lanelet::ConstLanelet> ego_lanes;
    for (const auto & prev : rg.previous(R)) {
      if (!contains(ego_lanes, prev)) ego_lanes.push_back(prev);
      for (const auto & fol : rg.following(prev)) {
        if (!contains(ego_lanes, fol)) ego_lanes.push_back(fol);
      }
    }
    if (!contains(ego_lanes, R)) ego_lanes.push_back(R);
    std::vector<lanelet::ConstLanelet> conflicting;
    for (const auto & c : rg.conflicting(R)) {
      if (c.isLanelet()) conflicting.push_back(*c.lanelet());
    }
    // signed: any lane of the junction (ego's, the conflicting ones, their entries and those entries' other lanes)
    bool signed_junction = false;
    for (const auto & l : ego_lanes) signed_junction = signed_junction || has_stop_line(l) || has_traffic_light(l);
    for (const auto & l : conflicting) {
      signed_junction = signed_junction || has_stop_line(l) || has_traffic_light(l);
      for (const auto & e : rg.previous(l)) {
        signed_junction = signed_junction || has_stop_line(e);
        for (const auto & s : rg.following(e)) signed_junction = signed_junction || has_stop_line(s);
      }
    }
    if (signed_junction) {
      j.why = "signed junction (a stop line / stop sign / traffic light on one of its lanes)";
      return j;
    }
    for (const auto & nx : rg.following(R)) {
      for (const auto & m : rg.previous(nx)) {
        if (m.id() != R.id() && !contains(j.merging, m)) j.merging.push_back(m);
      }
    }
    const double ego_yaw = start_yaw(R);  // the direction ego comes from (NERO_IX_PRIORITY_EVIDENCE right_turn)
    constexpr double kStraightOnRad = 20.0 / 180.0 * M_PI;
    for (const auto & l : conflicting) {
      if (turn_direction(l) != "left") continue;
      const auto entries = rg.previous(l);
      if (entries.empty()) continue;
      const bool oncoming = std::all_of(entries.begin(), entries.end(), [&](const auto & e) {
        return std::fabs(norm_rad(chord_yaw(e) - ego_yaw)) > 150.0 / 180.0 * M_PI;
      });
      if (!oncoming) continue;
      // its entries also go straight on (< 20 deg, no stop line): a car there may legally drive on
      const bool straight_on = std::all_of(entries.begin(), entries.end(), [&](const auto & e) {
        for (const auto & sib : rg.following(e)) {
          if (sib.id() == l.id() || contains(ego_lanes, sib)) continue;
          if (std::fabs(norm_rad(end_yaw(sib) - start_yaw(sib))) < kStraightOnRad && !has_stop_line(sib)) return true;
        }
        return false;
      });
      if (!straight_on) continue;
      LeftTurn t;
      t.ll = l;
      t.h_start = start_yaw(l);
      t.v_turn_max = std::sqrt(
        6.0 * lanelet::geometry::length(l.centerline2d()) / std::max(0.1, std::fabs(norm_rad(end_yaw(l) - start_yaw(l)))));
      const auto c = l.centerline2d();
      t.start = {c.front().x(), c.front().y()};
      const double len = lanelet::geometry::length(c);
      const auto pm = lanelet::geometry::interpolatedPointAtDistance(c, 0.5 * len);
      const auto p3 = lanelet::geometry::interpolatedPointAtDistance(c, 0.75 * len);
      t.mid = {pm.x(), pm.y()};
      t.q3 = {p3.x(), p3.y()};
      // its approach: entries and their predecessors up to approach_m (breadth first, by accumulated length)
      std::vector<std::pair<lanelet::ConstLanelet, double>> frontier;
      for (const auto & e : entries) frontier.emplace_back(e, 0.0);
      while (!frontier.empty()) {
        const auto [cur, acc] = frontier.back();
        frontier.pop_back();
        if (contains(t.approach, cur) || contains(ego_lanes, cur)) continue;
        t.approach.push_back(cur);
        const double acc2 = acc + lanelet::geometry::length(cur.centerline2d());
        if (acc2 >= params.approach_m || t.approach.size() > 64) continue;
        for (const auto & p : rg.previous(cur)) frontier.emplace_back(p, acc2);
      }
      for (const auto & e : entries) {
        for (const auto & sib : rg.following(e)) {
          // a lane that itself conflicts with R is not a SIBLING in the module (already indexed: watched / its own class)
          if (sib.id() == l.id() || contains(ego_lanes, sib) || contains(t.siblings, sib) || contains(conflicting, sib)) {
            continue;
          }
          t.siblings.push_back(sib);
        }
      }
      // the module's exempt_from(): an approach lane is a priority-road approach only if no lane out of it (other than this
      // turn and the approach itself) is ego's own or a conflicting lane the module watches (not PARALLEL: heading against ego
      // > 150 deg without crossing ego's centre line). Otherwise cars there are watched and the turn is not judged by this rule
      std::string drop;
      for (const auto & a : t.approach) {
        for (const auto & f : rg.following(a)) {
          if (f.id() == l.id() || contains(t.approach, f)) continue;
          if (contains(ego_lanes, f)) {
            drop = "approach " + std::to_string(a.id()) + " feeds ego's lane " + std::to_string(f.id());
            break;
          }
          if (!contains(conflicting, f)) continue;
          const bool parallel =
            std::fabs(norm_rad(chord_yaw(f) - ego_yaw)) > 150.0 / 180.0 * M_PI &&
            !boost::geometry::intersects(f.centerline2d().basicLineString(), R.centerline2d().basicLineString());
          if (!parallel) {
            drop = "approach " + std::to_string(a.id()) + " also feeds conflicting lane " + std::to_string(f.id());
            break;
          }
        }
        if (!drop.empty()) break;
      }
      if (!drop.empty()) {
        j.why += (j.why.empty() ? "" : "; ") + std::string("left turn ") + std::to_string(l.id()) + " watched: " + drop;
        continue;
      }
      for (const auto & a : t.approach) {
        const auto bb = lanelet::geometry::boundingBox2d(a);
        t.approach_bb.push_back({bb.min().x(), bb.min().y(), bb.max().x(), bb.max().y()});
      }
      j.lefts.push_back(t);
    }
    j.in_scope = true;
    return j;
  }

  /// TURN / TURN_EARLY over the car's record; "" = not shown, else which reading showed it
  std::string turn_shown(
    const std::deque<Sample> & h, const double ref, const double dist_to_line, const LeftTurn & L) const
  {
    // the reference direction and the distance to the turn's start AT each sample (the module measures every message against
    // the lane the car is on then: its approach lane's direction there, the turn's start inside the turn)
    std::vector<double> sref(h.size(), ref), sdist(h.size(), dist_to_line);
    for (size_t i = 0; i < h.size(); ++i) {
      if (h[i].t < h.back().t - params.hold_s - params.win_s - params.gate_s - 1.5) continue;
      const double sp = (h[i].x - L.start[0]) * std::cos(L.h_start) + (h[i].y - L.start[1]) * std::sin(L.h_start);
      if (sp > 0.0 && within(L.ll, h[i].x, h[i].y, 0.0)) {
        sref[i] = L.h_start;
        sdist[i] = -sp;
        continue;
      }
      for (size_t a = 0; a < L.approach.size(); ++a) {
        const auto & bb = L.approach_bb[a];
        if (h[i].x < bb[0] - 1.0 || h[i].x > bb[2] + 1.0 || h[i].y < bb[1] - 1.0 || h[i].y > bb[3] + 1.0) continue;
        if (!within(L.approach[a], h[i].x, h[i].y, params.margin)) continue;
        sref[i] = lane_angle_at(L.approach[a], h[i].x, h[i].y);
        sdist[i] = std::hypot(h[i].x - L.start[0], h[i].y - L.start[1]);
        break;
      }
    }
    // the reading over window w ending at sample i: (computable, dev deg, lat m); min_move = the move it needs
    auto reading = [&](const size_t i, const double w, const double tol, const double min_move, double & dev,
                       double & lat) {
      const double c = std::cos(sref[i]), s = std::sin(sref[i]);
      const Sample * r = nullptr;
      for (size_t j = i + 1; j-- > 0;) {
        if (h[i].t - h[j].t >= w - tol) {
          r = &h[j];
          break;
        }
      }
      if (r == nullptr) return false;
      const double dx = h[i].x - r->x, dy = h[i].y - r->y;
      const double lon = dx * c + dy * s;
      lat = -dx * s + dy * c;  // + = to the left (the turn's side)
      if (std::hypot(dx, dy) < min_move || lon <= 0.0) return false;
      dev = std::atan2(lat, lon) * 180.0 / M_PI;
      return true;
    };
    // TURN's settled gate at sample i: its 1-s values over [t_i - win - gate, t_i - win] within tol (strict: all
    // computable and >= 5; census: the computable ones, >= 5)
    auto settled = [&](const size_t i, const bool census) {
      if (params.gate_s <= 0.0) return true;
      int n = 0, n_fin = 0;
      bool all_ok = true, fin_ok = true;
      for (size_t j = 0; j <= i; ++j) {
        if (h[j].t < h[i].t - params.win_s - params.gate_s - 1e-6 || h[j].t > h[i].t - params.win_s + 1e-6) continue;
        double dev = 0.0, lat = 0.0;
        const bool ok = reading(j, params.win_s, 1e-3, 1.0, dev, lat);
        if (!ok || std::fabs(dev) > params.gate_tol_deg) all_ok = false;
        if (ok) {
          ++n_fin;
          if (std::fabs(dev) > params.gate_tol_deg) fin_ok = false;
        }
        ++n;
      }
      return census ? (fin_ok && n_fin >= 5) : (all_ok && n >= 5);
    };
    const double t_now = h.back().t;
    int run_t = 0, run_e = 0;
    std::string shown;
    for (size_t i = 0; i < h.size(); ++i) {
      if (h[i].t < t_now - params.hold_s - 1.0) continue;  // only what can still be held
      double dev = 0.0, lat = 0.0, edev = 0.0, elat = 0.0;
      bool fire = reading(i, params.win_s, 1e-3, 1.0, dev, lat) && dev >= params.dev_deg && lat >= params.lat_m;
      bool efire = params.early && sdist[i] <= params.e_near_m &&
                   reading(i, params.e_win_s, 0.05, params.e_move_m, edev, elat) && edev >= params.e_dev_deg &&
                   elat >= params.lat_m;
      bool tfire = fire;
      if ((fire || efire) && params.gate_s > 0.0) {
        if (!settled(i, false)) fire = false;
        if (!settled(i, params.census_gate)) {
          efire = false;
          tfire = false;
        }
      }
      run_t = fire ? run_t + 1 : 0;
      const bool any = efire || (params.census_gate && tfire);
      run_e = (params.early && any) ? run_e + 1 : 0;
      const bool held = t_now - h[i].t <= params.hold_s + 1e-6;
      if (held && run_t >= params.n_cycles) {
        shown = "TURN dev " + std::to_string(dev) + " lat " + std::to_string(lat);
      }
      if (held && params.early && run_e >= (efire ? params.e_n_cycles : params.n_cycles)) {
        shown = "EARLY dev " + std::to_string(edev) + " lat " + std::to_string(elat);
      }
    }
    return shown;
  }
};
}  // namespace autoware::motion_velocity_planner::run_out::nero_priority

#endif  // NERO_PRIORITY_HPP_
