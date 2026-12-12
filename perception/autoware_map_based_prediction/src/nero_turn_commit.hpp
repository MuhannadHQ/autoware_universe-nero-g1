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

#ifndef NERO_TURN_COMMIT_HPP_
#define NERO_TURN_COMMIT_HPP_

// NERO_MBP_TURN_COMMIT="v_max,yaw_on_deg,lat_on_m,before_m,after_m,yaw_keep_deg,lat_keep_m,gain_mps" (ixyield, 2026-12-12;
// first values 4.0,5,0.1,3,10,2,0,0.5). Unset = upstream: nothing here runs.
//
// The field (12-10 19:52:26-43 and 19:32:34-33:00, median opening shared by the U-turn lanelets 2118542 / 2118549 of map
// e72; 11:43:22-32, right turn 2171295 off the main road): a car that slows at a fork and steers into its turn lanelet
// keeps its STRAIGHT-ON paths. Upstream gives every branch of a fork the same probability while the car is on the
// lanelet before it, and past the fork point it scores the branches by the car's distance and heading to their centre
// lines: drivers turn later and wider than the turn lanelet's centre line (U-turners here ran 5-8 m past the fork point
// before turning hard), so for 1-3 s the straight branch scores 40-87 % or is the only path. Those straight paths run
// through the lane the robot waits to enter: the intersection module and motion_velocity run_out both held the robot for
// cars that never crossed its way (16 s and a takeover at 19:52).
//
// The rule, judged every frame from the car's pose and speed (no track age: re-numbered tracks commit on their first
// moving frame): at a fork (a lanelet with two or more following lanelets, at least one with turn_direction left / right
// and at least one that differs from it) a vehicle COMMITS to the turn side when, measured against the straight
// reference (the lanelet before the fork continued by each branch that is not a turn; with no such branch, by its last
// segment as a straight line),
//   - it is between before_m short of the fork point and after_m past it,
//   - its speed is at most v_max and it has not gained gain_mps within the last 0.5 s (speeds >= 0.5 m/s only; not in
//     the first second of a track, whose speed is still settling: the field tracker starts a track at 0.1-0.2 m/s),
//   - its heading points at least yaw_on_deg toward the turn side, and
//   - its centre is at least lat_on_m on the turn side of the reference centre line.
// A car committed in the previous frame (same fork, same side, same track) stays committed down to yaw_keep_deg /
// lat_keep_m, so one noisy heading does not hand the straight paths back for one frame. Committed = only the reference
// paths through the turn branch(es) of that side are predicted; every other path (straight on, lane changes into the
// straight lanes) is dropped for this frame. The frame the car points less than yaw_keep_deg toward the turn, is back
// across the centre line, is faster than v_max or speeds up, it has every upstream path again. Nothing is remembered
// beyond the previous frame's verdict and 0.5 s of speeds; the object itself is never dropped; UNKNOWN objects and
// pedestrians do not come through this code.

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::map_based_prediction::nero_turn_commit
{
struct Dials
{
  bool enabled{false};
  double v_max{4.0};        // [m/s] no commit above this speed
  double yaw_on_deg{5.0};   // [deg] heading toward the turn side that starts a commit
  double lat_on_m{0.1};     // [m] centre offset toward the turn side that starts a commit
  double before_m{3.0};     // [m] the zone starts this far before the fork point
  double after_m{10.0};     // [m] and ends this far past it (along the straight reference)
  double yaw_keep_deg{2.0};  // [deg] a commit of the previous frame is kept down to this heading
  double lat_keep_m{0.0};    // [m] and down to this offset
  double gain_mps{0.5};      // [m/s] speed gained within 0.5 s that counts as speeding up
};

inline const Dials & dials()
{
  static const Dials d = [] {
    Dials r;
    const char * e = std::getenv("NERO_MBP_TURN_COMMIT");
    if (e == nullptr || e[0] == '\0') return r;
    const int n = std::sscanf(
      e, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &r.v_max, &r.yaw_on_deg, &r.lat_on_m, &r.before_m, &r.after_m,
      &r.yaw_keep_deg, &r.lat_keep_m, &r.gain_mps);
    r.enabled = n >= 1 && r.v_max > 0.0;
    return r;
  }();
  return d;
}

constexpr double kSpeedWindow = 0.5;     // [s] window of the speed-gain test
constexpr double kMinSpeedSample = 0.5;  // [m/s] slower samples are not speeds (a new track starts near 0)
constexpr double kSettle = 1.0;          // [s] a new track's speed is still settling: no speed-gain test before this age
constexpr double kHeldMaxAge = 0.35;     // [s] "the previous frame" for the keep thresholds (objects come at 10 Hz)
constexpr double kRefReach = 40.0;       // [m] length of the reference kept on each side of the fork point

using Point = std::array<double, 2>;

struct Projection
{
  double s{0.0};    // arc length of the foot point (the end segments are extended as lines)
  double lat{0.0};  // signed offset, left positive
  double dir{0.0};  // direction of the segment
};

inline double normalizeRadian(const double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

inline std::optional<Projection> project(const std::vector<Point> & line, const double x, const double y)
{
  std::optional<Projection> best;
  double best_d = std::numeric_limits<double>::max();
  double acc = 0.0;
  for (size_t i = 0; i + 1 < line.size(); ++i) {
    const double dx = line[i + 1][0] - line[i][0];
    const double dy = line[i + 1][1] - line[i][1];
    const double len = std::hypot(dx, dy);
    if (len < 1e-6) continue;
    double t = ((x - line[i][0]) * dx + (y - line[i][1]) * dy) / (len * len);
    if (i > 0) t = std::max(0.0, t);
    if (i + 2 < line.size()) t = std::min(1.0, t);
    const double px = line[i][0] + t * dx;
    const double py = line[i][1] + t * dy;
    const double d = std::hypot(x - px, y - py);
    if (d < best_d) {
      best_d = d;
      Projection p;
      p.s = acc + t * len;
      p.lat = (-(x - line[i][0]) * dy + (y - line[i][1]) * dx) / len;
      p.dir = std::atan2(dy, dx);
      best = p;
    }
    acc += len;
  }
  return best;
}

struct Reference
{
  lanelet::Id id{0};        // the straight branch (0: the straight extension of the lanelet before the fork)
  std::vector<Point> line;  // the last kRefReach of the lanelet before the fork + the first kRefReach after it
  double s_fork{0.0};       // arc length of the fork point on line
};

struct Fork
{
  lanelet::Id id{0};  // the lanelet before the fork
  Point point{0.0, 0.0};
  std::vector<Reference> refs;
  std::vector<lanelet::Id> left;   // branches with turn_direction left (empty: this side cannot be committed to)
  std::vector<lanelet::Id> right;  // branches with turn_direction right
};

struct Verdict
{
  bool commit{false};
  lanelet::Id fork{0};
  int side{0};  // +1 left, -1 right
  double s{0.0};        // [m] past the fork point
  double lat{0.0};      // [m] toward the turn side
  double yaw_deg{0.0};  // [deg] toward the turn side
  double v{0.0};
  double gain{0.0};
  std::vector<lanelet::Id> branches;  // the turn branches of that side
  const char * why_not{""};           // the first test that failed (for the revoke line)
};

struct Track
{
  double t_first{0.0};  // the first frame this vehicle was predicted in
  double t_last{0.0};
  std::deque<std::pair<double, double>> speeds;  // (t, v), v >= kMinSpeedSample
  bool held{false};      // committed in the last judged frame
  double t_held{0.0};
  lanelet::Id fork{0};
  int side{0};
  bool applied{false};   // the last frame's paths were the turn paths only (for the one-line-per-change log)
};

class Judge
{
public:
  void reset()
  {
    forks_.clear();
    forks_of_.clear();
    tracks_.clear();
  }

  Track & track(const std::string & id, const double t)
  {
    if (t < last_t_ - 1.0) tracks_.clear();  // the clock went back (a new run)
    last_t_ = t;
    if (t - last_prune_ > 5.0 || t < last_prune_) {
      last_prune_ = t;
      for (auto it = tracks_.begin(); it != tracks_.end();) {
        if (t - it->second.t_last > 3.0) it = tracks_.erase(it); else ++it;
      }
    }
    const auto [it, is_new] = tracks_.try_emplace(id);
    auto & tr = it->second;
    if (is_new) tr.t_first = t;
    tr.t_last = t;
    return tr;
  }

  // speed gained against the lowest speed of the last kSpeedWindow (0 for a track with no earlier speed, and while a
  // new track's speed settles)
  static double recordSpeed(Track & tr, const double t, const double v)
  {
    while (!tr.speeds.empty() && (t - tr.speeds.front().first > kSpeedWindow + 0.05 || tr.speeds.front().first > t)) {
      tr.speeds.pop_front();
    }
    double v_min = v;
    for (const auto & [ti, vi] : tr.speeds) v_min = std::min(v_min, vi);
    if (v >= kMinSpeedSample) tr.speeds.emplace_back(t, v);
    return t - tr.t_first < kSettle ? 0.0 : v - v_min;
  }

  // The verdict for one vehicle: the committed (fork, side) if there is one, else the nearest miss of a (fork, side) it
  // was held on in the previous frame (why_not says which test failed), else nullopt (at no fork).
  std::optional<Verdict> judge(
    const lanelet::routing::RoutingGraph & graph, const lanelet::ConstLanelets & current_lanelets, const double x,
    const double y, const double yaw, const double v, const double gain, const Track & tr, const double t)
  {
    const auto & d = dials();
    const bool was_held = tr.held && t - tr.t_held <= kHeldMaxAge && t >= tr.t_held;
    std::optional<Verdict> miss;
    for (const auto & current : current_lanelets) {
      for (const Fork * fork : forksOf(graph, current)) {
        if (std::hypot(x - fork->point[0], y - fork->point[1]) > std::max(d.before_m, d.after_m) + 5.0) continue;
        for (const int side : {1, -1}) {
          const auto & branches = side > 0 ? fork->left : fork->right;
          if (branches.empty()) continue;
          // against every straight reference: the smallest offset and heading toward the turn count
          Verdict r;
          r.fork = fork->id;
          r.side = side;
          r.v = v;
          r.gain = gain;
          r.branches = branches;
          bool any = false;
          for (const auto & ref : fork->refs) {
            const auto p = project(ref.line, x, y);
            if (!p) continue;
            const double lat = side * p->lat;
            const double psi = side * normalizeRadian(yaw - p->dir) * 180.0 / M_PI;
            if (!any || psi < r.yaw_deg) {
              r.yaw_deg = psi;
              r.s = p->s - ref.s_fork;
            }
            r.lat = any ? std::min(r.lat, lat) : lat;
            any = true;
          }
          if (!any) continue;
          const bool keep = was_held && tr.fork == fork->id && tr.side == side;
          if (r.s < -d.before_m || r.s > d.after_m) {
            r.why_not = "out of the fork zone";
          } else if (v > d.v_max) {
            r.why_not = "faster than v_max";
          } else if (gain >= d.gain_mps) {
            r.why_not = "speeding up";
          } else if (r.yaw_deg < (keep ? d.yaw_keep_deg : d.yaw_on_deg)) {
            r.why_not = "heading back along the straight lane";
          } else if (r.lat < (keep ? d.lat_keep_m : d.lat_on_m)) {
            r.why_not = "back at the straight lane's centre line";
          } else {
            r.commit = true;
            return r;
          }
          if (keep) miss = r;
        }
      }
    }
    return miss;
  }

private:
  static std::string turnDirection(const lanelet::ConstLanelet & ll)
  {
    return ll.attributeOr("turn_direction", std::string(""));
  }

  static std::vector<Point> points(const lanelet::ConstLanelet & ll)
  {
    std::vector<Point> out;
    const auto centerline = ll.centerline2d();
    out.reserve(centerline.size());
    for (const auto & p : centerline) {
      if (!out.empty() && std::hypot(p.x() - out.back()[0], p.y() - out.back()[1]) < 1e-3) continue;
      out.push_back({p.x(), p.y()});
    }
    return out;
  }

  // the fork after `before`, if its branches offer a turn to choose (cached; nullptr otherwise)
  const Fork * forkAfter(const lanelet::routing::RoutingGraph & graph, const lanelet::ConstLanelet & before)
  {
    const auto it = forks_.find(before.id());
    if (it != forks_.end()) return it->second.refs.empty() ? nullptr : &it->second;
    Fork fork;
    fork.id = before.id();
    const auto branches = graph.following(before);
    std::vector<lanelet::ConstLanelet> straights;
    bool differ = false;
    for (const auto & b : branches) {
      const auto td = turnDirection(b);
      if (td == "left") {
        fork.left.push_back(b.id());
      } else if (td == "right") {
        fork.right.push_back(b.id());
      } else {
        straights.push_back(b);
      }
      if (td != turnDirection(branches.front())) differ = true;
    }
    const auto before_pts = points(before);
    if (branches.size() >= 2 && differ && (!fork.left.empty() || !fork.right.empty()) && before_pts.size() >= 2) {
      // the last kRefReach of the lanelet before the fork
      std::vector<Point> tail;
      double s_fork = 0.0;
      for (size_t i = before_pts.size(); i-- > 0;) {
        if (!tail.empty()) s_fork += std::hypot(tail.back()[0] - before_pts[i][0], tail.back()[1] - before_pts[i][1]);
        tail.push_back(before_pts[i]);
        if (s_fork >= kRefReach) break;
      }
      std::reverse(tail.begin(), tail.end());
      fork.point = tail.back();
      for (const auto & s : straights) {
        Reference ref;
        ref.id = s.id();
        ref.line = tail;
        ref.s_fork = s_fork;
        double len = 0.0;
        for (const auto & p : points(s)) {
          const double step = std::hypot(p[0] - ref.line.back()[0], p[1] - ref.line.back()[1]);
          if (step < 1e-3) continue;
          ref.line.push_back(p);
          len += step;
          if (len >= kRefReach) break;
        }
        fork.refs.push_back(std::move(ref));
      }
      if (fork.refs.empty()) {
        // every branch turns (a T junction): the lanelet's last segment continued as a straight line
        Reference ref;
        ref.id = 0;
        ref.line = tail;
        ref.s_fork = s_fork;
        const auto & a = tail[tail.size() - 2];
        const auto & b = tail.back();
        const double len = std::hypot(b[0] - a[0], b[1] - a[1]);
        ref.line.push_back({b[0] + (b[0] - a[0]) / len * kRefReach, b[1] + (b[1] - a[1]) / len * kRefReach});
        fork.refs.push_back(std::move(ref));
      }
    }
    const auto & stored = forks_.emplace(before.id(), std::move(fork)).first->second;
    return stored.refs.empty() ? nullptr : &stored;
  }

  // the forks a vehicle on `current` can be at: the one after it and the one it has just passed
  const std::vector<const Fork *> & forksOf(
    const lanelet::routing::RoutingGraph & graph, const lanelet::ConstLanelet & current)
  {
    const auto it = forks_of_.find(current.id());
    if (it != forks_of_.end()) return it->second;
    std::vector<lanelet::ConstLanelet> befores{current};
    for (const auto & p : graph.previous(current)) befores.push_back(p);
    std::vector<lanelet::Id> ids;
    for (const auto & b : befores) {
      if (forkAfter(graph, b) != nullptr) ids.push_back(b.id());
    }
    // pointers into forks_ only once every fork of this lanelet is stored (an insert may rehash, never moves a value)
    std::vector<const Fork *> out;
    for (const auto id : ids) out.push_back(&forks_.at(id));
    return forks_of_.emplace(current.id(), std::move(out)).first->second;
  }

  std::unordered_map<lanelet::Id, Fork> forks_;
  std::unordered_map<lanelet::Id, std::vector<const Fork *>> forks_of_;
  std::unordered_map<std::string, Track> tracks_;
  double last_prune_{0.0};
  double last_t_{0.0};
};

inline Judge & judgeInstance()
{
  static Judge j;
  return j;
}

}  // namespace autoware::map_based_prediction::nero_turn_commit

#endif  // NERO_TURN_COMMIT_HPP_
