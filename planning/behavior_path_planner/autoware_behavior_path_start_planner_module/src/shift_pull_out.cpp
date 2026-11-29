// Copyright 2022 TIER IV, Inc.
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

#include "autoware/behavior_path_start_planner_module/shift_pull_out.hpp"

#include "autoware/behavior_path_planner_common/utils/parking_departure/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"
#include "autoware/behavior_path_start_planner_module/util.hpp"
#include "autoware/motion_utils/trajectory/path_with_lane_id.hpp"
#include "autoware_utils/geometry/boost_polygon_utils.hpp"

#include <autoware/motion_utils/trajectory/path_shift.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_core/LaneletMap.h>

#include <boost/geometry.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using autoware::motion_utils::findNearestIndex;
using autoware_utils::calc_distance2d;
using autoware_utils::calc_offset_pose;
using lanelet::utils::getArcCoordinates;
namespace autoware::behavior_path_planner
{
using start_planner_utils::getPullOutLanes;

namespace
{
// joinoff 2026-11-28: NERO_SP_HEADING_JOIN=<ratio_max>,<ratio_min>,<kappa_max>,<d_max>[,<ratio_step>] (1 = 12,4,0.18,30,2).
// The shift pull-out path starts AT the robot with the robot's own heading and joins the lane centre along a quintic lateral profile
// d(s) (Frenet, on the lane centre line): d(0) = the robot's offset, d'(0) = tan(heading to the lane), d''(0) = a start curvature
// chosen per candidate, d = d' = d'' = 0 at the join end. Candidates: join length D = ratio x |offset| for ratio_max, ratio_max - step,
// ... ratio_min (clamped to [3 m, d_max]); for each D the start curvature that keeps the path from crossing the centre line
// (<= 0.02 m), its curvature <= kappa_max and, when the robot already heads toward the lane, the heading monotone; among those the
// smallest heading peak. Stock (unset): PathShifter's lane-parallel S-shift from the start pose (refineShiftedPathToStartPose).
struct HeadingJoinCfg
{
  bool on{false};
  double ratio_max{12.0};
  double ratio_min{4.0};
  double kappa_max{0.18};
  double d_max{30.0};
  double ratio_step{2.0};
  double steep_deg{8.0};  // 6th field: a start aimed at the lane by more than this: the lowest-curvature join first
};
const HeadingJoinCfg & headingJoinCfg()
{
  static const HeadingJoinCfg cfg = [] {
    HeadingJoinCfg c;
    const char * e = std::getenv("NERO_SP_HEADING_JOIN");
    if (!e || !*e || std::string(e) == "0") return c;
    c.on = true;
    std::vector<double> v;
    std::stringstream ss(e);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      try {
        v.push_back(std::stod(tok));
      } catch (...) {
        v.push_back(std::nan(""));
      }
    }
    if (v.size() >= 2 && std::isfinite(v[0]) && std::isfinite(v[1]) && v[0] >= v[1] && v[1] > 0.0) {
      c.ratio_max = v[0];
      c.ratio_min = v[1];
    }
    if (v.size() >= 3 && std::isfinite(v[2]) && v[2] > 0.0) c.kappa_max = v[2];
    if (v.size() >= 4 && std::isfinite(v[3]) && v[3] > 3.0) c.d_max = v[3];
    if (v.size() >= 5 && std::isfinite(v[4]) && v[4] > 0.1) c.ratio_step = v[4];
    if (v.size() >= 6 && std::isfinite(v[5]) && v[5] > 0.0) c.steep_deg = v[5];
    std::fprintf(
      stderr,
      "[NERO_SP_HEADING_JOIN] on: join length %.1f..%.1f m per m of offset (step %.1f), curvature <= %.3f 1/m, <= %.1f m\n",
      c.ratio_max, c.ratio_min, c.ratio_step, c.kappa_max, c.d_max);
    return c;
  }();
  return cfg;
}

// joinrest 2026-11-28 (JOINCROP-1128): NERO_SP_JOIN_FROM_ROBOT=1. A heading join gets an explicit point AT the robot (its own pose),
// and a join whose lane crop removed every point behind the robot but kept the robot's own point is valid (stock validation needs a
// point behind the start: a kerb start aimed > ~15 deg at the lane had every forward join "cropped path is invalid" and only a
// backward candidate, which NERO_SP_SOFT_ZONE refuses). The path then starts at the robot, as NERO_BPP_OFFROUTE_START's. Unset =
// joinoff_1128.
bool neroJoinFromRobot()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_SP_JOIN_FROM_ROBOT");
    const bool v = e && *e && std::string(e) != "0";
    std::fprintf(stderr, "[NERO_SP_JOIN_FROM_ROBOT] %s\n", v ? "on" : "off");
    return v;
  }();
  return on;
}

// joinoff h5: NERO_SP_DEPARTURE_OVERRIDE=1 = allow_check_shift_path_lane_departure_override true (upstream #6512: the shift path's
// lane-departure check is skipped when the start footprint, with lane_departure_check_expansion_margin, already leaves the lane;
// a start pointing away from the lane is kept inside it by NERO_SP_HEADING_JOIN's outward room). Unset = the parameter.
bool neroDepartureOverride()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_SP_DEPARTURE_OVERRIDE");
    const bool v = e && *e && std::string(e) != "0";
    if (v) {
      std::fprintf(
        stderr,
        "[NERO_SP_DEPARTURE_OVERRIDE] on: the shift pull-out's lane-departure check is skipped for a start already over the "
        "lane edge (allow_check_shift_path_lane_departure_override)\n");
    }
    return v;
  }();
  return on;
}

// normalized quintic on x in [0, 1]: n(0) = 1, n'(0) = -p, n''(0) = q, n(1) = n'(1) = n''(1) = 0 (lateral = d0 * n(s / D))
struct JoinQuintic
{
  double c[6];
  JoinQuintic(const double p, const double q)
  {
    c[0] = 1.0;
    c[1] = -p;
    c[2] = 0.5 * q;
    const double b1 = -(c[0] + c[1] + c[2]);
    const double b2 = -(c[1] + 2.0 * c[2]);
    const double b3 = -(2.0 * c[2]);
    c[3] = 10.0 * b1 - 4.0 * b2 + 0.5 * b3;
    c[4] = -15.0 * b1 + 7.0 * b2 - b3;
    c[5] = 6.0 * b1 - 3.0 * b2 + 0.5 * b3;
  }
  double n(const double x) const
  {
    return c[0] + x * (c[1] + x * (c[2] + x * (c[3] + x * (c[4] + x * c[5]))));
  }
  double n1(const double x) const
  {
    return c[1] + x * (2.0 * c[2] + x * (3.0 * c[3] + x * (4.0 * c[4] + x * 5.0 * c[5])));
  }
  double n2(const double x) const
  {
    return 2.0 * c[2] + x * (6.0 * c[3] + x * (12.0 * c[4] + x * 20.0 * c[5]));
  }
};

struct JoinChoice
{
  bool ok{false};
  double D{0.0};
  double q{0.0};
  double heading_max_deg{0.0};
  double kappa_max{0.0};
  bool monotone{false};
};

// best start curvature for one join length D (real units: offset d0 [m, + left], heading to the lane th0 [rad, + left])
// room = how far the path may swing further out than the robot stands (to its lane bound on that side, >= 0.05 m): a start that
// points away from the lane has to turn back, and that excursion must stay in the lane (the departure check may be overridden)
JoinChoice chooseJoinStock(
  const double d0, const double th0, const double D, const double kappa_lim, const double room)
{
  JoinChoice best;
  const double L = std::abs(d0);
  if (L < 1e-3 || D < 1e-3) return best;
  // real slope at s = 0: d0 * (-p) / D = tan(th0)
  const double p = -std::tan(th0) * D / d0;
  constexpr int NX = 60;
  for (int iq = -160; iq <= 160; ++iq) {
    const double q = 0.25 * iq;
    const JoinQuintic f(p, q);
    double n_min = 1.0, n_max = 1.0, kmax = 0.0, smax = 0.0;
    bool mono = true;
    for (int i = 0; i <= NX; ++i) {
      const double x = static_cast<double>(i) / NX;
      const double n = f.n(x);
      const double slope = d0 * f.n1(x) / D;          // dd/ds
      const double curv = d0 * f.n2(x) / (D * D);     // d2d/ds2
      n_min = std::min(n_min, n);
      n_max = std::max(n_max, n);
      smax = std::max(smax, std::abs(slope));
      kmax = std::max(kmax, std::abs(curv) / std::pow(1.0 + slope * slope, 1.5));
      if (f.n1(x) > 1e-9) mono = false;  // the offset grows again = an S
    }
    if (-n_min * L > 0.02 || kmax > kappa_lim || (n_max - 1.0) * L > room + 1e-3) continue;
    const double hmax = std::atan(smax) * 180.0 / M_PI;
    const bool better = !best.ok || (mono && !best.monotone) ||
                        (mono == best.monotone &&
                         (hmax < best.heading_max_deg - 1e-6 ||
                          (std::abs(hmax - best.heading_max_deg) <= 1e-6 && kmax < best.kappa_max)));
    if (better) {
      best.ok = true;
      best.D = D;
      best.q = q;
      best.heading_max_deg = hmax;
      best.kappa_max = kmax;
      best.monotone = mono;
    }
  }
  return best;
}

// routestart 2026-11-28 (SPFIRSTCOST-1128): NERO_SP_FIRST_COST=<mode>. chooseJoin scans 321 start curvatures x 61 samples for every
// join length on every plan() call (every collision margin, every planning cycle): the bulk of start_planner's first planning at a
// route start (17-22 ms on the out24 home kerb / S14 starts with NERO_SP_HEADING_JOIN=18,...: 8 lengths). mode 1 = the same choice,
// cheaper: (a) a start curvature is dropped at the first sample that breaks a limit (the three limits are a running minimum / maximum:
// once broken they stay broken, so the outcome is the stock one); (b) the answer for the same inputs (offset, heading, length, limit,
// room: bit-equal doubles) is kept and reused (a pure function). mode 2 = check: both computed, compared field by field (bit-equal),
// the stock answer used, a line with the totals every 500 calls and at every mismatch. Unset = joinrest_1128 (the stock scan).
int neroFirstCostMode()
{
  static const int mode = [] {
    const char * e = std::getenv("NERO_SP_FIRST_COST");
    int m = 0;
    if (e && *e) {
      try {
        m = std::stoi(e);
      } catch (...) {
        m = 0;
      }
    }
    if (m < 0 || m > 2) m = 0;
    std::fprintf(
      stderr, "[NERO_SP_FIRST_COST] %s\n",
      m == 0 ? "off" : (m == 1 ? "on: heading-join search with early rejection + reuse" : "CHECK: fast and stock compared"));
    return m;
  }();
  return mode;
}

JoinChoice chooseJoinFast(
  const double d0, const double th0, const double D, const double kappa_lim, const double room)
{
  JoinChoice best;
  const double L = std::abs(d0);
  if (L < 1e-3 || D < 1e-3) return best;
  const double p = -std::tan(th0) * D / d0;
  constexpr int NX = 60;
  for (int iq = -160; iq <= 160; ++iq) {
    const double q = 0.25 * iq;
    const JoinQuintic f(p, q);
    double n_min = 1.0, n_max = 1.0, kmax = 0.0, smax = 0.0;
    bool mono = true;
    bool rejected = false;
    for (int i = 0; i <= NX; ++i) {
      const double x = static_cast<double>(i) / NX;
      const double n = f.n(x);
      const double n1 = f.n1(x);
      const double slope = d0 * n1 / D;
      const double curv = d0 * f.n2(x) / (D * D);
      n_min = std::min(n_min, n);
      n_max = std::max(n_max, n);
      smax = std::max(smax, std::abs(slope));
      kmax = std::max(kmax, std::abs(curv) / std::pow(1.0 + slope * slope, 1.5));
      if (n1 > 1e-9) mono = false;
      // (running minimum / maximum: a broken limit stays broken -> the stock rejection, found early)
      if (-n_min * L > 0.02 || kmax > kappa_lim || (n_max - 1.0) * L > room + 1e-3) {
        rejected = true;
        break;
      }
    }
    if (rejected) continue;
    const double hmax = std::atan(smax) * 180.0 / M_PI;
    const bool better = !best.ok || (mono && !best.monotone) ||
                        (mono == best.monotone &&
                         (hmax < best.heading_max_deg - 1e-6 ||
                          (std::abs(hmax - best.heading_max_deg) <= 1e-6 && kmax < best.kappa_max)));
    if (better) {
      best.ok = true;
      best.D = D;
      best.q = q;
      best.heading_max_deg = hmax;
      best.kappa_max = kmax;
      best.monotone = mono;
    }
  }
  return best;
}

JoinChoice chooseJoin(
  const double d0, const double th0, const double D, const double kappa_lim, const double room)
{
  const int mode = neroFirstCostMode();
  if (mode == 0) return chooseJoinStock(d0, th0, D, kappa_lim, room);
  if (mode == 2) {
    static thread_local long n_calls = 0, n_bad = 0;
    const auto a = chooseJoinStock(d0, th0, D, kappa_lim, room);
    const auto b = chooseJoinFast(d0, th0, D, kappa_lim, room);
    ++n_calls;
    const bool same = a.ok == b.ok && a.D == b.D && a.q == b.q && a.heading_max_deg == b.heading_max_deg &&
                      a.kappa_max == b.kappa_max && a.monotone == b.monotone;
    if (!same) ++n_bad;
    if (!same || n_calls % 500 == 0) {
      std::fprintf(
        stderr, "[NERO_SP_FIRST_COST] check: %ld calls, %ld mismatches%s\n", n_calls, n_bad,
        same ? "" : " (MISMATCH on this call)");
    }
    return a;
  }
  struct Key
  {
    double v[5];
    bool operator==(const Key & o) const { return std::memcmp(v, o.v, sizeof(v)) == 0; }
  };
  static thread_local std::vector<std::pair<Key, JoinChoice>> memo;
  const Key k{{d0, th0, D, kappa_lim, room}};
  for (const auto & e : memo) {
    if (e.first == k) return e.second;
  }
  const auto r = chooseJoinFast(d0, th0, D, kappa_lim, room);
  if (memo.size() >= 64) memo.erase(memo.begin());
  memo.emplace_back(k, r);
  return r;
}

// ---- joinrest 2026-11-28 (JOINSMOOTH-1128, REOFF): NERO_SP_STEEP_ARC=<min_deg>[,<kappa_cap>] (1 = 20,0.25) ----
// A heading join whose start is aimed at the lane by min_deg or more gets one more candidate, tried first: a single arc from
// the robot's own pose (map frame, the robot's exact heading) with the smallest curvature that meets the lane's centre line
// without crossing it, then the centre line. NERO_SP_HEADING_JOIN's quintic is flat along the lane (Frenet), so on a lanelet
// that curves the way the robot must turn its curvature in the map is its own plus the lane's: REOFF (1.40 m right of the
// right-turn lanelet 118555, 33 deg toward it, the lane's 0.11 1/m beginning where the robot stands) planned 0.24 1/m at
// 3.3 m (0.20 rad at a 0.85 m wheelbase) where the arc needs 0.17 1/m (0.14 rad). The robot stands at the start, so the
// curvature step at s = 0 costs only the steering ramp. Not taken (the quintics as before) when the arc would cross at
// kappa_cap, does not come within 0.05 m of the centre line, or needs less than 3 m / more than ratio_max m per m of offset.
// Unset = joinoff_1128.
struct SteepArcCfg
{
  bool on{false};
  double min_deg{20.0};
  double kappa_cap{0.25};
};
const SteepArcCfg & steepArcCfg()
{
  static const SteepArcCfg cfg = [] {
    SteepArcCfg c;
    const char * e = std::getenv("NERO_SP_STEEP_ARC");
    if (!e || !*e || std::string(e) == "0") return c;
    c.on = true;
    std::vector<double> v;
    std::stringstream ss(e);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      try {
        v.push_back(std::stod(tok));
      } catch (...) {
        v.push_back(std::nan(""));
      }
    }
    if (v.size() >= 1 && std::isfinite(v[0]) && v[0] > 1.0 + 1e-9) c.min_deg = v[0];
    if (v.size() >= 2 && std::isfinite(v[1]) && v[1] > 0.01) c.kappa_cap = v[1];
    std::fprintf(
      stderr,
      "[NERO_SP_STEEP_ARC] on: a heading join aimed at the lane by >= %.1f deg tries a single arc from the robot first "
      "(the smallest curvature that meets the centre line without crossing it, <= %.3f 1/m)\n",
      c.min_deg, c.kappa_cap);
    return c;
  }();
  return cfg;
}

struct ArcSample
{
  double s;    // along the lane from the robot [m]
  double x;
  double y;
  double lat;  // offset from the centre line [m, + left]
};
struct ArcJoin
{
  bool ok{false};
  double kappa{0.0};
  double D{0.0};  // where it meets the centre line, along the lane from the robot [m]
  std::vector<ArcSample> pts;
  std::string why;
};

// the arc of curvature kappa from the robot (turn = +1 left / -1 right), marched until it meets the centre line, moves away
// from it again or has gone s_max along the lane; over = how far it gets beyond the centre line [m]
std::vector<ArcSample> arcMarch(
  const std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> & ref,
  const std::vector<double> & arc, const double s_ego, const size_t ego_idx, const Pose & jp, const double side,
  const double kappa, const double turn, const double s_max, double & over, size_t & nearest)
{
  constexpr double step = 0.05;
  std::vector<ArcSample> pts;
  double x = jp.position.x, y = jp.position.y, yaw = tf2::getYaw(jp.orientation);
  size_t seg = ego_idx > 0 ? ego_idx - 1 : 0;
  over = -std::numeric_limits<double>::max();
  nearest = 0;
  double lat_best = std::numeric_limits<double>::max();
  for (int n = 0; n < 2000; ++n) {
    // offset from the centre line: the nearest of the segments around the last one
    double d2_best = std::numeric_limits<double>::max(), s = 0.0, lat = 0.0;
    size_t seg_best = seg;
    for (size_t j = seg > 2 ? seg - 2 : 0; j + 1 < ref.size() && j <= seg + 4; ++j) {
      const auto & a = ref[j].point.pose.position;
      const auto & b = ref[j + 1].point.pose.position;
      const double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
      if (l2 < 1e-9) continue;
      const double t = std::clamp(((x - a.x) * dx + (y - a.y) * dy) / l2, 0.0, 1.0);
      const double d2 = std::pow(x - a.x - t * dx, 2) + std::pow(y - a.y - t * dy, 2);
      if (d2 < d2_best) {
        d2_best = d2;
        seg_best = j;
        s = arc[j] + t * std::sqrt(l2) - s_ego;
        lat = (dx * (y - a.y) - dy * (x - a.x)) / std::sqrt(l2);
      }
    }
    seg = seg_best;
    pts.push_back(ArcSample{s, x, y, lat});
    over = std::max(over, side * lat);
    if (std::abs(lat) < lat_best) {
      lat_best = std::abs(lat);
      nearest = pts.size() - 1;
    }
    if (side * lat > 0.3 || std::abs(lat) > lat_best + 0.1 || s > s_max) break;
    yaw += turn * kappa * step;
    x += std::cos(yaw) * step;
    y += std::sin(yaw) * step;
  }
  return pts;
}

// d0 = the robot's offset [m, + left], th0 = its heading to the lane [rad, + left] (toward the lane)
ArcJoin steepArcJoin(
  const std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> & ref,
  const std::vector<double> & arc, const double s_ego, const size_t ego_idx, const Pose & jp, const double d0,
  const double th0, const double ratio_max, const double d_max, const double kappa_cap)
{
  ArcJoin out;
  const double side = d0 < 0.0 ? 1.0 : -1.0;  // the centre line lies on this side of the robot
  const double turn = th0 > 0.0 ? -1.0 : 1.0;  // the heading to the lane is turned back
  const double s_max = std::min(d_max, ratio_max * std::abs(d0)) + 2.0;
  double over = 0.0;
  size_t nearest = 0;
  arcMarch(ref, arc, s_ego, ego_idx, jp, side, kappa_cap, turn, s_max, over, nearest);
  if (over > 0.0) {
    out.why = "crosses the centre line even at the curvature cap";
    return out;
  }
  double lo = 0.002, hi = kappa_cap;
  for (int i = 0; i < 24; ++i) {
    const double k = 0.5 * (lo + hi);
    arcMarch(ref, arc, s_ego, ego_idx, jp, side, k, turn, s_max, over, nearest);
    (over > 0.0 ? lo : hi) = k;
  }
  auto pts = arcMarch(ref, arc, s_ego, ego_idx, jp, side, hi, turn, s_max, over, nearest);
  if (pts.empty() || nearest >= pts.size()) {
    out.why = "no arc";
    return out;
  }
  std::ostringstream why;
  why << std::fixed << std::setprecision(2);
  if (std::abs(pts[nearest].lat) > 0.05) {
    why << "the arc stays " << std::abs(pts[nearest].lat) << " m from the centre line";
  } else if (pts[nearest].s < 3.0) {
    why << "meets the centre line after " << pts[nearest].s << " m (< 3 m)";
  } else if (pts[nearest].s > std::min(d_max, ratio_max * std::abs(d0))) {
    why << "meets the centre line after " << pts[nearest].s << " m (> " << ratio_max << " m per m of offset)";
  }
  out.why = why.str();
  if (!out.why.empty()) return out;
  pts.resize(nearest + 1);
  out.ok = true;
  out.kappa = hi;
  out.D = pts.back().s;
  out.pts = std::move(pts);
  return out;
}

// ---- joinrest 2026-11-28: NERO_SP_HOLD_BESIDE (see util.hpp) ----
// e(x) on [0, 1]: e(0) = a, e'(0) = b, e''(0) = 0, e(1) = e'(1) = e''(1) = 0
struct SettleQuintic
{
  double c[6];
  SettleQuintic(const double a, const double b)
  {
    c[0] = a;
    c[1] = b;
    c[2] = 0.0;
    c[3] = -10.0 * a - 6.0 * b;
    c[4] = 15.0 * a + 8.0 * b;
    c[5] = -6.0 * a - 3.0 * b;
  }
  double e(const double x) const
  {
    return c[0] + x * (c[1] + x * (c[2] + x * (c[3] + x * (c[4] + x * c[5]))));
  }
  double e1(const double x) const
  {
    return c[1] + x * (2.0 * c[2] + x * (3.0 * c[3] + x * (4.0 * c[4] + x * 5.0 * c[5])));
  }
  double e2(const double x) const
  {
    return 2.0 * c[2] + x * (6.0 * c[3] + x * (12.0 * c[4] + x * 20.0 * c[5]));
  }
};

// the settle: from the robot's offset d0 and heading th0 to a lane-parallel line over Ls metres. The line is where the heading
// bleeds off by itself (d0 + tan(th0) Ls / 2), moved by `out` [m, + left]; the shortest Ls >= 1 m with curvature <= kappa
struct HoldSettle
{
  bool ok{false};
  double Ls{0.0};
  double dh{0.0};  // the hold line's offset from the lane centre [m, + left]
  double a{0.0};
  double b{0.0};
};
HoldSettle makeSettle(const double d0, const double th0, const double out, const double kappa)
{
  HoldSettle s;
  const double t = std::tan(th0);
  // (a moved line is reached over >= 20 m per m: a heading of <= 5.4 deg away from the lane centre)
  const double Ls_min = std::max(1.0, std::ceil(40.0 * std::abs(out)) / 2.0);
  for (double Ls = Ls_min; Ls <= std::max(15.0, Ls_min) + 1e-6; Ls += 0.5) {
    const double b = t * Ls;
    const double a = -(0.5 * b + out);
    const SettleQuintic f(a, b);
    double kmax = 0.0;
    for (int i = 0; i <= 40; ++i) {
      const double x = i / 40.0;
      const double slope = f.e1(x) / Ls;
      const double curv = f.e2(x) / (Ls * Ls);
      kmax = std::max(kmax, std::abs(curv) / std::pow(1.0 + slope * slope, 1.5));
    }
    if (kmax <= kappa) {
      s.ok = true;
      s.Ls = Ls;
      s.a = a;
      s.b = b;
      s.dh = d0 - a;
      return s;
    }
  }
  return s;
}

struct HbObject
{
  std::vector<double> xs;  // the outline as published
  std::vector<double> ys;
  double cx{0.0};
  double cy{0.0};
  double r{0.0};       // outline radius around (cx, cy)
  double s_near{0.0};  // along the lane from the plan's origin (the robot's base_link at the stand) [m]
  double s_far{0.0};
  std::string name;
};

constexpr double HB_BIG = std::numeric_limits<double>::max();
constexpr double HB_BUF = 0.5;    // the rear end past an object's far end by this much before the join begins [m]
constexpr double HB_GAP = 10.0;   // objects closer than clear_m to the centre line that the join would reach within this much
                                  // of its end belong to the same row [m]
constexpr double HB_SOFT = 2.0;   // objects on the join side up to clear_m + this from the centre line's body that the join
                                  // would run beside belong to the row as well (no turn toward a row while beside it) [m]
constexpr double HB_GAIN = 0.2;   // the hold must be clearer than the join by this much [m]
// (fb5, cost) no rule looks at a clearance beyond clear_m + HB_SOFT: clearances are measured up to clear_m + HB_SOFT + 1 m,
// so an object farther than that from a body is never measured exactly
inline double hbCap(const double clear_m) { return clear_m + HB_SOFT + 1.0; }

// the robot's body in base_link: the footprint's rectangle
struct HbBody
{
  double x0{0.0}, x1{0.0}, y0{0.0}, y1{0.0};
  double r{0.0};  // its farthest corner from base_link
};
HbBody hbBodyOf(const autoware_utils::LinearRing2d & footprint)
{
  HbBody b;
  b.x0 = b.y0 = HB_BIG;
  b.x1 = b.y1 = -HB_BIG;
  for (const auto & p : footprint) {
    b.x0 = std::min(b.x0, p.x());
    b.x1 = std::max(b.x1, p.x());
    b.y0 = std::min(b.y0, p.y());
    b.y1 = std::max(b.y1, p.y());
    b.r = std::max(b.r, std::hypot(p.x(), p.y()));
  }
  return b;
}

// the distance [m] between the body at (x, y), heading (cs, sn), and an outline; 0 when they touch or overlap (as
// boost::geometry::distance of the two areas, without its segment trees and allocations)
double hbDist(
  const HbBody & b, const double x, const double y, const double cs, const double sn, const HbObject & o)
{
  const size_t n = o.xs.size();
  static thread_local std::vector<double> u, v;  // the outline in the body's frame
  u.resize(n);
  v.resize(n);
  double best = HB_BIG;
  for (size_t i = 0; i < n; ++i) {
    const double dx = o.xs[i] - x, dy = o.ys[i] - y;
    u[i] = dx * cs + dy * sn;
    v[i] = -dx * sn + dy * cs;
    const double ex = std::max({b.x0 - u[i], 0.0, u[i] - b.x1});
    const double ey = std::max({b.y0 - v[i], 0.0, v[i] - b.y1});
    best = std::min(best, std::hypot(ex, ey));
  }
  if (best <= 0.0) return 0.0;  // an outline vertex inside the body
  const double cu[4] = {b.x0, b.x1, b.x1, b.x0};
  const double cv[4] = {b.y0, b.y0, b.y1, b.y1};
  for (int c = 0; c < 4; ++c) {
    bool inside = false;
    for (size_t i = 0; i < n; ++i) {
      const size_t j = i + 1 < n ? i + 1 : 0;
      const double du = u[j] - u[i], dv = v[j] - v[i], l2 = du * du + dv * dv;
      const double t = l2 > 1e-12 ? std::clamp(((cu[c] - u[i]) * du + (cv[c] - v[i]) * dv) / l2, 0.0, 1.0) : 0.0;
      best = std::min(best, std::hypot(cu[c] - u[i] - t * du, cv[c] - v[i] - t * dv));
      if ((v[i] > cv[c]) != (v[j] > cv[c]) && cu[c] < u[i] + (cv[c] - v[i]) * du / dv) inside = !inside;
    }
    if (inside) return 0.0;  // a body corner inside the outline
  }
  if (best < 1.0) {
    // an outline edge through the body with no vertex of either inside the other
    for (size_t i = 0; i < n; ++i) {
      const size_t j = i + 1 < n ? i + 1 : 0;
      double t0 = 0.0, t1 = 1.0;
      const double du = u[j] - u[i], dv = v[j] - v[i];
      const double p[4] = {-du, du, -dv, dv};
      const double q[4] = {u[i] - b.x0, b.x1 - u[i], v[i] - b.y0, b.y1 - v[i]};
      bool hit = true;
      for (int k = 0; k < 4 && hit; ++k) {
        if (std::abs(p[k]) < 1e-12) {
          hit = q[k] >= 0.0;
        } else {
          const double t = q[k] / p[k];
          if (p[k] < 0.0) {
            t0 = std::max(t0, t);
          } else {
            t1 = std::min(t1, t);
          }
          hit = t0 <= t1;
        }
      }
      if (hit) return 0.0;
    }
  }
  return best;
}

// the lane centre line a plan follows, as plain arrays
struct HbRef
{
  std::vector<double> x, y, sn, cs;
  const std::vector<double> * arc{nullptr};
  double s_origin{0.0};
  size_t size() const { return x.size(); }
  double ds(const size_t i) const { return (*arc)[i] - s_origin; }
};
HbRef hbRefOf(
  const std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> & ref,
  const std::vector<double> & arc, const double s_origin)
{
  HbRef g;
  const size_t n = std::min(ref.size(), arc.size());
  g.x.resize(n);
  g.y.resize(n);
  g.sn.resize(n);
  g.cs.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const auto & p = ref[i].point.pose;
    const double yaw = tf2::getYaw(p.orientation);
    g.x[i] = p.position.x;
    g.y[i] = p.position.y;
    g.sn[i] = std::sin(yaw);
    g.cs[i] = std::cos(yaw);
  }
  g.arc = &arc;
  g.s_origin = s_origin;
  return g;
}

// (s from the origin, offset) of a point on the centre line, on the segment motion_utils::findNearestSegmentIndex would take
// among the points [i0, i1]
void hbProject(
  const HbRef & g, const size_t i0, const size_t i1, const double px, const double py, double & s, double & lat,
  size_t & nearest)
{
  double d2 = HB_BIG;
  nearest = i0;
  for (size_t i = i0; i <= i1; ++i) {
    const double d = (g.x[i] - px) * (g.x[i] - px) + (g.y[i] - py) * (g.y[i] - py);
    if (d < d2) {
      d2 = d;
      nearest = i;
    }
  }
  size_t seg = nearest;
  if (nearest + 1 >= g.size()) {
    seg = g.size() - 2;
  } else if (nearest > 0) {
    const double dx = g.x[nearest + 1] - g.x[nearest], dy = g.y[nearest + 1] - g.y[nearest];
    if ((px - g.x[nearest]) * dx + (py - g.y[nearest]) * dy <= 0.0) seg = nearest - 1;
  }
  const double dx = g.x[seg + 1] - g.x[seg], dy = g.y[seg + 1] - g.y[seg];
  const double len = std::max(std::hypot(dx, dy), 1e-9);
  s = g.ds(seg) + ((px - g.x[seg]) * dx + (py - g.y[seg]) * dy) / len;
  lat = (dx * (py - g.y[seg]) - dy * (px - g.x[seg])) / len;
}

// (fb5: no copy of the object list) the objects the hold looks at: of the checked classes, standing (any_speed: every one)
template <class Fn>
void hbForEachObject(
  const PlannerData & pd, const StartPlannerParameters & params, const bool any_speed, Fn && fn)
{
  if (!pd.dynamic_object) return;
  for (const auto & obj : pd.dynamic_object->objects) {
    if (!any_speed) {
      const auto & tw = obj.kinematics.initial_twist_with_covariance.twist.linear;
      if (!(std::hypot(tw.x, tw.y) < params.th_moving_object_velocity)) continue;
    }
    if (!utils::path_safety_checker::isTargetObjectType(obj, params.object_types_to_check_for_path_generation)) {
      continue;
    }
    fn(obj);
  }
}

// the objects near the lane ahead of ds_from, in a lanelet or not (outlines as published)
std::vector<HbObject> hbCollect(
  const HbRef & g, const double ds_from, const geometry_msgs::msg::Point & robot, const PlannerData & pd,
  const StartPlannerParameters & params, const double horizon, const bool any_speed = false)
{
  std::vector<HbObject> objs;
  if (g.size() < 2) return objs;
  // the stretch of the centre line that matters
  size_t i0 = 0, i1 = g.size() - 1;
  for (size_t i = 0; i < g.size(); ++i) {
    if (g.ds(i) < ds_from - 20.0) i0 = i;
    if (g.ds(i) > ds_from + horizon + 20.0) {
      i1 = i;
      break;
    }
  }
  hbForEachObject(pd, params, any_speed, [&](const auto & obj) {
    const auto & c = obj.kinematics.initial_pose_with_covariance.pose.position;
    if (std::hypot(c.x - robot.x, c.y - robot.y) > horizon + 15.0) return;
    // the centre first: most objects are far to the side
    double sc = 0.0, latc = 0.0;
    size_t jc = 0;
    hbProject(g, i0, i1, c.x, c.y, sc, latc, jc);
    using autoware_perception_msgs::msg::Shape;
    double r_pre = 0.0;
    if (obj.shape.type == Shape::BOUNDING_BOX) {
      r_pre = 0.5 * std::hypot(obj.shape.dimensions.x, obj.shape.dimensions.y);
    } else if (obj.shape.type == Shape::CYLINDER) {
      r_pre = 0.5 * obj.shape.dimensions.x;
    } else {
      for (const auto & p : obj.shape.footprint.points) r_pre = std::max<double>(r_pre, std::hypot(p.x, p.y));
    }
    if (std::abs(latc) - r_pre >= 8.0) return;
    if (sc + 2.0 * r_pre + 1.0 < ds_from || sc - 2.0 * r_pre - 1.0 > ds_from + horizon) return;
    const auto poly = autoware_utils::to_polygon2d(obj);
    if (poly.outer().size() < 3) return;
    HbObject o;
    o.cx = c.x;
    o.cy = c.y;
    o.s_near = HB_BIG;
    o.s_far = -HB_BIG;
    const size_t w = static_cast<size_t>(std::ceil(r_pre)) + 4;
    const size_t j0 = std::max(i0, jc > w ? jc - w : 0), j1 = std::min(i1, jc + w);
    double lat_min = HB_BIG;
    for (const auto & v : poly.outer()) {
      o.xs.push_back(v.x());
      o.ys.push_back(v.y());
      o.r = std::max(o.r, std::hypot(v.x() - c.x, v.y() - c.y));
      double s = 0.0, lat = 0.0;
      size_t j = 0;
      hbProject(g, j0, j1, v.x(), v.y(), s, lat, j);
      o.s_near = std::min(o.s_near, s);
      o.s_far = std::max(o.s_far, s);
      lat_min = std::min(lat_min, std::abs(lat));
    }
    if (o.s_far < ds_from || o.s_near > ds_from + horizon || !(lat_min < 8.0)) return;
    char name[8];
    std::snprintf(name, sizeof(name), "%02x%02x", obj.object_id.uuid[0], obj.object_id.uuid[1]);
    o.name = name;
    objs.push_back(std::move(o));
  });
  return objs;
}

// the smallest distance [m] between the robot's body along a path and each object's outline, up to cap. The path is
// pose(i, x, y, yaw) -> false past its end; from index i_start over max_len m of path, a body every <= 0.5 m
template <class PoseFn>
std::vector<double> hbClearanceWalk(
  PoseFn && pose, const size_t i_start, const double max_len, const std::vector<HbObject> & objs, const HbBody & body,
  const double cap)
{
  std::vector<double> c(objs.size(), cap);
  if (objs.empty()) return c;
  const auto eval = [&](const double x, const double y, const double yaw) {
    double cs = 0.0, sn = 0.0;
    bool have = false;
    for (size_t k = 0; k < objs.size(); ++k) {
      const auto & o = objs[k];
      // (two lower bounds first: most pairs are far apart; the second is the body's rectangle to the outline's circle)
      const double dx = o.cx - x, dy = o.cy - y;
      if (std::hypot(dx, dy) - o.r - body.r >= c[k]) continue;
      if (!have) {
        cs = std::cos(yaw);
        sn = std::sin(yaw);
        have = true;
      }
      const double u = dx * cs + dy * sn, v = -dx * sn + dy * cs;
      const double ex = std::max({body.x0 - u, 0.0, u - body.x1});
      const double ey = std::max({body.y0 - v, 0.0, v - body.y1});
      if (std::hypot(ex, ey) - o.r >= c[k]) continue;
      c[k] = std::min(c[k], hbDist(body, x, y, cs, sn, o));
    }
  };
  double x0 = 0.0, y0 = 0.0, yaw0 = 0.0, x1 = 0.0, y1 = 0.0, yaw1 = 0.0;
  if (!pose(i_start, x0, y0, yaw0)) return c;
  double len = 0.0;
  for (size_t i = i_start;; ++i) {
    eval(x0, y0, yaw0);
    if (!pose(i + 1, x1, y1, yaw1)) break;
    const double seg = std::hypot(x1 - x0, y1 - y0);
    if (seg > 0.6) {
      const int n = static_cast<int>(std::ceil(seg / 0.5));
      const double dyaw = autoware_utils::normalize_radian(yaw1 - yaw0);
      for (int j = 1; j < n; ++j) {
        const double t = static_cast<double>(j) / n;
        eval(x0 + t * (x1 - x0), y0 + t * (y1 - y0), yaw0 + t * dyaw);
      }
    }
    len += seg;
    if (len > max_len) break;
    x0 = x1;
    y0 = y1;
    yaw0 = yaw1;
  }
  return c;
}

// ... along a path's own points, from the point nearest `from`
std::vector<double> hbClearance(
  const std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId> & pts,
  const geometry_msgs::msg::Point & from, const double max_len, const std::vector<HbObject> & objs,
  const HbBody & body, const double cap)
{
  if (pts.size() < 2 || objs.empty()) return std::vector<double>(objs.size(), cap);
  return hbClearanceWalk(
    [&pts](const size_t i, double & x, double & y, double & yaw) {
      if (i >= pts.size()) return false;
      const auto & p = pts[i].point.pose;
      x = p.position.x;
      y = p.position.y;
      yaw = tf2::getYaw(p.orientation);
      return true;
    },
    findNearestIndex(pts, from), max_len, objs, body, cap);
}

// ... along the centre line at lateral offset lat_of(distance from the origin) (the path hbBuild would make, without making
// it: points from 3 m behind the origin, headings from point to point), from the point nearest `from`, which lies about
// ds_hint from the origin
template <class LatFn>
std::vector<double> hbClearanceLat(
  const HbRef & g, LatFn && lat_of, const double ds_hint, const geometry_msgs::msg::Point & from,
  const double max_len, const std::vector<HbObject> & objs, const HbBody & body, const double cap)
{
  if (g.size() < 2 || objs.empty()) return std::vector<double>(objs.size(), cap);
  size_t first = 0;
  while (first + 1 < g.size() && g.ds(first) < -3.0) ++first;
  const auto point = [&](const size_t i, double & x, double & y) {
    const double lat = lat_of(g.ds(i));
    x = g.x[i] - g.sn[i] * lat;
    y = g.y[i] + g.cs[i] * lat;
  };
  // the nearest point to `from` (it is about ds_hint from the origin)
  size_t start = first;
  double d2 = HB_BIG;
  for (size_t i = first; i < g.size() && g.ds(i) < ds_hint + 5.0; ++i) {
    if (g.ds(i) < ds_hint - 5.0) continue;
    double x = 0.0, y = 0.0;
    point(i, x, y);
    const double d = (x - from.x) * (x - from.x) + (y - from.y) * (y - from.y);
    if (d < d2) {
      d2 = d;
      start = i;
    }
  }
  // (one point of look-ahead kept: each heading is the direction to the next point, the last one its predecessor's)
  size_t have_i = g.size();
  double hx = 0.0, hy = 0.0;
  const auto pose = [&](const size_t i, double & x, double & y, double & yaw) {
    if (i >= g.size()) return false;
    if (i == have_i) {
      x = hx;
      y = hy;
    } else {
      point(i, x, y);
    }
    if (i + 1 < g.size()) {
      point(i + 1, hx, hy);
      have_i = i + 1;
      yaw = std::atan2(hy - y, hx - x);
    } else if (i > first) {
      double px = 0.0, py = 0.0;
      point(i - 1, px, py);
      yaw = std::atan2(y - py, x - px);
    } else {
      yaw = 0.0;
    }
    return true;
  };
  return hbClearanceWalk(pose, start, max_len, objs, body, cap);
}

// the lateral offset [m, + left] of a "hold, then join" plan at ds metres from its origin; hold_only = the hold line for good
double hbLat(const NeroHoldPlan & p, const double ds, const bool hold_only = false)
{
  if (ds < 0.0) return p.d0 + p.tan0 * ds;
  if (ds < p.Ls) return p.dh + SettleQuintic(p.a, p.b).e(ds / p.Ls);
  if (hold_only || ds < p.H) return p.dh;
  if (ds < p.H + p.Dv) return p.dh * JoinQuintic(0.0, p.q).n((ds - p.H) / p.Dv);
  return 0.0;
}

// the path of a plan: the centre line's points at the plan's lateral offset, from 3 m behind the origin (as the join)
PathWithLaneId hbBuild(const NeroHoldPlan & plan, std::vector<double> * ds_out)
{
  const auto & ref_path = *plan.ref;
  const auto & arc = *plan.arc;
  PathWithLaneId path;
  path.header = ref_path.header;
  path.left_bound = ref_path.left_bound;
  path.right_bound = ref_path.right_bound;
  for (size_t i = 0; i < ref_path.points.size() && i < arc.size(); ++i) {
    const double ds = arc[i] - plan.s_ego;
    if (ds < -3.0) continue;
    const double lat = hbLat(plan, ds);
    auto pt = ref_path.points[i];
    const double yaw = tf2::getYaw(pt.point.pose.orientation);
    pt.point.pose.position.x -= std::sin(yaw) * lat;
    pt.point.pose.position.y += std::cos(yaw) * lat;
    path.points.push_back(pt);
    if (ds_out) ds_out->push_back(ds);
  }
  if (path.points.size() >= 2) autoware::motion_utils::insertOrientation(path.points, true);
  return path;
}

// the row: from the hold length H [m from the origin], every object on the join side (the centre line passes it closer
// than the hold line does) that the join of length D would reach is held past as well: closer than clear_m to the centre
// line's body within HB_GAP of the join's end, or up to clear_m + HB_SOFT while the join runs beside it. An extension beyond
// max_hold is not made. held[] marks them; returns the new H
double hbRow(
  const std::vector<HbObject> & objs, const std::vector<double> & c_centre, const std::vector<double> & c_hold,
  const double clear_m, const double max_hold, const double D, const double front, const double rear,
  std::vector<char> & held, double H)
{
  for (bool grown = true; grown;) {
    grown = false;
    for (size_t o = 0; o < objs.size(); ++o) {
      if (held[o] || !(c_centre[o] < c_hold[o] - HB_GAIN)) continue;
      const bool strict = c_centre[o] < clear_m;
      if (!strict && !(c_centre[o] < clear_m + HB_SOFT)) continue;
      if (objs[o].s_near - front >= H + D + (strict ? HB_GAP : 0.0)) continue;
      const double h = objs[o].s_far + rear + HB_BUF;
      if (h > H && h > max_hold) continue;
      held[o] = 1;
      grown = true;
      H = std::max(H, h);
    }
  }
  return H;
}

// a lanelet's area for point tests (fb5: lanelet::geometry::inside builds the lanelet's polygon at every call): the outline
// along its longer axis (u), its edges in runs of 8 with their u range
struct HbLanePoly
{
  std::vector<double> u, v;
  struct Run
  {
    double u0, u1;
    size_t i0, i1;
  };
  std::vector<Run> runs;
  double x0{HB_BIG}, x1{-HB_BIG}, y0{HB_BIG}, y1{-HB_BIG};
  bool swap{false};
  std::vector<lanelet::Id> side;  // its same-direction neighbours (left, right)

  explicit HbLanePoly(const lanelet::ConstLanelet & ll)
  {
    std::vector<double> xs, ys;
    for (const auto & p : ll.leftBound2d()) {
      xs.push_back(p.x());
      ys.push_back(p.y());
    }
    const auto right = ll.rightBound2d();
    for (size_t i = right.size(); i > 0; --i) {
      xs.push_back(right[i - 1].x());
      ys.push_back(right[i - 1].y());
    }
    for (size_t i = 0; i < xs.size(); ++i) {
      x0 = std::min(x0, xs[i]);
      x1 = std::max(x1, xs[i]);
      y0 = std::min(y0, ys[i]);
      y1 = std::max(y1, ys[i]);
    }
    swap = (y1 - y0) > (x1 - x0);
    u = swap ? ys : xs;
    v = swap ? xs : ys;
    const size_t n = u.size();
    for (size_t i = 0; i < n; i += 8) {
      Run r{HB_BIG, -HB_BIG, i, std::min(i + 8, n)};
      for (size_t k = r.i0; k < r.i1; ++k) {
        const size_t j = k + 1 < n ? k + 1 : 0;
        r.u0 = std::min({r.u0, u[k], u[j]});
        r.u1 = std::max({r.u1, u[k], u[j]});
      }
      runs.push_back(r);
    }
  }
  bool contains(const double x, const double y) const
  {
    if (x < x0 || x > x1 || y < y0 || y > y1) return false;
    const double pu = swap ? y : x, pv = swap ? x : y;
    const size_t n = u.size();
    bool inside = false;
    for (const auto & r : runs) {
      if (pu < r.u0 || pu > r.u1) continue;
      for (size_t k = r.i0; k < r.i1; ++k) {
        const size_t j = k + 1 < n ? k + 1 : 0;
        if ((u[k] > pu) != (u[j] > pu) && pv < v[k] + (pu - u[k]) * (v[j] - v[k]) / (u[j] - u[k])) inside = !inside;
      }
    }
    return inside;
  }
};

// the candidate from a built "hold, then join" path: speed as the plain join, the end pose on the centre line
bool hbFinish(
  const std::shared_ptr<const NeroHoldPlan> & plan, PathWithLaneId vp, const std::vector<double> & ds_of,
  const Pose & start_pose, PullOutPath & c)
{
  if (vp.points.size() < 2 || !plan->ref) return false;
  const auto end_pose = autoware::motion_utils::calcLongitudinalOffsetPose(
    plan->ref->points, size_t{0}, plan->s_ego + plan->H + plan->Dv);
  if (!end_pose) return false;
  const double v = plan->road_velocity;
  const double lon_acc = std::clamp(v * v / (2.0 * plan->Dv), 0.0, 1.0);
  const double terminal_velocity = std::min<double>(v, std::sqrt(2.0 * lon_acc * (plan->H + plan->Dv)));
  const size_t pull_out_end_idx = findNearestIndex(vp.points, end_pose->position);
  for (size_t i = 0; i < vp.points.size() && i < pull_out_end_idx; ++i) {
    auto & pv = vp.points[i].point.longitudinal_velocity_mps;
    pv = std::min(pv, static_cast<float>(terminal_velocity));
  }
  if (plan->terminal_is_goal) vp.points.back().point.longitudinal_velocity_mps = 0.0;
  c.start_pose = start_pose;
  c.end_pose = *end_pose;
  c.nero_join_start_pose.reset();
  for (size_t i = 0; i < vp.points.size() && i < ds_of.size(); ++i) {
    if (ds_of[i] >= plan->H) {
      c.nero_join_start_pose = vp.points[i].point.pose;
      break;
    }
  }
  c.nero_hold_plan = plan;
  c.partial_paths.clear();
  c.partial_paths.push_back(std::move(vp));
  c.pairs_terminal_velocity_and_accel.clear();
  c.pairs_terminal_velocity_and_accel.push_back(std::make_pair(terminal_velocity, lon_acc));
  return true;
}
}  // namespace

// fb5: the lanelets' areas, made once per lanelet (the map does not change under a planner)
struct NeroLaneCache
{
  const void * map{nullptr};
  std::unordered_map<lanelet::Id, HbLanePoly> polys;
};

// fb5: what one planning knows about holding beside the standing objects; the "hold, then join" candidates are worked out
// only when ShiftPullOut::plan() comes to them (the first one is nearly always taken)
struct NeroHoldCtx
{
  // (the planning it belongs to)
  builtin_interfaces::msg::Time stamp;
  double jx{0.0}, jy{0.0}, jyaw{0.0};
  std::vector<double> Ds;

  std::shared_ptr<const PathWithLaneId> ref;
  std::shared_ptr<const std::vector<double>> arc;
  HbRef g;
  double s_ego{0.0}, d0{0.0}, th0{0.0}, tan0{0.0};
  Pose jp, start_pose;
  double road_velocity{0.0};
  bool terminal_is_goal{false};
  double kappa_max{0.18}, d_max{30.0};
  double rear{0.0}, front{0.0};
  HbBody body;
  double floor_m{0.1}, cap{4.5}, horizon{0.0};
  std::vector<HbObject> objs;
  std::vector<double> c_hold0, c_centre;
  HoldSettle st0;
  double kappa_s{0.09}, sgn{1.0}, out_room{0.0};
  std::string head;  // the log line's start
  struct Cand
  {
    bool resolved{false};
    bool toward{false};
    std::vector<double> cJ;
    std::vector<char> trig, held;
    double C_trig{HB_BIG};
    double H_row{0.0};
    double move_max{0.0};
    std::string text;         // "[D ...: toward ..."
    std::string result[2];    // per hold line (moved out, the robot's own offset)
    bool done[2]{false, false};
  };
  std::vector<Cand> cand;
  double nearest_join{HB_BIG};
};

namespace
{
}  // namespace

ShiftPullOut::ShiftPullOut(
  rclcpp::Node & node, const StartPlannerParameters & parameters,
  std::shared_ptr<autoware_utils::TimeKeeper> time_keeper)
: PullOutPlannerBase{node, parameters, time_keeper}
{
  autoware::lane_departure_checker::Param lane_departure_checker_params;
  lane_departure_checker_params.footprint_extra_margin =
    parameters.lane_departure_check_expansion_margin;
  lane_departure_checker_ =
    std::make_shared<autoware::lane_departure_checker::LaneDepartureChecker>(
      lane_departure_checker_params, vehicle_info_, time_keeper_);
}

std::optional<PullOutPath> ShiftPullOut::plan(
  const Pose & start_pose, const Pose & goal_pose,
  const std::shared_ptr<const PlannerData> & planner_data, PlannerDebugData & planner_debug_data)
{
  const auto & route_handler = planner_data->route_handler;
  const auto & common_parameters = planner_data->parameters;

  const double backward_path_length =
    planner_data->parameters.backward_path_length + parameters_.max_back_distance;
  const auto road_lanes = utils::getExtendedCurrentLanes(
    planner_data, backward_path_length, std::numeric_limits<double>::max(),
    /*forward_only_in_route*/ true);
  // joinoff: the robot's own pose for NERO_SP_HEADING_JOIN when this start candidate is where the robot stands
  nero_ego_pose_.reset();
  if (headingJoinCfg().on && planner_data->self_odometry) {
    const auto & ego = planner_data->self_odometry->pose.pose;
    if (calc_distance2d(ego, start_pose) < 0.5) nero_ego_pose_ = ego;
  }
  // joinoff S13: NERO_BPP_OFFROUTE_START - a route start off every route lanelet
  nero_offlane_ = start_planner_utils::neroIsOffLaneStart(planner_data);
  if (nero_offlane_) {
    const auto & ocfg = start_planner_utils::neroOffRouteStartCfg();
    std::string why;
    if (!ocfg.join) {
      why = "off every lanelet: the join is switched off";
    } else if (!headingJoinCfg().on) {
      why = "off every lanelet: the join from the robot's pose needs NERO_SP_HEADING_JOIN";
    } else if (!nero_ego_pose_) {
      why = "off every lanelet: no backward start";
    } else if (road_lanes.empty()) {
      why = "off every lanelet: no route lanelet";
    } else {
      lanelet::ConstLanelet ll;
      lanelet::utils::query::getClosestLanelet(road_lanes, *nero_ego_pose_, &ll);
      const double dist = boost::geometry::distance(
        lanelet::BasicPoint2d(nero_ego_pose_->position.x, nero_ego_pose_->position.y),
        ll.polygon2d().basicPolygon());
      if (dist > ocfg.max_m) {
        std::ostringstream o;
        o << std::fixed << std::setprecision(2) << "off every lanelet: " << dist << " m from lanelet " << ll.id()
          << " > " << ocfg.max_m << " m";
        why = o.str();
      }
    }
    if (!why.empty()) {
      planner_debug_data.conditions_evaluation.emplace_back(why);
      return std::nullopt;
    }
  }
  // find candidate paths
  nero_hold_slots_.clear();
  nero_pd_ = planner_data;  // joinrest: NERO_SP_HOLD_BESIDE reads the standing objects
  auto pull_out_paths =
    calcPullOutPaths(*route_handler, road_lanes, start_pose, goal_pose, common_parameters);
  nero_pd_.reset();
  if (pull_out_paths.empty()) {
    planner_debug_data.conditions_evaluation.emplace_back("no path found");
    return std::nullopt;
  }

  const auto lanelet_map_ptr = planner_data->route_handler->getLaneletMapPtr();

  std::vector<lanelet::Id> fused_id_start_to_end{};
  std::optional<autoware_utils::Polygon2d> fused_polygon_start_to_end = std::nullopt;

  std::vector<lanelet::Id> fused_id_crop_points{};
  std::optional<autoware_utils::Polygon2d> fused_polygon_crop_points = std::nullopt;
  // get safe path
  size_t nero_candidate_idx = 0;
  for (auto & pull_out_path : pull_out_paths) {
    autoware_utils::ScopedTimeTrack st("get safe path", *time_keeper_);
    // joinrest: NERO_SP_HOLD_BESIDE - a "hold, then join" candidate: always lane-departure checked (no override: it may hold
    // for tens of metres), and already checked against every standing object over its whole length (neroHoldBeside)
    const size_t nero_ci = nero_candidate_idx++;
    const bool nero_hold = nero_ci < nero_hold_slots_.size() && nero_hold_slots_[nero_ci].kind != 0;
    if (nero_hold_only_ && !nero_hold) {
      planner_debug_data.conditions_evaluation.emplace_back("standing object ahead within the start margin");
      continue;
    }
    // (fb5: a "hold, then join" place is worked out here, when the search comes to it; none = the next candidate)
    std::string nero_hold_note;
    if (nero_hold) {
      const auto & slot = nero_hold_slots_[nero_ci];
      if (
        slot.plain_idx >= pull_out_paths.size() || pull_out_paths[slot.plain_idx].partial_paths.empty() ||
        neroResolveHold(
          slot, pull_out_paths[slot.plain_idx].partial_paths.front(), pull_out_path, planner_data,
          nero_hold_note) != 1) {
        continue;
      }
    }

    // shift path is not separate but only one.
    auto & shift_path = pull_out_path.partial_paths.front();
    // check lane_departure with path between pull_out_start to pull_out_end
    PathWithLaneId path_shift_start_to_end{};
    {
      const size_t pull_out_start_idx = findNearestIndex(shift_path.points, start_pose.position);
      const size_t pull_out_end_idx =
        findNearestIndex(shift_path.points, pull_out_path.end_pose.position);

      path_shift_start_to_end.points.insert(
        path_shift_start_to_end.points.begin(), shift_path.points.begin() + pull_out_start_idx,
        shift_path.points.begin() + pull_out_end_idx + 1);
    }

    if (nero_offlane_) {
      // NERO_BPP_OFFROUTE_START: the start is out of every lanelet by definition (no lane-departure check, no crop: the path
      // starts at the robot); lawful when the body crosses no other road lanelet and no mapped barrier line and is clear of
      // every standing object
      shift_path.header = planner_data->route_handler->getRouteHeader();
      if (const auto blocked = neroOffLaneBlocked(pull_out_path, road_lanes, planner_data)) {
        planner_debug_data.conditions_evaluation.emplace_back(*blocked);
        continue;
      }
      planner_debug_data.conditions_evaluation.emplace_back("success");
      return pull_out_path;
    }

    // if lane departure check override is true, and if the initial pose is not fully within a lane,
    // cancel lane departure check
    const bool is_lane_departure_check_required = std::invoke([&]() -> bool {
      if (nero_hold) return true;
      if (!parameters_.allow_check_shift_path_lane_departure_override && !neroDepartureOverride())
        return parameters_.check_shift_path_lane_departure;

      PathWithLaneId path_with_only_first_pose{};
      path_with_only_first_pose.points.push_back(path_shift_start_to_end.points.front());
      return !lane_departure_checker_->checkPathWillLeaveLane(
        lanelet_map_ptr, path_with_only_first_pose);
    });

    // check lane departure
    // The method for lane departure checking verifies if the footprint of each point on the path
    // is contained within a lanelet using `boost::geometry::within`, which incurs a high
    // computational cost.

    if (
      is_lane_departure_check_required && lane_departure_checker_->checkPathWillLeaveLane(
                                            lanelet_map_ptr, path_shift_start_to_end,
                                            fused_id_start_to_end, fused_polygon_start_to_end)) {
      planner_debug_data.conditions_evaluation.emplace_back("lane departure");
      continue;
    }

    // crop backward path
    // removes points which are out of lanes up to the start pose.
    // this ensures that the backward_path stays within the drivable area when starting from a
    // narrow place.

    const size_t start_segment_idx =
      autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
        shift_path.points, start_pose, common_parameters.ego_nearest_dist_threshold,
        common_parameters.ego_nearest_yaw_threshold);

    auto cropped_path = lane_departure_checker_->cropPointsOutsideOfLanes(
      lanelet_map_ptr, shift_path, start_segment_idx, fused_id_crop_points,
      fused_polygon_crop_points);
    if (cropped_path.points.empty()) {
      planner_debug_data.conditions_evaluation.emplace_back("cropped path is empty");
      continue;
    }
    // joinrest t3: NERO_SP_JOIN_FROM_ROBOT - a robot whose own footprint is already outside the lanes (its body over the bound, e.g.
    // S14 REOFF 1.40 m / 33 deg) has its own point cropped with the points behind it; the join still starts AT the robot: its point is
    // put back when the crop removed only points at or behind it (the first kept point ahead of the robot, < 3 m)
    if (neroJoinFromRobot() && headingJoinCfg().on && nero_ego_pose_ && !nero_offlane_) {
      const auto & e = *nero_ego_pose_;
      const auto & f = cropped_path.points.front().point.pose;
      const double d_front = calc_distance2d(f, e);
      const double eyaw = tf2::getYaw(e.orientation);
      const double ahead =
        (f.position.x - e.position.x) * std::cos(eyaw) + (f.position.y - e.position.y) * std::sin(eyaw);
      const bool had_robot = std::any_of(shift_path.points.begin(), shift_path.points.end(), [&](const auto & p) {
        return calc_distance2d(p.point.pose, e) < 0.05;
      });
      if (had_robot && d_front >= 0.05 && d_front < 3.0 && ahead > 0.0) {
        auto pe = cropped_path.points.front();
        pe.point.pose = e;
        cropped_path.points.insert(cropped_path.points.begin(), pe);
      }
    }

    // check that the path is not cropped in excess and there is not excessive longitudinal
    // deviation between the first 2 points
    auto validate_cropped_path = [&](const auto & cropped_path) -> bool {
      if (cropped_path.points.size() < 2) return false;
      const double max_long_offset = parameters_.maximum_longitudinal_deviation;
      const size_t start_segment_idx_after_crop =
        autoware::motion_utils::findFirstNearestIndexWithSoftConstraints(
          cropped_path.points, start_pose);

      // if the start segment id after crop is not 0, then the cropping is not excessive
      if (start_segment_idx_after_crop != 0) return true;

      const auto long_offset_to_closest_point =
        autoware::motion_utils::calcLongitudinalOffsetToSegment(
          cropped_path.points, start_segment_idx_after_crop, start_pose.position);
      const auto long_offset_to_next_point =
        autoware::motion_utils::calcLongitudinalOffsetToSegment(
          cropped_path.points, start_segment_idx_after_crop + 1, start_pose.position);
      return std::abs(long_offset_to_closest_point - long_offset_to_next_point) < max_long_offset;
    };

    // joinrest: NERO_SP_JOIN_FROM_ROBOT - a heading join whose crop kept the robot's own point as its first point starts at the robot
    const bool nero_starts_at_robot =
      neroJoinFromRobot() && headingJoinCfg().on && nero_ego_pose_ && !cropped_path.points.empty() &&
      calc_distance2d(cropped_path.points.front().point.pose, *nero_ego_pose_) < 0.05 && cropped_path.points.size() >= 2;
    if (!nero_starts_at_robot && !validate_cropped_path(cropped_path)) {
      planner_debug_data.conditions_evaluation.emplace_back("cropped path is invalid");
      continue;
    }
    // joinoff h7: a heading join from the robot whose start was cropped away (footprints outside the lanes) so that the robot is no
    // longer on it (> 0.3 m or > 10 deg off its first segment, extended): rejected (the next candidate, else the soft zone's base)
    if (headingJoinCfg().on && nero_ego_pose_ && cropped_path.points.size() >= 2) {
      const auto & e = *nero_ego_pose_;
      const auto & p0 = cropped_path.points.at(0).point.pose.position;
      const auto & p1 = cropped_path.points.at(1).point.pose.position;
      const double dx = p1.x - p0.x, dy = p1.y - p0.y, len = std::hypot(dx, dy);
      if (len > 1e-6) {
        const double lat = (dx * (e.position.y - p0.y) - dy * (e.position.x - p0.x)) / len;
        const bool behind = (e.position.x - p0.x) * dx + (e.position.y - p0.y) * dy < 0.0;
        // lateral offset to the nearest segment, in place (no path copy)
        double off = std::abs(lat);
        if (!behind) {
          double best = std::numeric_limits<double>::max();
          const auto & pts = cropped_path.points;
          for (size_t i = 0; i + 1 < pts.size(); ++i) {
            const auto & a0 = pts[i].point.pose.position;
            const auto & a1 = pts[i + 1].point.pose.position;
            const double sx = a1.x - a0.x, sy = a1.y - a0.y, l2 = sx * sx + sy * sy;
            if (l2 < 1e-12) continue;
            const double t =
              std::clamp(((e.position.x - a0.x) * sx + (e.position.y - a0.y) * sy) / l2, 0.0, 1.0);
            const double d = std::hypot(e.position.x - a0.x - t * sx, e.position.y - a0.y - t * sy);
            if (d < best) best = d;
          }
          off = best;
        }
        // (lateral only: a join that curves at once may start a few degrees off the robot within its first metre)
        if (off > 0.3) {
          std::ostringstream c;
          c << std::fixed << std::setprecision(2) << "heading join cropped off the robot (" << off << " m)";
          planner_debug_data.conditions_evaluation.emplace_back(c.str());
          continue;
        }
      }
    }
    shift_path.points = cropped_path.points;
    shift_path.header = planner_data->route_handler->getRouteHeader();

    if (nero_hold) {
      planner_debug_data.conditions_evaluation.emplace_back("success (" + nero_hold_note + ")");
      return pull_out_path;
    }
    if (isPullOutPathCollided(
          pull_out_path, planner_data, parameters_.shift_collision_check_distance_from_end)) {
      planner_debug_data.conditions_evaluation.emplace_back("collision");
      continue;
    }

    planner_debug_data.conditions_evaluation.emplace_back("success");
    return pull_out_path;
  }

  return std::nullopt;
}

// joinrest: NERO_SP_HOLD_BESIDE - the body along a plan stays inside the centre line's lanelets and their same-direction
// neighbours between ds_from and ds_to [m from the plan's origin] (fb5: on the lanelets' cached areas, the body's corners)
bool ShiftPullOut::neroBodyInLanes(
  const NeroHoldPlan & plan, const double ds_from, const double ds_to, const RouteHandler & route_handler,
  double & where)
{
  const auto map = route_handler.getLaneletMapPtr();
  if (!nero_lane_cache_ || nero_lane_cache_->map != map.get()) {
    nero_lane_cache_ = std::make_shared<NeroLaneCache>();
    nero_lane_cache_->map = map.get();
  }
  auto & polys = nero_lane_cache_->polys;
  const auto poly_of = [&](const lanelet::Id id, const bool with_sides) -> const HbLanePoly * {
    auto it = polys.find(id);
    if (it == polys.end()) {
      if (!map->laneletLayer.exists(id)) return nullptr;
      it = polys.emplace(id, HbLanePoly(map->laneletLayer.get(id))).first;
      it->second.side.push_back(lanelet::InvalId);  // (= not looked up yet)
    }
    if (with_sides && it->second.side.size() == 1 && it->second.side[0] == lanelet::InvalId) {
      const lanelet::ConstLanelet ll = map->laneletLayer.get(id);
      std::vector<lanelet::Id> side;
      if (const auto l = route_handler.getLeftLanelet(ll, false, true)) side.push_back(l->id());
      if (const auto r = route_handler.getRightLanelet(ll, false, true)) side.push_back(r->id());
      it->second.side = side;
    }
    return &it->second;
  };
  const auto & ref = plan.ref->points;
  const auto & arc = *plan.arc;
  const size_t n = std::min(ref.size(), arc.size());
  std::vector<const HbLanePoly *> allowed;
  std::vector<lanelet::Id> seen;
  for (size_t i = 0; i < n; ++i) {
    const double ds = arc[i] - plan.s_ego;
    if (ds < -3.0 || ds < ds_from - 2.0 || ds > ds_to + 2.0) continue;
    for (const auto id : ref[i].lane_ids) {
      if (std::find(seen.begin(), seen.end(), id) != seen.end()) continue;
      seen.push_back(id);
      const HbLanePoly * own = poly_of(id, true);
      if (!own) continue;
      allowed.push_back(own);
      const std::vector<lanelet::Id> side = own->side;  // (a copy: poly_of may grow the map)
      for (const auto sid : side) {
        if (const HbLanePoly * sp = poly_of(sid, false)) allowed.push_back(sp);
      }
    }
  }
  const HbBody body = hbBodyOf(vehicle_footprint_);
  const auto point = [&](const size_t i, double & x, double & y) {
    const double lat = hbLat(plan, arc[i] - plan.s_ego);
    const double yaw = tf2::getYaw(ref[i].point.pose.orientation);
    x = ref[i].point.pose.position.x - std::sin(yaw) * lat;
    y = ref[i].point.pose.position.y + std::cos(yaw) * lat;
  };
  size_t first = 0;
  while (first + 1 < n && arc[first] - plan.s_ego < -3.0) ++first;
  for (size_t i = first; i < n; ++i) {
    const double ds = arc[i] - plan.s_ego;
    if (ds < ds_from) continue;
    if (ds > ds_to) break;
    double x = 0.0, y = 0.0, ax = 0.0, ay = 0.0, yaw = 0.0;
    point(i, x, y);
    if (i + 1 < n) {
      point(i + 1, ax, ay);
      yaw = std::atan2(ay - y, ax - x);
    } else if (i > first) {
      point(i - 1, ax, ay);
      yaw = std::atan2(y - ay, x - ax);
    }
    const double cs = std::cos(yaw), sn = std::sin(yaw);
    const double cu[4] = {body.x0, body.x1, body.x1, body.x0};
    const double cv[4] = {body.y0, body.y0, body.y1, body.y1};
    for (int c = 0; c < 4; ++c) {
      const double qx = x + cs * cu[c] - sn * cv[c], qy = y + sn * cu[c] + cs * cv[c];
      if (std::none_of(allowed.begin(), allowed.end(), [&](const HbLanePoly * p) { return p->contains(qx, qy); })) {
        where = ds;
        return false;
      }
    }
  }
  return true;
}

// joinrest: NERO_SP_HOLD_BESIDE (fb5) - what this planning knows about holding (the standing objects, how near the hold line
// and the centre line pass each), kept for the planning's other collision margins; two empty "hold, then join" places (moved
// out / the robot's own offset) are put before every join candidate and worked out by plan() when it comes to them
void ShiftPullOut::neroPrepareHold(
  std::vector<PullOutPath> & candidates, const std::vector<double> & cand_D, const PathWithLaneId & ref_path,
  const std::vector<double> & arc, const double s_ego, const double d0, const double th0, const Pose & jp,
  const Pose & start_pose, const double road_velocity, const bool terminal_is_goal, const double kappa_max,
  const double d_max, const lanelet::ConstLanelets & road_lanes)
{
  const auto & hb = start_planner_utils::neroHoldBesideCfg();
  const PlannerData & pd = *nero_pd_;
  builtin_interfaces::msg::Time stamp;
  if (pd.dynamic_object) stamp = pd.dynamic_object->header.stamp;
  const double jyaw = tf2::getYaw(jp.orientation);
  const bool reuse = nero_hold_ctx_ && nero_hold_ctx_->stamp == stamp && nero_hold_ctx_->jx == jp.position.x &&
                     nero_hold_ctx_->jy == jp.position.y && nero_hold_ctx_->jyaw == jyaw &&
                     nero_hold_ctx_->s_ego == s_ego && nero_hold_ctx_->Ds == cand_D;
  if (!reuse) {
    auto c = std::make_shared<NeroHoldCtx>();
    c->stamp = stamp;
    c->jx = jp.position.x;
    c->jy = jp.position.y;
    c->jyaw = jyaw;
    c->Ds = cand_D;
    c->arc = std::make_shared<const std::vector<double>>(arc);
    c->g = hbRefOf(ref_path.points, *c->arc, s_ego);
    c->s_ego = s_ego;
    c->d0 = d0;
    c->th0 = th0;
    c->tan0 = std::tan(th0);
    c->jp = jp;
    c->start_pose = start_pose;
    c->road_velocity = road_velocity;
    c->terminal_is_goal = terminal_is_goal;
    c->kappa_max = kappa_max;
    c->d_max = d_max;
    c->rear = -vehicle_info_.min_longitudinal_offset_m;
    c->front = vehicle_info_.max_longitudinal_offset_m;
    c->body = hbBodyOf(vehicle_footprint_);
    c->cap = hbCap(hb.clear_m);
    c->floor_m = parameters_.collision_check_margins.empty()
                   ? 0.1
                   : *std::min_element(
                       parameters_.collision_check_margins.begin(), parameters_.collision_check_margins.end());
    c->horizon = hb.max_hold_m + d_max + 12.0;
    c->kappa_s = std::min(kappa_max, 0.09);
    c->sgn = d0 >= 0.0 ? 1.0 : -1.0;
    std::ostringstream head;
    head << std::fixed << std::setprecision(2) << std::showpos << "[NERO_SP_HOLD_BESIDE] offset " << d0
         << std::noshowpos << " m, heading to the lane " << th0 * 180.0 / M_PI << " deg:";
    c->head = head.str();
    c->objs = hbCollect(c->g, -c->rear, jp.position, pd, parameters_, c->horizon + c->rear);
    std::string none;
    if (c->objs.empty()) {
      none = " no standing object near the lane ahead -> joins as without the switch";
    } else {
      c->st0 = makeSettle(d0, th0, 0.0, c->kappa_s);
      if (!c->st0.ok) none = " no lane-parallel hold from this heading -> joins as without the switch";
    }
    if (none.empty()) {
      c->ref = std::make_shared<const PathWithLaneId>(ref_path);
      NeroHoldPlan hold0;
      hold0.d0 = d0;
      hold0.tan0 = c->tan0;
      hold0.Ls = c->st0.Ls;
      hold0.a = c->st0.a;
      hold0.b = c->st0.b;
      hold0.dh = c->st0.dh;
      c->c_hold0 = hbClearanceLat(
        c->g, [&](const double ds) { return hbLat(hold0, ds, true); }, 0.0, jp.position, c->horizon, c->objs,
        c->body, c->cap);
      c->c_centre = hbClearance(ref_path.points, jp.position, c->horizon, c->objs, c->body, c->cap);
      // the room to move the hold line outward: inside the robot's own lane only
      lanelet::ConstLanelet ll;
      if (lanelet::utils::query::getClosestLanelet(road_lanes, jp, &ll)) {
        const lanelet::BasicPoint2d pt(jp.position.x, jp.position.y);
        if (lanelet::geometry::inside(ll, pt)) {
          const auto bound = d0 < 0.0 ? ll.rightBound2d() : ll.leftBound2d();
          c->out_room = lanelet::geometry::distance2d(bound, pt) - 0.5 * vehicle_info_.vehicle_width_m - 0.05 -
                        std::max(0.0, c->sgn * (c->st0.dh - d0));
        }
      }
      c->cand.resize(cand_D.size());
    } else {
      static std::string last_none;
      if (c->head + none != last_none) {
        last_none = c->head + none;
        std::fprintf(stderr, "%s\n", last_none.c_str());
      }
    }
    nero_hold_ctx_ = c;
  }
  if (nero_hold_ctx_->cand.size() != candidates.size()) return;
  std::vector<PullOutPath> with_holds;
  std::vector<NeroHoldSlot> slots;
  with_holds.reserve(3 * candidates.size());
  for (size_t k = 0; k < candidates.size(); ++k) {
    for (const int kind : {1, 2}) {
      PullOutPath place;
      place.partial_paths.emplace_back();
      place.start_pose = start_pose;
      with_holds.push_back(std::move(place));
      slots.push_back(NeroHoldSlot{kind, k, 3 * k + 2});
    }
    with_holds.push_back(std::move(candidates[k]));
    slots.push_back(NeroHoldSlot{});
  }
  candidates.swap(with_holds);
  nero_hold_slots_.swap(slots);
}

// one "hold, then join" place: 1 = pull_out_path is now that candidate (note = its words for the evaluation table),
// 0 = there is none (the join does not turn the robot toward a standing object, or the hold is not possible: logged)
int ShiftPullOut::neroResolveHold(
  const NeroHoldSlot & slot, const PathWithLaneId & plain, PullOutPath & pull_out_path,
  const std::shared_ptr<const PlannerData> & planner_data, std::string & note)
{
  if (!nero_hold_ctx_ || slot.k >= nero_hold_ctx_->cand.size() || slot.kind < 1 || slot.kind > 2) return 0;
  NeroHoldCtx & ctx = *nero_hold_ctx_;
  const auto & hb = start_planner_utils::neroHoldBesideCfg();
  const auto & objs = ctx.objs;
  auto & cd = ctx.cand[slot.k];
  const double D = ctx.Ds[slot.k];
  static std::string last_line;
  const auto say = [&](const std::string & tail) {
    const std::string line = ctx.head + cd.text + tail;
    if (line != last_line) {
      last_line = line;
      std::fprintf(stderr, "%s\n", line.c_str());
    }
  };
  if (!cd.resolved) {
    cd.resolved = true;
    // the join and the centre line after it, as far as the robot would be led toward something before static avoidance can
    // act on the lane-following path: max(join + 20 m, 30 m)
    const double look = std::max(D + 20.0, 30.0);
    cd.cJ = hbClearance(plain.points, ctx.jp.position, look, objs, ctx.body, ctx.cap);
    cd.trig.assign(objs.size(), 0);
    cd.held.assign(objs.size(), 0);
    double H = 0.0;
    for (size_t o = 0; o < objs.size(); ++o) {
      ctx.nearest_join = std::min(ctx.nearest_join, cd.cJ[o]);
      if (cd.cJ[o] < hb.clear_m && cd.cJ[o] < ctx.c_hold0[o] - HB_GAIN) {
        cd.trig[o] = cd.held[o] = 1;
        cd.C_trig = std::min(cd.C_trig, cd.cJ[o]);
        H = std::max(H, objs[o].s_far + ctx.rear + HB_BUF);
      }
    }
    std::ostringstream t;
    t << std::fixed << std::setprecision(2) << " [D " << D << ":";
    if (cd.C_trig == HB_BIG) {
      double nearest = HB_BIG;
      for (const double c : cd.cJ) nearest = std::min(nearest, c);
      t << " approaches nothing (" << objs.size() << " standing near the lane, nearest "
        << (nearest >= ctx.cap ? "> " : "") << std::min(nearest, ctx.cap) << " m): the join as without the switch]";
      cd.text = t.str();
      say("");
    } else {
      cd.toward = true;
      t << " toward";
      size_t shown = 0;
      for (size_t o = 0; o < objs.size(); ++o) {
        if (!cd.trig[o] || ++shown > 4) continue;
        t << " " << objs[o].name << " " << cd.cJ[o] << " (hold " << ctx.c_hold0[o] << ")";
      }
      cd.text = t.str();
      H = hbRow(
        objs, ctx.c_centre, ctx.c_hold0, hb.clear_m, hb.max_hold_m, D, ctx.front, ctx.rear, cd.held, H);
      // the hold line: moved outward, inside the own lane, when holding passes a held object closer than clear_m
      double c_held_min = HB_BIG;
      for (size_t o = 0; o < objs.size(); ++o) {
        if (cd.held[o]) c_held_min = std::min(c_held_min, ctx.c_hold0[o]);
      }
      cd.H_row = H;
      cd.move_max =
        std::clamp(hb.clear_m - c_held_min, 0.0, std::max(0.0, std::min(hb.out_m, ctx.out_room)));
      if (cd.move_max < 0.03) cd.move_max = 0.0;
    }
  }
  if (!cd.toward) return 0;
  const int li = slot.kind == 1 ? 0 : 1;  // moved out first (when there is room and need), then the robot's own offset
  if (li == 0 && cd.move_max <= 0.0) return 0;
  const double move = li == 0 ? cd.move_max : 0.0;
  const bool first_time = !cd.done[li];
  cd.done[li] = true;
  std::ostringstream why;
  why << std::fixed << std::setprecision(2);
  const auto fail = [&]() {
    if (first_time) say(std::string(" -> no hold") + (move > 0.0 ? " moved out" : "") + " (" + why.str() + ")]");
    return 0;
  };
  HoldSettle st = ctx.st0;
  if (move > 0.0) {
    st = makeSettle(ctx.d0, ctx.th0, ctx.sgn * move, ctx.kappa_s);
    if (!st.ok) {
      why << "no settle onto the moved line";
      return fail();
    }
  }
  const double Hv = std::max(cd.H_row, st.Ls);
  const double dh = st.dh;
  const double Dv = std::clamp(D * std::abs(dh) / std::max(std::abs(ctx.d0), 1e-3), 3.0, ctx.d_max);
  if (std::abs(dh) < 0.05) {
    why << "the hold line is the centre line";
    return fail();
  }
  if (Hv > hb.max_hold_m) {
    why << "hold " << Hv << " m > " << hb.max_hold_m << " m";
    return fail();
  }
  if (ctx.s_ego + Hv + Dv > ctx.arc->back() - 1.0) {
    why << "the path ends before the hold + join (" << Hv + Dv << " m)";
    return fail();
  }
  const JoinChoice jc = chooseJoin(dh, 0.0, Dv, ctx.kappa_max, 0.05);
  if (!jc.ok) {
    why << "no join from the hold line";
    return fail();
  }
  auto plan = std::make_shared<NeroHoldPlan>();
  plan->ref = ctx.ref;
  plan->arc = ctx.arc;
  plan->s_ego = ctx.s_ego;
  plan->d0 = ctx.d0;
  plan->tan0 = ctx.tan0;
  plan->Ls = st.Ls;
  plan->a = st.a;
  plan->b = st.b;
  plan->dh = dh;
  plan->H = Hv;
  plan->Dv = Dv;
  plan->q = jc.q;
  plan->road_velocity = ctx.road_velocity;
  plan->terminal_is_goal = ctx.terminal_is_goal;
  plan->join_worst = cd.C_trig;
  const auto cV = hbClearanceLat(
    ctx.g, [&](const double ds) { return hbLat(*plan, ds); }, 0.0, ctx.jp.position, Hv + Dv + 2.0, objs, ctx.body,
    ctx.cap);
  // 1. clearer than the join for what it is held past; no closer to anything else than the join / the centre line would
  //    come (or still clearer than the join's worst); clear of everything by the smallest collision margin
  double C_var = HB_BIG;
  for (size_t o = 0; o < objs.size(); ++o) {
    C_var = std::min(C_var, cV[o]);
    if (cd.trig[o] && cV[o] < cd.cJ[o] + HB_GAIN) {
      why << "holding is not clearer of " << objs[o].name << " (" << cV[o] << " vs " << cd.cJ[o] << " m)";
      return fail();
    }
    if (
      !(cV[o] >= hb.clear_m - 1e-6 || cV[o] >= std::min(ctx.c_centre[o], cd.cJ[o]) - 0.05 ||
        cV[o] >= cd.C_trig + HB_GAIN) ||
      cV[o] < ctx.floor_m) {
      why << "the hold runs " << cV[o] << " m from " << objs[o].name << " (join "
          << std::min(ctx.c_centre[o], cd.cJ[o]) << ")";
      return fail();
    }
  }
  // 2. the body stays inside the robot's lanes and their same-direction neighbours over the hold and the join
  double where = 0.0;
  if (!neroBodyInLanes(*plan, 0.0, Hv + Dv, *planner_data->route_handler, where)) {
    why << "the body leaves its lanes " << where << " m ahead";
    return fail();
  }
  // 3. the candidate
  std::vector<double> ds_of;
  PathWithLaneId vp = hbBuild(*plan, &ds_of);
  if (!hbFinish(plan, std::move(vp), ds_of, ctx.start_pose, pull_out_path)) {
    why << "no end pose on the centre line";
    return fail();
  }
  std::ostringstream n;
  n << std::fixed << std::setprecision(2) << "hold " << std::showpos << dh << std::noshowpos << " m for " << Hv
    << " m, then join " << Dv << " m";
  note = n.str();
  if (first_time) {
    std::ostringstream t;
    t << std::fixed << std::setprecision(2) << " -> HOLD at " << std::showpos << dh << std::noshowpos << " m";
    if (move > 0.0) t << " (moved out " << move << ")";
    t << " for " << Hv << " m past";
    size_t shown = 0, n_held = 0;
    for (size_t o = 0; o < objs.size(); ++o) {
      if (!cd.held[o]) continue;
      ++n_held;
      if (++shown <= 6) t << " " << objs[o].name;
    }
    if (n_held > 6) t << " (+" << n_held - 6 << ")";
    t << ", then join " << Dv << " m; nearest standing object " << (C_var >= ctx.cap ? "> " : "")
      << std::min(C_var, ctx.cap) << " m (join " << cd.C_trig << ")]";
    say(t.str());
  }
  return 1;
}

// joinrest: NERO_SP_HOLD_BESIDE - while the robot drives the hold of a "hold, then join" path: standing objects of the row that
// have come into view since it was planned (a tracker sees a parked row car by car) extend the hold, on the same line, until
// the rear is past them; the join and everything before the old hold end stay as they were. Nothing = no change.
// fb5: looked at only when an object has come or gone, every 2 m of travel and every 2 s (any_speed, asked while the
// dynamic-object check fails: at the first such cycle, when an object has come or gone, and twice a second).
std::optional<PullOutPath> ShiftPullOut::neroExtendHold(
  const PullOutPath & current, const std::shared_ptr<const PlannerData> & planner_data, const bool any_speed)
{
  const auto & hb = start_planner_utils::neroHoldBesideCfg();
  const auto plan = current.nero_hold_plan;
  if (!hb.on || !plan || !plan->ref || !plan->arc || current.partial_paths.empty()) return std::nullopt;
  if (!planner_data || !planner_data->self_odometry || !planner_data->dynamic_object) return std::nullopt;
  const auto & ref = plan->ref->points;
  if (ref.size() < 2) return std::nullopt;
  const Pose & ego = planner_data->self_odometry->pose.pose;
  const double rear = -vehicle_info_.min_longitudinal_offset_m;
  const double front = vehicle_info_.max_longitudinal_offset_m;
  {
    // which objects are there (their ids): a few microseconds a cycle
    const int gi = any_speed ? 1 : 0;
    const double reach = hb.max_hold_m + plan->Dv + 12.0 + 15.0 + rear;
    std::uint64_t sig = 0;
    hbForEachObject(*planner_data, parameters_, any_speed, [&](const auto & obj) {
      const auto & c = obj.kinematics.initial_pose_with_covariance.pose.position;
      if (std::hypot(c.x - ego.position.x, c.y - ego.position.y) > reach) return;
      std::uint64_t a = 0, b = 0;
      std::memcpy(&a, obj.object_id.uuid.data(), 8);
      std::memcpy(&b, obj.object_id.uuid.data() + 8, 8);
      sig += (a ^ (b * 0x9E3779B97F4A7C15ull)) * 0xD6E8FEB86659FD93ull + 1;
    });
    const auto now = std::chrono::steady_clock::now();
    const double since = std::chrono::duration<double>(now - nero_ext_time_[gi]).count();
    const double since_call = std::chrono::duration<double>(now - nero_ext_call_[gi]).count();
    nero_ext_call_[gi] = now;
    const double moved = std::hypot(ego.position.x - nero_ext_x_[gi], ego.position.y - nero_ext_y_[gi]);
    const bool look = nero_ext_plan_[gi] != plan.get() || sig != nero_ext_sig_[gi] ||
                      (any_speed ? (since_call > 0.3 || since >= 0.5) : (moved >= 2.0 || since >= 2.0));
    if (!look) return std::nullopt;
    nero_ext_plan_[gi] = plan.get();
    nero_ext_sig_[gi] = sig;
    nero_ext_x_[gi] = ego.position.x;
    nero_ext_y_[gi] = ego.position.y;
    nero_ext_time_[gi] = now;
  }
  const double ds_now = autoware::motion_utils::calcSignedArcLength(ref, size_t{0}, ego.position) - plan->s_ego;
  if (ds_now > plan->H - 1.0) return std::nullopt;  // the join begins: nothing to extend

  const HbRef g = hbRefOf(ref, *plan->arc, plan->s_ego);
  const HbBody body = hbBodyOf(vehicle_footprint_);
  const double cap = hbCap(hb.clear_m);
  const double horizon = std::max(hb.max_hold_m - ds_now, 0.0) + plan->Dv + 12.0;
  const std::vector<HbObject> objs =
    hbCollect(g, ds_now - rear, ego.position, *planner_data, parameters_, horizon + rear, any_speed);
  if (objs.empty()) return std::nullopt;
  const auto c_hold = hbClearanceLat(
    g, [&](const double ds) { return hbLat(*plan, ds, true); }, ds_now, ego.position, horizon, objs, body, cap);
  const auto c_centre = hbClearance(ref, ego.position, horizon, objs, body, cap);
  const auto & cur = current.partial_paths.front().points;
  const auto c_cur = hbClearance(cur, ego.position, plan->H - ds_now + plan->Dv + 2.0, objs, body, cap);
  // what the rest of the path turns the robot toward, and the row after it
  std::vector<char> held(objs.size(), 0);
  double H = plan->H;
  for (size_t o = 0; o < objs.size(); ++o) {
    if (!(c_cur[o] < hb.clear_m && c_cur[o] < c_hold[o] - HB_GAIN)) continue;
    const double h = objs[o].s_far + rear + HB_BUF;
    if (h > H && h > hb.max_hold_m) continue;
    held[o] = 1;
    H = std::max(H, h);
  }
  H = hbRow(objs, c_centre, c_hold, hb.clear_m, hb.max_hold_m, plan->Dv, front, rear, held, H);
  if (H < plan->H + 0.3) return std::nullopt;

  std::ostringstream why;
  why << std::fixed << std::setprecision(2);
  auto np = std::make_shared<NeroHoldPlan>(*plan);
  np->H = H;
  if (plan->s_ego + H + plan->Dv > plan->arc->back() - 1.0) why << "the path ends before the hold + join";
  if (why.str().empty()) {
    // no closer to anything than the path as it is would come (or clear by clear_m, or still clearer than the join's worst
    // at the stand), and clear of everything by the smallest collision margin
    const double rest = H - ds_now + plan->Dv + 2.0;
    const auto cN = hbClearanceLat(
      g, [&](const double ds) { return hbLat(*np, ds); }, ds_now, ego.position, rest, objs, body, cap);
    const auto cC = hbClearance(cur, ego.position, rest, objs, body, cap);
    const double floor_m = parameters_.collision_check_margins.empty()
                             ? 0.1
                             : *std::min_element(
                                 parameters_.collision_check_margins.begin(),
                                 parameters_.collision_check_margins.end());
    for (size_t o = 0; o < objs.size(); ++o) {
      if (
        cN[o] < floor_m ||
        !(cN[o] >= hb.clear_m - 1e-6 || cN[o] >= cC[o] - 0.05 || cN[o] >= plan->join_worst + HB_GAIN)) {
        why << "the longer hold runs " << cN[o] << " m from " << objs[o].name << " (now " << cC[o] << ")";
        break;
      }
    }
  }
  if (why.str().empty()) {
    double where = 0.0;
    if (!neroBodyInLanes(*np, plan->H - 1.0, H + plan->Dv, *planner_data->route_handler, where)) {
      why << "the body leaves its lanes " << where << " m from the stand";
    }
  }
  std::vector<double> ds_of;
  PathWithLaneId vp;
  if (why.str().empty()) {
    vp = hbBuild(*np, &ds_of);
    if (vp.points.size() < 2) why << "no path";
  }
  if (why.str().empty()) {
    PathWithLaneId section;
    for (size_t i = 0; i < vp.points.size() && i < ds_of.size(); ++i) {
      if (ds_of[i] >= plan->H - 2.0 && ds_of[i] <= H + plan->Dv) section.points.push_back(vp.points[i]);
    }
    if (
      section.points.size() >= 2 &&
      lane_departure_checker_->checkPathWillLeaveLane(planner_data->route_handler->getLaneletMapPtr(), section)) {
      why << "lane departure";
    }
  }
  std::optional<PullOutPath> next;
  if (why.str().empty()) {
    // the path begins where the path in use begins (its start was cropped to the lanes when it was planned)
    const size_t first = findNearestIndex(vp.points, cur.front().point.pose.position);
    if (first > 0 && first + 2 <= vp.points.size()) {
      vp.points.erase(vp.points.begin(), vp.points.begin() + first);
      ds_of.erase(ds_of.begin(), ds_of.begin() + first);
    }
    vp.header = current.partial_paths.front().header;
    PullOutPath c;
    if (hbFinish(np, std::move(vp), ds_of, current.start_pose, c)) {
      next = std::move(c);
    } else {
      why << "no end pose on the centre line";
    }
  }
  std::ostringstream log;
  log << std::fixed << std::setprecision(2) << "[NERO_SP_HOLD_BESIDE] " << ds_now << " m along the hold: ";
  std::string key;
  if (next) {
    log << "hold extended " << plan->H << " -> " << H << " m past";
    for (size_t o = 0, shown = 0; o < objs.size(); ++o) {
      if (held[o] && objs[o].s_far + rear + HB_BUF > plan->H && ++shown <= 6) log << " " << objs[o].name;
    }
    log << ", then join " << plan->Dv << " m";
    key = log.str();
  } else {
    log << "hold not extended " << plan->H << " -> " << H << " m (" << why.str() << ")";
    key = why.str().substr(0, 24);
  }
  nero_ext_text_ = log.str();
  if (!any_speed && key != nero_ext_logged_) {  // (any_speed: the module logs it with its check's verdict)
    nero_ext_logged_ = key;
    std::fprintf(stderr, "%s\n", log.str().c_str());
  }
  return next;
}

std::optional<std::string> ShiftPullOut::neroOffLaneBlocked(
  const PullOutPath & pull_out_path, const lanelet::ConstLanelets & road_lanes,
  const std::shared_ptr<const PlannerData> & planner_data) const
{
  // from the robot to the join's end on the centre line (stock checks up to shift_collision_check_distance_from_end before it)
  const auto section = start_planner_utils::extractCollisionCheckSection(pull_out_path, 0.0);
  if (!section || section->points.size() < 2) return std::string("off every lanelet: no join section");

  // 1. the body may leave what it stands in, never enter anything else: outside its own lanes (road_lanes) it may touch only
  //    the road lanelets the START pose already touches (a robot just over the line of the next lane), and it may cross no
  //    mapped barrier line other than its own lanes' bounds. Checked on the body's outline (points <= 0.2 m apart).
  const auto lanelet_map_ptr = planner_data->route_handler->getLaneletMapPtr();
  static const std::vector<std::string> barrier_types = {
    "road_border", "curbstone", "guard_rail", "fence", "wall", "jersey_barrier"};
  const auto in_own_lanes = [&road_lanes](const lanelet::BasicPoint2d & p) {
    return std::any_of(road_lanes.begin(), road_lanes.end(), [&p](const auto & l) {
      return lanelet::geometry::inside(l, p);
    });
  };
  const auto is_own_bound = [&road_lanes](const lanelet::Id id) {
    return std::any_of(road_lanes.begin(), road_lanes.end(), [id](const auto & l) {
      return l.leftBound().id() == id || l.rightBound().id() == id;
    });
  };
  std::vector<lanelet::Id> touched_at_start;
  bool first = true;
  for (const auto & pt : section->points) {
    const auto footprint =
      autoware_utils::transform_vector(vehicle_footprint_, autoware_utils::pose2transform(pt.point.pose));
    autoware_utils::Polygon2d body;
    lanelet::BoundingBox2d box;
    std::vector<lanelet::BasicPoint2d> outline;
    for (size_t k = 0; k < footprint.size(); ++k) {
      const auto & a = footprint[k];
      const auto & b = footprint[(k + 1) % footprint.size()];
      body.outer().emplace_back(a.x(), a.y());
      box.extend(lanelet::BasicPoint2d(a.x(), a.y()));
      const double len = std::hypot(b.x() - a.x(), b.y() - a.y());
      const int n = std::max(1, static_cast<int>(std::ceil(len / 0.2)));
      for (int j = 0; j < n; ++j) {
        const double t = static_cast<double>(j) / n;
        outline.emplace_back(a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y()));
      }
    }
    boost::geometry::correct(body);
    const auto near_lanelets = lanelet_map_ptr->laneletLayer.search(box);
    for (const auto & p : outline) {
      if (in_own_lanes(p)) continue;
      for (const auto & ll : near_lanelets) {
        const std::string subtype = ll.attributeOr(lanelet::AttributeName::Subtype, "");
        if (subtype != "road" && subtype != "road_shoulder") continue;
        if (!lanelet::geometry::inside(ll, p)) continue;
        const bool known =
          std::find(touched_at_start.begin(), touched_at_start.end(), ll.id()) != touched_at_start.end();
        if (first) {
          if (!known) touched_at_start.push_back(ll.id());
        } else if (!known) {
          return "off every lanelet: the join enters lanelet " + std::to_string(ll.id()) +
                 " (neither its own lane nor one it stands in)";
        }
      }
    }
    for (const auto & ls : lanelet_map_ptr->lineStringLayer.search(box)) {
      const std::string type = ls.attributeOr(lanelet::AttributeName::Type, "");
      if (std::find(barrier_types.begin(), barrier_types.end(), type) == barrier_types.end()) continue;
      if (is_own_bound(ls.id())) continue;
      autoware_utils::LineString2d line;
      for (const auto & v : ls) line.emplace_back(v.x(), v.y());
      if (line.size() >= 2 && boost::geometry::intersects(body, line)) {
        return "off every lanelet: the join crosses a mapped " + type + " (line " + std::to_string(ls.id()) + ")";
      }
    }
    first = false;
  }

  // 2. clear of every standing object of the checked classes, in a lanelet or not (stock: only those overlapping the pull-out lanes)
  if (planner_data->dynamic_object) {
    auto stop_objects = utils::path_safety_checker::filterObjectsByVelocity(
      *planner_data->dynamic_object, parameters_.th_moving_object_velocity);
    utils::path_safety_checker::filterObjectsByClass(
      stop_objects, parameters_.object_types_to_check_for_path_generation);
    if (utils::checkCollisionBetweenPathFootprintsAndObjects(
          vehicle_footprint_, *section, stop_objects, collision_check_margin_)) {
      std::ostringstream o;
      o << std::fixed << std::setprecision(1) << "off every lanelet: a standing object within " << collision_check_margin_
        << " m of the join";
      return o.str();
    }
  }
  return std::nullopt;
}

bool ShiftPullOut::refineShiftedPathToStartPose(
  ShiftedPath & shifted_path, const Pose & start_pose, const Pose & end_pose,
  const double longitudinal_acc, const double lateral_acc)
{
  constexpr double TOLERANCE = 0.01;
  constexpr size_t MAX_ITERATION = 100;

  // Lambda to check if change is above tolerance
  auto is_within_tolerance =
    [](const auto & prev_val, const auto & current_val, const auto & tolerance) {
      return std::abs(current_val - prev_val) < tolerance;
    };

  size_t iteration = 0;
  while (iteration < MAX_ITERATION) {
    const double lateral_offset =
      autoware::motion_utils::calcLateralOffset(shifted_path.path.points, start_pose.position);

    PathShifter path_shifter;
    path_shifter.setPath(shifted_path.path);
    ShiftLine shift_line{};
    shift_line.start = start_pose;
    shift_line.end = end_pose;
    shift_line.end_shift_length = lateral_offset;
    path_shifter.addShiftLine(shift_line);
    path_shifter.setVelocity(0.0);
    path_shifter.setLongitudinalAcceleration(longitudinal_acc);
    path_shifter.setLateralAccelerationLimit(lateral_acc);

    if (!path_shifter.generate(&shifted_path, false)) {
      RCLCPP_WARN(
        rclcpp::get_logger("ShiftPullOut:refineShiftedPathToStartPose()"),
        "Failed to generate shifted path");
      return false;
    }

    if (is_within_tolerance(
          lateral_offset,
          autoware::motion_utils::calcLateralOffset(shifted_path.path.points, start_pose.position),
          TOLERANCE)) {
      return true;
    }

    iteration++;
  }

  RCLCPP_WARN(
    rclcpp::get_logger("ShiftPullOut:refineShiftedPathToStartPose()"),
    "Failed to converge lateral offset until max iteration");
  return false;
}

std::vector<PullOutPath> ShiftPullOut::calcPullOutPaths(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & road_lanes,
  const Pose & start_pose, const Pose & goal_pose,
  const BehaviorPathPlannerParameters & behavior_path_parameters)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  std::vector<PullOutPath> candidate_paths{};

  if (road_lanes.empty()) {
    return candidate_paths;
  }

  // rename parameter
  const double forward_path_length = behavior_path_parameters.forward_path_length;
  const double backward_path_length = behavior_path_parameters.backward_path_length;
  const double lateral_jerk = parameters_.lateral_jerk;
  const double minimum_lateral_acc = parameters_.minimum_lateral_acc;
  const double maximum_lateral_acc = parameters_.maximum_lateral_acc;
  const double maximum_curvature = parameters_.maximum_curvature;
  const double end_pose_curvature_threshold = parameters_.end_pose_curvature_threshold;
  const double minimum_shift_pull_out_distance = parameters_.minimum_shift_pull_out_distance;
  const int lateral_acceleration_sampling_num = parameters_.lateral_acceleration_sampling_num;

  // set minimum acc for breaking loop when sampling num is 1
  const double acc_resolution = std::max(
    std::abs(maximum_lateral_acc - minimum_lateral_acc) / lateral_acceleration_sampling_num,
    std::numeric_limits<double>::epsilon());

  // generate road lane reference path
  const auto arc_position_start = getArcCoordinates(road_lanes, start_pose);
  const double s_start = std::max(arc_position_start.length - backward_path_length, 0.0);
  const auto path_end_info =
    autoware::behavior_path_planner::utils::parking_departure::calcEndArcLength(
      s_start, forward_path_length, road_lanes, goal_pose);
  const double s_end = path_end_info.first;
  const bool path_terminal_is_goal = path_end_info.second;

  PathWithLaneId road_lane_reference_path = utils::resamplePathWithSpline(
    route_handler.getCenterLinePath(road_lanes, s_start, s_end),
    parameters_.center_line_path_interval);

  // non_shifted_path for when shift length or pull out distance is too short
  const PullOutPath non_shifted_path = std::invoke([&]() {
    PullOutPath non_shifted_path{};
    // In non_shifted_path, to minimize safety checks, 0 is assigned to prevent the predicted_path
    // of the ego vehicle from becoming too large.
    non_shifted_path.partial_paths.push_back(road_lane_reference_path);
    non_shifted_path.start_pose = start_pose;
    non_shifted_path.end_pose = start_pose;
    non_shifted_path.pairs_terminal_velocity_and_accel.push_back(std::make_pair(0, 0));
    return non_shifted_path;
  });

  bool has_non_shifted_path = false;

  // if shift length is too short, add non sifted path
  constexpr double MINIMUM_SHIFT_LENGTH = 0.01;
  const double shift_length = arc_position_start.distance;
  const bool is_smaller_than_minimum = std::abs(shift_length) < MINIMUM_SHIFT_LENGTH;

  if (is_smaller_than_minimum) {
    candidate_paths.push_back(non_shifted_path);
    has_non_shifted_path = true;
  }

  // calculate pull out distance, longitudinal acc, terminal velocity
  const size_t shift_start_idx =
    findNearestIndex(road_lane_reference_path.points, start_pose.position);
  const double road_velocity =
    road_lane_reference_path.points.at(shift_start_idx).point.longitudinal_velocity_mps;

  // clip from ego pose
  PathWithLaneId road_lane_reference_path_from_ego = road_lane_reference_path;
  road_lane_reference_path_from_ego.points.erase(
    road_lane_reference_path_from_ego.points.begin(),
    road_lane_reference_path_from_ego.points.begin() + shift_start_idx);

  const auto curvatures_and_segment_lengths =
    autoware::motion_utils::calcCurvatureAndSegmentLength(road_lane_reference_path_from_ego.points);

  // joinoff: NERO_SP_HEADING_JOIN = a quintic join from the robot's own pose (see headingJoinCfg)
  if (headingJoinCfg().on && !is_smaller_than_minimum) {
    const auto & cfg = headingJoinCfg();
    const auto & ref = road_lane_reference_path.points;
    if (ref.size() >= 2) {
      // arc length of every reference point and of the start pose's projection
      std::vector<double> arc(ref.size(), 0.0);
      for (size_t i = 1; i < ref.size(); ++i) {
        arc[i] = arc[i - 1] + calc_distance2d(ref[i - 1].point.pose, ref[i].point.pose);
      }
      const Pose & jp = nero_ego_pose_ ? *nero_ego_pose_ : start_pose;
      const double s_ego = autoware::motion_utils::calcSignedArcLength(ref, size_t{0}, jp.position);
      const size_t ego_idx = findNearestIndex(ref, jp.position);
      const double lane_yaw = tf2::getYaw(ref.at(ego_idx).point.pose.orientation);
      const double th0 = autoware_utils::normalize_radian(tf2::getYaw(jp.orientation) - lane_yaw);
      const double d0 = nero_ego_pose_ ? getArcCoordinates(road_lanes, jp).distance : shift_length;
      if (std::abs(d0) < MINIMUM_SHIFT_LENGTH) return candidate_paths;
      const double L = std::abs(d0);
      // room to the lane bound on the robot's side (its outer edge), for a start that points away from the lane
      double room = 0.05;
      // joinoff S13 (NERO_BPP_OFFROUTE_START): |offset| below which the whole body is inside the lane (the crawl ends there)
      double nero_inside_lat = 0.0;
      {
        lanelet::ConstLanelet ll;
        if (lanelet::utils::query::getClosestLanelet(road_lanes, jp, &ll)) {
          const auto bound = d0 < 0.0 ? ll.rightBound2d() : ll.leftBound2d();
          const double to_bound = lanelet::geometry::distance2d(
            bound, lanelet::BasicPoint2d(jp.position.x, jp.position.y));
          // beyond the bound (a start out of the lane): no room outward
          const bool inside =
            lanelet::geometry::inside(ll, lanelet::BasicPoint2d(jp.position.x, jp.position.y));
          room = inside ? std::max(0.05, to_bound - 0.5 * vehicle_info_.vehicle_width_m) : 0.05;
          if (!inside) {
            nero_inside_lat = std::max(0.0, L - to_bound - 0.5 * vehicle_info_.vehicle_width_m);
          }
        }
      }
      std::vector<double> lengths;
      for (double r = cfg.ratio_max; r >= cfg.ratio_min - 1e-6; r -= cfg.ratio_step) {
        const double D = std::clamp(r * L, 3.0, cfg.d_max);
        if (lengths.empty() || std::abs(lengths.back() - D) > 0.25) lengths.push_back(D);
      }
      std::ostringstream log;
      log << std::fixed << std::setprecision(2);
      log << "[NERO_SP_HEADING_JOIN] offset " << d0 << " m, heading to the lane " << th0 * 180.0 / M_PI
          << " deg, room outward " << room << " m" << (nero_ego_pose_ ? "" : " (start candidate, not the robot)") << ":";
      std::vector<double> cand_kappa;
      std::vector<double> cand_D;  // joinrest: NERO_SP_HOLD_BESIDE
      for (const double D : lengths) {
        const auto jc = chooseJoin(d0, th0, D, cfg.kappa_max, room);
        if (!jc.ok) {
          log << " [D " << D << " none]";
          continue;
        }
        const JoinQuintic f(-std::tan(th0) * D / d0, jc.q);
        PathWithLaneId out;
        out.header = road_lane_reference_path.header;
        out.left_bound = road_lane_reference_path.left_bound;
        out.right_bound = road_lane_reference_path.right_bound;
        size_t end_idx = 0;
        std::vector<double> nero_lats;  // NERO_BPP_OFFROUTE_START: each point's offset from the centre line
        double nero_last_ds = -1e9;     // joinrest t4: arc length (from the robot) of the last pushed point
        for (size_t i = 0; i < ref.size(); ++i) {
          const double ds = arc[i] - s_ego;
          if (nero_offlane_ && nero_ego_pose_) {
            // off every lanelet: the path starts AT the robot (nothing behind it, nothing to crop), then the centre-line samples
            // from 0.5 m ahead
            if (ds < 0.5) continue;
            if (out.points.empty()) {
              auto p0 = ref[ego_idx];
              p0.point.pose = jp;
              out.points.push_back(p0);
              nero_lats.push_back(d0);
            }
          } else if (ds < -3.0) {
            continue;  // keep 3 m behind the robot, along its own heading
          }
          // joinrest: NERO_SP_JOIN_FROM_ROBOT - the robot's own point between the last point behind it and the first ahead
          if (
            neroJoinFromRobot() && nero_ego_pose_ && !nero_offlane_ && ds >= 0.0 && !out.points.empty() &&
            ds > 0.05) {
            // joinrest t4 (nero_lint): the last pushed point's arc length is tracked (a ref point shifted perpendicular to the ref
            // projects on itself), not recomputed over the whole ref per point
            if (nero_last_ds < -0.05) {
              auto pe = ref[i];
              pe.point.pose = *nero_ego_pose_;
              out.points.push_back(pe);
              nero_lats.push_back(d0);
              nero_last_ds = 0.0;
            }
          }
          double lat = 0.0;
          if (ds < 0.0) {
            lat = d0 + std::tan(th0) * ds;
          } else if (ds < D) {
            lat = d0 * f.n(ds / D);
            end_idx = out.points.size() + 1;
          }
          auto pt = ref[i];
          const double yaw = tf2::getYaw(pt.point.pose.orientation);
          pt.point.pose.position.x -= std::sin(yaw) * lat;
          pt.point.pose.position.y += std::cos(yaw) * lat;
          out.points.push_back(pt);
          nero_lats.push_back(lat);
          nero_last_ds = ds;  // joinrest t4
        }
        if (out.points.size() < 2) continue;
        autoware::motion_utils::insertOrientation(out.points, true);
        // the join end on the centre line (as the stock shift end pose)
        const auto end_ptr = std::invoke([&]() -> std::shared_ptr<geometry_msgs::msg::Pose> {
          const double s0 = arc_position_start.length + D;
          const auto p = route_handler.getCenterLinePath(
            road_lanes, s0, s0 + std::numeric_limits<double>::epsilon(), true);
          return p.points.empty()
                   ? nullptr
                   : std::make_shared<geometry_msgs::msg::Pose>(p.points.front().point.pose);
        });
        if (!end_ptr) continue;
        // speed: accelerate at <= 1 m/s2 to the road speed over the join (stock: lon_acc * shift_time)
        const double lon_acc = std::clamp(road_velocity * road_velocity / (2.0 * D), 0.0, 1.0);
        double terminal_velocity = std::min<double>(road_velocity, std::sqrt(2.0 * lon_acc * D));
        const size_t pull_out_end_idx = findNearestIndex(out.points, end_ptr->position);
        for (size_t i = 0; i < out.points.size(); ++i) {
          auto & point = out.points.at(i);
          if (i < pull_out_end_idx) {
            point.point.longitudinal_velocity_mps =
              std::min(point.point.longitudinal_velocity_mps, static_cast<float>(terminal_velocity));
          }
        }
        if (nero_offlane_ && nero_ego_pose_) {
          // NERO_BPP_OFFROUTE_START: a crawl over the unmapped strip, until the whole body is inside the lane; the safety check's
          // prediction of the robot (terminal velocity) is the crawl as well, so a car coming in the lane is judged against a
          // slow entry
          const double crawl = start_planner_utils::neroOffRouteStartCfg().crawl;
          for (size_t i = 0; i < out.points.size() && i < nero_lats.size(); ++i) {
            if (std::abs(nero_lats[i]) <= nero_inside_lat) break;
            auto & v = out.points.at(i).point.longitudinal_velocity_mps;
            v = std::min(v, static_cast<float>(crawl));
          }
          terminal_velocity = std::min(terminal_velocity, crawl);
        }
        if (path_terminal_is_goal) {
          out.points.back().point.longitudinal_velocity_mps = 0.0;
        }
        PullOutPath candidate_path;
        candidate_path.partial_paths.push_back(out);
        candidate_path.start_pose = start_pose;  // the module's start (pull-out start / RTC distance), as stock
        candidate_path.end_pose = *end_ptr;
        candidate_path.pairs_terminal_velocity_and_accel.push_back(
          std::make_pair(terminal_velocity, lon_acc));
        candidate_paths.push_back(candidate_path);
        cand_kappa.push_back(jc.kappa_max);
        cand_D.push_back(D);
        log << " [D " << D << " q " << jc.q << " heading<= " << jc.heading_max_deg << " curv<= "
            << jc.kappa_max << (jc.monotone ? " monotone" : " S") << "]";
        (void)end_idx;
      }
      // a start already aimed at the lane by more than steep_deg: the join that turns least (lowest peak curvature) is tried
      // first (the longest joins must bleed the heading off with a sharp start, which the path smoother then flattens: REOFF's
      // 33 deg start steered 0.27 rad on the 14 m join); otherwise the longest first, as the stock gentlest-first order
      const double toward_deg = (d0 < 0.0 ? 1.0 : -1.0) * th0 * 180.0 / M_PI;
      if (toward_deg > cfg.steep_deg && candidate_paths.size() == cand_kappa.size() && candidate_paths.size() > 1) {
        std::vector<size_t> order(candidate_paths.size());
        for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return cand_kappa[a] < cand_kappa[b] - 1e-6; });
        std::vector<PullOutPath> sorted;
        for (const auto i : order) sorted.push_back(candidate_paths[i]);
        candidate_paths.swap(sorted);
        if (cand_D.size() == order.size()) {
          std::vector<double> sorted_D;
          for (const auto i : order) sorted_D.push_back(cand_D[i]);
          cand_D.swap(sorted_D);
        }
        log << " -> steep start (" << toward_deg << " deg toward the lane): lowest curvature first";
      }
      static std::string last_log;
      const std::string l = log.str();
      if (l.substr(0, 60) != last_log.substr(0, 60)) {
        std::fprintf(stderr, "%s\n", l.c_str());
        last_log = l;
      }
      // joinrest: NERO_SP_STEEP_ARC - a start aimed at the lane by min_deg or more: the single arc from the robot, first
      if (
        steepArcCfg().on && nero_ego_pose_ && !nero_offlane_ && toward_deg >= steepArcCfg().min_deg &&
        cand_D.size() == candidate_paths.size()) {
        const auto aj =
          steepArcJoin(ref, arc, s_ego, ego_idx, jp, d0, th0, cfg.ratio_max, cfg.d_max, steepArcCfg().kappa_cap);
        std::ostringstream alog;
        alog << std::fixed << std::setprecision(2) << "[NERO_SP_STEEP_ARC] offset " << d0 << " m, " << toward_deg
             << " deg toward the lane: ";
        std::optional<PullOutPath> arc_candidate;
        if (!aj.ok) {
          alog << "no arc (" << aj.why << ") -> the joins as before";
        } else {
          static const bool from_robot = [] {  // (NERO_SP_JOIN_FROM_ROBOT: an explicit point at the robot's own pose)
            const char * e = std::getenv("NERO_SP_JOIN_FROM_ROBOT");
            return e && *e && std::string(e) != "0";
          }();
          PathWithLaneId out;
          out.header = road_lane_reference_path.header;
          out.left_bound = road_lane_reference_path.left_bound;
          out.right_bound = road_lane_reference_path.right_bound;
          size_t k = 0;
          double last_ds = -std::numeric_limits<double>::max();
          for (size_t i = 0; i < ref.size(); ++i) {
            const double ds = arc[i] - s_ego;
            if (ds < -3.0) continue;  // 3 m behind the robot, as the join
            auto pt = ref[i];
            if (ds < 0.0) {
              const double lat = d0 + std::tan(th0) * ds;
              const double yaw = tf2::getYaw(pt.point.pose.orientation);
              pt.point.pose.position.x -= std::sin(yaw) * lat;
              pt.point.pose.position.y += std::cos(yaw) * lat;
            } else if (ds < aj.D) {
              if (from_robot && !out.points.empty() && last_ds < -0.05 && ds > 0.05) {
                auto pe = ref[i];
                pe.point.pose = jp;
                out.points.push_back(pe);
              }
              while (k + 1 < aj.pts.size() && aj.pts[k + 1].s < ds) ++k;
              const auto & p0 = aj.pts[k];
              const auto & p1 = aj.pts[std::min(k + 1, aj.pts.size() - 1)];
              const double t = p1.s - p0.s > 1e-6 ? std::clamp((ds - p0.s) / (p1.s - p0.s), 0.0, 1.0) : 0.0;
              pt.point.pose.position.x = p0.x + t * (p1.x - p0.x);
              pt.point.pose.position.y = p0.y + t * (p1.y - p0.y);
            }
            out.points.push_back(pt);
            last_ds = ds;
          }
          const auto end_ptr = std::invoke([&]() -> std::shared_ptr<geometry_msgs::msg::Pose> {
            const double s0 = arc_position_start.length + aj.D;
            const auto p = route_handler.getCenterLinePath(
              road_lanes, s0, s0 + std::numeric_limits<double>::epsilon(), true);
            return p.points.empty()
                     ? nullptr
                     : std::make_shared<geometry_msgs::msg::Pose>(p.points.front().point.pose);
          });
          if (out.points.size() < 2 || !end_ptr) {
            alog << "no arc (no path) -> the joins as before";
          } else {
            autoware::motion_utils::insertOrientation(out.points, true);
            const double lon_acc = std::clamp(road_velocity * road_velocity / (2.0 * aj.D), 0.0, 1.0);
            const double terminal_velocity = std::min<double>(road_velocity, std::sqrt(2.0 * lon_acc * aj.D));
            const size_t pull_out_end_idx = findNearestIndex(out.points, end_ptr->position);
            for (size_t i = 0; i < out.points.size() && i < pull_out_end_idx; ++i) {
              auto & v = out.points[i].point.longitudinal_velocity_mps;
              v = std::min(v, static_cast<float>(terminal_velocity));
            }
            if (path_terminal_is_goal) out.points.back().point.longitudinal_velocity_mps = 0.0;
            PullOutPath c;
            c.partial_paths.push_back(out);
            c.start_pose = start_pose;
            c.end_pose = *end_ptr;
            c.pairs_terminal_velocity_and_accel.push_back(std::make_pair(terminal_velocity, lon_acc));
            arc_candidate = std::move(c);
            alog << "arc " << std::setprecision(3) << aj.kappa << " 1/m (steer "
                 << std::atan(aj.kappa * vehicle_info_.wheel_base_m) << " rad at the " << std::setprecision(2)
                 << vehicle_info_.wheel_base_m << " m wheelbase), meets the centre line " << aj.D
                 << " m along the lane (" << aj.D / std::max(L, 1e-3) << " m per m of offset) -> tried first";
          }
        }
        if (arc_candidate) {
          candidate_paths.insert(candidate_paths.begin(), std::move(*arc_candidate));
          cand_D.insert(cand_D.begin(), aj.D);
        }
        static std::string last_arc_log;
        if (alog.str() != last_arc_log) {
          last_arc_log = alog.str();
          std::fprintf(stderr, "%s\n", last_arc_log.c_str());
        }
      }
      // joinrest: NERO_SP_HOLD_BESIDE - a soft-zone join from the robot that turns it toward a standing object it is beside
      // or about to pass gets its "hold, then join" candidate, tried just before it (see util.hpp)
      nero_hold_slots_.assign(candidate_paths.size(), NeroHoldSlot{});
      const double soft_upper = start_planner_utils::neroSoftZoneUpper();
      if (
        start_planner_utils::neroHoldBesideCfg().on && nero_pd_ && nero_ego_pose_ && !nero_offlane_ &&
        soft_upper > 0.0 && L < soft_upper && cand_D.size() == candidate_paths.size() &&
        !candidate_paths.empty()) {
        neroPrepareHold(
          candidate_paths, cand_D, road_lane_reference_path, arc, s_ego, d0, th0, jp, start_pose, road_velocity,
          path_terminal_is_goal, cfg.kappa_max, cfg.d_max, road_lanes);
      }
    }
    return candidate_paths;
  }

  for (double lateral_acc = minimum_lateral_acc; lateral_acc <= maximum_lateral_acc;
       lateral_acc += acc_resolution) {
    PathShifter path_shifter{};

    path_shifter.setPath(road_lane_reference_path);

    const double shift_time =
      autoware::motion_utils::calc_shift_time_from_jerk(shift_length, lateral_jerk, lateral_acc);
    const double longitudinal_acc = std::clamp(road_velocity / shift_time, 0.0, /* max acc */ 1.0);
    const auto pull_out_distance = calcPullOutLongitudinalDistance(
      longitudinal_acc, shift_time, shift_length, maximum_curvature,
      minimum_shift_pull_out_distance);
    const double terminal_velocity = longitudinal_acc * shift_time;

    // before means distance on road lane
    // Note: the pull_out_distance is the required distance on the shifted path. Now we need to
    // calculate the distance on the center line used for the shift path_shifter generation.
    // However, since the calcBeforeShiftedArcLength is an approximate conversion from center line
    // to center line (not shift path to centerline), the conversion result may too long or short.
    // To prevent too short length, take maximum with the original distance.
    // TODO(kosuke55): update the conversion function and get rid of the comparison with original
    // distance.
    const double pull_out_distance_converted = std::max(
      pull_out_distance, calcBeforeShiftedArcLength(
                           road_lane_reference_path_from_ego, pull_out_distance, shift_length));

    // Calculate the distance until the curvature at end_pose is below a certain threshold.
    // This is to prevent the path curvature from becoming unnecessarily large when end_pose is on a
    // curve.
    const double before_shifted_pull_out_distance = std::invoke([&]() -> double {
      double arc_length = 0.0;

      // If a curvature below end_pose_curvature_threshold is not found, return the distance to the
      // point with the smallest curvature after pull_out_distance_converted. pull_out_distance is a
      // variable to store that distance.
      double pull_out_distance = pull_out_distance_converted;
      double min_curvature_after_distance_converted = std::numeric_limits<double>::max();

      const auto update_arc_length = [&](size_t i, const auto & segment_length) {
        arc_length += (i == curvatures_and_segment_lengths.size() - 1)
                        ? segment_length.first + segment_length.second
                        : segment_length.first;
      };

      const auto update_min_curvature_and_pull_out_distance = [&](double curvature) {
        min_curvature_after_distance_converted = curvature;
        pull_out_distance = arc_length;
      };

      for (size_t i = 0; i < curvatures_and_segment_lengths.size(); ++i) {
        const auto & [signed_curvature, segment_length] = curvatures_and_segment_lengths[i];
        const double curvature = std::abs(signed_curvature);
        update_arc_length(i, segment_length);
        if (arc_length > pull_out_distance_converted) {
          // update distance with minimum curvature after pull_out_distance_converted
          if (curvature < min_curvature_after_distance_converted) {
            update_min_curvature_and_pull_out_distance(curvature);
          }
          // if curvature is smaller than end_pose_curvature_threshold, return the length
          if (curvature < end_pose_curvature_threshold) {
            return arc_length;
          }
        }
      }

      // if not found point with curvature below end_pose_curvature_threshold
      // pull_out_distance_converted, return the distance to the point with the smallest curvature
      // after pull_out_distance_converted
      return pull_out_distance;
    });

    // if before_shifted_pull_out_distance is too short, shifting path fails, so add non shifted
    if (
      before_shifted_pull_out_distance < parameters_.center_line_path_interval &&
      !has_non_shifted_path) {
      candidate_paths.push_back(non_shifted_path);
      has_non_shifted_path = true;
      continue;
    }

    // get shift end pose
    const auto shift_end_pose_ptr = std::invoke([&]() {
      const double s_start = arc_position_start.length + before_shifted_pull_out_distance;
      const double s_end = s_start + std::numeric_limits<double>::epsilon();
      const auto path = route_handler.getCenterLinePath(road_lanes, s_start, s_end, true);
      return path.points.empty()
               ? nullptr
               : std::make_shared<geometry_msgs::msg::Pose>(path.points.front().point.pose);
    });

    if (!shift_end_pose_ptr) {
      continue;
    }

    // create shift line
    ShiftLine shift_line{};
    shift_line.start = start_pose;
    shift_line.end = *shift_end_pose_ptr;
    shift_line.end_shift_length = shift_length;
    path_shifter.addShiftLine(shift_line);
    // In the current path generation logic:
    // - Considering the maximum curvature of the path results in a smaller shift distance.
    // - Setting the allowable maximum lateral acceleration to a value smaller than the one
    // calculated by the constant lateral jerk trajectory generation.
    // - Setting the initial velocity to a very small value, such as 0.0.
    // These conditions cause the curvature around the shift start pose to become larger than
    // expected. To address this issue, an initial velocity 1.0 is provided.
    path_shifter.setVelocity(1.0);
    path_shifter.setLongitudinalAcceleration(longitudinal_acc);
    path_shifter.setLateralAccelerationLimit(lateral_acc);

    const auto shift_line_idx = path_shifter.getShiftLines().front();
    if (!has_non_shifted_path && (shift_line_idx.end_idx - shift_line_idx.start_idx <= 1)) {
      candidate_paths.push_back(non_shifted_path);
      has_non_shifted_path = true;
      continue;
    }

    // offset front side
    ShiftedPath shifted_path;
    const bool offset_back = false;
    if (!path_shifter.generate(&shifted_path, offset_back)) {
      continue;
    }
    refineShiftedPathToStartPose(
      shifted_path, start_pose, *shift_end_pose_ptr, longitudinal_acc, lateral_acc);

    // set velocity
    const size_t pull_out_end_idx =
      findNearestIndex(shifted_path.path.points, shift_end_pose_ptr->position);
    for (size_t i = 0; i < shifted_path.path.points.size(); ++i) {
      auto & point = shifted_path.path.points.at(i);
      if (i < pull_out_end_idx) {
        point.point.longitudinal_velocity_mps =
          std::min(point.point.longitudinal_velocity_mps, static_cast<float>(terminal_velocity));
      }
    }
    // if the end point is the goal, set the velocity to 0
    if (path_terminal_is_goal) {
      shifted_path.path.points.back().point.longitudinal_velocity_mps = 0.0;
    }

    // add shifted path to candidates
    PullOutPath candidate_path;
    candidate_path.partial_paths.push_back(shifted_path.path);
    candidate_path.start_pose = shift_line.start;
    candidate_path.end_pose = shift_line.end;
    candidate_path.pairs_terminal_velocity_and_accel.push_back(
      std::make_pair(terminal_velocity, longitudinal_acc));
    candidate_paths.push_back(candidate_path);
  }

  return candidate_paths;
}

double ShiftPullOut::calcPullOutLongitudinalDistance(
  const double lon_acc, const double shift_time, const double shift_length,
  const double max_curvature, const double min_distance) const
{
  // Required distance for acceleration limit
  const double min_pull_out_distance_by_acc = (lon_acc * std::pow(shift_time, 2)) / 2.0;

  // Required distance for curvature limit
  const auto min_pull_out_distance_by_curvature = [&]() {
    // Simple model for the shifted path by a double circular-arc approximation on a straight road.
    const double distance =
      std::sqrt(std::max(4.0 * shift_length / max_curvature - shift_length * shift_length, 0.0));
    return distance;
  }();

  // Take all requirements
  const auto min_pull_out_distance = std::max(
    std::max(min_pull_out_distance_by_acc, min_pull_out_distance_by_curvature), min_distance);

  return min_pull_out_distance;
}

double ShiftPullOut::calcBeforeShiftedArcLength(
  const PathWithLaneId & path, const double target_after_arc_length, const double dr)
{
  double before_arc_length{0.0};
  double after_arc_length{0.0};

  const auto curvatures_and_segment_lengths =
    autoware::motion_utils::calcCurvatureAndSegmentLength(path.points);
  for (size_t i = 0; i < curvatures_and_segment_lengths.size(); ++i) {
    const auto & [k, segment_length_pair] = curvatures_and_segment_lengths.at(i);

    // If it is the last point, add the lengths of the previous and next segments.
    // For other points, only add the length of the previous segment.
    const double segment_length = i == curvatures_and_segment_lengths.size() - 1
                                    ? segment_length_pair.first + segment_length_pair.second
                                    : segment_length_pair.first;

    // after shifted segment length
    const double after_segment_length =
      k < 0 ? segment_length * (1 - k * dr) : segment_length / (1 + k * dr);
    if (after_arc_length + after_segment_length > target_after_arc_length) {
      const double offset = target_after_arc_length - after_arc_length;
      before_arc_length += k < 0 ? offset / (1 - k * dr) : offset * (1 + k * dr);
      break;
    }
    before_arc_length += segment_length;
    after_arc_length += after_segment_length;
  }

  return before_arc_length;
}

}  // namespace autoware::behavior_path_planner
