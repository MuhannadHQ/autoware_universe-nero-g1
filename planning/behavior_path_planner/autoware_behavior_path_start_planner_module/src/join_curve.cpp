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

#include "autoware/behavior_path_start_planner_module/join_curve.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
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
}  // namespace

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

}  // namespace autoware::behavior_path_planner
