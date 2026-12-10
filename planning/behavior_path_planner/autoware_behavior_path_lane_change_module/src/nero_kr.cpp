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

// keepright-2 (2026-12-08; QUEUE KEEPRIGHT-1129 / LCSIGHTFIRST-1201; design /work/ahmed/keepright/KEEPRIGHT_DESIGN.md, approved by Ahmed
// 29 Nov 17:5x). The keep-right gate's rule (b) assumed a fixed 40 m rear view; the robot sees cars approaching in the next lane
// reliably only within ~17-25 m (keepright 29 Nov: first track median 30 m, >= 90 % within 17 m; seerange 12-01: the chase car's
// shadow hides the next lane beyond ~20-35 m). The REAR VIEW METER measures, every planning cycle, how far behind ego the target
// lane is really seen, from the car's own occupancy grid (/perception/occupancy_grid_map/map, already polled by
// behavior_path_planner: no new subscription):
// - the target lane behind ego's rear bumper, along its centre line (every branch of the lanes leading into it), <range> m in
//   <cell> m cells; each cell sampled every 0.5 m along and across the lane (<edge> m inside its bounds);
// - a sample is SEEN when its grid value is <= <free max> (5): the car's grid (binary Bayes filter, v_ratio 10) reaches <= 5 only
//   with free-space evidence from the newest scan or the one before (a free-saturated cell reads 1, one scan missed 5, two 9; the
//   filter otherwise keeps a cell under 40 for ~1.7 s), or inside a tracked object (the seen-car rules judge it);
// - NOT seen: no fresh evidence, an occupied cell (>= <occupied min>) with no tracked object (a car not yet tracked: hold),
//   anything behind a tracked object (>= 0.9 m tall) as seen from the top lidar, a moving car in the target lane too (the grid's
//   FixedBlindSpot marks the space behind an obstacle unknown only up to the next return beyond it), off the grid, or before the
//   start of the mapped lane;
// - a cell is seen when no row of it has an untracked return or two side by side unseen samples (no gap a car or a motorbike
//   fits in); the view ends at the first unseen cell, minus <margin> m; no grid, a grid older than <max age> s or not in "map" =
//   view 0. The smallest view over the branches counts.
// The gate (scene.cpp nero_keep_right_gate_blocks) then needs view >= S_crit for the unseen car at the limit + 30 km/h, as before.

#include "autoware/behavior_path_lane_change_module/utils/nero_kr.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner::nero_kr
{
const Param & param()
{
  static const Param p = [] {
    Param r;
    if (const char * e = std::getenv("NERO_LC_KEEP_RIGHT_GATE"); e != nullptr && *e != '\0') {
      double a, b, c, d;
      int src = 0;
      double margin = r.margin, v_min = r.v_min, lean = r.lean_s, gap = r.gap_s, steady = r.steady_s, rq = r.req_margin;
      int fit = 0;  // KRUTURN ku4: the 12th field (unset = 0 = the car)
      double vh = 0.0;  // KRVIEW-1210: the 13th field (unset = 0 = the car)
      const int n = std::sscanf(
        e, "%lf,%lf,%lf,%lf,%d,%lf,%lf,%lf,%lf,%lf,%lf,%d,%lf", &a, &b, &c, &d, &src, &margin, &v_min, &lean, &gap, &steady, &rq, &fit,
        &vh);
      if (n >= 5 && (src == 1 || src == 2)) {
        r.fit = (n >= 12 && src == 1 && fit > 0) ? 1 : 0;
        r.view_hold_s = (n >= 13 && src == 1) ? std::clamp(vh, 0.0, 2.0) : 0.0;
        r.src = src;
        r.margin = std::max(0.0, margin);
        r.v_min = std::max(0.0, v_min);
        r.lean_s = std::max(0.0, lean);
        r.gap_s = std::max(0.0, gap);
        r.steady_s = std::max(0.0, steady);
        r.req_margin = std::max(0.0, rq);
      }
    }
    if (const char * e = std::getenv("NERO_LC_REAR_METER"); e != nullptr && *e != '\0') {
      std::sscanf(
        e, "%d,%d,%lf,%lf,%lf,%lf,%d", &r.free_max, &r.occ_min, &r.max_age, &r.range, &r.cell, &r.edge, &r.markers);
      r.cell = std::clamp(r.cell, 0.5, 10.0);
      r.range = std::clamp(r.range, r.cell, 75.0);
    }
    if (r.src > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_KEEP_RIGHT_GATE] rear view source %s: margin %.1f m, keep-right only from %.1f m/s, drift %.1f s before the "
        "crossing, %.1f s between two changes, requested after %.1f s of passes with %.1f m to spare; meter: free <= %d, occupied >= %d, grid age <= %.2f s, %.0f m in %.1f m cells, "
        "edge %.2f m, markers %d",
        r.src == 1 ? "1 (the meter)" : "2 (meter logged only, the gate keeps 40 m)", r.margin, r.v_min, r.lean_s, r.gap_s,
        r.steady_s, r.req_margin, r.free_max, r.occ_min, r.max_age, r.range, r.cell, r.edge, r.markers);
    }
    if (r.fit > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_KEEP_RIGHT_GATE] junction fit on (12th field): the drift is taken only while it can still become a crossing before "
        "the next junction / crosswalk / traffic light, and given back by its ramp (lamp off, then cancelled) when it no longer can");
    }
    if (r.view_hold_s > 0.0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_KEEP_RIGHT_GATE] view hold on (13th field, kv2): a lean that is out is given back for a rear view (meter) block "
        "only once the meter blocked %.1f s in one episode (summed; an episode ends after the gate's steady time %.1f s of passes); "
        "a new lean and the request read the gate every cycle; the crossing waits for the gate and for the steady time after a block",
        r.view_hold_s, r.steady_s);
    }
    return r;
  }();
  return p;
}

namespace
{
// yaw of a message quaternion (no tf2_geometry_msgs link: tf2::getYaw on a message needs tf2::fromMsg from that library)
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

struct Chain
{
  std::vector<double> x, y, s;
  std::vector<int> ll;  // lanelet index of the segment starting at each point
};

Chain build_chain(const lanelet::ConstLanelets & lls)
{
  Chain c;
  for (size_t i = 0; i < lls.size(); ++i) {
    const auto cl = lls[i].centerline2d();
    for (size_t k = 0; k < cl.size(); ++k) {
      const double px = cl[k].x(), py = cl[k].y();
      if (!c.x.empty() && std::hypot(px - c.x.back(), py - c.y.back()) < 1e-3) {
        c.ll.back() = static_cast<int>(i);
        continue;
      }
      c.s.push_back(c.x.empty() ? 0.0 : c.s.back() + std::hypot(px - c.x.back(), py - c.y.back()));
      c.x.push_back(px);
      c.y.push_back(py);
      c.ll.push_back(static_cast<int>(i));
    }
  }
  return c;
}

// arc length of the projection of (px, py); before the start: negative (extrapolated along the first segment)
double project(const Chain & c, const double px, const double py)
{
  if (c.x.size() < 2) return -1e9;
  double best = std::numeric_limits<double>::max(), s_best = 0.0;
  for (size_t i = 0; i + 1 < c.x.size(); ++i) {
    const double ax = c.x[i], ay = c.y[i], bx = c.x[i + 1], by = c.y[i + 1];
    const double L = std::max(c.s[i + 1] - c.s[i], 1e-6);
    double t = ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / (L * L);
    const bool first = i == 0, last = i + 2 == c.x.size();
    const double tc = std::clamp(t, first ? -1e9 : 0.0, last ? 1e9 : 1.0);
    const double qx = ax + (bx - ax) * tc, qy = ay + (by - ay) * tc;
    const double d = std::hypot(px - qx, py - qy);
    if (d < best) {
      best = d;
      s_best = c.s[i] + tc * L;
    }
  }
  return s_best;
}

// point, unit tangent and lanelet index at arc s (0 <= s <= end)
void at(const Chain & c, const double s, double & x, double & y, double & tx, double & ty, int & ll)
{
  size_t i = 0;
  while (i + 2 < c.s.size() && c.s[i + 1] < s) ++i;
  const double L = std::max(c.s[i + 1] - c.s[i], 1e-6);
  const double t = std::clamp((s - c.s[i]) / L, 0.0, 1.0);
  tx = (c.x[i + 1] - c.x[i]) / L;
  ty = (c.y[i + 1] - c.y[i]) / L;
  x = c.x[i] + (c.x[i + 1] - c.x[i]) * t;
  y = c.y[i] + (c.y[i + 1] - c.y[i]) * t;
  ll = c.ll[i];
}

double dist_ls(const lanelet::ConstLineString2d & ls, const double px, const double py)
{
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0; i + 1 < ls.size(); ++i) {
    const double ax = ls[i].x(), ay = ls[i].y(), bx = ls[i + 1].x(), by = ls[i + 1].y();
    const double L2 = std::max((bx - ax) * (bx - ax) + (by - ay) * (by - ay), 1e-9);
    const double t = std::clamp(((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / L2, 0.0, 1.0);
    best = std::min(best, std::hypot(px - ax - (bx - ax) * t, py - ay - (by - ay) * t));
  }
  return best;
}

struct Quad
{
  double x[4], y[4];
  double cx, cy, r;
};
Quad quad(const Obj & o, const double grow)
{
  Quad q;
  const double yaw = yaw_of(o.pose.orientation);
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double hl = 0.5 * o.lx + grow, hw = 0.5 * o.ly + grow;
  const double dx[4] = {hl, hl, -hl, -hl}, dy[4] = {hw, -hw, -hw, hw};
  for (int i = 0; i < 4; ++i) {
    q.x[i] = o.pose.position.x + c * dx[i] - s * dy[i];
    q.y[i] = o.pose.position.y + s * dx[i] + c * dy[i];
  }
  q.cx = o.pose.position.x;
  q.cy = o.pose.position.y;
  q.r = std::hypot(hl, hw);
  return q;
}
bool inside(const Quad & q, const double px, const double py)
{
  bool pos = false, neg = false;
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    const double cr = (q.x[j] - q.x[i]) * (py - q.y[i]) - (q.y[j] - q.y[i]) * (px - q.x[i]);
    pos = pos || cr > 0.0;
    neg = neg || cr < 0.0;
  }
  return !(pos && neg);
}
double orient(double ax, double ay, double bx, double by, double cx, double cy)
{
  return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}
bool seg_cross(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy)
{
  const double o1 = orient(ax, ay, bx, by, cx, cy), o2 = orient(ax, ay, bx, by, dx, dy);
  const double o3 = orient(cx, cy, dx, dy, ax, ay), o4 = orient(cx, cy, dx, dy, bx, by);
  return ((o1 > 0) != (o2 > 0)) && ((o3 > 0) != (o4 > 0));
}
// does the ray (lx, ly) -> (px, py) pass through q (the sample itself not inside q)?
bool ray_hits(const Quad & q, double lx, double ly, double px, double py)
{
  // quick reject: q's circle vs the segment
  const double rx = px - lx, ry = py - ly;
  const double L2 = std::max(rx * rx + ry * ry, 1e-9);
  const double t = std::clamp(((q.cx - lx) * rx + (q.cy - ly) * ry) / L2, 0.0, 1.0);
  if (std::hypot(q.cx - lx - rx * t, q.cy - ly - ry * t) > q.r) return false;
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    if (seg_cross(lx, ly, px, py, q.x[i], q.y[i], q.x[j], q.y[j])) return true;
  }
  return false;
}

// -2 = off the grid
int grid_value(const nav_msgs::msg::OccupancyGrid & g, const double x, const double y)
{
  const auto & o = g.info.origin;
  const double oyaw = yaw_of(o.orientation);
  const double dx = x - o.position.x, dy = y - o.position.y;
  const double c = std::cos(-oyaw), s = std::sin(-oyaw);
  const double gx = c * dx - s * dy, gy = s * dx + c * dy;
  const double res = std::max(static_cast<double>(g.info.resolution), 1e-3);
  const long ix = static_cast<long>(std::floor(gx / res)), iy = static_cast<long>(std::floor(gy / res));
  if (ix < 0 || iy < 0 || ix >= static_cast<long>(g.info.width) || iy >= static_cast<long>(g.info.height)) return -2;
  const size_t k = static_cast<size_t>(iy) * g.info.width + static_cast<size_t>(ix);
  if (k >= g.data.size()) return -2;
  return static_cast<int>(g.data[k]);
}

bool unseen(const Cls c)
{
  return c == Cls::UNKNOWN || c == Cls::SHADOW || c == Cls::OFF;
}
}  // namespace

Result measure(
  const nav_msgs::msg::OccupancyGrid * grid, const rclcpp::Time & now, const std::vector<lanelet::ConstLanelets> & chains,
  const geometry_msgs::msg::Pose & ego, const double rear_overhang, const std::vector<Obj> & objs)
{
  const auto & p = param();
  Result r;
  const int n_cells = static_cast<int>(std::floor(p.range / p.cell + 1e-6));
  r.cells = n_cells;
  if (grid == nullptr) {
    r.why = "no occupancy grid";
    return r;
  }
  r.grid_age = (now - rclcpp::Time(grid->header.stamp, now.get_clock_type())).seconds();
  if (grid->header.frame_id != "map") {
    r.why = "grid frame " + grid->header.frame_id + " (not map)";
    return r;
  }
  if (r.grid_age > p.max_age || r.grid_age < -1.0) {
    char b[64];
    std::snprintf(b, sizeof(b), "grid %.2f s old", r.grid_age);
    r.why = b;
    return r;
  }
  if (chains.empty()) {
    r.why = "no target lane";
    return r;
  }
  const double eyaw = yaw_of(ego.orientation);
  const double ec = std::cos(eyaw), es = std::sin(eyaw);
  // the top lidar (base_link 0.43, 0) and ego's rear bumper
  const double Lx = ego.position.x + ec * 0.43, Ly = ego.position.y + es * 0.43;
  const double Rx = ego.position.x - ec * rear_overhang, Ry = ego.position.y - es * rear_overhang;
  std::vector<Chain> cs;
  std::vector<double> s_rear;  // ego's rear bumper projected on each chain
  for (const auto & ch : chains) {
    cs.push_back(build_chain(ch));
    s_rear.push_back(cs.back().x.size() >= 2 ? project(cs.back(), Rx, Ry) : -1e9);
  }
  // each object: footprint, and whether it is an occluder (>= 0.9 m tall, behind the top lidar). keepright-3 (the 164-car check,
  // 24 Nov 14:38:22 / 14:42:00 / 14:44:36): a moving tracked car in the target lane does NOT make the lane behind it seen (a hidden
  // car 36-58 m back closed behind each of them): it is an occluder like any other and the view ends behind it
  struct O
  {
    Quad box;     // footprint + 0.3 m
    Quad shade;   // footprint (occluder)
    bool occluder{false};
    std::string id;
  };
  std::vector<O> os;
  for (const auto & o : objs) {
    const double ex = ec * (o.pose.position.x - ego.position.x) + es * (o.pose.position.y - ego.position.y);
    const double ey = -es * (o.pose.position.x - ego.position.x) + ec * (o.pose.position.y - ego.position.y);
    if (ex > 5.0 || std::hypot(ex, ey) > p.range + 20.0) continue;
    O x;
    x.box = quad(o, 0.3);
    x.shade = quad(o, 0.0);
    x.id = o.id;
    x.occluder = o.h >= 0.9 && ex < 0.43;
    os.push_back(x);
  }
  double first = p.range;
  std::string why_first;
  int seen_min = n_cells;
  for (size_t k = 0; k < cs.size(); ++k) {
    const auto & c = cs[k];
    ++r.branches;
    const double s_e = s_rear[k];
    int seen = 0;
    std::string why;
    double fu = p.range;
    for (int ci = 0; ci < n_cells; ++ci) {
      bool cell_ok = true;
      std::string cell_why;
      for (double off = 0.25; off < p.cell; off += 0.5) {
        const double s = s_e - p.cell * ci - off;
        std::vector<Cls> row;
        std::vector<std::pair<double, double>> pts;
        if (s < 0.0 || s > c.s.back()) {
          row.assign(2, Cls::OFF);
          double qx = Rx, qy = Ry;
          pts.assign(2, {qx, qy});
          if (cell_why.empty()) cell_why = "no mapped lane behind";
        } else {
          double qx, qy, tx, ty;
          int li;
          at(c, s, qx, qy, tx, ty, li);
          const auto & ll = chains[k][static_cast<size_t>(li)];
          const double wl = dist_ls(ll.leftBound2d(), qx, qy), wr = dist_ls(ll.rightBound2d(), qx, qy);
          const double lo = -(wr - p.edge), hi = wl - p.edge;  // lateral offsets (left +)
          const int n = std::max(2, static_cast<int>(std::ceil((hi - lo) / 0.5)) + 1);
          for (int j = 0; j < n; ++j) {
            const double l = lo + (hi - lo) * j / (n - 1);
            const double px = qx - ty * l, py = qy + tx * l;
            Cls cl;
            std::string sw;
            {
              bool in_obj = false, shadow = false;
              for (const auto & o : os) {
                if (inside(o.box, px, py)) {
                  in_obj = true;
                  break;
                }
              }
              if (!in_obj) {
                for (const auto & o : os) {
                  if (o.occluder && ray_hits(o.shade, Lx, Ly, px, py)) {
                    shadow = true;
                    sw = "shadow of " + o.id.substr(0, 6);
                    break;
                  }
                }
              }
              if (in_obj) {
                cl = Cls::OBJECT;
              } else if (shadow) {
                cl = Cls::SHADOW;
              } else {
                const int v = grid_value(*grid, px, py);
                if (v == -2) {
                  cl = Cls::OFF;
                  sw = "off the grid";
                } else if (v >= 0 && v <= p.free_max) {
                  cl = Cls::FREE;
                } else if (v >= p.occ_min) {
                  cl = Cls::UNTRACKED;
                  sw = "an untracked return";
                } else {
                  cl = Cls::UNKNOWN;
                  sw = "no fresh lidar evidence";
                }
              }
            }
            row.push_back(cl);
            pts.emplace_back(px, py);
            if (cell_why.empty() && !sw.empty() && cl != Cls::FREE) cell_why = sw;
          }
        }
        bool row_ok = true;
        for (size_t j = 0; j < row.size(); ++j) {
          if (row[j] == Cls::UNTRACKED) row_ok = false;
          if (j > 0 && unseen(row[j]) && unseen(row[j - 1])) row_ok = false;
        }
        if (!row_ok) cell_ok = false;
        if (p.markers > 0) {
          for (size_t j = 0; j < row.size(); ++j) r.samples.push_back({pts[j].first, pts[j].second, row[j]});
        }
      }
      if (!cell_ok) {
        fu = p.cell * ci;
        why = cell_why.empty() ? "unseen" : cell_why;
        break;
      }
      ++seen;
    }
    if (fu < first) {
      first = fu;
      why_first = why;
    }
    seen_min = std::min(seen_min, seen);
  }
  r.first_unseen = first;
  r.cells_seen = seen_min;
  r.view = std::max(0.0, first - p.margin);
  r.why = why_first.empty() ? "seen to the meter's range" : why_first;
  return r;
}

namespace
{
std::mutex & end_mtx()
{
  static std::mutex m;
  return m;
}
std::chrono::steady_clock::time_point & last_end()
{
  static std::chrono::steady_clock::time_point t{};
  return t;
}
}  // namespace

double since_last_end()
{
  std::lock_guard<std::mutex> lk(end_mtx());
  if (last_end().time_since_epoch().count() == 0) return 1e9;
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - last_end()).count();
}
void note_end()
{
  std::lock_guard<std::mutex> lk(end_mtx());
  last_end() = std::chrono::steady_clock::now();
}

State & state(const void * inst)
{
  static std::unordered_map<const void *, State> m;
  return m[inst];
}

const KruParam & kru_param()
{
  static const KruParam p = [] {
    KruParam r;
    if (const char * e = std::getenv("NERO_LC_KR_UTURN"); e != nullptr && *e != '\0') {
      int on = 0, slow = 1, far = 1;
      double win = r.win_s, wait = r.wait_s, fit = r.fit_s;
      std::sscanf(e, "%d,%lf,%lf,%d,%lf,%d", &on, &win, &wait, &slow, &fit, &far);
      r.on = on > 0 && param().src == 1;
      r.win_s = std::clamp(win, 0.0, 600.0);
      r.wait_s = std::clamp(wait, 0.0, r.win_s);
      r.slow = slow > 0;
      r.fit_s = std::clamp(fit, -2.0, 10.0);
      r.far = far > 0;
      if (on > 0) {
        RCLCPP_INFO(
          rclcpp::get_logger("lane_change"),
          "[NERO_LC_KR_UTURN] %s: for %.0f s after a U-turn the keep-right change is requested lamp first (lane centre kept, the lean "
          "after the gate passed %.1f s, the crossing on the gate every cycle), a wait ends after %.0f s; below %.1f m/s the gate %s; "
          "ku5: a lean only while lean + crossing + %.1f s fit before the next junction, a wait ends in order (the lean back by its "
          "ramp, then the lamp off), %.0f s end a wait only on an unseen-view hold (not on a seen car that is passing), one lamp-first "
          "request per exit, a car behind the start of the target lanes %s",
          r.on ? "on" : "OFF (needs NERO_LC_KEEP_RIGHT_GATE field 5 = 1, the meter)", r.win_s, param().steady_s, r.wait_s,
          param().v_min, r.slow ? "passes only with the rear view >= S_crit + the request margin" : "holds as before", r.fit_s,
          r.wait_s, r.far ? "is placed where it is (far 1)" : "reads at that start as on the car (far 0)");
      }
    }
    return r;
  }();
  return p;
}

Kru & kru()
{
  static Kru k;
  return k;
}

bool kru_open(const double now)
{
  const auto & k = kru();
  return kru_param().on && k.t_exit >= 0.0 && now >= k.t_exit && now - k.t_exit <= kru_param().win_s;
}

KruInst & kru_inst(const void * inst)
{
  static std::unordered_map<const void *, KruInst> m;
  return m[inst];
}

rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr & marker_pub()
{
  static rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr p;
  return p;
}

void publish_markers(
  const Result & r, const geometry_msgs::msg::Pose & ego, const rclcpp::Time & now, const double need,
  const std::string & verdict, const State * st)
{
  auto & pub = marker_pub();
  if (!pub || param().markers <= 0) return;
  static rclcpp::Time last(0, 0, now.get_clock_type());
  if ((now - last).seconds() < 0.09 && (now - last).seconds() >= 0.0) return;
  last = now;
  visualization_msgs::msg::MarkerArray ma;
  visualization_msgs::msg::Marker pts;
  pts.header.frame_id = "map";
  pts.header.stamp = now;
  pts.ns = "nero_rear_meter";
  pts.id = 0;
  pts.type = visualization_msgs::msg::Marker::POINTS;
  pts.action = visualization_msgs::msg::Marker::ADD;
  pts.scale.x = pts.scale.y = 0.35;
  pts.pose.orientation.w = 1.0;
  pts.lifetime = rclcpp::Duration::from_seconds(0.5);
  for (const auto & s : r.samples) {
    geometry_msgs::msg::Point q;
    q.x = s.x;
    q.y = s.y;
    q.z = ego.position.z + 0.2;
    std_msgs::msg::ColorRGBA c;
    c.a = 0.85f;
    switch (s.c) {
      case Cls::FREE: c.r = 0.1f; c.g = 0.85f; c.b = 0.2f; break;       // seen: green
      case Cls::OBJECT: c.r = 0.2f; c.g = 0.5f; c.b = 1.0f; break;      // tracked object: blue
      case Cls::COVERED: c.r = 0.5f; c.g = 0.8f; c.b = 1.0f; break;     // covered: light blue
      case Cls::UNKNOWN: c.r = 0.95f; c.g = 0.15f; c.b = 0.1f; break;   // unseen: red
      case Cls::UNTRACKED: c.r = 1.0f; c.g = 0.0f; c.b = 1.0f; break;   // untracked return: magenta
      case Cls::SHADOW: c.r = 0.55f; c.g = 0.1f; c.b = 0.1f; break;     // shadow: dark red
      default: c.r = 0.5f; c.g = 0.5f; c.b = 0.5f; break;               // off: grey
    }
    pts.points.push_back(q);
    pts.colors.push_back(c);
  }
  ma.markers.push_back(pts);
  visualization_msgs::msg::Marker t;
  t.header = pts.header;
  t.ns = "nero_rear_meter";
  t.id = 1;
  t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  t.action = visualization_msgs::msg::Marker::ADD;
  t.pose = ego;
  t.pose.position.z += 3.0;
  t.scale.z = 1.0;
  t.color.a = 1.0f;
  t.color.r = verdict.empty() ? 0.2f : 1.0f;
  t.color.g = verdict.empty() ? 1.0f : 0.6f;
  t.color.b = 0.2f;
  t.lifetime = rclcpp::Duration::from_seconds(0.5);
  char b[320];
  std::snprintf(
    b, sizeof(b), "rear view %.0f m (need %.0f m)%s%s%s", r.view, need, verdict.empty() ? " -> keep right OK" : "\nheld: ",
    verdict.c_str(),
    st == nullptr ? ""
                  : (st->returning ? "\nDRIFT GIVEN BACK, lamp off"
                                   : (st->taken ? "\nlamp + drift to the line" : "")));
  t.text = b;
  ma.markers.push_back(t);
  pub->publish(ma);
}
}  // namespace autoware::behavior_path_planner::nero_kr
