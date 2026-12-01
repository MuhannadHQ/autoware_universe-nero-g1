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

// NERO_LC_TAIL_LAZY=<mode> (lcjitter job 2026-11-28, QUEUE LCWAITCOST2-1127 (a)): in the path-shifter regime of a lane-end
// wait every candidate of the search (up to 36 a cycle) carried the target lane's reference for forward_path_length (300 m,
// ~300 centerline points at the car's 1 m centerline resolution) beyond its lane-changing end: resampled, copied through the
// PathShifter, given lane ids by a nearest search per point, combined with the prepare segment and walked by the
// footprint-vs-target-bound check, for candidates that are all unsafe and thrown away. With the switch a candidate is built
// WITHOUT that tail (its points up to a cut a few metres past the lane-changing end are the base's, bit for bit) and the
// tail is appended only to the candidates that leave the search (the forced / safe one, the ones the debug markers draw).
// The tail itself is the same for every candidate on the same target-lane centerline (the reference there is the
// centerline's own points, untouched by the shift): it is computed once per centerline ("canon") and kept across cycles
// while the centerline's content stays identical. Design, every reader of a candidate with its bound, and the exactness
// argument: /work/ahmed/lcjitter/research/fable/TAIL.md.
//   0 / unset = the car (the base code path, untouched);
//   1 = lazy;
//   2 = check: every candidate is built both ways and the BASE one is used and decides; compared bit for bit: the lazy
//       candidate's points against the base's (as built, and with its tail appended), the safety check's outcome on both
//       (safe / unsafe / the exception's text, every debug entry); counters every 10 s and a total at exit (stderr),
//       tag [NERO_LC_TAIL_LAZY].
// Needs NERO_LC_WAIT_FAST >= 1 (the centerline shared by the candidates of one search); without it the switch is off.
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_TAIL_LAZY_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_TAIL_LAZY_HPP_

#include "autoware/behavior_path_lane_change_module/utils/nero_wait_fast.hpp"

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <ctime>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>

namespace autoware::behavior_path_planner::utils::lane_change::nero_tail_lazy
{
// NERO_LC_BUSY_SEARCH 2nd field (lclate-2 2026-11-30, scene.cpp): > 0 = the longest lane-changing length of the prepare segment being
// searched: a lazy candidate's target-lane reference then ends at s_start + this + forward_path_length (the segment's longest) instead
// of its own length, so the candidates of one segment share one centerline and one canon (as they do near the lane end, where the
// lane end clamps every s_end alike). Set by the search for that segment only; -1 = the base.
inline double & seg_lc_len()
{
  static thread_local double v = -1.0;
  return v;
}
inline int mode()
{
  static const int m = [] {
    const char * v = std::getenv("NERO_LC_TAIL_LAZY");
    int r = (v != nullptr && *v != '\0') ? std::atoi(v) : 0;
    if (r < 0 || r > 2) r = 0;
    if (r > 0 && nero_wait_fast::mode() <= 0) {
      RCLCPP_WARN(
        rclcpp::get_logger("lane_change"), "[NERO_LC_TAIL_LAZY] %d ignored: it needs NERO_LC_WAIT_FAST >= 1", r);
      r = 0;
    }
    if (r > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_TAIL_LAZY] %d: path-shifter candidates built without the target-lane tail beyond the lane-changing end; "
        "the tail appended to the candidates that leave the search%s",
        r, r == 2 ? " + check (the base candidate decides; both compared bit for bit)" : "");
    }
    return r;
  }();
  return m;
}

struct Stats
{
  // the search
  uint64_t searches{0}, cands{0}, heads{0};
  // a candidate built the base way instead (and why)
  uint64_t full_irregular{0}, full_short{0}, full_guard{0}, full_removed{0}, full_other{0};
  // a lazy candidate given its tail before the safety check (the check may not run on the cut path) and why
  uint64_t cert_fail{0}, cert_nearest{0}, cert_ego{0}, cert_arc{0}, cert_passed{0}, cert_queue{0}, cert_delay{0},
    cert_along{0}, cert_short{0};
  // tails appended after the check: the candidates the debug markers draw / the forced one, the safe one
  uint64_t done_keep{0}, done_accept{0};
  // the canonical tail per centerline: built, reused from an earlier search (content identical), found changed
  uint64_t canon_built{0}, canon_kept{0}, canon_changed{0}, bound_built{0}, bound_tail_calls{0};
  // check mode
  uint64_t chk_cands{0}, chk_exc{0}, chk_head{0}, chk_full{0}, chk_verdicts{0}, chk_verdict{0}, chk_debug{0},
    chk_canon{0}, chk_canon_n{0};
  std::chrono::steady_clock::time_point last{};
  ~Stats()
  {
    if (searches == 0) return;
    print_total(stderr);
  }
  void print_total(FILE * f) const
  {
    std::fprintf(
      f,
      "[NERO_LC_TAIL_LAZY] total: searches %lu candidates %lu lazy %lu | built the base way: centerline %lu short tail %lu "
      "nearest guard %lu points removed %lu other %lu | tail before the check %lu (nearest %lu ego %lu arc %lu passed %lu "
      "queue %lu delay %lu along-path %lu short %lu) | tail after the check: kept %lu safe %lu | canon built %lu reused %lu "
      "changed %lu bound flags %lu | check: candidates %lu MISMATCH exception %lu points %lu with-tail %lu | verdicts %lu "
      "MISMATCH verdict %lu debug %lu | canon rechecks %lu MISMATCH %lu\n",
      ul(searches), ul(cands), ul(heads), ul(full_irregular), ul(full_short), ul(full_guard), ul(full_removed),
      ul(full_other), ul(cert_fail), ul(cert_nearest), ul(cert_ego), ul(cert_arc), ul(cert_passed), ul(cert_queue),
      ul(cert_delay), ul(cert_along), ul(cert_short), ul(done_keep), ul(done_accept), ul(canon_built), ul(canon_kept),
      ul(canon_changed), ul(bound_built), ul(chk_cands), ul(chk_exc), ul(chk_head), ul(chk_full), ul(chk_verdicts),
      ul(chk_verdict), ul(chk_debug), ul(chk_canon_n), ul(chk_canon));
  }
  static unsigned long ul(const uint64_t v) { return static_cast<unsigned long>(v); }
  uint64_t mismatches() const { return chk_exc + chk_head + chk_full + chk_verdict + chk_debug + chk_canon; }
};
inline Stats & stats()
{
  static Stats s;
  return s;
}
inline void maybe_print()
{
  auto & s = stats();
  const auto now = std::chrono::steady_clock::now();
  if (now - s.last < std::chrono::seconds(10)) return;
  s.last = now;
  RCLCPP_INFO(
    rclcpp::get_logger("lane_change"),
    "[NERO_LC_TAIL_LAZY] searches %lu candidates %lu lazy %lu | base way: centerline %lu short %lu guard %lu removed %lu "
    "other %lu | tail before the check %lu (nearest %lu ego %lu arc %lu passed %lu queue %lu delay %lu along %lu short %lu) "
    "| tail after: kept %lu safe %lu | canon built %lu reused %lu changed %lu | check: candidates %lu verdicts %lu "
    "MISMATCHES %lu (exception %lu points %lu with-tail %lu verdict %lu debug %lu canon %lu)",
    Stats::ul(s.searches), Stats::ul(s.cands), Stats::ul(s.heads), Stats::ul(s.full_irregular), Stats::ul(s.full_short),
    Stats::ul(s.full_guard), Stats::ul(s.full_removed), Stats::ul(s.full_other), Stats::ul(s.cert_fail),
    Stats::ul(s.cert_nearest), Stats::ul(s.cert_ego), Stats::ul(s.cert_arc), Stats::ul(s.cert_passed),
    Stats::ul(s.cert_queue), Stats::ul(s.cert_delay), Stats::ul(s.cert_along), Stats::ul(s.cert_short),
    Stats::ul(s.done_keep), Stats::ul(s.done_accept), Stats::ul(s.canon_built), Stats::ul(s.canon_kept),
    Stats::ul(s.canon_changed), Stats::ul(s.chk_cands), Stats::ul(s.chk_verdicts), Stats::ul(s.mismatches()),
    Stats::ul(s.chk_exc), Stats::ul(s.chk_head), Stats::ul(s.chk_full), Stats::ul(s.chk_verdict), Stats::ul(s.chk_debug),
    Stats::ul(s.chk_canon));
}

// research builds only (-DNERO_LC_PROF2, tools/build_fb.sh PROF=1): thread CPU per part of the path-shifter search, printed at
// exit; compiled out otherwise
#ifdef NERO_LC_PROF2
struct Prof
{
  enum Part { base_build, base_check, lazy_build, canon, bound_flags, cert, lazy_check, append, n_parts };
  double ms[n_parts]{};
  uint64_t calls[n_parts]{};
  // laps inside nero_lazy_candidate_path
  enum Lap { l_prelude, l_canon, l_arcs, l_resample, l_endpose, l_shiftline, l_shifter, l_ids, l_combine, n_laps };
  double lap_ms[n_laps]{};
  uint64_t lap_n[n_laps]{};
  timespec lap_t{};
  void lap_begin() { clock_gettime(CLOCK_THREAD_CPUTIME_ID, &lap_t); }
  void lap(const Lap l)
  {
    timespec t1{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t1);
    lap_ms[l] += (static_cast<double>(t1.tv_sec - lap_t.tv_sec) + 1e-9 * static_cast<double>(t1.tv_nsec - lap_t.tv_nsec)) * 1e3;
    ++lap_n[l];
    lap_t = t1;
  }
  ~Prof()
  {
    const char * lap_names[n_laps] = {"prelude", "canon lookup", "arcs", "resample", "end pose",
                                      "shift line", "shifter",      "ids",  "combine"};
    for (int i = 0; i < n_laps; ++i) {
      if (lap_n[i] == 0) continue;
      std::fprintf(
        stderr, "[NERO_LC_TAIL_LAZY] prof lazy_build / %s: %lu, %.1f ms, %.1f us each\n", lap_names[i],
        static_cast<unsigned long>(lap_n[i]), lap_ms[i], 1e3 * lap_ms[i] / static_cast<double>(lap_n[i]));
    }
    const char * names[n_parts] = {"base_build", "base_check", "lazy_build", "canon",
                                   "bound_flags", "cert",      "lazy_check", "append"};
    for (int i = 0; i < n_parts; ++i) {
      if (calls[i] == 0) continue;
      std::fprintf(
        stderr, "[NERO_LC_TAIL_LAZY] prof %s: %lu calls, %.1f ms, %.1f us each\n", names[i],
        static_cast<unsigned long>(calls[i]), ms[i], 1e3 * ms[i] / static_cast<double>(calls[i]));
    }
  }
};
inline Prof & prof()
{
  static Prof p;
  return p;
}
struct ProfScope
{
  Prof::Part part;
  timespec t0{};
  explicit ProfScope(const Prof::Part p) : part(p) { clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t0); }
  ~ProfScope()
  {
    timespec t1{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t1);
    prof().ms[part] += (static_cast<double>(t1.tv_sec - t0.tv_sec) + 1e-9 * static_cast<double>(t1.tv_nsec - t0.tv_nsec)) * 1e3;
    ++prof().calls[part];
  }
};
#define NERO_TAIL_PROF(part) \
  const ::autoware::behavior_path_planner::utils::lane_change::nero_tail_lazy::ProfScope nero_tail_prof_##part( \
    ::autoware::behavior_path_planner::utils::lane_change::nero_tail_lazy::Prof::part);
#define NERO_TAIL_LAP_BEGIN ::autoware::behavior_path_planner::utils::lane_change::nero_tail_lazy::prof().lap_begin();
#define NERO_TAIL_LAP(l) \
  ::autoware::behavior_path_planner::utils::lane_change::nero_tail_lazy::prof().lap( \
    ::autoware::behavior_path_planner::utils::lane_change::nero_tail_lazy::Prof::l);
#else
#define NERO_TAIL_PROF(part)
#define NERO_TAIL_LAP_BEGIN
#define NERO_TAIL_LAP(l)
#endif

// the canonical tail of one target-lane centerline (defined in utils/path.cpp)
struct Canon;

// what the search keeps beside a candidate: whether it was built without its tail and where the tail comes from
struct Info
{
  bool head{false};              // the candidate's paths end at the cut (canon knot j_cut - 1 is their last point)
  std::shared_ptr<Canon> canon;  // set for every candidate built the lazy way (also after its tail was appended)
  size_t j_cut{0};               // the tail = canon's points [j_cut, end)
  size_t guard{0};               // the candidate's last <guard> points are canon knots [j_cut - guard, j_cut)
  size_t n_shifted_head{0};      // points of shifted_path.path as built (before the tail)
  size_t n_path_head{0};         // points of path as built
  size_t n_canon_suffix{0};      // NERO_LC_TAIL_BOUND: the last points of shifted_path.path as built that are canon knots
                                 // [j_cut - n_canon_suffix, j_cut) (the guard knots checked equal + the knots appended to the cut)
  const char * why{""};          // built the base way: the reason
};
}  // namespace autoware::behavior_path_planner::utils::lane_change::nero_tail_lazy

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_TAIL_LAZY_HPP_
