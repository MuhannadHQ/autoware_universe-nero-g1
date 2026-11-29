// NERO_LC_COLL_FAST=<mode> (lcwaitcost3 job 2026-11-28, QUEUE LCWAITCOST3-1128; /work/ahmed/lcwaitcost3/research/fable/COLL.md):
// the lane change's per-candidate safety check (NormalLaneChange::is_colliding and the RSS polygons under it) cheaper, with the
// SAME verdicts and the SAME debug entries. At a lane-end wait beside a dense stream the check ran ~60-70 is_colliding bodies per
// cycle at ~40 us each (sim ls_lc dense, research run 1128-035531: 2.6-3.3 ms of thread CPU per cycle, ~x3.9 at the car's load).
// Six parts, each a drop-in for one piece of the base:
//   (1) the RSS polygon pair of one (ego pose, object pose) step: when a separating axis with >= 1 mm of clearance proves the
//       extended polygons apart, the base's boost::geometry::intersects is false and the polygons are not built (the three debug
//       fields the base writes while building them are written for the last such step of the call, by the base's own functions);
//       needs NERO_LC_RSS_FAST=1 (the port of #13059 the car runs: the step loop lives there);
//   (2) "is a collided polygon in the current / target lanes" (boost::geometry::disjoint against the lanes polygon) answered once
//       per bit-identical polygon and lanes polygon within one candidate search (the candidates of a search collide with the same
//       object steps) or, outside a search, one safety check;
//   (3) is_colliding's verdict is "some collided polygon lies in the current or the target lanes": the step loop stops at the
//       first collided polygon that does (the later steps cannot change the verdict; of them the base keeps only the three debug
//       fields of the last step that builds an extended polygon: written from that step, found from the end). Needs
//       NERO_LC_RSS_FAST=1 too; not on NERO_LC_MULTI_STAND_PREPARE's split check (its three polygon lists are merged first);
//   (4) with (1): the proof made from ego's interpolated pose alone (its footprint corners by plain arithmetic), before the base's
//       first test (the plain polygons, proven apart too: by the same axis when the object is in front, by a second pair of axes
//       when it is not), so a step proven apart builds no ego footprint polygon (to_footprint: four tf2 transforms and a heap
//       polygon per ego prediction and time);
//   (5) isLaneChangePathSafe's R79 / gap-ahead blocks: autoware_utils::to_hex_string(uuid) (a std::stringstream per call) kept per
//       uuid (about four conversions per target-lane car and candidate; the keys of the per-car histories and log throttles);
//   (6) the same blocks' "has ego's footprint left its lanes" test (utils::isEgoWithinOriginalLane: per footprint point the
//       distance to the lanes polygon, a few hundred edges; ~10 poses per candidate): a point within the measured clearance (less
//       1 mm) of an earlier point the base found covered is covered; the footprint's closing point is its first point.
//   0 / unset = the base code paths, untouched;
//   1 = fast;
//   2 = check: the base decides; every call of (1) is also made the fast way on a copy and the polygons + the whole debug entry
//       compared bit for bit, every shared answer of (2) recomputed; counters every 10 s ([NERO_LC_COLL_FAST] ... MISMATCHES n) and
//       a "total:" line at exit.
// Second field (NERO_LC_COLL_FAST=<mode>,<parts>): a bit mask of the parts (1 = part (1), 2 = part (2), 4 = part (3), 8 = part (4), 16 = part (5), 32 = part (6)); absent = 63.
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_COLL_FAST_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_COLL_FAST_HPP_

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#ifdef NERO_LC_COLL_PROF
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include <x86intrin.h>
#endif

namespace nero_coll_fast
{
struct Config
{
  int mode{0};
  int parts{63};
};
inline const Config & config()
{
  static const Config c = [] {
    Config r;
    const char * v = std::getenv("NERO_LC_COLL_FAST");
    if (v != nullptr && *v != '\0') {
      std::sscanf(v, "%d,%d", &r.mode, &r.parts);
      if (r.mode < 0 || r.mode > 2) r.mode = 0;
      if (r.parts < 1 || r.parts > 63) r.parts = 63;
    }
    if (r.mode > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_COLL_FAST] %d (parts %d): the safety check's RSS polygon pairs skipped when a separating axis proves them apart; "
        "the collided-polygon-in-lanes test shared within one search; the step loop stops at the first collided polygon in the lanes; "
        "uuid strings kept; lane-leave points inside a known-inside disc not measured again%s",
        r.mode, r.parts, r.mode == 2 ? " + check mode (the base decides, the fast result compared bit for bit)" : "");
    }
    return r;
  }();
  return c;
}
inline int mode() { return config().mode; }
inline bool part_pairs() { return config().mode > 0 && (config().parts & 1) != 0; }
inline bool part_lanes() { return config().mode > 0 && (config().parts & 2) != 0; }
inline bool part_early() { return config().mode > 0 && (config().parts & 4) != 0; }
inline bool part_lazy() { return config().mode > 0 && (config().parts & 9) == 9; }
inline bool part_hex() { return config().mode > 0 && (config().parts & 16) != 0; }
inline bool part_leave() { return config().mode > 0 && (config().parts & 32) != 0; }

struct Stats
{
  // (1) the RSS polygon pairs
  uint64_t calls{0}, steps{0}, apart{0}, exact{0}, owed{0};
  uint64_t why_empty{0}, why_quat{0}, why_front{0}, why_close{0};  // exact steps: why the proof did not apply
  uint64_t early{0}, early_steps{0};  // (3) verdicts known before the end of the loop, steps not walked forward
  uint64_t checked{0}, mm_polys{0}, mm_debug{0}, mm_verdict{0};
  // (2) the collided-polygon-in-lanes test
  uint64_t lanes_tests{0}, lanes_shared{0}, lanes_base{0}, lanes_checked{0}, mm_lanes{0};
  // (5) uuid hex strings
  uint64_t hex_calls{0}, hex_shared{0}, hex_checked{0}, mm_hex{0};
  // (6) lane-leave tests
  uint64_t leave_calls{0}, leave_points{0}, leave_repeat{0}, leave_anchor{0}, leave_anchors{0}, leave_checked{0}, mm_leave{0};
  std::chrono::steady_clock::time_point last{};
  static unsigned long ul(const uint64_t v) { return static_cast<unsigned long>(v); }
  uint64_t mismatches() const { return mm_polys + mm_debug + mm_lanes + mm_verdict + mm_hex + mm_leave; }
  void print(FILE * f, const char * head) const
  {
    std::fprintf(
      f,
      "[NERO_LC_COLL_FAST] %spolygon-pair calls %lu steps %lu proven apart %lu exact %lu (empty polygon %lu, pose %lu, front "
      "undecided %lu, not apart %lu) debug fields owed %lu | early verdicts %lu (steps left %lu) | in-lanes tests %lu shared %lu "
      "not shareable %lu | uuid strings %lu shared %lu | lane-leave tests %lu points %lu repeated %lu inside an anchor %lu "
      "anchors %lu | check: calls %lu in-lanes %lu uuid %lu lane-leave %lu MISMATCHES %lu (polygons %lu debug %lu verdict %lu "
      "in-lanes %lu uuid %lu lane-leave %lu)\n",
      head, ul(calls), ul(steps), ul(apart), ul(exact), ul(why_empty), ul(why_quat), ul(why_front), ul(why_close), ul(owed),
      ul(early), ul(early_steps), ul(lanes_tests), ul(lanes_shared), ul(lanes_base), ul(hex_calls), ul(hex_shared),
      ul(leave_calls), ul(leave_points), ul(leave_repeat), ul(leave_anchor), ul(leave_anchors), ul(checked), ul(lanes_checked),
      ul(hex_checked), ul(leave_checked), ul(mismatches()), ul(mm_polys), ul(mm_debug), ul(mm_verdict), ul(mm_lanes), ul(mm_hex),
      ul(mm_leave));
  }
  ~Stats()
  {
    if (calls > 0 || lanes_tests > 0 || hex_calls > 0 || checked > 0 || early > 0 || leave_calls > 0) print(stderr, "total: ");
  }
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
  using S = Stats;
  RCLCPP_INFO(
    rclcpp::get_logger("lane_change"),
    "[NERO_LC_COLL_FAST] polygon-pair calls %lu steps %lu proven apart %lu exact %lu (empty polygon %lu, pose %lu, front "
    "undecided %lu, not apart %lu) debug fields owed %lu | early verdicts %lu (steps left %lu) | in-lanes tests %lu shared %lu "
    "not shareable %lu | uuid strings %lu shared %lu | lane-leave tests %lu points %lu repeated %lu inside an anchor %lu "
    "anchors %lu | check: calls %lu in-lanes %lu uuid %lu lane-leave %lu MISMATCHES %lu (polygons %lu debug %lu verdict %lu "
    "in-lanes %lu uuid %lu lane-leave %lu)",
    S::ul(s.calls), S::ul(s.steps), S::ul(s.apart), S::ul(s.exact), S::ul(s.why_empty), S::ul(s.why_quat), S::ul(s.why_front),
    S::ul(s.why_close), S::ul(s.owed), S::ul(s.early), S::ul(s.early_steps), S::ul(s.lanes_tests), S::ul(s.lanes_shared),
    S::ul(s.lanes_base), S::ul(s.hex_calls), S::ul(s.hex_shared), S::ul(s.leave_calls), S::ul(s.leave_points),
    S::ul(s.leave_repeat), S::ul(s.leave_anchor), S::ul(s.leave_anchors), S::ul(s.checked), S::ul(s.lanes_checked),
    S::ul(s.hex_checked), S::ul(s.leave_checked), S::ul(s.mismatches()), S::ul(s.mm_polys), S::ul(s.mm_debug),
    S::ul(s.mm_verdict), S::ul(s.mm_lanes), S::ul(s.mm_hex), S::ul(s.mm_leave));
}

// ---- research timers (only with -DNERO_LC_COLL_PROF: never in a build for the car) ----
#ifdef NERO_LC_COLL_PROF
struct ProfSeg
{
  const char * name{nullptr};
  uint64_t ticks{0}, n{0};
};
struct ProfTable
{
  ProfSeg s[48];
  static double raw_now()  // the kernel's clock (the selftest's LD_PRELOAD shim freezes libc's)
  {
    timespec ts{};
    syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts);
    return static_cast<double>(ts.tv_sec) + 1e-9 * static_cast<double>(ts.tv_nsec);
  }
  uint64_t tsc0{__rdtsc()};
  double t0{raw_now()};
  ~ProfTable()
  {
    const double dt = raw_now() - t0;
    const double ms_per_tick = dt * 1e3 / static_cast<double>(__rdtsc() - tsc0);
    for (const auto & e : s) {
      if (e.name == nullptr || e.n == 0) continue;
      std::fprintf(
        stderr, "[NERO_LC_COLL_PROF] %-22s n %9lu  %10.3f ms  %8.3f us each\n", e.name, static_cast<unsigned long>(e.n),
        static_cast<double>(e.ticks) * ms_per_tick, static_cast<double>(e.ticks) * ms_per_tick * 1e3 / static_cast<double>(e.n));
    }
  }
};
inline ProfTable & prof()
{
  static ProfTable t;
  return t;
}
struct ProfScope
{
  ProfSeg & s;
  uint64_t t0;
  ProfScope(const int i, const char * name) : s(prof().s[i]), t0(__rdtsc()) { s.name = name; }
  ~ProfScope()
  {
    s.ticks += __rdtsc() - t0;
    ++s.n;
  }
};
#define NCF_CAT2(a, b) a##b
#define NCF_CAT(a, b) NCF_CAT2(a, b)
#define NCF_SEG(i, name) const nero_coll_fast::ProfScope NCF_CAT(ncf_scope_, __LINE__)(i, name)
#else
#define NCF_SEG(i, name)
#endif
}  // namespace nero_coll_fast

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_COLL_FAST_HPP_
