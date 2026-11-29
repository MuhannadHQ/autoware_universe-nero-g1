// NERO_LC_WAIT_FAST=<mode> (lcwaitcost job 2026-11-27, QUEUE LCWAITCOST-1127 / LCLD): the lane change's candidate search while
// it waits at a lane end beside a stream (every candidate unsafe, every one built and checked each cycle) cost 50-110 ms of
// behavior_path_planner's 100 ms cycle at the car's CPU load (sim ls_lc dense, 4 hogs: p95 83 ms, max 113 ms; no load 12 ms of
// thread CPU per cycle). Profiled (research build, -DNERO_LC_PROF2): no single hot spot; the planning container made ~100-260 k
// extra heap allocations per cycle: deep copies of whole paths and candidates that the search throws away. With the switch
// the SAME values are produced without those copies (a moved value, a reference, or one computation shared by the candidates
// of one search): the candidates, their order, every safety verdict, the chosen path and the stop point are the base's.
//   0 / unset = the car (the base code paths, untouched);
//   1 = fast;
//   2 = fast + check: every shared or rebuilt value is also computed the base way and compared field by field (operator== on
//       the messages); the counters are printed every 10 s ([NERO_LC_WAIT_FAST] ... mismatch 0 = exact).
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_WAIT_FAST_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_WAIT_FAST_HPP_

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace nero_wait_fast
{
inline int mode()
{
  static const int m = [] {
    const char * v = std::getenv("NERO_LC_WAIT_FAST");
    const int r = (v != nullptr && *v != '\0') ? std::atoi(v) : 0;
    if (r > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_WAIT_FAST] %d: the candidate search without deep copies%s", r,
        r == 2 ? " + check (every shared value also computed the base way and compared)" : "");
    }
    return r;
  }();
  return m;
}

struct Stats
{
  uint64_t seg_calls{0}, seg_mismatch{0};          // get_prepare_segment built from the clipped range only
  uint64_t cl_calls{0}, cl_hits{0}, cl_mismatch{0};  // target-lane centerline shared by the candidates of one search
  uint64_t arc_calls{0}, arc_hits{0}, arc_mismatch{0};  // arc coordinates of a lane-changing start on the target lanes
  uint64_t obj_paths_mismatch{0};                    // is_colliding: the object's predicted paths by reference
  uint64_t idx_calls{0}, idx_hits{0}, idx_mismatch{0};  // ego's segment index on the previous path, shared within one search
  uint64_t tl_calls{0}, tl_mismatch{0};               // arc length from a lane-changing start to the target lanelet
  uint64_t searches{0};
};
inline Stats & stats()
{
  static Stats s;
  return s;
}
// a new search (get_lane_change_paths / generate_frenet_candidates): shared values never outlive it
inline uint64_t & generation()
{
  static uint64_t g = 0;
  return g;
}
inline void new_search()
{
  ++generation();
  ++stats().searches;
}
// set while a search runs (get_lane_change_paths): values keyed by a data pointer are shared only then
inline bool & in_search()
{
  static thread_local bool b = false;
  return b;
}
struct SearchScope
{
  bool prev;
  SearchScope() : prev(in_search()) { in_search() = true; }
  ~SearchScope() { in_search() = prev; }
};
// isLaneChangePathSafe in check mode runs the base body (force_base) and then the fast one (inner): both nested calls skip the check
inline bool & rss_force_base()
{
  static thread_local bool b = false;
  return b;
}
inline bool & rss_inner()
{
  static thread_local bool b = false;
  return b;
}
struct RssStats
{
  uint64_t calls{0}, mismatch{0}, coll_calls{0}, coll_hits{0}, coll_mismatch{0};
};
inline RssStats & rss_stats()
{
  static RssStats s;
  return s;
}
inline void maybe_print()
{
  if (mode() != 2) return;
  static double last = 0.0;
  const double now =
    std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (now - last < 10.0) return;
  last = now;
  const auto & s = stats();
  RCLCPP_INFO(
    rclcpp::get_logger("lane_change"),
    "[NERO_LC_WAIT_FAST] check: searches %lu | prepare segments %lu mismatch %lu | centerlines %lu shared %lu mismatch %lu | "
    "arc coords %lu shared %lu mismatch %lu | object paths mismatch %lu | ego segment index %lu shared %lu mismatch %lu | "
    "arc to target lanelet %lu mismatch %lu",
    static_cast<unsigned long>(s.searches), static_cast<unsigned long>(s.seg_calls),
    static_cast<unsigned long>(s.seg_mismatch), static_cast<unsigned long>(s.cl_calls),
    static_cast<unsigned long>(s.cl_hits), static_cast<unsigned long>(s.cl_mismatch),
    static_cast<unsigned long>(s.arc_calls), static_cast<unsigned long>(s.arc_hits),
    static_cast<unsigned long>(s.arc_mismatch), static_cast<unsigned long>(s.obj_paths_mismatch),
    static_cast<unsigned long>(s.idx_calls), static_cast<unsigned long>(s.idx_hits), static_cast<unsigned long>(s.idx_mismatch),
    static_cast<unsigned long>(s.tl_calls), static_cast<unsigned long>(s.tl_mismatch));
  const auto & r = rss_stats();
  RCLCPP_INFO(
    rclcpp::get_logger("lane_change"),
    "[NERO_LC_WAIT_FAST] check: RSS calls %lu (base body vs fast body: verdict + every debug entry) mismatch %lu | "
    "is_colliding (fast body) %lu replayed %lu",
    static_cast<unsigned long>(r.calls), static_cast<unsigned long>(r.mismatch), static_cast<unsigned long>(r.coll_calls),
    static_cast<unsigned long>(r.coll_hits));
}
}  // namespace nero_wait_fast

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_WAIT_FAST_HPP_
