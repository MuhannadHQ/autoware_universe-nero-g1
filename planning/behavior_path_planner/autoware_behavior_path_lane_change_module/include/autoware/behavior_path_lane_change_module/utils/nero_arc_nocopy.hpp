// Copyright 2026 Nero. Apache-2.0.
//
// NERO_LC_ARC_NOCOPY (lcwaitcost3, 2026-11-28): autoware_motion_utils' calcLongitudinalOffsetToSegment copies the WHOLE
// points container (removeOverlapPoints(points, seg_idx): every point with its lane-id vector) to read two points, and
// findNearestSegmentIndex / calcSignedArcLength(points, src_point, dst_point) call it up to four times. In the lane change's
// frenet generation calc_limit() does that for every trajectory group against the target lanes' path (~600 points):
// up to 4 x 57 whole-path copies per cycle at a lane-end wait.
//
// The functions here give the same results without the copy, bit for bit:
// - lon_offset_to_segment: the two points the library's overlap removal leaves at seg_idx / seg_idx + 1 (points[seg_idx]
//   and the first later point not within 1e-8 per axis of it) are put in a reused 2-point vector and the LIBRARY's own
//   calcLongitudinalOffsetToSegment is called on it: the same compiled arithmetic on the same values. Every other case (an
//   index out of range, no such later point) calls the library on the original container (its own errors / NaN / logs).
// - find_nearest_segment_index: the library's findNearestIndex, then findNearestSegmentIndex's own branches.
// - signed_arc_length: calcSignedArcLength(points, src_point, dst_point)'s own steps; the segment sum is the library's
//   index overload; the end point's segment and offset can be passed in when they are shared (calc_limit: one end point
//   for every group of a search).
// 0 / unset = the library calls as before. 2 = check: the library value is used, the fast one compared (memcmp).
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_ARC_NOCOPY_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_ARC_NOCOPY_HPP_

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_planning_msgs/msg/path_point_with_lane_id.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace autoware::behavior_path_planner::utils::lane_change::nero_arc
{
using Points = std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId>;

inline int mode()
{
  static const int m = [] {
    const char * v = std::getenv("NERO_LC_ARC_NOCOPY");
    int r = (v != nullptr && *v != '\0') ? std::atoi(v) : 0;
    if (r < 0 || r > 2) r = 0;
    if (r > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("lane_change"),
        "[NERO_LC_ARC_NOCOPY] %d: arc lengths / segment offsets on the target lanes' path without copying it%s", r,
        r == 2 ? " (check mode: the library value is used, the fast one compared)" : "");
    }
    return r;
  }();
  return m;
}

struct Stats
{
  uint64_t calls{0};       // calc_limit distances
  uint64_t offsets{0};     // offsets taken the fast way
  uint64_t fallbacks{0};   // offsets that went to the library (index out of range / overlapping tail)
  uint64_t checked{0};
  uint64_t mismatch{0};
  std::chrono::steady_clock::time_point last{std::chrono::steady_clock::now()};
  ~Stats()
  {
    if (calls > 0) {
      std::fprintf(
        stderr, "[NERO_LC_ARC_NOCOPY] total: distances %lu, fast offsets %lu, library offsets %lu | check: %lu MISMATCH %lu\n",
        static_cast<unsigned long>(calls), static_cast<unsigned long>(offsets), static_cast<unsigned long>(fallbacks),
        static_cast<unsigned long>(checked), static_cast<unsigned long>(mismatch));
    }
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
  RCLCPP_INFO(
    rclcpp::get_logger("lane_change"),
    "[NERO_LC_ARC_NOCOPY] distances %lu, fast offsets %lu, library offsets %lu | check: %lu MISMATCHES %lu",
    static_cast<unsigned long>(s.calls), static_cast<unsigned long>(s.offsets), static_cast<unsigned long>(s.fallbacks),
    static_cast<unsigned long>(s.checked), static_cast<unsigned long>(s.mismatch));
}

// calcLongitudinalOffsetToSegment(points, seg_idx, p) (throw_exception = false) without copying `points`
inline double lon_offset_to_segment(const Points & points, const size_t seg_idx, const geometry_msgs::msg::Point & p)
{
  if (points.empty() || seg_idx >= points.size() - 1) {
    ++stats().fallbacks;
    return autoware::motion_utils::calcLongitudinalOffsetToSegment(points, seg_idx, p);
  }
  // removeOverlapPoints(points, seg_idx) keeps points[0 .. seg_idx] and then every point not within 1e-8 per axis of the
  // last kept one: its element seg_idx + 1 is the first later point not within 1e-8 of points[seg_idx]
  constexpr double eps = 1.0E-08;
  const auto & f = points[seg_idx].point.pose.position;
  size_t j = seg_idx + 1;
  for (; j < points.size(); ++j) {
    const auto & c = points[j].point.pose.position;
    if (!(std::abs(f.x - c.x) < eps && std::abs(f.y - c.y) < eps)) break;
  }
  if (j >= points.size()) {
    ++stats().fallbacks;
    return autoware::motion_utils::calcLongitudinalOffsetToSegment(points, seg_idx, p);
  }
  thread_local Points two(2);
  two[0].point.pose.position = f;
  two[1].point.pose.position = points[j].point.pose.position;
  ++stats().offsets;
  return autoware::motion_utils::calcLongitudinalOffsetToSegment(two, 0, p);
}

// findNearestSegmentIndex(points, p) without the copy (points must not be empty: the library's findNearestIndex throws)
inline size_t find_nearest_segment_index(const Points & points, const geometry_msgs::msg::Point & p)
{
  const size_t nearest_idx = autoware::motion_utils::findNearestIndex(points, p);
  if (nearest_idx == 0) {
    return 0;
  }
  if (nearest_idx == points.size() - 1) {
    return points.size() - 2;
  }
  const double signed_length = lon_offset_to_segment(points, nearest_idx, p);
  if (signed_length <= 0) {
    return nearest_idx - 1;
  }
  return nearest_idx;
}

// the end point's share of calcSignedArcLength(points, src_point, dst_point): its segment and its offset to it
struct End
{
  size_t seg{0};
  double offset{0.0};
};
inline End end_of(const Points & points, const geometry_msgs::msg::Point & dst)
{
  End e;
  e.seg = find_nearest_segment_index(points, dst);
  e.offset = lon_offset_to_segment(points, e.seg, dst);
  return e;
}

// calcSignedArcLength(points, src_point, dst_point) with the end's share precomputed (points must not be empty)
inline double signed_arc_length(const Points & points, const geometry_msgs::msg::Point & src, const End & dst)
{
  const size_t src_seg_idx = find_nearest_segment_index(points, src);
  const double signed_length_on_traj = autoware::motion_utils::calcSignedArcLength(points, src_seg_idx, dst.seg);
  const double signed_length_src_offset = lon_offset_to_segment(points, src_seg_idx, src);
  return signed_length_on_traj - signed_length_src_offset + dst.offset;
}
}  // namespace autoware::behavior_path_planner::utils::lane_change::nero_arc

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__NERO_ARC_NOCOPY_HPP_
