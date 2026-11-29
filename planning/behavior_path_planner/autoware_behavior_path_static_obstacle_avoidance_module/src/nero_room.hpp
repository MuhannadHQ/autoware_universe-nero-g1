// nero turnenv (2026-11-27): the turn-entry rooms NERO_SOA_TURN_ENTRY_ROOM gave in the last second (scene.cpp nero_tn::expand registers
// them, utils.cpp getAvoidMargin reads them for NERO_SOA_TURN_ENTRY_HARD). Header-only; one registry per process (inline statics).
#pragma once

#include <lanelet2_core/geometry/Polygon.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <boost/geometry/algorithms/distance.hpp>

#include <chrono>
#include <mutex>
#include <vector>

namespace nero_room
{
struct Room
{
  lanelet::ConstLanelet turn;
  bool left{true};  // the room's side (the turn's outer side)
  std::chrono::steady_clock::time_point t;
};
inline std::mutex & mtx()
{
  static std::mutex m;
  return m;
}
inline std::vector<Room> & rooms()
{
  static std::vector<Room> r;
  return r;
}
inline void add(const lanelet::ConstLanelet & turn, const bool left)
{
  std::lock_guard<std::mutex> lk(mtx());
  const auto now = std::chrono::steady_clock::now();
  for (auto & r : rooms()) {
    if (r.turn.id() == turn.id() && r.left == left) {
      r.t = now;
      return;
    }
  }
  rooms().push_back({turn, left, now});
  if (rooms().size() > 32) rooms().erase(rooms().begin());
}
// a room on side `left` given within the last second whose turn lanelet lies within 1.0 m of (x, y)
inline bool beside(const double x, const double y, const bool left, lanelet::Id * turn_id = nullptr)
{
  std::lock_guard<std::mutex> lk(mtx());
  const auto now = std::chrono::steady_clock::now();
  for (const auto & r : rooms()) {
    if (r.left != left || std::chrono::duration<double>(now - r.t).count() > 1.0) continue;
    if (boost::geometry::distance(lanelet::BasicPoint2d(x, y), r.turn.polygon2d().basicPolygon()) < 1.0) {
      if (turn_id) *turn_id = r.turn.id();
      return true;
    }
  }
  return false;
}
}  // namespace nero_room
