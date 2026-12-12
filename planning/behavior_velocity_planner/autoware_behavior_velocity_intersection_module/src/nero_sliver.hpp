// Copyright 2026 Nero (ixyield job, 2026-12-12, QUEUE IXYIELD-NEXTLANE-TURN)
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

// NERO_IX_SLIVER=<a_max m2>,<inset m>[,<log 0|1>[,<ratio>]]   (ixyield job, 2026-12-12; e.g. 0.5,0.3,1  = ratio 0.35)
//
// 12-10 12:07:30.7-37.8 (~7 s) and 19:51:04.1-16.4 (~12 s): the robot turns right 1014465 -> 2177456 -> 2177449 into the
// EMPTY kerb lane of the 3-lane westbound road and stands for cars in the MIDDLE lane (2096623 -> 2177453 -> 2177450,
// 12-16 m/s) that never enter the kerb lane.
// Why (e72 + the record, offline):
//   1. The turn lanelet 2177456's left bound pokes ~3 cm into the middle lane 2177453 over its last ~3 m (0.089 m2).
//      lanelet2 therefore lists 2177453 as conflicting with 2177456, so the middle lane and its feeders are ATTENTION
//      lanelets and every car in them is an attention object (the real conflict, the kerb lane 2177452, overlaps the turn
//      by 23.67 m2). e72 has 573 such overlaps < 0.5 m2 with a turn lanelet: a drawing pattern.
//   2. The passage test is NOT against ego's lanelet polygon: ego_poly (path_lanelets.ego_or_entry2exit) is the strip of
//      the VEHICLE's width (0.82 m) along the path. The middle-lane cars' lane-follow paths never touch it (gap 0.8-1.9 m
//      on every recorded row). What touches it is map_based_prediction's STANDING lane-change alternative: a car that is
//      judged lane-following still gets a path into each neighbour lane with 0.3 of the lane-follow path's probability
//      (calculateManeuverProbability: LF 1.0 / LC 0.3 / RC 0.3; a DETECTED lane change is LC 1.0 / LF 0.9). After the
//      normalisation that path has confidence ~0.19-0.23 >= min_predicted_path_confidence (0.05), runs to the kerb lane's
//      centre within lateral_control_time_horizon (5 s) and crosses ego's strip at the merge (0.3-3.9 m2 of box on the
//      strip) whenever the car is >= ~2 s upstream. Replayed on the record: it hits from each car's first row and stops
//      hitting 1.5-2.5 s before the merge, which is the field's stop / release pattern (+ the collision hold).
//   So the car is held by a path that prediction itself rates as an unlikely alternative, in a lane that is an attention
//   lane only through a drawing sliver. On a correctly drawn turn the middle lane is no attention lane and upstream never
//   looks at that car.
//
// The rule (collision check of mapped junctions, the main passage test only):
//   - SLIVER LANE = an attention lanelet whose chain overlaps ego's assigned MAP lanelet (lane_id_) by 0 < area <
//     <a_max> m2. The chain = the lanelet and the attention lanelets that follow it (routing graph); the LARGEST overlap
//     on it counts, so a feeder of a real conflict lane is real. Computed once per module (again only if the attention
//     set changes). An overlap that cannot be computed (invalid polygon) or is 0 = not a sliver = stock.
//     "Attention lanelet" here = a MAP lanelet of the attention set. The module's own attention lanelets
//     (IntersectionLanelets::attention_) are MERGED lanelets, one per way into a conflicting lanelet
//     (util::mergeLaneletsByTopologicalSort -> combineLaneletsShape), all with lanelet::InvalId (0) and unknown to the
//     routing graph: the first build (903b4a8aa) keyed its tables by their id, so every lane read the overlap of the last
//     one and no chain was walked ("none; judged as stock: 0 (23.67) x 11"). The rule works on the map lanelets the
//     merged ones are made of (IntersectionLanelets::nero_attention_originals_, kept only with the switch on).
//   - A predicted path of an object is left out, the way stock leaves out "no chance of geometric collision", only when
//     ALL hold (re-judged every cycle, per path):
//       a. the object is an attention object of this module (on one of its attention lanes, heading its way), its centre
//          is on a sliver lane (within attention_area_margin, as the module's own test; the nearest one is named in the
//          log), and it is not a wrong-way object. (Which MERGED lanelet the module assigned it says nothing: it is the
//          first that holds the object, and a feeder is part of several.) An object that is also on a real conflict
//          lane fails c.;
//       b. the path is one of prediction's own paths (never NERO's pull-away / no-exit model paths) and its confidence
//          is <= <ratio> x the object's most confident path: a standing alternative (0.3), not the lane-follow path and
//          not a detected manoeuvre (>= 0.9);
//       c. the object's box NOW keeps >= <inset> m from ego's assigned lanelet and from every attention lanelet that is
//          not a sliver lane (the real conflict lanes and their feeders), and its centre keeps more than
//          attention_area_margin from the latter: it is in its own lane, not drifting toward ego's.
//     Otherwise the STOCK interval (the full ego_poly) is used unchanged: its most likely path, a path prediction rates
//     likely (lane change detected), or any path once its box comes within <inset> of ego's lane / the real conflict lane.
//   - NO geometric relaxation: ego_poly is ego's swept width with no margin, so a footprint that touches it is a real
//     conflict; it is never shrunk.
// Nothing else changes: stop lines, margins, the collision hold, the attention set, occlusion, stuck / yield-stuck, the
// wrong-way check and the 10626 probes (they only run on paths that passed the main test).
// <log> 1: one line at module start (the sliver lanes) + one line per object and change of verdict.
// Unset or malformed (fewer than 2 numbers, a_max <= 0, inset < 0) = the car: no code path changes.

#ifndef NERO_SLIVER_HPP_
#define NERO_SLIVER_HPP_

#include <autoware_utils/geometry/boost_geometry.hpp>

#include <boost/geometry.hpp>  // (the whole of it: distance() alone does not compile from the per-algorithm headers)

#include <fmt/format.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_routing/RoutingGraph.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace nero_sliver
{
struct Param
{
  bool on{false};
  double a_max{0.5};   //!< [m2] below this overlap with ego's lanelet an attention lane is a sliver lane
  double inset{0.3};   //!< [m] the object's box keeps at least this from ego's lanelet / the real conflict lanes
  bool log{true};
  double ratio{0.35};  //!< a path at most this x the object's best confidence is a standing alternative
};

inline const Param & param()
{
  static const Param p = [] {
    Param r;
    const char * e = std::getenv("NERO_IX_SLIVER");
    if (e == nullptr) return r;
    double v[4] = {r.a_max, r.inset, 1.0, r.ratio};
    const int n = std::sscanf(e, "%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3]);
    if (n < 2 || !(v[0] > 0.0) || !(v[1] >= 0.0)) return r;  // malformed = the car
    r.on = true;
    r.a_max = v[0];
    r.inset = v[1];
    r.log = n < 3 || v[2] != 0.0;
    // below MBP's lane-follow-while-lane-changing 0.9 by a clear step: a detected manoeuvre is never an "alternative"
    if (n >= 4) r.ratio = std::clamp(v[3], 0.0, 0.8);
    return r;
  }();
  return p;
}

using Polygon2d = autoware_utils::Polygon2d;
using Point2d = autoware_utils::Point2d;

// a lanelet's polygon as a closed, clockwise boost polygon; false = not usable (too few points / invalid)
inline bool to_polygon(const lanelet::ConstLanelet & ll, Polygon2d * out)
{
  out->outer().clear();
  for (const auto & p : ll.polygon2d().basicPolygon()) out->outer().emplace_back(p.x(), p.y());
  if (out->outer().size() < 3) return false;
  boost::geometry::correct(*out);  // orientation + closing point (a lanelet polygon is left bound + reversed right bound)
  return boost::geometry::is_valid(*out);
}

// the overlap of two polygons [m2]; < 0 = cannot tell
inline double overlap_m2(const Polygon2d & a, const Polygon2d & b)
{
  try {
    std::vector<Polygon2d> parts;
    boost::geometry::intersection(a, b, parts);
    double sum = 0.0;
    for (const auto & q : parts) sum += std::fabs(boost::geometry::area(q));
    return sum;
  } catch (const std::exception &) {
    return -1.0;
  }
}

struct SliverLane
{
  lanelet::Id id{0};  //!< the map lanelet
  Polygon2d poly;
  double minx{0.0}, miny{0.0}, maxx{0.0}, maxy{0.0};  //!< its box
};

struct Lanes
{
  bool built{false};
  lanelet::Id key{0};                         //!< the attention set it was built for (set_key)
  bool ego_ok{false};
  std::map<lanelet::Id, double> area;         //!< attention MAP lanelet -> its chain's largest overlap with ego's [m2], < 0 unknown
  std::map<lanelet::Id, bool> sliver;         //!< attention MAP lanelet -> sliver lane
  std::vector<SliverLane> sliver_lanes;       //!< the sliver lanes' polygons (where an object is)
  std::vector<std::pair<lanelet::Id, Polygon2d>> keep_clear;  //!< ego's lanelet + the attention map lanelets that are no sliver lanes
  size_t n_real{0};                           //!< keep_clear[1 .. n_real] are attention lanelets (0 = ego's)
  std::string text;                           //!< the start line

  bool is_sliver(const lanelet::Id id) const
  {
    const auto it = sliver.find(id);
    return it != sliver.end() && it->second;
  }
};

// the attention set as map lanelets: per merged attention lanelet the lanelets it is made of
inline lanelet::Id set_key(const std::vector<lanelet::ConstLanelets> & originals)
{
  lanelet::Id k = static_cast<lanelet::Id>(originals.size());
  for (const auto & seq : originals) {
    k = k * 31 + static_cast<lanelet::Id>(seq.size());
    for (const auto & ll : seq) k = k * 31 + ll.id();
  }
  return k;
}

// once per module (again if the attention set changes). <originals> = the MAP lanelets of the attention set, per merged
// attention lanelet (a merged lanelet has no id and the routing graph does not know it: never passed here)
inline void build(
  Lanes * lanes, const lanelet::ConstLanelet & ego, const std::vector<lanelet::ConstLanelets> & originals,
  const lanelet::routing::RoutingGraph & graph, const Param & p)
{
  lanes->built = true;
  lanes->key = set_key(originals);
  lanes->area.clear();
  lanes->sliver.clear();
  lanes->sliver_lanes.clear();
  lanes->keep_clear.clear();
  lanes->n_real = 0;
  lanes->text.clear();

  // each map lanelet once (a feeder is part of several merged lanelets). One without an id cannot be told apart from
  // the others (the tables are by id) or walked in the routing graph: then no lane of this module is a sliver lane
  lanelet::ConstLanelets attention;
  std::set<lanelet::Id> seen;
  bool ids_ok = true;
  for (const auto & seq : originals) {
    for (const auto & ll : seq) {
      if (ll.id() == lanelet::InvalId) {
        ids_ok = false;
      } else if (seen.insert(ll.id()).second) {
        attention.push_back(ll);
      }
    }
  }

  Polygon2d ego_poly;
  lanes->ego_ok = to_polygon(ego, &ego_poly);
  const bool usable = lanes->ego_ok && ids_ok;
  std::map<lanelet::Id, Polygon2d> polys;
  for (const auto & ll : attention) {
    Polygon2d q;
    const bool ok = to_polygon(ll, &q);
    // its own overlap; unknown (-1) when a polygon is not usable
    lanes->area[ll.id()] = (usable && ok) ? overlap_m2(q, ego_poly) : -1.0;
    if (!ok) q.outer().clear();  // (clearance(): as if every box were on it)
    polys[ll.id()] = q;
  }
  // the chain: a lanelet takes the largest overlap of the attention lanelets that follow it; unknown stays unknown and
  // spreads upstream (never a sliver)
  for (size_t pass = 0; pass < attention.size() + 1; ++pass) {
    bool changed = false;
    for (const auto & ll : attention) {
      double & a = lanes->area[ll.id()];
      for (const auto & nx : graph.following(ll)) {
        const auto it = lanes->area.find(nx.id());
        if (it == lanes->area.end()) continue;
        if (it->second < 0.0 && a >= 0.0) {
          a = -1.0;
          changed = true;
        } else if (a >= 0.0 && it->second > a) {
          a = it->second;
          changed = true;
        }
      }
    }
    if (!changed) break;
  }
  std::string slivers, reals;
  if (lanes->ego_ok) lanes->keep_clear.emplace_back(ego.id(), ego_poly);
  for (const auto & ll : attention) {
    const double a = lanes->area[ll.id()];
    constexpr double a_min = 1e-4;  // an overlap of 0 is not this drawing pattern: stock
    const bool s = usable && a > a_min && a < p.a_max;
    lanes->sliver[ll.id()] = s;
    if (s) {
      slivers += fmt::format("{}{} ({:.3f} m2)", slivers.empty() ? "" : ", ", ll.id(), a);
      SliverLane sl;
      sl.id = ll.id();
      sl.poly = polys[ll.id()];
      boost::geometry::model::box<Point2d> bx;
      boost::geometry::envelope(sl.poly, bx);
      sl.minx = bx.min_corner().x(), sl.miny = bx.min_corner().y();
      sl.maxx = bx.max_corner().x(), sl.maxy = bx.max_corner().y();
      lanes->sliver_lanes.push_back(std::move(sl));
    } else {
      lanes->keep_clear.emplace_back(ll.id(), polys[ll.id()]);
      ++lanes->n_real;
      reals += a < 0.0 ? fmt::format("{}{} (?)", reals.empty() ? "" : ", ", ll.id())
                       : fmt::format("{}{} ({:.2f})", reals.empty() ? "" : ", ", ll.id(), a);
    }
  }
  lanes->text = fmt::format(
    "{} attention lanelets in {} merged lanes; sliver attention lanes (chain overlap with ego's lanelet 0 < a < {:.2f} "
    "m2): {}; judged as stock: {}{}{}",
    attention.size(), originals.size(), p.a_max, slivers.empty() ? "none" : slivers.c_str(),
    reals.empty() ? "none" : reals.c_str(),
    lanes->ego_ok ? "" : " [ego's lanelet polygon is not usable: the rule is off for this module]",
    ids_ok ? "" : " [an attention lanelet has no id: the rule is off for this module]");
}

// the sliver lane the object's centre is on (within <margin>, the module's attention_area_margin; the nearest of
// several), lanelet::InvalId = on none. An object that is on a real conflict lane as well is stopped by clearance()
inline lanelet::Id sliver_lane_at(const Lanes & lanes, const Point2d & centre, const double margin)
{
  lanelet::Id best = lanelet::InvalId;
  double best_d = std::numeric_limits<double>::max();
  try {
    for (const auto & l : lanes.sliver_lanes) {
      if (
        centre.x() < l.minx - margin || centre.x() > l.maxx + margin || centre.y() < l.miny - margin ||
        centre.y() > l.maxy + margin) {
        continue;
      }
      const double d = boost::geometry::distance(centre, l.poly);
      if (d <= margin && d < best_d) {
        best_d = d;
        best = l.id;
      }
    }
  } catch (const std::exception &) {
    return lanelet::InvalId;  // cannot tell = stock
  }
  return best;
}

struct Clear
{
  double box{std::numeric_limits<double>::max()};     //!< the box's least distance to keep_clear [m]
  lanelet::Id box_id{0};
  double centre{std::numeric_limits<double>::max()};  //!< the centre's least distance to the real attention lanelets [m]
};

// how far the object's box now is from ego's lanelet and from the attention lanelets that are no sliver lanes
inline Clear clearance(const Lanes & lanes, const Polygon2d & box, const Point2d & centre)
{
  Clear c;
  try {
    for (size_t i = 0; i < lanes.keep_clear.size(); ++i) {
      const auto & [id, poly] = lanes.keep_clear[i];
      // a lanelet with no usable polygon cannot be measured against: as if the box were on it (stock)
      const double d = poly.outer().size() < 3 ? 0.0 : boost::geometry::distance(box, poly);
      if (d < c.box) {
        c.box = d;
        c.box_id = id;
      }
      if (i >= 1) {  // [0] is ego's lanelet (build() puts it first; without it nothing is a sliver lane)
        c.centre = std::min(c.centre, poly.outer().size() < 3 ? 0.0 : boost::geometry::distance(centre, poly));
      }
    }
  } catch (const std::exception &) {
    c.box = 0.0;  // cannot tell = not clear = stock
    c.centre = 0.0;
  }
  return c;
}
}  // namespace nero_sliver

#endif  // NERO_SLIVER_HPP_
