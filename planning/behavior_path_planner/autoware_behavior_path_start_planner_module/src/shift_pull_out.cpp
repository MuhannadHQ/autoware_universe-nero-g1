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
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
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
JoinChoice chooseJoin(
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
  auto pull_out_paths =
    calcPullOutPaths(*route_handler, road_lanes, start_pose, goal_pose, common_parameters);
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
  for (auto & pull_out_path : pull_out_paths) {
    autoware_utils::ScopedTimeTrack st("get safe path", *time_keeper_);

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

    const auto cropped_path = lane_departure_checker_->cropPointsOutsideOfLanes(
      lanelet_map_ptr, shift_path, start_segment_idx, fused_id_crop_points,
      fused_polygon_crop_points);
    if (cropped_path.points.empty()) {
      planner_debug_data.conditions_evaluation.emplace_back("cropped path is empty");
      continue;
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

    if (!validate_cropped_path(cropped_path)) {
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
        log << " -> steep start (" << toward_deg << " deg toward the lane): lowest curvature first";
      }
      static std::string last_log;
      const std::string l = log.str();
      if (l.substr(0, 60) != last_log.substr(0, 60)) {
        std::fprintf(stderr, "%s\n", l.c_str());
        last_log = l;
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
