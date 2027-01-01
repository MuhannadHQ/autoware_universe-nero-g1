// Copyright 2023 TIER IV, Inc.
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

#include "autoware/behavior_path_planner_common/utils/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/nero_geom_fast.hpp"  // NERO_BPP_GEOM_FAST (trjrate-2)
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"  // NERO_BPP_PROJ_FAST
#include "nero_proj.hpp"  // NERO_SOA_INLANE_OUT: copy-free projection of the movers

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/objects_filtering.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/traffic_light_utils.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/data_structs.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/utils.hpp"
#include "nero_side_fast.hpp"  // whether the body is in the lanes, by the edges beside it
#include "nero_squeeze.hpp"  // NERO_SOA_SQUEEZE (mainlane-12)
#include "nero_room.hpp"  // NERO_SOA_TURN_ENTRY_HARD (turnenv)

#include <mutex>
#include <Eigen/Dense>
#include <autoware/motion_utils/trajectory/path_shift.hpp>
#include <autoware_lanelet2_extension/regulatory_elements/road_marking.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <magic_enum.hpp>

#include <boost/geometry/algorithms/buffer.hpp>
#include <boost/geometry/algorithms/convex_hull.hpp>
#include <boost/geometry/algorithms/correct.hpp>
#include <boost/geometry/algorithms/distance.hpp>
#include <boost/geometry/algorithms/envelope.hpp>
#include <boost/geometry/algorithms/intersection.hpp>  // NERO_SOA_ENVELOPE_CAP
#include <boost/geometry/algorithms/union.hpp>
#include <boost/geometry/algorithms/within.hpp>  // NERO_SOA_INLANE_SOFT
#include <chrono>
#include <boost/geometry/geometries/point_xy.hpp>

#include <lanelet2_routing/RoutingGraphContainer.h>
#include <tf2/utils.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <unordered_map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance
{

using autoware::behavior_path_planner::utils::traffic_light::calcDistanceToRedTrafficLight;
using autoware::behavior_path_planner::utils::traffic_light::getDistanceToNextTrafficLight;
using autoware_perception_msgs::msg::TrafficLightElement;

namespace
{
geometry_msgs::msg::Point32 createPoint32(const double x, const double y, const double z)
{
  geometry_msgs::msg::Point32 p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

geometry_msgs::msg::Polygon toMsg(const autoware_utils::Polygon2d & polygon, const double z)
{
  geometry_msgs::msg::Polygon ret;
  for (const auto & p : polygon.outer()) {
    ret.points.push_back(createPoint32(p.x(), p.y(), z));
  }
  return ret;
}

geometry_msgs::msg::Polygon createVehiclePolygon(
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info, const double offset)
{
  const auto & i = vehicle_info;
  const auto & front_m = i.max_longitudinal_offset_m;
  const auto & width_m = i.vehicle_width_m / 2.0 + offset;
  const auto & back_m = i.rear_overhang_m;

  geometry_msgs::msg::Polygon polygon{};

  polygon.points.push_back(createPoint32(front_m, -width_m, 0.0));
  polygon.points.push_back(createPoint32(front_m, width_m, 0.0));
  polygon.points.push_back(createPoint32(-back_m, width_m, 0.0));
  polygon.points.push_back(createPoint32(-back_m, -width_m, 0.0));

  return polygon;
}

Polygon2d createOneStepPolygon(
  const geometry_msgs::msg::Pose & p1, const geometry_msgs::msg::Pose & p2,
  const geometry_msgs::msg::Pose & p3, const geometry_msgs::msg::Pose & p4,
  const geometry_msgs::msg::Polygon & base_polygon)
{
  Polygon2d one_step_polygon{};

  {
    geometry_msgs::msg::Polygon out_polygon{};
    geometry_msgs::msg::TransformStamped geometry_tf{};
    geometry_tf.transform = pose2transform(p1);
    tf2::doTransform(base_polygon, out_polygon, geometry_tf);

    for (const auto & p : out_polygon.points) {
      one_step_polygon.outer().push_back(Point2d(p.x, p.y));
    }
  }

  {
    geometry_msgs::msg::Polygon out_polygon{};
    geometry_msgs::msg::TransformStamped geometry_tf{};
    geometry_tf.transform = pose2transform(p2);
    tf2::doTransform(base_polygon, out_polygon, geometry_tf);

    for (const auto & p : out_polygon.points) {
      one_step_polygon.outer().push_back(Point2d(p.x, p.y));
    }
  }

  {
    geometry_msgs::msg::Polygon out_polygon{};
    geometry_msgs::msg::TransformStamped geometry_tf{};
    geometry_tf.transform = pose2transform(p3);
    tf2::doTransform(base_polygon, out_polygon, geometry_tf);

    for (const auto & p : out_polygon.points) {
      one_step_polygon.outer().push_back(Point2d(p.x, p.y));
    }
  }

  {
    geometry_msgs::msg::Polygon out_polygon{};
    geometry_msgs::msg::TransformStamped geometry_tf{};
    geometry_tf.transform = pose2transform(p4);
    tf2::doTransform(base_polygon, out_polygon, geometry_tf);

    for (const auto & p : out_polygon.points) {
      one_step_polygon.outer().push_back(Point2d(p.x, p.y));
    }
  }

  Polygon2d hull_polygon{};
  boost::geometry::convex_hull(one_step_polygon, hull_polygon);
  boost::geometry::correct(hull_polygon);

  return hull_polygon;
}

bool isEndPointsConnected(
  const lanelet::ConstLanelet & left_lane, const lanelet::ConstLanelet & right_lane)
{
  const auto & left_back_point_2d = right_lane.leftBound2d().back().basicPoint();
  const auto & right_back_point_2d = left_lane.rightBound2d().back().basicPoint();

  constexpr double epsilon = 1e-5;
  return (right_back_point_2d - left_back_point_2d).norm() < epsilon;
}

template <typename T>
void pushUniqueVector(T & base_vector, const T & additional_vector)
{
  base_vector.insert(base_vector.end(), additional_vector.begin(), additional_vector.end());
}

}  // namespace

// ---- nero (2026-10-22, overtake job): the car decides the overtake of a stopped car itself (no operator approval,
// avoidance_for_ambiguous_vehicle.policy "auto"); these switches give it the judgement the operator gave.
// Every switch is read once from the environment; unset = the module as it ran on 10-21.
//  NERO_SOA_AMBIGUOUS_IN_LANE=1     a stopped car on ego's lane, on the side of the oncoming lane, is an ambiguous
//                                   vehicle (stopped-time / moved-distance / wait-and-see conditions) instead of
//                                   "never avoid" (IS_NOT_PARKING_OBJECT): Al Falah's two-way streets have no
//                                   shoulder, cars stop anywhere across the lane (capture #8)
//  NERO_SOA_AMBIGUOUS_STOP_LINE_M=d a stopped car that is not parked, on ego's lane, less than d m before a stop line
//                                   (stop sign / stop-line marking) or before the next junction lanelet is waiting
//                                   there: never avoided (the stock ignore_area only knows traffic lights and
//                                   crosswalks; Al Falah has 880 stop signs and no traffic light)
//  NERO_SOA_AMBIGUOUS_QUEUE_M=q     ... less than q m behind another vehicle in ego's lane that is stopped or slower
//                                   than 2 m/s is in a queue: never avoided
//  NERO_SOA_SIDE_BY_SPACE=1         a stopped vehicle target on ego's lane is passed on the side that has room: when
//                                   the side away from its centroid has no avoid margin (INSUFFICIENT_DRIVABLE_SPACE),
//                                   the other side is tried (stock: always the side away from the centroid; a car
//                                   stopped 0.45 m left of centre could only be passed on the right, into the parked
//                                   cars - capture #8); also for still UNKNOWN targets (debris, a car's rear fragment)
//  NERO_SOA_UNKNOWN_STABLE_S=s      an UNKNOWN counts as standing still once UNKNOWN objects have been seen at its
//                                   place (within 1 m) for s seconds, whatever their track ids (stock: the hard-coded
//                                   3 s of stop time per track id; the tracker re-created the nose clusters of
//                                   nose-in parked cars every 0.5-1.5 s, so avoidance never planned around them while
//                                   obstacle_stop stopped for them - capture #1)
namespace nero_filter
{
struct Env
{
  bool ambiguous_in_lane{false};
  double stop_line_m{-1.0};
  double queue_m{-1.0};
  bool side_by_space{false};
  double unknown_stable_s{-1.0};
};

const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_AMBIGUOUS_IN_LANE"); v) r.ambiguous_in_lane = std::atoi(v) > 0;
    if (const char * v = std::getenv("NERO_SOA_AMBIGUOUS_STOP_LINE_M"); v) r.stop_line_m = std::atof(v);
    if (const char * v = std::getenv("NERO_SOA_AMBIGUOUS_QUEUE_M"); v) r.queue_m = std::atof(v);
    if (const char * v = std::getenv("NERO_SOA_SIDE_BY_SPACE"); v) r.side_by_space = std::atoi(v) > 0;
    if (const char * v = std::getenv("NERO_SOA_UNKNOWN_STABLE_S"); v) r.unknown_stable_s = std::atof(v);
    std::fprintf(
      stderr,
      "[NERO_SOA] ambiguous_in_lane=%d ambiguous_stop_line_m=%.1f ambiguous_queue_m=%.1f side_by_space=%d "
      "unknown_stable_s=%.1f\n",
      r.ambiguous_in_lane, r.stop_line_m, r.queue_m, r.side_by_space, r.unknown_stable_s);
    return r;
  }();
  return e;
}

// UNKNOWN objects seen at (about) the same place: true once that place has been occupied for `stable_s` without a gap
// longer than 1 s, whatever the track ids
bool isStableByPosition(const geometry_msgs::msg::Point & p, const double now, const double stable_s)
{
  struct Spot
  {
    double x, y, first, last;
  };
  static std::vector<Spot> spots;
  spots.erase(
    std::remove_if(spots.begin(), spots.end(), [&](const Spot & s) { return now - s.last > 5.0; }),
    spots.end());
  for (auto & s : spots) {
    if (std::hypot(s.x - p.x, s.y - p.y) > 1.0) continue;
    if (now - s.last > 1.0) s.first = now;
    s.last = now;
    s.x = 0.8 * s.x + 0.2 * p.x;
    s.y = 0.8 * s.y + 0.2 * p.y;
    return now - s.first >= stable_s;
  }
  spots.push_back(Spot{p.x, p.y, now, now});
  return false;
}

// stop lines (stop signs' ref lines, stop-line markings) of a lanelet
std::vector<lanelet::ConstLineString3d> stopLines(const lanelet::ConstLanelet & llt)
{
  std::vector<lanelet::ConstLineString3d> out;
  for (const auto & ts : llt.regulatoryElementsAs<lanelet::TrafficSign>()) {
    for (const auto & l : ts->refLines()) out.push_back(l);
  }
  for (const auto & rm : llt.regulatoryElementsAs<lanelet::autoware::RoadMarking>()) {
    const auto l = rm->roadMarking();
    if (l.attributeOr(lanelet::AttributeName::Type, "") == std::string("stop_line")) out.push_back(l);
  }
  return out;
}

// arc length from the object along the route lanelets to the next stop line or junction lanelet (inf: none)
double distanceToStopLineOrJunction(const ObjectData & object, const lanelet::ConstLanelets & lanelets)
{
  lanelet::ConstLanelet current;
  if (!nero_geom_fast::getClosestLanelet(lanelets, object.getPose(), &current)) {
    return std::numeric_limits<double>::infinity();
  }
  const auto centerline = lanelet::utils::to2D(current.centerline());
  const auto p = lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPose().position));
  const double s_obj = lanelet::geometry::toArcCoordinates(centerline, p.basicPoint()).length;
  for (const auto & l : stopLines(current)) {
    const double s_line =
      lanelet::geometry::toArcCoordinates(centerline, lanelet::utils::to2D(l).front().basicPoint()).length;
    if (s_line > s_obj) return s_line - s_obj;
  }
  double dist = lanelet::utils::getLaneletLength2d(current) - s_obj;
  bool found = false;
  for (const auto & llt : lanelets) {
    if (llt.id() == current.id()) {
      found = true;
      continue;
    }
    if (!found) continue;
    if (llt.hasAttribute("turn_direction")) return dist;
    const auto c = lanelet::utils::to2D(llt.centerline());
    for (const auto & l : stopLines(llt)) {
      return dist + lanelet::geometry::toArcCoordinates(c, lanelet::utils::to2D(l).front().basicPoint()).length;
    }
    dist += lanelet::utils::getLaneletLength2d(llt);
  }
  return std::numeric_limits<double>::infinity();
}

// another vehicle stands (or creeps) in front of the object, in ego's lane, closer than queue_m
bool isQueued(
  const ObjectData & object, const AvoidancePlanningData & data,
  const std::shared_ptr<const PlannerData> & planner_data, const double queue_m)
{
  using autoware_perception_msgs::msg::ObjectClassification;
  const auto & path = data.reference_path_rough.points;
  if (path.size() < 2 || !planner_data->dynamic_object) return false;
  const auto & me = object.getPosition();
  const double my_len = object.object.shape.dimensions.x;
  for (const auto & o : planner_data->dynamic_object->objects) {
    if (o.object_id == object.object.object_id) continue;
    const auto label = utils::getHighestProbLabel(o.classification);
    if (
      label != ObjectClassification::CAR && label != ObjectClassification::TRUCK &&
      label != ObjectClassification::BUS && label != ObjectClassification::TRAILER &&
      label != ObjectClassification::MOTORCYCLE) {
      continue;
    }
    if (std::hypot(
          o.kinematics.initial_twist_with_covariance.twist.linear.x,
          o.kinematics.initial_twist_with_covariance.twist.linear.y) > 2.0) {
      continue;
    }
    const auto & op = o.kinematics.initial_pose_with_covariance.pose.position;
    const double ds = nero_mu::calcSignedArcLength(path, me, op);
    const double gap = ds - 0.5 * my_len - 0.5 * o.shape.dimensions.x;
    if (ds <= 0.0 || gap > queue_m) continue;
    if (std::abs(nero_mu::calcLateralOffset(path, op)) > 1.5) continue;
    return true;
  }
  return false;
}
}  // namespace nero_filter

// ---- nero (2026-11-26, boxchange job, QUEUE BORNIN-1122 / BOXDRIFT-1124): a standing object's track changes while the robot is
// already passing it (an UNKNOWN fragment becomes a CAR, a box slides, an id is re-born) and the module re-judged it from scratch.
//  NERO_SOA_PARKED_HOLD=h[,c[,keep_s]]  hysteresis on the parked verdict (isParkedVehicle: shiftable ratio > th_shiftable_ratio
//                                   0.8 and |offset from the centre line| >= th_offset_from_centerline 0.7; no hysteresis
//                                   upstream). A vehicle that stands (below its class's moving speed) and was an avoidance target of
//                                   this module within keep_s (default 1.0 s; as a vehicle or as the UNKNOWN fragment it was
//                                   before a class change of the same id) stays parked while its ratio > th_shiftable_ratio - h
//                                   (default 0.2) and its offset >= th_offset_from_centerline - c (default 0.2). 23 Nov 14:23 #8
//                                   "scared": CAR 3a3c standing 1.3-1.8 m into a 3.1 m lane sat at the threshold (field ratio 1.10-
//                                   1.27); its box change flipped it to "not parked" -> IS_NOT_PARKING_OBJECT (never avoid) mid-
//                                   pass, the running line was dropped and the fragment rule stopped the robot when it came back
//                                   (sim: ratio 0.85 -> 0.77 for 7 cycles, -2.17 m/s2, 1.7 s stand). Log [NERO_SOA_PARKED_HOLD].
//  NERO_SOA_UNKNOWN_STABLE_FOOTPRINT=m  NERO_SOA_UNKNOWN_STABLE_S's "stable by place" also matches a remembered spot when the
//                                   spot's centre lies within the UNKNOWN's footprint + m, or the UNKNOWN's centre within the
//                                   spot's last footprint + m (stock: centres within 1 m only). 24 Nov 14:36 home exit: UNKNOWN
//                                   ae26 (a standing target being passed) re-born as c031 0.98 m away whose centre then moved
//                                   1.5 m as its box grew 2.7 -> 7.8 m: 3 s "UNSTABLE" while the robot came beside it on ae26's
//                                   line, obstacle_stop -3.4 for the grown box. Log [NERO_SOA_STABLE_FP].
namespace nero_hold
{
struct Env
{
  bool on{false};
  double ratio_h{0.2};
  double center_h{0.2};
  double keep_s{1.0};
  bool fp_on{false};
  double fp_m{0.3};
};

const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_PARKED_HOLD"); v && *v) {
      r.on = std::sscanf(v, "%lf,%lf,%lf", &r.ratio_h, &r.center_h, &r.keep_s) >= 1;
    }
    if (const char * v = std::getenv("NERO_SOA_UNKNOWN_STABLE_FOOTPRINT"); v && *v) {
      r.fp_on = std::sscanf(v, "%lf", &r.fp_m) == 1;
    }
    std::fprintf(
      stderr, "[NERO_SOA] parked_hold=%d ratio_h=%.2f center_h=%.2f keep_s=%.1f unknown_stable_footprint=%d m=%.2f\n", r.on,
      r.ratio_h, r.center_h, r.keep_s, r.fp_on, r.fp_m);
    return r;
  }();
  return e;
}

using Key = std::array<uint8_t, 16>;
Key key(const ObjectData & o)
{
  Key k;
  std::copy(o.object.object_id.uuid.begin(), o.object.object_id.uuid.end(), k.begin());
  return k;
}

std::string hexId(const ObjectData & o)
{
  char s[9];
  const auto & u = o.object.object_id.uuid;
  std::snprintf(s, sizeof(s), "%02x%02x%02x%02x", u[0], u[1], u[2], u[3]);
  return s;
}

// track id -> last time it was pushed as a target while standing
std::map<Key, double> & targets()
{
  static std::map<Key, double> m;
  return m;
}

bool standing(const ObjectData & o, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & tw = o.object.kinematics.initial_twist_with_covariance.twist;
  const auto & op = parameters->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
  return std::hypot(tw.linear.x, tw.linear.y) <= op.moving_speed_threshold;
}

void seeTarget(const ObjectData & o, const double now, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  auto & m = targets();
  static double last_prune = 0.0;
  if (now - last_prune > 1.0 || now < last_prune) {
    last_prune = now;
    for (auto it = m.begin(); it != m.end();) it = (now - it->second > 5.0 || now < it->second) ? m.erase(it) : std::next(it);
  }
  if (standing(o, parameters)) m[key(o)] = now;
}

// isParkedVehicle said "not parked": keep it parked for a standing recent target inside the hysteresis band
void holdParked(
  ObjectData & o, const AvoidancePlanningData & data, const std::shared_ptr<AvoidanceParameters> & parameters,
  const double now)
{
  const auto & e = env();
  if (!e.on || o.is_parked || o.is_within_intersection) return;
  const auto it = targets().find(key(o));
  if (it == targets().end() || now - it->second > e.keep_s || now < it->second) return;
  if (!standing(o, parameters)) return;
  if (o.shiftable_ratio <= parameters->object_check_shiftable_ratio - e.ratio_h) return;
  const double to_c = lanelet::utils::getArcCoordinates(data.current_lanelets, o.getPose()).distance;
  if (std::abs(to_c) < parameters->threshold_distance_object_is_on_center - e.center_h) return;
  o.to_centerline = to_c;
  o.is_parked = true;
  static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
  RCLCPP_INFO_THROTTLE(
    rclcpp::get_logger(logger_namespace), steady_clock, 500,
    "[NERO_SOA_PARKED_HOLD] %s (label %u) kept parked: shiftable ratio %.2f (> %.2f - %.2f), centre offset %.2f (>= %.2f - "
    "%.2f), a standing target %.1f s ago",
    hexId(o).c_str(), utils::getHighestProbLabel(o.object.classification), o.shiftable_ratio,
    parameters->object_check_shiftable_ratio, e.ratio_h, to_c, parameters->threshold_distance_object_is_on_center,
    e.center_h, now - it->second);
}

// NERO_SOA_UNKNOWN_STABLE_S with footprint matching (nero_filter::isStableByPosition + the footprints)
bool isStableByPlace(const ObjectData & o, const double now, const double stable_s)
{
  struct Spot
  {
    double x, y, first, last;
    autoware_utils::Polygon2d poly;
  };
  static std::vector<Spot> spots;
  const auto p = o.getPosition();
  const auto poly = autoware_utils::to_polygon2d(o.object);
  const double m = env().fp_m;
  spots.erase(
    std::remove_if(spots.begin(), spots.end(), [&](const Spot & s) { return now - s.last > 5.0 || now < s.last; }),
    spots.end());
  for (auto & s : spots) {
    const bool by_centre = std::hypot(s.x - p.x, s.y - p.y) <= 1.0;
    const bool by_fp = !by_centre && (boost::geometry::distance(autoware_utils::Point2d(s.x, s.y), poly) <= m ||
                                      boost::geometry::distance(autoware_utils::Point2d(p.x, p.y), s.poly) <= m);
    if (!by_centre && !by_fp) continue;
    if (now - s.last > 1.0) s.first = now;
    s.last = now;
    s.x = 0.8 * s.x + 0.2 * p.x;
    s.y = 0.8 * s.y + 0.2 * p.y;
    s.poly = poly;
    const bool stable = now - s.first >= stable_s;
    if (by_fp && stable) {
      static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(
        rclcpp::get_logger(logger_namespace), steady_clock, 500,
        "[NERO_SOA_STABLE_FP] UNKNOWN %s on a spot standing %.1f s (centre %.2f m away, matched by footprint): stable",
        hexId(o).c_str(), now - s.first, std::hypot(s.x - p.x, s.y - p.y));
    }
    return stable;
  }
  spots.push_back(Spot{p.x, p.y, now, now, poly});
  return false;
}
}  // namespace nero_hold

// ---- nero (2026-10-30, retaa job, QUEUE RETAA): a standing vehicle first reported as an UNKNOWN fragment (one end of
// the car) and later as a vehicle went down the ambiguous-vehicle tests (avoidance_for_ambiguous_vehicle.condition
// th_stopped_time / th_moving_distance) with the fragment's history broken: on the same track id the moved distance was
// measured from the FRAGMENT's first place, 1.9-2.4 m from the car's centre = "moved", never a target while it stood
// (field 10-29 17:06 #4, passed at 0.25-0.29 m at 13 km/h); at a new track id the stop clock restarted = 3 s of "not a
// target" with the robot coming up beside it (sim 0.17 m).
//  NERO_SOA_AMBIGUOUS_FRAGMENT=m,g  a vehicle that stands (below its moving speed) where an UNKNOWN stood keeps that
//                                   UNKNOWN's standing history when it becomes a vehicle: the UNKNOWN seen <= g s ago,
//                                   its last place inside the vehicle's box + m, and not creeping (its mean velocity
//                                   over th_stopped_time below 0.2 m/s and th_moving_distance / th_stopped_time). Then the stop
//                                   clock runs from when the UNKNOWN started to stand and the moved distance counts
//                                   from the vehicle's first place: on the same id (the registry entry of the fragment,
//                                   or a new entry when the module instance was replaced) and for a NEW vehicle track
//                                   never seen before (the longest-standing UNKNOWN inside its box). The history is the
//                                   switch's own table, not the module instance's registry. A vehicle faster than its
//                                   moving speed is unchanged (stop time 0); one that creeps > th_moving_distance from
//                                   its first place is "moved" as before. Log: [NERO_SOA_FRAG] at each carry.
//                                   ,t (3rd field, default 0.1 m): for such a vehicle the shift line generator's
//                                   "avoidance path already approved" shortcut (any approved shift on the object's side
//                                   = avoidable with the full desired shift, no feasibility check) holds only when the
//                                   approved shift at the object keeps the hard margin + t (the robot's body hard +
//                                   envelope buffer + t from the box): the fragment's line (0.90 m) was taken as approved
//                                   for the car that needed 1.40 m (1.04 for the hard margin), the bigger line never
//                                   became comfortable and the robot passed on the fragment's line (sim 0.17 m). Else
//                                   the module's own checks decide (shift under the jerk limit, the best-effort shift
//                                   that keeps the hard margin, or its stop: scene.cpp stops before such a vehicle at
//                                   the module's stop line for it - or, when that is nearer than its max_deceleration
//                                   stop distance, at the -2.0 m/s2 / 2.0 m/s3 one (firm; a hard brake is <= -2.5) -
//                                   until a line that keeps the hard margin is registered (not for a vehicle with no
//                                   room: INSUFFICIENT_DRIVABLE_SPACE stays as stock), and kept while that vehicle
//                                   leaves the target list by coming toward the robot (> 0.2 m/s), then also obstacle_
//                                   stop's 5 m stop margin to its near end; a line in progress across the
//                                   new line's start hands over to it there at the path's actual shift, so the new line
//                                   is valid while the robot is part-way through the fragment's line).
//  NERO_SOA_AMBIGUOUS_DEBUG=1       logging only: one [NERO_SOA_AMB] line per vehicle and cycle on the vehicle path (stop
//                                   time, moved distance, parked, margin, verdict); [NERO_SOA_VALID] why a new shift
//                                   line is invalid
namespace nero_frag
{
struct Env
{
  bool on{false};
  double margin_m{0.5};
  double gap_s{1.0};
  double approved_tol_m{0.1};
  bool debug{false};
};

const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_AMBIGUOUS_FRAGMENT"); v && *v) {
      r.on = std::sscanf(v, "%lf,%lf,%lf", &r.margin_m, &r.gap_s, &r.approved_tol_m) >= 1;
    }
    if (const char * v = std::getenv("NERO_SOA_AMBIGUOUS_DEBUG"); v) r.debug = std::atoi(v) > 0;
    std::fprintf(
      stderr, "[NERO_SOA] ambiguous_fragment=%d margin_m=%.2f gap_s=%.2f approved_tol_m=%.2f ambiguous_debug=%d\n",
      r.on, r.margin_m, r.gap_s, r.approved_tol_m, r.debug);
    return r;
  }();
  return e;
}

std::string hexId(const unique_identifier_msgs::msg::UUID & id)
{
  char s[9];
  std::snprintf(s, sizeof(s), "%02x%02x%02x%02x", id.uuid[0], id.uuid[1], id.uuid[2], id.uuid[3]);
  return s;
}

// what the module saw of each track id in its target area: its last place, and while it was an UNKNOWN its last place
// and its mean velocity
struct Track
{
  double t{0.0};
  double ux{0.0}, uy{0.0}, ut{-1.0};  // last place / time as an UNKNOWN
  double uvx{0.0}, uvy{0.0};          // velocity as an UNKNOWN in the map frame, averaged over ~th_stopped_time
  double ustand_t{-1.0};              // the UNKNOWN stands (below its moving speed) since then (-1: moving)
  double ufast_t{-1.0};               // the UNKNOWN is faster than its moving speed since then (-1: not)
  bool carried{false};                // a vehicle that carries an UNKNOWN's standing history
};
using Key = std::array<uint8_t, 16>;

std::map<Key, Track> & tracks()
{
  static std::map<Key, Track> m;
  return m;
}

// the fragment's last place lies inside the vehicle's box (+ margin)
bool insideBox(const PredictedObject & vehicle, const double x, const double y, const double margin)
{
  const auto & p = vehicle.kinematics.initial_pose_with_covariance.pose;
  const double yaw = tf2::getYaw(p.orientation);
  const double dx = x - p.position.x;
  const double dy = y - p.position.y;
  const double lon = std::cos(yaw) * dx + std::sin(yaw) * dy;
  const double lat = -std::sin(yaw) * dx + std::cos(yaw) * dy;
  if (vehicle.shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX) {
    return std::abs(lon) <= 0.5 * vehicle.shape.dimensions.x + margin &&
           std::abs(lat) <= 0.5 * vehicle.shape.dimensions.y + margin;
  }
  const auto poly = autoware_utils::to_polygon2d(vehicle);
  return boost::geometry::distance(autoware_utils::Point2d(x, y), poly) <= margin;
}

bool on()
{
  return env().on;
}

bool debug()
{
  return env().debug;
}

// a vehicle that carries an UNKNOWN fragment's standing history
bool carried(const ObjectData & o)
{
  if (!env().on) return false;
  Key k;
  std::copy(o.object.object_id.uuid.begin(), o.object.object_id.uuid.end(), k.begin());
  const auto it = tracks().find(k);
  return it != tracks().end() && it->second.carried;
}

// keep the "already approved" shortcut for this object? No for a carried vehicle whose approved shift at it does not
// keep the hard margin + approved_tol_m (or lies on the other side)
bool keepApprovedShortcut(
  const ObjectData & o, const double approved_shift, const double vehicle_width,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & e = env();
  if (!e.on || o.overhang_points.empty()) return true;
  Key k;
  std::copy(o.object.object_id.uuid.begin(), o.object.object_id.uuid.end(), k.begin());
  const auto it = tracks().find(k);
  if (it == tracks().end() || !it->second.carried) return true;
  const auto & op = parameters->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
  const double hard = o.is_parked ? op.lateral_hard_margin_for_parked_vehicle : op.lateral_hard_margin;
  const double need =
    calcShiftLength(isOnRight(o), o.overhang_points.front().first, 0.5 * vehicle_width + hard + e.approved_tol_m);
  if (approved_shift * need > 0.0 && std::abs(approved_shift) >= std::abs(need)) return true;
  // NERO_SOA_FRAG_GRID=<close_m> (ownlane 2026-11-25; the 24 Nov 13:01:57 "it stopped" at c4df): the module rounds every shift to
  // its quantize_size grid (0.1 m), so a need of 0.92 m is only ever answered by a 0.90 m line (read as 0.89 m on the spline path
  // at the object): the check refused it every cycle and the robot stopped before the car (sim: cmd -3.4, 7 s crawl, two 29 s
  // stands when the car's box grew 0.81 -> 1.02 m beside the robot). Compared on the same grid with 2 cm for the spline reading;
  // within close_m of the vehicle's near end (too close for a new line anyway) the cushion approved_tol_m is dropped (the plain
  // hard margin on the grid). Unset = the car.
  static const double nero_grid = [] {
    const char * v = std::getenv("NERO_SOA_FRAG_GRID");
    return (v != nullptr && *v) ? std::atof(v) : -1.0;
  }();
  if (nero_grid > 0.0 && parameters->quantize_size > 1.0e-3 && approved_shift * need > 0.0) {
    const double q = parameters->quantize_size;
    const bool close = nero_grid > 1.5 && o.longitudinal - 0.5 * o.length < nero_grid;
    const double need_m =
      close ? std::abs(calcShiftLength(isOnRight(o), o.overhang_points.front().first, 0.5 * vehicle_width + hard))
            : std::abs(need);
    if (std::abs(approved_shift) >= std::round(need_m / q) * q - 0.02) return true;
  }
  static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
  RCLCPP_INFO_THROTTLE(
    rclcpp::get_logger(logger_namespace), steady_clock, 1000,
    "[NERO_SOA_FRAG] %s: the approved shift at it %.2f m does not keep the hard margin (needs %.2f m): its "
    "feasibility is checked",
    hexId(o.object.object_id).c_str(), approved_shift, need);
  return false;
}

// NERO_SOA_FRAG_PLAN=1 (ownlane-2 2026-11-25, QUEUE SOAFRAG-SIM, 24 Nov 13:01:57 "it stopped" at c4df): the shift this check asks of a
// carried vehicle (hard + approved_tol_m), so the generator can plan the vehicle's line to it; 0 when the vehicle is not carried
double planNeed(
  const ObjectData & o, const double vehicle_width, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & e = env();
  if (!e.on || o.overhang_points.empty() || !carried(o)) return 0.0;
  const auto & op = parameters->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
  const double hard = o.is_parked ? op.lateral_hard_margin_for_parked_vehicle : op.lateral_hard_margin;
  return calcShiftLength(isOnRight(o), o.overhang_points.front().first, 0.5 * vehicle_width + hard + e.approved_tol_m);
}

// soa-1 (NERO_SOA_FRAG_STAND): does the approved shift at this object keep its class hard margin (without approved_tol_m)?
bool keepsHardMargin(
  const ObjectData & o, const double approved_shift, const double vehicle_width,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (o.overhang_points.empty()) return false;
  const auto & op = parameters->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
  const double hard = o.is_parked ? op.lateral_hard_margin_for_parked_vehicle : op.lateral_hard_margin;
  const double need = calcShiftLength(isOnRight(o), o.overhang_points.front().first, 0.5 * vehicle_width + hard);
  if (std::abs(need) < 1.0e-3) return true;
  // NERO_SOA_FRAG_GRID (ownlane): the same comparison on the module's quantize grid (2 cm for the spline reading)
  static const bool nero_grid = [] {
    const char * v = std::getenv("NERO_SOA_FRAG_GRID");
    return v != nullptr && std::atof(v) > 0.0;
  }();
  if (nero_grid && parameters->quantize_size > 1.0e-3 && approved_shift * need > 0.0) {
    const double q = parameters->quantize_size;
    return std::abs(approved_shift) >= std::round(std::abs(need) / q) * q - 0.02;
  }
  return approved_shift * need > 0.0 && std::abs(approved_shift) >= std::abs(need);
}

// update the track table with this cycle's object (after the history decision); an UNKNOWN stops standing only after
// moving_time of being faster than moving_v (as the module's registry)
void see(
  const ObjectData & o, const double now, const double avg_s, const double moving_v, const double moving_time)
{
  auto & m = tracks();
  Key k;
  std::copy(o.object.object_id.uuid.begin(), o.object.object_id.uuid.end(), k.begin());
  auto & tr = m[k];
  tr.t = now;  // first: an entry the history decision just made has t 0 and would be pruned below
  static double last_prune = 0.0;
  if (now - last_prune > 1.0) {  // ids unseen for 5 s, once a second (not per object)
    last_prune = now;
    for (auto it = m.begin(); it != m.end();) {
      it = now - it->second.t > 5.0 ? m.erase(it) : std::next(it);
    }
  }
  if (
    utils::getHighestProbLabel(o.object.classification) !=
    autoware_perception_msgs::msg::ObjectClassification::UNKNOWN) {
    return;
  }
  const auto & p = o.object.kinematics.initial_pose_with_covariance.pose;
  const auto & tw = o.object.kinematics.initial_twist_with_covariance.twist;
  const double yaw = tf2::getYaw(p.orientation);
  const double vx = std::cos(yaw) * tw.linear.x - std::sin(yaw) * tw.linear.y;
  const double vy = std::sin(yaw) * tw.linear.x + std::cos(yaw) * tw.linear.y;
  const double a = tr.ut < 0.0 ? 1.0 : std::clamp((now - tr.ut) / std::max(avg_s, 0.1), 0.0, 1.0);
  tr.uvx += a * (vx - tr.uvx);
  tr.uvy += a * (vy - tr.uvy);
  if (std::hypot(tw.linear.x, tw.linear.y) > moving_v) {
    if (tr.ufast_t < 0.0) tr.ufast_t = now;
    if (now - tr.ufast_t > moving_time) tr.ustand_t = -1.0;
  } else {
    tr.ufast_t = -1.0;
    if (tr.ustand_t < 0.0) tr.ustand_t = now;
  }
  tr.ux = p.position.x;
  tr.uy = p.position.y;
  tr.ut = now;
}
}  // namespace nero_frag

// NERO_SOA_CROSSWISE=<min_deg>,<stop_s>,<kerb_m> (parkrow 2026-11-26, PERPPARK-1126, capture 26 Nov 15:43:55): a vehicle
// standing crosswise (>= min_deg to ego's lane) at the kerb of ego's lane, still for >= max(stop_s, the ambiguous vehicle's
// th_stopped_time) and moved no more than its th_moving_distance, is an avoidance target passed on the lane side, when the
// kerb side has no lane (no road, shoulder or opposite lane) and the other side has a lane of ego's direction. Stock: its
// heading makes it MERGING / DEVIATING, a body across the path is "never avoid" (merging_vehicle.th_overhang_distance 0.0), and
// on ego's lane with a road beside it IS_NOT_PARKING_OBJECT, so obstacle_stop held the robot behind a row of cars parked
// perpendicular in the rightmost of three lanes for as long as they stayed (takeover). Every other check of the module
// (drivable room, margins, safety checks against traffic in the lanes it shifts into) is unchanged; a vehicle that moves is
// MOVING_OBJECT before this rule (stock) and one standing less than stop_s is judged as stock. kerb_m: the body reaches to
// within this of the kerb-side bound of its lane. Optional <row_m>,<row_s> (default 12, 0.5; row_m 0 = off): a crosswise vehicle
// whose centre is within row_m of one that qualified (at the same kerb, within the last 2 s) needs only row_s still: the next car
// of a parked row, hidden behind the row until the robot is beside it (15:44 ded3: first seen 9.6 m ahead while the module was
// returning after the first three; 3 s of "never avoid" put obstacle_stop's hard stop in front of it). Optional <hold_m> (default
// = row_m): the module's return starts hold_m further past a crosswise target (its length along the path is extended by hold_m), so
// the robot stays out of the parked row while a car hidden behind the last one can still show (the return had begun when ded3
// showed, and the returning path ran into it). Optional <v_pass> m/s (default 0 = none): the module's path speed is capped at v_pass
// from 8 m before to the end of each crosswise vehicle, also for 3 s after it has started to move (then MOVING_OBJECT, no target),
// never asking more than 1.0 m/s2 from the robot's speed now, so a car that reverses out of the row while the robot passes it is braked
// for gently (sim move97: passing at 4.2 m/s, 97ba reversing out at 1 m/s cost obstacle_stop -2.99 m/s2 over 1 s). Unset = stock.
namespace nero_cross
{
struct Env
{
  bool on{false};
  double min_deg{60.0};
  double stop_s{3.0};
  double kerb_m{0.5};
  double row_m{12.0};
  double row_s{0.5};
  double hold_m{-1.0};
  double v_pass{0.0};
};
struct Qual
{
  double t;
  double x;
  double y;
  int side;
};
std::unordered_map<std::string, Qual> & registry()
{
  static std::unordered_map<std::string, Qual> r;
  return r;
}

const Env & env()
{
  static const Env e = [] {
    Env r;
    if (const char * v = std::getenv("NERO_SOA_CROSSWISE"); v && *v) {
      r.on = std::sscanf(
               v, "%lf,%lf,%lf,%lf,%lf,%lf,%lf", &r.min_deg, &r.stop_s, &r.kerb_m, &r.row_m, &r.row_s, &r.hold_m, &r.v_pass) >= 1;
      if (r.hold_m < 0.0) r.hold_m = std::max(r.row_m, 0.0);
      std::fprintf(
        stderr,
        "[NERO_SOA_CROSSWISE] %s: >= %.0f deg, still >= %.1f s, body within %.2f m of the kerb; next car of a row within %.1f m: "
        "still >= %.1f s; return held %.1f m past it; pass speed beside it %.2f m/s (0 = none)\n",
        r.on ? "on" : "not understood (off)", r.min_deg, r.stop_s, r.kerb_m, r.row_m, r.row_s, r.hold_m, r.v_pass);
    }
    return r;
  }();
  return e;
}

// +1: parked at the right kerb of ego's lane (pass it on the left), -1: at the left kerb (pass on the right), 0: not this rule
int kerbSide(
  const ObjectData & o, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters, double & yaw_deg, double & kerb_gap, const double now_s,
  bool & by_row)
{
  const auto & e = env();
  by_row = false;
  if (!e.on || o.is_within_intersection) return 0;
  const bool full = o.stop_time >= std::max(e.stop_s, parameters->time_threshold_for_ambiguous_vehicle);
  if (!full && !(e.row_m > 0.0 && o.stop_time >= e.row_s)) return 0;
  if (calc_distance2d(o.init_pose, o.getPose()) > parameters->distance_threshold_for_ambiguous_vehicle) return 0;
  const auto & ll = o.overhang_lanelet;
  if (ll.id() == lanelet::InvalId || ll.centerline2d().size() < 2) return 0;
  const auto centre = lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(o.getPosition())).basicPoint();
  if (!boost::geometry::within(centre, ll.polygon2d().basicPolygon())) return 0;  // its centre on ego's lane
  const auto closest = nero_geom_fast::getClosestCenterPose(ll, o.getPosition());
  double dev = std::abs(autoware_utils::normalize_radian(calc_yaw_deviation(closest, o.getPose())));
  dev = std::min(dev, M_PI - dev);
  yaw_deg = dev * 180.0 / M_PI;
  if (yaw_deg < e.min_deg) return 0;
  const auto & rh = planner_data->route_handler;
  const bool any_r = rh->getRightLanelet(ll, true, true).has_value() || !rh->getRightOppositeLanelets(ll).empty();
  const bool any_l = rh->getLeftLanelet(ll, true, true).has_value() || !rh->getLeftOppositeLanelets(ll).empty();
  const auto same_dir = [](const std::optional<lanelet::ConstLanelet> & n) {
    return n.has_value() && n->attributeOr(lanelet::AttributeName::Subtype, "") == std::string("road");
  };
  const bool road_r = same_dir(rh->getRightLanelet(ll, true, false));
  const bool road_l = same_dir(rh->getLeftLanelet(ll, true, false));
  const auto poly = autoware_utils::to_polygon2d(o.object);
  const auto gap_to = [&](const lanelet::ConstLineString2d & b) {
    autoware_utils::LineString2d ls;
    for (const auto & p : b) ls.emplace_back(p.x(), p.y());
    return boost::geometry::intersects(poly, ls) ? 0.0 : boost::geometry::distance(poly, ls);
  };
  int side = 0;
  if (!any_r && road_l) {
    kerb_gap = gap_to(ll.rightBound2d());
    side = kerb_gap <= e.kerb_m ? 1 : 0;
  } else if (!any_l && road_r) {
    kerb_gap = gap_to(ll.leftBound2d());
    side = kerb_gap <= e.kerb_m ? -1 : 0;
  }
  if (side == 0) return 0;
  auto & reg = registry();
  for (auto it = reg.begin(); it != reg.end();) {
    it = now_s - it->second.t > 30.0 ? reg.erase(it) : std::next(it);
  }
  const auto id = nero_frag::hexId(o.object.object_id);
  const auto & p = o.getPosition();
  if (!full) {  // the next car of a row: a neighbour within row_m qualified at the same kerb within the last 2 s
    bool row = false;
    for (const auto & [k, q] : reg) {
      row = row || (k != id && q.side == side && now_s - q.t <= 2.0 && std::hypot(q.x - p.x, q.y - p.y) <= e.row_m);
    }
    if (!row) return 0;
    by_row = true;
  }
  reg[id] = Qual{now_s, p.x, p.y, side};
  return side;
}
}  // namespace nero_cross

bool neroCrossTarget(const ObjectData & obj, const double now_s, double & v_pass, double & hold_m)
{
  const auto & e = nero_cross::env();
  if (!e.on) return false;
  const auto & reg = nero_cross::registry();
  const auto it = reg.find(nero_frag::hexId(obj.object.object_id));
  if (it == reg.end() || now_s - it->second.t > 3.0) return false;
  v_pass = e.v_pass;
  hold_m = e.hold_m;
  return true;
}

// ---- nero (2026-12-03, soacrawl job, QUEUE PARKCRAWL-1129; 29 Nov C#6 19:31 "bad": 12 s at 1.0 m/s past parked car 4e52 with the
// opposite lane free).
//  NERO_SOA_INLANE_OUT=<gap_m>[,<behind_m>,<ahead_m>,<v_move>,<ahead_s>,<vru_clear>,<vru_ahead_m>,<clear_s>,<behind_s>,<veh_clear>,
//                      <onc_clear>]
//     NERO_SOA_INLANE_SOFT caps an object's margin at the in-lane margin (the body 0.1 m inside the own lane's line) and
//     NERO_SOA_INLANE_HOLD keeps that cap (at max(in-lane, hard)) while the object stays a target. When the box pokes so far in that
//     the capped margin leaves the body less than obstacle_slow_down's full-speed gap to the box (its car-static table: the 1.0 m/s
//     floor at <= min_lat_margin 0.4, full speed at max_lat_margin 0.5), the robot crawls past at the floor although the lane beside
//     may be free. C#6 (sim 1203-162739 / 163311 / 164445, the 29 Nov build 163004): 4e52 in-lane 0.62-0.63 -> held at the hard 0.71
//     (body-to-box 0.30 by this module, 0.15-0.39 by obstacle_slow_down): 9-12 s at 1.0 m/s, the opposite lane empty; with the hold
//     off (what-if 1203-163538) the stock 1.06 passed at 0.55 m with no floor.
//     With this switch the cap (in-lane or held) gives way to the stock margin when the capped margin - half the vehicle width <
//     gap_m (default 0.5) and the side the shift goes to has been clear for clear_s (1.0 s); a busy side brings the cap back at once
//     (the robot keeps the hard margin and obstacle_slow_down slows it, as today). Clear = none of these on that side, from 0.3 m off
//     the path centre out to where the deeper (stock) line would put the robot's body side (B) plus a clearance:
//       - a pedestrian / bicycle (any speed) within B + vru_clear (1.5 m), from 3 m behind ego to the object's far end + vru_ahead_m (8);
//       - an oncoming or crossing vehicle (heading >= 60 deg off the path) moving >= v_move (1.0 m/s) within B + onc_clear (2.5 m),
//         from 3 m behind ego to the object's far end + ahead_m (30) + ahead_s (6 s) x its speed;
//       - a vehicle moving with the robot >= v_move in another track (its centre >= 1.0 m further out than ego's) within B + veh_clear
//         (3.0 m): behind within max(behind_m (60), behind_s (8 s) x its closing speed), ahead up to the object's far end + 10 m.
//         These cover NERO_SOA_SIDE's move-out check (RSS, lateral_distance_max_threshold 2.0 m, cars behind / alongside): a release
//         it would call unsafe makes SIDE pause the move and stop before the target (S5 sim 1203-171642, c4 with 30 m / 4 s / 1.5 m:
//         `[NERO_SOA_SIDE] 4d39 46.6 m behind 9.9 m/s unsafe for the move out (plan 1.50 m ...)` -> 9 s + 7 s stands at 5823).
//     (C#6: a65a, a person walking 3.7-4.0 m left of the path at the far side of the opposite lane, is outside B + 1.5 = 3.4 m.)
//     Once the cap has come back for an object (its side busy, or its gap >= gap_m again) after the robot had moved out past the
//     capped line, that object is not released again while it stays tracked (no left-right-left, CAP1122-WEAVE (b)); a cap back
//     before the robot moved out (the object still far ahead) moves nothing and leaves a later release possible.
//     A vehicle in the robot's own track (a follower or a leader on its line) does not make the side busy. The hard margin, the
//     drivable bound and every other check judge the deeper line as any pass over the line. Unset = the car.
//     Log [NERO_SOA_INLANE_OUT] (release / cap back / waiting, per object).
namespace nero_inlane_out
{
struct Cfg
{
  bool on{false};
  double gap_m{0.5}, behind_m{60.0}, ahead_m{30.0}, v_move{1.0}, ahead_s{6.0}, vru_clear{1.5}, vru_ahead_m{8.0}, clear_s{1.0},
    behind_s{8.0}, veh_clear{3.0}, onc_clear{2.5};
};
inline const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg r;
    const char * v = std::getenv("NERO_SOA_INLANE_OUT");
    if (v == nullptr || !*v) return r;
    r.on = true;
    std::sscanf(
      v, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &r.gap_m, &r.behind_m, &r.ahead_m, &r.v_move, &r.ahead_s, &r.vru_clear,
      &r.vru_ahead_m, &r.clear_s, &r.behind_s, &r.veh_clear, &r.onc_clear);
    return r;
  }();
  return c;
}
struct Mover
{
  double s, l, v, rel_deg;  // arc length from ego along the path, lateral (+ left), speed, heading relative to the path
  uint8_t label;
  std::string id;
  bool vru;
};
struct Out
{
  std::chrono::steady_clock::time_point seen{};
  bool released{false}, revoked{false};  // revoked: the cap came back once -> no second release (no weave)
};
struct Road  // who moved on it at one list (filterTargetObjects)
{
  std::chrono::steady_clock::time_point at{};
  std::vector<Mover> movers;
  geometry_msgs::msg::Point ego;
  double ego_l{0.0}, ego_v{0.0};
};
// (31 Dec 2026: whether a side has been clear for clear_s is a matter of the road, not of what is passed. It was counted per number: a wall
// gets a new one every second or so, and beside it the count began again each time: 1.1 m aside instead of 1.5 m, 0.57 m beside the wall
// at 1.0 m/s with 4 m free. 23 Dec, driven again in the simulator, 1231-202746)
struct State
{
  std::deque<Road> roads;  // of the last clear_s, the newest last, never empty while asked
  std::chrono::steady_clock::time_point watched_since{};
  std::map<std::string, Out> out;  // per target (uuid bytes)
};
inline State & st()
{
  static State s;
  return s;
}
inline std::string id8(const unique_identifier_msgs::msg::UUID & u)
{
  char b[16];
  std::snprintf(b, sizeof(b), "%02x%02x", u.uuid[0], u.uuid[1]);
  return b;
}
// the movers near the path this cycle, in the path's frame (ego = 0). One copy-free projector per cycle (nero_proj::Proj, the
// module's NERO_SOA_PROJ_FAST helper) and one cumulative arc length: one nearest-segment scan per mover, no path copies.
inline void collect(const PathWithLaneId & path, const std::shared_ptr<const PlannerData> & planner_data)
{
  using autoware_perception_msgs::msg::ObjectClassification;
  if (!cfg().on) return;
  auto & roads = st().roads;
  const auto now = std::chrono::steady_clock::now();
  while (!roads.empty() && std::chrono::duration<double>(now - roads.front().at).count() > cfg().clear_s) roads.pop_front();
  if (roads.empty()) st().watched_since = now;
  auto & S = roads.emplace_back();
  S.at = now;
  const auto & ego = planner_data->self_odometry->pose.pose;
  S.ego = ego.position;
  if (path.points.size() < 2 || !planner_data->dynamic_object) return;
  const auto & pts = path.points;
  const nero_proj::Proj<std::vector<PathPointWithLaneId>> proj(pts);
  const auto * pj = &proj;
  std::vector<double> cum(pts.size(), 0.0);
  for (size_t i = 1; i < pts.size(); ++i) {
    const auto & a = pts[i - 1].point.pose.position;
    const auto & b = pts[i].point.pose.position;
    cum[i] = cum[i - 1] + std::hypot(b.x - a.x, b.y - a.y);
  }
  // arc length and lateral offset (+ left) of p on the path, from its nearest segment
  const auto project = [&](const geometry_msgs::msg::Point & p, double & s, double & l, size_t & seg) {
    seg = pj->nearestSegment(p);
    const double lon = pj->lonToSegment(seg, p);
    s = cum[seg] + (std::isfinite(lon) ? lon : 0.0);
    const auto & a = pts[seg].point.pose.position;
    const auto & b = pts[seg + 1].point.pose.position;
    const double dx = b.x - a.x, dy = b.y - a.y, n = std::hypot(dx, dy);
    l = n > 1e-6 ? (dx * (p.y - a.y) - dy * (p.x - a.x)) / n : 0.0;
  };
  double s_ego = 0.0, l_ego = 0.0;
  size_t seg_ego = 0;
  project(ego.position, s_ego, l_ego, seg_ego);
  S.ego_l = l_ego;
  S.ego_v = std::abs(planner_data->self_odometry->twist.twist.linear.x);
  for (const auto & o : planner_data->dynamic_object->objects) {
    const auto & p = o.kinematics.initial_pose_with_covariance.pose;
    if (std::hypot(p.position.x - ego.position.x, p.position.y - ego.position.y) > 120.0) continue;
    const auto label = utils::getHighestProbLabel(o.classification);
    const auto & tw = o.kinematics.initial_twist_with_covariance.twist.linear;
    const double v = std::hypot(tw.x, tw.y);
    const bool vru = label == ObjectClassification::PEDESTRIAN || label == ObjectClassification::BICYCLE;
    if (!vru && v < cfg().v_move) continue;
    Mover m;
    double s_o = 0.0;
    size_t seg = 0;
    project(p.position, s_o, m.l, seg);
    m.s = s_o - s_ego;
    const double ph = tf2::getYaw(pts.at(seg).point.pose.orientation);
    double oy = tf2::getYaw(p.orientation);
    if (tw.x < 0.0) oy += M_PI;  // a twist backwards along the box: the motion's heading
    double d = std::remainder(oy - ph, 2.0 * M_PI);
    m.rel_deg = std::abs(d) * 180.0 / M_PI;
    m.v = v;
    m.label = label;
    m.vru = vru;
    m.id = id8(o.object_id);
    S.movers.push_back(m);
  }
}
// where a move goes to: the side, to where along the way (from the vehicle), and how far out its body reaches (from the path centre)
struct Room
{
  bool left;
  double until;
  double body;
  std::string who;  // it goes round: it does not make the side busy itself
};
// was it clear on this list? (why = the first object that made it busy)
inline bool sideClear(const Road & S, const Room & room, std::string * why)
{
  const auto & c = cfg();
  const auto & [left, until, body, me] = room;
  const auto & ego = st().roads.back().ego;
  const double far = until + std::hypot(ego.x - S.ego.x, ego.y - S.ego.y);
  const double ego_side = left ? S.ego_l : -S.ego_l;
  for (const auto & m : S.movers) {
    if (m.id == me) continue;
    const double side = left ? m.l : -m.l;
    if (side < 0.3) continue;  // the avoidance side only
    bool busy = false;
    const char * kind = "";
    if (m.vru) {
      busy = side < body + c.vru_clear && m.s > -3.0 && m.s < far + c.vru_ahead_m;
      kind = "a person / bicycle";
    } else if (m.rel_deg >= 60.0) {
      busy = side < body + c.onc_clear && m.s > -3.0 && m.s < far + c.ahead_m + c.ahead_s * m.v;
      kind = m.rel_deg >= 120.0 ? "oncoming" : "crossing";
    } else if (side >= ego_side + 1.0 && side < body + c.veh_clear) {  // another track than the robot's own (a follower / leader
                                                                     // on its line is not busy)
      if (m.s < 0.0) {
        busy = m.s > -std::max(c.behind_m, c.behind_s * std::max(m.v - S.ego_v, 0.0));
        kind = "coming up beside";
      } else {
        busy = m.s < far + 10.0;
        kind = "beside ahead";
      }
    }
    if (busy) {
      if (why) {
        char b[192];
        std::snprintf(
          b, sizeof(b), "%s %s (label %u, %.1f m/s, %.1f m %s, %.1f m %s of the path)", kind, m.id.c_str(), m.label, m.v,
          std::abs(m.s), m.s >= 0.0 ? "ahead" : "behind", std::abs(m.l), m.l >= 0.0 ? "left" : "right");
        *why = b;
      }
      return false;
    }
  }
  return true;
}
// and on every one of the last clear_s?
inline bool sideStaysClear(const Room & room, std::string * why)
{
  const auto & roads = st().roads;
  return std::all_of(roads.rbegin(), roads.rend(), [&](const auto & road) { return sideClear(road, room, why); });
}
inline bool isWatched()  // are there lists of all of the last clear_s?
{
  return !st().roads.empty() &&
         std::chrono::duration<double>(std::chrono::steady_clock::now() - st().watched_since).count() >= cfg().clear_s;
}
// the cap `capped` (< stock) leaves the body under gap_m to the box: release it (true -> the caller returns stock) when the side
// has been clear for clear_s; a busy side keeps / brings back the cap at once
// (31 Dec 2026: gap_m is the gap from which obstacle_slow_down goes at full speed past a car, 0.5 m. Past a thing without a name it does so
// from its whole margin on: there the cap is for a busy side only. 1231-182413, 173524: 10 s at 1.0 m/s, 0.55 m beside a wall, the other
// side free)
inline bool release(
  const ObjectData & object, const std::string & nkey, const double capped, const double stock, const double half_w,
  const char * what)
{
  const auto & c = cfg();
  if (!c.on || capped >= stock || st().roads.empty()) return false;
  const double gap = capped - half_w;
  const double enough = utils::static_obstacle_avoidance::isUnnamed(object) ? stock - half_w : c.gap_m;
  auto & S = st();
  const auto now = std::chrono::steady_clock::now();
  for (auto it = S.out.begin(); it != S.out.end();) {  // forget objects not seen for 5 s
    if (it->first != nkey && std::chrono::duration<double>(now - it->second.seen).count() > 5.0) {
      it = S.out.erase(it);
    } else {
      ++it;
    }
  }
  auto & o = S.out[nkey];
  o.seen = now;
  const auto & u = object.object.object_id.uuid;
  const bool left = utils::static_obstacle_avoidance::isOnRight(object);
  // the capped and the stock (deeper) lines, toward the shift side, from the path centre
  const double ovh = object.overhang_points.empty() ? 0.0 : object.overhang_points.front().first;
  const double line_cap = std::abs(calcShiftLength(left, ovh, capped));
  const double line_stock = std::abs(calcShiftLength(left, ovh, stock));
  const double body = line_stock + half_w;
  const double ego_side = left ? S.roads.back().ego_l : -S.roads.back().ego_l;
  const bool moved_out = ego_side > line_cap + 0.05;  // the robot is out past the capped line
  if (gap >= enough) {
    if (o.released) {
      o.revoked = o.revoked || moved_out;
      RCLCPP_INFO(
        rclcpp::get_logger("static_obstacle_avoidance"),
        "[NERO_SOA_INLANE_OUT] %02x%02x: the %s margin %.2f leaves %.2f m to the box (>= %.2f): the in-lane cap is kept", u[0], u[1],
        what, capped, gap, enough);
    }
    o.released = false;
    return false;
  }
  std::string why;
  if (!sideStaysClear({left, object.longitudinal + std::max(object.length, 0.0), body, id8(object.object.object_id)}, &why)) {
    static rclcpp::Clock busy_clock(RCL_STEADY_TIME);
    if (o.released) {
      o.revoked = o.revoked || moved_out;
      RCLCPP_INFO(
        rclcpp::get_logger("static_obstacle_avoidance"),
        "[NERO_SOA_INLANE_OUT] %02x%02x: cap back (%s margin %.2f, %.2f m to the box; line %.2f -> %.2f, ego %.2f): the %s side is "
        "busy: %s%s",
        u[0], u[1], what, capped, gap, line_stock, line_cap, ego_side, left ? "left" : "right", why.c_str(),
        moved_out ? " (the robot had moved out: no second release for this object)" : "");
    } else {
      RCLCPP_INFO_THROTTLE(
        rclcpp::get_logger("static_obstacle_avoidance"), busy_clock, 1000,
        "[NERO_SOA_INLANE_OUT] %02x%02x: cap kept (%s margin %.2f, %.2f m to the box < %.2f): the %s side is busy: %s", u[0], u[1],
        what, capped, gap, enough, left ? "left" : "right", why.c_str());
    }
    o.released = false;
    return false;
  }
  if (!o.released && !o.revoked && isWatched()) {
    o.released = true;
    RCLCPP_INFO(
      rclcpp::get_logger("static_obstacle_avoidance"),
      "[NERO_SOA_INLANE_OUT] %02x%02x: in-lane cap released: the %s margin %.2f leaves %.2f m to the box (< %.2f); the %s side "
      "clear for %.1f s or more up to %.2f m -> stock %.2f (line %.2f -> %.2f)",
      u[0], u[1], what, capped, gap, enough, left ? "left" : "right", c.clear_s, body, stock, line_cap, line_stock);
  }
  return o.released;
}
}  // namespace nero_inlane_out

namespace filtering_utils
{
/**
 * @brief check whether the object is avoidance target object type.
 * @param object data.
 * @param parameters.
 * @return if the object is avoidance target object type, return true.
 */
bool isAvoidanceTargetObjectType(
  const PredictedObject & object, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto object_type = utils::getHighestProbLabel(object.classification);

  if (parameters->object_parameters.count(object_type) == 0) {
    return false;
  }

  return parameters->object_parameters.at(object_type).is_avoidance_target;
}

/**
 * @brief check whether the object is safety check target object type.
 * @param object data.
 * @param parameters.
 * @return if the object is safety check target object type, return true.
 */
bool isSafetyCheckTargetObjectType(
  const PredictedObject & object, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto object_type = utils::getHighestProbLabel(object.classification);

  if (parameters->object_parameters.count(object_type) == 0) {
    return false;
  }

  return parameters->object_parameters.at(object_type).is_safety_check_target;
}

/**
 * @brief check whether the object type is ObjectClassification::UNKNOWN.
 * @param object data.
 * @return if the object label whose probability is the highest among the candidate is UNKNOWN,
 * return true.
 */
bool isUnknownTypeObject(const ObjectData & object)
{
  const auto object_type = utils::getHighestProbLabel(object.object.classification);
  return object_type == ObjectClassification::UNKNOWN;
}

/**
 * @brief classify object by whether it's vehicle or not.
 * @param object data.
 * @return if the object type is vehicle, return true.
 */
bool isVehicleTypeObject(const ObjectData & object)
{
  const auto object_type = utils::getHighestProbLabel(object.object.classification);

  if (object_type == ObjectClassification::PEDESTRIAN) {
    return false;
  }

  if (object_type == ObjectClassification::BICYCLE) {
    return false;
  }

  return true;
}

/**
 * @brief check whether the object is moving or not.
 * @param object data.
 * @param parameters.
 * @return if the object keeps moving more than threshold time duration, return true. if the object
 * hasn't been moving for more than threshold time, this function return false even if the object
 * speed is NOT zero.
 */
bool isMovingObject(
  const ObjectData & object, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto object_type = utils::getHighestProbLabel(object.object.classification);
  const auto object_parameter = parameters->object_parameters.at(object_type);
  return object.move_time > object_parameter.moving_time_threshold;
}

/// its speed in this cycle, not for how long it has had it (isMovingObject)
bool isFasterThanStanding(const ObjectData & object, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & v = object.object.kinematics.initial_twist_with_covariance.twist.linear;
  return std::hypot(v.x, v.y) >
         parameters->object_parameters.at(utils::getHighestProbLabel(object.object.classification)).moving_speed_threshold;
}

bool isWithinCrosswalk(
  const ObjectData & object,
  const std::shared_ptr<const lanelet::routing::RoutingGraphContainer> & overall_graphs)
{
  using Point = boost::geometry::model::d2::point_xy<double>;

  const Point p_object{object.getPosition().x, object.getPosition().y};

  // get conflicting crosswalk crosswalk
  constexpr int PEDESTRIAN_GRAPH_ID = 1;
  const auto conflicts =
    overall_graphs->conflictingInGraph(object.overhang_lanelet, PEDESTRIAN_GRAPH_ID);

  constexpr double THRESHOLD = 2.0;
  for (const auto & crosswalk : conflicts) {
    auto polygon = crosswalk.polygon2d().basicPolygon();

    boost::geometry::correct(polygon);

    // ignore objects around the crosswalk
    if (boost::geometry::distance(p_object, polygon) < THRESHOLD) {
      return true;
    }
  }

  return false;
}

bool isWithinIntersection(
  const ObjectData & object, const std::shared_ptr<RouteHandler> & route_handler)
{
  const std::string area_id = object.overhang_lanelet.attributeOr("intersection_area", "else");
  if (area_id == "else") {
    return false;
  }

  if (!std::atoi(area_id.c_str())) {
    return false;
  }

  const std::string location = object.overhang_lanelet.attributeOr("location", "else");
  if (location == "private") {
    return false;
  }

  const auto polygon_opt =
    route_handler->getLaneletMapPtr()->polygonLayer.find(std::atoi(area_id.c_str()));
  if (polygon_opt == route_handler->getLaneletMapPtr()->polygonLayer.end()) {
    return false;
  }
  const auto & polygon = *polygon_opt;

  return boost::geometry::within(
    lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPosition()))
      .basicPoint(),
    lanelet::utils::to2D(polygon.basicPolygon()));
}

bool isWithinFreespace(
  const ObjectData & object, const std::shared_ptr<RouteHandler> & route_handler)
{
  auto polygons = lanelet::utils::query::getAllParkingLots(route_handler->getLaneletMapPtr());
  if (polygons.empty()) {
    return false;
  }

  std::sort(polygons.begin(), polygons.end(), [&object](const auto & a, const auto & b) {
    const double a_distance = boost::geometry::distance(
      lanelet::utils::to2D(a).basicPolygon(),
      lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPosition()))
        .basicPoint());
    const double b_distance = boost::geometry::distance(
      lanelet::utils::to2D(b).basicPolygon(),
      lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPosition()))
        .basicPoint());
    return a_distance < b_distance;
  });

  return boost::geometry::within(
    lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPosition()))
      .basicPoint(),
    lanelet::utils::to2D(polygons.front().basicPolygon()));
}

/**
 * @brief check whether the object is on ego driving lane.
 * @param object data.
 * @param route handler.
 * @return if the object is on ego lane, return true.
 */
bool isOnEgoLane(const ObjectData & object, const std::shared_ptr<RouteHandler> & route_handler)
{
  if (boost::geometry::within(
        lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPosition()))
          .basicPoint(),
        object.overhang_lanelet.polygon2d().basicPolygon())) {
    return true;
  }

  // push previous lanelet
  lanelet::ConstLanelets prev_lanelet;
  if (route_handler->getPreviousLaneletsWithinRoute(object.overhang_lanelet, &prev_lanelet)) {
    if (boost::geometry::within(
          lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPosition()))
            .basicPoint(),
          prev_lanelet.front().polygon2d().basicPolygon())) {
      return true;
    }
  }

  // push next lanelet
  lanelet::ConstLanelet next_lanelet;
  if (route_handler->getNextLaneletWithinRoute(object.overhang_lanelet, &next_lanelet)) {
    if (boost::geometry::within(
          lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPosition()))
            .basicPoint(),
          next_lanelet.polygon2d().basicPolygon())) {
      return true;
    }
  } else {
    for (const auto & lane : route_handler->getNextLanelets(object.overhang_lanelet)) {
      if (boost::geometry::within(
            lanelet::utils::to2D(lanelet::utils::conversion::toLaneletPoint(object.getPosition()))
              .basicPoint(),
            lane.polygon2d().basicPolygon())) {
        return true;
      }
    }
  }

  return false;
}

bool isParallelToEgoLane(const ObjectData & object, const double threshold)
{
  const auto closest_pose =
    nero_geom_fast::getClosestCenterPose(object.overhang_lanelet, object.getPosition());
  const auto yaw_deviation = std::abs(calc_yaw_deviation(closest_pose, object.getPose()));

  return yaw_deviation < threshold || yaw_deviation > M_PI - threshold;
}

bool isMergingToEgoLane(const ObjectData & object)
{
  const auto closest_pose =
    nero_geom_fast::getClosestCenterPose(object.overhang_lanelet, object.getPosition());
  const auto yaw_deviation = calc_yaw_deviation(closest_pose, object.getPose());

  if (isOnRight(object)) {
    if (yaw_deviation < 0.0 && -1.0 * M_PI_2 < yaw_deviation) {
      return false;
    }

    if (yaw_deviation > M_PI_2) {
      return false;
    }
  } else {
    if (yaw_deviation > 0.0 && M_PI_2 > yaw_deviation) {
      return false;
    }

    if (yaw_deviation < -1.0 * M_PI_2) {
      return false;
    }
  }

  return true;
}

/**
 * @brief check whether the object is parking on road shoulder.
 * @param object polygon.
 * @param avoidance module data.
 * @param route handler.
 * @param parameters.
 * @return if the object is close to road shoulder of the lane, return true.
 */
// lateavoid research (log only): NERO_SOA_LATE_DEBUG=1 prints the parked-vehicle check's inputs per vehicle and cycle
void nero_late_parked_debug(
  const ObjectData & object, const char * side, const lanelet::Id bound_ll, const double center_to_bound, const double arc_dist,
  const double arc_len, const double shiftable_distance)
{
  static const bool dbg = std::getenv("NERO_SOA_LATE_DEBUG") != nullptr;
  if (!dbg) return;
  const auto c = lanelet::utils::to2D(object.overhang_lanelet.centerline());
  RCLCPP_INFO(
    rclcpp::get_logger("static_obstacle_avoidance"),
    "[NERO_SOA_LATE] %s parked check: overhang_lanelet %ld (turn %s, len %.1f) side %s bound lanelet %ld centre->bound %.2f "
    "arc dist %.2f at arc %.1f shiftable %.2f ratio %.2f long %.1f in_ix %d",
    nero_frag::hexId(object.object.object_id).c_str(), object.overhang_lanelet.id(),
    object.overhang_lanelet.attributeOr("turn_direction", "-"), static_cast<double>(lanelet::geometry::length(c)), side, bound_ll, center_to_bound,
    arc_dist, arc_len, shiftable_distance, object.shiftable_ratio, object.longitudinal, object.is_within_intersection);
}

bool isParkedVehicle(
  ObjectData & object, const AvoidancePlanningData & data,
  const std::shared_ptr<RouteHandler> & route_handler,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  using lanelet::geometry::distance2d;
  using lanelet::geometry::toArcCoordinates;
  using lanelet::utils::to2D;
  using lanelet::utils::conversion::toLaneletPoint;

  if (object.is_within_intersection) {
    return false;
  }

  const auto centerline_pos =
    nero_geom_fast::getClosestCenterPose(object.overhang_lanelet, object.getPosition()).position;

  bool is_left_side_parked_vehicle = false;
  if (!isOnRight(object)) {
    const auto most_left_lanelet = [&]() {
      auto same_direction_lane =
        route_handler->getMostLeftLanelet(object.overhang_lanelet, true, true);
      const lanelet::Attribute & sub_type =
        same_direction_lane.attribute(lanelet::AttributeName::Subtype);
      if (sub_type == "road_shoulder") {
        return same_direction_lane;
      }

      const auto opposite_lanes = route_handler->getLeftOppositeLanelets(same_direction_lane);
      if (opposite_lanes.empty()) {
        return same_direction_lane;
      }

      return static_cast<lanelet::ConstLanelet>(
        route_handler->getMostRightLanelet(opposite_lanes.front()).invert());
    }();

    const auto center_to_left_boundary = distance2d(
      to2D(most_left_lanelet.leftBound().basicLineString()),
      to2D(toLaneletPoint(centerline_pos)).basicPoint());

    double object_shiftable_distance =
      center_to_left_boundary - 0.5 * object.object.shape.dimensions.y;

    const lanelet::Attribute & sub_type =
      most_left_lanelet.attribute(lanelet::AttributeName::Subtype);
    if (sub_type == "road_shoulder") {
      // assuming it's parked vehicle if its CoG is within road shoulder lanelet.
      if (boost::geometry::within(
            to2D(toLaneletPoint(object.getPosition())).basicPoint(),
            most_left_lanelet.polygon2d().basicPolygon())) {
        return true;
      }
    } else {
      // assuming there is 0.5m road shoulder even if it's not defined explicitly in HDMap.
      object_shiftable_distance += parameters->object_check_min_road_shoulder_width;
    }

    const auto arc_coordinates = toArcCoordinates(
      to2D(object.overhang_lanelet.centerline().basicLineString()),
      to2D(toLaneletPoint(object.getPosition())).basicPoint());
    object.shiftable_ratio = arc_coordinates.distance / object_shiftable_distance;

    is_left_side_parked_vehicle = object.shiftable_ratio > parameters->object_check_shiftable_ratio;
    nero_late_parked_debug(object, "left", most_left_lanelet.id(), center_to_left_boundary, arc_coordinates.distance,
      arc_coordinates.length, object_shiftable_distance);
  }

  bool is_right_side_parked_vehicle = false;
  if (isOnRight(object)) {
    const auto most_right_lanelet = [&]() {
      auto same_direction_lane =
        route_handler->getMostRightLanelet(object.overhang_lanelet, true, true);
      const lanelet::Attribute & sub_type =
        same_direction_lane.attribute(lanelet::AttributeName::Subtype);
      if (sub_type == "road_shoulder") {
        return same_direction_lane;
      }

      const auto opposite_lanes = route_handler->getRightOppositeLanelets(same_direction_lane);
      if (opposite_lanes.empty()) {
        return same_direction_lane;
      }

      return static_cast<lanelet::ConstLanelet>(
        route_handler->getMostLeftLanelet(opposite_lanes.front()).invert());
    }();

    const auto center_to_right_boundary = distance2d(
      to2D(most_right_lanelet.rightBound().basicLineString()),
      to2D(toLaneletPoint(centerline_pos)).basicPoint());

    double object_shiftable_distance =
      center_to_right_boundary - 0.5 * object.object.shape.dimensions.y;

    const lanelet::Attribute & sub_type =
      most_right_lanelet.attribute(lanelet::AttributeName::Subtype);
    if (sub_type == "road_shoulder") {
      // assuming it's parked vehicle if its CoG is within road shoulder lanelet.
      if (boost::geometry::within(
            to2D(toLaneletPoint(object.getPosition())).basicPoint(),
            most_right_lanelet.polygon2d().basicPolygon())) {
        return true;
      }
    } else {
      // assuming there is 0.5m road shoulder even if it's not defined explicitly in HDMap.
      object_shiftable_distance += parameters->object_check_min_road_shoulder_width;
    }

    const auto arc_coordinates = toArcCoordinates(
      to2D(object.overhang_lanelet.centerline().basicLineString()),
      to2D(toLaneletPoint(object.getPosition())).basicPoint());
    object.shiftable_ratio = -1.0 * arc_coordinates.distance / object_shiftable_distance;

    is_right_side_parked_vehicle =
      object.shiftable_ratio > parameters->object_check_shiftable_ratio;
    nero_late_parked_debug(object, "right", most_right_lanelet.id(), center_to_right_boundary, arc_coordinates.distance,
      arc_coordinates.length, object_shiftable_distance);
  }

  if (!is_left_side_parked_vehicle && !is_right_side_parked_vehicle) {
    return false;
  }

  object.to_centerline =
    lanelet::utils::getArcCoordinates(data.current_lanelets, object.getPose()).distance;
  return std::abs(object.to_centerline) >= parameters->threshold_distance_object_is_on_center;
}

bool isCloseToStopFactor(
  ObjectData & object, const AvoidancePlanningData & data,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & rh = planner_data->route_handler;
  const auto & ego_pose = planner_data->self_odometry->pose.pose;

  // force avoidance for stopped vehicle
  bool is_close_to_stop_factor = false;

  // check traffic light
  const auto to_traffic_light =
    getDistanceToNextTrafficLight(object.getPose(), data.extend_lanelets);
  {
    is_close_to_stop_factor =
      to_traffic_light < parameters->object_ignore_section_traffic_light_in_front_distance;
  }

  // check crosswalk
  const auto to_crosswalk =
    utils::getDistanceToCrosswalk(ego_pose, data.extend_lanelets, *rh->getOverallGraphPtr()) -
    object.longitudinal;
  {
    const auto stop_for_crosswalk =
      to_crosswalk < parameters->object_ignore_section_crosswalk_in_front_distance &&
      to_crosswalk > -1.0 * parameters->object_ignore_section_crosswalk_behind_distance;
    is_close_to_stop_factor = is_close_to_stop_factor || stop_for_crosswalk;
  }

  object.to_stop_factor_distance = std::min(to_traffic_light, to_crosswalk);

  return is_close_to_stop_factor;
}

// NERO_SOA_STOPPED_DEVIATING (hopass, 2026-12-09): a vehicle turned off the lane's heading (MERGING / DEVIATING) whose
// box reaches past the threshold into ego's lane is "never avoid" upstream: it is taken to be pulling in or out, so ego
// waits. Field 12-09 09:15 (B): a car parked nose-in into a bay mapped as a road lane (2185232, so not "parked" by the
// shiftable ratio), its rear in ego's lane, stood still the whole time; obstacle_stop held the robot behind it until a
// person drove round. Once such a vehicle has stood still at least <s> seconds (and moved no more than the ambiguous
// vehicle's th_moving_distance), it is not "never" any more: it goes on to the ambiguous stopped vehicle rules (stop time,
// wait-and-see for MERGING / DEVIATING, the policy), like any other stopped vehicle. Unset / 0 = off.
double nero_stopped_deviating_s()
{
  static const double s = [] {
    const char * v = std::getenv("NERO_SOA_STOPPED_DEVIATING");
    const double r = v ? std::max(0.0, std::atof(v)) : 0.0;
    std::fprintf(stderr, "[NERO_SOA] stopped_deviating=%.1f\n", r);
    return r;
  }();
  return s;
}

bool neroStillTurnedVehicle(
  const ObjectData & object, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const double s = nero_stopped_deviating_s();
  if (s <= 0.0) return false;
  return object.stop_time > s &&
         autoware_utils::calc_distance2d(object.init_pose, object.getPose()) <=
           parameters->distance_threshold_for_ambiguous_vehicle;
}

bool isNeverAvoidanceTarget(
  ObjectData & object, const AvoidancePlanningData & data,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (object.is_within_intersection) {
    if (object.behavior == ObjectData::Behavior::NONE) {
      object.info = ObjectInfo::PARALLEL_TO_EGO_LANE;
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace), "object belongs to ego lane. never avoid it.");
      return true;
    }

    if (object.behavior == ObjectData::Behavior::MERGING) {
      object.info = ObjectInfo::MERGING_TO_EGO_LANE;
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace), "object belongs to ego lane. never avoid it.");
      return true;
    }
  }

  if (object.behavior == ObjectData::Behavior::MERGING) {
    object.info = ObjectInfo::MERGING_TO_EGO_LANE;
    if (
      isOnRight(object) && !object.is_parked && !neroStillTurnedVehicle(object, parameters) &&
      object.overhang_points.front().first > parameters->th_overhang_distance) {
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace),
        "merging vehicle. but overhang distance is larger than threshold.");
      return true;
    }
    if (
      !isOnRight(object) && !object.is_parked && !neroStillTurnedVehicle(object, parameters) &&
      object.overhang_points.front().first < -1.0 * parameters->th_overhang_distance) {
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace),
        "merging vehicle. but overhang distance is larger than threshold.");
      return true;
    }
  }

  if (object.behavior == ObjectData::Behavior::DEVIATING) {
    object.info = ObjectInfo::DEVIATING_FROM_EGO_LANE;
    if (
      isOnRight(object) && !object.is_parked && !neroStillTurnedVehicle(object, parameters) &&
      object.overhang_points.front().first > parameters->th_overhang_distance) {
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace),
        "deviating vehicle. but overhang distance is larger than threshold.");
      return true;
    }
    if (
      !isOnRight(object) && !object.is_parked && !neroStillTurnedVehicle(object, parameters) &&
      object.overhang_points.front().first < -1.0 * parameters->th_overhang_distance) {
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace),
        "deviating vehicle. but overhang distance is larger than threshold.");
      return true;
    }
  }

  if (object.is_on_ego_lane) {
    const auto right_lane =
      planner_data->route_handler->getRightLanelet(object.overhang_lanelet, true, true);
    if (right_lane.has_value() && isOnRight(object)) {
      const lanelet::Attribute & right_lane_sub_type =
        right_lane.value().attribute(lanelet::AttributeName::Subtype);
      if (right_lane_sub_type != "road_shoulder") {
        object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
        RCLCPP_DEBUG(
          rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
        return true;
      }

      const auto object_polygon = autoware_utils::to_polygon2d(object.object);
      const auto is_disjoint_right_lane =
        boost::geometry::disjoint(object_polygon, right_lane.value().polygon2d().basicPolygon());
      if (is_disjoint_right_lane) {
        object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
        RCLCPP_DEBUG(
          rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
        return true;
      }
    }

    const auto right_opposite_lanes =
      planner_data->route_handler->getRightOppositeLanelets(object.overhang_lanelet);
    if (!right_opposite_lanes.empty() && isOnRight(object) && !nero_filter::env().ambiguous_in_lane) {
      object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
      return true;
    }

    const auto left_lane =
      planner_data->route_handler->getLeftLanelet(object.overhang_lanelet, true, true);
    if (left_lane.has_value() && !isOnRight(object)) {
      const lanelet::Attribute & left_lane_sub_type =
        left_lane.value().attribute(lanelet::AttributeName::Subtype);
      if (left_lane_sub_type != "road_shoulder") {
        object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
        RCLCPP_DEBUG(
          rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
        return true;
      }

      const auto object_polygon = autoware_utils::to_polygon2d(object.object);
      const auto is_disjoint_left_lane =
        boost::geometry::disjoint(object_polygon, left_lane.value().polygon2d().basicPolygon());
      if (is_disjoint_left_lane) {
        object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
        RCLCPP_DEBUG(
          rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
        return true;
      }
    }

    const auto left_opposite_lanes =
      planner_data->route_handler->getLeftOppositeLanelets(object.overhang_lanelet);
    if (!left_opposite_lanes.empty() && !isOnRight(object) && !nero_filter::env().ambiguous_in_lane) {
      object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
      return true;
    }
  }

  if (isCloseToStopFactor(object, data, planner_data, parameters)) {
    if (object.is_on_ego_lane && !object.is_parked) {
      object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace), "object is close to stop factor. never avoid it.");
      return true;
    }
  }

  if (object.is_on_ego_lane && !object.is_parked) {
    const auto & ne = nero_filter::env();
    if (ne.stop_line_m > 0.0) {
      const double d = nero_filter::distanceToStopLineOrJunction(object, data.extend_lanelets);
      object.to_stop_factor_distance = std::min(object.to_stop_factor_distance, d);
      if (d < ne.stop_line_m) {
        object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
        RCLCPP_DEBUG(
          rclcpp::get_logger(logger_namespace),
          "[NERO_SOA] waiting before a stop line / junction (%.1f m). never avoid it.", d);
        return true;
      }
    }
    if (ne.queue_m > 0.0 && nero_filter::isQueued(object, data, planner_data, ne.queue_m)) {
      object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
      RCLCPP_DEBUG(rclcpp::get_logger(logger_namespace), "[NERO_SOA] queued behind a vehicle. never avoid it.");
      return true;
    }
  }

  return false;
}

bool isObviousAvoidanceTarget(
  ObjectData & object, [[maybe_unused]] const AvoidancePlanningData & data,
  [[maybe_unused]] const std::shared_ptr<const PlannerData> & planner_data,
  [[maybe_unused]] const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (isWithinFreespace(object, planner_data->route_handler)) {
    if (!object.is_on_ego_lane) {
      if (object.stop_time > parameters->freespace_condition_th_stopped_time) {
        return true;
      }
    }
  }

  if (!object.is_within_intersection) {
    if (object.is_parked && object.behavior == ObjectData::Behavior::NONE) {
      RCLCPP_DEBUG(rclcpp::get_logger(logger_namespace), "object is obvious parked vehicle.");
      return true;
    }

    if (!object.is_on_ego_lane && object.behavior == ObjectData::Behavior::NONE) {
      RCLCPP_DEBUG(rclcpp::get_logger(logger_namespace), "object is adjacent vehicle.");
      return true;
    }
  }

  if (object.behavior == ObjectData::Behavior::MERGING) {
    object.info = ObjectInfo::MERGING_TO_EGO_LANE;
    if (
      isOnRight(object) && !object.is_on_ego_lane &&
      object.overhang_points.front().first < parameters->th_overhang_distance) {
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace),
        "merging vehicle. but overhang distance is less than threshold.");
      return true;
    }
    if (
      !isOnRight(object) && !object.is_on_ego_lane &&
      object.overhang_points.front().first > -1.0 * parameters->th_overhang_distance) {
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace),
        "merging vehicle. but overhang distance is less than threshold.");
      return true;
    }
  }

  if (object.behavior == ObjectData::Behavior::DEVIATING) {
    object.info = ObjectInfo::DEVIATING_FROM_EGO_LANE;
    if (
      isOnRight(object) && !object.is_on_ego_lane &&
      object.overhang_points.front().first < parameters->th_overhang_distance) {
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace),
        "deviating vehicle. but overhang distance is less than threshold.");
      return true;
    }
    if (
      !isOnRight(object) && !object.is_on_ego_lane &&
      object.overhang_points.front().first > -1.0 * parameters->th_overhang_distance) {
      RCLCPP_DEBUG(
        rclcpp::get_logger(logger_namespace),
        "deviating vehicle. but overhang distance is less than threshold.");
      return true;
    }
  }

  if (!object.is_parked) {
    object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
  }

  if (object.behavior == ObjectData::Behavior::MERGING) {
    object.info = ObjectInfo::MERGING_TO_EGO_LANE;
  }

  return false;
}

/**
 * @brief this function includes some conditions which apply to both vehicle and non-vehicle object.
 * @param object data.
 * @param current reference path.
 * @param object detection range.
 * @param distance between object and goal point.
 * @param ego position.
 * @param if the goal point can be moved by external module when there is obstacle around the goal,
 * this flag will be true.
 * @param parameters.
 * @return if the object is potentially target object, return true.
 */
bool isSatisfiedWithCommonCondition(
  ObjectData & object, const PathWithLaneId & path, const double forward_detection_range,
  const double to_goal_distance, const Point & ego_pos, const bool is_allowed_goal_modification,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  // Step1. filtered by target object type.
  if (!isAvoidanceTargetObjectType(object.object, parameters)) {
    object.info = ObjectInfo::IS_NOT_TARGET_OBJECT;
    return false;
  }

  // Step2. filtered stopped objects.
  if (filtering_utils::isMovingObject(object, parameters)) {
    object.info = ObjectInfo::MOVING_OBJECT;
    return false;
  }

  // Step3. filtered by longitudinal distance.
  fillLongitudinalAndLengthByClosestEnvelopeFootprint(path, ego_pos, object);

  // a long thing is behind when its far end is: a wall that began further back may still come across the lane ahead
  if (
    object.longitudinal < -parameters->object_check_backward_distance &&
    object.longitudinal + object.length < 0.0) {
    object.info = ObjectInfo::FURTHER_THAN_THRESHOLD;
    return false;
  }

  if (object.longitudinal > forward_detection_range) {
    object.info = ObjectInfo::FURTHER_THAN_THRESHOLD;
    return false;
  }

  // Step4. filtered by distance between object and goal position.
  // TODO(Satoshi OTA): remove following two conditions after it can execute avoidance and goal
  // planner module simultaneously.
  if (object.longitudinal > to_goal_distance) {
    object.info = ObjectInfo::FURTHER_THAN_GOAL;
    return false;
  }

  if (!is_allowed_goal_modification) {
    if (
      object.longitudinal + object.length / 2 + parameters->object_check_goal_distance >
      to_goal_distance) {
      object.info = ObjectInfo::TOO_NEAR_TO_GOAL;
      return false;
    }
  }

  return true;
}

bool isSatisfiedWithNonVehicleCondition(
  ObjectData & object, [[maybe_unused]] const AvoidancePlanningData & data,
  const std::shared_ptr<const PlannerData> & planner_data,
  [[maybe_unused]] const std::shared_ptr<AvoidanceParameters> & parameters)
{
  // avoidance module ignore pedestrian and bicycle around crosswalk
  if (isWithinCrosswalk(object, planner_data->route_handler->getOverallGraphPtr())) {
    object.info = ObjectInfo::CROSSWALK_USER;
    return false;
  }

  // Object is on center line -> ignore.
  object.to_centerline =
    lanelet::utils::getArcCoordinates(data.current_lanelets, object.getPose()).distance;
  if (std::abs(object.to_centerline) < parameters->threshold_distance_object_is_on_center) {
    object.info = ObjectInfo::TOO_NEAR_TO_CENTERLINE;
    return false;
  }

  if (object.is_within_intersection) {
    RCLCPP_DEBUG(
      rclcpp::get_logger(logger_namespace),
      "object is within intersection. don't have to avoid it.");
    return false;
  }

  const auto right_lane =
    planner_data->route_handler->getRightLanelet(object.overhang_lanelet, true, true);
  if (right_lane.has_value() && isOnRight(object)) {
    RCLCPP_DEBUG(
      rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
    return false;
  }

  const auto left_lane =
    planner_data->route_handler->getLeftLanelet(object.overhang_lanelet, true, true);
  if (left_lane.has_value() && !isOnRight(object)) {
    RCLCPP_DEBUG(
      rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
    return false;
  }

  const auto right_opposite_lanes =
    planner_data->route_handler->getRightOppositeLanelets(object.overhang_lanelet);
  if (!right_opposite_lanes.empty() && isOnRight(object)) {
    RCLCPP_DEBUG(
      rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
    return false;
  }

  const auto left_opposite_lanes =
    planner_data->route_handler->getLeftOppositeLanelets(object.overhang_lanelet);
  if (!left_opposite_lanes.empty() && !isOnRight(object)) {
    RCLCPP_DEBUG(
      rclcpp::get_logger(logger_namespace), "object isn't on the edge lane. never avoid it.");
    return false;
  }

  return true;
}

/**
 * @brief estimate object's behavior based on its relative yaw angle to lane.
 * @param object data.
 * @param parameters.
 * @return return DEVIATING, MERGING and NONE. NONE means the object has no intent to leave or merge
 * the ego lane.
 */
ObjectData::Behavior getObjectBehavior(
  const ObjectData & object, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (isParallelToEgoLane(object, parameters->object_check_yaw_deviation)) {
    return ObjectData::Behavior::NONE;
  }

  return isMergingToEgoLane(object) ? ObjectData::Behavior::MERGING
                                    : ObjectData::Behavior::DEVIATING;
}

bool isSatisfiedWithVehicleCondition(
  ObjectData & object, const AvoidancePlanningData & data,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  object.behavior = getObjectBehavior(object, parameters);
  object.is_on_ego_lane = isOnEgoLane(object, planner_data->route_handler);

  if (isNeverAvoidanceTarget(object, data, planner_data, parameters)) {
    return false;
  }

  if (isObviousAvoidanceTarget(object, data, planner_data, parameters)) {
    return true;
  }

  // from here, filtering for ambiguous vehicle.

  if (parameters->policy_ambiguous_vehicle == "ignore") {
    object.info = ObjectInfo::AMBIGUOUS_STOPPED_VEHICLE;
    return false;
  }

  const auto stop_time_longer_than_threshold =
    object.stop_time > parameters->time_threshold_for_ambiguous_vehicle;
  if (!stop_time_longer_than_threshold) {
    object.info = ObjectInfo::AMBIGUOUS_STOPPED_VEHICLE;
    object.is_ambiguous = false;
    return false;
  }

  const auto is_moving_distance_longer_than_threshold =
    calc_distance2d(object.init_pose, object.getPose()) >
    parameters->distance_threshold_for_ambiguous_vehicle;
  if (is_moving_distance_longer_than_threshold) {
    object.info = ObjectInfo::AMBIGUOUS_STOPPED_VEHICLE;
    object.is_ambiguous = false;
    return false;
  }

  if (object.is_within_intersection) {
    if (object.behavior == ObjectData::Behavior::DEVIATING) {
      object.info = ObjectInfo::AMBIGUOUS_STOPPED_VEHICLE;
      object.is_ambiguous = true;
      return true;
    }
  } else {
    object.info = ObjectInfo::AMBIGUOUS_STOPPED_VEHICLE;
    object.is_ambiguous = true;
    return true;
  }

  object.info = ObjectInfo::IS_NOT_PARKING_OBJECT;
  return false;
}

/**
 * @brief check the ego has to avoid the object for lateral margin.
 * @param object data.
 * @param parameters.
 * @return if the ego doesn't have to shift driving position to avoid object, return false. if the
 * shift length is less than threshold, this fuction returns false.
 */
bool isNoNeedAvoidanceBehavior(
  ObjectData & object, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (!object.avoid_margin.has_value()) {
    return false;
  }

  const auto shift_length = calcShiftLength(
    isOnRight(object), object.overhang_points.front().first, object.avoid_margin.value());
  if (!isShiftNecessary(isOnRight(object), shift_length)) {
    object.info = ObjectInfo::ENOUGH_LATERAL_DISTANCE;
    return true;
  }

  if (std::abs(shift_length) < parameters->lateral_execution_threshold) {
    object.info = ObjectInfo::LESS_THAN_EXECUTION_THRESHOLD;
    return true;
  }

  return false;
}

/**
 * @brief get avoidance lateral margin based on road width.
 * @param object data.
 * @param planner data, which includes ego vehicle footprint info.
 * @param parameters.
 * @return if this function finds there is no enough space to avoid, return nullopt.
 */
std::optional<double> getAvoidMargin(
  const ObjectData & object, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & vehicle_width = planner_data->parameters.vehicle_width;
  const auto object_type = utils::getHighestProbLabel(object.object.classification);
  const auto object_parameter = parameters->object_parameters.at(object_type);
  const auto lateral_hard_margin = object.is_parked
                                     ? object_parameter.lateral_hard_margin_for_parked_vehicle
                                     : object_parameter.lateral_hard_margin;

  const auto max_avoid_margin = lateral_hard_margin * object.distance_factor +
                                object_parameter.lateral_soft_margin + 0.5 * vehicle_width;
  const auto min_avoid_margin = lateral_hard_margin + 0.5 * vehicle_width;
  const auto soft_lateral_distance_limit =
    object.to_road_shoulder_distance - parameters->soft_drivable_bound_margin - 0.5 * vehicle_width;
  const auto hard_lateral_distance_limit =
    object.to_road_shoulder_distance - parameters->hard_drivable_bound_margin - 0.5 * vehicle_width;

  // Step1. check avoidable or not.
  if (hard_lateral_distance_limit < min_avoid_margin) {
    return std::nullopt;
  }

  // Step2. check if it should expand road shoulder margin.
  if (soft_lateral_distance_limit < min_avoid_margin) {
    return min_avoid_margin;
  }

  // Step3. nominal case. avoid margin is limited by soft constraint.
  // NERO_SOA_INLANE_SOFT=<tol_m> (izparked-2 2026-11-22, Ahmed 11-21: "the robot could have squeexed through"; Izdihar B5/B6 and
  // B7: the soft margin took the body 0.16 / 0.48 m over the line, at B7 into the oncoming lane with a car coming, where the hard
  // margin fitted inside the lane with 0.6-0.9 m to spare): the SOFT margin is used only as far as the body stays within tol_m
  // of the own lane's line on the avoidance side (the route lanelet at the object's overhang point). The hard margin is never
  // cut: an object that needs the body further out with only the hard margin keeps the stock margin. Unset = stock.
  // tol_m < 0 aims inside the line: -0.1 (one quantize_size step) keeps the quantized shift off the line itself (tol 0.0 put
  // B3's shift at 0.90 m against a 0.89 m limit: the "pass over the line blocked" pause woke with its target behind the robot,
  // the hold-in-lane stop landed at the robot: -3.4 m/s2, sim 1122-005217)
  // keep_m (default 0.2): no cap that would leave less than hard + keep_m, so NERO_SOA_AMBIGUOUS_FRAGMENT's "approved line
  // keeps the hard margin + 0.1 m" holds after the 0.1 m quantize (sim 1122-012029: capped to hard + ~0.05 at 078e, its stop
  // before the car -> -1.9 m/s2)
  static const std::optional<double> nero_inlane_tol = []() -> std::optional<double> {
    const char * v = std::getenv("NERO_SOA_INLANE_SOFT");
    if (v == nullptr || !*v) return std::nullopt;
    return std::atof(v);
  }();
  static const double nero_inlane_keep = [] {
    double tol = 0.0, keep = 0.15;
    if (const char * v = std::getenv("NERO_SOA_INLANE_SOFT")) std::sscanf(v, "%lf,%lf", &tol, &keep);
    return keep;
  }();
  // NERO_SOA_TURN_ENTRY_HARD=1[,<keep_m>] (turnenv 2026-11-27, QUEUE TURNENV-1126 (a); 26 Nov 16:04 right turn 1412239, 3f8b): beside a
  // turn-entry room that NERO_SOA_TURN_ENTRY_ROOM gave (the outer side of a turn, over the mouth of the approach lane's neighbour, here
  // the opposite lane 1017589) the margin to an object on the turn's inner side is the hard margin + keep_m (default 0.0; a vehicle
  // carrying a fragment's history keeps NERO_SOA_INLANE_SOFT's keep_m) and not the soft margin on top: the soft margin only took the
  // robot further into the mouth (field: the operator passed 3f8b 0.34 m off its corner inside the lane; the module swung 1.9 m). Within
  // the own lane the soft margin stays as far as the lane goes (NERO_SOA_INLANE_SOFT's own measure), the hard margin is never cut, and
  // nothing changes where no room was given (TURN_EXIT rooms, straight lanes, the opposite lane of a street). Unset = the car.
  static const double nero_teh_keep = [] {
    const char * v = std::getenv("NERO_SOA_TURN_ENTRY_HARD");
    int on = 0;
    double keep = 0.0;
    if (v == nullptr || std::sscanf(v, "%d,%lf", &on, &keep) < 1 || on <= 0) return -1.0;
    return std::max(keep, 0.0);
  }();
  double nero_teh_cap = std::numeric_limits<double>::infinity();
  if (nero_teh_keep >= 0.0 && !object.overhang_points.empty()) {
    const bool on_right = utils::static_obstacle_avoidance::isOnRight(object);
    const auto & op = object.overhang_points.front().second;
    lanelet::Id turn_id = 0;
    if (nero_room::beside(op.x, op.y, on_right, &turn_id)) {  // object on the right -> the room on the left
      static const double frag_keep = [] {
        double tol = 0.0, keep = 0.15;
        if (const char * v = std::getenv("NERO_SOA_INLANE_SOFT")) std::sscanf(v, "%lf,%lf", &tol, &keep);
        return keep;
      }();
      const double keep = nero_frag::carried(object) ? std::max(nero_teh_keep, frag_keep) : nero_teh_keep;
      double inlane = -1.0;  // the margin that keeps the body inside the own lane's line (as NERO_SOA_INLANE_SOFT measures it)
      lanelet::ConstLanelet ll;
      geometry_msgs::msg::Pose pose;
      pose.position = op;
      pose.orientation = object.object.kinematics.initial_pose_with_covariance.pose.orientation;
      if (planner_data->route_handler && planner_data->route_handler->getClosestLaneletWithinRoute(pose, &ll)) {
        const lanelet::BasicPoint2d q(op.x, op.y);
        if (boost::geometry::within(q, ll.polygon2d().basicPolygon())) {
          const double room = on_right ? boost::geometry::distance(ll.leftBound2d().basicLineString(), q)
                                       : boost::geometry::distance(ll.rightBound2d().basicLineString(), q);
          inlane = room - 0.5 * vehicle_width;
        }
      }
      nero_teh_cap = std::max(min_avoid_margin + keep, inlane);
      const double stock0 = std::min(soft_lateral_distance_limit, max_avoid_margin);
      if (nero_teh_cap < stock0) {
        static rclcpp::Clock teh_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(
          rclcpp::get_logger("static_obstacle_avoidance"), teh_clock, 1000,
          "[NERO_SOA_TURN_ENTRY_HARD] %02x%02x beside turn %ld's entry room: margin %.2f (hard %.2f + keep %.2f; in-lane %.2f) instead "
          "of %.2f",
          object.object.object_id.uuid[0], object.object.object_id.uuid[1], turn_id, nero_teh_cap, min_avoid_margin, keep, inlane,
          stock0);
      }
    }
  }
  const double stock = std::min({soft_lateral_distance_limit, max_avoid_margin, nero_teh_cap});
  if (nero_inlane_tol && !object.overhang_points.empty() && planner_data->route_handler) {
    const auto & op = object.overhang_points.front().second;
    geometry_msgs::msg::Pose pose;
    pose.position = op;
    pose.orientation = object.object.kinematics.initial_pose_with_covariance.pose.orientation;
    lanelet::ConstLanelet ll;
    if (planner_data->route_handler->getClosestLaneletWithinRoute(pose, &ll)) {
      const lanelet::BasicPoint2d q(op.x, op.y);
      if (boost::geometry::within(q, ll.polygon2d().basicPolygon())) {
        const bool on_right = utils::static_obstacle_avoidance::isOnRight(object);
        const double room = on_right ? boost::geometry::distance(ll.leftBound2d().basicLineString(), q)
                                     : boost::geometry::distance(ll.rightBound2d().basicLineString(), q);
        // all or nothing: capped only when the body stays inside the line by -tol AND the margin keeps hard + keep_m; else stock
        // (a margin floored near the line left the shift a few cm over it: the pass-blocked pause woke at B3 / 078e, sim 1122-012923)
        const double inlane = room + *nero_inlane_tol - 0.5 * vehicle_width;
        // keep_m applies to a vehicle carrying a fragment's history (NERO_SOA_AMBIGUOUS_FRAGMENT checks hard + 0.1 m for it)
        const double keep = nero_frag::carried(object) ? nero_inlane_keep : 0.0;
        // NERO_SOA_INLANE_HOLD=<hold_s> (ownlane-2 2026-11-25, QUEUE INLANEFLIP-1125; the stock-side pattern is upstream #11046
        // "prevent chattering in avoidance decision", on the car as NERO_SOA_NO_CHATTER): once an object got the in-lane verdict, it
        // keeps it while it stays a target (seen again within hold_s): when the test fails later, the margin stays capped at
        // max(in-lane margin, hard + keep_m) instead of jumping back to the stock soft margin. 24 Nov 13:01 sim 1125-162258: f8dd's
        // box moved 0.29 m toward the lane (overhang -0.26 -> +0.03, 29.6 -> 30.1 s), the in-lane margin 1.00 failed hard + keep by a
        // hair and the stock 1.06 took the shift 0.74 -> 1.09 m (body ~0.25 m over the centre line for 7.6 s). The hard margin (+ keep_m
        // for a fragment-carried vehicle) is never cut. Unset = the car.
        static const double nero_inlane_hold_s = [] {
          const char * v = std::getenv("NERO_SOA_INLANE_HOLD");
          return (v != nullptr && *v) ? std::atof(v) : -1.0;
        }();
        static std::map<std::string, std::chrono::steady_clock::time_point> nero_inlane_mem;
        const auto & nu = object.object.object_id.uuid;
        const std::string nkey(nu.begin(), nu.end());
        const auto nnow = std::chrono::steady_clock::now();
        // not for a fragment-carried vehicle (keep > 0): its line must keep NERO_SOA_AMBIGUOUS_FRAGMENT's hard + 0.1 m, and a held cap
        // lowered c4df's line under it (sim 1125-182501: held 0.86 for stock 0.92, then the fragment rule refused 0.83-0.85 m for 14 s)
        if (nero_inlane_hold_s > 0.0 && keep <= 0.0 && !(inlane >= min_avoid_margin + keep && inlane < stock)) {
          const auto it = nero_inlane_mem.find(nkey);
          if (it != nero_inlane_mem.end()) {
            if (std::chrono::duration<double>(nnow - it->second).count() > nero_inlane_hold_s) {
              nero_inlane_mem.erase(it);
            } else {
              const double held = std::max(inlane, min_avoid_margin + keep);
              // NERO_SOA_INLANE_OUT (nero_inlane_out above): the held cap gives way to the stock margin while it leaves the body under
              // gap_m to the box and the side the shift goes to is clear (the hold memory stays: a busy side brings the cap back)
              if (held < stock && nero_inlane_out::release(object, nkey, held, stock, 0.5 * vehicle_width, "held")) {
                it->second = nnow;
                return stock;
              }
              if (held < stock) {
                it->second = nnow;
                static rclcpp::Clock hold_clock(RCL_STEADY_TIME);
                RCLCPP_INFO_THROTTLE(
                  rclcpp::get_logger("static_obstacle_avoidance"), hold_clock, 500,
                  "[NERO_SOA_INLANE_HOLD] %02x%02x: in-lane verdict held: margin %.2f (stock %.2f; in-lane %.2f, hard %.2f + "
                  "keep %.2f; room to the lane line %.2f)",
                  object.object.object_id.uuid[0], object.object.object_id.uuid[1], held, stock, inlane, min_avoid_margin,
                  keep, room);
                return held;
              }
            }
          }
        }
        if (inlane >= min_avoid_margin + keep && inlane < stock) {
          if (nero_inlane_hold_s > 0.0) {
            nero_inlane_mem[nkey] = nnow;
          }
          static rclcpp::Clock dbg_clock(RCL_ROS_TIME);
          static const bool dbg = std::getenv("NERO_SOA_INLANE_DEBUG") != nullptr;
          if (dbg) {
            RCLCPP_INFO_THROTTLE(
              rclcpp::get_logger("static_obstacle_avoidance"), dbg_clock, 1000,
              "[NERO_SOA_INLANE] %02x%02x: margin %.2f -> %.2f (room to the lane line %.2f, hard %.2f)",
              object.object.object_id.uuid[0], object.object.object_id.uuid[1], stock, inlane, room, min_avoid_margin);
          }
          // NERO_SOA_INLANE_OUT: the in-lane cap gives way to the stock margin as the held one does
          if (nero_inlane_out::release(object, nkey, inlane, stock, 0.5 * vehicle_width, "in-lane")) {
            return stock;
          }
          return inlane;
        }
        // NERO_SOA_INLANE_HARD=<max_over_m> (soacrawl 2026-12-03, QUEUE OUTLINESTUCK-1202): the in-lane test above is all or nothing
        // (in-lane margin >= hard): a box that leaves the hard margin INSIDE the lane but fails the test's 0.1 m by a few cm gets the
        // stock margin, i.e. a line that puts the body over the lane line. S5's parked car 5823 (in-lane 0.67 vs hard 0.71: the body
        // 0.06 m inside the line at the hard margin): the field's first target cycle earned the in-lane verdict (1.10 m line, held;
        // crawled past at obstacle_slow_down's floor with cars beside), the sim's replayed box drifts 0.33 m toward the kerb 44 -> 30 m
        // out and in 46 of 68 draws (12-02) the first cycle read stock: a 1.50 m line, the body 0.29 m into the next lane, where moving
        // cars made NERO_SOA_SIDE stop the robot 2 m before 5823 (stand to the end, or the lane change's approved-path hold on
        // 5823 itself) = OUTLINESTUCK-1202. With the switch such an object is capped at the hard margin (+ keep_m) when that keeps
        // the body at most max_over_m (default 0.0) past the line, with or without an earlier verdict (and NERO_SOA_INLANE_HOLD
        // remembers it as a verdict); NERO_SOA_INLANE_OUT gives it the stock margin while the side is clear. The hard margin is never
        // cut. Unset = the car.
        // Vehicles only (CAR / TRUCK / BUS / TRAILER: a parked vehicle's box is steady): an UNKNOWN hull that grows or jumps (a wall
        // piece) keeps READY's handling. Sim 1203-191418 (wall_W026): wall piece 6274 capped while its body was 0.05 m inside the
        // line -> NERO_SOA_INLANE_HOLD latched it and the anchor memory capped its line at 1.31 (READY's draw: 1.70); the return
        // began ~7 m earlier, the robot met the wall outline 0.45 m further right and obstacle_stop held it there to the end.
        static const std::optional<double> nero_inlane_hard = []() -> std::optional<double> {
          const char * v = std::getenv("NERO_SOA_INLANE_HARD");
          if (v == nullptr || !*v) return std::nullopt;
          RCLCPP_INFO(
            rclcpp::get_logger("static_obstacle_avoidance"),
            "[NERO_SOA_INLANE_HARD] on: a vehicle box (CAR / TRUCK / BUS / TRAILER) whose hard margin keeps the body inside the "
            "lane (<= %.2f m past the line) is capped at the hard margin",
            std::atof(v));
          return std::atof(v);
        }();
        const auto nero_hard_label = utils::getHighestProbLabel(object.object.classification);
        const bool nero_hard_vehicle =
          nero_hard_label == ObjectClassification::CAR || nero_hard_label == ObjectClassification::TRUCK ||
          nero_hard_label == ObjectClassification::BUS || nero_hard_label == ObjectClassification::TRAILER;
        if (nero_inlane_hard && nero_hard_vehicle && inlane < min_avoid_margin + keep && min_avoid_margin + keep < stock) {
          const double over = min_avoid_margin + keep - inlane + *nero_inlane_tol;  // body past the line at the hard margin
          if (over <= *nero_inlane_hard) {
            if (nero_inlane_hold_s > 0.0 && keep <= 0.0) {
              nero_inlane_mem[nkey] = nnow;
            }
            static rclcpp::Clock hard_clock(RCL_STEADY_TIME);
            RCLCPP_INFO_THROTTLE(
              rclcpp::get_logger("static_obstacle_avoidance"), hard_clock, 500,
              "[NERO_SOA_INLANE_HARD] %02x%02x: capped at the hard margin %.2f (stock %.2f; in-lane %.2f; the body %.2f m %s the "
              "line; room to the lane line %.2f)",
              object.object.object_id.uuid[0], object.object.object_id.uuid[1], min_avoid_margin + keep, stock, inlane,
              std::abs(over), over > 0.0 ? "past" : "inside", room);
            if (nero_inlane_out::release(object, nkey, min_avoid_margin + keep, stock, 0.5 * vehicle_width, "hard")) {
              return stock;
            }
            return min_avoid_margin + keep;
          }
        }
      }
    }
  }
  return stock;
}

/**
 * @brief get avoidance lateral margin based on road width.
 * @param object data.
 * @param avoidance module data, which includes current reference path.
 * @param planner data, which includes ego vehicle footprint info.
 * @return if this function finds there is no enough space to avoid, return nullopt.
 */
double getRoadShoulderDistance(
  ObjectData & object, const AvoidancePlanningData & data,
  const std::shared_ptr<const PlannerData> & planner_data)
{
  using autoware_utils::Point2d;
  using lanelet::utils::to2D;

  const auto object_closest_index =
    autoware::motion_utils::findNearestIndex(data.reference_path.points, object.getPosition());
  const auto object_closest_pose = data.reference_path.points.at(object_closest_index).point.pose;

  const auto rh = planner_data->route_handler;
  if (!nero_mu::getClosestLaneletWithinRoute(*rh, object_closest_pose, &object.overhang_lanelet)) {  // NERO_BPP_PROJ_FAST: memo
    return 0.0;
  }

  const auto centerline_pose =
    nero_geom_fast::getClosestCenterPose(object.overhang_lanelet, object.getPosition());
  // TODO(Satoshi OTA): check if the basic point is on right or left of bound.
  const auto & bound = isOnRight(object) ? data.left_bound : data.right_bound;
  const auto envelope_polygon_width = boost::geometry::area(object.envelope_poly) /
                                      std::max(object.length, 1e-3);  // prevent division by zero

  std::vector<std::tuple<double, Point, Point>> intersects;
  for (const auto & p1 : object.overhang_points) {
    const auto p_tmp =
      geometry_msgs::build<Pose>().position(p1.second).orientation(centerline_pose.orientation);
    const auto far_out = calc_offset_pose(p_tmp, 0.0, (isOnRight(object) ? 100.0 : -100.0), 0.0).position;
    const auto across =
      calc_offset_pose(p_tmp, 0.0, (isOnRight(object) ? -0.5 : 0.5) * envelope_polygon_width, 0.0).position;
    for (size_t i = 1; i < bound.size(); i++) {
      {
        const auto opt_intersect =
          autoware_utils::intersect(p1.second, far_out, bound.at(i - 1), bound.at(i));

        if (opt_intersect.has_value()) {
          intersects.emplace_back(
            calc_distance2d(p1.second, opt_intersect.value()), p1.second, opt_intersect.value());
          break;
        }
      }
      {
        const auto opt_intersect =
          autoware_utils::intersect(p1.second, across, bound.at(i - 1), bound.at(i));

        if (opt_intersect.has_value()) {
          intersects.emplace_back(
            -1.0 * calc_distance2d(p1.second, opt_intersect.value()), p1.second,
            opt_intersect.value());
          break;
        }
      }
    }
  }

  std::sort(intersects.begin(), intersects.end(), [](const auto & a, const auto & b) {
    return std::get<0>(a) < std::get<0>(b);
  });

  if (intersects.empty()) {
    return 0.0;
  }

  object.narrowest_place =
    std::make_pair(std::get<1>(intersects.front()), std::get<2>(intersects.front()));

  return std::get<0>(intersects.front());
}
}  // namespace filtering_utils

bool isOnRight(const ObjectData & obj)
{
  if (obj.direction == Direction::NONE) {
    throw std::logic_error("object direction is not initialized. something wrong.");
  }

  return obj.direction == Direction::RIGHT;
}

double calcShiftLength(
  const bool & is_object_on_right, const double & overhang_dist, const double & avoid_margin)
{
  const auto shift_length =
    is_object_on_right ? (overhang_dist + avoid_margin) : (overhang_dist - avoid_margin);
  return std::fabs(shift_length) > 1e-3 ? shift_length : 0.0;
}

bool isWithinLanes(
  const std::optional<lanelet::ConstLanelet> & closest_lanelet,
  const std::shared_ptr<const PlannerData> & planner_data)
{
  const auto & rh = planner_data->route_handler;
  const auto & ego_pose = planner_data->self_odometry->pose.pose;
  const auto transform = autoware_utils::pose2transform(ego_pose);
  const auto footprint = autoware_utils::transform_vector(
    planner_data->parameters.vehicle_info.createFootprint(), transform);

  if (!closest_lanelet.has_value()) {
    return true;
  }

  lanelet::ConstLanelets concat_lanelets{};

  // push previous lanelet
  lanelet::ConstLanelets prev_lanelet;
  if (rh->getPreviousLaneletsWithinRoute(closest_lanelet.value(), &prev_lanelet)) {
    concat_lanelets.push_back(prev_lanelet.front());
  }

  // push nearest lanelet
  {
    concat_lanelets.push_back(closest_lanelet.value());
  }

  // push next lanelet
  lanelet::ConstLanelet next_lanelet;
  if (rh->getNextLaneletWithinRoute(closest_lanelet.value(), &next_lanelet)) {
    concat_lanelets.push_back(next_lanelet);
  }

  const auto combine_lanelet = lanelet::utils::combineLaneletsShape(concat_lanelets);

  return boost::geometry::within(footprint, combine_lanelet.polygon2d().basicPolygon());
}

bool isShiftNecessary(const bool & is_object_on_right, const double & shift_length)
{
  /**
   *   ^
   *   |
   * --+----x-------------------------------x--->
   *   |                 x     x
   *   |                 ==obj==
   */
  if (is_object_on_right && shift_length < 0.0) {
    return false;
  }

  /**
   *   ^                 ==obj==
   *   |                 x     x
   * --+----x-------------------------------x--->
   *   |
   */
  if (!is_object_on_right && shift_length > 0.0) {
    return false;
  }

  return true;
}

bool isSameDirectionShift(const bool & is_object_on_right, const double & shift_length)
{
  return (is_object_on_right == std::signbit(shift_length));
}

ShiftedPath toShiftedPath(const PathWithLaneId & path)
{
  ShiftedPath out;
  out.path = path;
  out.shift_length.resize(path.points.size());
  std::fill(out.shift_length.begin(), out.shift_length.end(), 0.0);
  return out;
}

ShiftLineArray toShiftLineArray(const AvoidLineArray & avoid_points)
{
  ShiftLineArray shift_lines;
  for (const auto & ap : avoid_points) {
    shift_lines.push_back(ap);
  }
  return shift_lines;
}

size_t findPathIndexFromArclength(
  const std::vector<double> & path_arclength_arr, const double target_arc)
{
  if (path_arclength_arr.empty()) {
    return 0;
  }

  for (size_t i = 0; i < path_arclength_arr.size(); ++i) {
    if (path_arclength_arr.at(i) > target_arc) {
      return i;
    }
  }
  return path_arclength_arr.size() - 1;
}

std::vector<UUID> concatParentIds(const std::vector<UUID> & ids1, const std::vector<UUID> & ids2)
{
  std::vector<UUID> ret;

  for (const auto & id : ids1) {
    if (std::any_of(
          ret.begin(), ret.end(), [&id](const auto & exist_id) { return exist_id == id; })) {
      continue;
    }
    ret.push_back(id);
  }

  for (const auto & id : ids2) {
    if (std::any_of(
          ret.begin(), ret.end(), [&id](const auto & exist_id) { return exist_id == id; })) {
      continue;
    }
    ret.push_back(id);
  }

  return ret;
}

std::vector<UUID> calcParentIds(const AvoidLineArray & lines1, const AvoidLine & lines2)
{
  // Get the ID of the original AP whose transition area overlaps with the given AP,
  // and set it to the parent id.
  std::vector<UUID> ret;
  for (const auto & al : lines1) {
    const auto p_s = al.start_longitudinal;
    const auto p_e = al.end_longitudinal;
    const auto has_overlap = p_e >= lines2.start_longitudinal && lines2.end_longitudinal >= p_s;

    if (!has_overlap) {
      continue;
    }

    ret.push_back(al.id);
  }
  return ret;
}

double lerpShiftLengthOnArc(double arc, const AvoidLine & ap)
{
  if (ap.start_longitudinal <= arc && arc < ap.end_longitudinal) {
    const auto relative_longitudinal = ap.getRelativeLongitudinal();
    if (std::abs(relative_longitudinal) < 1.0e-5) {
      return ap.end_shift_length;
    }
    const auto start_weight = (ap.end_longitudinal - arc) / relative_longitudinal;
    return start_weight * ap.start_shift_length + (1.0 - start_weight) * ap.end_shift_length;
  }
  return 0.0;
}

void fillLongitudinalAndLengthByClosestEnvelopeFootprint(
  const PathWithLaneId & path, const Point & ego_pos, ObjectData & obj)
{
  double min_distance = std::numeric_limits<double>::max();
  double max_distance = std::numeric_limits<double>::lowest();
  for (const auto & p : obj.envelope_poly.outer()) {
    const auto point = autoware_utils::create_point(p.x(), p.y(), 0.0);
    // TODO(someone): search around first position where the ego should avoid the object.
    const double arc_length =
      nero_mu::calcSignedArcLength(path.points, ego_pos, point);
    min_distance = std::min(min_distance, arc_length);
    max_distance = std::max(max_distance, arc_length);
  }
  obj.longitudinal = min_distance;
  obj.length = max_distance - min_distance;
}

LaneRuler::LaneRuler(const PathWithLaneId & path, const Point & ego_pos)
{
  pieces_.reserve(path.points.size());
  std::optional<Point2d> from;
  double s = 0.0;
  for (const auto & p : path.points) {
    const auto & to = p.point.pose.position;
    if (from) {
      const double dx = to.x - from->x();
      const double dy = to.y - from->y();
      const double length = std::hypot(dx, dy);
      if (length < 1.0e-3) continue;  // points on top of each other are left out
      pieces_.push_back({from->x(), from->y(), dx / length, dy / length, length, s});
      s += length;
    }
    from = Point2d(to.x, to.y);
  }
  size_t piece = 0;
  if (!pieces_.empty()) ego_s_ = nearest(ego_pos.x, ego_pos.y, piece).s;
}

LaneRuler::Foot LaneRuler::foot(const size_t i, const double x, const double y) const
{
  const auto & p = pieces_[i];
  const double dx = x - p.x;
  const double dy = y - p.y;
  const double t = dx * p.ux + dy * p.uy;
  // before the first point and after the last one the path goes on straight
  const double on =
    std::clamp(t, i == 0 ? std::min(t, 0.0) : 0.0, i + 1 == pieces_.size() ? std::max(t, p.length) : p.length);
  const double fx = dx - p.ux * on;
  const double fy = dy - p.uy * on;
  return Foot{{p.s + on, p.ux * fy - p.uy * fx}, fx * fx + fy * fy};
}

AlongPath LaneRuler::nearest(const double x, const double y, size_t & piece) const
{
  auto best = foot(0, x, y);
  piece = 0;
  for (size_t i = 1; i < pieces_.size(); ++i) {
    const auto f = foot(i, x, y);
    if (f.distance_sq < best.distance_sq) {
      best = f;
      piece = i;
    }
  }
  return {best.at.s, std::copysign(std::sqrt(best.distance_sq), best.at.l)};
}

AlongPath LaneRuler::nearest_from(const double x, const double y, size_t & piece) const
{
  auto best = foot(piece, x, y);
  while (piece + 1 < pieces_.size()) {
    const auto f = foot(piece + 1, x, y);
    if (f.distance_sq >= best.distance_sq) break;
    best = f;
    ++piece;
  }
  while (piece > 0) {
    const auto f = foot(piece - 1, x, y);
    if (f.distance_sq >= best.distance_sq) break;
    best = f;
    --piece;
  }
  return {best.at.s, std::copysign(std::sqrt(best.distance_sq), best.at.l)};
}

std::vector<AlongPath> LaneRuler::measure(const PredictedObject & object) const
{
  constexpr double INTERVAL = 0.5;  // [m] of a long edge there is a point so often: the vehicle, 1.6 m long, is beside three of them
  if (pieces_.empty()) return {};
  const auto polygon = autoware_utils::to_polygon2d(object);
  const auto & outer = polygon.outer();
  std::vector<AlongPath> outline;
  size_t piece = 0;
  for (size_t i = 0; i < outer.size(); ++i) {
    const auto & a = outer.at(i);
    const auto & b = outer.at((i + 1) % outer.size());
    const double len = std::hypot(b.x() - a.x(), b.y() - a.y());
    const int parts = std::max(1, static_cast<int>(std::ceil(len / INTERVAL)));
    for (int k = 0; k < parts; ++k) {
      const double r = static_cast<double>(k) / parts;
      const double x = a.x() + r * (b.x() - a.x());
      const double y = a.y() + r * (b.y() - a.y());
      // the next point of an outline is near the one before
      outline.push_back(outline.empty() ? nearest(x, y, piece) : nearest_from(x, y, piece));
      outline.back().s -= ego_s_;
    }
  }
  return outline;
}

const std::vector<AlongPath> & LaneRuler::outline(const PredictedObject & object)
{
  const auto & u = object.object_id.uuid;
  const auto [it, is_new] = outlines_.try_emplace(std::string(u.begin(), u.end()));
  if (is_new) it->second = measure(object);
  return it->second;
}

double getFullLevelPlace(
  const ObjectData & object, const std::vector<AlongPath> & outline, const PathWithLaneId & path, const Point & ego_pos,
  const WayOut & way, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & p = planner_data->parameters;
  const double far_end = object.longitudinal + object.length;
  if (
    object.longitudinal > way.constant + way.prepare + way.nominal || far_end < p.base_link2front ||
    path.points.empty()) {
    return object.longitudinal;
  }

  const auto & object_parameter =
    parameters->object_parameters.at(utils::getHighestProbLabel(object.object.classification));
  const double hard = getLeastRoom(object, parameters);
  const double buffer = object_parameter.envelope_buffer_margin * object.distance_factor;  // avoid_margin counts from the envelope
  const double whole = std::max(hard, object.avoid_margin.value_or(0.0) - 0.5 * p.vehicle_width + buffer);
  const double ego_l = calc_lateral_deviation(
    path.points.at(autoware::motion_utils::findNearestIndex(path.points, ego_pos)).point.pose, ego_pos);
  const bool on_right = isOnRight(object);
  const auto gap = [&](const AlongPath & q) {
    return (on_right ? ego_l - q.l : q.l - ego_l) - 0.5 * p.vehicle_width;
  };

  double beside = std::numeric_limits<double>::infinity();
  for (const auto & q : outline) {
    if (q.s >= -p.base_link2rear && q.s <= p.base_link2front) beside = std::min(beside, gap(q));
  }
  if (beside < hard) return object.longitudinal;
  const double margin = beside < whole ? hard : whole;

  // what asks it to go aside most, with its whole margin, and where it would first be too near to it if it went on as it is
  double first = std::numeric_limits<double>::infinity();
  AlongPath most;
  double aside = 0.0;
  for (const auto & q : outline) {
    if (q.s <= p.base_link2front) continue;
    if (gap(q) < margin) first = std::min(first, q.s);
    if (whole - gap(q) > aside) {
      aside = whole - gap(q);
      most = q;
    }
  }
  if (aside <= 0.0) return object.longitudinal;
  double end = std::min(way.prepare + way.nominal, most.s - way.constant);
  for (const auto & q : outline) {
    if (q.s <= p.base_link2front || gap(q) >= margin) continue;
    const double part = getPartAlong((margin - gap(q)) / aside);
    end = std::min(end, way.prepare + (q.s - way.constant - way.prepare) / part);
  }
  const double begin = std::isfinite(first) ? std::max(first, end + way.constant) : end + way.constant;
  return begin > far_end ? object.longitudinal : std::max(begin, object.longitudinal);
}

std::vector<std::pair<double, Point>> calcEnvelopeOverhangDistance(
  const ObjectData & object_data, const PathWithLaneId & path)
{
  std::vector<std::pair<double, Point>> overhang_points{};

  for (const auto & p : object_data.envelope_poly.outer()) {
    const auto point = autoware_utils::create_point(p.x(), p.y(), 0.0);
    // TODO(someone): search around first position where the ego should avoid the object.
    const auto idx = autoware::motion_utils::findNearestIndex(path.points, point);
    const auto lateral =
      calc_lateral_deviation(autoware_utils::get_pose(path.points.at(idx)), point);
    overhang_points.emplace_back(lateral, point);
  }
  std::sort(overhang_points.begin(), overhang_points.end(), [&](const auto & a, const auto & b) {
    return isOnRight(object_data) ? b.first < a.first : a.first < b.first;
  });
  return overhang_points;
}

void setEndData(
  AvoidLine & ap, const double length, const geometry_msgs::msg::Pose & end, const size_t end_idx,
  const double end_dist)
{
  ap.end_shift_length = length;
  ap.end = end;
  ap.end_idx = end_idx;
  ap.end_longitudinal = end_dist;
}

void setStartData(
  AvoidLine & ap, const double start_shift_length, const geometry_msgs::msg::Pose & start,
  const size_t start_idx, const double start_dist)
{
  ap.start_shift_length = start_shift_length;
  ap.start = start;
  ap.start_idx = start_idx;
  ap.start_longitudinal = start_dist;
}

Polygon2d createEnvelopePolygon(
  const Polygon2d & object_polygon, const Pose & closest_pose, const double envelope_buffer)
{
  namespace bg = boost::geometry;
  using autoware_utils::expand_polygon;
  using autoware_utils::Point2d;
  using autoware_utils::Polygon2d;
  using Box = bg::model::box<Point2d>;

  const auto toPolygon2d = [](const geometry_msgs::msg::Polygon & polygon) {
    Polygon2d ret{};

    for (const auto & p : polygon.points) {
      ret.outer().push_back(Point2d(p.x, p.y));
    }

    return ret;
  };

  Pose pose_2d = closest_pose;
  pose_2d.orientation = create_quaternion_from_rpy(0.0, 0.0, tf2::getYaw(closest_pose.orientation));

  TransformStamped geometry_tf{};
  geometry_tf.transform = pose2transform(pose_2d);

  tf2::Transform tf;
  tf2::fromMsg(geometry_tf.transform, tf);
  TransformStamped inverse_geometry_tf{};
  inverse_geometry_tf.transform = tf2::toMsg(tf.inverse());

  geometry_msgs::msg::Polygon out_ros_polygon{};
  tf2::doTransform(
    toMsg(object_polygon, closest_pose.position.z), out_ros_polygon, inverse_geometry_tf);

  const auto envelope_box = bg::return_envelope<Box>(toPolygon2d(out_ros_polygon));

  Polygon2d envelope_poly{};
  bg::convert(envelope_box, envelope_poly);

  geometry_msgs::msg::Polygon envelope_ros_polygon{};
  tf2::doTransform(
    toMsg(envelope_poly, closest_pose.position.z), envelope_ros_polygon, geometry_tf);

  const auto expanded_polygon = expand_polygon(toPolygon2d(envelope_ros_polygon), envelope_buffer);
  return expanded_polygon;
}

Polygon2d createEnvelopePolygon(
  const ObjectData & object_data, const Pose & closest_pose, const double envelope_buffer)
{
  const auto object_polygon = autoware_utils::to_polygon2d(object_data.object);
  return createEnvelopePolygon(object_polygon, closest_pose, envelope_buffer);
}

std::vector<DrivableAreaInfo::Obstacle> generateObstaclePolygonsForDrivableArea(
  const ObjectDataArray & objects, const std::shared_ptr<AvoidanceParameters> & parameters,
  const double vehicle_width)
{
  std::vector<DrivableAreaInfo::Obstacle> obstacles_for_drivable_area;

  if (objects.empty()) {
    return obstacles_for_drivable_area;
  }

  for (const auto & object : objects) {
    // check if avoid marin is calculated
    if (!object.avoid_margin.has_value()) {
      continue;
    }

    // check original polygon
    if (object.envelope_poly.outer().empty()) {
      continue;
    }

    const auto object_type = utils::getHighestProbLabel(object.object.classification);
    const auto object_parameter = parameters->object_parameters.at(object_type);

    // generate obstacle polygon
    const double diff_poly_buffer =
      object.avoid_margin.value() - object_parameter.envelope_buffer_margin - vehicle_width / 2.0;
    const auto obj_poly = autoware_utils::expand_polygon(object.envelope_poly, diff_poly_buffer);
    obstacles_for_drivable_area.push_back({object.getPose(), obj_poly, !isOnRight(object)});
  }
  return obstacles_for_drivable_area;
}

lanelet::ConstLanelets getCurrentLanesFromPath(
  const PathWithLaneId & path, const std::shared_ptr<const PlannerData> & planner_data)
{
  if (path.points.empty()) {
    throw std::logic_error("empty path.");
  }

  const auto idx = planner_data->findEgoIndex(path.points);

  if (path.points.at(idx).lane_ids.empty()) {
    throw std::logic_error("empty lane ids.");
  }

  const auto start_id = path.points.at(idx).lane_ids.front();
  const auto start_lane = planner_data->route_handler->getLaneletsFromId(start_id);
  const auto & p = planner_data->parameters;

  return planner_data->route_handler->getLaneletSequence(
    start_lane, p.backward_path_length, p.forward_path_length);
}

lanelet::ConstLanelets getExtendLanes(
  const lanelet::ConstLanelets & lanelets, const Pose & ego_pose,
  const std::shared_ptr<const PlannerData> & planner_data)
{
  if (lanelets.empty()) {
    RCLCPP_WARN(
      rclcpp::get_logger("static_obstacle_avoidance"), "Empty lanelets provided to getExtendLanes");
    return lanelets;
  }

  lanelet::ConstLanelets extend_lanelets = lanelets;

  while (rclcpp::ok()) {
    const double lane_length = lanelet::utils::getLaneletLength2d(extend_lanelets);
    const auto arc_coordinates = lanelet::utils::getArcCoordinates(extend_lanelets, ego_pose);
    const auto forward_length = lane_length - arc_coordinates.length;

    if (forward_length > planner_data->parameters.forward_path_length) {
      break;
    }

    const auto next_lanelets = planner_data->route_handler->getNextLanelets(extend_lanelets.back());

    if (next_lanelets.empty()) {
      break;
    }

    extend_lanelets.push_back(next_lanelets.front());
  }

  return extend_lanelets;
}

std::optional<size_t> findFirstPointOutOfLanes(
  const std::vector<PathPointWithLaneId> & points, const size_t begin, const size_t end,
  const lanelet::ConstLanelets & lanes, const BehaviorPathPlannerParameters & parameters)
{
  // each corner of the body is held against the edges beside it, not against the whole outline of the lanes
  const auto lane_polygon = nero_geom_fast::combined_lane_polygon(lanes);
  std::vector<lanelet::Id> lane_ids;
  for (const auto & lane : lanes) lane_ids.push_back(lane.id());
  const auto lane_edges = nero_side_fast::index(*lane_polygon, lane_ids);

  for (size_t idx = begin; idx < end; ++idx) {
    const auto & pose = points.at(idx).point.pose;
    if (!nero_side_fast::within_lane(*lane_edges, *lane_polygon, pose, parameters)) {
      return idx;
    }
  }
  return std::nullopt;
}

double calcDistanceInsideLanes(
  const std::vector<PathPointWithLaneId> & points, const Point & ego_position, const size_t ego_idx,
  const double needed_distance, const lanelet::ConstLanelets & lanes,
  const BehaviorPathPlannerParameters & parameters)
{
  double distance = nero_mu::calcSignedArcLength(points, ego_position, ego_idx);
  size_t last_idx = ego_idx;
  while (distance <= needed_distance && last_idx + 1 < points.size()) {
    distance += autoware_utils::calc_distance2d(points.at(last_idx), points.at(last_idx + 1));
    ++last_idx;
  }

  const auto out_idx = findFirstPointOutOfLanes(points, ego_idx, last_idx + 1, lanes, parameters);
  if (!out_idx) {
    return distance;
  }
  return nero_mu::calcSignedArcLength(
    points, ego_position, out_idx.value() > ego_idx ? out_idx.value() - 1 : ego_idx);
}

void insertDecelPoint(
  const Point & p_src, const double offset, const double velocity, PathWithLaneId & path,
  PoseWithDetailOpt & p_out)
{
  const auto decel_point =
    nero_mu::calcLongitudinalOffsetPoint(path.points, p_src, offset);

  if (!decel_point) {
    // TODO(Satoshi OTA)  Think later the process in the case of no decel point found.
    return;
  }

  const auto seg_idx =
    nero_mu::findNearestSegmentIndex(path.points, decel_point.value());
  const auto insert_idx =
    autoware::motion_utils::insertTargetPoint(seg_idx, decel_point.value(), path.points);

  if (!insert_idx) {
    // TODO(Satoshi OTA)  Think later the process in the case of no decel point found.
    return;
  }

  const auto insertVelocity = [&insert_idx](PathWithLaneId & path, const float v) {
    for (size_t i = insert_idx.value(); i < path.points.size(); ++i) {
      const auto & original_velocity = path.points.at(i).point.longitudinal_velocity_mps;
      path.points.at(i).point.longitudinal_velocity_mps = std::min(original_velocity, v);
    }
  };

  insertVelocity(path, velocity);

  p_out = PoseWithDetail(autoware_utils::get_pose(path.points.at(insert_idx.value())));
}

// nero soa-1: NERO_SOA_ENVELOPE_CAP=<cap_m>[,<debug>] (Area 2 of the 11-15 drive, QUEUE ENVM): the kept envelope of an object
// (stock: the registered envelope while the new one-shot lies within it, else the union of both, kept while < 5x the box) may
// reach at most <cap_m> past the CURRENT box plus its class envelope buffer: where stock keeps memory (the "within" branch and
// the union branch), the kept polygon is cut to the path-aligned box of (current box + buffer + cap) and re-boxed along the
// path. Never smaller than the one-shot envelope (the cut box contains it). The error-ellipse branch (a badly tracked object)
// and new objects stay stock. debug 1: one [NERO_SOA_ENVCAP] line per object and cycle where the cap changed the envelope;
// debug 2: every object every cycle. Unset / 0 = the car.
namespace nero_env_cap
{
struct Cfg
{
  bool on{false};
  double cap{0.5};
  int debug{0};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg o;
    const char * e = std::getenv("NERO_SOA_ENVELOPE_CAP");
    if (e == nullptr || *e == '\0') return o;
    double a = 0.0;
    int d = 0;
    const int n = std::sscanf(e, "%lf,%d", &a, &d);
    if (n < 1 || !(a > 0.0)) return o;
    o.on = true;
    o.cap = a;
    if (n >= 2) o.debug = d;
    RCLCPP_INFO(
      rclcpp::get_logger("static_obstacle_avoidance"),
      "[NERO_SOA_ENVELOPE_CAP] on: cap %.2f m past box + buffer, debug %d", o.cap, o.debug);
    return o;
  }();
  return c;
}
// lateral extent of a polygon in the frame of the path pose (left +)
std::pair<double, double> latRange(const Polygon2d & poly, const Pose & pose)
{
  const double yaw = tf2::getYaw(pose.orientation);
  const double c = std::cos(yaw), s = std::sin(yaw);
  double lo = std::numeric_limits<double>::max(), hi = -std::numeric_limits<double>::max();
  for (const auto & p : poly.outer()) {
    const double l = -(p.x() - pose.position.x) * s + (p.y() - pose.position.y) * c;
    lo = std::min(lo, l);
    hi = std::max(hi, l);
  }
  return {lo, hi};
}
// the kept polygon cut to (current box + buffer + cap), path-aligned; the one-shot envelope if the cut is empty
Polygon2d capKept(
  const Polygon2d & kept, const ObjectData & object_data, const Pose & closest_pose, const double envelope_buffer,
  const Polygon2d & one_shot, const char * branch)
{
  const auto cap_poly = createEnvelopePolygon(object_data, closest_pose, envelope_buffer + cfg().cap);
  std::vector<Polygon2d> cut;
  boost::geometry::intersection(kept, cap_poly, cut);
  Polygon2d out = one_shot;
  if (!cut.empty()) {
    boost::geometry::correct(cut.front());
    out = createEnvelopePolygon(cut.front(), closest_pose, 0.0);
  }
  if (cfg().debug > 0) {
    const double a_kept = boost::geometry::area(kept), a_out = boost::geometry::area(out);
    if (cfg().debug >= 2 || a_kept - a_out > 0.01) {
      const auto & u = object_data.object.object_id.uuid;
      const auto rk = latRange(kept, closest_pose), ro = latRange(out, closest_pose),
                 r1 = latRange(one_shot, closest_pose);
      RCLCPP_INFO(
        rclcpp::get_logger("static_obstacle_avoidance"),
        "[NERO_SOA_ENVCAP] id %02x%02x cls %d %s kept %.2f m2 lat [%.2f %.2f] -> %.2f m2 lat [%.2f %.2f] one-shot %.2f m2 "
        "lat [%.2f %.2f] buf %.2f",
        u[0], u[1], static_cast<int>(utils::getHighestProbLabel(object_data.object.classification)), branch, a_kept, rk.first,
        rk.second, a_out, ro.first, ro.second, boost::geometry::area(one_shot), r1.first, r1.second, envelope_buffer);
    }
  }
  return out;
}
}  // namespace nero_env_cap

// nero turnenv: NERO_SOA_OWN_ENVELOPE=<on 0|1>[,<debug 0|1|2>[,<min_ratio>]] (QUEUE TURNENV-1126, 26 Nov 16:04 right turn 1412239: 3f8b
// parked at 148 deg to the turn on a 10 m radius). Stock's envelope of an object is the box of its polygon in the frame of the path pose
// nearest it (createEnvelopePolygon), and the kept envelope re-boxes the union with the registered one in the CURRENT nearest pose's frame.
// For a vehicle standing skewed to the path that box is up to 2.2x the body (3f8b: 4.98 x 4.05 m for 4.67 x 1.91; its corner read
// +0.74..0.97 m into the path for a body corner at +0.35 + buffer 0.1), and the re-boxing grows it each time the path's frame turns
// (field 16:04:28-32: 4.26 x 5.09 -> 5.30 x 6.07 m with the box still). With on = 1, for a CAR / TRUCK / BUS / TRAILER with a
// bounding-box shape whose stock one-shot envelope is more than min_ratio (1.10) x the area of its own box + buffer:
//  (1) the one-shot envelope is the object's own box expanded by envelope_buffer_margin (expand_polygon, as stock expands its box: every
//      side out by the buffer); it is never nearer than the box + buffer, and it removes only what the box does not cover (at a skewed
//      corner its mitre reaches up to 0.04 m further than stock's side, never less);
//  (2) the kept envelope is the convex hull of the union of the one-shot and the registered one: no frame, so the path's rotation
//      grows nothing; a box that really moves or turns still widens it (stock's 5x area limit and error-ellipse branch unchanged);
//  (3) with NERO_SOA_ENVELOPE_CAP the kept part is cut to the own box + buffer + cap (instead of the path-aligned box of it).
// Every other object, and every object while unset / 0, is stock. debug 1 (also with on = 0, i.e. on stock's envelope): one
// [NERO_SOA_OWNENV_OVH] line per vehicle near the path and cycle: the envelope's reach toward the path as the module reads it (its
// overhang) against the own box + buffer read the same way (corner excess), its sides and area; debug 2: also [NERO_SOA_OWNENV], the
// kept-envelope branch per cycle.
namespace nero_own_env
{
struct Cfg
{
  bool on{false};
  int debug{0};
  double min_ratio{1.10};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg o;
    const char * e = std::getenv("NERO_SOA_OWN_ENVELOPE");
    if (e == nullptr || *e == '\0') return o;
    int on = 0, d = 0;
    double r = 1.10;
    const int n = std::sscanf(e, "%d,%d,%lf", &on, &d, &r);
    if (n < 1) return o;
    o.on = on > 0;
    if (n >= 2) o.debug = d;
    if (n >= 3 && r >= 1.0) o.min_ratio = r;
    RCLCPP_INFO(
      rclcpp::get_logger("static_obstacle_avoidance"), "[NERO_SOA_OWN_ENVELOPE] on %d debug %d min_ratio %.2f", o.on ? 1 : 0,
      o.debug, o.min_ratio);
    return o;
  }();
  return c;
}
bool isVehicleBox(const ObjectData & o)
{
  using autoware_perception_msgs::msg::ObjectClassification;
  if (o.object.shape.type != autoware_perception_msgs::msg::Shape::BOUNDING_BOX) return false;
  const auto t = utils::getHighestProbLabel(o.object.classification);
  return t == ObjectClassification::CAR || t == ObjectClassification::TRUCK || t == ObjectClassification::BUS ||
         t == ObjectClassification::TRAILER;
}
// the object's own box + buffer (box corners offset outward by buffer on every side, as stock's expand_polygon)
Polygon2d ownBox(const ObjectData & o, const double buffer)
{
  auto poly = autoware_utils::to_polygon2d(o.object);
  boost::geometry::correct(poly);
  return autoware_utils::expand_polygon(poly, buffer);
}
// a convex outline with no repeated or collinear corners (expand_polygon divides by the corner's angle)
Polygon2d hull(const Polygon2d & in)
{
  Polygon2d h;
  boost::geometry::convex_hull(in, h);
  Polygon2d out;
  const auto & r = h.outer();
  const size_t n = r.size() > 0 && boost::geometry::equals(r.front(), r.back()) ? r.size() - 1 : r.size();
  for (size_t i = 0; i < n; ++i) {
    const auto & a = r.at((i + n - 1) % n);
    const auto & b = r.at(i);
    const auto & c = r.at((i + 1) % n);
    const double ux = b.x() - a.x(), uy = b.y() - a.y(), vx = c.x() - b.x(), vy = c.y() - b.y();
    const double lu = std::hypot(ux, uy), lv = std::hypot(vx, vy);
    if (lu < 1e-3 || lv < 1e-3) continue;
    if (std::abs(ux * vy - uy * vx) / (lu * lv) < 1e-3) continue;  // collinear within 0.06 deg
    out.outer().push_back(b);
  }
  if (out.outer().size() < 3) return h;
  out.outer().push_back(out.outer().front());
  boost::geometry::correct(out);
  return out;
}
// an object that comes with an outline (a wall, a barrier, what is not recognised)
bool hasOutline(const ObjectData & o)
{
  return o.object.shape.type == autoware_perception_msgs::msg::Shape::POLYGON;
}
// the hull of its outline, every side out by the buffer. Rounded: the end of a thin wall is so sharp a corner that expand_polygon
// carries it a metre on. Empty if the outline has no area.
Polygon2d ownOutline(const ObjectData & o, const double buffer)
{
  namespace bg = boost::geometry;
  const auto h = hull(autoware_utils::to_polygon2d(o.object));
  if (h.outer().size() < 4 || std::abs(bg::area(h)) < 1e-4) return {};
  if (buffer < 1e-3) return h;
  bg::model::multi_polygon<Polygon2d> out;
  bg::buffer(
    h, out, bg::strategy::buffer::distance_symmetric<double>(buffer), bg::strategy::buffer::side_straight(),
    bg::strategy::buffer::join_round(16), bg::strategy::buffer::end_round(16), bg::strategy::buffer::point_circle(16));
  return out.empty() ? Polygon2d{} : out.front();
}
// extent of a polygon in the frame of the path pose: lon [lo hi], lat [lo hi] (left +)
std::array<double, 4> extent(const Polygon2d & poly, const Pose & pose)
{
  const double yaw = tf2::getYaw(pose.orientation);
  const double c = std::cos(yaw), s = std::sin(yaw);
  std::array<double, 4> e{1e18, -1e18, 1e18, -1e18};
  for (const auto & p : poly.outer()) {
    const double dx = p.x() - pose.position.x, dy = p.y() - pose.position.y;
    const double lo = dx * c + dy * s, la = -dx * s + dy * c;
    e[0] = std::min(e[0], lo);
    e[1] = std::max(e[1], lo);
    e[2] = std::min(e[2], la);
    e[3] = std::max(e[3], la);
  }
  return e;
}
void debugLine(
  const ObjectData & o, const Pose & pose, const char * branch, const Polygon2d & stock_one_shot, const Polygon2d & own,
  const Polygon2d & result, const bool used)
{
  if (cfg().debug < 2) return;
  const auto es = extent(stock_one_shot, pose), eo = extent(own, pose), er = extent(result, pose);
  // toward the path: an object right of the path reaches in with its max lat, one left of it with its min lat
  const bool right = 0.5 * (eo[2] + eo[3]) < 0.0;
  const double reach_r = right ? er[3] : -er[2], reach_o = right ? eo[3] : -eo[2], reach_s = right ? es[3] : -es[2];
  const auto & u = o.object.object_id.uuid;
  RCLCPP_INFO(
    rclcpp::get_logger("static_obstacle_avoidance"),
    "[NERO_SOA_OWNENV] id %02x%02x %s %s stock one-shot %.2f x %.2f reach %+.2f | own box+buf reach %+.2f | kept %.2f x %.2f reach "
    "%+.2f lon [%.2f %.2f] corner excess %+.2f%s",
    u[0], u[1], used ? "OWN" : "stock", branch, es[1] - es[0], es[3] - es[2], reach_s, reach_o, er[1] - er[0], er[3] - er[2],
    reach_r, er[0], er[1], reach_r - reach_o, right ? " (right)" : " (left)");
}
}  // namespace nero_own_env

void fillObjectEnvelopePolygon(
  ObjectData & object_data, const ObjectDataArray & registered_objects, const Pose & closest_pose,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto object_type = utils::getHighestProbLabel(object_data.object.classification);
  const auto object_parameter = parameters->object_parameters.at(object_type);

  const auto & envelope_buffer_margin =
    object_parameter.envelope_buffer_margin * object_data.distance_factor;

  const auto id = object_data.object.object_id;
  const auto same_id_obj = std::find_if(
    registered_objects.begin(), registered_objects.end(),
    [&id](const auto & o) { return o.object.object_id == id; });

  // NERO_SOA_OWN_ENVELOPE (turnenv): own = this object's envelope is its own box + buffer and its kept envelope the hull of the union
  const auto & oe = nero_own_env::cfg();
  const bool own_cand = (oe.on || oe.debug > 0) && nero_own_env::isVehicleBox(object_data);
  const auto stock_one_shot = createEnvelopePolygon(object_data, closest_pose, envelope_buffer_margin);
  // An object with an outline is measured by the outline, not by its box in the frame of ONE path pose: a wall 13 m long beside a bend
  // reached 2.2 m past the lane's middle at its far end and its box 3.0 m, from its near end on (30 Dec 2026, 1230-222507): the way round
  // that box was 4 m out within 5 m, and the one round the wall was dropped for it.
  const auto own_shape = [&](const double buffer) {
    return nero_own_env::hasOutline(object_data) ? nero_own_env::ownOutline(object_data, buffer)
                                                 : nero_own_env::ownBox(object_data, buffer);
  };
  Polygon2d own_poly{};
  if (nero_own_env::hasOutline(object_data)) own_poly = own_shape(envelope_buffer_margin);
  const bool own_outline = !own_poly.outer().empty();
  bool own_skew = false;
  if (own_cand) {
    own_poly = nero_own_env::ownBox(object_data, envelope_buffer_margin);
    const double a_own = boost::geometry::area(own_poly);
    own_skew = a_own > 1e-3 && boost::geometry::area(stock_one_shot) > oe.min_ratio * a_own;
  }
  const bool own = own_outline || (oe.on && own_skew);
  const auto nero_dbg = [&](const char * branch) {
    if (own_cand && (own_skew || oe.debug >= 2)) {
      nero_own_env::debugLine(object_data, closest_pose, branch, stock_one_shot, own_poly, object_data.envelope_poly, own);
    }
  };
  const auto nero_cap = [&](const Polygon2d & kept, const Polygon2d & one_shot, const char * branch) {
    if (!own) {
      return nero_env_cap::capKept(kept, object_data, closest_pose, envelope_buffer_margin, one_shot, branch);
    }
    // own: the kept part cut to the own box + buffer + cap, its hull (never smaller than the one-shot: the cut contains it)
    const auto cap_poly = own_shape(envelope_buffer_margin + nero_env_cap::cfg().cap);
    std::vector<Polygon2d> cut;
    boost::geometry::intersection(kept, cap_poly, cut);
    if (cut.empty()) return one_shot;
    boost::geometry::correct(cut.front());
    return nero_own_env::hull(cut.front());
  };

  if (same_id_obj == registered_objects.end()) {
    object_data.envelope_poly = own ? own_poly : stock_one_shot;
    object_data.error_eclipse_max =
      calcErrorEclipseLongRadius(object_data.object.kinematics.initial_pose_with_covariance);
    nero_dbg("new");
    return;
  }

  const auto & one_shot_envelope_poly = own ? own_poly : stock_one_shot;
  const double error_eclipse_long_radius =
    calcErrorEclipseLongRadius(object_data.object.kinematics.initial_pose_with_covariance);

  if (error_eclipse_long_radius > object_parameter.th_error_eclipse_long_radius) {
    if (error_eclipse_long_radius < same_id_obj->error_eclipse_max) {
      object_data.error_eclipse_max = error_eclipse_long_radius;
      object_data.envelope_poly = one_shot_envelope_poly;
      nero_dbg("eclipse-new");
      return;
    }
    object_data.envelope_poly = same_id_obj->envelope_poly;
    nero_dbg("eclipse-kept");
    return;
  }

  object_data.error_eclipse_max = error_eclipse_long_radius;

  // If the one_shot_envelope_poly is within the registered envelope, use the registered one
  if (boost::geometry::within(one_shot_envelope_poly, same_id_obj->envelope_poly)) {
    object_data.envelope_poly = same_id_obj->envelope_poly;
    if (nero_env_cap::cfg().on) {
      object_data.envelope_poly = nero_cap(same_id_obj->envelope_poly, one_shot_envelope_poly, "within");
    }
    nero_dbg("within");
    return;
  }

  std::vector<Polygon2d> unions;
  boost::geometry::union_(one_shot_envelope_poly, same_id_obj->envelope_poly, unions);

  // If union fails, use the current envelope
  if (unions.empty()) {
    object_data.envelope_poly = one_shot_envelope_poly;
    nero_dbg("union-failed");
    return;
  }

  boost::geometry::correct(unions.front());

  // own: the hull of both (no frame) instead of the box of the union in the current nearest pose's frame. Of both, also if they do not
  // touch: the union is then two pieces and the first one may be the old one alone.
  if (own) {
    for (size_t i = 1; i < unions.size(); ++i) {
      const auto & more = unions.at(i).outer();
      unions.front().outer().insert(unions.front().outer().end(), more.begin(), more.end());
    }
  }
  const auto multi_step_envelope_poly =
    own ? nero_own_env::hull(unions.front()) : createEnvelopePolygon(unions.front(), closest_pose, 0.0);

  const auto object_polygon = autoware_utils::to_polygon2d(object_data.object);
  const auto object_polygon_area = boost::geometry::area(object_polygon);
  const auto envelope_polygon_area = boost::geometry::area(multi_step_envelope_poly);

  // keep multi-step envelope polygon.
  constexpr double THRESHOLD = 5.0;
  if (envelope_polygon_area < object_polygon_area * THRESHOLD) {
    object_data.envelope_poly = multi_step_envelope_poly;
    if (nero_env_cap::cfg().on) {
      object_data.envelope_poly = nero_cap(multi_step_envelope_poly, one_shot_envelope_poly, "union");
    }
    nero_dbg("union");
    return;
  }

  // use latest one-shot envelope polygon.
  object_data.envelope_poly = one_shot_envelope_poly;
  nero_dbg("one-shot");
}

// nero camwall: NERO_SOA_UNKNOWN_STILL_CLOCK=<cap_v>,<keep_s> (QUEUE WALL130): a STILL UNKNOWN keeps its stop clock (1) across
// module instances: the registry (stopped_objects_) belongs to the instance and BPP replaces the instance, so a wall became a "new
// object" whose first fast twist sample (a wall track's false speed 0.5-0.9 m/s) gave move_time = inf -> MOVING, else UNSTABLE for 3 s;
// here the clock of an UNKNOWN registered as still is kept per object id process-wide and restored into a new instance (forgotten
// keep_s after it was last seen); (2) against single fast samples: a registered still UNKNOWN reading faster than the moving speed
// but slower than cap_v counts as still until it has been fast for moving_time_threshold IN A ROW (the module's own moving time).
// Faster than cap_v (a rider, a walker, a car) -> stock at once. Unset = the car.
namespace nero_still_clock
{
struct Cfg
{
  bool on{false};
  double cap_v{1.2};
  double keep_s{5.0};
};
const Cfg & cfg()
{
  static const Cfg c = [] {
    Cfg o;
    const char * e = std::getenv("NERO_SOA_UNKNOWN_STILL_CLOCK");
    if (e == nullptr || *e == '\0') return o;
    double a = 0.0, b = 0.0;
    const int n = std::sscanf(e, "%lf,%lf", &a, &b);
    if (n < 1 || !(a > 0.0)) return o;
    o.on = true;
    o.cap_v = a;
    if (n >= 2 && b > 0.0) o.keep_s = b;
    RCLCPP_INFO(
      rclcpp::get_logger("static_obstacle_avoidance"), "[NERO_SOA_UNKNOWN_STILL_CLOCK] on: cap %.2f m/s, kept %.1f s", o.cap_v,
      o.keep_s);
    return o;
  }();
  return c;
}
struct Entry
{
  rclcpp::Time last_move;
  rclcpp::Time last_stop;
  geometry_msgs::msg::Pose init_pose;
  double seen{0.0};
  double fast_since{-1.0};
};
std::mutex g_mtx;
std::map<std::array<std::uint8_t, 16>, Entry> g_table;
}  // namespace nero_still_clock

void fillObjectMovingTime(
  ObjectData & object_data, ObjectDataArray & stopped_objects,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto object_type = utils::getHighestProbLabel(object_data.object.classification);
  const auto object_parameter = parameters->object_parameters.at(object_type);

  const auto & object_twist = object_data.object.kinematics.initial_twist_with_covariance.twist;
  const auto object_vel_norm = std::hypot(object_twist.linear.x, object_twist.linear.y);
  const auto raw_faster_than_threshold = object_vel_norm > object_parameter.moving_speed_threshold;

  const auto id = object_data.object.object_id;
  const rclcpp::Time now = rclcpp::Clock(RCL_ROS_TIME).now();

  // nero camwall NERO_SOA_UNKNOWN_STILL_CLOCK: restore a still UNKNOWN's registry entry kept from an earlier instance
  const auto & ncl = nero_still_clock::cfg();
  const bool ncl_on = ncl.on && object_type == ObjectClassification::UNKNOWN;
  std::array<std::uint8_t, 16> ncl_key{};
  std::copy(id.uuid.begin(), id.uuid.end(), ncl_key.begin());
  double ncl_fast_since = -1.0;
  if (ncl_on) {
    std::lock_guard<std::mutex> lk(nero_still_clock::g_mtx);
    auto & T = nero_still_clock::g_table;
    for (auto it = T.begin(); it != T.end();) {
      it = (now.seconds() - it->second.seen > ncl.keep_s) ? T.erase(it) : std::next(it);
    }
    const auto it = T.find(ncl_key);
    if (it != T.end()) {
      ncl_fast_since = it->second.fast_since;
      const bool in_registry = std::any_of(
        stopped_objects.begin(), stopped_objects.end(), [&id](const auto & o) { return o.object.object_id == id; });
      if (!in_registry) {
        ObjectData r = object_data;
        r.last_move = it->second.last_move;
        r.last_stop = it->second.last_stop;
        r.init_pose = it->second.init_pose;
        r.move_time = 0.0;
        r.stop_time = (now - it->second.last_move).seconds();
        stopped_objects.push_back(r);
      }
    }
  }

  const auto same_id_obj = std::find_if(
    stopped_objects.begin(), stopped_objects.end(),
    [&id](const auto & o) { return o.object.object_id == id; });

  const auto is_new_object = same_id_obj == stopped_objects.end();

  // nero camwall NERO_SOA_UNKNOWN_STILL_CLOCK: a registered still UNKNOWN's fast sample below cap_v is noise until it has been fast
  // for the moving time in a row
  if (ncl_on) {
    ncl_fast_since = raw_faster_than_threshold ? (ncl_fast_since < 0.0 ? now.seconds() : ncl_fast_since) : -1.0;
  }
  const auto is_faster_than_threshold =
    raw_faster_than_threshold &&
    !(ncl_on && !is_new_object && object_vel_norm < ncl.cap_v &&
      now.seconds() - ncl_fast_since < object_parameter.moving_time_threshold);
  struct NclOnExit
  {
    bool on;
    const std::array<std::uint8_t, 16> & key;
    const unique_identifier_msgs::msg::UUID & id;
    const ObjectDataArray & reg;
    double now, fast_since;
    ~NclOnExit()
    {
      if (!on) return;
      std::lock_guard<std::mutex> lk(nero_still_clock::g_mtx);
      const auto it = std::find_if(reg.begin(), reg.end(), [this](const auto & o) { return o.object.object_id == id; });
      if (it == reg.end()) {
        nero_still_clock::g_table.erase(key);  // moving (or never still): stock next time
        return;
      }
      auto & e = nero_still_clock::g_table[key];
      e.last_move = it->last_move;
      e.last_stop = it->last_stop;
      e.init_pose = it->init_pose;
      e.seen = now;
      e.fast_since = fast_since;
    }
  } ncl_on_exit{ncl_on, ncl_key, id, stopped_objects, now.seconds(), ncl_fast_since};

  // nero retaa: NERO_SOA_AMBIGUOUS_FRAGMENT (see nero_frag); the table is updated after the decision
  const auto & nf = nero_frag::env();
  struct SeeOnExit
  {
    const ObjectData & o;
    double now, avg_s, moving_v, moving_time;
    bool on;
    ~SeeOnExit()
    {
      if (on) nero_frag::see(o, now, avg_s, moving_v, moving_time);
    }
  } see_on_exit{
    object_data,
    now.seconds(),
    parameters->time_threshold_for_ambiguous_vehicle,
    object_parameter.moving_speed_threshold,
    object_parameter.moving_time_threshold,
    nf.on};
  const bool frag_check = nf.on && !is_faster_than_threshold &&
                          object_type != ObjectClassification::UNKNOWN &&
                          object_type != ObjectClassification::PEDESTRIAN &&
                          object_type != ObjectClassification::BICYCLE;
  // an UNKNOWN that stood where the vehicle stands now: its last place inside the vehicle's box (+ margin), seen within
  // gap_s, standing in the registry (stop clock) and not creeping
  // a creeping car (0.3-1.5 m/s) stays the give-way's / obstacle_stop's: below the module's own 1 m / 3 s and below
  // 0.2 m/s (field standing fragments average < 0.05 m/s; a 0.3 m/s creeper was carried at 1 m / 3 s)
  const double creep_v = std::min(
    0.2, parameters->distance_threshold_for_ambiguous_vehicle /
           std::max(parameters->time_threshold_for_ambiguous_vehicle, 0.1));
  const auto fragmentOk = [&](const nero_frag::Track & tr) {
    return tr.ut >= 0.0 && tr.ustand_t >= 0.0 && now.seconds() - tr.ut <= nf.gap_s &&
           std::hypot(tr.uvx, tr.uvy) < creep_v &&
           nero_frag::insideBox(object_data.object, tr.ux, tr.uy, nf.margin_m);
  };
  const auto pos = object_data.getPosition();
  const auto since = [&](const double t) { return now - rclcpp::Duration::from_seconds(now.seconds() - t); };
  nero_frag::Key key;
  std::copy(id.uuid.begin(), id.uuid.end(), key.begin());

  if (!is_faster_than_threshold) {
    object_data.last_stop = now;
    object_data.move_time = 0.0;
    if (is_new_object) {
      object_data.init_pose = object_data.getPose();
      object_data.stop_time = 0.0;
      object_data.last_move = now;
      if (frag_check) {
        // the same id as a standing UNKNOWN (the module instance's registry is new), else a vehicle track never seen
        // before: the longest-standing UNKNOWN inside its box
        auto & m = nero_frag::tracks();
        const auto self = m.find(key);
        const nero_frag::Track * from = nullptr;
        nero_frag::Key from_key = key;
        if (self != m.end()) {
          if (fragmentOk(self->second)) from = &self->second;
        } else {
          for (const auto & [k, tr] : m) {
            if (fragmentOk(tr) && (from == nullptr || tr.ustand_t < from->ustand_t)) {
              from = &tr;
              from_key = k;
            }
          }
        }
        if (from != nullptr) {
          m[key].carried = true;
          object_data.last_move = since(from->ustand_t);
          object_data.stop_time = (now - object_data.last_move).seconds();
          unique_identifier_msgs::msg::UUID from_id;
          std::copy(from_key.begin(), from_key.end(), from_id.uuid.begin());
          RCLCPP_INFO(
            rclcpp::get_logger(logger_namespace),
            "[NERO_SOA_FRAG] %s %s (label %u) carries the standing history of UNKNOWN %s: its last place %.2f m "
            "from the vehicle's centre, standing %.1f s, moved distance from here",
            self != m.end() ? "same id" : "new id", nero_frag::hexId(id).c_str(), object_type,
            nero_frag::hexId(from_id).c_str(), std::hypot(from->ux - pos.x, from->uy - pos.y),
            object_data.stop_time);
        }
      }
      stopped_objects.push_back(object_data);
    } else {
      if (
        frag_check && utils::getHighestProbLabel(same_id_obj->object.classification) ==
                        ObjectClassification::UNKNOWN) {
        // registered as an UNKNOWN: the moved distance from the vehicle's first place
        const auto self = nero_frag::tracks().find(key);
        if (self != nero_frag::tracks().end() && fragmentOk(self->second)) {
          const auto & tr = self->second;
          if (since(tr.ustand_t) < same_id_obj->last_move) same_id_obj->last_move = since(tr.ustand_t);
          RCLCPP_INFO(
            rclcpp::get_logger(logger_namespace),
            "[NERO_SOA_FRAG] same id %s UNKNOWN -> label %u carries its standing history: moved distance from the "
            "vehicle's place (the fragment's first place was %.2f m away, its last %.2f m), standing %.1f s",
            nero_frag::hexId(id).c_str(), object_type,
            calc_distance2d(same_id_obj->init_pose, object_data.getPose()),
            std::hypot(tr.ux - pos.x, tr.uy - pos.y), (now - same_id_obj->last_move).seconds());
          same_id_obj->init_pose = object_data.getPose();
          nero_frag::tracks()[key].carried = true;
        }
        same_id_obj->object.classification = object_data.object.classification;
      }
      same_id_obj->stop_time = (now - same_id_obj->last_move).seconds();
      same_id_obj->last_stop = now;
      same_id_obj->move_time = 0.0;
      object_data.stop_time = same_id_obj->stop_time;
      object_data.init_pose = same_id_obj->init_pose;
    }
    return;
  }

  if (is_new_object) {
    object_data.init_pose = object_data.getPose();
    object_data.move_time = std::numeric_limits<double>::infinity();
    object_data.stop_time = 0.0;
    object_data.last_move = now;
    return;
  }

  object_data.last_stop = same_id_obj->last_stop;
  object_data.move_time = (now - same_id_obj->last_stop).seconds();
  object_data.stop_time = 0.0;
  object_data.init_pose = object_data.getPose();

  if (object_data.move_time > object_parameter.moving_time_threshold) {
    stopped_objects.erase(same_id_obj);
  }
}

void fillAvoidanceNecessity(
  ObjectData & object_data, const ObjectDataArray & registered_objects, const double vehicle_width,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto object_type = utils::getHighestProbLabel(object_data.object.classification);
  const auto object_parameter = parameters->object_parameters.at(object_type);
  const auto lateral_hard_margin = object_data.is_parked
                                     ? object_parameter.lateral_hard_margin_for_parked_vehicle
                                     : object_parameter.lateral_hard_margin;
  const auto safety_margin =
    0.5 * vehicle_width + lateral_hard_margin * object_data.distance_factor;

  const auto check_necessity = [&](const auto hysteresis_factor) {
    return (isOnRight(object_data) && std::abs(object_data.overhang_points.front().first) <
                                        safety_margin * hysteresis_factor) ||
           (!isOnRight(object_data) &&
            object_data.overhang_points.front().first < safety_margin * hysteresis_factor);
  };

  const auto id = object_data.object.object_id;
  const auto same_id_obj = std::find_if(
    registered_objects.begin(), registered_objects.end(),
    [&id](const auto & o) { return o.object.object_id == id; });

  // First time
  if (same_id_obj == registered_objects.end()) {
    object_data.avoid_required = check_necessity(1.0);
    return;
  }

  // FALSE -> FALSE or FALSE -> TRUE
  if (!same_id_obj->avoid_required) {
    object_data.avoid_required = check_necessity(1.0);
    return;
  }

  // TRUE -> ? (check with hysteresis factor)
  object_data.avoid_required = check_necessity(parameters->hysteresis_factor_expand_rate);
}

void fillObjectStoppableJudge(
  ObjectData & object_data, const ObjectDataArray & registered_objects,
  const double feasible_stop_distance, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (parameters->policy_deceleration == "reliable") {
    object_data.is_stoppable = true;
    return;
  }

  if (!object_data.avoid_required) {
    object_data.is_stoppable = false;
    return;
  }

  const auto id = object_data.object.object_id;
  const auto same_id_obj = std::find_if(
    registered_objects.begin(), registered_objects.end(),
    [&id](const auto & o) { return o.object.object_id == id; });

  const auto is_stoppable = object_data.to_stop_line > feasible_stop_distance;
  if (is_stoppable) {
    object_data.is_stoppable = true;
    return;
  }

  if (same_id_obj == registered_objects.end()) {
    object_data.is_stoppable = false;
    return;
  }

  object_data.is_stoppable = same_id_obj->is_stoppable;
}

void compensateLostTargetObjects(
  ObjectDataArray & stored_objects, AvoidancePlanningData & data, const rclcpp::Time & now,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto include = [](const auto & objects, const auto & search_id) {
    return std::any_of(objects.begin(), objects.end(), [&search_id](const auto & o) {
      return o.object.object_id == search_id;
    });
  };

  // STEP.1 UPDATE STORED OBJECTS.
  const auto match = [&data](auto & object) {
    const auto & search_id = object.object.object_id;
    const auto same_id_object = std::find_if(
      data.target_objects.begin(), data.target_objects.end(),
      [&search_id](const auto & o) { return o.object.object_id == search_id; });

    // same id object is detected. update registered.
    if (same_id_object != data.target_objects.end()) {
      object = *same_id_object;
      return true;
    }

    const auto similar_pos_obj = std::find_if(
      data.target_objects.begin(), data.target_objects.end(), [&object](const auto & o) {
        constexpr auto POS_THR = 1.5;
        return calc_distance2d(object.getPose(), o.getPose()) < POS_THR;
      });

    // same id object is not detected, but object is found around registered. update registered.
    if (similar_pos_obj != data.target_objects.end()) {
      object = *similar_pos_obj;
      return true;
    }

    // Same ID nor similar position object does not found.
    return false;
  };

  // STEP1-1: REMOVE EXPIRED OBJECTS.
  const auto itr = std::remove_if(
    stored_objects.begin(), stored_objects.end(), [&now, &match, &parameters](auto & o) {
      if (!match(o)) {
        o.lost_time = (now - o.last_seen).seconds();
      } else {
        o.last_seen = now;
        o.lost_time = 0.0;
      }

      return o.lost_time > parameters->object_last_seen_threshold;
    });

  stored_objects.erase(itr, stored_objects.end());

  // STEP1-2: UPDATE STORED OBJECTS IF THERE ARE NEW OBJECTS.
  for (const auto & current_object : data.target_objects) {
    if (!include(stored_objects, current_object.object.object_id)) {
      stored_objects.push_back(current_object);
    }
  }

  // STEP2: COMPENSATE CURRENT TARGET OBJECTS
  const auto is_detected = [&](const auto & object_id) {
    return std::any_of(
      data.target_objects.begin(), data.target_objects.end(),
      [&object_id](const auto & o) { return o.object.object_id == object_id; });
  };

  const auto is_ignored = [&](const auto & object_id) {
    return std::any_of(
      data.other_objects.begin(), data.other_objects.end(),
      [&object_id](const auto & o) { return o.object.object_id == object_id; });
  };

  for (auto & stored_object : stored_objects) {
    if (is_detected(stored_object.object.object_id)) {
      continue;
    }
    if (is_ignored(stored_object.object.object_id)) {
      continue;
    }

    const auto & ego_pos = planner_data->self_odometry->pose.pose.position;
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(
      data.reference_path_rough, ego_pos, stored_object);

    data.target_objects.push_back(stored_object);
  }
}

// NERO_SOA_FIX_10669=1: port of upstream #10669 (see utils.hpp). Unset = the car.
bool nero_fix_10669()
{
  static const bool fix = [] {
    const char * v = std::getenv("NERO_SOA_FIX_10669");
    return v != nullptr && std::atoi(v) > 0;
  }();
  return fix;
}

bool isUnnamed(const ObjectData & object)
{
  return utils::getHighestProbLabel(object.object.classification) == ObjectClassification::UNKNOWN;
}

namespace
{
constexpr double PIECE = 0.5;  // [m] an outline has a point at least so often (LaneRuler::measure)

bool isNumberAmong(const ObjectData & thing, const std::vector<const ObjectData *> & things)
{
  return std::any_of(
    things.begin(), things.end(), [&thing](const auto * o) { return o->object.object_id == thing.object.object_id; });
}

/// its side towards the way, piece by piece, as far as it is not passed. Empty: passed, or the path says nothing about it
std::map<int, AlongPath> getFlank(const ObjectData & thing, const bool on_right, const LaneRuler & ruler, const double base_link2rear)
{
  std::map<int, AlongPath> flank;
  for (const auto & q : ruler.measure(thing.object)) {
    if (q.s < -base_link2rear) continue;
    const auto [it, is_first] = flank.try_emplace(static_cast<int>(std::floor(q.s / PIECE)), q);
    if (!is_first && (on_right ? q.l > it->second.l : q.l < it->second.l)) it->second = q;
  }
  return flank;
}

/// do `things` stand all along it, up to `near` to the right or left of it?
bool isStoodOn(
  const std::map<int, AlongPath> & flank, const double near, const std::vector<const ObjectData *> & things, LaneRuler & ruler)
{
  std::vector<const std::vector<AlongPath> *> outlines;
  for (const auto * o : things) outlines.push_back(&ruler.outline(o->object));
  return std::all_of(flank.begin(), flank.end(), [&](const auto & piece) {
    const auto & q = piece.second;
    return std::any_of(outlines.begin(), outlines.end(), [&](const auto * outline) {
      // from where to where across the way does it reach there?
      double right = std::numeric_limits<double>::infinity();
      double left = -std::numeric_limits<double>::infinity();
      for (const auto & o : *outline) {
        if (std::abs(o.s - q.s) > PIECE) continue;
        right = std::min(right, o.l);
        left = std::max(left, o.l);
      }
      return right <= q.l + near && left >= q.l - near;
    });
  });
}

double getReach(const ObjectData & thing, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  return parameters->object_parameters.at(utils::getHighestProbLabel(thing.object.classification)).lateral_soft_margin;
}
}  // namespace

bool isOnList(
  const ObjectData & thing, const bool on_right, const std::vector<const ObjectData *> & listed, LaneRuler & ruler,
  const double base_link2rear, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (!isUnnamed(thing)) return isNumberAmong(thing, listed);
  const auto flank = getFlank(thing, on_right, ruler, base_link2rear);
  return flank.empty() || isStoodOn(flank, getReach(thing, parameters), listed, ruler);
}

bool isAheadAndOneOf(
  const ObjectData & thing, const bool on_right, const std::vector<const ObjectData *> & things, LaneRuler & ruler,
  const double base_link2rear, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (things.empty()) return false;
  const auto flank = getFlank(thing, on_right, ruler, base_link2rear);
  if (flank.empty()) return false;
  return isUnnamed(thing) ? isStoodOn(flank, getReach(thing, parameters), things, ruler) : isNumberAmong(thing, things);
}

std::vector<UUID> compensateLostTargetObjects(
  AvoidancePlanningData & data, ObjectDataArray & stored_objects,
  const std::shared_ptr<const PlannerData> & planner_data, const std::shared_ptr<AvoidanceParameters> & parameters,
  const std::shared_ptr<LaneRuler> & ruler)
{
  std::vector<UUID> put_back;
  // Check if object is currently detected
  const auto is_detected = [&](const auto & object_id) {
    return std::any_of(
      data.target_objects.begin(), data.target_objects.end(),
      [&object_id](const auto & o) { return o.object.object_id == object_id; });
  };

  // Check if object should be ignored
  const auto is_ignored = [&](const auto & object_id) {
    return std::any_of(
      data.other_objects.begin(), data.other_objects.end(),
      [&object_id](const auto & o) { return o.object.object_id == object_id; });
  };

  // Add stored objects that are not currently detected or ignored
  for (auto & stored_object : stored_objects) {
    const bool is_number_listed = is_detected(stored_object.object.object_id) || is_ignored(stored_object.object.object_id);
    if (ruler && isUnnamed(stored_object)) {
      std::vector<const ObjectData *> listed;
      for (const auto * things : {&data.target_objects, &data.other_objects}) {
        for (const auto & o : *things) listed.push_back(&o);
      }
      if (isOnList(stored_object, isOnRight(stored_object), listed, *ruler, planner_data->parameters.base_link2rear, parameters)) continue;
      // (28 Dec 2026, driven again in the simulator, 1231-180041: a wall 15 m long was missing on one list, its number had gone to a piece
      // of it. The way round it was given up in that cycle and led through the wall; 0.1 s later it was too near to be gone round)
      if (is_number_listed) stored_object.object.object_id = generate_uuid();
    } else if (is_number_listed) {
      continue;
    }

    const auto & ego_pos = planner_data->self_odometry->pose.pose.position;
    auto object_copy = stored_object;
    fillLongitudinalAndLengthByClosestEnvelopeFootprint(
      data.reference_path_rough, ego_pos, object_copy);

    data.target_objects.push_back(object_copy);
    put_back.push_back(object_copy.object.object_id);
  }
  return put_back;
}

void updateStoredObjects(
  ObjectDataArray & stored_objects, const ObjectDataArray & current_objects,
  const rclcpp::Time & now, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  // Match function to update stored objects with current detections
  const auto match = [&current_objects](auto & object) {
    const auto & search_id = object.object.object_id;
    const auto same_id_object = std::find_if(
      current_objects.begin(), current_objects.end(),
      [&search_id](const auto & o) { return o.object.object_id == search_id; });

    if (same_id_object != current_objects.end()) {
      object = *same_id_object;
      return true;
    }

    if (isUnnamed(object)) return false;  // the middle of an outline says nothing about where it reaches: see isOnList

    const auto similar_pos_obj =
      std::find_if(current_objects.begin(), current_objects.end(), [&object](const auto & o) {
        constexpr double position_threshold = 1.5;
        return calc_distance2d(object.getPose(), o.getPose()) < position_threshold;
      });

    if (similar_pos_obj != current_objects.end()) {
      object = *similar_pos_obj;
      return true;
    }

    return false;
  };

  // Remove expired objects
  const auto itr = std::remove_if(
    stored_objects.begin(), stored_objects.end(), [&now, &match, &parameters](auto & o) {
      if (!match(o)) {
        o.lost_time = (now - o.last_seen).seconds();
      } else {
        o.last_seen = now;
        o.lost_time = 0.0;
      }
      return o.lost_time > parameters->object_last_seen_threshold;
    });
  stored_objects.erase(itr, stored_objects.end());

  // Add new objects
  const auto include = [](const auto & objects, const auto & search_id) {
    return std::any_of(objects.begin(), objects.end(), [&search_id](const auto & o) {
      return o.object.object_id == search_id;
    });
  };

  for (const auto & current_object : current_objects) {
    if (!include(stored_objects, current_object.object.object_id)) {
      stored_objects.push_back(current_object);
    }
  }
}

void updateClipObject(ObjectDataArray & clip_objects, AvoidancePlanningData & data)
{
  std::for_each(data.target_objects.begin(), data.target_objects.end(), [](auto & o) {
    if (o.is_avoidable) {
      o.is_clip_target = true;
    }
  });

  const auto itr =
    std::remove_if(clip_objects.begin(), clip_objects.end(), [&data](const auto & clip_object) {
      const auto id = clip_object.object.object_id;

      // update target objects
      {
        const auto same_id_obj = std::find_if(
          data.target_objects.begin(), data.target_objects.end(),
          [&id](const auto & o) { return o.object.object_id == id; });
        if (same_id_obj != data.target_objects.end()) {
          same_id_obj->is_clip_target = true;
          return false;
        }
      }

      // update other objects
      {
        const auto same_id_obj = std::find_if(
          data.other_objects.begin(), data.other_objects.end(),
          [&id](const auto & o) { return o.object.object_id == id; });
        if (same_id_obj != data.other_objects.end()) {
          same_id_obj->is_clip_target = true;
          return false;
        }
      }

      return true;
    });

  clip_objects.erase(itr, clip_objects.end());

  for (const auto & object : data.target_objects) {
    const auto id = object.object.object_id;
    const auto same_id_obj = std::find_if(
      clip_objects.begin(), clip_objects.end(),
      [&id](const auto & o) { return o.object.object_id == id; });

    if (same_id_obj != clip_objects.end()) {
      continue;
    }

    clip_objects.push_back(object);
  }
}

void updateRoadShoulderDistance(
  AvoidancePlanningData & data, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  ObjectDataArray clip_objects;
  std::for_each(data.other_objects.begin(), data.other_objects.end(), [&](const auto & object) {
    if (!filtering_utils::isMovingObject(object, parameters)) {
      clip_objects.push_back(object);
    }
  });

  if (clip_objects.empty()) return;

  for (auto & o : clip_objects) {
    const auto & vehicle_width = planner_data->parameters.vehicle_width;
    const auto object_type = utils::getHighestProbLabel(o.object.classification);
    const auto object_parameter = parameters->object_parameters.at(object_type);
    const auto lateral_hard_margin = o.is_parked
                                       ? object_parameter.lateral_hard_margin_for_parked_vehicle
                                       : object_parameter.lateral_hard_margin;

    o.avoid_margin = lateral_hard_margin + 0.5 * vehicle_width;
  }
  // NERO_SOA_SQUEEZE (nero_squeeze.hpp (1)): while a still UNKNOWN target needs room, clip at each object's own hard margin
  // (the stock argument is halved twice: the clip is a quarter of the robot's width wider than configured)
  const auto nero_sq_veh = nero_squeeze::squeezeVehicles(
    data.target_objects, data.other_objects, planner_data->dynamic_object.get(), data.reference_path.points,
    planner_data->self_odometry->pose.pose, planner_data->parameters.base_link2front,
    planner_data->parameters.base_link2rear, planner_data->parameters.vehicle_width,
    parameters->object_parameters.at(autoware_perception_msgs::msg::ObjectClassification::UNKNOWN).lateral_hard_margin);
  const bool nero_sq = !nero_sq_veh.empty();
  // NERO_SOA_SQUEEZE (nero_squeeze.hpp (4), field 8): a long still barrier's overhang and bound clip from its own outline, not
  // stock's one-pose box (o.envelope_poly, which the module stores, stays the box)
  if (nero_sq && nero_squeeze::env().outline > 0.0) {
    const double hard_unknown_o =
      parameters->object_parameters.at(autoware_perception_msgs::msg::ObjectClassification::UNKNOWN).lateral_hard_margin;
    static rclcpp::Clock nero_sqo_clock(RCL_STEADY_TIME);
    for (auto & o : data.target_objects) {
      if (!nero_squeeze::needsRoom(o, planner_data->parameters.vehicle_width, hard_unknown_o)) continue;
      const auto & op = parameters->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
      const auto outline = nero_squeeze::outlineEnvelope(o, op.envelope_buffer_margin * o.distance_factor);
      if (!outline) continue;
      auto tmp = o;
      tmp.envelope_poly = *outline;
      const auto ovh = calcEnvelopeOverhangDistance(tmp, data.reference_path);
      if (ovh.empty()) continue;
      const double before = o.overhang_points.empty() ? 0.0 : o.overhang_points.front().first;
      // the outline must lie further from the path than the box, on the object's own side (right: more negative)
      if (isOnRight(o) ? ovh.front().first >= before : ovh.front().first <= before) continue;
      o.overhang_points = ovh;
      for (auto & c : clip_objects) {
        if (c.object.object_id == o.object.object_id) c.envelope_poly = *outline;
      }
      RCLCPP_INFO_THROTTLE(
        rclcpp::get_logger("static_obstacle_avoidance"), nero_sqo_clock, 500,
        "[NERO_SOA_SQUEEZE] outline %02x%02x: overhang %.2f (one-pose box) -> %.2f (own outline)", o.object.object_id.uuid[0],
        o.object.object_id.uuid[1], before, ovh.front().first);
    }
  }
  const auto extract_obstacles = generateObstaclePolygonsForDrivableArea(
    clip_objects, parameters,
    nero_sq ? planner_data->parameters.vehicle_width : planner_data->parameters.vehicle_width / 2.0);
  if (nero_sq) {
    static rclcpp::Clock nero_sq_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(
      rclcpp::get_logger("static_obstacle_avoidance"), nero_sq_clock, 1000,
      "[NERO_SOA_SQUEEZE] squeeze: %zu standing vehicles beside a still barrier; %zu standing objects clip the bound at their "
      "own hard margin",
      nero_sq_veh.size(), clip_objects.size());
  }

  auto tmp_path = data.reference_path;
  tmp_path.left_bound = data.left_bound;
  tmp_path.right_bound = data.right_bound;
  utils::extractObstaclesFromDrivableArea(tmp_path, extract_obstacles);

  data.left_bound = tmp_path.left_bound;
  data.right_bound = tmp_path.right_bound;

  for (auto & o : data.target_objects) {
    o.to_road_shoulder_distance = filtering_utils::getRoadShoulderDistance(o, data, planner_data);
    o.avoid_margin = filtering_utils::getAvoidMargin(o, planner_data, parameters);
  }

  // NERO_SOA_SQUEEZE (nero_squeeze.hpp (1)): a still UNKNOWN target's room = the narrowest clipped bound over its next window
  // (its overhang point carried along the reference path at its own lateral offset, a ray to the bound on the shift side)
  const auto & ref = data.reference_path.points;
  if (nero_sq && nero_squeeze::env().window > 0.0 && ref.size() > 1) {
    const double hard_unknown =
      parameters->object_parameters.at(autoware_perception_msgs::msg::ObjectClassification::UNKNOWN).lateral_hard_margin;
    static rclcpp::Clock nero_sqw_clock(RCL_STEADY_TIME);
    // one pass over the reference path (no motion_utils call per target / sample: nero_lint): cumulative arc length
    std::vector<double> arc(ref.size(), 0.0);
    for (size_t i = 1; i < ref.size(); ++i) {
      arc.at(i) = arc.at(i - 1) + calc_distance2d(ref.at(i - 1).point.pose, ref.at(i).point.pose);
    }
    for (auto & o : data.target_objects) {
      if (!nero_squeeze::needsRoom(o, planner_data->parameters.vehicle_width, hard_unknown)) continue;
      const bool right = isOnRight(o);
      const auto & bound = right ? data.left_bound : data.right_bound;
      if (bound.size() < 2) continue;
      const auto & p0 = o.overhang_points.front().second;
      // the overhang point's place on the path: nearest segment, arc length and signed lateral offset (left +)
      size_t k0 = 0;
      double s_p0 = 0.0;
      double lat0 = 0.0;
      double dmin = std::numeric_limits<double>::max();
      for (size_t i = 1; i < ref.size(); ++i) {
        const auto & a = ref.at(i - 1).point.pose.position;
        const auto & b = ref.at(i).point.pose.position;
        const double sx = b.x - a.x;
        const double sy = b.y - a.y;
        const double len = std::hypot(sx, sy);
        if (len < 1.0e-6) continue;
        const double t = std::clamp(((p0.x - a.x) * sx + (p0.y - a.y) * sy) / (len * len), 0.0, 1.0);
        const double dd = std::hypot(p0.x - (a.x + t * sx), p0.y - (a.y + t * sy));
        if (dd < dmin) {
          dmin = dd;
          k0 = i;
          s_p0 = arc.at(i - 1) + t * len;
          lat0 = (sx * (p0.y - a.y) - sy * (p0.x - a.x)) / len;
        }
      }
      if (k0 == 0) continue;
      double best = o.to_road_shoulder_distance;
      size_t k = k0;
      for (double d = 1.0; d <= nero_squeeze::env().window + 1.0e-6; d += 1.0) {
        const double s_d = s_p0 + d;
        while (k + 1 < ref.size() && arc.at(k) < s_d) ++k;
        if (arc.at(k) < s_d) break;  // past the path's end
        const auto & a = ref.at(k - 1).point.pose.position;
        const auto & b = ref.at(k).point.pose.position;
        const double len = std::max(arc.at(k) - arc.at(k - 1), 1.0e-6);
        const double r = (s_d - arc.at(k - 1)) / len;
        const double yaw = std::atan2(b.y - a.y, b.x - a.x);
        const double nx = -std::sin(yaw);  // left normal
        const double ny = std::cos(yaw);
        const double cx = a.x + r * (b.x - a.x);
        const double cy = a.y + r * (b.y - a.y);
        const double far = lat0 + (right ? 100.0 : -100.0);
        const auto q = autoware_utils::create_point(cx + lat0 * nx, cy + lat0 * ny, a.z);
        const auto q_far = autoware_utils::create_point(cx + far * nx, cy + far * ny, a.z);
        double nearest = std::numeric_limits<double>::max();
        for (size_t i = 1; i < bound.size(); ++i) {
          // a segment whose every point is farther from q than the best room so far cannot lower it
          const auto & ba = bound.at(i - 1);
          const auto & bb = bound.at(i);
          const double seg = std::hypot(bb.x - ba.x, bb.y - ba.y);
          const double lo = std::min(std::hypot(ba.x - q.x, ba.y - q.y), std::hypot(bb.x - q.x, bb.y - q.y)) - seg;
          if (lo >= std::min(best, nearest)) continue;
          const auto x = autoware_utils::intersect(q, q_far, ba, bb);
          if (x) nearest = std::min(nearest, calc_distance2d(q, x.value()));
        }
        if (nearest < best) best = nearest;
      }
      if (best < o.to_road_shoulder_distance - 1.0e-3) {
        RCLCPP_INFO_THROTTLE(
          rclcpp::get_logger("static_obstacle_avoidance"), nero_sqw_clock, 1000,
          "[NERO_SOA_SQUEEZE] barrier %02x%02x room over the next %.0f m: shoulder %.2f -> %.2f m",
          o.object.object_id.uuid[0], o.object.object_id.uuid[1], nero_squeeze::env().window, o.to_road_shoulder_distance,
          best);
        o.to_road_shoulder_distance = best;
        o.avoid_margin = filtering_utils::getAvoidMargin(o, planner_data, parameters);
      }
    }
  }
}

// TODO(Satoshi Ota) parametrize stop time threshold if need.
constexpr double STOP_TIME_THRESHOLD = 3.0;  // [s] so long still, an unrecognised thing or a person stands there

void filterTargetObjects(
  ObjectDataArray & objects, AvoidancePlanningData & data, const double forward_detection_range,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (data.current_lanelets.empty()) {
    return;
  }

  nero_inlane_out::collect(data.reference_path_rough, planner_data);  // NERO_SOA_INLANE_OUT: this cycle's movers

  const rclcpp::Time now = rclcpp::Clock(RCL_ROS_TIME).now();
  const auto push_target_object = [&data, &now, &parameters](auto & object) {
    object.last_seen = now;
    if (nero_hold::env().on) nero_hold::seeTarget(object, now.seconds(), parameters);  // NERO_SOA_PARKED_HOLD
    data.target_objects.push_back(object);
  };

  const auto & rh = planner_data->route_handler;
  const auto ego_idx = planner_data->findEgoIndex(data.reference_path_rough.points);
  const auto to_goal_distance =
    rh->isInGoalRouteSection(data.current_lanelets.back())
      ? nero_mu::calcSignedArcLength(
          data.reference_path_rough.points, ego_idx, data.reference_path_rough.points.size() - 1)
      : std::numeric_limits<double>::max();

  for (auto & o : objects) {
    if (!filtering_utils::isSatisfiedWithCommonCondition(
          o, data.reference_path_rough, forward_detection_range, to_goal_distance,
          planner_data->self_odometry->pose.pose.position, data.is_allowed_goal_modification,
          parameters)) {
      data.other_objects.push_back(o);
      continue;
    }

    // Find the footprint point closest to the path, set to object_data.overhang_distance.
    o.overhang_points =
      utils::static_obstacle_avoidance::calcEnvelopeOverhangDistance(o, data.reference_path);
    o.to_road_shoulder_distance = filtering_utils::getRoadShoulderDistance(o, data, planner_data);
    // NERO_SOA_OWN_ENVELOPE debug: the envelope's reach toward the path (the module's overhang) against the object's own box + buffer
    // read the same way, and the envelope's sides in the frame of the path pose nearest the object
    if (nero_own_env::cfg().debug > 0 && nero_own_env::isVehicleBox(o) && !o.overhang_points.empty() && o.longitudinal > -10.0 &&
        o.longitudinal < 40.0 && std::abs(o.overhang_points.front().first) < 3.0) {
      const auto & op = parameters->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
      ObjectData tmp = o;
      tmp.envelope_poly = nero_own_env::ownBox(o, op.envelope_buffer_margin * o.distance_factor);
      const auto own_ovh = calcEnvelopeOverhangDistance(tmp, data.reference_path);
      const auto idx = autoware::motion_utils::findNearestIndex(data.reference_path.points, o.getPosition());
      const auto npose = autoware_utils::get_pose(data.reference_path.points.at(idx));
      const auto e = nero_own_env::extent(o.envelope_poly, npose);
      // whether the rule applies to it (its stock one-shot vs its own box + buffer, at this path pose)
      const double a_stock = boost::geometry::area(createEnvelopePolygon(o, npose, op.envelope_buffer_margin * o.distance_factor));
      const bool applied = nero_own_env::cfg().on && a_stock > nero_own_env::cfg().min_ratio * boost::geometry::area(tmp.envelope_poly);
      const double env = o.overhang_points.front().first, own = own_ovh.empty() ? env : own_ovh.front().first;
      const bool right = isOnRight(o);
      RCLCPP_INFO(
        rclcpp::get_logger("static_obstacle_avoidance"),
        "[NERO_SOA_OWNENV_OVH] id %02x%02x %s %s lon %.2f envelope reach %+.2f | own box+buf %+.2f | corner excess %+.2f | sides %.2f x "
        "%.2f (lon x lat at the nearest path pose) area %.2f | shoulder %.2f",
        o.object.object_id.uuid[0], o.object.object_id.uuid[1], applied ? "OWN" : "stock", right ? "R" : "L", o.longitudinal, right ? env : -env,
        right ? own : -own, right ? env - own : own - env, e[1] - e[0], e[3] - e[2], boost::geometry::area(o.envelope_poly),
        o.to_road_shoulder_distance);
    }

    if (filtering_utils::isUnknownTypeObject(o)) {
      // TARGET: UNKNOWN

      const bool stable_by_place =
        nero_filter::env().unknown_stable_s > 0.0 &&
        (nero_hold::env().fp_on  // NERO_SOA_UNKNOWN_STABLE_FOOTPRINT
           ? nero_hold::isStableByPlace(o, now.seconds(), nero_filter::env().unknown_stable_s)
           : nero_filter::isStableByPosition(o.getPosition(), now.seconds(), nero_filter::env().unknown_stable_s));
      if (o.stop_time < STOP_TIME_THRESHOLD && !stable_by_place) {
        o.info = ObjectInfo::UNSTABLE_OBJECT;
        data.other_objects.push_back(o);
        continue;
      }
      o.avoid_margin = filtering_utils::getAvoidMargin(o, planner_data, parameters);
      if (nero_filter::env().side_by_space && !o.avoid_margin.has_value()) {
        o.is_on_ego_lane = filtering_utils::isOnEgoLane(o, planner_data->route_handler);
        if (o.is_on_ego_lane) {
          auto flipped = o;
          flipped.direction = isOnRight(o) ? Direction::LEFT : Direction::RIGHT;
          flipped.overhang_points =
            utils::static_obstacle_avoidance::calcEnvelopeOverhangDistance(flipped, data.reference_path);
          flipped.to_road_shoulder_distance =
            filtering_utils::getRoadShoulderDistance(flipped, data, planner_data);
          flipped.avoid_margin = filtering_utils::getAvoidMargin(flipped, planner_data, parameters);
          if (flipped.avoid_margin.has_value()) o = flipped;
        }
      }
    } else if (filtering_utils::isVehicleTypeObject(o)) {
      // TARGET: CAR, TRUCK, BUS, TRAILER, MOTORCYCLE

      o.is_within_intersection =
        filtering_utils::isWithinIntersection(o, planner_data->route_handler);
      o.is_parked =
        filtering_utils::isParkedVehicle(o, data, planner_data->route_handler, parameters);
      nero_hold::holdParked(o, data, parameters, now.seconds());  // NERO_SOA_PARKED_HOLD (no-op unset)
      o.avoid_margin = filtering_utils::getAvoidMargin(o, planner_data, parameters);

      // nero retaa: NERO_SOA_AMBIGUOUS_DEBUG=1 (logging only)
      const auto amb_debug = [&](const bool target) {
        if (!nero_frag::env().debug) return;
        const auto & tw = o.object.kinematics.initial_twist_with_covariance.twist;
        RCLCPP_INFO(
          rclcpp::get_logger(logger_namespace),
          "[NERO_SOA_AMB] id %s label %u v %.2f stop %.2f moved %.2f parked %d ratio %.2f on_ego_lane %d "
          "behavior %d long %.1f overhang %.2f shoulder %.2f margin %.2f info %s target %d",
          nero_frag::hexId(o.object.object_id).c_str(),
          utils::getHighestProbLabel(o.object.classification), std::hypot(tw.linear.x, tw.linear.y),
          o.stop_time, calc_distance2d(o.init_pose, o.getPose()), o.is_parked, o.shiftable_ratio,
          o.is_on_ego_lane, static_cast<int>(o.behavior), o.longitudinal,
          o.overhang_points.empty() ? 0.0 : o.overhang_points.front().first, o.to_road_shoulder_distance,
          o.avoid_margin.value_or(-1.0), magic_enum::enum_name(o.info).data(), target);
      };

      // NERO_SOA_CROSSWISE (parkrow): a vehicle standing crosswise at the kerb of ego's lane is passed on the lane side
      if (nero_cross::env().on) {
        double ydeg = 0.0, kgap = -1.0;
        bool by_row = false;
        const int ks = nero_cross::kerbSide(o, planner_data, parameters, ydeg, kgap, now.seconds(), by_row);
        if (ks != 0) {
          auto c = o;
          c.direction = ks > 0 ? Direction::RIGHT : Direction::LEFT;
          c.overhang_points = utils::static_obstacle_avoidance::calcEnvelopeOverhangDistance(c, data.reference_path);
          c.to_road_shoulder_distance = filtering_utils::getRoadShoulderDistance(c, data, planner_data);
          c.avoid_margin = filtering_utils::getAvoidMargin(c, planner_data, parameters);
          c.behavior = filtering_utils::getObjectBehavior(c, parameters);
          c.is_on_ego_lane = true;
          c.is_ambiguous = false;
          c.info = ObjectInfo::NONE;
          c.length += nero_cross::env().hold_m;  // the return starts hold_m further past it (the row may go on, hidden)
          static std::unordered_map<std::string, double> last_log;
          const auto hid = nero_frag::hexId(c.object.object_id);
          double & lt = last_log[hid];
          if (now.seconds() - lt > 2.0) {
            lt = now.seconds();
            RCLCPP_INFO(
              rclcpp::get_logger(logger_namespace),
              "[NERO_SOA_CROSSWISE] %s crosswise %.0f deg at the %s kerb (body %.2f m from it), still %.1f s%s: target, "
              "passed on the %s (overhang %.2f, room %.2f, margin %.2f)",
              hid.c_str(), ydeg, ks > 0 ? "right" : "left", kgap, c.stop_time, by_row ? " (next car of a row)" : "",
              ks > 0 ? "left" : "right",
              c.overhang_points.empty() ? 0.0 : c.overhang_points.front().first, c.to_road_shoulder_distance,
              c.avoid_margin.value_or(-1.0));
          }
          if (!filtering_utils::isNoNeedAvoidanceBehavior(c, parameters)) {
            o = c;
            amb_debug(true);
            push_target_object(o);
            continue;
          }
        }
      }

      if (filtering_utils::isNoNeedAvoidanceBehavior(o, parameters)) {
        amb_debug(false);
        data.other_objects.push_back(o);
        continue;
      }

      const bool vehicle_condition =
        filtering_utils::isSatisfiedWithVehicleCondition(o, data, planner_data, parameters);
      amb_debug(vehicle_condition);
      if (!vehicle_condition) {
        data.other_objects.push_back(o);
        continue;
      }

      if (nero_filter::env().side_by_space && !o.avoid_margin.has_value() && o.is_on_ego_lane) {
        auto flipped = o;
        flipped.direction = isOnRight(o) ? Direction::LEFT : Direction::RIGHT;
        flipped.overhang_points =
          utils::static_obstacle_avoidance::calcEnvelopeOverhangDistance(flipped, data.reference_path);
        flipped.to_road_shoulder_distance =
          filtering_utils::getRoadShoulderDistance(flipped, data, planner_data);
        flipped.avoid_margin = filtering_utils::getAvoidMargin(flipped, planner_data, parameters);
        if (flipped.avoid_margin.has_value()) {
          static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
          RCLCPP_INFO_THROTTLE(
            rclcpp::get_logger(logger_namespace), steady_clock, 3000,
            "[NERO_SOA] no room on the %s of the stopped vehicle: passing it on the %s",
            isOnRight(o) ? "left" : "right", isOnRight(o) ? "right" : "left");
          o = flipped;
        }
      }
    } else {
      // TARGET: PEDESTRIAN, BICYCLE

      o.is_within_intersection =
        filtering_utils::isWithinIntersection(o, planner_data->route_handler);
      o.is_parked = false;
      o.avoid_margin = filtering_utils::getAvoidMargin(o, planner_data, parameters);

      if (filtering_utils::isNoNeedAvoidanceBehavior(o, parameters)) {
        data.other_objects.push_back(o);
        continue;
      }

      if (!filtering_utils::isSatisfiedWithNonVehicleCondition(o, data, planner_data, parameters)) {
        data.other_objects.push_back(o);
        continue;
      }
    }

    push_target_object(o);
  }
}

double getLeastRoom(const ObjectData & object, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & p = parameters->object_parameters.at(utils::getHighestProbLabel(object.object.classification));
  return (object.is_parked ? p.lateral_hard_margin_for_parked_vehicle : p.lateral_hard_margin) +
         p.envelope_buffer_margin * object.distance_factor;  // as fillObjectEnvelopePolygon widens it
}

std::optional<Direction> getSideBeside(
  const std::vector<AlongPath> & outline, const double ego_l,
  const BehaviorPathPlannerParameters & p)
{
  bool left = false;
  bool right = false;
  for (const auto & q : outline) {
    if (q.s < -p.base_link2rear || q.s > p.base_link2front) continue;
    (q.l > ego_l ? left : right) = true;
  }
  if (left == right) return std::nullopt;
  return left ? Direction::LEFT : Direction::RIGHT;
}

bool isRoomBetween(
  const std::vector<AlongPath> & on_left, const std::vector<AlongPath> & on_right, const double width,
  const double vehicle_length, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (on_left.empty() || on_right.empty()) return true;
  const auto across = [](const auto & a, const auto & b) { return a.l < b.l; };
  const double nearest_left = std::min_element(on_left.begin(), on_left.end(), across)->l;
  const double nearest_right = std::max_element(on_right.begin(), on_right.end(), across)->l;
  if (nearest_right + width <= nearest_left) return true;

  for (const auto & p : on_left) {
    if (nearest_right + width <= p.l) continue;
    for (const auto & q : on_right) {
      const double move = q.l + width - p.l;  // from beside the one to beside the other
      if (move <= 0.0) continue;
      const double free = std::abs(p.s - q.s) - vehicle_length;
      if (free <= 0.0) return false;
      if (
        free < autoware::motion_utils::calc_longitudinal_dist_from_jerk(
                 move, parameters->lateral_max_jerk_map.front(), parameters->velocity_map.front())) {
        return false;
      }
    }
  }
  return true;
}

std::optional<CollisionCheckDebug> getWaitedFor(const CollisionCheckDebugMap & checked, const bool ahead, const bool behind)
{
  for (const auto & [id, who] : checked) {
    if (who.is_safe || !(who.is_front ? ahead : behind)) continue;
    if (std::hypot(who.current_twist.linear.x, who.current_twist.linear.y) < STANDING_SPEED) continue;
    return who;
  }
  return std::nullopt;
}

void askWhoMovesFirst(std::vector<ExtendedPredictedObject> & objects)
{
  std::stable_partition(objects.begin(), objects.end(), [](const auto & o) {
    return std::hypot(o.initial_twist.linear.x, o.initial_twist.linear.y) >= STANDING_SPEED;
  });
}

bool isDriven(const PredictedObject & object)
{
  const auto label = utils::getHighestProbLabel(object.classification);
  return label == ObjectClassification::CAR || label == ObjectClassification::TRUCK || label == ObjectClassification::BUS ||
         label == ObjectClassification::TRAILER || label == ObjectClassification::MOTORCYCLE;
}

const PredictedObject * getWhoDrivesOff(const PredictedObjects & objects, const Point & place, const double reach)
{
  for (const auto & o : objects.objects) {
    const auto & at = o.kinematics.initial_pose_with_covariance.pose.position;
    const auto & twist = o.kinematics.initial_twist_with_covariance.twist.linear;
    if (!isDriven(o) || std::hypot(at.x - place.x, at.y - place.y) > reach) continue;
    if (std::hypot(twist.x, twist.y) >= STANDING_SPEED) return &o;
  }
  return nullptr;
}

Shortfall getShortfall(
  const std::vector<double> & levels, const std::vector<double> & arc, const size_t first, const std::vector<Flank> & flanks,
  const BehaviorPathPlannerParameters & vehicle)
{
  const size_t size = std::min(levels.size(), arc.size());
  Shortfall ret{std::vector<double>(size, 0.0), std::vector<double>(size, 0.0)};
  if (size < 2) return ret;
  const double half = 0.5 * vehicle.vehicle_width;
  // of a body across the lane its corner is so far along it from the base link
  const double reach = std::hypot(std::max(vehicle.base_link2front, vehicle.base_link2rear), half);
  for (const auto & q : flanks) {
    auto i = static_cast<size_t>(std::lower_bound(arc.begin() + std::min(first, size), arc.begin() + size, q.s - reach) - arc.begin());
    for (; i < size && arc.at(i) <= q.s + reach; ++i) {
      const size_t from = i > 0 ? i - 1 : i;
      const size_t to = i + 1 < size ? i + 1 : i;
      const double heading = std::atan2(levels.at(to) - levels.at(from), std::max(arc.at(to) - arc.at(from), 1.0e-3));
      const double ds = q.s - arc.at(i);
      const double dl = q.l - levels.at(i);
      const double x = ds * std::cos(heading) + dl * std::sin(heading);
      const double y = -ds * std::sin(heading) + dl * std::cos(heading);
      if (x < -vehicle.base_link2rear || x > vehicle.base_link2front) continue;
      const double room = (q.on_right ? -y : y) - half;
      ret.hard.at(i) = std::max(ret.hard.at(i), q.hard - room);
      ret.whole.at(i) = std::max(ret.whole.at(i), q.whole - room);
    }
  }
  return ret;
}

bool wasSideClear(
  const std::vector<double> & levels, const std::vector<double> & arc, const size_t first, const double vehicle_width,
  const double threshold)
{
  if (!nero_inlane_out::isWatched()) return false;
  for (const bool left : {true, false}) {
    double most = 0.0;
    double until = 0.0;
    for (size_t i = first; i < std::min(levels.size(), arc.size()); ++i) {
      const double aside = left ? levels.at(i) : -levels.at(i);
      if (aside <= threshold) continue;
      most = std::max(most, aside);
      until = arc.at(i);
    }
    if (most > 0.0 && !nero_inlane_out::sideStaysClear({left, until, most + 0.5 * vehicle_width, ""}, nullptr)) return false;
  }
  return true;
}

bool canBeRepaired(
  const double ahead, const double now, const double planned, const double registered, const double missing, const double prepare,
  const std::function<double(const double)> & sharpest)
{
  const double across = std::max(std::abs(planned - now), std::abs(registered - now)) + missing;
  return ahead > prepare + sharpest(across);
}

bool leadsBack(const double from, const double to)
{
  constexpr double ASIDE = 0.1;  // [m] the levels' grid: from less than that a line across the middle is a way out
  if (from * to < -1.0e-6) return std::abs(from) >= ASIDE;
  return std::abs(to) < std::abs(from) - 0.02;
}

void askJoins(const std::function<std::optional<int>(const int)> & join)
{
  constexpr int LAST = 4;
  for (int next = 1; next <= LAST;) {
    const auto refused = join(next);
    if (!refused) return;
    next = refused.value() + 1;
  }
}

bool isWorseWay(
  const Shortfall & planned, const Shortfall & registered, const double tolerance,
  const std::function<bool(const size_t, const double)> & can_be_repaired)
{
  for (const bool is_far : {false, true}) {
    for (const auto margin : {&Shortfall::hard, &Shortfall::whole}) {
      const auto & a = planned.*margin;
      const auto & b = registered.*margin;
      for (size_t i = 0; i < std::min(a.size(), b.size()); ++i) {
        if (std::abs(a.at(i) - b.at(i)) <= tolerance || can_be_repaired(i, std::max(a.at(i), b.at(i))) != is_far) continue;
        return a.at(i) > b.at(i);
      }
    }
  }
  return false;
}

double getPartAlong(const double across)
{
  const double a = std::clamp(across, 1.0e-3, 1.0);
  if (a < 1.0 / 12.0) return 3.0 * a;
  if (a < 11.0 / 12.0) return 0.25 + 0.6 * (a - 1.0 / 12.0);
  return 0.75 + 3.0 * (a - 11.0 / 12.0);
}

double getPartAcross(const double along)
{
  const double x = std::clamp(along, 0.0, 1.0);
  if (x < 0.25) return x / 3.0;
  if (x < 0.75) return 1.0 / 12.0 + (x - 0.25) / 0.6;
  return 11.0 / 12.0 + (x - 0.75) / 3.0;
}

bool meetsLevels(const AvoidLine & way, const AvoidLineArray & lines, const size_t first, const size_t end)
{
  const double side = way.end_shift_length < 0.0 ? -1.0 : 1.0;
  for (size_t k = first; k < std::min(end, lines.size()); ++k) {
    const double along =
      (lines.at(k).end_longitudinal - way.start_longitudinal) / (way.end_longitudinal - way.start_longitudinal);
    const double level =
      way.start_shift_length + getPartAcross(along) * (way.end_shift_length - way.start_shift_length);
    if (side * level < side * lines.at(k).end_shift_length - 1.0e-3) return false;
  }
  return true;
}

bool isWayBackFree(
  const double now, const double to, const double over, const double until, const bool somebody_comes, const std::vector<double> & arc,
  const size_t first, const std::vector<Flank> & flanks, const BehaviorPathPlannerParameters & vehicle, const double tolerance)
{
  std::vector<double> back(arc.size(), now);
  for (size_t i = first; i < arc.size(); ++i) back.at(i) += getPartAcross(arc.at(i) / std::max(over, 1.0e-3)) * (to - now);
  const auto goes_back = getShortfall(back, arc, first, flanks, vehicle);
  const auto stays = getShortfall(std::vector<double>(arc.size(), now), arc, first, flanks, vehicle);
  for (size_t i = first; i < goes_back.hard.size() && arc.at(i) <= until; ++i) {
    if (goes_back.hard.at(i) > stays.hard.at(i) + tolerance) return false;
    if (!somebody_comes && goes_back.whole.at(i) > stays.whole.at(i) + tolerance) return false;
  }
  return true;
}

std::optional<double> getPausedAt(const double now, const double planned, const double tolerance)
{
  if (planned <= now + tolerance) return std::nullopt;
  return std::max(0.0, now);
}

double getPausedFor(
  const std::vector<PathPointWithLaneId> & path, const Point & ego, const std::optional<double> & in_lane,
  const std::optional<Point> & begun_for, const double nearest)
{
  if (in_lane) return in_lane.value();
  return begun_for ? autoware::motion_utils::calcSignedArcLength(path, ego, begun_for.value()) : nearest;
}

double getReturnStart(
  const double earliest, const double latest, const double shift, const std::vector<AlongPath> & passed,
  const std::function<double(const double)> & end_of)
{
  constexpr double STEP = 0.3;  // [m] the distance of two points of the path the way is drawn on: finer it cannot begin
  for (double from = earliest; from < latest; from += STEP) {
    const double length = std::max(end_of(from) - from, 1.0e-3);
    if (std::all_of(passed.begin(), passed.end(), [&](const auto & q) {
          return q.s <= from || shift * (1.0 - getPartAcross((q.s - from) / length)) >= std::min(q.l, shift) - 0.02;
        })) {
      return from;
    }
  }
  return latest;
}

double getReturnEnd(
  const double from, const double shift, const double nominal_end, const double shortest,
  const std::vector<AlongPath> & limits)
{
  double end = nominal_end;
  for (const auto & limit : limits) {
    const double allowed = shift > 0.0 ? limit.l : -limit.l;
    if (allowed >= std::abs(shift) || limit.s <= from) continue;
    end = std::min(end, from + (limit.s - from) / getPartAlong(1.0 - allowed / std::abs(shift)));
  }
  return std::min(nominal_end, std::max(end, from + shortest));
}

double getReserve(const std::shared_ptr<AvoidanceParameters> & parameters)
{
  // [m] the edge of who stands moves from one list to the next, 95 % by less than this (the block at the wall's end, 28 Dec 2026, 14:52
  // and 16:45, 310 lists: 0.038 and 0.058)
  constexpr double WANDER = 0.06;
  return 0.5 * parameters->quantize_size + WANDER;
}

void keepReserve(
  ObjectDataArray & targets, const ObjectDataArray & gone_round, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const double half = 0.5 * planner_data->parameters.vehicle_width;
  for (auto & o : targets) {
    if (!o.avoid_margin || std::none_of(gone_round.begin(), gone_round.end(), [&](const auto & g) {
          return g.object.object_id == o.object.object_id;
        })) {
      continue;
    }
    const auto & p = parameters->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
    const double need =
      (o.is_parked ? p.lateral_hard_margin_for_parked_vehicle : p.lateral_hard_margin) + half + getReserve(parameters);
    if (o.to_road_shoulder_distance - parameters->hard_drivable_bound_margin - half < need) {
      o.avoid_margin = std::nullopt;
    } else {
      o.avoid_margin = std::max(o.avoid_margin.value(), need);
    }
  }
}

ObjectDataArray passTogether(
  AvoidancePlanningData & data, LaneRuler & ruler, const Point & ego_pos, const std::function<double(const Point &)> & way_at,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  if (data.reference_path.points.empty()) return {};
  const auto & p = planner_data->parameters;
  const double vehicle_length = p.base_link2front + p.base_link2rear;

  struct Thing
  {
    ObjectData object;
    std::vector<AlongPath> outline;
    double margin;  // to its envelope
    double room;    // to its outline
    bool is_target;
    bool keeps_its_side;
    bool side_by_way{false};  // the way the vehicle is on leaves it on this side
  };
  std::vector<Thing> things;
  const auto is_person = [](const ObjectData & o) {  // or on a bicycle: whom filterTargetObjects asks isSatisfiedWithNonVehicleCondition for
    return !filtering_utils::isVehicleTypeObject(o) && !filtering_utils::isUnknownTypeObject(o);
  };
  const auto ego_idx = autoware::motion_utils::findNearestIndex(data.reference_path.points, ego_pos);
  const double ego_l =
    calc_lateral_deviation(data.reference_path.points.at(ego_idx).point.pose, ego_pos);
  const auto add = [&](const ObjectData & o, const bool is_target) {
    if (o.direction == Direction::NONE || filtering_utils::isMovingObject(o, parameters)) return;
    const auto & object_parameter =
      parameters->object_parameters.at(utils::getHighestProbLabel(o.object.classification));
    Thing t{
      o, ruler.outline(o.object),
      o.is_parked ? object_parameter.lateral_hard_margin_for_parked_vehicle
                  : object_parameter.lateral_hard_margin,
      getLeastRoom(o, parameters), is_target,
      // only what the planner lets be for where it stands is part of it: out of the way, or an unrecognised thing whose middle is near
      // the lane's (a piece of a wall has its middle anywhere). What it does not pass for what it is (a vehicle: traffic; near the
      // goal), or without a reason given, is not. A person is part of it if they stand, for as long as an unrecognised thing has to;
      // whether they are gone round is asked below, for the side on which they would be passed
      (filtering_utils::isVehicleTypeObject(o) && !filtering_utils::isUnknownTypeObject(o)) ||
        (is_person(o) && !is_target && o.stop_time < STOP_TIME_THRESHOLD) ||
        !(is_target || o.info == ObjectInfo::UNSTABLE_OBJECT || o.info == ObjectInfo::ENOUGH_LATERAL_DISTANCE ||
          o.info == ObjectInfo::LESS_THAN_EXECUTION_THRESHOLD ||
          (o.info == ObjectInfo::TOO_NEAR_TO_CENTERLINE && filtering_utils::isUnknownTypeObject(o)) ||
          (o.info == ObjectInfo::NONE && is_person(o)))};
    // only what is not passed yet
    t.outline.erase(
      std::remove_if(
        t.outline.begin(), t.outline.end(),
        [&](const auto & q) { return q.s < -p.base_link2rear; }),
      t.outline.end());
    if (t.outline.empty()) return;
    t.keeps_its_side = t.keeps_its_side || getSideBeside(t.outline, ego_l, p).has_value();
    things.push_back(std::move(t));
  };
  for (const auto & o : data.target_objects) add(o, true);
  for (const auto & o : data.other_objects) add(o, false);

  const auto is_room = [&](const Thing & a, const Thing & b, const Direction side_of_b) {
    const double width = p.vehicle_width + a.room + b.room;
    return side_of_b == Direction::RIGHT
             ? isRoomBetween(a.outline, b.outline, width, vehicle_length, parameters)
             : isRoomBetween(b.outline, a.outline, width, vehicle_length, parameters);
  };

  // all that has to be on `side` if things.at(first) is, with what the vehicle needs to pass it there; nothing if there is no room
  struct Way
  {
    std::vector<size_t> members;
    std::vector<ObjectData> passed;
    double shift{0.0};
  };
  const auto pass_on = [&](const size_t first, const Direction side) -> std::optional<Way> {
    Way way;
    way.members.push_back(first);
    for (size_t k = 0; k < way.members.size(); ++k) {
      const auto & member = things.at(way.members.at(k));
      if (member.object.direction != side && member.keeps_its_side) return std::nullopt;
      auto o = member.object;
      o.direction = side;
      o.overhang_points = calcEnvelopeOverhangDistance(o, data.reference_path);
      if (o.overhang_points.empty()) return std::nullopt;
      // Whom the planner does not go round (at a crosswalk, in the middle of the lane, in an intersection) it does not go round here
      // either. One of its rules is about the side: nobody is passed between them and a neighbouring lane, they may be on their way
      // across. With the wall they stand at, a person is one obstacle that reaches from the road's edge to them: on the side on which
      // that is passed there is nothing behind them, they are at the edge. So the rules are asked for that side. (28 Dec 2026, 14:52
      // and 16:45: a block with a road sign at the wall's end, on the list as a person left of the lane's middle, was refused for the
      // side it stands on; the way round the wall was laid as if it were not there, and never taken)
      if (auto asked = o; is_person(o) && !filtering_utils::isSatisfiedWithNonVehicleCondition(asked, data, planner_data, parameters)) {
        return std::nullopt;
      }
      o.to_road_shoulder_distance = filtering_utils::getRoadShoulderDistance(o, data, planner_data);
      // its hard margin has to fit. Not getAvoidMargin: that one remembers per thing what it has answered, whatever the side
      const double margin = member.margin + 0.5 * p.vehicle_width + (is_person(o) ? getReserve(parameters) : 0.0);
      if (
        o.to_road_shoulder_distance - parameters->hard_drivable_bound_margin - 0.5 * p.vehicle_width <
        margin) {
        return std::nullopt;
      }
      way.shift = std::max(
        way.shift,
        std::abs(calcShiftLength(side == Direction::RIGHT, o.overhang_points.front().first, margin)));
      way.passed.push_back(o);
      for (size_t i = 0; i < things.size(); ++i) {
        if (things.at(i).object.direction == side) continue;
        if (std::find(way.members.begin(), way.members.end(), i) != way.members.end()) continue;
        if (!is_room(things.at(i), member, side)) way.members.push_back(i);
      }
    }
    return way;
  };

  bool changed = false;
  const auto apply = [&](const Way & way) {
    for (size_t k = 0; k < way.members.size(); ++k) {
      auto & thing = things.at(way.members.at(k));
      const bool trusted = thing.is_target || thing.object.info != ObjectInfo::UNSTABLE_OBJECT;
      if (thing.object.direction == way.passed.at(k).direction && thing.is_target) continue;
      thing.object = way.passed.at(k);
      thing.object.avoid_margin =
        filtering_utils::getAvoidMargin(thing.object, planner_data, parameters);
      thing.is_target =
        thing.is_target ||
        (trusted && !filtering_utils::isNoNeedAvoidanceBehavior(thing.object, parameters));
      if (thing.is_target) thing.object.info = ObjectInfo::NONE;
      changed = true;
    }
  };

  for (size_t i = 0; i < things.size(); ++i) {
    const auto & thing = things.at(i);
    if (thing.keeps_its_side) continue;
    const double way_l = way_at(thing.object.getPosition());
    if (std::abs(way_l) < parameters->lateral_execution_threshold) continue;  // on no way round anything
    const auto by_l = [](const auto & a, const auto & b) { return a.l < b.l; };
    const auto [low, high] = std::minmax_element(thing.outline.begin(), thing.outline.end(), by_l);
    const double clear = 0.5 * p.vehicle_width + thing.room;
    if (!thing.is_target && (low->l >= way_l + clear || high->l <= way_l - clear)) continue;
    const auto side = 0.5 * (low->l + high->l) < way_l ? Direction::RIGHT : Direction::LEFT;
    if (side != thing.object.direction) {
      const auto way = pass_on(i, side);
      if (!way) continue;  // no room there any more
      apply(way.value());
    }
    things.at(i).side_by_way = true;
  }

  for (size_t i = 0; i < things.size(); ++i) {
    if (!things.at(i).is_target) continue;
    const auto side = things.at(i).object.direction;
    const bool stands_alone = std::all_of(things.begin(), things.end(), [&](const auto & t) {
      return t.object.direction == side || is_room(t, things.at(i), side);
    });
    if (stands_alone) continue;
    const auto here = pass_on(i, side);
    const auto there = pass_on(i, side == Direction::RIGHT ? Direction::LEFT : Direction::RIGHT);
    if (!here && !there) continue;  // closed
    const bool stay = here && (!there || things.at(i).side_by_way || here->shift <= there->shift);
    apply(stay ? here.value() : there.value());
  }
  ObjectDataArray passed_along;
  if (!changed) return passed_along;

  const auto same = [](const auto & id) {
    return [&id](const auto & o) { return o.object.object_id == id; };
  };
  const auto now = rclcpp::Clock(RCL_ROS_TIME).now();
  for (const auto & thing : things) {
    const auto & id = thing.object.object.object_id;
    auto & targets = data.target_objects;
    auto & others = data.other_objects;
    if (const auto it = std::find_if(targets.begin(), targets.end(), same(id)); it != targets.end()) {
      *it = thing.object;
      continue;
    }
    const auto it = std::find_if(others.begin(), others.end(), same(id));
    if (it == others.end()) continue;
    if (thing.is_target) {
      passed_along.push_back(*it);
      others.erase(it);
      targets.push_back(thing.object);
      targets.back().last_seen = now;
    } else {
      *it = thing.object;
    }
  }
  return passed_along;
}

Targets decideTargets(
  AvoidancePlanningData & data, ObjectDataArray & stored_objects, const std::shared_ptr<LaneRuler> & ruler, const Point & ego_pos,
  const std::function<double(const Point &)> & way_at, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  Targets ret;
  ret.remembered = compensateLostTargetObjects(data, stored_objects, planner_data, parameters, ruler);
  ret.passed_along = passTogether(data, *ruler, ego_pos, way_at, planner_data, parameters);
  return ret;
}

ObjectDataArray getListed(const ObjectDataArray & targets, const std::vector<UUID> & remembered)
{
  ObjectDataArray ret;
  std::copy_if(targets.begin(), targets.end(), std::back_inserter(ret), [&](const auto & o) {
    return std::find(remembered.begin(), remembered.end(), o.object.object_id) == remembered.end();
  });
  return ret;
}

namespace
{
autoware_utils::MultiPolygon2d getPlaceArea(const Polygon2d & first, const double reach)
{
  namespace strategy = boost::geometry::strategy::buffer;
  autoware_utils::MultiPolygon2d area;
  boost::geometry::buffer(
    first, area, strategy::distance_symmetric<double>(reach), strategy::side_straight(), strategy::join_round(16),
    strategy::end_round(16), strategy::point_circle(16));
  return area;
}
}  // namespace

std::optional<Polygon2d> joinPlace(const Polygon2d & hull, const Polygon2d & first, const Polygon2d & outline, const double reach)
{
  if (outline.outer().empty()) return std::nullopt;
  // the boxes first: they are never further apart than what is in them, and most things are far from every place
  const auto box = boost::geometry::return_envelope<autoware_utils::Box2d>(outline);
  const auto first_box = boost::geometry::return_envelope<autoware_utils::Box2d>(first);
  if (boost::geometry::distance(box, first_box) > reach || boost::geometry::distance(outline, first) > reach) return std::nullopt;
  // edge by edge: the outline of a cluster may cross itself, and a line can be cut also then
  const autoware_utils::LineString2d edge(outline.outer().begin(), outline.outer().end());
  autoware_utils::MultiLineString2d near;
  boost::geometry::intersection(edge, getPlaceArea(first, reach), near);
  autoware_utils::MultiPoint2d all;
  for (const auto & p : hull.outer()) all.push_back(p);
  for (const auto & line : near) {
    for (const auto & p : line) all.push_back(p);
  }
  Polygon2d joined;
  boost::geometry::convex_hull(all, joined);
  return joined;
}

std::vector<size_t> seeAtPlaces(const std::vector<PlaceOutline *> & places, const Polygon2d & outline, const double reach)
{
  std::vector<size_t> seen;
  for (size_t i = 0; i < places.size(); ++i) {
    const auto joined = joinPlace(places.at(i)->hull, places.at(i)->first, outline, reach);
    if (!joined) continue;
    places.at(i)->hull = joined.value();
    seen.push_back(i);
  }
  return seen;
}

bool isWithinPlace(const Polygon2d & first, const Polygon2d & outline, const double reach)
{
  return std::all_of(outline.outer().begin(), outline.outer().end(), [&](const auto & p) {
    return boost::geometry::distance(p, first) <= reach;
  });
}

bool keepsRoomToWhoStands(
  const std::vector<double> & levels, const std::vector<double> & arc, const size_t first, const ObjectDataArray & gone_round,
  LaneRuler & ruler, const BehaviorPathPlannerParameters & vehicle, const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const size_t size = std::min(levels.size(), arc.size());
  if (size == 0) return true;
  std::vector<Flank> flanks;
  for (const auto & o : gone_round) {
    if (filtering_utils::isFasterThanStanding(o, parameters)) continue;
    const auto & outline = ruler.outline(o.object);
    if (outline.empty()) continue;
    const auto [low, high] =
      std::minmax_element(outline.begin(), outline.end(), [](const auto & a, const auto & b) { return a.l < b.l; });
    const auto i = std::min<size_t>(
      std::lower_bound(arc.begin(), arc.begin() + size, 0.5 * (low->s + high->s)) - arc.begin(), size - 1);
    const bool on_right = 0.5 * (low->l + high->l) < levels.at(i);
    const double room = getLeastRoom(o, parameters);
    for (const auto & q : outline) flanks.push_back({q.s, q.l, on_right, room, room});
  }
  const auto shortfall = getShortfall(levels, arc, first, flanks, vehicle);
  return std::all_of(shortfall.hard.begin(), shortfall.hard.end(), [](const double v) { return v <= 1.0e-3; });
}

ObjectDataArray getGoneRound(
  std::vector<UUID> & ids, const ObjectDataArray & passed_along, const AvoidancePlanningData & data, LaneRuler & ruler,
  const std::shared_ptr<const PlannerData> & planner_data)
{
  const auto is_person = [](const ObjectData & o) {
    return !filtering_utils::isVehicleTypeObject(o) && !filtering_utils::isUnknownTypeObject(o);
  };
  for (const auto & o : passed_along) {
    if (is_person(o) && std::find(ids.begin(), ids.end(), o.object.object_id) == ids.end()) {
      ids.push_back(o.object.object_id);
    }
  }
  ObjectDataArray ret;
  const auto is_behind = [&](const UUID & id) {
    for (const auto objects : {&data.target_objects, &data.other_objects}) {
      const auto it =
        std::find_if(objects->begin(), objects->end(), [&](const auto & o) { return o.object.object_id == id; });
      if (it == objects->end()) continue;
      const auto & outline = ruler.outline(it->object);
      if (!outline.empty() && std::all_of(outline.begin(), outline.end(), [&](const auto & q) {
            return q.s < -planner_data->parameters.base_link2rear;
          })) {
        return true;
      }
      ret.push_back(*it);
      return false;
    }
    return false;  // not on the list in this cycle: not known to be behind
  };
  ids.erase(std::remove_if(ids.begin(), ids.end(), is_behind), ids.end());
  return ret;
}

AvoidLine fillAdditionalInfo(const AvoidancePlanningData & data, const AvoidLine & line)
{
  AvoidLineArray ret{line};
  fillAdditionalInfoFromPoint(data, ret);
  return ret.front();
}

void fillAdditionalInfoFromPoint(const AvoidancePlanningData & data, AvoidLineArray & lines)
{
  if (lines.empty()) {
    return;
  }

  const auto & path = data.reference_path;
  const auto & arc = data.arclength_from_ego;

  // calc longitudinal
  for (auto & sl : lines) {
    sl.start_idx = autoware::motion_utils::findNearestIndex(path.points, sl.start.position);
    sl.start_longitudinal = arc.at(sl.start_idx);
    sl.end_idx = autoware::motion_utils::findNearestIndex(path.points, sl.end.position);
    sl.end_longitudinal = arc.at(sl.end_idx);
  }
}

void fillAdditionalInfoFromLongitudinal(const AvoidancePlanningData & data, AvoidLine & line)
{
  const auto & path = data.reference_path;
  const auto & arc = data.arclength_from_ego;

  line.start_idx = findPathIndexFromArclength(arc, line.start_longitudinal);
  line.start = path.points.at(line.start_idx).point.pose;
  line.end_idx = findPathIndexFromArclength(arc, line.end_longitudinal);
  line.end = path.points.at(line.end_idx).point.pose;
}

void fillAdditionalInfoFromLongitudinal(
  const AvoidancePlanningData & data, AvoidOutlines & outlines)
{
  for (auto & outline : outlines) {
    fillAdditionalInfoFromLongitudinal(data, outline.avoid_line);
    if (outline.return_line.has_value()) {
      fillAdditionalInfoFromLongitudinal(data, outline.return_line.value());
    }

    std::for_each(outline.middle_lines.begin(), outline.middle_lines.end(), [&](auto & line) {
      fillAdditionalInfoFromLongitudinal(data, line);
    });
  }
}

void fillAdditionalInfoFromLongitudinal(const AvoidancePlanningData & data, AvoidLineArray & lines)
{
  const auto & path = data.reference_path;
  const auto & arc = data.arclength_from_ego;

  for (auto & sl : lines) {
    sl.start_idx = findPathIndexFromArclength(arc, sl.start_longitudinal);
    sl.start = path.points.at(sl.start_idx).point.pose;
    sl.end_idx = findPathIndexFromArclength(arc, sl.end_longitudinal);
    sl.end = path.points.at(sl.end_idx).point.pose;
  }
}

AvoidLineArray combineRawShiftLinesWithUniqueCheck(
  const AvoidLineArray & base_lines, const AvoidLineArray & added_lines)
{
  // TODO(Horibe) parametrize
  const auto isSimilar = [](const AvoidLine & a, const AvoidLine & b) {
    using autoware_utils::calc_distance2d;
    if (calc_distance2d(a.start, b.start) > 1.0) {
      return false;
    }
    if (calc_distance2d(a.end, b.end) > 1.0) {
      return false;
    }
    if (std::abs(a.end_shift_length - b.end_shift_length) > 0.5) {
      return false;
    }
    return true;
  };
  const auto hasSameObjectId = [](const auto & a, const auto & b) {
    return a.object->object.object_id == b.object->object.object_id;
  };

  auto combined = base_lines;  // initialized
  for (const auto & added_line : added_lines) {
    bool skip = false;

    for (const auto & base_line : base_lines) {
      if (hasSameObjectId(added_line, base_line) && isSimilar(added_line, base_line)) {
        skip = true;
        break;
      }
    }
    if (!skip) {
      combined.push_back(added_line);
    }
  }

  return combined;
}

lanelet::ConstLanelets getAdjacentLane(
  const lanelet::ConstLanelet & current_lane,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters, const bool is_right_shift)
{
  const auto & rh = planner_data->route_handler;
  const auto & forward_distance = parameters->object_check_max_forward_distance;
  const auto & backward_distance = parameters->safety_check_backward_distance;
  const auto & vehicle_pose = planner_data->self_odometry->pose.pose;

  const auto ego_succeeding_lanes =
    rh->getLaneletSequence(current_lane, vehicle_pose, backward_distance, forward_distance);

  lanelet::ConstLanelets lanes{};

  const auto exist = [&lanes](const auto id) {
    const auto itr = std::find_if(
      lanes.begin(), lanes.end(), [&id](const auto & lane) { return lane.id() == id; });
    return itr != lanes.end();
  };

  for (const auto & lane : ego_succeeding_lanes) {
    const auto opt_left_lane = rh->getLeftLanelet(lane, true, false);
    if (!is_right_shift && opt_left_lane) {
      lanes.push_back(opt_left_lane.value());
    }

    const auto opt_right_lane = rh->getRightLanelet(lane, true, false);
    if (is_right_shift && opt_right_lane) {
      lanes.push_back(opt_right_lane.value());
    }

    const auto left_opposite_lanes = rh->getLeftOppositeLanelets(lane);
    if (!is_right_shift && !left_opposite_lanes.empty()) {
      lanes.push_back(left_opposite_lanes.front());

      for (const auto & prev_lane : rh->getPreviousLanelets(left_opposite_lanes.front())) {
        if (!exist(prev_lane.id())) {
          lanes.push_back(prev_lane);
        }
      }
    }

    const auto right_opposite_lanes = rh->getRightOppositeLanelets(lane);
    if (is_right_shift && !right_opposite_lanes.empty()) {
      lanes.push_back(right_opposite_lanes.front());

      for (const auto & prev_lane : rh->getPreviousLanelets(right_opposite_lanes.front())) {
        if (!exist(prev_lane.id())) {
          lanes.push_back(prev_lane);
        }
      }
    }
  }

  // NERO_SOA_FIX_10890=1: port of upstream #10890: index loop instead of the range-for that push_back()s into the vector it
  // walks (iterator invalidation, UB). Unset = the car (the range-for).
  static const bool fix_10890 = [] {
    const char * v = std::getenv("NERO_SOA_FIX_10890");
    return v != nullptr && std::atoi(v) > 0;
  }();
  // NERO_SOA_FIX_11106=1: port of upstream #11106 (on top of #10890; either switch leaves the range-for): only the lanes
  // collected above get their next lanes (the size is fixed before the loop), not the next lanes' next lanes as well.
  static const bool fix_11106 = [] {
    const char * v = std::getenv("NERO_SOA_FIX_11106");
    return v != nullptr && std::atoi(v) > 0;
  }();
  if (fix_10890 || fix_11106) {
    const auto lanes_size = lanes.size();
    for (std::size_t i = 0; i < (fix_11106 ? lanes_size : lanes.size()); ++i) {
      const auto & lane = lanes[i];
      for (const auto & next_lane : rh->getNextLanelets(lane)) {
        if (!exist(next_lane.id())) {
          lanes.push_back(next_lane);
        }
      }
    }
    return lanes;
  }

  for (const auto & lane : lanes) {
    for (const auto & next_lane : rh->getNextLanelets(lane)) {
      if (!exist(next_lane.id())) {
        lanes.push_back(next_lane);
      }
    }
  }

  return lanes;
}

std::vector<ExtendedPredictedObject> getSafetyCheckTargetObjects(
  const AvoidancePlanningData & data, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters, const bool has_left_shift,
  const bool has_right_shift, DebugData & debug, const ObjectDataArray & passed_along, const ObjectDataArray & gone_round)
{
  const auto & p = parameters;
  const auto check_right_lanes =
    (has_right_shift && p->check_shift_side_lane) || (has_left_shift && p->check_other_side_lane);
  const auto check_left_lanes =
    (has_left_shift && p->check_shift_side_lane) || (has_right_shift && p->check_other_side_lane);

  std::vector<ExtendedPredictedObject> target_objects;

  const auto time_horizon = std::max(
    parameters->ego_predicted_path_params.time_horizon_for_front_object,
    parameters->ego_predicted_path_params.time_horizon_for_rear_object);

  const auto append = [&](const auto & objects) {
    std::for_each(objects.objects.begin(), objects.objects.end(), [&](const auto & object) {
      target_objects.push_back(utils::path_safety_checker::transform(
        object, time_horizon, parameters->ego_predicted_path_params.time_resolution));
    });
  };

  const auto to_predicted_objects = [&parameters](const auto & objects) {
    PredictedObjects ret{};
    std::for_each(objects.begin(), objects.end(), [&ret, &parameters](const auto & object) {
      if (filtering_utils::isSafetyCheckTargetObjectType(object.object, parameters)) {
        // check only moving objects
        if (filtering_utils::isMovingObject(object, parameters) || !object.is_parked) {
          ret.objects.push_back(object.object);
        }
      }
    });
    return ret;
  };

  auto watched = data.other_objects;
  for (const auto & thing : passed_along) {
    if (std::none_of(data.other_objects.begin(), data.other_objects.end(), [&](const auto & o) {
          return o.object.object_id == thing.object.object_id;
        })) {
      watched.push_back(thing);
    }
  }
  watched.erase(
    std::remove_if(
      watched.begin(), watched.end(),
      [&](const auto & o) {
        return std::any_of(gone_round.begin(), gone_round.end(), [&](const auto & g) {
          return g.object.object_id == o.object.object_id && !filtering_utils::isFasterThanStanding(g, parameters);
        });
      }),
    watched.end());

  const auto unavoidable_objects = [&data]() {
    ObjectDataArray ret;
    std::for_each(data.target_objects.begin(), data.target_objects.end(), [&](const auto & object) {
      if (!object.is_avoidable) {
        ret.push_back(object);
      }
    });
    return ret;
  }();

  lanelet::ConstLanelet closest_lanelet;
  const auto & ego_pose = planner_data->self_odometry->pose.pose;
  if (!nero_geom_fast::getClosestLanelet(
        data.current_lanelets, ego_pose, &closest_lanelet)) {
    return {};
  }

  const auto is_moving = [&parameters](const auto & object) {
    const auto & object_twist = object.kinematics.initial_twist_with_covariance.twist;
    const auto object_vel_norm = std::hypot(object_twist.linear.x, object_twist.linear.y);
    const auto object_parameter =
      parameters->object_parameters.at(utils::getHighestProbLabel(object.classification));
    return object_vel_norm > object_parameter.moving_speed_threshold;
  };

  const auto filter =
    [&is_moving](const auto & object, const auto & lanelet, [[maybe_unused]] const auto unused) {
      // filter by yaw deviation only when the object is moving because the head direction is not
      // reliable while object is stopping.
      const auto yaw_threshold = is_moving(object) ? M_PI_2 : M_PI;
      return utils::path_safety_checker::isCentroidWithinLanelet(object, lanelet, yaw_threshold);
    };

  // check right lanes
  if (check_right_lanes) {
    const auto check_lanes = getAdjacentLane(closest_lanelet, planner_data, p, true);

    if (p->check_other_object) {
      const auto [targets, others] = utils::path_safety_checker::separateObjectsByLanelets(
        to_predicted_objects(watched), check_lanes, filter);
      append(targets);
    }

    if (p->check_unavoidable_object) {
      const auto [targets, others] = utils::path_safety_checker::separateObjectsByLanelets(
        to_predicted_objects(unavoidable_objects), check_lanes, filter);
      append(targets);
    }

    debug.safety_check_lanes.insert(
      debug.safety_check_lanes.end(), check_lanes.begin(), check_lanes.end());
  }

  // check left lanes
  if (check_left_lanes) {
    const auto check_lanes = getAdjacentLane(closest_lanelet, planner_data, p, false);

    if (p->check_other_object) {
      const auto [targets, others] = utils::path_safety_checker::separateObjectsByLanelets(
        to_predicted_objects(watched), check_lanes, filter);
      append(targets);
    }

    if (p->check_unavoidable_object) {
      const auto [targets, others] = utils::path_safety_checker::separateObjectsByLanelets(
        to_predicted_objects(unavoidable_objects), check_lanes, filter);
      append(targets);
    }

    debug.safety_check_lanes.insert(
      debug.safety_check_lanes.end(), check_lanes.begin(), check_lanes.end());
  }

  // check current lanes
  if (p->check_current_lane) {
    const auto check_lanes = data.current_lanelets;

    if (p->check_other_object) {
      const auto [targets, others] = utils::path_safety_checker::separateObjectsByLanelets(
        to_predicted_objects(watched), check_lanes, filter);
      append(targets);
    }

    if (p->check_unavoidable_object) {
      const auto [targets, others] = utils::path_safety_checker::separateObjectsByLanelets(
        to_predicted_objects(unavoidable_objects), check_lanes, filter);
      append(targets);
    }

    debug.safety_check_lanes.insert(
      debug.safety_check_lanes.end(), check_lanes.begin(), check_lanes.end());
  }

  // whom the way goes round and who moves, each once
  for (const auto & o : gone_round) {
    if (
      filtering_utils::isFasterThanStanding(o, parameters) &&
      filtering_utils::isSafetyCheckTargetObjectType(o.object, parameters) &&
      std::none_of(target_objects.begin(), target_objects.end(), [&](const auto & t) { return t.uuid == o.object.object_id; })) {
      PredictedObjects one;
      one.objects.push_back(o.object);
      append(one);
    }
  }

  return target_objects;
}

std::pair<PredictedObjects, PredictedObjects> separateObjectsByPath(
  const PathWithLaneId & reference_path, const PathWithLaneId & spline_path,
  const std::shared_ptr<const PlannerData> & planner_data, const AvoidancePlanningData & data,
  const std::shared_ptr<AvoidanceParameters> & parameters,
  const double object_check_forward_distance, DebugData & debug)
{
  PredictedObjects target_objects;
  PredictedObjects other_objects;

  if (reference_path.points.empty() || spline_path.points.empty()) {
    return std::make_pair(target_objects, other_objects);
  }

  double max_offset = 0.0;
  for (const auto & object_parameter : parameters->object_parameters) {
    const auto p = object_parameter.second;
    const auto lateral_hard_margin =
      std::max(p.lateral_hard_margin, p.lateral_hard_margin_for_parked_vehicle);
    const auto offset =
      2.0 * p.envelope_buffer_margin + lateral_hard_margin + p.lateral_soft_margin;
    max_offset = std::max(max_offset, offset);
  }

  const auto detection_area =
    createVehiclePolygon(planner_data->parameters.vehicle_info, max_offset);
  const auto ego_idx = planner_data->findEgoIndex(reference_path.points);
  const auto arc_length_array =
    utils::calcPathArcLengthArray(reference_path, 0L, reference_path.points.size(), 0.0);

  const auto points_size = std::min(reference_path.points.size(), spline_path.points.size());

  std::vector<Polygon2d> detection_areas;
  Pose p_reference_ego_front = reference_path.points.front().point.pose;
  Pose p_spline_ego_front = spline_path.points.front().point.pose;
  double next_longitudinal_distance = parameters->resample_interval_for_output;
  const auto offset = arc_length_array.at(ego_idx);
  for (size_t i = 0; i < points_size; ++i) {
    if (arc_length_array.at(i) > object_check_forward_distance + offset) {
      break;
    }

    if (arc_length_array.at(i) < next_longitudinal_distance) {
      continue;
    }

    const auto & p_reference_ego_back = reference_path.points.at(i).point.pose;
    const auto & p_spline_ego_back = spline_path.points.at(i).point.pose;

    detection_areas.push_back(createOneStepPolygon(
      p_reference_ego_front, p_reference_ego_back, p_spline_ego_front, p_spline_ego_back,
      detection_area));

    p_reference_ego_front = p_reference_ego_back;
    p_spline_ego_front = p_spline_ego_back;

    next_longitudinal_distance += parameters->resample_interval_for_output;
  }

  std::for_each(detection_areas.begin(), detection_areas.end(), [&](const auto & detection_area) {
    debug.detection_areas.push_back(toMsg(detection_area, data.reference_pose.position.z));
  });

  // most things are nowhere near most pieces of the path: the box round it says so, without the outline
  std::vector<autoware_utils::Box2d> detection_boxes;
  detection_boxes.reserve(detection_areas.size());
  for (const auto & detection_area : detection_areas) {
    detection_boxes.push_back(boost::geometry::return_envelope<autoware_utils::Box2d>(detection_area));
  }

  const auto within_detection_area = [&](const auto & obj_polygon) {
    const auto obj_box = boost::geometry::return_envelope<autoware_utils::Box2d>(obj_polygon);
    for (size_t i = 0; i < detection_areas.size(); ++i) {
      if (boost::geometry::disjoint(obj_box, detection_boxes.at(i))) continue;
      if (!boost::geometry::disjoint(obj_polygon, detection_areas.at(i))) {
        return true;
      }
    }

    return false;
  };

  const auto & objects = planner_data->dynamic_object->objects;
  std::for_each(objects.begin(), objects.end(), [&](const auto & object) {
    const auto obj_polygon = autoware_utils::to_polygon2d(object);
    if (!within_detection_area(obj_polygon)) {
      other_objects.objects.push_back(object);
    } else {
      target_objects.objects.push_back(object);
    }
  });

  return std::make_pair(target_objects, other_objects);
}

DrivableLanes generateNotExpandedDrivableLanes(const lanelet::ConstLanelet & lanelet)
{
  DrivableLanes current_drivable_lanes;
  current_drivable_lanes.left_lane = lanelet;
  current_drivable_lanes.right_lane = lanelet;

  return current_drivable_lanes;
}

DrivableLanes generateExpandedDrivableLanes(
  const lanelet::ConstLanelet & lanelet, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters)
{
  const auto & route_handler = planner_data->route_handler;

  DrivableLanes current_drivable_lanes;
  current_drivable_lanes.left_lane = lanelet;
  current_drivable_lanes.right_lane = lanelet;

  if (parameters->use_lane_type == "current_lane") {
    return current_drivable_lanes;
  }

  const auto use_opposite_lane = parameters->use_lane_type == "opposite_direction_lane";

  // 1. get left/right side lanes
  const auto update_left_lanelets = [&](const lanelet::ConstLanelet & target_lane) {
    const auto all_left_lanelets =
      route_handler->getAllLeftSharedLinestringLanelets(target_lane, use_opposite_lane, true);
    if (!all_left_lanelets.empty()) {
      current_drivable_lanes.left_lane = all_left_lanelets.back();  // leftmost lanelet
      pushUniqueVector(
        current_drivable_lanes.middle_lanes,
        lanelet::ConstLanelets(all_left_lanelets.begin(), all_left_lanelets.end() - 1));
    }
  };
  const auto update_right_lanelets = [&](const lanelet::ConstLanelet & target_lane) {
    const auto all_right_lanelets =
      route_handler->getAllRightSharedLinestringLanelets(target_lane, use_opposite_lane, true);
    if (!all_right_lanelets.empty()) {
      current_drivable_lanes.right_lane = all_right_lanelets.back();  // rightmost lanelet
      pushUniqueVector(
        current_drivable_lanes.middle_lanes,
        lanelet::ConstLanelets(all_right_lanelets.begin(), all_right_lanelets.end() - 1));
    }
  };

  update_left_lanelets(lanelet);
  update_right_lanelets(lanelet);

  // 2.1 when there are multiple lanes whose previous lanelet is the same
  const auto get_next_lanes_from_same_previous_lane =
    [&route_handler](const lanelet::ConstLanelet & lane) {
      // get previous lane, and return false if previous lane does not exist
      lanelet::ConstLanelets prev_lanes;
      if (!route_handler->getPreviousLaneletsWithinRoute(lane, &prev_lanes)) {
        return lanelet::ConstLanelets{};
      }

      lanelet::ConstLanelets next_lanes;
      for (const auto & prev_lane : prev_lanes) {
        const auto next_lanes_from_prev = route_handler->getNextLanelets(prev_lane);
        pushUniqueVector(next_lanes, next_lanes_from_prev);
      }
      return next_lanes;
    };

  const auto next_lanes_for_right =
    get_next_lanes_from_same_previous_lane(current_drivable_lanes.right_lane);
  const auto next_lanes_for_left =
    get_next_lanes_from_same_previous_lane(current_drivable_lanes.left_lane);

  // 2.2 look for neighbor lane recursively, where end line of the lane is connected to end line
  // of the original lane
  const auto update_drivable_lanes =
    [&](const lanelet::ConstLanelets & next_lanes, const bool is_left) {
      for (const auto & next_lane : next_lanes) {
        const auto & edge_lane =
          is_left ? current_drivable_lanes.left_lane : current_drivable_lanes.right_lane;
        if (next_lane.id() == edge_lane.id()) {
          continue;
        }

        const auto & left_lane = is_left ? next_lane : edge_lane;
        const auto & right_lane = is_left ? edge_lane : next_lane;
        if (!isEndPointsConnected(left_lane, right_lane)) {
          continue;
        }

        if (is_left) {
          current_drivable_lanes.left_lane = next_lane;
        } else {
          current_drivable_lanes.right_lane = next_lane;
        }

        const auto & middle_lanes = current_drivable_lanes.middle_lanes;
        const auto has_same_lane = std::any_of(
          middle_lanes.begin(), middle_lanes.end(),
          [&edge_lane](const auto & lane) { return lane.id() == edge_lane.id(); });

        if (!has_same_lane) {
          if (is_left) {
            if (current_drivable_lanes.right_lane.id() != edge_lane.id()) {
              current_drivable_lanes.middle_lanes.push_back(edge_lane);
            }
          } else {
            if (current_drivable_lanes.left_lane.id() != edge_lane.id()) {
              current_drivable_lanes.middle_lanes.push_back(edge_lane);
            }
          }
        }

        return true;
      }
      return false;
    };

  const auto expand_drivable_area_recursively =
    [&](const lanelet::ConstLanelets & next_lanes, const bool is_left) {
      // NOTE: set max search num to avoid infinity loop for drivable area expansion
      constexpr size_t max_recursive_search_num = 3;
      for (size_t i = 0; i < max_recursive_search_num; ++i) {
        const bool is_update_kept = update_drivable_lanes(next_lanes, is_left);
        if (!is_update_kept) {
          break;
        }
        if (i == max_recursive_search_num - 1) {
          RCLCPP_DEBUG(
            rclcpp::get_logger(logger_namespace), "Drivable area expansion reaches max iteration.");
        }
      }
    };
  expand_drivable_area_recursively(next_lanes_for_right, false);
  expand_drivable_area_recursively(next_lanes_for_left, true);

  // 3. update again for new left/right lanes
  update_left_lanelets(current_drivable_lanes.left_lane);
  update_right_lanelets(current_drivable_lanes.right_lane);

  // 4. compensate that current_lane is in either of left_lane, right_lane or middle_lanes.
  if (
    current_drivable_lanes.left_lane.id() != lanelet.id() &&
    current_drivable_lanes.right_lane.id() != lanelet.id()) {
    current_drivable_lanes.middle_lanes.push_back(lanelet);
  }

  return current_drivable_lanes;
}

double calcDistanceToAvoidStartLine(
  const lanelet::ConstLanelets & lanelets, const std::shared_ptr<AvoidanceParameters> & parameters,
  const std::optional<double> distance_to_red_traffic)
{
  if (lanelets.empty()) {
    return std::numeric_limits<double>::lowest();
  }

  double distance_to_return_dead_line = std::numeric_limits<double>::lowest();

  // dead line stop factor(traffic light)
  if (parameters->enable_dead_line_for_traffic_light) {
    if (distance_to_red_traffic.has_value()) {
      distance_to_return_dead_line = std::max(
        distance_to_return_dead_line,
        distance_to_red_traffic.value() + parameters->dead_line_buffer_for_traffic_light);
    }
  }

  return distance_to_return_dead_line;
}

double calcDistanceToReturnDeadLine(
  const lanelet::ConstLanelets & lanelets, const PathWithLaneId & path,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters,
  const std::optional<double> distance_to_red_traffic, const bool is_allowed_goal_modification)
{
  if (lanelets.empty()) {
    return std::numeric_limits<double>::max();
  }

  double distance_to_return_dead_line = std::numeric_limits<double>::max();

  // dead line stop factor(traffic light)
  if (parameters->enable_dead_line_for_traffic_light) {
    if (distance_to_red_traffic.has_value()) {
      distance_to_return_dead_line = std::min(
        distance_to_return_dead_line,
        distance_to_red_traffic.value() - parameters->dead_line_buffer_for_traffic_light);
    }
  }

  // dead line for goal
  if (!is_allowed_goal_modification && parameters->enable_dead_line_for_goal) {
    if (planner_data->route_handler->isInGoalRouteSection(lanelets.back())) {
      const auto & ego_pos = planner_data->self_odometry->pose.pose.position;
      const auto to_goal_distance =
        nero_mu::calcSignedArcLength(path.points, ego_pos, path.points.size() - 1);
      distance_to_return_dead_line = std::min(
        distance_to_return_dead_line, to_goal_distance - parameters->dead_line_buffer_for_goal);
    }
  }

  return distance_to_return_dead_line;
}

double calcErrorEclipseLongRadius(const PoseWithCovariance & pose)
{
  Eigen::Matrix2d xy_covariance;
  const auto cov = pose.covariance;
  xy_covariance(0, 0) = cov[0 * 6 + 0];
  xy_covariance(0, 1) = cov[0 * 6 + 1];
  xy_covariance(1, 0) = cov[1 * 6 + 0];
  xy_covariance(1, 1) = cov[1 * 6 + 1];

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigensolver(xy_covariance);

  return std::sqrt(eigensolver.eigenvalues()(1));
}

// NERO_SOA_ABLC_HANDOFF (mainlane): see utils.hpp
double nero_ablc_handoff_hold()
{
  static const double hold = [] {
    const char * v = std::getenv("NERO_SOA_ABLC_HANDOFF");
    const double h = v != nullptr ? std::atof(v) : -1.0;
    if (h > 0.0) {
      std::fprintf(stderr, "[NERO_SOA] ablc_handoff=%.2f\n", h);
    }
    return h;
  }();
  return hold;
}

namespace
{
std::mutex nero_ablc_claim_mutex;
std::unordered_map<std::string, double> nero_ablc_claims;  // object id -> last claim time [s]
}  // namespace

void nero_ablc_claim(const std::vector<std::string> & ids, const double now_s)
{
  if (nero_ablc_handoff_hold() <= 0.0) {
    return;
  }
  std::lock_guard<std::mutex> lock(nero_ablc_claim_mutex);
  for (const auto & id : ids) {
    nero_ablc_claims[id] = now_s;
  }
  if (nero_ablc_claims.size() > 64) {
    for (auto it = nero_ablc_claims.begin(); it != nero_ablc_claims.end();) {
      it = (now_s - it->second > 10.0 || now_s < it->second) ? nero_ablc_claims.erase(it) : std::next(it);
    }
  }
}

bool nero_ablc_claim_any(const double now_s)
{
  const double hold = nero_ablc_handoff_hold();
  if (hold <= 0.0) {
    return false;
  }
  std::lock_guard<std::mutex> lock(nero_ablc_claim_mutex);
  for (const auto & [id, t] : nero_ablc_claims) {
    if (now_s >= t && now_s - t <= hold) return true;
  }
  return false;
}

bool nero_ablc_claimed(const std::string & id, const double now_s)
{
  const double hold = nero_ablc_handoff_hold();
  if (hold <= 0.0) {
    return false;
  }
  std::lock_guard<std::mutex> lock(nero_ablc_claim_mutex);
  const auto it = nero_ablc_claims.find(id);
  return it != nero_ablc_claims.end() && now_s >= it->second && now_s - it->second <= hold;
}
}  // namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance
