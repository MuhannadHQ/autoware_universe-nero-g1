// Copyright 2021-2023 Tier IV, Inc.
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

#include "autoware/behavior_path_planner/behavior_path_planner_node.hpp"

#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/motion_utils/trajectory/conversion.hpp"
#include "autoware/motion_utils/trajectory/trajectory.hpp"  // NERO_PARK_HAZARD

// NERO_BPP_PARK_PAST (izpark 2026-11-29)
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/math/normalization.hpp>
#include <boost/geometry/algorithms/distance.hpp>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>

#include <autoware_utils/ros/update_param.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>

#include <autoware_internal_debug_msgs/msg/string_stamped.hpp>
#include <tier4_planning_msgs/msg/path_change_module_id.hpp>

#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

namespace autoware::behavior_path_planner
{
// ---- NERO_PLANNER_MAP_EAGER (firsttrip_1124, 2026-11-24) ---------------------------------------------------------------
// The route handler (the lane map deserialised + three Lanelet2 routing graphs: 5 s on the DGX, 12-15 s on the car's Orin
// with the dense Izdihar lanelets) is built by upstream only once a route exists, so the first route after every Autoware
// start paid it, in three planners in a row (~40 s of "Autonomous not available" on the car). With NERO_PLANNER_MAP_EAGER=1
// the first lane map is also handed, when it arrives, to a thread at SCHED_IDLE priority that builds the same
// route handler from it: it only uses CPU nothing else wants, so it never delays localization, perception or the mission
// planner. Upstream's own build point stays: it takes the warm-up's result when that is finished for the same map message,
// else it builds now, on demand, exactly as upstream (a route that comes during the warm-up waits as it does today).
// Unset / 0 = upstream.
struct NeroMapWarmUp
{
  std::mutex m;
  int32_t stamp_sec{0};
  uint32_t stamp_nanosec{0};
  size_t size{0};
  std::shared_ptr<route_handler::RouteHandler> rh;
  std::chrono::steady_clock::time_point t0;
  double sec{0.0};
  bool done{false};
  // v3 (firsttrip, NeroStation 2026-11-24): the thread is owned here and joined, never detached. A detached warm-up still
  // building when Autoware stopped ran on into process exit, where exit() destroys Lanelet2's static data under it: SIGSEGV
  // in RoutingGraph::build / GenericTrafficRules::canPass (sim, Autoware stopped 2 s after the map arrived). The build cannot
  // be interrupted, so the node's destruction waits for it to finish, as a stop during upstream's own on-demand build waits
  // for that callback. The node is the only owner of this state; the thread uses it through a raw pointer until joined.
  std::thread th;
  std::atomic<bool> running{false};
  rclcpp::Logger logger{rclcpp::get_logger("nero_planner_map_eager")};
  ~NeroMapWarmUp()
  {
    if (!th.joinable()) {
      return;
    }
    const auto tw = std::chrono::steady_clock::now();
    const bool was_running = running.load();
    if (was_running) {
      RCLCPP_WARN(
        logger,
        "[NERO_PLANNER_MAP_EAGER] stopping %.1f s into the warm-up: waiting for it to finish (it cannot be interrupted)",
        std::chrono::duration<double>(tw - t0).count());
    }
    // v4: while the process is shutting down (Autoware stopped), wait at most 3 s. A build still running then would hold
    // the container past ros2 launch's 5 s SIGTERM (on the Orin a whole build takes 10-15 s); the process is ending anyway,
    // so it ends now, without exit()'s static destructors (the ones that crashed under a running build). A node unloaded
    // from a running container (rclcpp still ok) waits for the build instead.
    if (was_running && !rclcpp::ok()) {
      while (running.load() && std::chrono::steady_clock::now() - tw < std::chrono::seconds(3)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      if (running.load()) {
        RCLCPP_WARN(
          logger,
          "[NERO_PLANNER_MAP_EAGER] warm-up still building 3 s after the stop: the process ends now (std::_Exit(0)), "
          "without the static destructors a running build would crash on");
        std::fflush(nullptr);
        std::_Exit(0);
      }
    }
    th.join();
    if (was_running) {
      RCLCPP_INFO(
        logger, "[NERO_PLANNER_MAP_EAGER] warm-up finished, the stop waited %.1f s",
        std::chrono::duration<double>(std::chrono::steady_clock::now() - tw).count());
    }
  }
};

namespace
{
bool nero_planner_map_eager()
{
  static const bool on = []() {
    const char * e = std::getenv("NERO_PLANNER_MAP_EAGER");
    return e != nullptr && std::strcmp(e, "1") == 0;
  }();
  return on;
}

std::shared_ptr<NeroMapWarmUp> nero_map_warm_up(
  const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr & msg, const rclcpp::Logger & logger)
{
  auto st = std::make_shared<NeroMapWarmUp>();
  st->stamp_sec = msg->header.stamp.sec;
  st->stamp_nanosec = msg->header.stamp.nanosec;
  st->size = msg->data.size();
  st->t0 = std::chrono::steady_clock::now();
  st->logger = logger;
  st->running = true;
  NeroMapWarmUp * const w = st.get();  // joined in ~NeroMapWarmUp before st goes, so a raw pointer is safe
  try {
    st->th = std::thread([w, msg, logger]() {
    struct Running
    {
      std::atomic<bool> & r;
      ~Running() { r = false; }
    } running_guard{w->running};
    sched_param p{};
    p.sched_priority = 0;
    if (pthread_setschedparam(pthread_self(), SCHED_IDLE, &p) != 0) {
      setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)), 19);
    }
    std::shared_ptr<route_handler::RouteHandler> rh;
    try {
      rh = std::make_shared<route_handler::RouteHandler>(*msg);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger, "[NERO_PLANNER_MAP_EAGER] warm-up failed (%s): built on demand instead", e.what());
    }
    const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - w->t0).count();
    {
      std::lock_guard<std::mutex> lk(w->m);
      if (w->stamp_sec == -1) {
        return;  // the planner built its own on demand meanwhile: this one is dropped here
      }
      w->rh = rh;
      w->sec = sec;
      w->done = true;
    }
    if (rh) {
      RCLCPP_INFO(
        logger, "[NERO_PLANNER_MAP_EAGER] route handler built at map arrival in %.1f s (idle priority, before any route)",
        sec);
    }
  });
  } catch (const std::system_error & e) {
    st->running = false;
    st->stamp_sec = -1;  // no warm-up: the planner builds on demand, as upstream
    RCLCPP_ERROR(logger, "[NERO_PLANNER_MAP_EAGER] warm-up thread not started (%s): built on demand", e.what());
  }
  return st;
}

// The warm-up's route handler for this map message if it is finished (handed out once), else nullptr (logged).
// NERO_BPP_PARK_PAST=<R m> (nero, izpark 2026-11-29, Ahmed: "keep right coming up to the parking spot then just reverse
// into it first try"): a route whose goal lies off the lanes inside a parking lot, in a spot that faces the street (nose
// to it): lane driving ends PAST the spot instead of beside it, at R * tan(turn / 2) beyond where the spot's axis
// crosses the centre line of the route's last lane (turn = the heading change into the spot), heading along the lane.
// From that stop the freespace planner reverses in with ONE arc of radius ~R and a straight along the spot's axis
// (NERO_FREESPACE_ONE_MOVE). Upstream ends lane driving at the goal's projection (beside the spot): the car then needed
// a forward swing or a creep past the spot first (2025-10-25 at Alfalah: 3 gear changes, 41 s). Only this node's copy of
// the route changes (the mission planner, the scenario selector and the freespace planner keep the spot as the goal).
// Unset = upstream.
// NERO_BPP_PARK_PAST=<R m>[,<straight m>,<side m>]: when the spot lies so close to the lane that the straight into it
// would be shorter than <straight> (default 2.0 m: the controller smooths curvature over ~1.5 m and keeps turning on a
// shorter one: 12 deg crooked in the sim), the stop is also moved up to <side> metres (default 0.8) across the own lane
// AWAY from the spot, as a driver swings out before reversing in (still inside the lane; the goal planner's fixed goal
// connects the path to it).
// <lead m> (4th, default 0): a straight the reverse starts with before its arc (the stop moves that much further past):
// the MPC takes curvature from points 1.5 m either side, cut short at a trajectory's start, so a reverse that starts ON
// its arc over-rotates (9 deg in the sim); with a lead straight the smoothing is even on both ends of the arc.
// NERO_PARK_SPOT_OFFLANE=1 (nero, izpark-2 2026-12-11): a position inside a registered parking spot (a parking_space
// linestring tagged nero_spot=<name>, added by tools/parking/add_parking_spot.py) counts as OFF the lanes, even where a
// lanelet covers it. The car's lanelets e72 (12-09) widened the street at the Izdihar home spot to 6.9 m: lane 2185223 now
// covers the spot pose (its edge 0.54 m behind base_link; e40 had it 1.75 m in front), so upstream took "in the spot"
// and "goal = the spot" for lane positions: no PARKING scenario, no park and no pull-out. Only registered spots count;
// nothing else changes. Unset = upstream.
bool nero_park_spot_offlane_on()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_PARK_SPOT_OFFLANE");
    return v && *v && std::string(v) != "0";
  }();
  return on;
}
bool nero_in_registered_spot(const lanelet::LaneletMapConstPtr & map, const double x, const double y)
{
  if (!nero_park_spot_offlane_on() || !map) return false;
  static std::mutex mtx;
  static const lanelet::LaneletMap * cached = nullptr;
  static std::vector<lanelet::BasicPolygon2d> spots;
  std::lock_guard<std::mutex> lock(mtx);
  if (cached != map.get()) {
    cached = map.get();
    spots.clear();
    for (const auto & ls : lanelet::utils::query::getAllParkingSpaces(map)) {
      if (!ls.hasAttribute("nero_spot")) continue;
      lanelet::ConstPolygon3d poly;
      if (!lanelet::utils::lineStringWithWidthToPolygon(ls, &poly)) continue;
      spots.push_back(lanelet::utils::to2D(poly).basicPolygon());
    }
  }
  const lanelet::BasicPoint2d p(x, y);
  for (const auto & s : spots) {
    if (boost::geometry::distance(s, p) < 1e-6) return true;
  }
  return false;
}

// NERO_BPP_EXIT_RUN=<m> (nero, izpark-4 2026-12-13; DELIVERY 12-11 open item 1): upstream runs this planner only in the
// LANE DRIVING scenario. A robot that leaves a parking spot after an Autoware start (the car sits in its home spot, in
// PARKING) therefore runs lane driving for the first time only once the parking move is over: behavior_velocity_planner
// and motion_velocity_planner build their route handlers on their first cycle (4.3 s + 4.4 s in the sim, ~2x on the
// car's Orin), so the robot stood 7.8-10.6 s at the end of the move with no trajectory (and an MRM for the timeout). With
// the switch it also runs in PARKING on a route out of a registered spot (start inside it, goal not; needs
// NERO_PARK_SPOT_OFFLANE=1) once the robot is farther than <m> from the route's start (> start_planner's th_arrived_distance
// 1.0 m, so start_planner is never requested from the spot): lane driving warms up during the move and its plan is there
// for the scenario selector's take-over (NERO_SCSEL_EXIT_ROLL). Its output is not used while the selector stays in PARKING.
// Unset / 0 = upstream.
double nero_bpp_exit_run_m()
{
  static const double d = [] {
    const char * v = std::getenv("NERO_BPP_EXIT_RUN");
    if (!v || !*v) return 0.0;
    const double x = std::atof(v);
    return (x >= 1.1 && x <= 20.0) ? x : 0.0;  // > start_planner th_arrived_distance 1.0
  }();
  return d;
}

struct NeroParkPast
{
  double r = 0.0, straight = 2.0, side = 0.8, lead = 0.0;
};
const NeroParkPast & nero_park_past()
{
  static const NeroParkPast p = [] {
    NeroParkPast q;
    const char * v = std::getenv("NERO_BPP_PARK_PAST");
    if (!v || !*v) return q;
    double a[4] = {0.0, 2.0, 0.8, 0.0};
    const int n = std::sscanf(v, "%lf,%lf,%lf,%lf", &a[0], &a[1], &a[2], &a[3]);
    if (n < 1 || a[0] < 0.5 || a[0] > 10.0 || a[1] < 0.0 || a[1] > 5.0 || a[2] < 0.0 || a[2] > 2.0 || a[3] < 0.0 ||
        a[3] > 5.0) {
      return q;
    }
    q.lead = a[3];
    q.r = a[0];
    q.straight = a[1];
    q.side = a[2];
    return q;
  }();
  return p;
}
double nero_park_past_r() { return nero_park_past().r; }

// NERO_PARK_SWING=<R m>,<end straight m>,<gap s>,<km/h> (nero, izpark-6 2026-12-13; Ahmed ~17:00: "coming from north to
// south it should go into the opposite a little past the parking spot then back up into it"): with NERO_BPP_PARK_PAST, a
// spot that lies across the OPPOSITE lane (the route's last lane's left opposite neighbour sits between it and the spot:
// at Izdihar home coming from the north on 2185222, the spot at 2185223's far kerb) is parked like a human driver does
// it: lane driving stops BEFORE the spot in its own lane (S0), the parking planner swings forward across into the
// opposite lane to P = the stop the spot's own lane would get from NERO_BPP_PARK_PAST, mirrored (a little past the spot,
// swung away from it, heading the robot's way), and reverses into the spot from there: the reverse never crosses a lane.
// S0 = where a symmetric S of two arcs of radius <R> plus <end straight> ends exactly on P, on the last lane's centre line.
// <gap s> and <km/h> are the parking planner's (freespace_planner: the crossing's gap rule and the swing's speed). The
// spot on the road's own side (from the south) is unchanged. Unset = NERO_BPP_PARK_PAST's stop past the spot in the
// route's last lane (izpark_1213).
// 5th field <lead m> (izpark-12 2026-12-14): the lead of P past the spot for the swing alone (NERO_BPP_PARK_PAST's 4th value
// keeps moving the stop past the spot on the spot's own lane); absent = NERO_BPP_PARK_PAST's lead (as before). freespace_planner
// reads the same field for P.
struct NeroParkSwing
{
  bool on = false;
  double r = 4.0, end = 1.0, gap = 12.0, kmh = 5.4, lead = -1.0;  // lead < 0: NERO_BPP_PARK_PAST's
};
const NeroParkSwing & nero_park_swing()
{
  static const NeroParkSwing p = [] {
    NeroParkSwing q;
    const char * v = std::getenv("NERO_PARK_SWING");
    if (!v || !*v || std::string(v) == "0") return q;
    double a[5] = {4.0, 1.0, 12.0, 5.4, -1.0};
    const int n = std::sscanf(v, "%lf,%lf,%lf,%lf,%lf", &a[0], &a[1], &a[2], &a[3], &a[4]);
    if (n < 1 || a[0] < 2.0 || a[0] > 10.0 || a[1] < 0.0 || a[1] > 5.0) return q;
    if (n >= 5 && (a[4] < 0.0 || a[4] > 5.0)) return q;
    q.on = true;
    q.r = a[0];
    q.end = a[1];
    q.gap = a[2];
    q.kmh = a[3];
    q.lead = n >= 5 ? a[4] : -1.0;
    return q;
  }();
  return p;
}

// NERO_BPP_PARK_PAST's stop on `lane` for a robot travelling along it (`reversed`: against its centre line's direction)
struct NeroPullPast
{
  double x = 0.0, y = 0.0, yaw = 0.0, past = 0.0, off = 0.0, turn = 0.0, u = 0.0;
};
std::optional<NeroPullPast> nero_pull_past(
  const lanelet::ConstLanelet & lane, const bool reversed, const geometry_msgs::msg::Pose & goal)
{
  const auto & pp = nero_park_past();
  const auto cl = lane.centerline2d();
  const lanelet::BasicPoint2d g(goal.position.x, goal.position.y);
  const double yg = tf2::getYaw(goal.orientation);
  double best_d = 1e9;
  double best_u = 0.0;
  for (double u = 0.0; u <= 20.0; u += 0.05) {
    const lanelet::BasicPoint2d p(g.x() + u * std::cos(yg), g.y() + u * std::sin(yg));
    const double d = lanelet::geometry::distance2d(cl, p);
    if (d < best_d) {
      best_d = d;
      best_u = u;
    }
  }
  if (best_d > 0.3) return std::nullopt;
  const lanelet::BasicPoint2d I(g.x() + best_u * std::cos(yg), g.y() + best_u * std::sin(yg));
  const double s_i = lanelet::geometry::toArcCoordinates(cl, I).length;
  geometry_msgs::msg::Point ip;
  ip.x = I.x();
  ip.y = I.y();
  const double lane_yaw = lanelet::utils::getLaneletAngle(lane, ip) + (reversed ? M_PI : 0.0);
  const double turn = std::abs(autoware_utils::normalize_radian(yg - lane_yaw));
  if (turn < 0.35 || turn > 2.8) return std::nullopt;
  const double t = pp.r * std::tan(turn / 2.0);
  const double dx = std::cos(lane_yaw), dy = std::sin(lane_yaw);
  const double fx = std::cos(yg), fy = std::sin(yg);
  const double nlx = -dy, nly = dx;
  const double spot_left = (g.x() - I.x()) * nlx + (g.y() - I.y()) * nly;
  const double ax = spot_left > 0.0 ? -nlx : nlx, ay = spot_left > 0.0 ? -nly : nly;
  const double off = std::clamp(pp.straight - (best_u - t), 0.0, pp.side);
  const double cross_df = dx * fy - dy * fx;
  const double lam = std::abs(cross_df) > 1e-3 ? off * (fx * ay - fy * ax) / cross_df : 0.0;
  const double past = lam + t + (nero_park_swing().lead >= 0.0 ? nero_park_swing().lead : pp.lead);  // NERO_PARK_SWING 5th
  const double s_q = s_i + (reversed ? -past : past);
  if (s_q < 0.3 || s_q > lanelet::geometry::length(cl) - 0.3) return std::nullopt;
  const auto q0 = lanelet::geometry::interpolatedPointAtDistance(cl, s_q);
  geometry_msgs::msg::Point qp;
  qp.x = q0.x();
  qp.y = q0.y();
  NeroPullPast r;
  r.x = q0.x() + off * ax;
  r.y = q0.y() + off * ay;
  r.yaw = autoware_utils::normalize_radian(lanelet::utils::getLaneletAngle(lane, qp) + (reversed ? M_PI : 0.0));
  r.past = past;
  r.off = off;
  r.turn = turn;
  r.u = best_u;
  return r;
}

// NERO_PARK_SWING: lane driving's stop BEFORE a spot across the opposite lane (see the switch)
std::optional<LaneletRoute> nero_park_swing_route(
  const LaneletRoute & route, const route_handler::RouteHandler & rh, const lanelet::ConstLanelet & last,
  const rclcpp::Logger & logger)
{
  const auto & sw = nero_park_swing();
  const auto & goal = route.goal_pose;
  const lanelet::BasicPoint2d g(goal.position.x, goal.position.y);
  const double yg = tf2::getYaw(goal.orientation);
  // how far along the spot's axis the last lane's centre line is (the opposite lane must come first)
  double u_last = 1e9;
  {
    const auto cl = last.centerline2d();
    double best_d = 1e9;
    for (double u = 0.0; u <= 25.0; u += 0.05) {
      const lanelet::BasicPoint2d p(g.x() + u * std::cos(yg), g.y() + u * std::sin(yg));
      const double d = lanelet::geometry::distance2d(cl, p);
      if (d < best_d) {
        best_d = d;
        u_last = u;
      }
    }
    if (best_d > 0.3) u_last = 1e9;
  }
  for (const auto & opp : rh.getLeftOppositeLanelets(last)) {
    const auto P = nero_pull_past(opp, true, goal);
    if (!P || P->u >= u_last) continue;
    const auto clL = last.centerline2d();
    const auto ac = lanelet::geometry::toArcCoordinates(clL, lanelet::BasicPoint2d(P->x, P->y));
    const double d_lat = std::abs(ac.distance);
    const double th = d_lat >= 2.0 * sw.r ? M_PI / 2.0 : std::acos(1.0 - d_lat / (2.0 * sw.r));
    const double along = 2.0 * sw.r * std::sin(th) + sw.end;
    const double s0 = ac.length - along;
    if (s0 < 0.5) {
      RCLCPP_INFO(
        logger,
        "[NERO_PARK_SWING] lanelet %ld starts %.1f m before the swing's end (needs %.1f m): the stop past the spot in "
        "it instead",
        last.id(), ac.length, along + 0.5);
      return std::nullopt;
    }
    const auto q = lanelet::geometry::interpolatedPointAtDistance(clL, s0);
    geometry_msgs::msg::Point qp;
    qp.x = q.x();
    qp.y = q.y();
    const double qyaw = lanelet::utils::getLaneletAngle(last, qp);
    LaneletRoute out = route;
    out.goal_pose.position.x = q.x();
    out.goal_pose.position.y = q.y();
    out.goal_pose.orientation = autoware_utils::create_quaternion_from_yaw(qyaw);
    RCLCPP_INFO(
      logger,
      "[NERO_PARK_SWING] the spot (%.2f, %.2f) lies across the opposite lanelet %ld: lane driving stops BEFORE it at "
      "(%.2f, %.2f) on lanelet %ld; the parking planner swings forward into lanelet %ld to (%.2f, %.2f, %.1f deg), "
      "%.2f m past the spot's axis and %.2f m across from its centre line (S of R %.1f m over %.0f deg, %.2f m along, "
      "%.2f m across), then reverses into the spot (turn %.0f deg)",
      goal.position.x, goal.position.y, opp.id(), q.x(), q.y(), last.id(), opp.id(), P->x, P->y,
      P->yaw * 180.0 / M_PI, P->past, P->off, sw.r, th * 180.0 / M_PI, along, d_lat, P->turn * 180.0 / M_PI);
    return out;
  }
  return std::nullopt;
}

std::optional<LaneletRoute> nero_park_past_route(
  const LaneletRoute & route, const route_handler::RouteHandler & rh, const rclcpp::Logger & logger)
{
  const double R = nero_park_past_r();
  if (R <= 0.0 || route.segments.empty() || !rh.getLaneletMapPtr()) return std::nullopt;
  const auto & goal = route.goal_pose;
  if (
    !rh.getRoadLaneletsAtPose(goal).empty() &&
    !nero_in_registered_spot(rh.getLaneletMapPtr(), goal.position.x, goal.position.y)) {
    return std::nullopt;  // a lane goal (NERO_PARK_SPOT_OFFLANE: a registered spot is not one)
  }
  const auto map = rh.getLaneletMapPtr();
  if (!map) return std::nullopt;
  const lanelet::BasicPoint2d g(goal.position.x, goal.position.y);
  bool in_lot = false;
  for (const auto & lot : lanelet::utils::query::getAllParkingLots(map)) {
    if (boost::geometry::distance(lanelet::utils::to2D(lot).basicPolygon(), g) < 1e-6) {
      in_lot = true;
      break;
    }
  }
  if (!in_lot) return std::nullopt;
  const auto last = map->laneletLayer.get(route.segments.back().preferred_primitive.id);
  if (nero_park_swing().on) {
    if (auto sw = nero_park_swing_route(route, rh, last, logger)) return sw;
  }
  const auto cl = last.centerline2d();
  const double yg = tf2::getYaw(goal.orientation);
  // where the spot's axis crosses the last lane's centre line (ahead of the spot's nose = the spot faces the street)
  double best_d = 1e9;
  double best_u = 0.0;
  for (double u = 0.0; u <= 20.0; u += 0.05) {
    const lanelet::BasicPoint2d p(g.x() + u * std::cos(yg), g.y() + u * std::sin(yg));
    const double d = lanelet::geometry::distance2d(cl, p);
    if (d < best_d) {
      best_d = d;
      best_u = u;
    }
  }
  if (best_d > 0.3) {
    RCLCPP_INFO(
      logger, "[NERO_BPP_PARK_PAST] the spot's axis does not cross lanelet %ld ahead of its nose (%.2f m): upstream",
      last.id(), best_d);
    return std::nullopt;
  }
  const lanelet::BasicPoint2d I(g.x() + best_u * std::cos(yg), g.y() + best_u * std::sin(yg));
  const double s_i = lanelet::geometry::toArcCoordinates(cl, I).length;
  geometry_msgs::msg::Point ip;
  ip.x = I.x();
  ip.y = I.y();
  const double lane_yaw = lanelet::utils::getLaneletAngle(last, ip);
  const double turn = std::abs(autoware_utils::normalize_radian(yg - lane_yaw));
  if (turn < 0.35 || turn > 2.8) {
    RCLCPP_INFO(
      logger, "[NERO_BPP_PARK_PAST] the spot is %.0f deg to lanelet %ld: not a reverse into a spot beside it, upstream",
      turn * 180.0 / M_PI, last.id());
    return std::nullopt;
  }
  const double t = R * std::tan(turn / 2.0);
  // the side swing: lane direction d, spot axis f (towards the lane), away = the lane's normal pointing away from the spot
  const double dx = std::cos(lane_yaw), dy = std::sin(lane_yaw);
  const double fx = std::cos(yg), fy = std::sin(yg);
  const double nlx = -dy, nly = dx;  // left of the lane
  const double spot_left = (g.x() - I.x()) * nlx + (g.y() - I.y()) * nly;  // > 0: the spot is left of the lane
  const double ax = spot_left > 0.0 ? -nlx : nlx, ay = spot_left > 0.0 ? -nly : nly;
  const double straight0 = best_u - t;
  const double off = std::clamp(nero_park_past().straight - straight0, 0.0, nero_park_past().side);
  const double cross_df = dx * fy - dy * fx;
  const double lam = std::abs(cross_df) > 1e-3 ? off * (fx * ay - fy * ax) / cross_df : 0.0;
  const double past = lam + t + nero_park_past().lead;  // along the lane from the axis crossing
  const double len = lanelet::geometry::length(cl);
  if (s_i + past > len - 0.3) {
    RCLCPP_INFO(
      logger, "[NERO_BPP_PARK_PAST] lanelet %ld ends %.1f m after the spot (needs %.1f m): upstream", last.id(),
      len - s_i, past);
    return std::nullopt;
  }
  const auto q0 = lanelet::geometry::interpolatedPointAtDistance(cl, s_i + past);
  geometry_msgs::msg::Point qp;
  qp.x = q0.x();
  qp.y = q0.y();
  const double qyaw = lanelet::utils::getLaneletAngle(last, qp);
  const double qx = q0.x() + off * ax, qy = q0.y() + off * ay;
  LaneletRoute out = route;
  out.goal_pose.position.x = qx;
  out.goal_pose.position.y = qy;
  out.goal_pose.orientation = autoware_utils::create_quaternion_from_yaw(qyaw);
  RCLCPP_INFO(
    logger,
    "[NERO_BPP_PARK_PAST] the goal (%.2f, %.2f) is a spot off the lanes in a parking lot: lane driving ends at "
    "(%.2f, %.2f) on lanelet %ld, %.2f m past the spot's axis and %.2f m across the lane away from it (R %.2f m, "
    "turn %.0f deg, straight into the spot %.2f m)",
    goal.position.x, goal.position.y, qx, qy, last.id(), past, off, R, turn * 180.0 / M_PI,
    straight0 + (std::abs(cross_df) > 1e-3 ? off * (dx * ay - dy * ax) / cross_df : off));
  return out;
}

std::shared_ptr<route_handler::RouteHandler> nero_take_warm(
  const std::shared_ptr<NeroMapWarmUp> & st, const autoware_map_msgs::msg::LaneletMapBin & msg,
  const rclcpp::Logger & logger)
{
  if (!st) {
    return nullptr;
  }
  std::lock_guard<std::mutex> lk(st->m);
  if (
    st->stamp_sec != msg.header.stamp.sec || st->stamp_nanosec != msg.header.stamp.nanosec ||
    st->size != msg.data.size()) {
    return nullptr;
  }
  if (!st->done || !st->rh) {
    RCLCPP_WARN(
      logger,
      "[NERO_PLANNER_MAP_EAGER] the first route came %.1f s into the warm-up: route handler built now, on demand "
      "(as upstream)",
      std::chrono::duration<double>(std::chrono::steady_clock::now() - st->t0).count());
    st->done = true;  // its result, if it still comes, is not used
    st->rh.reset();
    st->stamp_sec = -1;
    return nullptr;
  }
  auto rh = st->rh;
  st->rh.reset();
  st->stamp_sec = -1;
  RCLCPP_INFO(
    logger, "[NERO_PLANNER_MAP_EAGER] first route: route handler from the map-arrival warm-up (built in %.1f s)", st->sec);
  return rh;
}
}  // namespace
// ---- end NERO_PLANNER_MAP_EAGER ---------------------------------------------------------------------------------------

using autoware::vehicle_info_utils::VehicleInfoUtils;
using tier4_planning_msgs::msg::PathChangeModuleId;
using DebugStringMsg = autoware_internal_debug_msgs::msg::StringStamped;

BehaviorPathPlannerNode::BehaviorPathPlannerNode(const rclcpp::NodeOptions & node_options)
: Node("behavior_path_planner", node_options),
  planning_factor_interface_{
    std::make_unique<PlanningFactorInterface>(this, "behavior_path_planner")}
{
  using std::placeholders::_1;
  using std::chrono_literals::operator""ms;

  // data_manager
  {
    planner_data_ = std::make_shared<PlannerData>();
    planner_data_->init_parameters(*this);
  }

  // publisher
  path_publisher_ = create_publisher<PathWithLaneId>("~/output/path", 1);
  turn_signal_publisher_ =
    create_publisher<TurnIndicatorsCommand>("~/output/turn_indicators_cmd", 1);
  hazard_signal_publisher_ = create_publisher<HazardLightsCommand>("~/output/hazard_lights_cmd", 1);
  const auto durable_qos = rclcpp::QoS(1).transient_local();
  modified_goal_publisher_ =
    create_publisher<PoseWithUuidStamped>("~/output/modified_goal", durable_qos);
  reroute_availability_publisher_ =
    create_publisher<RerouteAvailability>("~/output/is_reroute_available", 1);

  debug_avoidance_msg_array_publisher_ =
    create_publisher<AvoidanceDebugMsgArray>("~/debug/avoidance_debug_message_array", 1);

  debug_start_planner_evaluation_table_publisher_ptr_ =
    std::make_unique<DebugPublisher>(this, "~/debug/start_planner_evaluation_table");

  debug_turn_signal_info_publisher_ = create_publisher<MarkerArray>("~/debug/turn_signal_info", 1);

  bound_publisher_ = create_publisher<MarkerArray>("~/debug/bound", 1);

  {
    const std::string path_candidate_name_space = "/planning/path_candidate/";
    const std::string path_reference_name_space = "/planning/path_reference/";

    const std::lock_guard<std::mutex> lock(mutex_manager_);  // for planner_manager_

    const auto slots = declare_parameter<std::vector<std::string>>("slots");
    /* cppcheck-suppress syntaxError */
    std::vector<std::vector<std::string>> slot_configuration{slots.size()};
    for (size_t i = 0; i < slots.size(); ++i) {
      const auto & slot = slots.at(i);
      const auto modules = declare_parameter<std::vector<std::string>>(slot);
      for (const auto & module_name : modules) {
        slot_configuration.at(i).push_back(module_name);
      }
    }

    planner_manager_ = std::make_shared<PlannerManager>(*this);

    for (const auto & name : declare_parameter<std::vector<std::string>>("launch_modules")) {
      // workaround: Since ROS 2 can't get empty list, launcher set [''] on the parameter.
      if (name == "") {
        break;
      }
      planner_manager_->launchScenePlugin(*this, name);
    }

    // NOTE: this needs to be after launchScenePlugin()
    planner_manager_->configureModuleSlot(slot_configuration);

    for (const auto & manager : planner_manager_->getSceneModuleManagers()) {
      path_candidate_publishers_.emplace(
        manager->name(), create_publisher<Path>(path_candidate_name_space + manager->name(), 1));
      path_reference_publishers_.emplace(
        manager->name(), create_publisher<Path>(path_reference_name_space + manager->name(), 1));
    }
  }

  m_set_param_res = this->add_on_set_parameters_callback(
    std::bind(&BehaviorPathPlannerNode::onSetParam, this, std::placeholders::_1));

  // turn signal decider
  {
    const double turn_signal_intersection_search_distance =
      planner_data_->parameters.turn_signal_intersection_search_distance;
    const double turn_signal_intersection_angle_threshold_deg =
      planner_data_->parameters.turn_signal_intersection_angle_threshold_deg;
    const double turn_signal_search_time = planner_data_->parameters.turn_signal_search_time;
    planner_data_->turn_signal_decider.setParameters(
      planner_data_->parameters.base_link2front, turn_signal_intersection_search_distance,
      turn_signal_search_time, turn_signal_intersection_angle_threshold_deg);
  }

  // Start timer
  {
    const auto planning_hz = declare_parameter<double>("planning_hz");
    const auto period_ns = rclcpp::Rate(planning_hz).period();
    timer_ = rclcpp::create_timer(
      this, get_clock(), period_ns, std::bind(&BehaviorPathPlannerNode::run, this));
  }

  logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);
  published_time_publisher_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
}

std::vector<std::string> BehaviorPathPlannerNode::getWaitingApprovalModules()
{
  auto all_scene_module_ptr = planner_manager_->getSceneModuleStatus();
  std::vector<std::string> waiting_approval_modules;
  for (const auto & module : all_scene_module_ptr) {
    if (module->is_waiting_approval == true) {
      waiting_approval_modules.push_back(module->module_name);
    }
  }
  return waiting_approval_modules;
}

std::vector<std::string> BehaviorPathPlannerNode::getRunningModules()
{
  auto all_scene_module_ptr = planner_manager_->getSceneModuleStatus();
  std::vector<std::string> running_modules;
  for (const auto & module : all_scene_module_ptr) {
    if (module->status == ModuleStatus::RUNNING) {
      running_modules.push_back(module->module_name);
    }
  }
  return running_modules;
}

void BehaviorPathPlannerNode::takeData()
{
  // route
  {
    const auto msg = route_subscriber_.take_data();
    if (msg) {
      if (msg->segments.empty()) {
        RCLCPP_ERROR(get_logger(), "input route is empty. ignored");
      } else {
        route_ptr_ = msg;
        has_received_route_ = true;
      }
    }
  }
  // map
  {
    const auto msg = vector_map_subscriber_.take_data();
    if (msg) {
      map_ptr_ = msg;
      has_received_map_ = true;
    }
  }
  // velocity
  {
    const auto msg = velocity_subscriber_.take_data();
    if (msg) {
      planner_data_->self_odometry = msg;
    }
  }
  // acceleration
  {
    const auto msg = acceleration_subscriber_.take_data();
    if (msg) {
      planner_data_->self_acceleration = msg;
    }
  }
  // scenario
  {
    const auto msg = scenario_subscriber_.take_data();
    if (msg) {
      current_scenario_ = msg;
    }
  }
  // perception
  {
    const auto msg = perception_subscriber_.take_data();
    if (msg) {
      planner_data_->dynamic_object = msg;
    }
  }
  // occupancy_grid
  {
    const auto msg = occupancy_grid_subscriber_.take_data();
    if (msg) {
      planner_data_->occupancy_grid = msg;
    }
  }
  // costmap
  {
    const auto msg = costmap_subscriber_.take_data();
    if (msg) {
      planner_data_->costmap = msg;
    }
  }
  // traffic_signal
  {
    const auto msg = traffic_signals_subscriber_.take_data();
    if (msg) {
      onTrafficSignals(msg);
    }
  }
  // lateral_offset
  {
    const auto msg = lateral_offset_subscriber_.take_data();
    if (msg) {
      onLateralOffset(msg);
    }
  }
  // operation_mode
  {
    const auto msg = operation_mode_subscriber_.take_data();
    if (msg) {
      planner_data_->operation_mode = msg;
    }
  }
  // external_velocity_limiter
  {
    const auto msg = external_limit_max_velocity_subscriber_.take_data();
    if (msg) {
      planner_data_->external_limit_max_velocity = msg;
    }
  }
}

// wait until mandatory data is ready
bool BehaviorPathPlannerNode::isDataReady()
{
  const auto missing = [this](const auto & name) {
    RCLCPP_INFO_SKIPFIRST_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for %s", name);
    return false;
  };

  if (!current_scenario_) {
    return missing("scenario_topic");
  }

  {
    if (!route_ptr_) {
      return missing("route");
    }
  }

  {
    if (!map_ptr_) {
      return missing("map");
    }
  }

  if (!planner_data_->dynamic_object) {
    return missing("dynamic_object");
  }

  if (!planner_data_->self_odometry) {
    return missing("self_odometry");
  }

  if (!planner_data_->self_acceleration) {
    return missing("self_acceleration");
  }

  if (!planner_data_->operation_mode) {
    return missing("operation_mode");
  }

  if (!planner_data_->occupancy_grid) {
    return missing("occupancy_grid");
  }

  return true;
}

void BehaviorPathPlannerNode::run()
{
  const auto stamp = this->now();

  takeData();

  // NERO_PLANNER_MAP_EAGER: the first lane map goes to the idle-priority warm-up as soon as it arrives (before any route)
  if (nero_planner_map_eager() && !nero_warm_ && map_ptr_) {
    nero_warm_ = nero_map_warm_up(map_ptr_, get_logger());
  }

  if (!isDataReady()) {
    return;
  }

  RCLCPP_DEBUG(get_logger(), "----- BehaviorPathPlannerNode start -----");

  // behavior_path_planner runs only in LANE DRIVING scenario.
  // (NERO_BPP_EXIT_RUN: also in PARKING on a route out of a registered spot, away from its start)
  const auto nero_exit_run = [this]() {
    const double d = nero_bpp_exit_run_m();
    if (d <= 0.0 || current_scenario_->current_scenario != Scenario::PARKING || !route_ptr_) return false;
    const auto & ego = planner_data_->self_odometry->pose.pose.position;
    const auto & s = route_ptr_->start_pose.position;
    const auto & g = route_ptr_->goal_pose.position;
    const double from_start = std::hypot(ego.x - s.x, ego.y - s.y);
    if (from_start <= d) return false;
    if (has_received_map_ && map_ptr_) {
      // nothing planned since the start: the lane map is taken here (as below) to look up the spot
      std::lock_guard<std::mutex> lk(mutex_pd_);
      const auto warm = nero_take_warm(nero_warm_, *map_ptr_, get_logger());
      if (warm) {
        *planner_data_->route_handler = *warm;
      } else {
        planner_data_->route_handler->setMap(*map_ptr_);
      }
      has_received_map_ = false;
    }
    const auto map = planner_data_->route_handler->getLaneletMapPtr();
    if (!map || !nero_in_registered_spot(map, s.x, s.y) || nero_in_registered_spot(map, g.x, g.y)) return false;
    static std::string logged;
    const std::string uuid(route_ptr_->uuid.uuid.begin(), route_ptr_->uuid.uuid.end());
    if (logged != uuid) {
      logged = uuid;
      RCLCPP_INFO(
        get_logger(),
        "[NERO_BPP_EXIT_RUN] planning in PARKING on the route out of the spot (%.1f m from its start, > %.1f m): lane "
        "driving warms up and plans the take-over",
        from_start, d);
    }
    return true;
  };
  if (current_scenario_->current_scenario != Scenario::LANEDRIVING && !nero_exit_run()) {
    return;
  }

  // check for map update
  LaneletMapBin::ConstSharedPtr map_ptr{nullptr};
  {
    if (has_received_map_) {
      // Note: duplicating the shared_ptr prevents the data from being deleted by another thread!
      map_ptr = map_ptr_;
      has_received_map_ = false;
    }
  }

  // check for route update
  LaneletRoute::ConstSharedPtr route_ptr{nullptr};
  {
    if (has_received_route_) {
      // Note: duplicating the shared_ptr prevents the data from being deleted by another thread!
      route_ptr = route_ptr_;
      has_received_route_ = false;
    }
  }

  std::unique_lock<std::mutex> lk_pd(mutex_pd_);  // for planner_data_

  // update map
  if (map_ptr) {
    // NERO_PLANNER_MAP_EAGER: the first map's route handler from the warm-up when it is finished (the handler has no map
    // and no route yet, so this is the state setMap() would give it), else setMap() here as upstream
    const auto warm = nero_take_warm(nero_warm_, *map_ptr, get_logger());
    if (warm) {
      *planner_data_->route_handler = *warm;
    } else {
      planner_data_->route_handler->setMap(*map_ptr);
    }
  }

  std::unique_lock<std::mutex> lk_manager(mutex_manager_);  // for planner_manager_

  // update route
  const bool is_first_time = !(planner_data_->route_handler->isHandlerReady());
  if (route_ptr) {
    // NERO_BPP_PARK_PAST: a spot off the lanes -> this node's lane driving ends past it. ONE setRoute with that goal:
    // the route handler keeps the first goal of a route uuid as its "original goal" (goal_planner plans to that one)
    const auto past = nero_park_past_route(*route_ptr, *planner_data_->route_handler, get_logger());
    planner_data_->route_handler->setRoute(past ? *past : *route_ptr);
    // uuid is not changed when rerouting with modified goal,
    // in this case do not need to reset modules.
    const bool has_same_route_id =
      planner_data_->prev_route_id && route_ptr->uuid == planner_data_->prev_route_id;
    // Reset behavior tree when new route is received,
    // so that the each modules do not have to care about the "route jump".
    if (!is_first_time && !has_same_route_id) {
      RCLCPP_INFO(get_logger(), "New uuid route is received. Resetting modules.");
      planner_manager_->reset();
      planner_manager_->resetCurrentRouteLanelet(planner_data_);
      planner_data_->prev_modified_goal.reset();
    }
  }
  const auto controlled_by_autoware_autonomously =
    planner_data_->operation_mode->mode == OperationModeState::AUTONOMOUS &&
    planner_data_->operation_mode->is_autoware_control_enabled;
  if (
    !controlled_by_autoware_autonomously &&
    !planner_manager_->hasPossibleRerouteApprovedModules(planner_data_))
    planner_manager_->resetCurrentRouteLanelet(planner_data_);

  // run behavior planner
  const auto output = planner_manager_->run(planner_data_);

  // path handling
  const auto path = getPath(output, planner_data_, planner_manager_);
  path->header.stamp = stamp;
  // update planner data
  planner_data_->prev_output_path = path;

  // compute turn signal
  computeTurnSignal(planner_data_, *path, output);

  // publish reroute availability
  publish_reroute_availability();

  // publish drivable bounds
  publish_bounds(*path);

  // NOTE: In order to keep backward_path_length at least, resampling interval is added to the
  // backward.
  const auto current_pose = planner_data_->self_odometry->pose.pose;
  if (!path->points.empty()) {
    const size_t current_seg_idx = planner_data_->findEgoSegmentIndex(path->points);
    path->points = autoware::motion_utils::cropPoints(
      path->points, current_pose.position, current_seg_idx,
      planner_data_->parameters.forward_path_length,
      planner_data_->parameters.backward_path_length +
        planner_data_->parameters.input_path_interval);

    if (!path->points.empty()) {
      path_publisher_->publish(*path);
      published_time_publisher_->publish_if_subscribed(path_publisher_, path->header.stamp);
    } else {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "behavior path output is empty! Stop publish.");
    }
  } else {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "behavior path output is empty! Stop publish.");
  }

  publishSceneModuleDebugMsg(planner_manager_->getDebugMsg());
  publishPathCandidate(planner_manager_->getSceneModuleManagers(), planner_data_);
  publishPathReference(planner_manager_->getSceneModuleManagers(), planner_data_);

  // publish modified goal only when it is updated
  if (
    output.modified_goal &&
    /* has changed modified goal */ (
      !planner_data_->prev_modified_goal || autoware_utils::calc_distance2d(
                                              planner_data_->prev_modified_goal->pose.position,
                                              output.modified_goal->pose.position) > 0.01)) {
    PoseWithUuidStamped modified_goal = *(output.modified_goal);
    modified_goal.header.stamp = path->header.stamp;
    planner_data_->prev_modified_goal = modified_goal;
    modified_goal_publisher_->publish(modified_goal);
  }

  planner_data_->prev_route_id = planner_data_->route_handler->getRouteUuid();

  lk_pd.unlock();  // release planner_data_

  planner_manager_->print();
  planner_manager_->publishProcessingTime();
  planner_manager_->publishMarker();
  planner_manager_->publishVirtualWall();
  lk_manager.unlock();  // release planner_manager_

  RCLCPP_DEBUG(get_logger(), "----- behavior path planner end -----\n\n");
}

void BehaviorPathPlannerNode::computeTurnSignal(
  const std::shared_ptr<PlannerData> planner_data, const PathWithLaneId & path,
  const BehaviorModuleOutput & output)
{
  TurnIndicatorsCommand turn_signal;
  TurnSignalDebugData debug_data;
  HazardLightsCommand hazard_signal;
  // NERO_PARK_HAZARD=<on_m>[,<a_ref>] (nero, izpark-6 2026-12-13; Ahmed: "i want the flashing indicators both of them at al times
  // while parking"): on a route that ends in a registered parking spot (NERO_PARK_SPOT_OFFLANE's nero_spot; the start not
  // in one: a pull-out keeps its own signals), the hazard lights go on once lane driving's stop before the park move
  // (NERO_BPP_PARK_PAST / NERO_PARK_SWING: this node's route goal) is <= <on_m> ahead along the path, and win over the
  // turn signal (as upstream's own hazard does). In the Parking scenario the parking planner keeps them on until parked.
  // Unset = upstream.
  // The start is <on_m> or, faster, the distance to stop from the current speed at <a_ref> m/s2 (default 0.5, gentler than
  // lane driving's own slowing: at 18.7 km/h it starts slowing 22 m before its stop, sim 12-13), whichever is longer;
  // once on it stays on for this route (no flicker while the speed drops) until the Parking scenario takes over.
  const bool nero_hazard = [&]() {
    static const std::pair<double, double> cfg = [] {
      const char * v = std::getenv("NERO_PARK_HAZARD");
      double a[2] = {0.0, 0.5};
      if (v && *v) std::sscanf(v, "%lf,%lf", &a[0], &a[1]);
      const bool ok = a[0] > 0.0 && a[0] <= 200.0 && a[1] >= 0.2 && a[1] <= 3.0;
      return ok ? std::make_pair(a[0], a[1]) : std::make_pair(0.0, 0.5);
    }();
    const double on_m = cfg.first, a_ref = cfg.second;
    static std::string latched;  // the route whose hazard is on
    if (on_m <= 0.0 || !route_ptr_ || !planner_data->route_handler->isHandlerReady() || path.points.size() < 2) {
      return false;
    }
    const auto map = planner_data->route_handler->getLaneletMapPtr();
    const auto & rg = route_ptr_->goal_pose.position;
    const auto & rs = route_ptr_->start_pose.position;
    if (!map || !nero_in_registered_spot(map, rg.x, rg.y) || nero_in_registered_spot(map, rs.x, rs.y)) return false;
    const std::string uuid(route_ptr_->uuid.uuid.begin(), route_ptr_->uuid.uuid.end());
    const auto & ego = planner_data->self_odometry->pose.pose.position;
    const auto stop = planner_data->route_handler->getGoalPose().position;  // lane driving's stop before the park move
    const double straight = std::hypot(stop.x - ego.x, stop.y - ego.y);
    if (latched == uuid) return straight <= 150.0;
    const double v = std::max(0.0, planner_data->self_odometry->twist.twist.linear.x);
    const double start_m = std::max(on_m, v * v / (2.0 * a_ref));
    if (straight > start_m + 5.0) return false;
    const double d = autoware::motion_utils::calcSignedArcLength(path.points, ego, stop);
    if (d > start_m) return false;
    latched = uuid;
    RCLCPP_INFO(
      get_logger(),
      "[NERO_PARK_HAZARD] hazard lights on: %.1f m before lane driving's stop (%.2f, %.2f) for the parking spot "
      "(%.2f, %.2f), at %.2f m/s (start %.1f m = max(%.0f m, v^2 / (2 x %.2f)))",
      d, stop.x, stop.y, rg.x, rg.y, v, start_m, on_m, a_ref);
    return true;
  }();
  if (nero_hazard) {
    turn_signal.command = TurnIndicatorsCommand::DISABLE;
    hazard_signal.command = HazardLightsCommand::ENABLE;
  } else if (output.turn_signal_info.hazard_signal.command == HazardLightsCommand::ENABLE) {
    turn_signal.command = TurnIndicatorsCommand::DISABLE;
    hazard_signal.command = output.turn_signal_info.hazard_signal.command;
  } else {
    turn_signal = planner_data->getTurnSignal(path, output.turn_signal_info, debug_data);
    hazard_signal.command = HazardLightsCommand::DISABLE;
  }
  turn_signal.stamp = get_clock()->now();
  hazard_signal.stamp = get_clock()->now();
  turn_signal_publisher_->publish(turn_signal);
  hazard_signal_publisher_->publish(hazard_signal);

  publish_turn_signal_debug_data(debug_data);
  publish_steering_factor(planner_data, turn_signal);
}

void BehaviorPathPlannerNode::publish_steering_factor(
  const std::shared_ptr<PlannerData> & planner_data, const TurnIndicatorsCommand & turn_signal)
{
  const auto [intersection_flag, approaching_intersection_flag] =
    planner_data->turn_signal_decider.getIntersectionTurnSignalFlag();
  if (intersection_flag || approaching_intersection_flag) {
    const auto [intersection_pose, intersection_distance] =
      planner_data->turn_signal_decider.getIntersectionPoseAndDistance();

    const uint16_t planning_factor_direction = std::invoke([&turn_signal]() {
      if (turn_signal.command == TurnIndicatorsCommand::ENABLE_LEFT) {
        return PlanningFactor::TURN_LEFT;
      }
      return PlanningFactor::TURN_RIGHT;
    });

    planning_factor_interface_->add(
      intersection_distance, intersection_distance, intersection_pose, intersection_pose,
      planning_factor_direction, SafetyFactorArray{});
  }

  planning_factor_interface_->publish();
}

void BehaviorPathPlannerNode::publish_reroute_availability() const
{
  // In the current behavior path planner, we might encounter unexpected behavior when rerouting
  // while modules other than lane following are active. If non-lane-following module except
  // always-executable module is approved and running, rerouting will not be possible.
  RerouteAvailability is_reroute_available;
  is_reroute_available.stamp = this->now();
  if (planner_manager_->hasPossibleRerouteApprovedModules(planner_data_)) {
    is_reroute_available.availability = false;
  } else {
    is_reroute_available.availability = true;
  }

  reroute_availability_publisher_->publish(is_reroute_available);
}

void BehaviorPathPlannerNode::publish_turn_signal_debug_data(const TurnSignalDebugData & debug_data)
{
  MarkerArray marker_array;

  const auto current_time = rclcpp::Time();
  constexpr double scale_x = 1.0;
  constexpr double scale_y = 1.0;
  constexpr double scale_z = 1.0;
  const auto scale = autoware_utils::create_marker_scale(scale_x, scale_y, scale_z);
  const auto desired_section_color = autoware_utils::create_marker_color(0.0, 1.0, 0.0, 0.999);
  const auto required_section_color = autoware_utils::create_marker_color(1.0, 0.0, 1.0, 0.999);

  // intersection turn signal info
  {
    const auto & turn_signal_info = debug_data.intersection_turn_signal_info;

    auto desired_start_marker = autoware_utils::create_default_marker(
      "map", current_time, "intersection_turn_signal_desired_start", 0L, Marker::SPHERE, scale,
      desired_section_color);
    auto desired_end_marker = autoware_utils::create_default_marker(
      "map", current_time, "intersection_turn_signal_desired_end", 0L, Marker::SPHERE, scale,
      desired_section_color);
    desired_start_marker.pose = turn_signal_info.desired_start_point;
    desired_end_marker.pose = turn_signal_info.desired_end_point;

    auto required_start_marker = autoware_utils::create_default_marker(
      "map", current_time, "intersection_turn_signal_required_start", 0L, Marker::SPHERE, scale,
      required_section_color);
    auto required_end_marker = autoware_utils::create_default_marker(
      "map", current_time, "intersection_turn_signal_required_end", 0L, Marker::SPHERE, scale,
      required_section_color);
    required_start_marker.pose = turn_signal_info.required_start_point;
    required_end_marker.pose = turn_signal_info.required_end_point;

    marker_array.markers.push_back(desired_start_marker);
    marker_array.markers.push_back(desired_end_marker);
    marker_array.markers.push_back(required_start_marker);
    marker_array.markers.push_back(required_end_marker);
  }

  // behavior turn signal info
  {
    const auto & turn_signal_info = debug_data.behavior_turn_signal_info;

    auto desired_start_marker = autoware_utils::create_default_marker(
      "map", current_time, "behavior_turn_signal_desired_start", 0L, Marker::CUBE, scale,
      desired_section_color);
    auto desired_end_marker = autoware_utils::create_default_marker(
      "map", current_time, "behavior_turn_signal_desired_end", 0L, Marker::CUBE, scale,
      desired_section_color);
    desired_start_marker.pose = turn_signal_info.desired_start_point;
    desired_end_marker.pose = turn_signal_info.desired_end_point;

    auto required_start_marker = autoware_utils::create_default_marker(
      "map", current_time, "behavior_turn_signal_required_start", 0L, Marker::CUBE, scale,
      required_section_color);
    auto required_end_marker = autoware_utils::create_default_marker(
      "map", current_time, "behavior_turn_signal_required_end", 0L, Marker::CUBE, scale,
      required_section_color);
    required_start_marker.pose = turn_signal_info.required_start_point;
    required_end_marker.pose = turn_signal_info.required_end_point;

    marker_array.markers.push_back(desired_start_marker);
    marker_array.markers.push_back(desired_end_marker);
    marker_array.markers.push_back(required_start_marker);
    marker_array.markers.push_back(required_end_marker);
  }

  debug_turn_signal_info_publisher_->publish(marker_array);
}

void BehaviorPathPlannerNode::publish_bounds(const PathWithLaneId & path)
{
  constexpr double scale_x = 0.2;
  constexpr double scale_y = 0.2;
  constexpr double scale_z = 0.2;
  constexpr double color_r = 0.0 / 256.0;
  constexpr double color_g = 148.0 / 256.0;
  constexpr double color_b = 205.0 / 256.0;
  constexpr double color_a = 0.999;

  const auto current_time = path.header.stamp;
  auto left_marker = autoware_utils::create_default_marker(
    "map", current_time, "left_bound", 0L, Marker::LINE_STRIP,
    autoware_utils::create_marker_scale(scale_x, scale_y, scale_z),
    autoware_utils::create_marker_color(color_r, color_g, color_b, color_a));
  for (const auto lb : path.left_bound) {
    left_marker.points.push_back(lb);
  }

  auto right_marker = autoware_utils::create_default_marker(
    "map", current_time, "right_bound", 0L, Marker::LINE_STRIP,
    autoware_utils::create_marker_scale(scale_x, scale_y, scale_z),
    autoware_utils::create_marker_color(color_r, color_g, color_b, color_a));
  for (const auto rb : path.right_bound) {
    right_marker.points.push_back(rb);
  }

  MarkerArray msg;
  msg.markers.push_back(left_marker);
  msg.markers.push_back(right_marker);
  bound_publisher_->publish(msg);
}

void BehaviorPathPlannerNode::publishSceneModuleDebugMsg(
  const std::shared_ptr<SceneModuleVisitor> & debug_messages_data_ptr)
{
  const auto avoidance_debug_message = debug_messages_data_ptr->getAvoidanceModuleDebugMsg();
  if (avoidance_debug_message) {
    debug_avoidance_msg_array_publisher_->publish(*avoidance_debug_message);
  }
  const auto start_planner_debug_message = debug_messages_data_ptr->getStartPlannerModuleDebugMsg();
  if (start_planner_debug_message) {
    debug_start_planner_evaluation_table_publisher_ptr_->publish<DebugStringMsg>(
      "start_planner_evaluation_table", *(start_planner_debug_message));
  }
}

void BehaviorPathPlannerNode::publishPathCandidate(
  const std::vector<std::shared_ptr<SceneModuleManagerInterface>> & managers,
  const std::shared_ptr<PlannerData> & planner_data)
{
  for (auto & manager : managers) {
    if (path_candidate_publishers_.count(manager->name()) == 0) {
      continue;
    }

    if (manager->getSceneModuleObservers().empty()) {
      path_candidate_publishers_.at(manager->name())
        ->publish(convertToPath(nullptr, false, planner_data));
      continue;
    }

    for (auto & observer : manager->getSceneModuleObservers()) {
      if (observer.expired()) {
        continue;
      }
      const auto & status = observer.lock()->getCurrentStatus();
      const auto candidate_path = std::invoke([&]() {
        if (status == ModuleStatus::SUCCESS || status == ModuleStatus::FAILURE) {
          // clear candidate path if the module is finished
          return convertToPath(nullptr, false, planner_data);
        }
        return convertToPath(
          observer.lock()->getPathCandidate(), observer.lock()->isExecutionReady(), planner_data);
      });

      path_candidate_publishers_.at(observer.lock()->name())->publish(candidate_path);
    }
  }
}

void BehaviorPathPlannerNode::publishPathReference(
  const std::vector<std::shared_ptr<SceneModuleManagerInterface>> & managers,
  const std::shared_ptr<PlannerData> & planner_data)
{
  for (auto & manager : managers) {
    if (path_reference_publishers_.count(manager->name()) == 0) {
      continue;
    }

    if (manager->getSceneModuleObservers().empty()) {
      path_reference_publishers_.at(manager->name())
        ->publish(convertToPath(nullptr, false, planner_data));
      continue;
    }

    for (auto & observer : manager->getSceneModuleObservers()) {
      if (observer.expired()) {
        continue;
      }
      path_reference_publishers_.at(observer.lock()->name())
        ->publish(convertToPath(observer.lock()->getPathReference(), true, planner_data));
    }
  }
}

Path BehaviorPathPlannerNode::convertToPath(
  const std::shared_ptr<PathWithLaneId> & path_candidate_ptr, const bool is_ready,
  const std::shared_ptr<PlannerData> & planner_data)
{
  Path output;
  output.header = planner_data->route_handler->getRouteHeader();
  output.header.stamp = this->now();

  if (!path_candidate_ptr) {
    return output;
  }

  output =
    autoware::motion_utils::convertToPath<autoware_internal_planning_msgs::msg::PathWithLaneId>(
      *path_candidate_ptr);
  // header is replaced by the input one, so it is substituted again
  output.header = planner_data->route_handler->getRouteHeader();
  output.header.stamp = this->now();

  if (!is_ready) {
    for (auto & point : output.points) {
      point.longitudinal_velocity_mps = 0.0;
    }
  }

  return output;
}

PathWithLaneId::SharedPtr BehaviorPathPlannerNode::getPath(
  const BehaviorModuleOutput & output, const std::shared_ptr<PlannerData> & planner_data,
  const std::shared_ptr<PlannerManager> & planner_manager)
{
  // TODO(Horibe) do some error handling when path is not available.

  auto path = !output.path.points.empty() ? std::make_shared<PathWithLaneId>(output.path)
                                          : planner_data->prev_output_path;
  path->header = planner_data->route_handler->getRouteHeader();

  // NERO_BPP_FIX_10989=1: port of upstream #10989: PlannerManager::run already resampled the path (before the drivable
  // area): return it as it is. Unset = the car (resampled here).
  if (nero_bpp_fix_10989()) {
    return path;
  }

  PathWithLaneId connected_path;
  const auto module_status_ptr_vec = planner_manager->getSceneModuleStatus();

  const auto resampled_path = utils::resamplePathWithSpline(
    *path, planner_data->parameters.output_path_interval, keepInputPoints(module_status_ptr_vec));
  return std::make_shared<PathWithLaneId>(resampled_path);
}

// This is a temporary process until motion planning can take the terminal pose into account
bool BehaviorPathPlannerNode::keepInputPoints(
  const std::vector<std::shared_ptr<SceneModuleStatus>> & statuses) const
{
  const std::vector<std::string> target_modules = {"goal_planner", "avoidance"};

  const auto target_status = ModuleStatus::RUNNING;

  for (auto & status : statuses) {
    if (status->is_waiting_approval || status->status == target_status) {
      if (
        std::find(target_modules.begin(), target_modules.end(), status->module_name) !=
        target_modules.end()) {
        return true;
      }
    }
  }
  return false;
}

void BehaviorPathPlannerNode::onTrafficSignals(const TrafficLightGroupArray::ConstSharedPtr msg)
{
  planner_data_->traffic_light_id_map.clear();
  for (const auto & signal : msg->traffic_light_groups) {
    TrafficSignalStamped traffic_signal;
    traffic_signal.stamp = msg->stamp;
    traffic_signal.signal = signal;
    planner_data_->traffic_light_id_map[signal.traffic_light_group_id] = traffic_signal;
  }
}

void BehaviorPathPlannerNode::onLateralOffset(const LateralOffset::ConstSharedPtr msg)
{
  if (!planner_data_->lateral_offset) {
    planner_data_->lateral_offset = msg;
    return;
  }

  const auto & new_offset = msg->lateral_offset;
  const auto & old_offset = planner_data_->lateral_offset->lateral_offset;

  // offset is not changed.
  if (std::abs(old_offset - new_offset) < 1e-4) {
    return;
  }

  planner_data_->lateral_offset = msg;
}

SetParametersResult BehaviorPathPlannerNode::onSetParam(
  const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;

  rcl_interfaces::msg::SetParametersResult result;

  {
    const std::lock_guard<std::mutex> lock(mutex_manager_);  // for planner_manager_
    planner_manager_->updateModuleParams(parameters);
  }

  result.successful = true;
  result.reason = "success";

  try {
    // Drivable area expansion parameters
    using drivable_area_expansion::DrivableAreaExpansionParameters;
    const std::lock_guard<std::mutex> lock(mutex_pd_);  // for planner_data_
    update_param(
      parameters, DrivableAreaExpansionParameters::DRIVABLE_AREA_RIGHT_BOUND_OFFSET_PARAM,
      planner_data_->drivable_area_expansion_parameters.drivable_area_right_bound_offset);
    update_param(
      parameters, DrivableAreaExpansionParameters::DRIVABLE_AREA_LEFT_BOUND_OFFSET_PARAM,
      planner_data_->drivable_area_expansion_parameters.drivable_area_left_bound_offset);
    update_param(
      parameters, DrivableAreaExpansionParameters::DRIVABLE_AREA_TYPES_TO_SKIP_PARAM,
      planner_data_->drivable_area_expansion_parameters.drivable_area_types_to_skip);
    update_param(
      parameters, DrivableAreaExpansionParameters::ENABLED_PARAM,
      planner_data_->drivable_area_expansion_parameters.enabled);
    update_param(
      parameters, DrivableAreaExpansionParameters::AVOID_STA_OBJECTS_PARAM,
      planner_data_->drivable_area_expansion_parameters.object_exclusion.exclude_static);
    update_param(
      parameters, DrivableAreaExpansionParameters::AVOID_DYN_OBJECTS_PARAM,
      planner_data_->drivable_area_expansion_parameters.object_exclusion.exclude_dynamic);
    update_param(
      parameters, DrivableAreaExpansionParameters::AVOID_LINESTRING_TYPES_PARAM,
      planner_data_->drivable_area_expansion_parameters.avoid_linestring_types);
    update_param(
      parameters, DrivableAreaExpansionParameters::AVOID_LINESTRING_DIST_PARAM,
      planner_data_->drivable_area_expansion_parameters.avoid_linestring_dist);
    update_param(
      parameters, DrivableAreaExpansionParameters::EGO_EXTRA_FRONT_OVERHANG,
      planner_data_->drivable_area_expansion_parameters.extra_front_overhang);
    update_param(
      parameters, DrivableAreaExpansionParameters::EGO_EXTRA_WHEELBASE,
      planner_data_->drivable_area_expansion_parameters.extra_wheelbase);
    update_param(
      parameters, DrivableAreaExpansionParameters::EGO_EXTRA_WIDTH,
      planner_data_->drivable_area_expansion_parameters.extra_width);
    update_param(
      parameters, DrivableAreaExpansionParameters::OBJECTS_SAFE_MARGIN_FRONT,
      planner_data_->drivable_area_expansion_parameters.object_exclusion.front_offset);
    update_param(
      parameters, DrivableAreaExpansionParameters::OBJECTS_SAFE_MARGIN_REAR,
      planner_data_->drivable_area_expansion_parameters.object_exclusion.rear_offset);
    update_param(
      parameters, DrivableAreaExpansionParameters::OBJECTS_SAFE_MARGIN_LEFT,
      planner_data_->drivable_area_expansion_parameters.object_exclusion.left_offset);
    update_param(
      parameters, DrivableAreaExpansionParameters::OBJECTS_SAFE_MARGIN_RIGHT,
      planner_data_->drivable_area_expansion_parameters.object_exclusion.right_offset);
    update_param(
      parameters, DrivableAreaExpansionParameters::STOPPED_OBJ_VEL_THRESH,
      planner_data_->drivable_area_expansion_parameters.object_exclusion.stopped_obj_vel_th);
    update_param(
      parameters, DrivableAreaExpansionParameters::MAX_EXP_DIST_PARAM,
      planner_data_->drivable_area_expansion_parameters.max_expansion_distance);
    update_param(
      parameters, DrivableAreaExpansionParameters::MAX_PATH_ARC_LENGTH_PARAM,
      planner_data_->drivable_area_expansion_parameters.max_path_arc_length);
    update_param(
      parameters, DrivableAreaExpansionParameters::RESAMPLE_INTERVAL_PARAM,
      planner_data_->drivable_area_expansion_parameters.resample_interval);
    update_param(
      parameters, DrivableAreaExpansionParameters::MAX_REUSE_DEVIATION_PARAM,
      planner_data_->drivable_area_expansion_parameters.max_reuse_deviation);
    update_param(
      parameters, DrivableAreaExpansionParameters::SMOOTHING_CURVATURE_WINDOW_PARAM,
      planner_data_->drivable_area_expansion_parameters.curvature_average_window);
    update_param(
      parameters, DrivableAreaExpansionParameters::SMOOTHING_MAX_BOUND_RATE_PARAM,
      planner_data_->drivable_area_expansion_parameters.max_bound_rate);
    update_param(
      parameters, DrivableAreaExpansionParameters::SMOOTHING_ARC_LENGTH_RANGE_PARAM,
      planner_data_->drivable_area_expansion_parameters.arc_length_range);
    update_param(
      parameters, DrivableAreaExpansionParameters::MIN_BOUND_INTERVAL,
      planner_data_->drivable_area_expansion_parameters.min_bound_interval);
    update_param(
      parameters, DrivableAreaExpansionParameters::PRINT_RUNTIME_PARAM,
      planner_data_->drivable_area_expansion_parameters.print_runtime);
  } catch (const rclcpp::exceptions::InvalidParameterTypeException & e) {
    result.successful = false;
    result.reason = e.what();
  }

  return result;
}
}  // namespace autoware::behavior_path_planner

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::behavior_path_planner::BehaviorPathPlannerNode)
