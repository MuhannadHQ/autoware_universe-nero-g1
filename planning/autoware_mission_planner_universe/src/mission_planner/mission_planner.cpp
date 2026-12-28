// Copyright 2019 Autoware Foundation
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

#include "mission_planner.hpp"

#include "service_utils.hpp"

#include <autoware/freespace_planner/ends_with_pull_in.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/route_checker.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <lanelet2_core/geometry/LineString.h>

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::mission_planner_universe
{

MissionPlanner::MissionPlanner(const rclcpp::NodeOptions & options)
: Node("mission_planner", options),
  arrival_checker_(this),
  plugin_loader_(
    "autoware_mission_planner_universe", "autoware::mission_planner_universe::PlannerPlugin"),
  tf_buffer_(get_clock()),
  tf_listener_(tf_buffer_),
  odometry_(nullptr),
  map_ptr_(nullptr)
{
  using std::placeholders::_1;
  using std::placeholders::_2;

  map_frame_ = declare_parameter<std::string>("map_frame");
  reroute_time_threshold_ = declare_parameter<double>("reroute_time_threshold");
  minimum_reroute_length_ = declare_parameter<double>("minimum_reroute_length");
  allow_reroute_in_autonomous_mode_ = declare_parameter<bool>("allow_reroute_in_autonomous_mode");

  planner_ = plugin_loader_.createSharedInstance(
    "autoware::mission_planner_universe::lanelet2::DefaultPlanner");
  planner_->initialize(this);

  const auto durable_qos = rclcpp::QoS(1).transient_local();
  sub_odometry_ = create_subscription<Odometry>(
    "~/input/odometry", rclcpp::QoS(1), std::bind(&MissionPlanner::on_odometry, this, _1));
  sub_operation_mode_state_ = create_subscription<OperationModeState>(
    "~/input/operation_mode_state", rclcpp::QoS{1}.transient_local(),
    std::bind(&MissionPlanner::on_operation_mode_state, this, _1));
  sub_vector_map_ = create_subscription<LaneletMapBin>(
    "~/input/vector_map", durable_qos, std::bind(&MissionPlanner::on_map, this, _1));
  pub_marker_ = create_publisher<MarkerArray>("~/debug/route_marker", durable_qos);

  // NOTE: The route interface should be mutually exclusive by callback group.
  sub_modified_goal_ = create_subscription<PoseWithUuidStamped>(
    "~/input/modified_goal", durable_qos, std::bind(&MissionPlanner::on_modified_goal, this, _1));
  // NERO_LC_GIVEUP (izlanechange-2 2026-11-23): see on_nero_lc_giveup. Unset = no subscription (the car).
  if (std::getenv("NERO_LC_GIVEUP") != nullptr) {
    sub_nero_lc_giveup_ = create_subscription<geometry_msgs::msg::PoseArray>(
      "/planning/nero/lane_change_giveup", rclcpp::QoS(1).reliable(),
      std::bind(&MissionPlanner::on_nero_lc_giveup, this, _1));
    RCLCPP_INFO(get_logger(), "[NERO_LC_GIVEUP] on: a lane change given up near the lane end re-routes straight on");
  }
  srv_clear_route = create_service<ClearRoute>(
    "~/clear_route", service_utils::handle_exception(&MissionPlanner::on_clear_route, this));
  srv_set_lanelet_route = create_service<SetLaneletRoute>(
    "~/set_lanelet_route",
    service_utils::handle_exception(&MissionPlanner::on_set_lanelet_route, this));
  srv_set_waypoint_route = create_service<SetWaypointRoute>(
    "~/set_waypoint_route",
    service_utils::handle_exception(&MissionPlanner::on_set_waypoint_route, this));
  pub_route_ = create_publisher<LaneletRoute>("~/route", durable_qos);
  pub_state_ = create_publisher<RouteState>("~/state", durable_qos);

  // Route state will be published when the node gets ready for route api after initialization,
  // otherwise the mission planner rejects the request for the API.
  const auto period = rclcpp::Rate(10).period();
  data_check_timer_ = create_wall_timer(period, [this] { check_initialization(); });
  is_mission_planner_ready_ = false;

  logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);
  pub_processing_time_ = this->create_publisher<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "~/debug/processing_time_ms", 1);
}

void MissionPlanner::publish_processing_time(
  autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch)
{
  autoware_internal_debug_msgs::msg::Float64Stamped processing_time_msg;
  processing_time_msg.stamp = get_clock()->now();
  processing_time_msg.data = stop_watch.toc();
  pub_processing_time_->publish(processing_time_msg);
}

void MissionPlanner::publish_pose_log(const Pose & pose, const std::string & pose_type)
{
  const auto & p = pose.position;
  RCLCPP_INFO(
    this->get_logger(), "%s pose - x: %f, y: %f, z: %f", pose_type.c_str(), p.x, p.y, p.z);
  const auto & quaternion = pose.orientation;
  RCLCPP_INFO(
    this->get_logger(), "%s orientation - qx: %f, qy: %f, qz: %f, qw: %f", pose_type.c_str(),
    quaternion.x, quaternion.y, quaternion.z, quaternion.w);
}

void MissionPlanner::check_initialization()
{
  auto logger = get_logger();
  auto clock = *get_clock();

  if (!planner_->ready()) {
    RCLCPP_INFO_THROTTLE(logger, clock, 5000, "waiting lanelet map... Route API is not ready.");
    return;
  }
  if (!odometry_) {
    RCLCPP_INFO_THROTTLE(logger, clock, 5000, "waiting odometry... Route API is not ready.");
    return;
  }

  // All data is ready. Now API is available.
  is_mission_planner_ready_ = true;
  RCLCPP_DEBUG(logger, "Route API is ready.");
  change_state(RouteState::UNSET);

  // Stop timer callback.
  data_check_timer_->cancel();
  data_check_timer_ = nullptr;
}

void MissionPlanner::on_odometry(const Odometry::ConstSharedPtr msg)
{
  odometry_ = msg;

  // NERO_LC_GIVEUP two-leg re-route: 150 m before the first leg's goal, the route to the goal (same uuid)
  if (
    nero_leg_goal_ && current_route_ && state_.state == RouteState::SET &&
    rclcpp::Time(current_route_->header.stamp) == rclcpp::Time(nero_leg_stamp_)) {
    const auto & p = odometry_->pose.pose.position;
    const double d = std::hypot(nero_leg_goal_->position.x - p.x, nero_leg_goal_->position.y - p.y);
    // NERO_MISSION_LEG_ON_LANE=1 (lcperfect-21 2026-12-14, sim ls_uturn e72 1214-100910): the waypoint (the first ordinary lane
    // straight on after the given-up lane) counted as reached within 8 m, i.e. while the robot was still on the last metres of the
    // given-up lane 2096963; the second leg was then routed from that lane, needed the given-up change again at its end (to_end 0),
    // the lane change module had no path ('planning trajectory forward length is not enough') and the emergency stop MRM fired
    // (111.3 -> 111.8 s, -3.3 m/s2). With the switch the waypoint counts only once the robot is on the waypoint's section of the first
    // leg (or a later one) and on no earlier section. Unset = the car (8 m).
    static const bool nero_leg_on_lane = [] {
      const char * e = std::getenv("NERO_MISSION_LEG_ON_LANE");
      return e != nullptr && std::atoi(e) >= 1;
    }();
    if (!nero_leg_wp_reached_ && nero_leg_on_lane && lanelet_map_ptr_) {
      const auto first_seg = [&](const Pose & q) -> int {
        for (size_t k = 0; k < current_route_->segments.size(); ++k) {
          for (const auto & pr : current_route_->segments.at(k).primitives) {
            if (
              lanelet_map_ptr_->laneletLayer.exists(pr.id) &&
              lanelet::utils::isInLanelet(q, lanelet_map_ptr_->laneletLayer.get(pr.id))) {
              return static_cast<int>(k);
            }
          }
        }
        return -1;
      };
      const int k_wp = first_seg(nero_leg_wp_);
      const int k_ego = first_seg(odometry_->pose.pose);
      if (k_wp < 0) {  // the waypoint on no section of the first leg (should not happen): the 8 m test as before
        nero_leg_wp_reached_ = std::hypot(nero_leg_wp_.position.x - p.x, nero_leg_wp_.position.y - p.y) < 8.0;
      } else if (k_ego >= k_wp) {
        nero_leg_wp_reached_ = true;
        RCLCPP_INFO(
          get_logger(), "[NERO_MISSION_LEG_ON_LANE] the first leg's waypoint reached: ego on section %d (the waypoint's %d), %.0f m to "
          "the first leg's goal", k_ego, k_wp, d);
      } else if (std::hypot(nero_leg_wp_.position.x - p.x, nero_leg_wp_.position.y - p.y) < 8.0) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000, "[NERO_MISSION_LEG_ON_LANE] within 8 m of the first leg's waypoint but ego is on section %d (the waypoint's %d): "
          "the second leg waits", k_ego, k_wp);
      }
    } else if (std::hypot(nero_leg_wp_.position.x - p.x, nero_leg_wp_.position.y - p.y) < 8.0) {
      nero_leg_wp_reached_ = true;
    }
    // NERO_MISSION_LEG_ON_LANE=1[,<min m>[,<lag s>]] settle gate (legfix2 2026-12-14, sims ls_uturn e72 1214-100910 / 105419 /
    // 105727 / 110039). The waypoint is put half way along the lane after the given-up lane (8.0 m into the 16.0 m lanelet
    // 2171284), so the 8 m test and the section test above both turn true on the first odometry sample past the lanelet boundary
    // (+-0.1 m in all four runs). The behavior path planner had not run a cycle there yet: its root lanelet was still the
    // given-up lane 2096963. A two-leg re-route is one whose way on comes back into the given-up road, so 2096963 is a lanelet of
    // the second leg too (the section of 2096962, 349 m on): no "out of route" reset; and the route handler never offers the
    // route's start lanelet (2171284) as a next lanelet (autoware_route_handler getNextLaneletsWithinRoute, start_lane_id). The
    // root could never leave 2096963, the reference path ended at its end behind the robot ('cur 1511378 tgt 2096962', to_end
    // 0.0) -> 'planning trajectory forward length is not enough' -> EMERGENCY_STOP. The 18 runs of 26 Nov - 8 Dec whose second
    // leg was set 11.9 / 16.5 m along a lanelet had none of this. With the switch the second leg is set only while the robot is
    // >= max(<min m> 3.0, <lag s> 0.6 x speed) along every first-leg lanelet that holds its pose (the nearest one when none
    // does): the behavior planner has had >= 0.6 s, several cycles, to move its root onto the lanelet the second leg starts
    // on. This holds at every lanelet boundary, not only the waypoint's (the 150 m test can turn true at any of them). On the
    // first leg's last section the gate is dropped: a robot must not arrive at the first leg's goal. Unset = the car.
    struct NeroLegSettle
    {
      double min_m{3.0};
      double lag_s{0.6};
    };
    static const NeroLegSettle nero_leg_settle = [] {
      NeroLegSettle c;
      double * field[] = {nullptr, &c.min_m, &c.lag_s};
      const char * e = std::getenv("NERO_MISSION_LEG_ON_LANE");
      for (size_t i = 0; e != nullptr && *e != '\0' && i < 3; ++i) {
        char * end = nullptr;
        const double v = std::strtod(e, &end);
        if (end == e) {
          break;
        }
        if (field[i] != nullptr) {
          *field[i] = v;
        }
        if (*end != ',') {
          break;
        }
        e = end + 1;
      }
      return c;
    }();
    bool nero_leg_settled = true;
    double nero_leg_in = -1.0;
    double nero_leg_need = 0.0;
    lanelet::Id nero_leg_on = lanelet::InvalId;
    if (nero_leg_on_lane && nero_leg_wp_reached_ && lanelet_map_ptr_ && d < 150.0) {
      const auto & pose = odometry_->pose.pose;
      const auto & tw = odometry_->twist.twist.linear;
      nero_leg_need = std::max(nero_leg_settle.min_m, nero_leg_settle.lag_s * std::hypot(tw.x, tw.y));
      const auto along = [&](const lanelet::ConstLanelet & ll) {
        return lanelet::utils::getArcCoordinates(lanelet::ConstLanelets{ll}, pose).length;
      };
      lanelet::ConstLanelets leg_lanelets;
      double s_min = std::numeric_limits<double>::max();
      bool on_last_section = false;
      for (size_t k = 0; k < current_route_->segments.size(); ++k) {
        for (const auto & pr : current_route_->segments.at(k).primitives) {
          if (!lanelet_map_ptr_->laneletLayer.exists(pr.id)) {
            continue;
          }
          const lanelet::ConstLanelet ll = lanelet_map_ptr_->laneletLayer.get(pr.id);
          leg_lanelets.push_back(ll);
          if (!lanelet::utils::isInLanelet(pose, ll)) {
            continue;
          }
          on_last_section = on_last_section || k + 1 == current_route_->segments.size();
          const double s = along(ll);
          if (s < s_min) {
            s_min = s;
            nero_leg_on = pr.id;
          }
        }
      }
      lanelet::ConstLanelet nearest;
      if (nero_leg_on == lanelet::InvalId && lanelet::utils::query::getClosestLanelet(leg_lanelets, pose, &nearest)) {
        s_min = along(nearest);  // the pose in no lanelet of the first leg (e.g. base_link over the lane line): the nearest one
        nero_leg_on = nearest.id();
      }
      nero_leg_in = nero_leg_on != lanelet::InvalId ? s_min : -1.0;
      nero_leg_settled = on_last_section || (nero_leg_on != lanelet::InvalId && s_min >= nero_leg_need);
      if (!nero_leg_settled) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000, "[NERO_MISSION_LEG_ON_LANE] the second leg waits: the robot is %.1f m along lanelet %ld of "
          "the first leg, needs %.1f m (%.0f m to the first leg's goal)", nero_leg_in, nero_leg_on, nero_leg_need, d);
      }
    }
    if (
      nero_leg_wp_reached_ && nero_leg_settled && d < 150.0 && (now() - nero_leg_last_try_).seconds() > 1.0) {
      nero_leg_last_try_ = now();
      Header header;
      header.stamp = now();
      header.frame_id = map_frame_;
      change_state(RouteState::REROUTING);
      planner_->clearRoute();
      const auto route = create_route(
        header, std::vector<Pose>{}, odometry_->pose.pose, nero_final_goal_, current_route_->uuid,
        current_route_->allow_modification);
      if (route.segments.empty()) {
        cancel_route();
        change_state(RouteState::SET);
        RCLCPP_WARN(get_logger(), "[NERO_LC_GIVEUP] second leg: no route yet (%.0f m to the first leg's goal)", d);
      } else {
        change_route(route);
        change_state(RouteState::SET);
        nero_leg_goal_.reset();
        RCLCPP_INFO(
          get_logger(), "[NERO_LC_GIVEUP] second leg: route to the goal (%zu sections), %.0f m before the first leg's goal",
          route.segments.size(), d);
        if (nero_leg_on_lane) {
          RCLCPP_INFO(
            get_logger(), "[NERO_MISSION_LEG_ON_LANE] second leg set %.1f m along lanelet %ld of the first leg (needed %.1f m), it "
            "starts on lanelet %ld", nero_leg_in, nero_leg_on, nero_leg_need, route.segments.front().preferred_primitive.id);
        }
      }
    }
  } else if (nero_leg_goal_ && current_route_ && rclcpp::Time(current_route_->header.stamp) != rclcpp::Time(nero_leg_stamp_)) {
    nero_leg_goal_.reset();  // another route came in
  }

  // NOTE: Do not check in the other states as goal may change.
  if (state_.state == RouteState::SET) {
    PoseStamped pose;
    pose.header = odometry_->header;
    pose.pose = odometry_->pose.pose;
    if (arrival_checker_.is_arrived(pose)) {
      change_state(RouteState::ARRIVED);
    }
  }
}

void MissionPlanner::on_operation_mode_state(const OperationModeState::ConstSharedPtr msg)
{
  operation_mode_state_ = msg;
}

void MissionPlanner::on_map(const LaneletMapBin::ConstSharedPtr msg)
{
  map_ptr_ = msg;
  lanelet_map_ptr_ = std::make_shared<lanelet::LaneletMap>();
  lanelet::utils::conversion::fromBinMsg(*map_ptr_, lanelet_map_ptr_);
}

Pose MissionPlanner::transform_pose(const Pose & pose, const Header & header)
{
  geometry_msgs::msg::TransformStamped transform;
  geometry_msgs::msg::Pose result;
  try {
    transform = tf_buffer_.lookupTransform(map_frame_, header.frame_id, tf2::TimePointZero);
    tf2::doTransform(pose, result, transform);
    return result;
  } catch (tf2::TransformException & error) {
    throw service_utils::TransformError(error.what());
  }
}

void MissionPlanner::change_state(RouteState::_state_type state)
{
  state_.stamp = now();
  state_.state = state;
  pub_state_->publish(state_);
}

void MissionPlanner::on_modified_goal(const PoseWithUuidStamped::ConstSharedPtr msg)
{
  RCLCPP_INFO(get_logger(), "Received modified goal.");

  if (state_.state != RouteState::SET) {
    RCLCPP_ERROR(get_logger(), "The route hasn't set yet. Cannot reroute.");
    return;
  }
  if (!is_mission_planner_ready_) {
    RCLCPP_ERROR(get_logger(), "The mission planner is not ready.");
    return;
  }
  if (!current_route_) {
    RCLCPP_ERROR(get_logger(), "The route has not set yet.");
    return;
  }
  if (current_route_->uuid != msg->uuid) {
    RCLCPP_ERROR(get_logger(), "Goal uuid is incorrect.");
    return;
  }

  change_state(RouteState::REROUTING);
  const auto route = create_route(*msg);

  if (route.segments.empty()) {
    cancel_route();
    change_state(RouteState::SET);
    RCLCPP_ERROR(get_logger(), "The planned route is empty.");
    return;
  }

  change_route(route);
  change_state(RouteState::SET);
  RCLCPP_INFO(get_logger(), "Changed the route with the modified goal");
}

// NERO_LC_GIVEUP=<margin m>[,<wait s>] (izlanechange-2 2026-11-23, Ahmed 23 Nov 12:14 "no standing is dangerous"): the lane
// change module gave up a route change it could not make safely before the end of ego's lane (no gap, or the target lane
// not seen far enough). Its message: header.stamp = the stamp of the route it gave up on, poses[0] = ego on its lane's
// centre line, poses[1] = a pose on the lane after ego's lane (straight on). The route is planned again from poses[0]
// through poses[1] to the same goal (same uuid: the behavior planner keeps its modules), so ego carries on in its lane
// instead of standing at its end. Accepted only when the new route starts in ego's lane and its next section holds the
// lane after it (nothing changes on the path ego is driving up to the lane end). A message for an older route is ignored.
void MissionPlanner::on_nero_lc_giveup(const geometry_msgs::msg::PoseArray::ConstSharedPtr msg)
{
  if (msg->poses.size() < 2 || !is_mission_planner_ready_ || !current_route_ || !odometry_ || !lanelet_map_ptr_) {
    return;
  }
  if (state_.state != RouteState::SET) {
    return;
  }
  if (rclcpp::Time(current_route_->header.stamp) != rclcpp::Time(msg->header.stamp)) {
    return;  // for an older route (or already carried on)
  }
  const bool is_autonomous_driving =
    operation_mode_state_ ? operation_mode_state_->mode == OperationModeState::AUTONOMOUS &&
                              operation_mode_state_->is_autoware_control_enabled
                          : false;
  if (is_autonomous_driving && !allow_reroute_in_autonomous_mode_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "[NERO_LC_GIVEUP] re-route not allowed in autonomous mode (allow_reroute_in_autonomous_mode false)");
    return;
  }
  Header header;
  header.stamp = now();
  header.frame_id = map_frame_;
  const bool two_legs = msg->poses.size() >= 3;
  const Pose leg_goal = two_legs ? msg->poses[2] : current_route_->goal_pose;
  change_state(RouteState::REROUTING);
  // plan without the current route: the route handler snaps a checkpoint onto a lanelet of the current route that holds it
  // (upstream #8238, "select the same lane as much as possible when rerouting"), and a U-turn / turn lanelet of the old route
  // that sweeps over the junction holds the straight-on waypoint (lcg2 c07 fol3: the old route came back). cancel_route()
  // restores the planner's route when the new one is refused.
  planner_->clearRoute();
  auto route = create_route(
    header, std::vector<Pose>{msg->poses[1]}, msg->poses[0], leg_goal, current_route_->uuid,
    two_legs ? false : current_route_->allow_modification);
  const auto holds = [&](const LaneletSegment & seg, const Pose & p) {
    return std::any_of(seg.primitives.begin(), seg.primitives.end(), [&](const auto & pr) {
      return lanelet_map_ptr_->laneletLayer.exists(pr.id) &&
             lanelet::utils::isInLanelet(p, lanelet_map_ptr_->laneletLayer.get(pr.id));
    });
  };
  // ego's lane first, the waypoint (on the first ordinary lane straight on, past the junction pieces) within the next 4 sections
  bool wp_near = false;
  for (size_t k = 1; k < std::min<size_t>(route.segments.size(), 5); ++k) {
    wp_near = wp_near || holds(route.segments.at(k), msg->poses[1]);
  }
  bool straight_on = route.segments.size() >= 2 && holds(route.segments.at(0), msg->poses[0]) && wp_near;
  // NERO_MISSION_LC_ROOM: a re-route the room-priced search does not take straight on is planned once more with the stock search
  if (!straight_on && planner_->nero_stock_routing(true)) {
    planner_->clearRoute();
    route = create_route(
      header, std::vector<Pose>{msg->poses[1]}, msg->poses[0], leg_goal, current_route_->uuid,
      two_legs ? false : current_route_->allow_modification);
    planner_->nero_stock_routing(false);
    wp_near = false;
    for (size_t k = 1; k < std::min<size_t>(route.segments.size(), 5); ++k) {
      wp_near = wp_near || holds(route.segments.at(k), msg->poses[1]);
    }
    straight_on = route.segments.size() >= 2 && holds(route.segments.at(0), msg->poses[0]) && wp_near;
    RCLCPP_WARN(
      get_logger(), "[NERO_MISSION_LC_ROOM] the re-route was not straight on with the room-priced search: stock search, %s",
      straight_on ? "straight on" : "still not straight on");
  }
  if (!straight_on) {
    cancel_route();
    change_state(RouteState::SET);
    std::string secs;
    for (size_t k = 0; k < std::min<size_t>(route.segments.size(), 6); ++k) {
      secs += " " + std::to_string(route.segments.at(k).preferred_primitive.id);
    }
    RCLCPP_WARN(
      get_logger(), "[NERO_LC_GIVEUP] no route straight on from ego's lane to the goal (%zu sections:%s): route kept",
      route.segments.size(), secs.c_str());
    return;
  }
  const bool safe_by_length = check_reroute_safety(*current_route_, route);
  if (two_legs) {
    nero_final_goal_ = current_route_->goal_pose;
    nero_leg_goal_ = leg_goal;
    nero_leg_wp_ = msg->poses[1];
    nero_leg_wp_reached_ = false;
    nero_leg_stamp_ = route.header.stamp;
    RCLCPP_INFO(
      get_logger(), "[NERO_LC_GIVEUP] two legs: first to (%.1f, %.1f), then the goal (%.1f, %.1f)", leg_goal.position.x,
      leg_goal.position.y, nero_final_goal_.position.x, nero_final_goal_.position.y);
  }
  change_route(route);
  change_state(RouteState::SET);
  RCLCPP_INFO(
    get_logger(),
    "[NERO_LC_GIVEUP] re-routed: carry on from lane %ld into lane %ld, then to the same goal (%zu sections; re-route "
    "length check %s)",
    route.segments.at(0).preferred_primitive.id, route.segments.at(1).preferred_primitive.id, route.segments.size(),
    safe_by_length ? "passed" : "short, accepted: the path to the lane end is unchanged");
}

void MissionPlanner::on_clear_route(
  const ClearRoute::Request::SharedPtr, const ClearRoute::Response::SharedPtr res)
{
  if (!is_mission_planner_ready_) {
    using ResponseCode = autoware_adapi_v1_msgs::msg::ResponseStatus;
    throw service_utils::ServiceException(
      ResponseCode::NO_EFFECT, "The mission planner is not ready.", true);
  }

  change_route();
  change_state(RouteState::UNSET);
  res->status.success = true;
}

void MissionPlanner::on_set_lanelet_route(
  const SetLaneletRoute::Request::SharedPtr req, const SetLaneletRoute::Response::SharedPtr res)
{
  using ResponseCode = autoware_adapi_v1_msgs::srv::SetRoute::Response;
  const auto is_reroute = state_.state == RouteState::SET;

  if (state_.state != RouteState::UNSET && state_.state != RouteState::SET) {
    throw service_utils::ServiceException(
      ResponseCode::ERROR_INVALID_STATE, "The route cannot be set in the current state.");
  }
  if (!is_mission_planner_ready_) {
    throw service_utils::ServiceException(
      ResponseCode::ERROR_PLANNER_UNREADY, "The mission planner is not ready.");
  }
  if (is_reroute && !operation_mode_state_) {
    throw service_utils::ServiceException(
      ResponseCode::ERROR_PLANNER_UNREADY, "Operation mode state is not received.");
  }

  const bool is_autonomous_driving =
    operation_mode_state_ ? operation_mode_state_->mode == OperationModeState::AUTONOMOUS &&
                              operation_mode_state_->is_autoware_control_enabled
                          : false;

  if (is_reroute && !allow_reroute_in_autonomous_mode_ && is_autonomous_driving) {
    throw service_utils::ServiceException(
      ResponseCode::ERROR_INVALID_STATE, "Reroute is not allowed in autonomous mode.");
  }

  if (is_reroute && is_autonomous_driving) {
    const auto reroute_availability = sub_reroute_availability_.take_data();
    if (!reroute_availability || !reroute_availability->availability) {
      throw service_utils::ServiceException(
        ResponseCode::ERROR_INVALID_STATE,
        "Cannot reroute as the planner is not in lane following.");
    }
  }

  change_state(is_reroute ? RouteState::REROUTING : RouteState::ROUTING);
  const auto route = create_route(*req);

  if (route.segments.empty()) {
    cancel_route();
    change_state(is_reroute ? RouteState::SET : RouteState::UNSET);
    throw service_utils::ServiceException(
      ResponseCode::ERROR_PLANNER_FAILED, "The planned route is empty.");
  }

  if (is_reroute && is_autonomous_driving && !check_reroute_safety(*current_route_, route)) {
    cancel_route();
    change_state(RouteState::SET);
    throw service_utils::ServiceException(
      ResponseCode::ERROR_REROUTE_FAILED, "New route is not safe. Reroute failed.");
  }

  change_route(route);
  change_state(RouteState::SET);
  res->status.success = true;

  publish_pose_log(odometry_->pose.pose, "initial");
  publish_pose_log(req->goal_pose, "goal");
}

void MissionPlanner::on_set_waypoint_route(
  const SetWaypointRoute::Request::SharedPtr req, const SetWaypointRoute::Response::SharedPtr res)
{
  using ResponseCode = autoware_adapi_v1_msgs::srv::SetRoutePoints::Response;
  const auto is_reroute = state_.state == RouteState::SET;

  if (state_.state != RouteState::UNSET && state_.state != RouteState::SET) {
    throw service_utils::ServiceException(
      ResponseCode::ERROR_INVALID_STATE, "The route cannot be set in the current state.");
  }
  if (!is_mission_planner_ready_) {
    throw service_utils::ServiceException(
      ResponseCode::ERROR_PLANNER_UNREADY, "The mission planner is not ready.");
  }
  if (is_reroute && !operation_mode_state_) {
    throw service_utils::ServiceException(
      ResponseCode::ERROR_PLANNER_UNREADY, "Operation mode state is not received.");
  }

  const bool is_autonomous_driving =
    operation_mode_state_ ? operation_mode_state_->mode == OperationModeState::AUTONOMOUS &&
                              operation_mode_state_->is_autoware_control_enabled
                          : false;

  if (is_reroute && is_autonomous_driving) {
    const auto reroute_availability = sub_reroute_availability_.take_data();
    if (!reroute_availability || !reroute_availability->availability) {
      throw service_utils::ServiceException(
        ResponseCode::ERROR_INVALID_STATE,
        "Cannot reroute as the planner is not in lane following.");
    }
  }

  change_state(is_reroute ? RouteState::REROUTING : RouteState::ROUTING);
  const auto route = create_route(*req);

  if (route.segments.empty()) {
    cancel_route();
    change_state(is_reroute ? RouteState::SET : RouteState::UNSET);
    throw service_utils::ServiceException(
      ResponseCode::ERROR_PLANNER_FAILED, "The planned route is empty.");
  }

  if (is_reroute && is_autonomous_driving && !check_reroute_safety(*current_route_, route)) {
    cancel_route();
    change_state(RouteState::SET);
    throw service_utils::ServiceException(
      ResponseCode::ERROR_REROUTE_FAILED, "New route is not safe. Reroute failed.");
  }

  change_route(route);
  change_state(RouteState::SET);
  res->status.success = true;

  publish_pose_log(odometry_->pose.pose, "initial");
  publish_pose_log(req->goal_pose, "goal");
}

void MissionPlanner::change_route()
{
  current_route_ = nullptr;
  planner_->clearRoute();
  arrival_checker_.set_goal();

  // TODO(Takagi, Isamu): publish an empty route here
  // pub_route_->publish();
  // pub_marker_->publish();
}

void MissionPlanner::change_route(const LaneletRoute & route)
{
  PoseWithUuidStamped goal;
  goal.header = route.header;
  goal.pose = route.goal_pose;
  goal.uuid = route.uuid;

  current_route_ = std::make_shared<LaneletRoute>(route);
  planner_->updateRoute(route);
  arrival_checker_.set_goal(
    goal, autoware::freespace_planner::ends_with_pull_in(lanelet_map_ptr_, goal.pose.position));

  pub_route_->publish(route);
  pub_marker_->publish(planner_->visualize(route));
}

void MissionPlanner::cancel_route()
{
  // Restore planner state that changes with create_route function.
  if (current_route_) {
    planner_->updateRoute(*current_route_);
  }
}

LaneletRoute MissionPlanner::create_route(const SetLaneletRoute::Request & req)
{
  const auto & header = req.header;
  const auto & segments = req.segments;
  const auto & goal_pose = req.goal_pose;
  const auto & uuid = req.uuid;
  const auto & allow_goal_modification = req.allow_modification;

  return create_route(header, segments, goal_pose, uuid, allow_goal_modification);
}

LaneletRoute MissionPlanner::create_route(const SetWaypointRoute::Request & req)
{
  const auto & header = req.header;
  const auto & waypoints = req.waypoints;
  const auto & goal_pose = req.goal_pose;
  const auto & uuid = req.uuid;
  const auto & allow_goal_modification = req.allow_modification;

  return create_route(
    header, waypoints, odometry_->pose.pose, goal_pose, uuid, allow_goal_modification);
}

LaneletRoute MissionPlanner::create_route(const PoseWithUuidStamped & msg)
{
  const auto & header = msg.header;
  const auto & goal_pose = msg.pose;
  const auto & uuid = msg.uuid;
  const auto & allow_goal_modification = current_route_->allow_modification;

  // NOTE: Reroute by modifed goal is assumed to be a slight modification near the goal lane.
  //       It is assumed that ego and goal are on the extension of the current route at least.
  //       Therefore, the start pose is the start pose of the current route if it exists.
  //       This prevents the route from becoming shorter due to reroute.
  //       Also, use start pose and waypoints that are on the preferred lanelet of the current route
  //       as much as possible.
  //       For this process, refer to RouteHandler::planPathLaneletsBetweenCheckpoints() or
  //       https://github.com/autowarefoundation/autoware_universe/pull/8238 too.
  const auto & start_pose = current_route_ ? current_route_->start_pose : odometry_->pose.pose;
  std::vector<Pose> waypoints{};
  if (current_route_) {
    waypoints.push_back(odometry_->pose.pose);
  }

  return create_route(header, waypoints, start_pose, goal_pose, uuid, allow_goal_modification);
}

LaneletRoute MissionPlanner::create_route(
  const Header & header, const std::vector<LaneletSegment> & segments, const Pose & goal_pose,
  const UUID & uuid, const bool allow_goal_modification)
{
  LaneletRoute route;
  route.header.stamp = header.stamp;
  route.header.frame_id = map_frame_;
  route.start_pose = odometry_->pose.pose;
  route.goal_pose = transform_pose(goal_pose, header);
  route.segments = segments;
  route.uuid = uuid;
  route.allow_modification = allow_goal_modification;
  return route;
}

LaneletRoute MissionPlanner::create_route(
  const Header & header, const std::vector<Pose> & waypoints, const Pose & start_pose,
  const Pose & goal_pose, const UUID & uuid, const bool allow_goal_modification)
{
  PlannerPlugin::RoutePoints points;
  points.push_back(start_pose);
  for (const auto & waypoint : waypoints) {
    points.push_back(transform_pose(waypoint, header));
  }
  points.push_back(transform_pose(goal_pose, header));

  LaneletRoute route = planner_->plan(points);
  route.header.stamp = header.stamp;
  route.header.frame_id = map_frame_;
  route.uuid = uuid;
  route.allow_modification = allow_goal_modification;
  return route;
}

bool MissionPlanner::check_reroute_safety(
  const LaneletRoute & original_route, const LaneletRoute & target_route)
{
  if (
    original_route.segments.empty() || target_route.segments.empty() || !map_ptr_ ||
    !lanelet_map_ptr_ || !odometry_) {
    RCLCPP_ERROR(get_logger(), "Check reroute safety failed. Route, map or odometry is not set.");
    return false;
  }

  const auto current_velocity = odometry_->twist.twist.linear.x;

  // if vehicle is stopped, do not check safety
  if (current_velocity < 0.01) {
    return true;
  }

  auto hasSamePrimitives = [](
                             const std::vector<LaneletPrimitive> & original_primitives,
                             const std::vector<LaneletPrimitive> & target_primitives) {
    if (original_primitives.size() != target_primitives.size()) {
      return false;
    }

    for (const auto & primitive : original_primitives) {
      const auto has_same = [&](const auto & p) { return p.id == primitive.id; };
      const bool is_same =
        std::find_if(target_primitives.begin(), target_primitives.end(), has_same) !=
        target_primitives.end();
      if (!is_same) {
        return false;
      }
    }
    return true;
  };

  // =============================================================================================
  // NOTE: the target route is calculated while ego is driving on the original route, so basically
  // the first lane of the target route should be in the original route lanelets. So the common
  // segment interval matches the beginning of the target route. The exception is that if ego is
  // on an intersection lanelet, getClosestLanelet() may not return the same lanelet which exists
  // in the original route. In that case the common segment interval does not match the beginning of
  // the target lanelet
  // =============================================================================================
  const auto start_idx_opt =
    std::invoke([&]() -> std::optional<std::pair<size_t /* original */, size_t /* target */>> {
      for (size_t i = 0; i < original_route.segments.size(); ++i) {
        const auto & original_segment = original_route.segments.at(i).primitives;
        for (size_t j = 0; j < target_route.segments.size(); ++j) {
          const auto & target_segment = target_route.segments.at(j).primitives;
          if (hasSamePrimitives(original_segment, target_segment)) {
            return std::make_pair(i, j);
          }
        }
      }
      return std::nullopt;
    });
  if (!start_idx_opt.has_value()) {
    RCLCPP_ERROR(
      get_logger(), "Check reroute safety failed. Cannot find the start index of the route.");
    return false;
  }
  const auto [start_idx_original, start_idx_target] = start_idx_opt.value();

  // find last idx that matches the target primitives
  size_t end_idx_original = start_idx_original;
  size_t end_idx_target = start_idx_target;
  for (size_t i = 1; i < target_route.segments.size() - start_idx_target; ++i) {
    if (start_idx_original + i > original_route.segments.size() - 1) {
      break;
    }

    const auto & original_primitives =
      original_route.segments.at(start_idx_original + i).primitives;
    const auto & target_primitives = target_route.segments.at(start_idx_target + i).primitives;
    if (!hasSamePrimitives(original_primitives, target_primitives)) {
      break;
    }
    end_idx_original = start_idx_original + i;
    end_idx_target = start_idx_target + i;
  }

  // at the very first transition from main/MRM to MRM/main, the requested route from the
  // route_selector may not begin from ego current lane (because route_selector requests the
  // previous route once, and then replan)
  const bool ego_is_on_first_target_section = std::any_of(
    target_route.segments.front().primitives.begin(),
    target_route.segments.front().primitives.end(), [&](const auto & primitive) {
      const auto lanelet = lanelet_map_ptr_->laneletLayer.get(primitive.id);
      return lanelet::utils::isInLanelet(target_route.start_pose, lanelet);
    });
  if (!ego_is_on_first_target_section) {
    RCLCPP_ERROR(
      get_logger(),
      "Check reroute safety failed. Ego is not on the first section of target route.");
    return false;
  }

  // if the front of target route is not the front of common segment, it is expected that the front
  // of the target route is conflicting with another lane which is equal to original
  // route[start_idx_original-1]
  double accumulated_length = 0.0;

  if (start_idx_target != 0 && start_idx_original > 1) {
    // compute distance from the current pose to the beginning of the common segment
    const auto current_pose = target_route.start_pose;
    const auto primitives = original_route.segments.at(start_idx_original - 1).primitives;
    lanelet::ConstLanelets start_lanelets;
    for (const auto & primitive : primitives) {
      const auto lanelet = lanelet_map_ptr_->laneletLayer.get(primitive.id);
      start_lanelets.push_back(lanelet);
    }
    // closest lanelet in start lanelets
    lanelet::ConstLanelet closest_lanelet;
    if (!lanelet::utils::query::getClosestLanelet(start_lanelets, current_pose, &closest_lanelet)) {
      RCLCPP_ERROR(get_logger(), "Check reroute safety failed. Cannot find the closest lanelet.");
      return false;
    }

    const auto & centerline_2d = lanelet::utils::to2D(closest_lanelet.centerline());
    const auto lanelet_point = lanelet::utils::conversion::toLaneletPoint(current_pose.position);
    const auto arc_coordinates = lanelet::geometry::toArcCoordinates(
      centerline_2d, lanelet::utils::to2D(lanelet_point).basicPoint());
    const double dist_to_current_pose = arc_coordinates.length;
    const double lanelet_length = lanelet::utils::getLaneletLength2d(closest_lanelet);
    accumulated_length = lanelet_length - dist_to_current_pose;
  } else {
    // compute distance from the current pose to the end of the current lanelet
    const auto current_pose = target_route.start_pose;
    const auto primitives = original_route.segments.at(start_idx_original).primitives;
    lanelet::ConstLanelets start_lanelets;
    for (const auto & primitive : primitives) {
      const auto lanelet = lanelet_map_ptr_->laneletLayer.get(primitive.id);
      start_lanelets.push_back(lanelet);
    }
    // closest lanelet in start lanelets
    lanelet::ConstLanelet closest_lanelet;
    if (!lanelet::utils::query::getClosestLanelet(start_lanelets, current_pose, &closest_lanelet)) {
      RCLCPP_ERROR(get_logger(), "Check reroute safety failed. Cannot find the closest lanelet.");
      return false;
    }

    const auto & centerline_2d = lanelet::utils::to2D(closest_lanelet.centerline());
    const auto lanelet_point = lanelet::utils::conversion::toLaneletPoint(current_pose.position);
    const auto arc_coordinates = lanelet::geometry::toArcCoordinates(
      centerline_2d, lanelet::utils::to2D(lanelet_point).basicPoint());
    const double dist_to_current_pose = arc_coordinates.length;
    const double lanelet_length = lanelet::utils::getLaneletLength2d(closest_lanelet);
    accumulated_length = lanelet_length - dist_to_current_pose;
  }

  // compute distance from the start_idx+1 to end_idx
  for (size_t i = start_idx_original + 1; i <= end_idx_original; ++i) {
    const auto primitives = original_route.segments.at(i).primitives;
    if (primitives.empty()) {
      break;
    }

    std::vector<double> lanelets_length(primitives.size());
    for (size_t primitive_idx = 0; primitive_idx < primitives.size(); ++primitive_idx) {
      const auto & primitive = primitives.at(primitive_idx);
      const auto & lanelet = lanelet_map_ptr_->laneletLayer.get(primitive.id);
      lanelets_length.at(primitive_idx) = (lanelet::utils::getLaneletLength2d(lanelet));
    }
    accumulated_length += *std::min_element(lanelets_length.begin(), lanelets_length.end());
  }

  // check if the goal is inside of the target terminal lanelet
  const auto & target_end_primitives = target_route.segments.at(end_idx_target).primitives;
  const auto & target_goal = target_route.goal_pose;
  for (const auto & target_end_primitive : target_end_primitives) {
    const auto lanelet = lanelet_map_ptr_->laneletLayer.get(target_end_primitive.id);
    if (lanelet::utils::isInLanelet(target_goal, lanelet)) {
      const auto target_goal_position =
        lanelet::utils::conversion::toLaneletPoint(target_goal.position);
      const double dist_to_goal = lanelet::geometry::toArcCoordinates(
                                    lanelet::utils::to2D(lanelet.centerline()),
                                    lanelet::utils::to2D(target_goal_position).basicPoint())
                                    .length;
      const double target_lanelet_length = lanelet::utils::getLaneletLength2d(lanelet);
      // NOTE: `accumulated_length` here contains the length of the entire target_end_primitive, so
      // the remaining distance from the goal to the end of the target_end_primitive needs to be
      // subtracted.
      const double remaining_dist = target_lanelet_length - dist_to_goal;
      accumulated_length = std::max(accumulated_length - remaining_dist, 0.0);
      break;
    }
  }

  // check safety
  const double safety_length =
    std::max(current_velocity * reroute_time_threshold_, minimum_reroute_length_);
  if (accumulated_length > safety_length) {
    return true;
  }

  RCLCPP_WARN(
    get_logger(),
    "Length of lane where original and B target (= %f) is less than safety length (= %f), so "
    "reroute is not safe.",
    accumulated_length, safety_length);
  return false;
}
}  // namespace autoware::mission_planner_universe

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::mission_planner_universe::MissionPlanner)
