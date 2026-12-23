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

#include "autoware/behavior_path_planner/planner_manager.hpp"

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/nero_mu.hpp"  // NERO_BPP_ABORT_KEEP_SOA (copy-free path offsets)
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"
#include "autoware_utils/ros/debug_publisher.hpp"
#include "autoware_utils/system/stop_watch.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>  // NERO_BPP_ABORT_KEEP_SOA
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>  // NERO_BPP_OFFROUTE_NEAR
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <magic_enum.hpp>
#include <tf2/utils.h>  // NERO_BPP_EXIT_LANE

#include <boost/geometry.hpp>
#include <boost/scope_exit.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <optional>
#include <sstream>  // NERO_BPP_OFFROUTE_NEAR
#include <iostream>
#include <memory>
#include <mutex>  // NERO_BPP_EXIT_LANE
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
PlannerManager::PlannerManager(rclcpp::Node & node)
: plugin_loader_(
    "autoware_behavior_path_planner",
    "autoware::behavior_path_planner::SceneModuleManagerInterface"),
  logger_(node.get_logger().get_child("planner_manager")),
  clock_(*node.get_clock()),
  last_valid_reference_path_(std::nullopt)
{
  current_route_lanelet_ = std::make_shared<std::optional<lanelet::ConstLanelet>>(std::nullopt);
  processing_time_.emplace("total_time", 0.0);
  debug_publisher_ptr_ = std::make_unique<DebugPublisher>(&node, "~/debug");
  state_publisher_ptr_ = std::make_unique<DebugPublisher>(&node, "~/debug");
}

void PlannerManager::launchScenePlugin(rclcpp::Node & node, const std::string & name)
{
  if (plugin_loader_.isClassAvailable(name)) {
    const auto plugin = plugin_loader_.createSharedInstance(name);
    plugin->init(&node);

    // Check if the plugin is already registered.
    for (const auto & running_plugin : manager_ptrs_) {
      if (plugin->name() == running_plugin->name()) {
        RCLCPP_WARN_STREAM(node.get_logger(), "The plugin '" << name << "' is already loaded.");
        return;
      }
    }

    registerSceneModuleManager(plugin);
    RCLCPP_DEBUG_STREAM(node.get_logger(), "The scene plugin '" << name << "' is loaded.");
  } else {
    RCLCPP_ERROR_STREAM(node.get_logger(), "The scene plugin '" << name << "' is not available.");
  }
}

void PlannerManager::registerSceneModuleManager(const SceneModuleManagerPtr & manager)
{
  manager_ptrs_.push_back(manager);
  processing_time_.emplace(manager->name(), 0.0);
}

void PlannerManager::endModulesOfTheLaneLeft(const SubPlannerManager & changed_slot)
{
  for (auto & slot : planner_manager_slots_) {
    if (&slot == &changed_slot) {
      return;
    }
    for (const auto & module : slot.approved_modules()) {
      RCLCPP_INFO(
        logger_, "%s ends: a lane change has ended, and it was planned for the lane that was left",
        module->name().c_str());
    }
    slot.endModules();
  }
}

void PlannerManager::configureModuleSlot(
  const std::vector<std::vector<std::string>> & slot_configuration)
{
  std::unordered_map<std::string, SceneModuleManagerPtr> registered_modules;
  for (const auto & manager_ptr : manager_ptrs_) {
    registered_modules[manager_ptr->name()] = manager_ptr;
  }

  for (const auto & slot : slot_configuration) {
    SubPlannerManager sub_manager(current_route_lanelet_, processing_time_, debug_info_);
    for (const auto & module_name : slot) {
      if (const auto it = registered_modules.find(module_name); it != registered_modules.end()) {
        sub_manager.addSceneModuleManager(it->second);
      } else {
        // TODO(Mamoru Sobue): use LOG
        std::cout << module_name << " registered in slot_configuration is not registered, skipping"
                  << std::endl;
      }
    }
    if (sub_manager.getSceneModuleManager().size() != 0) {
      planner_manager_slots_.push_back(sub_manager);
      // TODO(Mamoru Sobue): use LOG
      std::cout << "added a slot with " << sub_manager.getSceneModuleManager().size() << " modules"
                << std::endl;
    }
  }
}

// NERO_BPP_FIX_10989=1: port of upstream #10989: the output path is resampled here, before the combined drivable area is
// generated for it (upstream moved the resampling out of BehaviorPathPlannerNode::getPath, which then returns the path
// as it is; the drivable area was made for the unresampled path). Unset = the car (resampled in getPath, after).
bool nero_bpp_fix_10989()
{
  static const bool fix = [] {
    const char * v = std::getenv("NERO_BPP_FIX_10989");
    return v != nullptr && std::atoi(v) > 0;
  }();
  return fix;
}

namespace
{
// joinoff S13 2026-11-28: NERO_BPP_OFFROUTE_START=<max m> (1 = 6.0). Stock: a robot that is in no route lanelet with no module
// running gets createGoalAroundPath (a 1 m path AT THE GOAL) and no scene module is asked: at a route start from a stand off every
// lanelet (hand-parked beside the lane) the trajectory is tens of metres from the robot -> planning_validator ERROR -> MRM.
// With the switch: while the robot is out of route, STOPPED and within 1.0 m of the route's original start pose, only the slot that
// holds start_planner is run (every other module is not asked), until start_planner ends. When start_planner does not take the
// start, the output is a stop path AT the robot (two points, zero speed, a drivable area around the path) with the reason logged.
// The join itself (or the stand, with its reason) is start_planner's, under the same switch. Unset = stock.
struct OffRouteStartCfg
{
  bool on{false};
  double max_m{6.0};
};
const OffRouteStartCfg & offRouteStartCfg()
{
  static const OffRouteStartCfg cfg = [] {
    OffRouteStartCfg c;
    const char * e = std::getenv("NERO_BPP_OFFROUTE_START");
    if (!e || !*e || std::string(e) == "0") return c;
    c.on = true;
    try {
      const double v = std::stod(e);
      if (v > 1.0 + 1e-9) c.max_m = v;
    } catch (...) {
    }
    std::fprintf(
      stderr,
      "[NERO_BPP_OFFROUTE_START] on (behavior_path_planner): out of route + stopped + at the route start -> only start_planner is "
      "asked (a join is planned up to %.1f m from the route lanelet), else a stop path at the robot\n",
      c.max_m);
    return c;
  }();
  return cfg;
}
struct OffRouteStartState
{
  bool active{false};
  std::string logged{};
};
OffRouteStartState & offRouteStartState()
{
  static OffRouteStartState s;
  return s;
}
double offRouteDistanceToLanelet(const lanelet::ConstLanelet & ll, const geometry_msgs::msg::Pose & pose)
{
  // 0 inside the lanelet
  return boost::geometry::distance(
    lanelet::BasicPoint2d(pose.position.x, pose.position.y), ll.polygon2d().basicPolygon());
}
// a stop path at the robot: the robot's pose and a point 1 m ahead, zero speed, the drivable area made around the path (as for a
// free-space pull-out) so that nothing downstream measures it against lanes the robot is not in
BehaviorModuleOutput offRouteStandOutput(
  const std::shared_ptr<PlannerData> & data, const lanelet::ConstLanelet & route_lanelet)
{
  BehaviorModuleOutput output;
  const auto & pose = data->self_odometry->pose.pose;
  PathWithLaneId path;
  path.header = data->route_handler->getRouteHeader();
  for (const double ahead : {0.0, 1.0}) {
    PathPointWithLaneId p{};
    p.point.pose = autoware_utils::calc_offset_pose(pose, ahead, 0.0, 0.0);
    p.point.longitudinal_velocity_mps = 0.0;
    p.lane_ids.push_back(route_lanelet.id());
    path.points.push_back(p);
  }
  output.path = path;
  output.reference_path = path;
  output.drivable_area_info.drivable_margin = 1.5 * data->parameters.vehicle_width;
  return output;
}

// hopass 2026-12-09 (field case D, 12-08 20:14 on e66; A 12-09 08:56): NERO_BPP_OFFROUTE_NEAR=<m>,<deg> (1 = 1.5,45). Stock: the
// moment base_link leaves the route lanelets with no scene module running (a person driving 1.3 m right of the plan, 20 deg off,
// base_link 0.1-0.3 m over the lane's right line) the output is createGoalAroundPath = a 1 m path AT THE GOAL, 0 km/h: the
// trajectory is hundreds of metres from the car (validator ERROR, the bridge reads "the path is 900 m from the car"). With the
// switch, while the car is out of route with no module running, OUTSIDE the current route lanelet by at most <m> and its heading
// within <deg> of that lanelet's direction (rolling or standing), the scene modules run as in route on the reference path of the
// current route lanelet (what stock does once any module is running). NERO_BPP_OFFROUTE_START's stopped-at-the-route-start case
// keeps priority; "ego beyond the goal" (inside the goal lanelet, or past the goal by > 1 m beside it) stays stock. Unset = stock.
struct OffRouteNearCfg
{
  bool on{false};
  double max_m{1.5};
  double max_deg{45.0};
};
const OffRouteNearCfg & offRouteNearCfg()
{
  static const OffRouteNearCfg cfg = [] {
    OffRouteNearCfg c;
    const char * e = std::getenv("NERO_BPP_OFFROUTE_NEAR");
    if (!e || !*e || std::string(e) == "0") return c;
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
    if (v.empty() || !std::isfinite(v[0]) || v[0] <= 0.0) return c;
    c.on = true;
    if (!(v.size() == 1 && v[0] == 1.0)) c.max_m = v[0];  // "1" alone = the defaults
    if (v.size() >= 2 && std::isfinite(v[1]) && v[1] > 0.0 && v[1] < 90.0) c.max_deg = v[1];
    std::fprintf(
      stderr,
      "[NERO_BPP_OFFROUTE_NEAR] on (behavior_path_planner): out of route, no module running, <= %.2f m outside the route lanelet "
      "and <= %.0f deg off its direction -> the scene modules run on the lane's reference path (stock: a 1 m path at the goal)\n",
      c.max_m, c.max_deg);
    return c;
  }();
  return cfg;
}
struct OffRouteNearState
{
  bool active{false};
  bool known{false};
  std::chrono::steady_clock::time_point last_log{};
  int unlogged{0};
};
OffRouteNearState & offRouteNearState()
{
  static OffRouteNearState s;
  return s;
}
// one line per entry / exit, at most one per 2 s (changes in between are counted in the next line)
void offRouteNearLog(const bool active, const std::string & what)
{
  auto & st = offRouteNearState();
  if (st.known && st.active == active) return;
  const bool first = !st.known;
  st.known = true;
  st.active = active;
  if (first && !active) return;
  const auto now = std::chrono::steady_clock::now();
  if (now - st.last_log < std::chrono::seconds(2)) {
    ++st.unlogged;
    return;
  }
  st.last_log = now;
  std::fprintf(
    stderr, "[NERO_BPP_OFFROUTE_NEAR] %s%s\n", what.c_str(),
    st.unlogged > 0 ? (" (" + std::to_string(st.unlogged) + " changes in the last 2 s not logged)").c_str() : "");
  st.unlogged = 0;
}
double nearYaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
double nearAngleDiffDeg(const double a, const double b)
{
  return std::abs(std::remainder(a - b, 2.0 * M_PI)) * 180.0 / M_PI;
}

// This is a temporary process until motion planning can take the terminal pose into account
bool keep_input_points(const std::vector<std::shared_ptr<SceneModuleStatus>> & statuses)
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
}  // namespace

BehaviorModuleOutput PlannerManager::run(const std::shared_ptr<PlannerData> & data)
{
  resetProcessingTime();
  StopWatch<std::chrono::milliseconds> stop_watch;
  stop_watch.tic("total_time");
  BOOST_SCOPE_EXIT((&processing_time_)(&stop_watch))
  {
    processing_time_.at("total_time") += stop_watch.toc("total_time", true);
  }
  BOOST_SCOPE_EXIT_END;

  debug_info_.scene_status.clear();
  debug_info_.slot_status.clear();

  if (!current_route_lanelet_->has_value()) resetCurrentRouteLanelet(data);

  std::for_each(
    manager_ptrs_.begin(), manager_ptrs_.end(), [&data](const auto & m) { m->setData(data); });

  const bool is_any_approved_module_running = std::any_of(
    planner_manager_slots_.begin(), planner_manager_slots_.end(), [&](const auto & slot) {
      return slot.isAnyApprovedPred([](const auto & m) {
        const auto status = m->getCurrentStatus();
        return status == ModuleStatus::RUNNING || status == ModuleStatus::WAITING_APPROVAL;
      });
    });

  // IDLE is a state in which an execution has been requested but not yet approved.
  // once approved, it basically turns to running.
  const bool is_any_candidate_module_running_or_idle = std::any_of(
    planner_manager_slots_.begin(), planner_manager_slots_.end(), [](const auto & slot) {
      return slot.isAnyCandidatePred([](const auto & m) {
        const auto status = m->getCurrentStatus();
        return status == ModuleStatus::RUNNING || status == ModuleStatus::WAITING_APPROVAL ||
               status == ModuleStatus::IDLE;
      });
    });

  const bool is_any_module_running =
    is_any_approved_module_running || is_any_candidate_module_running_or_idle;

  updateCurrentRouteLanelet(data, is_any_approved_module_running);

  const bool is_out_of_route = utils::isEgoOutOfRoute(
    data->self_odometry->pose.pose, current_route_lanelet_->value(), data->prev_modified_goal,
    data->route_handler);

  // joinoff S13: NERO_BPP_OFFROUTE_START (see offRouteStartCfg). nero_offroute_start = this cycle only start_planner's slot is run.
  const auto is_start_planner = [](const auto & m) { return m->name() == "start_planner"; };
  const auto start_planner_holds = [&]() {
    return std::any_of(
      planner_manager_slots_.begin(), planner_manager_slots_.end(), [&](const auto & slot) {
        return slot.isAnyApprovedPred(is_start_planner) || slot.isAnyCandidatePred(is_start_planner);
      });
  };
  const bool nero_offroute_start = std::invoke([&]() {
    auto & st = offRouteStartState();
    if (!offRouteStartCfg().on) return false;
    if (is_any_module_running) {
      // entered at a stand (below): kept until start_planner ends, also once the robot is inside the lane, so that the join is
      // one manoeuvre. Any other module running (a drive that left the route) = stock.
      st.active = st.active && start_planner_holds();
      return st.active;
    }
    st.active = false;
    if (!is_out_of_route) return false;
    const auto & pose = data->self_odometry->pose.pose;
    const auto & twist = data->self_odometry->twist.twist.linear;
    const bool stopped = std::hypot(twist.x, twist.y) < 0.05;
    const auto start_pose = data->route_handler->getOriginalStartPose();
    const bool at_route_start =
      std::hypot(start_pose.position.x - pose.position.x, start_pose.position.y - pose.position.y) <=
      1.0;
    // in no lanelet of the route (excludes "ego is beyond the goal", which is out of route inside the goal lanelet)
    const bool off_lanelet = offRouteDistanceToLanelet(current_route_lanelet_->value(), pose) > 1e-3;
    if (!(stopped && at_route_start && off_lanelet)) return false;
    // a start inside a parking lot is the parking scenario's (freespace planner): stock here
    lanelet::ConstPolygon3d parking_lot;
    const lanelet::LaneletMapConstPtr map_ptr = data->route_handler->getLaneletMapPtr();
    if (lanelet::utils::query::getLinkedParkingLot(
          lanelet::BasicPoint2d(pose.position.x, pose.position.y), map_ptr, &parking_lot)) {
      return false;
    }
    st.active = true;
    return true;
  });

  // hopass: NERO_BPP_OFFROUTE_NEAR (see offRouteNearCfg): just outside the route lanelet, roughly along it -> run as in route
  const bool nero_offroute_near = std::invoke([&]() {
    if (!offRouteNearCfg().on || is_any_module_running || nero_offroute_start) return false;
    if (!is_out_of_route) {
      offRouteNearLog(false, "ended: back in the route");
      return false;
    }
    const auto & cfg = offRouteNearCfg();
    const auto & route_lanelet = current_route_lanelet_->value();
    if (route_lanelet.id() == lanelet::InvalId || route_lanelet.centerline().size() < 2) return false;  // no route lanelet: stock
    const auto & pose = data->self_odometry->pose.pose;
    const double dist = offRouteDistanceToLanelet(route_lanelet, pose);
    const double dyaw =
      nearAngleDiffDeg(lanelet::utils::getLaneletAngle(route_lanelet, pose.position), nearYaw(pose.orientation));
    const double speed =
      std::hypot(data->self_odometry->twist.twist.linear.x, data->self_odometry->twist.twist.linear.y);
    char buf[384];
    // inside the route lanelet and still "out of route" = ego beyond the goal (stock); likewise past the goal beside it
    bool beyond_goal = dist <= 1e-3;
    lanelet::ConstLanelet goal_lane;
    if (!beyond_goal && data->route_handler->getGoalLanelet(&goal_lane) && goal_lane.id() == route_lanelet.id()) {
      const double ego_s = lanelet::utils::getArcCoordinates({goal_lane}, pose).length;
      const double goal_s = lanelet::utils::getArcCoordinates({goal_lane}, data->route_handler->getGoalPose()).length;
      beyond_goal = ego_s > goal_s + 1.0;
    }
    const bool near = !beyond_goal && dist <= cfg.max_m && dyaw <= cfg.max_deg;
    if (near) {
      std::snprintf(
        buf, sizeof(buf),
        "out of route, no module running: %.2f m outside route lanelet %ld, %.1f deg off it, %.2f m/s -> the scene modules run "
        "on its reference path (stock: a 1 m path at the goal)",
        dist, static_cast<long>(route_lanelet.id()), dyaw, speed);
    } else {
      std::snprintf(
        buf, sizeof(buf), "ended: %s (%.2f m outside route lanelet %ld, %.1f deg off it, %.2f m/s) -> stock goal-around path",
        beyond_goal ? "ego beyond the goal" : (dist > cfg.max_m ? "too far" : "heading too far off"), dist,
        static_cast<long>(route_lanelet.id()), dyaw, speed);
    }
    offRouteNearLog(near, buf);
    return near;
  });

  if (!is_any_module_running && is_out_of_route && !nero_offroute_start && !nero_offroute_near) {
    BehaviorModuleOutput result_output = utils::createGoalAroundPath(data);
    RCLCPP_WARN_THROTTLE(
      logger_, clock_, 5000,
      "Ego is out of route, no module is running. Skip running scene modules.");
    generateCombinedDrivableArea(result_output, data);
    return result_output;
  }

  SlotOutput result_output = SlotOutput{
    getReferencePath(data),
    false,
    false,
    false,
  };

  for (auto & planner_manager_slot : planner_manager_slots_) {
    if (nero_offroute_start) {
      // NERO_BPP_OFFROUTE_START: only the slot that holds start_planner (the other slots have nothing running)
      const auto & managers = planner_manager_slot.getSceneModuleManager();
      if (std::none_of(managers.begin(), managers.end(), is_start_planner)) {
        debug_info_.slot_status.push_back(SlotStatus::NORMAL);
        continue;
      }
    }
    if (result_output.is_upstream_failed_approved) {
      // clear all candidate/approved modules of all subsequent slots, and keep result_output as is
      planner_manager_slot.endModules();
      debug_info_.slot_status.push_back(SlotStatus::UPSTREAM_APPROVED_FAILED);
    } else if (result_output.is_upstream_waiting_approved) {
      result_output = planner_manager_slot.propagateWithWaitingApproved(data, result_output);
      debug_info_.slot_status.push_back(SlotStatus::UPSTREAM_WAITING_APPROVED);
    } else if (result_output.is_upstream_candidate_exclusive) {
      result_output = planner_manager_slot.propagateWithExclusiveCandidate(data, result_output);
      debug_info_.slot_status.push_back(SlotStatus::UPSTREAM_EXCLUSIVE_CANDIDATE);
    } else {
      result_output = planner_manager_slot.propagateFull(data, result_output);
      debug_info_.slot_status.push_back(SlotStatus::NORMAL);
    }
    if (planner_manager_slot.takeRouteLaneletReset()) {
      endModulesOfTheLaneLeft(planner_manager_slot);
    }
  }

  if (nero_offroute_start) {
    const auto & route_lanelet = current_route_lanelet_->value();
    const auto & pose = data->self_odometry->pose.pose;
    const bool holds = start_planner_holds();
    const bool stand = !holds && !is_any_module_running;
    if (stand) {
      // (with a module running at the cycle's start this is the cycle start_planner ended: its output stands)
      result_output.valid_output = offRouteStandOutput(data, route_lanelet);
    }
    if (holds || stand) {
      // one line per route and outcome
      const auto & uuid = data->route_handler->getRouteUuid().uuid;
      char key[48];
      std::snprintf(
        key, sizeof(key), "%s%02x%02x%02x%02x%02x%02x", holds ? "H" : "S", uuid[0], uuid[1], uuid[2], uuid[3],
        uuid[4], uuid[5]);
      auto & st = offRouteStartState();
      if (st.logged != key) {
        st.logged = key;
        std::fprintf(
          stderr,
          "[NERO_BPP_OFFROUTE_START] route start off every route lanelet (%.2f m from lanelet %ld): %s\n",
          offRouteDistanceToLanelet(route_lanelet, pose), static_cast<long>(route_lanelet.id()),
          holds ? "only start_planner is asked and it has the start (its own [NERO_BPP_OFFROUTE_START] line: join or stand)"
                : "start_planner did not take the start (its request conditions) -> stand (a stop path at "
                  "the robot)");
      }
    }
  }

  std::for_each(manager_ptrs_.begin(), manager_ptrs_.end(), [](const auto & m) {
    m->updateObserver();
    m->publishRTCStatus();
    m->publish_planning_factors();
  });

  if (nero_bpp_fix_10989()) {
    // resample the path prior to generating the drivable area
    result_output.valid_output.path = utils::resamplePathWithSpline(
      result_output.valid_output.path, data->parameters.output_path_interval,
      keep_input_points(getSceneModuleStatus()));
  }
  generateCombinedDrivableArea(result_output.valid_output, data);
  return result_output.valid_output;
}

// NOTE: To deal with some policies about drivable area generation, currently DrivableAreaInfo is
// quite messy. Needs to be refactored.
void PlannerManager::generateCombinedDrivableArea(
  BehaviorModuleOutput & output, const std::shared_ptr<PlannerData> & data) const
{
  if (output.path.points.empty()) {
    RCLCPP_ERROR_STREAM(logger_, "[generateCombinedDrivableArea] Output path is empty!");
    return;
  }

  const auto & di = output.drivable_area_info;
  constexpr double epsilon = 1e-3;

  const auto is_driving_forward_opt = autoware::motion_utils::isDrivingForward(output.path.points);
  const bool is_driving_forward = is_driving_forward_opt ? *is_driving_forward_opt : true;

  if (epsilon < std::abs(di.drivable_margin)) {
    // for single free space pull over
    utils::generateDrivableArea(
      output.path, data->parameters.vehicle_length, di.drivable_margin, is_driving_forward);
  } else if (di.is_already_expanded) {
    // for single side shift
    utils::generateDrivableArea(
      output.path, di.drivable_lanes, false, false, false, data, is_driving_forward);
  } else {
    const auto shorten_lanes = utils::cutOverlappedLanes(output.path, di.drivable_lanes);

    const auto & dp = data->drivable_area_expansion_parameters;
    const auto expanded_lanes = utils::expandLanelets(
      shorten_lanes, dp.drivable_area_left_bound_offset, dp.drivable_area_right_bound_offset,
      dp.drivable_area_types_to_skip);

    // for other modules where multiple modules may be launched
    utils::generateDrivableArea(
      output.path, expanded_lanes, di.enable_expanding_hatched_road_markings,
      di.enable_expanding_intersection_areas, di.enable_expanding_freespace_areas, data,
      is_driving_forward);
  }

  // extract obstacles from drivable area
  utils::extractObstaclesFromDrivableArea(output.path, di.obstacles);
}

namespace
{
// NERO_BPP_EXIT_LANE=1 (izpark-18 2026-12-21): on a route out of a registered parking spot (start inside a nero_spot, goal
// not; needs NERO_PARK_SPOT_OFFLANE=1) whose first lane does not cover the start, the current route lanelet is the route's
// FIRST lanelet until the robot is on it and heading along it (within ego_nearest_yaw_threshold). Upstream takes the route
// lanelet closest to the robot, by distance alone: at Izdihar home a left pull-out onto 2185222 on a route that comes back
// north past the spot (sim 12-21, g30 out the left) got 2185223, the lane that covers the spot. Lane driving then planned on
// 2185223, 5.5 m off, against the robot's heading; at the take-over the planning validator's yaw deviation and the lane
// departure checker's trajectory deviation -> MRM, standing 860 s. A route whose first lane covers the start (the right way
// out there) and every other route: upstream. Unset = upstream.
bool nero_exit_lane_on()
{
  static const bool on = [] {
    const char * v = std::getenv("NERO_BPP_EXIT_LANE");
    const char * o = std::getenv("NERO_PARK_SPOT_OFFLANE");
    return v && *v && std::string(v) != "0" && o && *o && std::string(o) != "0";
  }();
  return on;
}
bool nero_exit_in_spot(const lanelet::LaneletMapConstPtr & map, const double x, const double y)
{
  if (!map) return false;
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
  for (const auto & sp : spots) {
    if (boost::geometry::distance(sp, p) < 1e-6) return true;
  }
  return false;
}
// true: *current is the route's first lanelet and the stock update is skipped this cycle
bool nero_exit_lane_hold(
  const std::shared_ptr<PlannerData> & data, std::optional<lanelet::ConstLanelet> & current,
  const rclcpp::Logger & logger)
{
  if (!nero_exit_lane_on()) return false;
  const auto & rh = data->route_handler;
  if (!rh || !rh->isHandlerReady() || !data->self_odometry) return false;
  static std::string done;  // the route whose first lane the robot has joined (or that needs no hold)
  const auto u = rh->getRouteUuid();
  const std::string uuid(u.uuid.begin(), u.uuid.end());
  if (uuid == done) return false;
  const auto map = rh->getLaneletMapPtr();
  const auto s = rh->getStartPose().position;
  const auto g = rh->getGoalPose().position;
  const auto pref = rh->getPreferredLanelets();
  if (!nero_exit_in_spot(map, s.x, s.y) || nero_exit_in_spot(map, g.x, g.y) || pref.empty()) {
    done = uuid;
    return false;
  }
  const auto & first = pref.front();
  const auto first_poly = first.polygon2d().basicPolygon();
  if (boost::geometry::distance(first_poly, lanelet::BasicPoint2d(s.x, s.y)) < 1e-6) {
    done = uuid;  // the first lane covers the start: upstream's closest lanelet is that lane
    return false;
  }
  const auto & pose = data->self_odometry->pose.pose;
  const bool on = boost::geometry::distance(first_poly, lanelet::BasicPoint2d(pose.position.x, pose.position.y)) < 1e-6;
  const double dyaw =
    std::abs(std::remainder(tf2::getYaw(pose.orientation) - lanelet::utils::getLaneletAngle(first, pose.position), 2.0 * M_PI));
  const bool was = current.has_value() && current->id() == first.id();
  current = first;
  if (on && dyaw < data->parameters.ego_nearest_yaw_threshold) {
    done = uuid;
    RCLCPP_INFO(
      logger, "[NERO_BPP_EXIT_LANE] on the way out's lane %ld (%.0f deg off it): the current route lanelet follows the robot again",
      first.id(), dyaw * 180.0 / M_PI);
    return false;
  }
  if (!was) {
    RCLCPP_INFO(
      logger,
      "[NERO_BPP_EXIT_LANE] route out of the spot: the current route lanelet is its first lane %ld until the robot is on it "
      "(%s, %.0f deg off it)",
      first.id(), on ? "on it" : "not on it yet", dyaw * 180.0 / M_PI);
  }
  return true;
}
}  // namespace

void PlannerManager::updateCurrentRouteLanelet(
  const std::shared_ptr<PlannerData> & data, const bool is_any_approved_module_running)
{
  if (nero_exit_lane_hold(data, *current_route_lanelet_, logger_)) return;  // NERO_BPP_EXIT_LANE

  const auto & route_handler = data->route_handler;
  const auto & pose = data->self_odometry->pose.pose;
  const auto p = data->parameters;

  // Port of upstream #12576. The route lanelet follows the robot along its lane only, and a lane
  // change moves it to another one. Whoever drives the robot by hand changes lanes without that:
  // outside of autonomous mode it is taken from the whole route again when the robot has left it.
  const bool skip_global_route_snap =
    data->operation_mode && data->operation_mode->mode == OperationModeState::AUTONOMOUS &&
    data->operation_mode->is_autoware_control_enabled;

  const auto snap_to_global_route_if_ego_out = [&]() {
    if (skip_global_route_snap) {
      return;
    }
    if (!current_route_lanelet_->has_value()) {
      return;
    }
    if (!utils::isEgoOutOfRoute(
          pose, current_route_lanelet_->value(), data->prev_modified_goal, route_handler)) {
      return;
    }
    lanelet::ConstLanelet constrained{};
    if (route_handler->getClosestLaneletWithConstrainsWithinRoute(
          pose, &constrained, p.ego_nearest_dist_threshold, p.ego_nearest_yaw_threshold)) {
      *current_route_lanelet_ = constrained;
      return;
    }
    if (!is_any_approved_module_running) {
      resetCurrentRouteLanelet(data);
    }
  };

  constexpr double extra_margin = 10.0;
  const auto backward_length =
    std::max(p.backward_path_length, p.backward_path_length + extra_margin);

  lanelet::ConstLanelet closest_lane{};

  if (route_handler->getClosestRouteLaneletFromLanelet(
        pose, current_route_lanelet_->value(), &closest_lane, p.ego_nearest_dist_threshold,
        p.ego_nearest_yaw_threshold)) {
    *current_route_lanelet_ = closest_lane;
    snap_to_global_route_if_ego_out();
    return;
  }

  const auto lanelet_sequence = route_handler->getLaneletSequence(
    current_route_lanelet_->value(), pose, backward_length, p.forward_path_length);

  const auto could_calculate_closest_lanelet =
    lanelet::utils::query::getClosestLaneletWithConstrains(
      lanelet_sequence, pose, &closest_lane, p.ego_nearest_dist_threshold,
      p.ego_nearest_yaw_threshold) ||
    lanelet::utils::query::getClosestLanelet(lanelet_sequence, pose, &closest_lane);

  if (could_calculate_closest_lanelet) {
    *current_route_lanelet_ = closest_lane;
    snap_to_global_route_if_ego_out();
  } else if (!is_any_approved_module_running) {
    resetCurrentRouteLanelet(data);
  }
}

BehaviorModuleOutput PlannerManager::getReferencePath(
  const std::shared_ptr<PlannerData> & data) const
{
  const auto reference_path = utils::getReferencePath(current_route_lanelet_->value(), data);

  if (reference_path.path.points.empty()) {
    RCLCPP_WARN_THROTTLE(
      logger_, clock_, 5000,
      "Empty reference path detected. Using last valid reference path if available.");

    if (last_valid_reference_path_.has_value()) {
      return last_valid_reference_path_.value();
    }

    RCLCPP_WARN_THROTTLE(
      logger_, clock_, 5000, "No valid previous reference path available. Creating empty path.");
    return BehaviorModuleOutput{};
  }

  last_valid_reference_path_ = reference_path;

  publishDebugRootReferencePath(reference_path);
  return reference_path;
}

void PlannerManager::publishDebugRootReferencePath(
  const BehaviorModuleOutput & reference_path) const
{
  using visualization_msgs::msg::Marker;
  MarkerArray array;
  Marker m = autoware_utils::create_default_marker(
    "map", clock_.now(), "root_reference_path", 0UL, Marker::LINE_STRIP,
    autoware_utils::create_marker_scale(1.0, 1.0, 1.0),
    autoware_utils::create_marker_color(1.0, 0.0, 0.0, 1.0));
  for (const auto & p : reference_path.path.points) m.points.push_back(p.point.pose.position);
  array.markers.push_back(m);
  m.points.clear();
  m.id = 1UL;
  for (const auto & p : current_route_lanelet_->value().polygon3d().basicPolygon())
    m.points.emplace_back().set__x(p.x()).set__y(p.y()).set__z(p.z());
  array.markers.push_back(m);
  debug_publisher_ptr_->publish<MarkerArray>("root_reference_path", array);
}

bool PlannerManager::hasPossibleRerouteApprovedModules(
  const std::shared_ptr<PlannerData> & data) const
{
  const auto & approved_module = approved_modules();
  const auto not_possible_reroute_module = [&](const SceneModulePtr m) {
    if (m->name() == "dynamic_avoidance") {
      return false;
    }
    if (m->name() == "goal_planner" && !utils::isAllowedGoalModification(data->route_handler)) {
      return false;
    }
    return true;
  };

  return std::any_of(approved_module.begin(), approved_module.end(), not_possible_reroute_module);
}

void PlannerManager::print() const
{
  const auto approved_module_ptrs = approved_modules();
  const auto candidate_module_ptrs = candidate_modules();

  const auto get_status = [](const auto & m) {
    return magic_enum::enum_name(m->getCurrentStatus());
  };

  size_t max_string_num = 0;

  std::ostringstream string_stream;
  string_stream << "\n";
  string_stream << "***********************************************************\n";
  string_stream << "                  planner manager status\n";
  string_stream << "-----------------------------------------------------------\n";
  string_stream << "registered modules: ";
  for (const auto & m : manager_ptrs_) {
    string_stream << "[" << m->name() << "]";
    max_string_num = std::max(max_string_num, m->name().length());
  }

  string_stream << "\n";
  string_stream << "approved modules  : ";
  std::string delimiter = "";
  for (const auto & planner_manager_slot : planner_manager_slots_) {
    string_stream << std::exchange(delimiter, " ==> ") << "[[ ";
    std::string delimiter_sub = "";
    for (const auto & m : planner_manager_slot.approved_modules()) {
      string_stream << std::exchange(delimiter_sub, "->") << "[" << m->name() << "("
                    << get_status(m) << ")"
                    << "]";
    }
    string_stream << " ]]";
  }

  string_stream << "\n";
  string_stream << "candidate modules : ";
  delimiter = "";
  for (const auto & planner_manager_slot : planner_manager_slots_) {
    string_stream << std::exchange(delimiter, " ==> ") << "[[ ";
    std::string delimiter_sub = "";
    for (const auto & m : planner_manager_slot.candidate_modules()) {
      string_stream << std::exchange(delimiter_sub, "->") << "[" << m->name() << "("
                    << get_status(m) << ")"
                    << "]";
    }
    string_stream << " ]]";
  }

  string_stream << "\n";
  string_stream << "slot_status       : ";
  delimiter = "";
  for (const auto & slot_status : debug_info_.slot_status) {
    string_stream << std::exchange(delimiter, "->") << "[" << magic_enum::enum_name(slot_status)
                  << "]";
  }

  string_stream << "\n";
  string_stream << "update module info: ";
  for (const auto & i : debug_info_.scene_status) {
    string_stream << "[Module:" << i.module_name << " Status:" << magic_enum::enum_name(i.status)
                  << " Action:" << magic_enum::enum_name(i.action)
                  << " Description:" << i.description << "]\n"
                  << std::setw(28);
  }

  string_stream << "\n" << std::fixed << std::setprecision(1);
  string_stream << "processing time   : ";
  for (const auto & t : processing_time_) {
    string_stream << std::right << "[" << std::setw(static_cast<int>(max_string_num) + 1)
                  << std::left << t.first << ":" << std::setw(4) << std::right << t.second
                  << "ms]\n"
                  << std::setw(21);
  }

  state_publisher_ptr_->publish<DebugStringMsg>("internal_state", string_stream.str());

  RCLCPP_DEBUG_STREAM(logger_, string_stream.str());
}

void PlannerManager::publishProcessingTime() const
{
  for (const auto & t : processing_time_) {
    std::string name = t.first + std::string("/processing_time_ms");
    debug_publisher_ptr_->publish<DebugDoubleMsg>(name, t.second);
  }
}

std::shared_ptr<SceneModuleVisitor> PlannerManager::getDebugMsg()
{
  debug_msg_ptr_ = std::make_shared<SceneModuleVisitor>();
  const auto approved_module_ptrs = approved_modules();
  const auto candidate_module_ptrs = candidate_modules();

  for (const auto & approved_module : approved_module_ptrs) {
    approved_module->acceptVisitor(debug_msg_ptr_);
  }

  for (const auto & candidate_module : candidate_module_ptrs) {
    candidate_module->acceptVisitor(debug_msg_ptr_);
  }
  return debug_msg_ptr_;
}

namespace
{
bool neroIsRouteLaneChange(const std::string & name);
bool neroIsStaticAvoidance(const std::string & name);
}  // namespace

std::vector<SceneModulePtr> SubPlannerManager::getRequestModules(
  const BehaviorModuleOutput & previous_module_output,
  const std::vector<SceneModulePtr> & deleted_modules) const
{
  std::vector<SceneModulePtr> request_modules{};
  StopWatch<std::chrono::milliseconds> stop_watch;

  for (const auto & manager_ptr : manager_ptrs_) {
    stop_watch.tic(manager_ptr->name());
    BOOST_SCOPE_EXIT((&manager_ptr)(&processing_time_)(&stop_watch))
    {
      processing_time_.at(manager_ptr->name()) += stop_watch.toc(manager_ptr->name(), true);
    }
    BOOST_SCOPE_EXIT_END;

    if (const auto deleted_it = std::find_if(
          deleted_modules.begin(), deleted_modules.end(),
          [&](const auto & m) { return m->name() == manager_ptr->name(); });
        deleted_it != deleted_modules.end()) {
      continue;
    }

    // Condition 1:
    // the approved module queue is either
    // - consists of multiple simultaneous_executable_as_approved modules only
    // - consists of only 1 "not simultaneous_executable_as_approved" module
    const bool exclusive_module_exist_in_approved_pool = std::any_of(
      approved_module_ptrs_.begin(), approved_module_ptrs_.end(), [&](const SceneModulePtr & m) {
        return !getManager(m)->isSimultaneousExecutableAsApprovedModule();
      });
    const bool is_this_exclusive = !manager_ptr->isSimultaneousExecutableAsApprovedModule();
    const bool approved_pool_is_not_empty = !approved_module_ptrs_.empty();

    const bool is_this_not_joinable =
      exclusive_module_exist_in_approved_pool || (is_this_exclusive && approved_pool_is_not_empty);
    if (is_this_not_joinable) {
      continue;
    }

    /**
     * launch new candidate module.
     */
    {
      const auto name = manager_ptr->name();
      const auto find_same_name_module = [&name](const auto & m) { return m->name() == name; };
      const auto itr = std::find_if(
        candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(), find_same_name_module);

      if (itr == candidate_module_ptrs_.end()) {
        if (manager_ptr->canLaunchNewModule()) {
          manager_ptr->updateIdleModuleInstance();
          if (manager_ptr->isExecutionRequested(previous_module_output)) {
            request_modules.emplace_back(manager_ptr->getIdleModule());
          }
        }
        continue;
      }
    }

    /**
     * module already exist in candidate modules. check whether other modules can be launch as
     * candidate. if locked, break this loop.
     */
    {
      const auto name = manager_ptr->name();
      const auto find_block_module = [&name](const auto & m) {
        return m->name() == name && m->isLockedNewModuleLaunch();
      };
      const auto itr = std::find_if(
        candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(), find_block_module);

      if (itr != candidate_module_ptrs_.end()) {
        request_modules.clear();
        request_modules.emplace_back(*itr);
        // nobody new; a lane change that waits already goes on waiting
        std::copy_if(
          candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(),
          std::back_inserter(request_modules), [&](const auto & m) {
            return neroIsStaticAvoidance(name) && neroIsRouteLaneChange(m->name());
          });
        break;
      }
    }

    /**
     * module already exist. keep using it as candidate.
     */
    {
      const auto name = manager_ptr->name();
      const auto find_launched_module = [&name](const auto & m) { return m->name() == name; };
      const auto itr = std::find_if(
        candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(), find_launched_module);

      if (itr != candidate_module_ptrs_.end()) {
        request_modules.emplace_back(*itr);
        continue;
      }
    }

    /**
     * same name module doesn't exist in candidate modules. launch new module.
     */
    {
      if (!manager_ptr->canLaunchNewModule()) {
        continue;
      }

      manager_ptr->updateIdleModuleInstance();
      if (!manager_ptr->isExecutionRequested(previous_module_output)) {
        continue;
      }

      request_modules.emplace_back(manager_ptr->getIdleModule());
    }
  }

  return request_modules;
}

SceneModulePtr SubPlannerManager::selectHighestPriorityModule(
  std::vector<SceneModulePtr> & request_modules) const
{
  if (request_modules.empty()) {
    return {};
  }

  sortByPriority(request_modules);

  return request_modules.front();
}

void SubPlannerManager::clearApprovedModules()
{
  std::for_each(approved_module_ptrs_.begin(), approved_module_ptrs_.end(), [this](auto & m) {
    debug_info_.scene_status.emplace_back(
      m, SceneModuleUpdateInfo::Action::DELETE, "From Approved");
    deleteExpiredModules(m);
  });
  approved_module_ptrs_.clear();
}

void SubPlannerManager::updateCandidateModules(
  const std::vector<SceneModulePtr> & request_modules,
  const SceneModulePtr & highest_priority_module)
{
  const auto exist = [](const auto & module_ptr, const auto & module_ptrs) {
    const auto itr = std::find_if(
      module_ptrs.begin(), module_ptrs.end(),
      [&module_ptr](const auto & m) { return m->name() == module_ptr->name(); });

    return itr != module_ptrs.end();
  };

  /**
   * unregister expired modules
   */
  {
    const auto candidate_to_remove = [&](auto & itr) {
      if (!exist(itr, request_modules)) {
        deleteExpiredModules(itr);
        return true;
      }
      return itr->name() == highest_priority_module->name() &&
             !highest_priority_module->isWaitingApproval();
    };

    candidate_module_ptrs_.erase(
      std::remove_if(
        candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(), candidate_to_remove),
      candidate_module_ptrs_.end());

    std::for_each(
      manager_ptrs_.begin(), manager_ptrs_.end(), [](const auto & m) { m->updateObserver(); });
  }

  /**
   * register running candidate modules
   */
  for (const auto & m : request_modules) {
    if (
      m->name() == highest_priority_module->name() &&
      !highest_priority_module->isWaitingApproval()) {
      continue;
    }

    if (!exist(m, candidate_module_ptrs_)) {
      candidate_module_ptrs_.push_back(m);
    }
  }

  /**
   * sort by priority. sorted_request_modules.front() is the highest priority module.
   */
  sortByPriority(candidate_module_ptrs_);
}

namespace
{
bool neroIsRouteLaneChange(const std::string & name);
bool neroIsStaticAvoidance(const std::string & name);
double neroPathGapAhead(
  const PathWithLaneId & a, const PathWithLaneId & b, const geometry_msgs::msg::Point & ego, double & at_m);

// [m] A shift smaller than this may end with its avoidance: the way steps to the side by no more than the robot does while it
// keeps its lane. Sampling a path anew moves it less.
constexpr double shifted_from = 0.1;
}  // namespace

void SubPlannerManager::clearProposals()
{
  const auto ends = [this](auto & m) {
    if (neroIsRouteLaneChange(m->name()) && m->isWaitingApproval()) return false;
    deleteExpiredModules(m);
    return true;
  };
  candidate_module_ptrs_.erase(
    std::remove_if(candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(), ends),
    candidate_module_ptrs_.end());
}

std::pair<SceneModulePtr, BehaviorModuleOutput> SubPlannerManager::runRequestModules(
  const std::vector<SceneModulePtr> & request_modules, const std::shared_ptr<PlannerData> & data,
  const BehaviorModuleOutput & previous_module_output)
{
  // modules that are filtered by simultaneous executable condition.
  std::vector<SceneModulePtr> executable_modules;

  // modules that are not approved after running yet.
  std::vector<SceneModulePtr> waiting_approved_modules;

  // modules that are already approved after running.
  std::vector<SceneModulePtr> already_approved_modules;

  // all request modules planning results.
  std::unordered_map<std::string, BehaviorModuleOutput> results;

  /**
   * sort by priority. sorted_request_modules.front() is the highest priority module.
   */
  auto sorted_request_modules = request_modules;
  sortByPriority(sorted_request_modules);

  // A route lane change does not compete with static avoidance: its lean is driven while it waits. It
  // runs behind it, on its output. The others in the slot are changes of their own and take its place.
  std::vector<SceneModulePtr> lane_changes;
  if (std::all_of(sorted_request_modules.begin(), sorted_request_modules.end(), [](const auto & m) {
        return neroIsRouteLaneChange(m->name()) || neroIsStaticAvoidance(m->name());
      })) {
    const auto first_lane_change = std::stable_partition(
      sorted_request_modules.begin(), sorted_request_modules.end(),
      [](const auto & m) { return !neroIsRouteLaneChange(m->name()); });
    lane_changes.assign(first_lane_change, sorted_request_modules.end());
    sorted_request_modules.erase(first_lane_change, sorted_request_modules.end());
  }

  // the candidate module queue is either
  // - consists of multiple simultaneous_executable_as_candidate modules only
  // - consists of only 1 "not simultaneous_executable_as_candidate" module
  for (const auto & module_ptr : sorted_request_modules) {
    // any module can join if executable_modules is empty
    const bool is_executable_modules_empty = executable_modules.empty();
    if (is_executable_modules_empty) {
      executable_modules.push_back(module_ptr);
      continue;
    }

    // if executable_module is not empty, only SimultaneousExecutableAsCandidate is joinable
    const bool is_this_cooperative =
      getManager(module_ptr)->isSimultaneousExecutableAsCandidateModule();
    const bool any_other_cooperative = std::any_of(
      executable_modules.begin(), executable_modules.end(), [&](const SceneModulePtr & m) {
        return getManager(m)->isSimultaneousExecutableAsCandidateModule();
      });

    if (is_this_cooperative && any_other_cooperative) {
      executable_modules.push_back(module_ptr);
    }
  }

  /**
   * run executable modules.
   */
  const auto run_on = [&](const SceneModulePtr & module_ptr, const BehaviorModuleOutput & before) {
    const auto & manager_ptr = getManager(module_ptr);

    if (!manager_ptr->exist(module_ptr)) {
      manager_ptr->registerNewModule(std::weak_ptr<SceneModuleInterface>(module_ptr), before);
    }

    results.emplace(module_ptr->name(), run(module_ptr, data, before));
  };
  for (const auto & module_ptr : executable_modules) {
    run_on(module_ptr, previous_module_output);
  }
  const auto is_alive = [](const auto & m) {
    return m->getCurrentStatus() != ModuleStatus::FAILURE &&
           m->getCurrentStatus() != ModuleStatus::SUCCESS;
  };
  const auto joins_approved = [&](const auto & m) { return is_alive(m) && !m->isWaitingApproval(); };
  if (std::any_of(executable_modules.begin(), executable_modules.end(), joins_approved)) {
    // the lane changes that wait run behind it, in the next turn of this cycle
    std::copy_if(
      lane_changes.begin(), lane_changes.end(), std::back_inserter(executable_modules),
      [this](const auto & m) {
        return std::find(candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(), m) !=
               candidate_module_ptrs_.end();
      });
  } else {
    const auto holds_plan =
      std::find_if(executable_modules.begin(), executable_modules.end(), is_alive);
    const auto before = holds_plan != executable_modules.end() ? results.at((*holds_plan)->name())
                                                               : previous_module_output;
    // A go would delete the shift that the avoidance holds, and its way back would lead over the
    // middle of the lane: it waits until the avoidance has settled. The path tells whether there is
    // a shift; the avoidance can give its launch lock back and keep the shift.
    double at_m = 0.0;
    const bool is_shift_held =
      holds_plan != executable_modules.end() && !lane_changes.empty() &&
      shifted_from < neroPathGapAhead(
                       before.path, previous_module_output.path,
                       data->self_odometry->pose.pose.position, at_m);
    for (const auto & module_ptr : lane_changes) {
      is_shift_held ? module_ptr->lockOutputPath() : module_ptr->unlockOutputPath();
      run_on(module_ptr, before);
    }
    executable_modules.insert(executable_modules.end(), lane_changes.begin(), lane_changes.end());
  }

  /**
   * remove expired modules.
   */
  {
    const auto remove_expired_modules = [this](auto & m) {
      if (m->getCurrentStatus() == ModuleStatus::FAILURE) {
        deleteExpiredModules(m);
        return true;
      }

      if (m->getCurrentStatus() == ModuleStatus::SUCCESS) {
        deleteExpiredModules(m);
        return true;
      }

      return false;
    };

    executable_modules.erase(
      std::remove_if(executable_modules.begin(), executable_modules.end(), remove_expired_modules),
      executable_modules.end());

    std::for_each(
      manager_ptrs_.begin(), manager_ptrs_.end(), [](const auto & m) { m->updateObserver(); });
  }

  /**
   * return null data if valid candidate module doesn't exist.
   */
  if (executable_modules.empty()) {
    clearCandidateModules();
    return std::make_pair(nullptr, BehaviorModuleOutput{});
  }

  /**
   * separate by approve condition.
   */
  std::for_each(executable_modules.begin(), executable_modules.end(), [&](const auto & m) {
    if (m->isWaitingApproval()) {
      waiting_approved_modules.push_back(m);
    } else {
      already_approved_modules.push_back(m);
    }
  });

  /**
   * choice highest priority module.
   */
  const auto module_ptr = [&]() -> SceneModulePtr {
    if (!already_approved_modules.empty()) {
      return selectHighestPriorityModule(already_approved_modules);
    }

    if (!waiting_approved_modules.empty()) {
      return selectHighestPriorityModule(waiting_approved_modules);
    }

    return nullptr;
  }();
  if (module_ptr == nullptr) {
    return std::make_pair(nullptr, BehaviorModuleOutput{});
  }

  /**
   * register candidate modules.
   */
  updateCandidateModules(executable_modules, module_ptr);

  // while nobody is approved the plan is that of the lane change, laid on the one before it
  const auto last = std::find_if(
    executable_modules.begin(), executable_modules.end(), [&](const auto & m) {
      return module_ptr->isWaitingApproval() && neroIsRouteLaneChange(m->name());
    });
  const auto & driven = last != executable_modules.end() ? *last : module_ptr;
  return std::make_pair(module_ptr, results.at(driven->name()));
}

BehaviorModuleOutput SubPlannerManager::run(
  const SceneModulePtr & module_ptr, const std::shared_ptr<PlannerData> & planner_data,
  const BehaviorModuleOutput & previous_module_output) const
{
  StopWatch<std::chrono::milliseconds> stop_watch;
  stop_watch.tic(module_ptr->name());

  module_ptr->setData(planner_data);
  module_ptr->setPreviousModuleOutput(previous_module_output);

  module_ptr->lockRTCCommand();
  const auto result = module_ptr->run();
  module_ptr->unlockRTCCommand();

  module_ptr->postProcess();

  module_ptr->updateCurrentState();

  module_ptr->publishObjectsOfInterestMarker();

  processing_time_.at(module_ptr->name()) += stop_watch.toc(module_ptr->name(), true);
  return result;
}

// lclate-2 2026-11-30 (QUEUE LCABORTSOA-1130, Fable research/fable_abort/DESIGN.md): NERO_BPP_ABORT_KEEP_SOA=<mask>[,<tol m>]
// (1 = keep, 2 = no demotion, 4 = the lane change's abort path re-based, in lane_change scene.cpp; 8 = the locked static
// avoidance's unsafe verdict, in static_obstacle_avoidance scene.cpp; 15 = all; tol default 0.30).
// A failing lane change must not take static avoidance's registered shift with it, and static avoidance must not be moved behind
// an approved lane change that was built on its output.
//   bit 1 "keep" (stack [.., lane_change, static_obstacle_avoidance]): stock deletes the FAILED module and every approved module
//     after it, and every candidate. A lane change that fails at the end of its abort (or a cancel) so deletes a static avoidance
//     whose shift the robot is driving; the fresh instance has no line, plans from the lane centre with the robot beside the
//     object -> INSUFFICIENT_LONGITUDINAL_DISTANCE -> obstacle_stop -3.4 / -3.8 m/s2 (sims 1130-050914, 1130-070734). With the bit:
//     when the failed module is lane_change_left / _right and its output path lies within <tol> of the output of the module
//     before it everywhere ahead of the robot (the end of an abort: the return is over; NOT a prepare-phase cancel, whose path
//     leaves for the target lane: static avoidance's lines were then laid on another path and it is deleted as stock), a
//     static_obstacle_avoidance after it stays approved (a waiting candidate one stays candidate) and is run again in the same
//     cycle on the output before the lane change: its registered lines carry on. Every other module after the failed one is
//     deleted as stock. If it fails in that run it is deleted as stock.
//   bit 2 "no demotion" (stack [.., static_obstacle_avoidance, .., lane_change]): stock moves a RUNNING module whose new RTC
//     request is not approved (an unsafe re-plan: NERO_SOA_REPLAN_ANCHOR fb16 gives it a direction) "Back To Waiting Approval":
//     out of the approved stack, run again as the candidate BEHIND the lane change, whose frozen path already contains its shift
//     -> the shift laid twice (path at +3.34 m, 1130-050914 35.45), and the lane change's failure then deletes it. With the bit a
//     waiting static_obstacle_avoidance that has an approved lane_change_left / _right after it keeps its place: it runs
//     planWaitingApproval() there (= plan(): its registered path, its own stop; the not-approved lines are added by nobody until
//     their request is approved, as stock) and the modules after it keep their results. Once no lane change is behind it, stock.
// Nothing here touches a stop: no speed is raised, no module's safety check is skipped, obstacle_stop / AEB / MRM are downstream.
// Unset / 0 = the car. Log: [NERO_BPP_ABORT_KEEP_SOA] at each act (the demotion line at most 1 / s).
namespace
{
struct NeroAbortKeepSoa
{
  int mask{0};
  double tol{0.30};
};
const NeroAbortKeepSoa & neroAbortKeepSoa()
{
  static const NeroAbortKeepSoa cfg = [] {
    NeroAbortKeepSoa c;
    const char * e = std::getenv("NERO_BPP_ABORT_KEEP_SOA");
    if (!e || !*e) return c;
    double tol = c.tol;
    int mask = 0;
    const int n = std::sscanf(e, "%d,%lf", &mask, &tol);
    if (n < 1 || mask <= 0) return c;
    c.mask = mask;
    if (n >= 2 && tol > 0.0 && tol <= 1.0) c.tol = tol;
    RCLCPP_INFO(
      rclcpp::get_logger("behavior_path_planner.planner_manager"),
      "[NERO_BPP_ABORT_KEEP_SOA] on (planner_manager): mask %d (keep %d, no demotion %d, abort re-base %d [lane_change], locked "
      "verdict %d [static_obstacle_avoidance]), tol %.2f m",
      c.mask, (c.mask & 1) ? 1 : 0, (c.mask & 2) ? 1 : 0, (c.mask & 4) ? 1 : 0, (c.mask & 8) ? 1 : 0, c.tol);
    return c;
  }();
  return cfg;
}
bool neroIsRouteLaneChange(const std::string & name)
{
  return name == "lane_change_left" || name == "lane_change_right";
}
bool neroIsStaticAvoidance(const std::string & name)
{
  return name == "static_obstacle_avoidance";
}
// one point of path a against path b: 0 = |lateral distance| in lat, -1 = the point is behind b's start, +1 = past b's end.
// The nero_mu calls are the motion_utils ones without their per-call copy of the whole path under NERO_BPP_PROJ_FAST=1 (the
// set), the motion_utils calls themselves otherwise: the same numbers either way (nero_mu.hpp). Called once per point of a
// by neroPathGapAhead, which runs only while a lane change waits behind a waiting static avoidance and in the cycle a lane
// change fails with a static avoidance behind it (nero_lint).
int neroPointOffPath(const PathWithLaneId & b, const geometry_msgs::msg::Point & p, double & lat)
{
  const size_t last_seg = b.points.size() - 2;
  const size_t seg = nero_mu::findNearestSegmentIndex(b.points, p);
  const double lon = nero_mu::calcLongitudinalOffsetToSegment(b.points, seg, p);
  if (seg == 0 && lon < -0.5) return -1;
  if (seg == last_seg && lon > autoware_utils::calc_distance2d(b.points.at(seg), b.points.at(seg + 1)) + 0.5) return 1;
  lat = std::abs(nero_mu::calcLateralOffset(b.points, p, seg));
  return 0;
}
// the largest lateral distance of path a's points from path b, from the robot on, over the length both cover (-1: nothing to compare)
double neroPathGapAhead(
  const PathWithLaneId & a, const PathWithLaneId & b, const geometry_msgs::msg::Point & ego, double & at_m)
{
  at_m = 0.0;
  if (a.points.size() < 2 || b.points.size() < 2) return -1.0;
  const size_t ego_idx = autoware::motion_utils::findNearestIndex(a.points, ego);
  double worst = -1.0, s = 0.0;
  for (size_t i = ego_idx; i < a.points.size(); ++i) {
    if (i > ego_idx) s += autoware_utils::calc_distance2d(a.points.at(i - 1), a.points.at(i));
    double lat = 0.0;
    const int where = neroPointOffPath(b, a.points.at(i).point.pose.position, lat);
    if (where < 0) continue;  // behind b's start
    if (where > 0) break;     // past b's end
    if (lat > worst) {
      worst = lat;
      at_m = s;
    }
  }
  return worst;
}
}  // namespace

SlotOutput SubPlannerManager::runApprovedModules(
  const std::shared_ptr<PlannerData> & data, const BehaviorModuleOutput & upstream_slot_output)
{
  std::unordered_map<std::string, BehaviorModuleOutput> results;
  BehaviorModuleOutput output = upstream_slot_output;
  results.emplace("root", output);

  const bool is_candidate_plan_applied = true /* NOTE: not used in this process */;
  bool is_this_failed = false;
  bool is_this_waiting_approval = false;

  if (approved_module_ptrs_.empty()) {
    return SlotOutput{output, is_candidate_plan_applied, is_this_failed, is_this_waiting_approval};
  }

  // unlock only last approved module
  std::for_each(approved_module_ptrs_.begin(), approved_module_ptrs_.end(), [&](const auto & m) {
    m->lockOutputPath();
  });
  approved_module_ptrs_.back()->unlockOutputPath();

  /**
   * bootstrap approved module output
   */
  std::for_each(approved_module_ptrs_.begin(), approved_module_ptrs_.end(), [&](const auto & m) {
    output = run(m, data, output);
    results.emplace(m->name(), output);
  });

  // NERO_BPP_ABORT_KEEP_SOA bit 2: a waiting static avoidance with an approved lane change after it keeps its place
  const auto nero_not_demoted = [this](const SceneModulePtr & m) {
    if ((neroAbortKeepSoa().mask & 2) == 0 || !neroIsStaticAvoidance(m->name())) return false;
    const auto it = std::find(approved_module_ptrs_.begin(), approved_module_ptrs_.end(), m);
    if (it == approved_module_ptrs_.end()) return false;
    // whatever the lane change's status: in the cycle it fails (the end of its abort) or succeeds, the module before it stays where
    // it is, and stock's deletion of the failed module and the ones after it does not reach it
    return std::any_of(std::next(it), approved_module_ptrs_.end(), [](const auto & o) {
      return neroIsRouteLaneChange(o->name());
    });
  };
  for (const auto & m : approved_module_ptrs_) {
    if (m->isWaitingApproval() && nero_not_demoted(m)) {
      static double last_log = -1.0e9;
      const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (now - last_log > 1.0) {
        last_log = now;
        RCLCPP_INFO(
          rclcpp::get_logger("behavior_path_planner.planner_manager"),
          "[NERO_BPP_ABORT_KEEP_SOA] not demoted: %s waits for approval with an approved lane change after it; it keeps its place "
          "in the approved stack (%zu modules), no 'Back To Waiting Approval'",
          m->name().c_str(), approved_module_ptrs_.size());
      }
    }
  }
  const auto waiting_approval_modules_itr = std::find_if(
    approved_module_ptrs_.begin(), approved_module_ptrs_.end(),
    [&nero_not_demoted](const auto & m) { return m->isWaitingApproval() && !nero_not_demoted(m); });

  if (waiting_approval_modules_itr != approved_module_ptrs_.end()) {
    is_this_waiting_approval = true;

    // only keep this module as candidate
    clearProposals();
    candidate_module_ptrs_.push_back(*waiting_approval_modules_itr);

    // delete following result but keep the rest of the following modules
    std::for_each(
      waiting_approval_modules_itr, approved_module_ptrs_.end(),
      [&results](const auto & m) { results.erase(m->name()); });
    debug_info_.scene_status.emplace_back(
      *waiting_approval_modules_itr, SceneModuleUpdateInfo::Action::MOVE,
      "Back To Waiting Approval");
    approved_module_ptrs_.erase(waiting_approval_modules_itr);

    std::for_each(
      manager_ptrs_.begin(), manager_ptrs_.end(), [](const auto & m) { m->updateObserver(); });
  }

  /**
   * remove failure modules. these modules' outputs are discarded as invalid plan.
   */
  const auto failed_itr = std::find_if(
    approved_module_ptrs_.begin(), approved_module_ptrs_.end(),
    [](const auto & m) { return m->getCurrentStatus() == ModuleStatus::FAILURE; });
  if (failed_itr != approved_module_ptrs_.end()) {
    is_this_failed = true;

    // NERO_BPP_ABORT_KEEP_SOA bit 1: a lane change that failed on a path that is the path before it (the end of an abort) does
    // not take static avoidance with it
    bool nero_keep = false;
    std::string nero_before = "root";
    if ((neroAbortKeepSoa().mask & 1) != 0 && neroIsRouteLaneChange((*failed_itr)->name())) {
      const auto is_soa = [](const auto & m) {
        return neroIsStaticAvoidance(m->name()) && m->getCurrentStatus() != ModuleStatus::FAILURE &&
               m->getCurrentStatus() != ModuleStatus::SUCCESS;
      };
      const bool soa_after = std::any_of(std::next(failed_itr), approved_module_ptrs_.end(), is_soa);
      const bool soa_candidate = std::any_of(candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(), is_soa);
      if (soa_after || soa_candidate) {
        if (failed_itr != approved_module_ptrs_.begin()) nero_before = (*std::prev(failed_itr))->name();
        const auto failed_res = results.find((*failed_itr)->name());
        const auto before_res = results.find(nero_before);
        double gap = -1.0, at_m = 0.0;
        if (failed_res != results.end() && before_res != results.end() && data->self_odometry) {
          gap = neroPathGapAhead(
            failed_res->second.path, before_res->second.path, data->self_odometry->pose.pose.position, at_m);
        }
        nero_keep = gap >= 0.0 && gap <= neroAbortKeepSoa().tol;
        RCLCPP_INFO(
          rclcpp::get_logger("behavior_path_planner.planner_manager"),
          "[NERO_BPP_ABORT_KEEP_SOA] %s failed with static_obstacle_avoidance %s: its path is %.2f m from the path before it (%s) at "
          "most, %.1f m ahead (tol %.2f) -> %s",
          (*failed_itr)->name().c_str(), soa_after ? "approved after it" : "the waiting candidate", gap, nero_before.c_str(), at_m,
          neroAbortKeepSoa().tol,
          nero_keep ? "kept: it runs again on the path before the lane change, its registered lines carry on"
                    : (gap < 0.0 ? "not kept (no result to compare): deleted as stock"
                                 : "not kept (its lines were laid on another path): deleted as stock"));
      }
    }

    if (!nero_keep) {
    // clear all candidates
    clearProposals();

    // delete both subsequent result and modules
    std::for_each(failed_itr, approved_module_ptrs_.end(), [&](auto & m) {
      results.erase(m->name());
      debug_info_.scene_status.emplace_back(
        m, SceneModuleUpdateInfo::Action::DELETE, "From Approved");
      deleteExpiredModules(m);
    });
    approved_module_ptrs_.erase(failed_itr, approved_module_ptrs_.end());

    std::for_each(
      manager_ptrs_.begin(), manager_ptrs_.end(), [](const auto & m) { m->updateObserver(); });
    } else {
      const auto keep_this = [](const auto & m) {
        return neroIsStaticAvoidance(m->name()) && m->getCurrentStatus() != ModuleStatus::FAILURE &&
               m->getCurrentStatus() != ModuleStatus::SUCCESS;
      };
      // candidates: all cleared as stock, but a static avoidance (it carries on as the candidate, run on the new approved output)
      for (auto & m : candidate_module_ptrs_) {
        if (!keep_this(m)) deleteExpiredModules(m);
      }
      candidate_module_ptrs_.erase(
        std::remove_if(
          candidate_module_ptrs_.begin(), candidate_module_ptrs_.end(), [](const auto & m) { return m == nullptr; }),
        candidate_module_ptrs_.end());

      // the failed module and every module after it: result and module deleted as stock, but a static avoidance (its result
      // of this cycle was built on the failed path: dropped, it is run again below)
      SceneModulePtr kept{};
      for (auto it = failed_itr; it != approved_module_ptrs_.end(); ++it) {
        results.erase((*it)->name());
        if (it != failed_itr && !kept && keep_this(*it)) {
          kept = *it;
          debug_info_.scene_status.emplace_back(*it, SceneModuleUpdateInfo::Action::MOVE, "NERO kept after failed lane change");
          continue;
        }
        debug_info_.scene_status.emplace_back(*it, SceneModuleUpdateInfo::Action::DELETE, "From Approved");
        deleteExpiredModules(*it);
      }
      approved_module_ptrs_.erase(failed_itr, approved_module_ptrs_.end());

      std::for_each(
        manager_ptrs_.begin(), manager_ptrs_.end(), [](const auto & m) { m->updateObserver(); });

      if (kept) {
        approved_module_ptrs_.push_back(kept);
        kept->unlockOutputPath();
        const auto kept_out = run(kept, data, results.at(nero_before));
        const auto st = kept->getCurrentStatus();
        if (st == ModuleStatus::FAILURE) {
          RCLCPP_INFO(
            rclcpp::get_logger("behavior_path_planner.planner_manager"),
            "[NERO_BPP_ABORT_KEEP_SOA] %s failed in its run on the path before the lane change: deleted as stock",
            kept->name().c_str());
          debug_info_.scene_status.emplace_back(kept, SceneModuleUpdateInfo::Action::DELETE, "From Approved");
          approved_module_ptrs_.pop_back();
          deleteExpiredModules(kept);
        } else {
          results.emplace(kept->name(), kept_out);
          RCLCPP_INFO(
            rclcpp::get_logger("behavior_path_planner.planner_manager"),
            "[NERO_BPP_ABORT_KEEP_SOA] %s ran again on %s: status %s%s", kept->name().c_str(), nero_before.c_str(),
            magic_enum::enum_name(st).data(), kept->isWaitingApproval() ? " (waiting approval)" : "");
        }
        std::for_each(
          manager_ptrs_.begin(), manager_ptrs_.end(), [](const auto & m) { m->updateObserver(); });
      }
    }
  }

  if (approved_module_ptrs_.empty()) {
    return SlotOutput{
      results.at("root"), is_candidate_plan_applied, is_this_failed, is_this_waiting_approval};
  }

  // use the last module's output as approved modules planning result.
  const auto approved_modules_output = [&results, this]() {
    const auto itr = std::find_if(
      approved_module_ptrs_.rbegin(), approved_module_ptrs_.rend(),
      [&results](const auto & m) { return results.count(m->name()) != 0; });

    if (itr != approved_module_ptrs_.rend()) {
      return results.at((*itr)->name());
    }
    return results.at("root");
  }();

  // if lane change module has succeeded, update current route lanelet.
  if (std::any_of(approved_module_ptrs_.begin(), approved_module_ptrs_.end(), [](const auto & m) {
        return m->getCurrentStatus() == ModuleStatus::SUCCESS &&
               m->isCurrentRouteLaneletToBeReset();
      })) {
    resetCurrentRouteLanelet(data);
    nero_root_reset_ = true;  // NERO_BPP_ROOT_RESET_HOLD
  }

  // remove success module immediately.
  for (auto success_itr = std::find_if(
         approved_module_ptrs_.begin(), approved_module_ptrs_.end(),
         [](const auto & m) { return m->getCurrentStatus() == ModuleStatus::SUCCESS; });
       success_itr != approved_module_ptrs_.end();
       /* success_itr++ */) {
    if ((*success_itr)->getCurrentStatus() == ModuleStatus::SUCCESS) {
      debug_info_.scene_status.emplace_back(
        *success_itr, SceneModuleUpdateInfo::Action::DELETE, "From Approved");
      deleteExpiredModules(*success_itr);
      success_itr = approved_module_ptrs_.erase(success_itr);
    } else {
      success_itr++;
    }
  }

  std::for_each(
    manager_ptrs_.begin(), manager_ptrs_.end(), [](const auto & m) { m->updateObserver(); });

  return SlotOutput{
    approved_modules_output, is_candidate_plan_applied, is_this_failed, is_this_waiting_approval};
}

SlotOutput SubPlannerManager::propagateFull(
  const std::shared_ptr<PlannerData> & data, const SlotOutput & previous_slot_output)
{
  const size_t module_size = manager_ptrs_.size();
  const size_t max_iteration_num = static_cast<int>(module_size * (module_size + 1) / 2);

  bool is_waiting_approved_slot = previous_slot_output.is_upstream_waiting_approved;
  bool is_failed_approved_slot = false;
  auto output_path = previous_slot_output.valid_output;

  std::vector<SceneModulePtr> deleted_modules;
  // NERO_BPP_ROOT_RESET_HOLD=1 (ixfinish 2026-12-01, QUEUE BSPASS-1130; sim kr_trip 1130-033009 / 042754): in the cycle where a lane
  // change succeeds the root lanelet is reset to the new lane, but this slot's upstream path (previous_slot_output) is still the
  // reference path built from the OLD lane at the top of the cycle. A candidate promoted in that same cycle (static avoidance, turned
  // safe) is re-run by the next iteration on that stale path: the behaviour path and the trajectory sit 3.4 m in the lane just left for
  // one cycle -> lane_departure_checker trajectory_deviation -> EMERGENCY_STOP 0.1 s, and obstacle_stop takes a car in the old lane as
  // a stop (held 1 s). With the switch the candidate is not promoted in that cycle: its candidate output (planned on the lane change's
  // last path) is returned, as for a module waiting approval, and it is promoted next cycle on the new root. Unset = upstream.
  static const bool nero_root_reset_hold = [] {
    const char * e = std::getenv("NERO_BPP_ROOT_RESET_HOLD");
    return e != nullptr && std::atoi(e) > 0;
  }();
  nero_root_reset_ = false;
  for (size_t itr_num = 0; itr_num < max_iteration_num; ++itr_num) {
    const auto approved_module_result = runApprovedModules(data, previous_slot_output.valid_output);
    const auto & approved_module_output = approved_module_result.valid_output;

    // these status needs to be propagated to downstream slots
    // if any of the slots returned following statuses, keep it
    is_waiting_approved_slot =
      is_waiting_approved_slot || approved_module_result.is_upstream_waiting_approved;
    is_failed_approved_slot =
      is_failed_approved_slot || approved_module_result.is_upstream_failed_approved;

    const auto request_modules = getRequestModules(approved_module_output, deleted_modules);
    if (request_modules.empty()) {
      // there is no module that needs to be launched
      clearCandidateModules();
      return SlotOutput{
        approved_module_output, isAnyCandidateExclusive(), is_failed_approved_slot,
        is_waiting_approved_slot};
    }

    const auto [highest_priority_module, candidate_module_output] =
      runRequestModules(request_modules, data, approved_module_output);

    if (!highest_priority_module) {
      // there is no need to launch new module
      return SlotOutput{
        approved_module_output, isAnyCandidateExclusive(), is_failed_approved_slot,
        is_waiting_approved_slot};
    }

    if (highest_priority_module->isWaitingApproval()) {
      // there is no need to launch new module
      return SlotOutput{
        candidate_module_output, isAnyCandidateExclusive(), is_failed_approved_slot,
        is_waiting_approved_slot};
    }

    if (nero_root_reset_hold && nero_root_reset_) {
      RCLCPP_INFO(
        rclcpp::get_logger("behavior_path_planner").get_child("planner_manager"),
        "[NERO_BPP_ROOT_RESET_HOLD] %s stays a candidate this cycle: a lane change succeeded and reset the root lanelet, the "
        "slot's reference path is still the old lane's",
        highest_priority_module->name().c_str());
      return SlotOutput{
        candidate_module_output, isAnyCandidateExclusive(), is_failed_approved_slot,
        is_waiting_approved_slot};
    }

    output_path = candidate_module_output;
    addApprovedModule(highest_priority_module);
    if (neroIsRouteLaneChange(highest_priority_module->name())) {
      clearCandidateModules();  // the change to the other side ends, too
    } else {
      clearProposals();
    }
  }

  return SlotOutput{
    output_path, isAnyCandidateExclusive(), is_failed_approved_slot, is_waiting_approved_slot};
}

SlotOutput SubPlannerManager::propagateWithExclusiveCandidate(
  const std::shared_ptr<PlannerData> & data, const SlotOutput & previous_slot_output)
{
  const auto approved_module_result = runApprovedModules(data, previous_slot_output.valid_output);
  const auto & approved_module_output = approved_module_result.valid_output;

  // these status needs to be propagated to downstream slots
  // if any of the slots returned following statuses, keep it
  const bool is_waiting_approved_slot = previous_slot_output.is_upstream_waiting_approved |
                                        approved_module_result.is_upstream_waiting_approved;
  const bool is_failed_approved_slot = previous_slot_output.is_upstream_failed_approved |
                                       approved_module_result.is_upstream_failed_approved;

  // there is no module that needs to be launched
  return SlotOutput{
    approved_module_output, true, is_failed_approved_slot, is_waiting_approved_slot};
}

void SubPlannerManager::endModules()
{
  clearCandidateModules();
  clearApprovedModules();
}

SlotOutput SubPlannerManager::propagateWithWaitingApproved(
  const std::shared_ptr<PlannerData> & data, const SlotOutput & previous_slot_output)
{
  if (previous_slot_output.is_upstream_candidate_exclusive) {
    clearCandidateModules();
    return propagateWithExclusiveCandidate(data, previous_slot_output);
  }
  clearProposals();
  return propagateFull(data, previous_slot_output);
}

}  // namespace autoware::behavior_path_planner
