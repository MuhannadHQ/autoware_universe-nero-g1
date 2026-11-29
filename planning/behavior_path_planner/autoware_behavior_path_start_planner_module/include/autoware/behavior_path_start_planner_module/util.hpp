// Copyright 2021 Tier IV, Inc.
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

#ifndef AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__UTIL_HPP_
#define AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__UTIL_HPP_

#include "autoware/behavior_path_planner_common/data_manager.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/path_safety_checker_parameters.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/safety_check.hpp"
#include "autoware/behavior_path_start_planner_module/pull_out_path.hpp"

#include <autoware/route_handler/route_handler.hpp>

#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/predicted_path.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <lanelet2_core/Forward.h>

#include <memory>
#include <optional>
#include <utility>

namespace autoware::behavior_path_planner::start_planner_utils
{
using autoware::behavior_path_planner::utils::path_safety_checker::EgoPredictedPathParams;
using autoware::route_handler::RouteHandler;
using autoware_internal_planning_msgs::msg::PathWithLaneId;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_perception_msgs::msg::PredictedPath;
using geometry_msgs::msg::Pose;
using geometry_msgs::msg::Twist;

PathWithLaneId getBackwardPath(
  const RouteHandler & route_handler, const lanelet::ConstLanelets & target_lanes,
  const Pose & current_pose, const Pose & backed_pose, const double velocity);
lanelet::ConstLanelets getPullOutLanes(
  const std::shared_ptr<const PlannerData> & planner_data, const double backward_length);
std::optional<PathWithLaneId> extractCollisionCheckSection(
  const PullOutPath & path, const double collision_check_distance_from_end);

// joinoff S13 2026-11-28: NERO_BPP_OFFROUTE_START=<max m>[,<join 0|1>[,<crawl m/s>]] (1 = 6.0,1,1.5), read here and in
// behavior_path_planner's planner_manager (which lets start_planner be asked at a route start off every route lanelet).
// start_planner then owns that start: a planned join from the robot's own pose (NERO_SP_HEADING_JOIN's quintic) over the
// unmapped strip when it is lawful (<= max m from the lanelet, forward only, the body crosses no other road lanelet and no
// mapped barrier line, clear of EVERY standing object by the collision margin, lanes or not), at <= crawl m/s until the body is
// inside the lane, with the drivable area made around the path (as for a free-space pull-out); otherwise its stop path at the
// robot with the reason logged, re-planned every backward_path_update_duration. join 0 = always the stand. Unset = stock.
struct NeroOffRouteStartCfg
{
  bool on{false};
  double max_m{6.0};
  bool join{true};
  double crawl{1.5};
};
const NeroOffRouteStartCfg & neroOffRouteStartCfg();
// the robot stands in no lanelet of the route (planner_manager's "ego is out of route", without its beyond-the-goal case)
bool neroIsOffLaneStart(const std::shared_ptr<const PlannerData> & planner_data);
}  // namespace autoware::behavior_path_planner::start_planner_utils

#endif  // AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__UTIL_HPP_
