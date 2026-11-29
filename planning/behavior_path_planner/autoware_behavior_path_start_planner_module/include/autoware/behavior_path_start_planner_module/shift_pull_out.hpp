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

#ifndef AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__SHIFT_PULL_OUT_HPP_
#define AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__SHIFT_PULL_OUT_HPP_

#include "autoware/behavior_path_start_planner_module/pull_out_path.hpp"
#include "autoware/behavior_path_start_planner_module/pull_out_planner_base.hpp"
#include "autoware_utils/system/time_keeper.hpp"

#include <autoware/lane_departure_checker/lane_departure_checker.hpp>

#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner
{
using autoware::lane_departure_checker::LaneDepartureChecker;
struct NeroHoldCtx;    // joinrest: NERO_SP_HOLD_BESIDE (shift_pull_out.cpp)
struct NeroLaneCache;

class ShiftPullOut : public PullOutPlannerBase
{
public:
  explicit ShiftPullOut(
    rclcpp::Node & node, const StartPlannerParameters & parameters,
    std::shared_ptr<autoware_utils::TimeKeeper> time_keeper =
      std::make_shared<autoware_utils::TimeKeeper>());

  PlannerType getPlannerType() const override { return PlannerType::SHIFT; };
  std::optional<PullOutPath> plan(
    const Pose & start_pose, const Pose & goal_pose,
    const std::shared_ptr<const PlannerData> & planner_data,
    PlannerDebugData & planner_debug_data) override;

  std::vector<PullOutPath> calcPullOutPaths(
    const RouteHandler & route_handler, const lanelet::ConstLanelets & road_lanes,
    const Pose & start_pose, const Pose & goal_pose,
    const BehaviorPathPlannerParameters & behavior_path_parameters);

  double calcBeforeShiftedArcLength(
    const PathWithLaneId & path, const double target_after_arc_length, const double dr);

  bool refineShiftedPathToStartPose(
    ShiftedPath & shifted_path, const Pose & start_pose, const Pose & end_pose,
    const double longitudinal_acc, const double lateral_acc);

  std::shared_ptr<LaneDepartureChecker> lane_departure_checker_;

  // joinoff: NERO_SP_HEADING_JOIN reads the robot's own pose (the start pose candidates lie on a lane-parallel line: their yaw is
  // the lane's); set by plan() for the start candidate at the robot (back distance 0), unset otherwise
  std::optional<Pose> nero_ego_pose_{};
  // joinoff S13: NERO_BPP_OFFROUTE_START - this planning starts off every route lanelet (set by plan()): the join path starts AT the
  // robot, crawls until the body is inside the lane, and is checked by neroOffLaneBlocked() instead of the lane-departure check
  bool nero_offlane_{false};
  std::optional<std::string> neroOffLaneBlocked(
    const PullOutPath & pull_out_path, const lanelet::ConstLanelets & road_lanes,
    const std::shared_ptr<const PlannerData> & planner_data) const;

  // joinrest: NERO_SP_HOLD_BESIDE (see util.hpp). plan() hands calcPullOutPaths the planner data (the standing objects);
  // calcPullOutPaths puts two empty "hold, then join" places (moved out / the robot's own offset) before every join candidate
  // and plan() works each out when its search comes to it (fb5: the first one is nearly always taken)
  std::shared_ptr<const PlannerData> nero_pd_{};
  struct NeroHoldSlot
  {
    int kind{0};           // 0 = a join candidate, 1 = hold on the line moved out, 2 = hold at the robot's own offset
    size_t k{0};           // the join candidate it belongs to
    size_t plain_idx{0};   // where that candidate is in the list
  };
  std::vector<NeroHoldSlot> nero_hold_slots_{};
  std::shared_ptr<NeroHoldCtx> nero_hold_ctx_{};      // what this planning knows about holding (kept for its margins)
  std::shared_ptr<NeroLaneCache> nero_lane_cache_{};  // the lanelets' areas for the body-in-lanes test
  void neroPrepareHold(
    std::vector<PullOutPath> & candidates, const std::vector<double> & cand_D, const PathWithLaneId & ref_path,
    const std::vector<double> & arc, const double s_ego, const double d0, const double th0, const Pose & jp,
    const Pose & start_pose, const double road_velocity, const bool terminal_is_goal, const double kappa_max,
    const double d_max, const lanelet::ConstLanelets & road_lanes);
  int neroResolveHold(
    const NeroHoldSlot & slot, const PathWithLaneId & plain, PullOutPath & pull_out_path,
    const std::shared_ptr<const PlannerData> & planner_data, std::string & note);
  bool neroBodyInLanes(
    const NeroHoldPlan & plan, const double ds_from, const double ds_to, const RouteHandler & route_handler,
    double & where);
  // set by the module around one plan(): only the "hold, then join" candidates may be returned (the start pose at the robot
  // was dropped by the stock front-object margin: no plain join from there)
  bool nero_hold_only_{false};
  // while the robot drives the hold: the row's standing objects that have come into view extend it (nullopt = no change).
  // any_speed: also for objects that are not standing (the module asks so when its dynamic-object check fails on the path,
  // and runs that check again on the result)
  std::optional<PullOutPath> neroExtendHold(
    const PullOutPath & current, const std::shared_ptr<const PlannerData> & planner_data,
    const bool any_speed = false);
  // (when the extension was last looked at, per kind of asking: [0] standing objects, [1] any_speed)
  const NeroHoldPlan * nero_ext_plan_[2]{nullptr, nullptr};
  std::uint64_t nero_ext_sig_[2]{0, 0};
  double nero_ext_x_[2]{0.0, 0.0};
  double nero_ext_y_[2]{0.0, 0.0};
  std::chrono::steady_clock::time_point nero_ext_time_[2]{};
  std::chrono::steady_clock::time_point nero_ext_call_[2]{};
  std::string nero_ext_logged_{};
  std::string nero_ext_text_{};  // the last extension's log line

  friend class TestShiftPullOut;

private:
  // Calculate longitudinal distance based on the acceleration limit, curvature limit, and the
  // minimum distance requirement.
  double calcPullOutLongitudinalDistance(
    const double lon_acc, const double shift_time, const double shift_length,
    const double max_curvature, const double min_distance) const;
};
}  // namespace autoware::behavior_path_planner

#endif  // AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__SHIFT_PULL_OUT_HPP_
