// Copyright 2020 Tier IV, Inc.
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

/*
 * Copyright 2018-2019 Autoware Foundation. All rights reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef AUTOWARE__FREESPACE_PLANNER__FREESPACE_PLANNER_NODE_HPP_
#define AUTOWARE__FREESPACE_PLANNER__FREESPACE_PLANNER_NODE_HPP_

#include "autoware/freespace_planner/ground_seen.hpp"
#include "autoware/freespace_planner/pull_in.hpp"
#include "autoware/freespace_planner/room.hpp"
#include "autoware_utils/ros/logger_level_configure.hpp"

#include <autoware/freespace_planning_algorithms/astar_search.hpp>
#include <autoware/freespace_planning_algorithms/rrtstar.hpp>
#include <autoware/planning_factor_interface/planning_factor_interface.hpp>
#include <autoware_utils/ros/polling_subscriber.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/hazard_lights_command.hpp>  // NERO_PARK_HAZARD
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>

#ifdef ROS_DISTRO_GALACTIC
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#endif

#include <autoware/route_handler/route_handler.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>  // NERO_FREESPACE_EXIT
#include <lanelet2_core/LaneletMap.h>               // NERO_FREESPACE_EXIT

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <array>
#include <atomic>
#include <deque>
#include <functional>
#include <mutex>
#include <iostream>
#include <memory>
#include <map>
#include <limits>
#include <optional>
#include <string>
#include <vector>

class TestFreespacePlanner;

namespace autoware::freespace_planner
{
using autoware::freespace_planning_algorithms::AbstractPlanningAlgorithm;
using autoware::freespace_planning_algorithms::AstarParam;
using autoware::freespace_planning_algorithms::AstarSearch;
using autoware::freespace_planning_algorithms::PlannerCommonParam;
using autoware::freespace_planning_algorithms::RRTStar;
using autoware::freespace_planning_algorithms::RRTStarParam;
using autoware::freespace_planning_algorithms::VehicleShape;
using autoware_internal_planning_msgs::msg::Scenario;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::Trajectory;
using geometry_msgs::msg::PoseArray;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::TransformStamped;
using geometry_msgs::msg::Twist;
using nav_msgs::msg::OccupancyGrid;
using nav_msgs::msg::Odometry;

struct NodeParam
{
  std::string planning_algorithm;
  double waypoints_velocity;  // constant velocity on planned waypoints [km/h]
  double update_rate;         // replanning and publishing rate [Hz]
  double th_arrived_distance_m;
  double th_stopped_time_sec;
  double th_stopped_velocity_mps;
  double th_course_out_distance_m;  // collision margin [m]
  double th_obstacle_time_sec;
  double vehicle_shape_margin_m;
  bool replan_when_obstacle_found;
  bool replan_when_course_out;
};

class FreespacePlannerNode : public rclcpp::Node
{
public:
  explicit FreespacePlannerNode(const rclcpp::NodeOptions & node_options);

private:
  // ros
  rclcpp::Publisher<Trajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<PoseArray>::SharedPtr debug_pose_array_pub_;
  rclcpp::Publisher<PoseArray>::SharedPtr debug_partial_pose_array_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr completed_pub_;
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Float64Stamped>::SharedPtr
    processing_time_pub_;

  rclcpp::Subscription<LaneletRoute>::SharedPtr route_sub_;

  autoware_utils::InterProcessPollingSubscriber<OccupancyGrid> occupancy_grid_sub_{
    this, "~/input/occupancy_grid"};
  autoware_utils::InterProcessPollingSubscriber<
    OccupancyGrid, autoware_utils::polling_policy::Newest>
    seen_ground_sub_{this, "~/input/seen_ground"};
  autoware_utils::InterProcessPollingSubscriber<Scenario> scenario_sub_{this, "~/input/scenario"};
  autoware_utils::InterProcessPollingSubscriber<Odometry, autoware_utils::polling_policy::All>
    odom_sub_{this, "~/input/odometry", rclcpp::QoS{100}};

  rclcpp::TimerBase::SharedPtr timer_;

  // NERO_FREESPACE_SEARCH_HOLD (izpark-11 2026-12-14): a second timer in its own callback group publishes the stop
  // trajectory while planTrajectory() (A* up to time_limit, the straight-in tries) blocks the planner's own timer
  rclcpp::CallbackGroup::SharedPtr nero_hold_cbg_;
  rclcpp::TimerBase::SharedPtr nero_hold_timer_;
  std::mutex nero_hold_mtx_;
  Trajectory nero_hold_traj_;                    // the stop trajectory to repeat during the search (under the mutex)
  std::atomic<bool> nero_searching_{false};
  std::atomic<int64_t> nero_search_t0_ns_{0};    // steady-clock start of the running search
  std::atomic<int64_t> nero_hold_last_ns_{0};    // steady-clock time of the last repeated stop trajectory
  std::atomic<int> nero_hold_count_{0};          // stop trajectories repeated during the running search
  int nero_search_forced_ = 0;                   // research: NERO_FREESPACE_SEARCH_HOLD_TEST forced failures so far
  void neroHoldTick();
  void neroPlanWithHold();
  void neroTakePass(const autoware::freespace_planning_algorithms::PlannerWaypoints & way);  // neroPass's way becomes the plan
  // NERO_FREESPACE_KEEP_PLAN (izpark-13): blocked = stop with the plan kept; standing <s> = search for another way
  bool neroKeepPlan();
  double nero_blocked_since_ = -1.0;  // when the kept plan's path got blocked (-1 = clear)
  double nero_keep_try_t_ = -1e9;     // when it last searched for another way
  int nero_keep_tries_ = 0;

  // NERO_FREESPACE_PREDICTED_HOLD_S (nero, 2026-10-24): created only with the switch set
  rclcpp::Subscription<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr nero_objects_sub_;
  autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr nero_objects_;
  bool nero_holding_ = false;
  // NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S / NERO_PARK_SWING / NERO_FREESPACE_FINISH_SHORT (izpark-8 2026-12-13)
  double nero_hold_last_t_ = -1.0e9;  // the last cycle a road user held the vehicle
  bool nero_hold_swing_ = false;      // the hold is the swing's gap rule: it judges the swing whole until it clears
  bool nero_finish_extended_ = false; // the last straight was run on once to finish after a hold
  // NERO_FREESPACE_STRAIGHT_IN_WAIT_S / NERO_FREESPACE_REPARK_DEG (nero, 2026-10-24)
  double nero_straight_wait_since_ = -1.0;
  double nero_straight_wait_try_ = -1.0;
  int nero_reparks_ = 0;
  int nero_short_replans_ = 0;  // NERO_FREESPACE_STRAIGHT_FWD_MIN_M: re-plans for a segment too short to start
  double nero_failed_search_t_ = -1e9;  // NERO_FREESPACE_PREDICTED_HOLD_MOVING: when a full A* search last failed
  bool nero_repark_now_ = false;
  bool nero_repark_back_ = true;
  // NERO_FREESPACE_STALL_S (nero, parkfix 2026-10-25): created only with the switch set
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::OperationModeState>::SharedPtr nero_op_sub_;
  rclcpp::Subscription<autoware_control_msgs::msg::Control>::SharedPtr nero_cmd_sub_;
  autoware_adapi_v1_msgs::msg::OperationModeState::ConstSharedPtr nero_op_;
  autoware_control_msgs::msg::Control::ConstSharedPtr nero_cmd_;
  double nero_stall_since_ = -1.0;  // standing with a moving partial trajectory since (s)
  double nero_stall_last_t_ = -1.0;  // when the guard last saw a moving partial trajectory published (s)
  int nero_stall_recoveries_ = 0;   // since the last move
  bool nero_lead_in_now_ = false;   // the next plan starts with a straight move the vehicle can start
  bool nero_lead_unstartable_ = false;  // this plan does: the vehicle did not start with the last one
  double nero_start_blocked_since_ = -1.0;  // NERO_FREESPACE_START_ESCAPE hold: since when the start is blocked (s)
  int nero_lead_end_ = -1;          // index in trajectory_ where that straight move ends (-1: none)
  bool nero_lead_back_ = false;     // its direction
  int nero_unstartable_replans_ = 0;  // NERO_FREESPACE_MIN_SEGMENT: re-plans for a segment too short to start

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // params
  NodeParam node_param_;
  VehicleShape vehicle_shape_;

  // variables
  std::unique_ptr<AbstractPlanningAlgorithm> algo_;
  PoseStamped current_pose_;
  PoseStamped goal_pose_;

  Trajectory trajectory_;
  Trajectory partial_trajectory_;
  std::vector<size_t> reversing_indices_;
  size_t prev_target_index_ = 0;
  size_t target_index_ = 0;
  std::string task_;  // what the plan and is_completed_ are about: the parking task the scenario selector ordered (parking_task)
  bool is_completed_ = false;
  bool reset_in_progress_ = false;
  bool is_new_parking_cycle_ = true;
  boost::optional<rclcpp::Time> obs_found_time_;

  LaneletRoute::ConstSharedPtr route_;
  OccupancyGrid::ConstSharedPtr occupancy_grid_;
  Scenario::ConstSharedPtr scenario_;
  Odometry::ConstSharedPtr odom_;
  std::shared_ptr<autoware::route_handler::RouteHandler> route_handler_;

  std::deque<Odometry::ConstSharedPtr> odom_buffer_;

  // functions used in the constructor
  PlannerCommonParam getPlannerCommonParam();

  // functions, callback
  void onRoute(const LaneletRoute::ConstSharedPtr msg);
  void onOdometry(const Odometry::ConstSharedPtr msg);

  void onTimer();
  void cycle();
  void beginTask(const std::string & task);
  void updateData();
  void reset();
  void planTrajectory();
  void initializePlanningAlgorithm();
  bool isDataReady();

  /**
   * @brief Checks if a new trajectory planning is required.
   * @details A new trajectory planning is required if:
   *           - Current trajectory points are empty, or
   *           - Current trajectory collides with an object, or
   *           - Ego deviates from current trajectory
   * @return true if any of the conditions are met.
   */
  bool isPlanRequired();

  /**
   * @brief Sets the target index along the current trajectory points
   * @details if Ego is stopped AND is near the current target index along the trajectory,
   *          then will get the next target index along the trajectory.
   *          If the new target index is the same as the current target index, then
   *          is_complete_ is set to true, and will publish is_completed_msg.
   *          Otherwise will update prev_target_index_ and target_index_, to continue
   *          following the trajectory.
   */
  void updateTargetIndex();

  // NERO_FREESPACE_PREDICTED_HOLD_S: true = do not start the current partial trajectory now
  bool neroPredictedHold();
  // NERO_FREESPACE_PARKED_BOX: the vehicle's footprint at `pose` lies within the box around `ref` (the planned end)
  bool neroParkedEnough(const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Pose & ref, std::string & why);
  // NERO_FREESPACE_STALL_S / NERO_FREESPACE_START_ESCAPE: a straight move of `len` from `start` sweeps nothing new: the
  // real footprint's new area (cell centres) and the margin beyond it (grown half a cell) are free
  bool neroStraightFree(const geometry_msgs::msg::Pose & start, const bool back, const double len);
  // NERO_FREESPACE_ONE_MOVE: the current trajectory is a one-move plan; its published copy runs on at both ends
  bool nero_one_move_plan_ = false;
  // the earliest the vehicle can be at each point of partial_trajectory_ from `nearest` on: [s] from now
  std::vector<double> neroEarliestAt(const size_t nearest) const;
  void neroOnObjects(const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr msg);
  std::map<std::array<uint8_t, 16>, double> nero_car_moved_at_;  // [s] road users (uuid) that drove in the last seconds, and when last
  int neroViewBlockers(const geometry_msgs::msg::Pose & start, const double side) const;
  // the move out of the spot creeps while something is beside where the vehicle stood (now_s [s]: the node's time)
  void neroCreepOut(const double now_s);
  std::optional<geometry_msgs::msg::Pose> nero_creep_from_;  // where it stood; empty = no creep on this plan
  double nero_creep_seen_ = -1e9;                            // [s] something was beside it then
  bool nero_creeping_ = false;
  bool nero_goal_slid_ = false;  // NERO_PARK_SHORT_REVERSE: the goal of this plan was moved out of a blocked spot
  bool neroOwnStraight() const;
  size_t neroOneMoveSplit(const size_t straight_from) const;
  size_t nero_one_move_straight_from_ = 0;  // index of the final straight's first point in the last one-move plan
  Trajectory neroExtendForMpc(const Trajectory & in, const bool last_segment, const int run_on_dm = 20) const;
  // NERO_FREESPACE_ONE_MOVE (izpark 2026-11-29): straight + arc + straight in one direction of travel
  bool neroOneMove(
    const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal,
    autoware::freespace_planning_algorithms::PlannerWaypoints & out, std::string & why, const bool back_only = false);
  // NERO_PARK_SWING (izpark-6 2026-12-13): a spot across the opposite lane: a forward swing into it past the spot, then
  // the one reverse into the spot, as one plan (one gear change)
  // NERO_FREESPACE_FINISH_SHORT (izpark-8 2026-12-13): the last straight reverse runs on behind its end to be startable
  bool neroFinishShort(const double len);
  bool neroSwing(
    const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal,
    autoware::freespace_planning_algorithms::PlannerWaypoints & out, std::string & why);
  bool neroPass(  // NERO_PARK_PASS (izpark-15 2026-12-17): the spot's own lane: forward past the spot + the one reverse
    const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal,
    autoware::freespace_planning_algorithms::PlannerWaypoints & out, std::string & why, bool & blocked);
  // ... into a place along the lane: past it on the robot's own line, then one reverse, an S. Both only over ground a lidar has seen.
  bool neroRoomToChoose(const std::vector<geometry_msgs::msg::Pose> & way, const bool from_here) const;
  bool neroPassAlong(
    const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal,
    autoware::freespace_planning_algorithms::PlannerWaypoints & out, std::string & why, bool & blocked);
  // the forward move of both: the gentlest S that is free from start to the stop P, its last metres straight. across(x, y) [m]: how far
  // a point lies across the lane; no point of the move further than `most`. at: begins what is said in `tried`. free(poses, what): may
  // the vehicle drive there; it says itself why not
  struct ForwardTo
  {
    std::vector<geometry_msgs::msg::Pose> poses;
    double radius;  // [m]
    double widest;  // [m] the most across the lane
  };
  std::optional<ForwardTo> neroForwardTo(
    const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & P, const double straight_end,
    const std::function<double(double, double)> & across, const double most, const std::string & at, std::string & tried,
    const std::function<bool(const std::vector<geometry_msgs::msg::Pose> &, const std::string &)> & free) const;
  // the middle of the lane the route ends on: its last lanelets, and straight on into those that follow until one belongs to a junction
  // or the lane forks. Made once per route and map.
  const std::vector<std::array<double, 2>> & neroGoalLane();
  std::optional<std::vector<std::array<double, 2>>> nero_goal_lane_;
  bool neroAlongGoalLane(const geometry_msgs::msg::Pose & place);
  GroundSeen ground_seen_;  // round this place, over every route, also before the parking scenario begins
  // A route that ends on a lane inside a parking lot (a customer): at its end the robot picks a place to the right of the lane itself and
  // backs into it once. Never the search: it would back up first. No place, no way: it stays in the lane and has arrived.
  bool neroPullsIn() const;                                                               // ... on this route, and the robot is there
  void neroPullIn(const geometry_msgs::msg::Pose & start, const double now_s);      // one look for a way (now_s [s]: the node's time)
  bool neroStillInItsLine(const geometry_msgs::msg::Pose & pose);                   // it has not turned out of the lane yet
  void neroPublishPullIn(const double now_s);                                       // why it stands, readable from outside
  void neroStay();                                                                  // done where it stands
  pull_in::State nero_pull_in_;
  bool nero_way_over_unseen_{false};  // the last neroPass() had a way free of things, but over ground no lidar has seen
  std::unique_ptr<autoware::planning_factor_interface::PlanningFactorInterface> nero_pull_in_factor_;
  bool nero_pass_plan_ = false;       // the current trajectory is that plan (nero_swing_plan_ is on too)
  double nero_pass_wait_since_ = -1.0;  // [s] something stands on it since
  bool nero_swing_plan_ = false;      // the current trajectory is a swing + reverse
  size_t nero_swing_fwd_end_ = 0;     // index of the swing's last (forward) point in trajectory_
  bool nero_swing_waiting_ = false;   // logging: waiting for a gap before the swing
  // NERO_PARK_HAZARD (izpark-6 2026-12-13): hazard lights while parking into a registered spot, off once parked
  rclcpp::Publisher<autoware_vehicle_msgs::msg::HazardLightsCommand>::SharedPtr nero_hazard_pub_;
  int nero_hazard_state_ = 0;  // logging: 0 none, 1 on, 2 off (parked)
  std::vector<lanelet::BasicPolygon2d> nero_spots_;  // registered spots (parking_space tagged nero_spot), map frame
  bool neroInRegisteredSpot(const double x, const double y) const;
  void neroPublishHazard();
  // NERO_FREESPACE_STALL_S / NERO_FREESPACE_START_ESCAPE: a straight move from `start` the vehicle can start (forward
  // or reverse) whose swept area beyond the current footprint and end pose are free; false = none
  bool neroLeadIn(
    const geometry_msgs::msg::Pose & start, const bool start_blocked,
    std::vector<autoware::freespace_planning_algorithms::PlannerWaypoint> & lead, std::string & why);
  // NERO_FREESPACE_STALL_S: standing with a plan that says move -> recover (parked: done; else a lead-in plan);
  // true = recovered now (the caller publishes a stop this cycle)
  bool neroStallGuard();
  // NERO_FREESPACE_EXIT (izpark-4 2026-12-13): a route out of a spot: the goal is the route's first lane
  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr nero_map_sub_;
  lanelet::LaneletMapPtr nero_map_;
  bool nero_exit_active_ = false;
  void neroApplyExit();
  void neroEndExit();
  bool neroExitGoal(const LaneletRoute & route, geometry_msgs::msg::Pose & out, std::string & why);
  // ... and from where that move turns along the lane, beside its middle, back onto the middle (2026-12-24)
  bool neroExitReturn(autoware::freespace_planning_algorithms::PlannerWaypoints & om, std::string & why);
  std::vector<std::array<double, 2>> nero_exit_line_;  // [m] the route's centre line from its first lanelet on (map)
  double nero_exit_goal_s_ = 0.0;                      // [m] the route's goal along that line
  std::optional<geometry_msgs::msg::Pose> nero_exit_via_;  // the pose beside the middle, once goal_pose_ is the way back's end
  // the way back onto the middle did not fit: the move that ends beside it, and where its final straight begins; the way back is added
  // once it fits
  void neroExitAddReturn();
  // faster on the way back and on the middle, from this point of the trajectory on
  void neroExitInLaneSpeed();
  size_t nero_exit_return_from_ = 0;
  std::optional<autoware::freespace_planning_algorithms::PlannerWaypoints> nero_exit_short_;
  size_t nero_exit_short_from_ = 0;
  // The swing out of the spot: whoever is on it in the seconds looked ahead counts (neroPredictedHold), the time rule holds only along the
  // lane after it. It ends before this point of the trajectory, where the one move is split from its straight (also when the way back onto
  // the middle follows in one piece), and at the latest at the pose beside the middle (nero_exit_via_).
  size_t neroExitSwingAhead(const size_t nearest) const;
  size_t nero_exit_swing_end_ = std::numeric_limits<size_t>::max();
  // Standing in the spot with a makeshift instead of the one move out of it: the one move is tried again, and taken when it fits.
  // true = the vehicle waits this cycle (now_s [s]: the node's time)
  bool neroAwaitOneMove(const double now_s);
  double nero_one_move_wait_since_ = -1.0;  // [s] waiting for it since then, once per route; -1 = not begun
  // NERO_FREESPACE_ROLL_IN (izpark-4 2026-12-13): the next plan is the first since the scenario became active
  bool nero_first_plan_ = true;
  bool nero_roll_in_hold_ = false;  // NERO_FREESPACE_ROLL_IN: 0 m/s out until the robot stands

  // the room beside the vehicle when a piece of a plan began
  struct PieceRoom
  {
    int64_t plan;  // its stamp
    size_t from;   // its first point
    std::array<double, 4> keep;  // [m] to the middle of an occupied cell: left, right, front, rear
  };

  std::optional<PieceRoom> piece_room_;

  // while it pulls in, the less room it has the slower it rolls: only what is published, the planner's own piece and its checks stay
  void neroLookAtRoom();
  room::SpeedByRoom speed_by_room_;

  // a plan with all that belongs to it, to be put aside while another one is looked for
  struct Plan
  {
    Trajectory trajectory;
    Trajectory partial_trajectory;
    std::vector<size_t> reversing_indices;
    size_t prev_target_index;
    size_t target_index;
    bool one_move;
    bool swing;
    bool pass;
    int lead_end;
    bool lead_back;
    size_t swing_fwd_end;
    decltype(nero_creep_from_) creep_from;
    bool creeping;
    decltype(nero_exit_short_) exit_short;
    bool lead_unstartable;
    std::optional<PieceRoom> piece_room;
    int turning_point_tries;  // the tries at its turning point belong to the plan they were made for
    double turning_point_tried_at;
    size_t exit_swing_end;
  };
  Plan currentPlan() const;
  void takeBack(const Plan & plan);

  // the rest of a searched plan, at a change of direction
  bool changesDirectionAt(const size_t index) const;
  void planOnFromTurningPoint();
  bool at_turning_point_ = false;  // while it plans on from there
  bool no_way_on_ = false;         // it stands there and has none
  int turning_point_tries_ = 0;
  double turning_point_tried_at_ = 0.0;  // [s]

  /**
   * @brief Checks if current trajectory is colliding with an object.
   * @details Will check if an obstacle exists along the current trajectory,
   *          if there is no obstacle along the current trajectory, will reset obs_found_time_.
   *          If an obstacle exists and the variable obs_found_time_ is not initialized,
   *          will initialize with the current time.
   * @return true if there is an obstacle along current trajectory, AND duration since
   *         obs_found_time_ exceeds the parameter th_obstacle_time_sec
   */
  bool checkCurrentTrajectoryCollision();
  // the vehicle where it really stands, carried along partial_trajectory_ over the way it needs to stop, gets nearer to something
  bool realBodyMeetsObstacle();

  TransformStamped getTransform(const std::string & from, const std::string & to);

  std::unique_ptr<autoware_utils::LoggerLevelConfigure> logger_configure_;

  friend class ::TestFreespacePlanner;
};
}  // namespace autoware::freespace_planner

#endif  // AUTOWARE__FREESPACE_PLANNER__FREESPACE_PLANNER_NODE_HPP_
