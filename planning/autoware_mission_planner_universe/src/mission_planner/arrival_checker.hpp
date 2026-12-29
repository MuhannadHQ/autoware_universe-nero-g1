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

#ifndef MISSION_PLANNER__ARRIVAL_CHECKER_HPP_
#define MISSION_PLANNER__ARRIVAL_CHECKER_HPP_

#include <autoware/motion_utils/vehicle/vehicle_state_checker.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <autoware_planning_msgs/msg/pose_with_uuid_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>

#include <string>

namespace autoware::mission_planner_universe
{

class ArrivalChecker
{
public:
  using PoseWithUuidStamped = autoware_planning_msgs::msg::PoseWithUuidStamped;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  explicit ArrivalChecker(rclcpp::Node * node);
  void set_goal();
  /// \param[in] ends_with_pull_in: the vehicle pulls in beside the lane at this goal: it has arrived when the
  /// parking planner is done with that, wherever its place is, and never before
  void set_goal(const PoseWithUuidStamped & goal, const bool ends_with_pull_in);
  bool is_arrived(const PoseStamped & pose) const;

private:
  double distance_;
  double angle_;
  double duration_;
  std::optional<PoseWithUuidStamped> goal_with_uuid_;
  bool ends_with_pull_in_ = false;
  rclcpp::Subscription<PoseWithUuidStamped>::SharedPtr sub_goal_;
  autoware::motion_utils::VehicleStopChecker vehicle_stop_checker_;

  // NERO_MISSION_ARRIVAL_WAIT_PARKING (nero, 2026-10-24; upstream autoware_universe #11170)
  bool nero_wait_parking_ = false;
  rclcpp::Subscription<autoware_internal_planning_msgs::msg::Scenario>::SharedPtr nero_sub_scenario_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr nero_sub_parking_state_;
  std::string nero_scenario_;
  bool nero_parking_completed_ = false;
  bool pulling_in_ = false;  // the Parking scenario of now is the pull-in at the end of the route
};

}  // namespace autoware::mission_planner_universe

#endif  // MISSION_PLANNER__ARRIVAL_CHECKER_HPP_
