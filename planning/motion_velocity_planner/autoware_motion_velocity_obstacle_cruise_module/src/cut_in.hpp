// Copyright 2025 TIER IV, Inc. All rights reserved.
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

#ifndef CUT_IN_HPP_
#define CUT_IN_HPP_

#include "parameters.hpp"
#include "type_alias.hpp"

#include <autoware/motion_velocity_planner_common/planner_data.hpp>
#include <autoware/motion_velocity_planner_common/velocity_planning_result.hpp>
#include <rclcpp/rclcpp.hpp>

#include <unique_identifier_msgs/msg/uuid.hpp>

#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::motion_velocity_planner
{
struct CutInParam
{
  double horizon{};           // [s] how far ahead he and the robot are carried on
  double side_room{};         // [m] between the bodies: who comes nearer than this within the horizon is yielded to
  double reach{};             // [m] beside the robot's way; who is farther away is not looked at
  double max_heading{};       // [deg] against the robot's way
  double max_deceleration{};  // [m/s2]
  int cycles{};               // in a row before the robot eases off
  double least_gain{};        // [m] no brake keeps the room: easing off begins only if it makes this much ...
  double critical_room{};     // [m] ... or he would come nearer than this
  double taper{};             // [m] ... and then with the smallest brake that is within this of the best
  double hold_gain{};         // [m] a brake that makes less than this is not asked for
  // who is faster and still partly behind the robot counts by his places across his own lane
  struct FromBehind
  {
    double reach_behind{};      // [m] his front behind the robot's rear axle
    double reach{};             // [m] beside the robot's way
    double faster_by{};         // [m/s]
    double moved{};             // [m] across his lane ...
    double moved_within{};      // [s] ... in this time
    double sideways_speed{};    // [m/s] at least this until he is over
    double max_deceleration{};  // [m/s2] while he is behind
  } from_behind;
  // who turns in or crosses ahead of the robot's nose and can no longer stop before its way
  struct TurningIn
  {
    double min_heading{}, max_heading{};  // [deg]
    double stops_with{};                  // [m/s2] a driver who gives way stops with this
    double reach{};                       // [m] beside the robot's way
    double max_deceleration{};            // [m/s2]
  } turning_in;

  CutInParam() = default;
  explicit CutInParam(rclcpp::Node & node);
};

// somebody the robot eases off for in this cycle
struct CutInYield
{
  unique_identifier_msgs::msg::UUID object_id;
  geometry_msgs::msg::Pose pose;
  bool is_turning_in{false};
  double speed{};         // [m/s]
  double room_now{};      // [m] between his box and the robot's way
  double room_then{};     // [m] between the bodies within the horizon if the robot drives on
  double deceleration{};  // [m/s2] asked for
};

// A vehicle beside the robot that comes into its way, before it is there (DESIGN-cutin.md). Stock cruise keeps him in his own lane
// until he is in the way, and the safe distance to somebody faster is about nothing. His box is carried on along the robot's way with
// the speed and the heading he has now (autoware_core #517; in the trajectory's frame, so that who follows a bend beside the robot
// stays beside it), the robot with every brake in steps of 0.25 m/s2; the smallest one that keeps the room is asked for.
class CutInRule
{
public:
  CutInRule(
    const CutInParam & param, const std::vector<uint8_t> & object_types, const double min_object_speed,
    const CommonParam & common_param)
  : p_(param), object_types_(object_types), min_object_speed_(min_object_speed), common_param_(common_param)
  {
  }

  // Adds a slow stretch of the trajectory (who comes over) or a velocity limit (who turns in) to the result, and names everybody it
  // does this for. One log line when it begins and one when it ends.
  std::vector<CutInYield> plan(
    const std::vector<TrajectoryPoint> & traj_points, const PlannerData & planner_data,
    const std::vector<Polygon2d> & traj_polys, const rclcpp::Time & now, const rclcpp::Logger & logger, VelocityPlanningResult & result);

private:
  struct Conflict
  {
    double last{-1e9};  // [s] the last cycle he was foreseen too near
    int cycles{0};
    double yielded{-1e9};  // [s] the last cycle the robot eased off for him
  };
  struct Told
  {
    double begin, last;       // [s]
    double least_room;        // [m] foreseen
    double max_deceleration;  // [m/s2]
  };
  struct Place
  {
    double t, x, y;
  };

  bool is_target(const uint8_t label) const;
  void forget_old(const double now);
  void tell(const std::vector<CutInYield> & yields, const double now, const double robot_speed, const rclcpp::Logger & logger);
  // metres he moved across his own lane toward the robot (+1 left, -1 right) since `moved_within` ago
  double moved_across_lane(
    const std::string & id, const double now, const geometry_msgs::msg::Pose & pose, const int toward,
    const PlannerData & planner_data);

  CutInParam p_;
  std::vector<uint8_t> object_types_;
  double min_object_speed_;
  CommonParam common_param_;
  std::unordered_map<std::string, Conflict> conflicts_;
  std::unordered_map<std::string, std::deque<Place>> places_;
  std::unordered_map<std::string, Told> told_;
};
}  // namespace autoware::motion_velocity_planner

#endif  // CUT_IN_HPP_
