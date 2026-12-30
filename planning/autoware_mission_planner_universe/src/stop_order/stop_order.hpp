// Copyright 2026 Nero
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

#ifndef STOP_ORDER__STOP_ORDER_HPP_
#define STOP_ORDER__STOP_ORDER_HPP_

#include <autoware/mission_planner_universe/mission_planner_plugin.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <nero_stop_order_msgs/srv/compare_stops.hpp>

#include <memory>
#include <string>

namespace autoware::mission_planner_universe::stop_order
{

/**
 * Which of several stops the robot drives to first (2026-12-30, Ahmed: "it should work out the path
 * then tell the operator who to go to first"). Every drive is planned by the mission planner's own
 * DefaultPlanner: the same map, route search, switches and time estimate as the route the robot
 * then gets, one route per drive, as each stop is a trip of its own.
 *
 * It has a planner of its own, in a process of its own. plan() leaves its route in the planner's
 * route handler (see MissionPlanner::cancel_route) and works through globals of the library
 * (g_nero_exit), so asking the mission planner's instance would change what its next re-route
 * starts from, and would keep it from its own callbacks meanwhile. Here nothing is shared with the
 * robot that drives: no route, no state, no odometry; the node publishes nothing the planners read.
 */
class StopOrder : public rclcpp::Node
{
public:
  explicit StopOrder(const rclcpp::NodeOptions & options);

private:
  using CompareStops = nero_stop_order_msgs::srv::CompareStops;
  using Pose = geometry_msgs::msg::Pose;

  void on_compare(
    const CompareStops::Request::SharedPtr req, const CompareStops::Response::SharedPtr res);

  pluginlib::ClassLoader<PlannerPlugin> plugin_loader_;
  std::shared_ptr<PlannerPlugin> planner_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::Service<CompareStops>::SharedPtr
    srv_compare_;  // there = it can answer: the map is loaded
};

}  // namespace autoware::mission_planner_universe::stop_order

#endif  // STOP_ORDER__STOP_ORDER_HPP_
