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

// When has the vehicle arrived: at a goal in a lane, and at one where it pulls in beside the lane.

#include "../src/mission_planner/arrival_checker.hpp"

#include <autoware/freespace_planner/ends_with_pull_in.hpp>

#include <nav_msgs/msg/odometry.hpp>

#include <gtest/gtest.h>

#include <memory>

using autoware::mission_planner_universe::ArrivalChecker;
using autoware_internal_planning_msgs::msg::Scenario;

class TestArrivalChecker : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    auto options = rclcpp::NodeOptions{};
    options.append_parameter_override("arrival_check_angle_deg", 45.0);
    options.append_parameter_override("arrival_check_distance", 1.0);
    options.append_parameter_override("arrival_check_duration", 1.0);
    node_ = std::make_shared<rclcpp::Node>("mission_planner", options);
    checker_ = std::make_unique<ArrivalChecker>(node_.get());
    odom_pub_ =
      node_->create_publisher<nav_msgs::msg::Odometry>("/localization/kinematic_state", 1);
    scenario_pub_ = node_->create_publisher<Scenario>("/planning/scenario_planning/scenario", 1);
  }
  void TearDown() override
  {
    checker_ = nullptr;
    node_ = nullptr;
    rclcpp::shutdown();
  }
  static ArrivalChecker::PoseStamped at(const double x, const double y)
  {
    ArrivalChecker::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.orientation.w = 1.0;
    return p;
  }
  // selector_knows: the scenario selector has the route as well, what it says from now on is about this one
  void set_goal(const bool ends_with_pull_in, const bool selector_knows = true)
  {
    ArrivalChecker::PoseWithUuidStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp.sec = stamp_;
    goal.pose = at(0.0, 0.0).pose;
    goal.uuid.uuid[0] = ++routes_;
    if (selector_knows) said_on_ = goal;
    checker_->set_goal(goal, ends_with_pull_in);
  }
  // standing for a little longer than the check asks for; pull_in: the scenario selector says that this parking is the pull-in
  void stand(
    const std::string & scenario, const bool done, const double speed = 0.0, const bool pull_in = false)
  {
    for (int i = 0; i < 70; ++i) {
      nav_msgs::msg::Odometry odom;
      odom.header.stamp = node_->now();
      odom.header.frame_id = "map";
      odom.twist.twist.linear.x = speed;
      odom_pub_->publish(odom);
      Scenario s;
      s.current_scenario = scenario;
      if (scenario == Scenario::PARKING) {
        namespace parking_task = autoware::freespace_planner::parking_task;
        const auto task = pull_in ? parking_task::pull_in(said_on_) : parking_task::spot(said_on_);
        s.activating_scenarios = {scenario, task};
        if (done) s.activating_scenarios.push_back(parking_task::done(task));
      }
      scenario_pub_->publish(s);
      rclcpp::sleep_for(std::chrono::milliseconds(20));
      rclcpp::spin_some(node_);
    }
  }
  void pull_in(const bool done, const double speed = 0.0) { stand(Scenario::PARKING, done, speed, true); }
  ArrivalChecker::PoseWithUuidStamped said_on_;  // the route the scenario selector speaks about
  uint8_t routes_ = 0;
  int stamp_ = 5;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<ArrivalChecker> checker_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<Scenario>::SharedPtr scenario_pub_;
};

TEST_F(TestArrivalChecker, PullingInItHasArrivedWhenParkingIsDoneAndNotBefore)
{
  set_goal(true);
  stand(Scenario::LANEDRIVING, false);
  EXPECT_FALSE(checker_->is_arrived(at(0.1, 0.0)));  // at the stop in the lane
  pull_in(false);
  EXPECT_FALSE(checker_->is_arrived(at(0.1, 0.0)));
  EXPECT_FALSE(checker_->is_arrived(at(6.0, 0.0)));  // at the gear change past the place
  pull_in(true, 0.5);
  EXPECT_FALSE(checker_->is_arrived(at(0.0, -2.0)));  // still rolling
  pull_in(true);
  EXPECT_TRUE(checker_->is_arrived(at(4.0, -2.2)));  // in its place, 4.6 m from the goal
  EXPECT_TRUE(checker_->is_arrived(at(0.1, 0.0)));   // or nothing was free: in the lane
}

// A trip begins with a parking move as well: out of the spot at home. When it is done the vehicle can stand for a moment before lane
// driving takes over (leave, 2026-12-30: 0.1 s, and the trip had ARRIVED 36 m before its goal)
TEST_F(TestArrivalChecker, TheWayOutOfTheSpotAtHomeIsNoArrival)
{
  set_goal(true);
  stand(Scenario::PARKING, true);
  EXPECT_FALSE(checker_->is_arrived(at(-36.0, 0.0)));
  EXPECT_FALSE(checker_->is_arrived(at(-10.0, 0.0)));  // nor when the customer lives next door
  stand(Scenario::LANEDRIVING, false);
  EXPECT_FALSE(checker_->is_arrived(at(0.1, 0.0)));
  pull_in(false);
  EXPECT_FALSE(checker_->is_arrived(at(0.1, 0.0)));
  pull_in(true);
  EXPECT_TRUE(checker_->is_arrived(at(0.0, -2.0)));
}

// The route was sent again at the stop: the selector went through lane driving within one cycle, only Parking is heard. And the parking of
// the route before does not count
TEST_F(TestArrivalChecker, TheRouteSentAgainAtTheStop)
{
  set_goal(true);
  pull_in(true);
  EXPECT_TRUE(checker_->is_arrived(at(0.0, -2.0)));
  set_goal(true);
  EXPECT_FALSE(checker_->is_arrived(at(0.0, -2.0)));
  pull_in(false);
  EXPECT_FALSE(checker_->is_arrived(at(0.0, -2.0)));
  pull_in(true);
  EXPECT_TRUE(checker_->is_arrived(at(0.0, -2.0)));
}

// The vehicle stands in its place at one customer when the trip to the next one comes. The selector has not got that route yet
TEST_F(TestArrivalChecker, WhatWasSaidOnTheRouteBeforeDoesNotCount)
{
  set_goal(true);
  pull_in(true);
  EXPECT_TRUE(checker_->is_arrived(at(0.0, -2.0)));
  set_goal(true, false);
  pull_in(true);
  EXPECT_FALSE(checker_->is_arrived(at(0.0, -2.0)));
}

// the trip is cancelled while the selector still says what it said about it; the next one goes to the same goal
TEST_F(TestArrivalChecker, ACancelledTripDoesNotArrive)
{
  set_goal(true);
  pull_in(true);
  EXPECT_TRUE(checker_->is_arrived(at(0.0, -2.0)));
  checker_->set_goal();
  pull_in(true);
  EXPECT_FALSE(checker_->is_arrived(at(0.0, -2.0)));
  set_goal(true, false);
  pull_in(true);
  EXPECT_FALSE(checker_->is_arrived(at(0.0, -2.0)));
}

// the second leg of a route: the same uuid, another goal
TEST_F(TestArrivalChecker, WhatWasSaidOnTheFirstLegDoesNotCount)
{
  set_goal(true);
  pull_in(true);
  EXPECT_TRUE(checker_->is_arrived(at(0.0, -2.0)));
  --routes_;
  stamp_ = 7;
  set_goal(true, false);
  pull_in(true);
  EXPECT_FALSE(checker_->is_arrived(at(0.0, -2.0)));
}

TEST_F(TestArrivalChecker, AGoalInTheLaneAsBefore)
{
  set_goal(false);
  stand(Scenario::LANEDRIVING, false);
  EXPECT_TRUE(checker_->is_arrived(at(0.5, 0.0)));
  EXPECT_FALSE(checker_->is_arrived(at(1.5, 0.0)));
  stand(Scenario::PARKING, false);
  EXPECT_FALSE(checker_->is_arrived(at(0.5, 0.0)));
  stand(Scenario::PARKING, true);
  EXPECT_TRUE(checker_->is_arrived(at(0.5, 0.0)));
}
