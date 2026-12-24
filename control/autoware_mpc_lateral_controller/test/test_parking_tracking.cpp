// Copyright 2026 The Autoware Foundation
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

// The controller drives a parking plan in closed loop: a small vehicle (wheel base 0.85 m), its steering with dead time and lag, plans
// made of arcs of 0.5 m as the parking search makes them. The space the planner keeps free beside the body is 0.2 m, so the body has to
// stay well inside that.

#include "autoware/mpc_lateral_controller/mpc_lateral_controller.hpp"
#include "gtest/gtest.h"

#include <autoware_internal_planning_msgs/msg/scenario.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace
{
using autoware::motion::control::mpc_lateral_controller::MpcLateralController;
using autoware::motion::control::trajectory_follower::InputData;
using autoware::motion::control::trajectory_follower::LateralControllerBase;
using autoware_internal_planning_msgs::msg::Scenario;
using autoware_planning_msgs::msg::Trajectory;
using autoware_planning_msgs::msg::TrajectoryPoint;

constexpr double wheel_base = 0.85;    // [m]
constexpr double front = 1.25;         // [m] rear axle to the front of the body
constexpr double rear = 0.35;          // [m]
constexpr double half_width = 0.41;    // [m]
constexpr double steer_delay = 0.24;   // [s]
constexpr double steer_tau = 0.27;     // [s]
constexpr double steer_rate_lim = 1.0;  // [rad/s]
constexpr double dt = 0.03;            // [s]

struct State
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

void move(State & s, const double steer, const double ds)
{
  s.yaw += 0.5 * ds * std::tan(steer) / wheel_base;
  s.x += ds * std::cos(s.yaw);
  s.y += ds * std::sin(s.yaw);
  s.yaw += 0.5 * ds * std::tan(steer) / wheel_base;
}

geometry_msgs::msg::Pose to_pose(const State & s)
{
  geometry_msgs::msg::Pose p;
  p.position.x = s.x;
  p.position.y = s.y;
  p.orientation.z = std::sin(s.yaw / 2.0);
  p.orientation.w = std::cos(s.yaw / 2.0);
  return p;
}

// a plan of arcs of 0.5 m, each with its wheel angle [deg]; a point every 0.1 m
std::vector<State> make_plan(const std::vector<double> & arcs)
{
  std::vector<State> plan{State{}};
  for (const double deg : arcs) {
    for (int k = 0; k < 5; ++k) {
      plan.push_back(plan.back());
      for (int i = 0; i < 10; ++i) move(plan.back(), deg * M_PI / 180.0, 0.01);
    }
  }
  return plan;
}

// how far the corner of the body that is furthest off is from its place in the plan
double body_off_plan(const std::vector<State> & plan, const State & s)
{
  double nearest = std::numeric_limits<double>::max();
  State at;
  for (size_t i = 0; i + 1 < plan.size(); ++i) {
    for (int k = 0; k < 10; ++k) {
      State q;
      const double r = k / 10.0;
      q.x = plan[i].x + r * (plan[i + 1].x - plan[i].x);
      q.y = plan[i].y + r * (plan[i + 1].y - plan[i].y);
      q.yaw = plan[i].yaw + r * (plan[i + 1].yaw - plan[i].yaw);
      const double d = std::hypot(q.x - s.x, q.y - s.y);
      if (d < nearest) {
        nearest = d;
        at = q;
      }
    }
  }
  double off = 0.0;
  for (const double u : {front, -rear}) {
    for (const double v : {half_width, -half_width}) {
      const double dx = s.x + u * std::cos(s.yaw) - v * std::sin(s.yaw) -
                        (at.x + u * std::cos(at.yaw) - v * std::sin(at.yaw));
      const double dy = s.y + u * std::sin(s.yaw) + v * std::cos(s.yaw) -
                        (at.y + u * std::sin(at.yaw) + v * std::cos(at.yaw));
      off = std::max(off, std::hypot(dx, dy));
    }
  }
  return off;
}

class ParkingTracking : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", DEFAULT_PARAM_FILE});
    options.parameter_overrides(
      {{"ctrl_period", dt},
       {"ego_nearest_dist_threshold", 3.0},
       {"ego_nearest_yaw_threshold", 1.046},
       {"wheel_radius", 0.21},
       {"wheel_width", 0.12},
       {"wheel_base", wheel_base},
       {"wheel_tread", 0.645},
       {"front_overhang", front - wheel_base},
       {"rear_overhang", rear},
       {"left_overhang", 0.0875},
       {"right_overhang", 0.0875},
       {"vehicle_height", 0.52},
       {"max_steer_angle", 0.35}});
    node_ = std::make_shared<rclcpp::Node>("parking_tracking", options);
    node_->declare_parameter<double>("ctrl_period");
    node_->declare_parameter<double>("ego_nearest_dist_threshold");
    node_->declare_parameter<double>("ego_nearest_yaw_threshold");
    scenario_pub_ = node_->create_publisher<Scenario>("/planning/scenario_planning/scenario", rclcpp::QoS{1});
    controller_ = std::make_unique<MpcLateralController>(
      *node_, std::make_shared<diagnostic_updater::Updater>(node_));
  }

  void TearDown() override
  {
    controller_.reset();
    scenario_pub_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  void set_scenario(const std::string & name)
  {
    for (int i = 0; i < 100 && scenario_pub_->get_subscription_count() == 0; ++i) {
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
    Scenario msg;
    msg.current_scenario = name;
    scenario_pub_->publish(msg);
    for (int i = 0; i < 10; ++i) {
      rclcpp::spin_some(node_);
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // stands 2 s at the start of the plan while the wheels turn, then drives it at 2 km/h; the largest distance of a corner of the body
  // from its place in the plan
  double drive(const std::vector<double> & arcs, const double speed = 2.0 / 3.6)
  {
    const auto plan = make_plan(arcs);
    InputData in;
    in.current_trajectory.header.frame_id = "map";
    for (const auto & s : plan) {
      TrajectoryPoint p;
      p.pose = to_pose(s);
      p.longitudinal_velocity_mps = static_cast<float>(speed);
      in.current_trajectory.points.push_back(p);
    }
    in.current_trajectory.points.back().longitudinal_velocity_mps = 0.0;
    in.current_operation_mode.mode = autoware_adapi_v1_msgs::msg::OperationModeState::AUTONOMOUS;
    in.current_operation_mode.is_autoware_control_enabled = true;

    State ego;
    double steer = 0.0;
    double v = 0.0;
    double way = 0.0;
    double worst = 0.0;
    const double length = 0.5 * static_cast<double>(arcs.size());
    std::deque<double> commands(static_cast<size_t>(std::round(steer_delay / dt)), 0.0);
    for (int k = 0; way < length - 0.5 && k < 3000; ++k) {
      const double t = k * dt;
      in.current_trajectory.header.stamp = rclcpp::Time(static_cast<int64_t>((100.0 + t) * 1e9));
      in.current_odometry.header.stamp = in.current_trajectory.header.stamp;
      in.current_odometry.pose.pose = to_pose(ego);
      in.current_odometry.twist.twist.linear.x = v;
      in.current_steering.steering_tire_angle = static_cast<float>(steer);
      EXPECT_TRUE(controller_->isReady(in));
      commands.push_back(controller_->run(in).control_cmd.steering_tire_angle);
      const double target = std::clamp(commands.front(), -0.35, 0.35);
      commands.pop_front();
      steer += std::clamp((target - steer) / steer_tau, -steer_rate_lim, steer_rate_lim) * dt;
      v = t < 2.0 ? 0.0 : std::min(speed, v + 0.4 * dt);
      move(ego, steer, v * dt);
      way += v * dt;
      worst = std::max(worst, body_off_plan(plan, ego));
    }
    EXPECT_GE(way, length - 0.5);
    return worst;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Scenario>::SharedPtr scenario_pub_;
  std::unique_ptr<LateralControllerBase> controller_;
};
}  // namespace

// The two plans of the simulated way out round a person standing in front (2026-12-24, the place of 23 Dec 19:17): the body left them by
// up to 0.5 m within the first 2 m and touched the person, whom the plans passed with 0.4 m.
TEST_F(ParkingTracking, plan_that_turns_and_turns_back)
{
  set_scenario(Scenario::PARKING);
  EXPECT_LT(
    drive({16.1, 16.1, 16.1, 0.0, -5.3, -10.7, -16.1, -16.1, -16.1, 0.0, 5.3, 5.3, 5.3, 10.7, 10.7, 16.1, 16.1, 16.1}), 0.10);
}

TEST_F(ParkingTracking, plan_that_begins_with_a_short_turn)
{
  set_scenario(Scenario::PARKING);
  EXPECT_LT(
    drive({-10.7, -5.3, -5.3, 0.0, 10.7, 10.7, 10.7, 16.1, 16.1, 10.7, 10.7, 5.3, 5.3, 0.0, 0.0, 5.3, 5.3, 16.1}), 0.10);
}

// one arc and a straight: the way out in one move
TEST_F(ParkingTracking, one_arc_and_a_straight)
{
  set_scenario(Scenario::PARKING);
  EXPECT_LT(drive({14.0, 14.0, 14.0, 14.0, 14.0, 14.0, 14.0, 14.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}), 0.10);
}

// lane driving keeps the long window: the same plan is followed as loosely as ever
TEST_F(ParkingTracking, lane_driving_is_unchanged)
{
  set_scenario(Scenario::LANEDRIVING);
  EXPECT_NEAR(
    drive({16.1, 16.1, 16.1, 0.0, -5.3, -10.7, -16.1, -16.1, -16.1, 0.0, 5.3, 5.3, 5.3, 10.7, 10.7, 16.1, 16.1, 16.1}), 0.41, 0.02);
}
