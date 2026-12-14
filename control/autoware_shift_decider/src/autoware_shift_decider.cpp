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

#include "autoware/shift_decider/autoware_shift_decider.hpp"

#include <rclcpp/timer.hpp>

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <functional>

namespace autoware::shift_decider
{
namespace
{
// [nero 2026-12-14 SHIFTSTEADY] NERO_SHIFT_STEADY_S: how long (s) the gear report must hold one value before the
// command follows it while not DRIVING. Unset = 0.5; 0 = the old echo of every report.
double neroShiftSteadyS()
{
  const char * e = std::getenv("NERO_SHIFT_STEADY_S");
  if (!e || !*e) {
    return 0.5;
  }
  char * end = nullptr;
  const double v = std::strtod(e, &end);
  if (end == e || !(v >= 0.0 && v <= 5.0)) {
    fprintf(stderr, "[NERO_SHIFT_STEADY_S] bad value '%s': 0.5 s\n", e);
    return 0.5;
  }
  fprintf(
    stderr, "[NERO_SHIFT_STEADY_S] %.2f s%s\n", v,
    v > 0.0 ? ": not driving, the gear report is followed once it holds one value this long"
            : ": off, every gear report echoed (upstream)");
  return v;
}
}  // namespace

ShiftDecider::ShiftDecider(const rclcpp::NodeOptions & node_options)
: Node("shift_decider", node_options)
{
  using std::placeholders::_1;

  static constexpr std::size_t queue_size = 1;
  rclcpp::QoS durable_qos(queue_size);
  durable_qos.transient_local();

  park_on_goal_ = declare_parameter<bool>("park_on_goal");
  steady_gear_s_ = neroShiftSteadyS();
  last_report_change_ = now();

  pub_shift_cmd_ =
    create_publisher<autoware_vehicle_msgs::msg::GearCommand>("output/gear_cmd", durable_qos);

  initTimer(0.1);
}

void ShiftDecider::onTimer()
{
  control_cmd_ = sub_control_cmd_.take_data();
  autoware_state_ = sub_autoware_state_.take_data();
  current_gear_ptr_ = sub_current_gear_.take_data();
  if (!autoware_state_ || !control_cmd_ || !current_gear_ptr_) {
    return;
  }
  if (!have_report_) {
    // the first report counts as steady (nothing to compare it with): the node starts on the vehicle's gear
    have_report_ = true;
    report_steady_ = true;
    last_report_ = current_gear_ptr_->report;
  } else if (current_gear_ptr_->report != last_report_) {
    last_report_ = current_gear_ptr_->report;
    last_report_change_ = now();
    report_steady_ = steady_gear_s_ <= 0.0;
  } else if (!report_steady_ && (now() - last_report_change_).seconds() >= steady_gear_s_) {
    report_steady_ = true;
  }

  updateCurrentShiftCmd();
  pub_shift_cmd_->publish(shift_cmd_);
}

void ShiftDecider::updateCurrentShiftCmd()
{
  using autoware_system_msgs::msg::AutowareState;
  using autoware_vehicle_msgs::msg::GearCommand;

  shift_cmd_.stamp = now();
  static constexpr double vel_threshold = 0.01;  // to prevent chattering
  if (autoware_state_->state == AutowareState::DRIVING) {
    if (control_cmd_->longitudinal.velocity > vel_threshold) {
      shift_cmd_.command = GearCommand::DRIVE;
    } else if (control_cmd_->longitudinal.velocity < -vel_threshold) {
      shift_cmd_.command = GearCommand::REVERSE;
    } else {
      shift_cmd_.command = prev_shift_command;
    }
  } else {
    if (
      (autoware_state_->state == AutowareState::ARRIVED_GOAL ||
       autoware_state_->state == AutowareState::WAITING_FOR_ROUTE) &&
      park_on_goal_) {
      shift_cmd_.command = GearCommand::PARK;
    } else if (report_steady_) {
      shift_cmd_.command = current_gear_ptr_->report;  // the vehicle's gear, settled: keep it
    } else {
      shift_cmd_.command = prev_shift_command;  // the report is moving (mid-shift): hold, never echo it
    }
  }
  prev_shift_command = shift_cmd_.command;
}

void ShiftDecider::initTimer(double period_s)
{
  const auto period_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(period_s));
  timer_ =
    rclcpp::create_timer(this, get_clock(), period_ns, std::bind(&ShiftDecider::onTimer, this));
}
}  // namespace autoware::shift_decider

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::shift_decider::ShiftDecider)
