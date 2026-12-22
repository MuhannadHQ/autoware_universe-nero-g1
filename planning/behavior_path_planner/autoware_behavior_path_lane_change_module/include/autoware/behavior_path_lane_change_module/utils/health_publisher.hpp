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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__HEALTH_PUBLISHER_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__HEALTH_PUBLISHER_HPP_

#include "autoware/behavior_path_lane_change_module/structs/change_memory.hpp"
#include "autoware/behavior_path_lane_change_module/utils/change_log.hpp"

#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <memory>
#include <string>

namespace autoware::behavior_path_planner::lane_change
{
/// `side`: "left" or "right". WARN when a step was told without a reason, OK otherwise: that a
/// change waits or is missed is traffic, not a fault.
[[nodiscard]] diagnostic_msgs::msg::DiagnosticStatus to_diagnostic(
  const ChangeHealth & health, const std::string & side);

/// Puts the changes to one side on /diagnostics once per second. Its timer is in the default
/// callback group of the node, like the planning cycle: the two never run at the same time.
class HealthPublisher
{
public:
  HealthPublisher(
    rclcpp::Node & node, std::string side, std::shared_ptr<const ChangeMemory> memory);

private:
  void publish() const;

  std::string side_;
  std::shared_ptr<const ChangeMemory> memory_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace autoware::behavior_path_planner::lane_change

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__HEALTH_PUBLISHER_HPP_
