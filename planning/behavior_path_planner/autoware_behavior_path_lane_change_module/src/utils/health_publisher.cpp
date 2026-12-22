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
#include "autoware/behavior_path_lane_change_module/utils/health_publisher.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <utility>

namespace autoware::behavior_path_planner::lane_change
{
diagnostic_msgs::msg::DiagnosticStatus to_diagnostic(
  const ChangeHealth & health, const std::string & side)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  DiagnosticStatus status;
  status.name = "lane_change: " + side;
  status.hardware_id = "none";
  const auto add = [&](const std::string & key, const std::string & value) {
    auto & entry = status.values.emplace_back();
    entry.key = key;
    entry.value = value;
  };

  const trace::Reason nothing{"-", "-"};
  const auto & waits_on = health.waits_on ? *health.waits_on : nothing;
  const auto & counts = health.counts;
  status.level = health.is_ok() ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
  status.message = health.is_ok()
                     ? health.state + (health.waits_on ? ": " + waits_on.rule : "")
                     : std::to_string(counts.without_reason) + " steps without a reason";
  add("is_wanted", health.is_wanted ? "true" : "false");
  add("state", health.state);
  add("waiting_s", to_text(health.waiting, "%.2f"));
  add("waits_on", waits_on.rule);
  add("waits_on_object", waits_on.object.empty() ? "-" : waits_on.object);
  add("waits_on_number", to_text(waits_on.value, "%.2f"));
  add("waits_on_limit", to_text(waits_on.limit, "%.2f"));
  add("to_last_place_m", to_text(health.to_last_place, "%.2f"));
  add("made", std::to_string(counts.made));
  add("taken_back", std::to_string(counts.taken_back));
  add("withdrawn", std::to_string(counts.withdrawn));
  add("missed", std::to_string(counts.missed));
  add("dropped", std::to_string(counts.dropped));
  add("takeovers", std::to_string(counts.takeovers));
  add("broken_inputs", std::to_string(counts.broken_inputs));
  add("without_reason", std::to_string(counts.without_reason));
  return status;
}

HealthPublisher::HealthPublisher(
  rclcpp::Node & node, std::string side, std::shared_ptr<const ChangeMemory> memory)
: side_{std::move(side)},
  memory_{std::move(memory)},
  clock_{node.get_clock()},
  publisher_{node.create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(1).reliable())}
{
  timer_ = rclcpp::create_timer(&node, clock_, std::chrono::seconds(1), [this]() { publish(); });
}

void HealthPublisher::publish() const
{
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = clock_->now();
  message.status.push_back(
    to_diagnostic(memory_->change_log.health(rclcpp::Time(message.header.stamp).seconds()), side_));
  publisher_->publish(message);
}
}  // namespace autoware::behavior_path_planner::lane_change
