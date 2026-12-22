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
#include "autoware/behavior_path_lane_change_module/utils/tunable.hpp"

#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <algorithm>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner::lane_change
{
namespace
{
using rcl_interfaces::msg::ParameterDescriptor;

/// Left and right read the same parameters: the second one finds them declared.
template <class T>
void read(
  rclcpp::Node & node, const std::string & name, T & value, const ParameterDescriptor & descriptor)
{
  const auto full = "lane_change." + name;
  value = node.has_parameter(full) ? node.get_parameter(full).get_value<T>()
                                   : node.declare_parameter<T>(full, value, descriptor);
}

ParameterDescriptor describe(const std::string & text, const std::string & unit)
{
  ParameterDescriptor descriptor;
  descriptor.description = text + " [" + unit + "]";
  return descriptor;
}
}  // namespace

void load(rclcpp::Node & node, const std::vector<Tunable> & tunables)
{
  for (const auto & tunable : tunables) {
    auto descriptor = describe(tunable.text, tunable.unit);
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = tunable.from;
    range.to_value = tunable.to;
    descriptor.floating_point_range.push_back(range);
    read(node, tunable.name, tunable.value, descriptor);
  }
}

void load(rclcpp::Node & node, const std::string & name, bool & value, const std::string & text)
{
  ParameterDescriptor descriptor;
  descriptor.description = text;
  read(node, name, value, descriptor);
}

void load(
  rclcpp::Node & node, const std::string & name, std::vector<double> & values,
  const std::string & unit, const double from, const double to, const std::string & text)
{
  const auto limits = "each from " + std::to_string(from) + " to " + std::to_string(to);
  auto descriptor = describe(text, unit);
  descriptor.additional_constraints = limits;
  read(node, name, values, descriptor);
  const bool is_inside = std::all_of(
    values.begin(), values.end(), [&](const double value) { return value >= from && value <= to; });
  if (!is_inside) {
    throw rclcpp::exceptions::InvalidParameterValueException{
      "parameter 'lane_change." + name + "' has a value outside of its limits: " + limits};
  }
}
}  // namespace autoware::behavior_path_planner::lane_change
