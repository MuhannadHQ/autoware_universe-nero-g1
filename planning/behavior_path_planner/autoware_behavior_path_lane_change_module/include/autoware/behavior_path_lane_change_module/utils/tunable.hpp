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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__TUNABLE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__TUNABLE_HPP_

#include <rclcpp/rclcpp.hpp>

#include <string>
#include <vector>

namespace autoware::behavior_path_planner::lane_change
{
/// A number that the yaml sets: what it is, and between which values it makes sense. `ros2 param
/// describe` shows both. A value outside of them does not let the node start: declaring it throws
/// rclcpp::exceptions::InvalidParameterValueException, with the name and the limits.
struct Tunable
{
  std::string name;  ///< after "lane_change."
  double & value;    ///< holds the default: a yaml without the entry keeps it
  const char * unit;
  double from;
  double to;
  const char * text;  ///< what it is
};
void load(rclcpp::Node & node, const std::vector<Tunable> & tunables);

void load(rclcpp::Node & node, const std::string & name, bool & value, const std::string & text);

/// The limits are for every element. ROS checks only single numbers, so this one checks itself.
void load(
  rclcpp::Node & node, const std::string & name, std::vector<double> & values,
  const std::string & unit, double from, double to, const std::string & text);
}  // namespace autoware::behavior_path_planner::lane_change

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__TUNABLE_HPP_
