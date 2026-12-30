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

#ifndef STOP_ORDER__BEST_ORDER_HPP_
#define STOP_ORDER__BEST_ORDER_HPP_

#include <cstddef>
#include <vector>

namespace autoware::mission_planner_universe::stop_order
{

// More stops than a robot carries orders. The drives to plan grow with their square, the orders to
// compare with n!.
constexpr size_t max_stops = 6;

// Less than this apart = the same. Half of 96 real drives (December 2026) took between 1.0 and 1.3
// times the planned time: a minute, on one drive of eight.
constexpr double same_s = 60.0;

// The seconds of every drive between n stops: rows = from the start, then from each stop; columns =
// to each stop, then home. NaN = no route.
struct Drives
{
  size_t n{0};
  std::vector<double> seconds;

  static constexpr size_t from_start = 0;
  [[nodiscard]] static size_t from_stop(const size_t i) { return i + 1; }
  [[nodiscard]] size_t home() const { return n; }
  [[nodiscard]] double at(const size_t from, const size_t to) const
  {
    return seconds.at(from * (n + 1) + to);
  }
};

/**
 * @brief the order in which the robot drives to the stops: the least time driving, from where it is
 * past every stop and home
 *
 * Who ordered first is next unless another order saves more than same_s. Each choice depends only
 * on where the robot is and what is left, so driving the order never changes the rest of it. A stop
 * the robot has no route to goes last; an order with a drive it has no route for is taken only when
 * every order has one.
 * @param drives between the stops, given as they were ordered
 * @param fixed so many stops, from the front, stay first in the order given (set by hand)
 * @return which stop is first, second, ...
 */
std::vector<size_t> best_order(const Drives & drives, size_t fixed);

}  // namespace autoware::mission_planner_universe::stop_order

#endif  // STOP_ORDER__BEST_ORDER_HPP_
