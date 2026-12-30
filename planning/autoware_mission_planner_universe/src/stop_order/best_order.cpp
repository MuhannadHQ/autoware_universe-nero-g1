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

#include "best_order.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

namespace autoware::mission_planner_universe::stop_order
{

namespace
{
// A drive without a route costs more than any run takes, so the order with the fewest of them wins.
constexpr double no_route_s = 1e6;

using Order = std::vector<size_t>;

double cost(const Drives & drives, const size_t from, const size_t to)
{
  const double s = drives.at(from, to);
  return std::isnan(s) ? no_route_s : s;
}

// The rest of the run from `from` past every stop of `left` and home: the order, and how long it
// takes.
std::pair<Order, double> rest_of(const Drives & drives, const size_t from, const Order & left)
{
  if (left.empty()) return {{}, cost(drives, from, drives.home())};
  std::vector<std::pair<Order, double>> ways;
  for (const auto next : left) {
    Order others;
    std::copy_if(left.begin(), left.end(), std::back_inserter(others), [&](const auto i) {
      return i != next;
    });
    auto [order, seconds] = rest_of(drives, Drives::from_stop(next), others);
    order.insert(order.begin(), next);
    ways.emplace_back(std::move(order), cost(drives, from, next) + seconds);
  }
  const auto quickest = std::min_element(
    ways.begin(), ways.end(), [](const auto & a, const auto & b) { return a.second < b.second; });
  return ways.front().second <= quickest->second + same_s ? ways.front() : *quickest;
}
}  // namespace

std::vector<size_t> best_order(const Drives & drives, const size_t fixed)
{
  // No route to it, from the start or any other stop: nothing is known about the way there.
  const auto no_way_to = [&](const size_t stop) {
    for (size_t from = 0; from <= drives.n; ++from) {
      if (from != Drives::from_stop(stop) && !std::isnan(drives.at(from, stop))) return false;
    }
    return true;
  };
  Order order;
  Order left;
  Order lost;
  for (size_t i = 0; i < drives.n; ++i) {
    (i < fixed ? order : no_way_to(i) ? lost : left).push_back(i);
  }
  const auto rest =
    rest_of(drives, order.empty() ? Drives::from_start : Drives::from_stop(order.back()), left)
      .first;
  order.insert(order.end(), rest.begin(), rest.end());
  order.insert(order.end(), lost.begin(), lost.end());
  return order;
}

}  // namespace autoware::mission_planner_universe::stop_order
