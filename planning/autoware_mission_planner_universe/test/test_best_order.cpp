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

#include <../src/stop_order/best_order.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using autoware::mission_planner_universe::stop_order::best_order;
using autoware::mission_planner_universe::stop_order::Drives;
using Order = std::vector<size_t>;

namespace
{
constexpr double x = NAN;  // no route there, or a stop to itself

// Stops along a one-way loop of 1000 s, the robot's home at 0: going back to a stop it passed costs
// the rest of the loop.
Drives loop(const std::vector<double> & stops)
{
  const auto way = [](const double a, const double b) { return b >= a ? b - a : 1000.0 - a + b; };
  Drives d{stops.size(), {}};
  std::vector<double> from{0.0};
  from.insert(from.end(), stops.begin(), stops.end());
  for (size_t i = 0; i < from.size(); ++i) {
    for (size_t j = 0; j < stops.size(); ++j)
      d.seconds.push_back(i == j + 1 ? x : way(from[i], stops[j]));
    d.seconds.push_back(way(from[i], 1000.0));
  }
  return d;
}
}  // namespace

TEST(BestOrder, leastDrivingFirst)
{
  EXPECT_EQ(best_order(loop({700, 200}), 0), (Order{1, 0}));
  EXPECT_EQ(best_order(loop({200, 700}), 0), (Order{0, 1}));
  EXPECT_EQ(best_order(loop({700, 200, 450}), 0), (Order{1, 2, 0}));
  EXPECT_EQ(best_order(loop({}), 0), Order{});
}

TEST(BestOrder, aboutTheSameGoesToWhoOrderedFirst)
{
  const auto by = [](const double more) {
    return Drives{2, {100, 100, 0, x, 100, 100 + more, 100, x, 100}};
  };
  // Stop 0 first: 100 + 100 + 100. Stop 1 first: 100 + 100 + (100 + more).
  EXPECT_EQ(best_order(by(0), 0), (Order{0, 1}));
  EXPECT_EQ(best_order(by(500), 0), (Order{0, 1}));
  EXPECT_EQ(best_order(by(-59), 0), (Order{0, 1}));
  EXPECT_EQ(best_order(by(-61), 0), (Order{1, 0}));
}

TEST(BestOrder, setByHandStaysFirst)
{
  EXPECT_EQ(best_order(loop({700, 200, 450}), 1), (Order{0, 1, 2}));
  EXPECT_EQ(best_order(loop({700, 450, 200}), 2), (Order{0, 1, 2}));
  EXPECT_EQ(best_order(loop({700, 450, 200}), 1), (Order{0, 2, 1}));  // the best order behind it
}

TEST(BestOrder, noRoute)
{
  // No route to stop 0 from anywhere: last, the others in their best order.
  auto d = loop({500, 700, 200});
  for (size_t from = 0; from <= 3; ++from) d.seconds.at(from * 4) = x;
  EXPECT_EQ(best_order(d, 0), (Order{2, 1, 0}));
  // One drive without a route: the longer order that has them all.
  EXPECT_EQ(best_order(Drives{2, {100, 100, 0, x, x, 100, 900, x, 900}}, 0), (Order{1, 0}));
  // No route at all, from nowhere: as they were ordered.
  EXPECT_EQ(best_order(Drives{2, std::vector<double>(9, x)}, 0), (Order{0, 1}));
}

TEST(BestOrder, drivingItChangesNothing)
{
  // Once the robot stands at the first stop of the order, the best order from there is the rest of
  // it.
  const std::vector<double> stops{820, 90, 510, 530, 300};
  const auto order = best_order(loop(stops), 0);
  Drives rest = loop(stops);
  Order left;
  for (size_t i = 0; i < stops.size(); ++i) {
    if (i != order.front()) left.push_back(i);
  }
  Drives then{left.size(), {}};
  for (const auto from : {-1, 0, 1, 2, 3}) {
    const size_t row = Drives::from_stop(from < 0 ? order.front() : left.at(from));
    for (const auto to : left) then.seconds.push_back(rest.at(row, to));
    then.seconds.push_back(rest.at(row, rest.home()));
  }
  Order on;
  for (const auto i : best_order(then, 0)) on.push_back(left.at(i));
  EXPECT_EQ(on, Order(order.begin() + 1, order.end()));
}
