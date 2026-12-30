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

#include "autoware/behavior_path_lane_change_module/utils/lane_edge.hpp"

#include "autoware/behavior_path_planner_common/utils/utils.hpp"

#include <gtest/gtest.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>
#include <vector>

namespace
{
using autoware::behavior_path_planner::utils::getSignedDistanceFromLaneBoundary;
using autoware::behavior_path_planner::utils::lane_change::LaneEdge;
using Line = std::vector<lanelet::BasicPoint2d>;

lanelet::ConstLanelet lane_with(const Line & edge)
{
  lanelet::LineString3d left(lanelet::utils::getId());
  lanelet::LineString3d right(lanelet::utils::getId());
  for (const auto & p : edge) {
    left.push_back(lanelet::Point3d(lanelet::utils::getId(), p.x(), p.y(), 0.0));
    right.push_back(lanelet::Point3d(lanelet::utils::getId(), p.x(), p.y() - 3.5, 0.0));
  }
  return lanelet::Lanelet(lanelet::utils::getId(), left, right);
}

/// How often the edge and the library, asked with the whole line, say something else in any bit: on
/// and beside the points of the line, over its corners, where two segments are equally near, and in
/// the middle between two far parts of it.
int different_answers(const Line & edge, std::mt19937 & random)
{
  const auto lane = lane_with(edge);
  const LaneEdge left(lane, true);
  const LaneEdge right(lane, false);
  std::uniform_real_distribution<double> beside(-6.0, 6.0);
  std::uniform_int_distribution<std::size_t> any(0, edge.size() - 1);
  int different = 0;
  const auto ask = [&](const lanelet::BasicPoint2d & at) {
    geometry_msgs::msg::Point p;
    p.x = at.x();
    p.y = at.y();
    if (left.signed_distance(p) != getSignedDistanceFromLaneBoundary(lane, p, true)) ++different;
    if (right.signed_distance(p) != getSignedDistanceFromLaneBoundary(lane, p, false)) ++different;
  };
  for (std::size_t i = 0; i < edge.size(); ++i) {
    ask(edge[i]);
    ask(edge[i] + lanelet::BasicPoint2d(beside(random), beside(random)));
    ask(0.5 * (edge[i] + edge[any(random)]));
    if (i == 0 || i + 1 == edge.size()) continue;
    const lanelet::BasicPoint2d out =
      (edge[i] - edge[i - 1]).normalized() + (edge[i] - edge[i + 1]).normalized();
    if (!std::isfinite(out.x())) continue;
    for (const double far : {0.1, 1.0, 3.5}) ask(edge[i] + far * out);
  }
  return different;
}

/// A line that turns by up to `sharpest` [rad] at each point.
Line invented_line(const int points, const double sharpest, std::mt19937 & random)
{
  std::uniform_real_distribution<double> step(0.2, 6.0);
  std::uniform_real_distribution<double> turn(-sharpest, sharpest);
  Line line{{70000.0, 41000.0}};
  double heading = 0.0;
  for (int i = 1; i < points; ++i) {
    heading += turn(random);
    const double length = step(random);
    line.emplace_back(
      line.back().x() + length * std::cos(heading), line.back().y() + length * std::sin(heading));
  }
  return line;
}
}  // namespace

TEST(LaneEdge, saysWhatTheLibrarySaysOfTheWholeLine)
{
  std::mt19937 random(7);
  // a road, a bend, a corner, and back on itself; as few points as a line can have, those around the
  // library's limit, and many
  for (const double sharpest : {0.03, 0.5, 1.6, 3.1}) {
    for (const int points : {2, 3, 7, 49, 50, 51, 180, 400}) {
      for (int n = 0; n < 6; ++n) {
        EXPECT_EQ(different_answers(invented_line(points, sharpest, random), random), 0)
          << points << " points, turns up to " << sharpest;
      }
    }
  }
}

TEST(LaneEdge, aPointThatStandsThereTwiceChangesNothing)
{
  std::mt19937 random(8);
  for (int n = 0; n < 20; ++n) {
    Line line;
    for (const auto & p : invented_line(150, n % 2 == 0 ? 0.9 : 3.1, random)) {
      line.push_back(p);
      if (line.size() % 9 == 0) line.push_back(p);  // where two lanes meet
    }
    EXPECT_EQ(different_answers(line, random), 0) << n;
  }
}

TEST(LaneEdge, aLineThatMeetsItselfChangesNothing)
{
  std::mt19937 random(9);
  for (int n = 0; n < 20; ++n) {
    auto line = invented_line(120, 0.9, random);
    const Line again(line.begin() + 20, line.begin() + 60);
    line.insert(line.end(), again.rbegin(), again.rend());  // the same way back
    EXPECT_EQ(different_answers(line, random), 0) << n;
  }
}
