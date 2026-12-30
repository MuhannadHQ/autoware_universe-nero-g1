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

#include <lanelet2_core/geometry/LineString.h>

#include <optional>
#include <vector>

namespace autoware::behavior_path_planner::utils::lane_change
{
namespace bg = boost::geometry;

LaneEdge::LaneEdge(const lanelet::ConstLanelet & lane, const bool is_left)
: line_((is_left ? lane.leftBound2d() : lane.rightBound2d()).basicLineString())
{
  constexpr std::size_t long_line = 50;  // points, the library's own limit
  if (line_.size() < long_line) return;

  std::vector<Node> nodes;
  nodes.reserve(line_.size() - 1);
  for (std::size_t i = 0; i + 1 < line_.size(); ++i) {
    Box box;
    bg::envelope(lanelet::BasicSegment2d(line_[i], line_[i + 1]), box);
    nodes.emplace_back(box, i);
  }
  tree_ = Tree(nodes.begin(), nodes.end());
}

double LaneEdge::signed_distance(const geometry_msgs::msg::Point & position) const
{
  const lanelet::BasicPoint2d p(position.x, position.y);
  if (tree_.empty()) return lanelet::geometry::toArcCoordinates(line_, p).distance;

  lanelet::geometry::internal::ProjectedPointInfo<lanelet::BasicPoint2d> nearest;
  std::optional<double> distance;
  const auto by_box = bg::index::nearest(p, static_cast<unsigned>(tree_.size()));
  for (auto node = tree_.qbegin(by_box); node != tree_.qend(); ++node) {
    if (distance && *distance < bg::distance(node->first, p)) break;
    const lanelet::BasicSegment2d segment(line_[node->second], line_[node->second + 1]);
    const lanelet::BasicPoint2d projected = lanelet::geometry::project(segment, p);
    const double to_segment = (projected - p).norm();
    if (!distance || *distance > to_segment) {
      distance = to_segment;
      nearest = {segment, projected};
    }
    if (*distance == 0.0) break;
  }
  const double beside = lanelet::geometry::distance(nearest.projectedPoint, p);
  return lanelet::geometry::internal::isLeftOf(line_, p, nearest) ? beside : -beside;
}
}  // namespace autoware::behavior_path_planner::utils::lane_change
