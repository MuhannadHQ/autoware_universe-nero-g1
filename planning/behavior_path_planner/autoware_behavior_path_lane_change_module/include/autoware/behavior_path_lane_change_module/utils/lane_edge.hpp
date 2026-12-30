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

#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__LANE_EDGE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__LANE_EDGE_HPP_

#include <geometry_msgs/msg/point.hpp>

#include <boost/geometry/geometries/box.hpp>
#include <boost/geometry/geometries/point.hpp>
#include <boost/geometry/index/rtree.hpp>

#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/LineString.h>

#include <cstddef>
#include <utility>

namespace autoware::behavior_path_planner::utils::lane_change
{
/// One edge of a lane, to be asked for many points. The library sorts all segments of a long line
/// into a search tree for every point that it is asked for, and throws the tree away. Here it is
/// kept. The tree and the way through it are the library's (Lanelet2 1.2, projectedPointL2PWithTree):
/// which one of two equally near segments counts, and with it the side at a corner, depends on them.
class LaneEdge
{
public:
  LaneEdge(const lanelet::ConstLanelet & lane, bool is_left);

  /// [m] beside the edge, + to its left: what utils::getSignedDistanceFromLaneBoundary says
  [[nodiscard]] double signed_distance(const geometry_msgs::msg::Point & position) const;

private:
  using Corner = boost::geometry::model::point<double, 2, boost::geometry::cs::cartesian>;
  using Box = boost::geometry::model::box<Corner>;
  using Node = std::pair<Box, std::size_t>;  ///< the segment from this point of the line to the next
  using Tree = boost::geometry::index::rtree<Node, boost::geometry::index::linear<8>>;

  lanelet::BasicLineString2d line_;
  Tree tree_;  ///< empty for a short line: there the library looks at every segment itself
};
}  // namespace autoware::behavior_path_planner::utils::lane_change

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__LANE_EDGE_HPP_
