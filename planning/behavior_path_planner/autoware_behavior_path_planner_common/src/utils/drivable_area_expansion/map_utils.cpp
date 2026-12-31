// Copyright 2023 TIER IV, Inc.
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

#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/map_utils.hpp"

#include <boost/geometry/strategies/strategies.hpp>

#include <lanelet2_core/Attribute.h>
#include <lanelet2_core/primitives/LineString.h>

#include <algorithm>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner::drivable_area_expansion
{
namespace
{
/// the segments of every line of one of these types, in the order of the map
std::vector<Segment2d> collect_segments(const lanelet::LaneletMap & lanelet_map, const std::vector<std::string> & types)
{
  std::vector<Segment2d> segments;
  LineString2d line;
  for (const auto & ls : lanelet_map.lineStringLayer) {
    if (has_types(ls, types)) {
      line.clear();
      for (const auto & p : ls) line.push_back(Point2d{p.x(), p.y()});
      for (auto segment_idx = 0LU; segment_idx + 1 < line.size(); ++segment_idx) {
        segments.push_back({line[segment_idx], line[segment_idx + 1]});
      }
    }
  }
  return segments;
}

SegmentRtree in_range(
  const std::vector<Segment2d> & segments, const Point & ego_point, const DrivableAreaExpansionParameters & params)
{
  SegmentRtree segments_in_range;
  const auto ego_p = Point2d{ego_point.x, ego_point.y};
  for (const auto & segment : segments) {
    if (boost::geometry::distance(segment, ego_p) < params.max_path_arc_length) {
      segments_in_range.insert(segment);
    }
  }
  return segments_in_range;
}
}  // namespace

SegmentRtree extract_uncrossable_segments(
  const lanelet::LaneletMap & lanelet_map, const Point & ego_point,
  const DrivableAreaExpansionParameters & params)
{
  return in_range(collect_segments(lanelet_map, params.avoid_linestring_types), ego_point, params);
}

SegmentRtree extract_uncrossable_segments(
  const lanelet::LaneletMapConstPtr & lanelet_map, const Point & ego_point,
  const DrivableAreaExpansionParameters & params)
{
  struct OfMap
  {
    std::weak_ptr<const lanelet::LaneletMap> lanelet_map;  // weak: the next map may lie at the same address
    std::vector<std::string> types;
    std::vector<Segment2d> segments;
  };
  static std::mutex mutex;
  static std::shared_ptr<const OfMap> of_map;

  std::shared_ptr<const OfMap> current;
  {
    const std::lock_guard<std::mutex> lock(mutex);
    if (!of_map || of_map->lanelet_map.lock() != lanelet_map || of_map->types != params.avoid_linestring_types) {
      of_map = std::make_shared<const OfMap>(OfMap{
        lanelet_map, params.avoid_linestring_types, collect_segments(*lanelet_map, params.avoid_linestring_types)});
    }
    current = of_map;
  }
  return in_range(current->segments, ego_point, params);
}

bool has_types(const lanelet::ConstLineString3d & ls, const std::vector<std::string> & types)
{
  constexpr auto no_type = "";
  const auto type = ls.attributeOr(lanelet::AttributeName::Type, no_type);
  return (type != no_type && std::find(types.begin(), types.end(), type) != types.end());
}
}  // namespace autoware::behavior_path_planner::drivable_area_expansion
