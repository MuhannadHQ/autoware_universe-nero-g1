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

#ifndef AUTOWARE__COSTMAP_GENERATOR__UTILS__SEEN_GROUND_HPP_
#define AUTOWARE__COSTMAP_GENERATOR__UTILS__SEEN_GROUND_HPP_

#include <grid_map_ros/grid_map_ros.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace autoware::costmap_generator
{
/// \brief the ground a lidar has seen lately, on the cells of the costmap
/// \details the costmap says where something stands. A cell it leaves free can also be one no beam
/// has reached. A cell is seen when a return lies in it, or at most the radius away along either
/// axis, and is not older than the memory.
class SeenGround
{
public:
  /// \param[in] radius: [m] how far around a return the ground counts as seen
  /// \param[in] memory: [s] how long it does
  SeenGround(const double radius, const double memory) : radius_(radius), memory_(memory) {}

  /// \brief take in one pointcloud
  /// \param[in] points: all returns, the ground's too, in the frame of the grid
  /// \param[in] stamp: [s] when they were measured
  /// \param[in] maximum_height: [m] in that frame; a return from above it tells nothing about
  /// the ground below
  /// \param[in] grid: the costmap whose cells are used
  void add(
    const pcl::PointCloud<pcl::PointXYZ> & points, const double stamp, const double maximum_height,
    const grid_map::GridMap & grid);

  /// \brief 0 = seen, 1 = not seen, for the cells of the costmap at the time now [s]
  grid_map::Matrix unseen(const grid_map::GridMap & grid, const double now);

private:
  void move_to(const grid_map::GridMap & grid);

  double radius_;
  double memory_;
  double epoch_{0.0};  // [s] the layer holds floats: times are counted from the first pointcloud
  grid_map::GridMap last_return_{{"time"}};  // [s] since epoch_, NaN = none
};
}  // namespace autoware::costmap_generator

#endif  // AUTOWARE__COSTMAP_GENERATOR__UTILS__SEEN_GROUND_HPP_
