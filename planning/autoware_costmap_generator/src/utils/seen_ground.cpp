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

#include "autoware/costmap_generator/utils/seen_ground.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace autoware::costmap_generator
{
void SeenGround::move_to(const grid_map::GridMap & grid)
{
  const bool same_cells = (last_return_.getSize() == grid.getSize()).all() &&
                          last_return_.getResolution() == grid.getResolution();
  if (!same_cells) {
    last_return_.setGeometry(grid.getLength(), grid.getResolution(), grid.getPosition());
    last_return_["time"].setConstant(std::numeric_limits<float>::quiet_NaN());
    return;
  }
  // the costmap moves by whole cells: what was seen stays on its place
  last_return_.move(grid.getPosition());
  last_return_.convertToDefaultStartIndex();
  last_return_.setPosition(grid.getPosition());
}

void SeenGround::add(
  const pcl::PointCloud<pcl::PointXYZ> & points, const double stamp, const double maximum_height,
  const grid_map::GridMap & grid)
{
  move_to(grid);
  if (epoch_ == 0.0) epoch_ = stamp;

  auto & time = last_return_["time"];
  for (const auto & p : points) {
    if (!(p.z <= maximum_height)) continue;
    grid_map::Index i;
    if (!last_return_.getIndex(grid_map::Position(p.x, p.y), i)) continue;
    time(i.x(), i.y()) = static_cast<float>(stamp - epoch_);
  }
}

grid_map::Matrix SeenGround::unseen(const grid_map::GridMap & grid, const double now)
{
  move_to(grid);

  const auto & time = last_return_["time"];
  const auto t = static_cast<float>(now - epoch_);
  const auto memory = static_cast<float>(memory_);
  // a time ahead of now is from before the clock was set back; NaN compares false
  const grid_map::Matrix seen = ((time.array() - t).abs() <= memory).cast<float>();

  const auto reach = static_cast<int>(std::floor(radius_ / grid.getResolution() + 1e-6));
  const auto rows = static_cast<int>(seen.rows());
  const auto cols = static_cast<int>(seen.cols());
  grid_map::Matrix along_rows = seen;
  for (int d = 1; d <= std::min(reach, rows - 1); ++d) {
    along_rows.topRows(rows - d) = along_rows.topRows(rows - d).cwiseMax(seen.bottomRows(rows - d));
    along_rows.bottomRows(rows - d) =
      along_rows.bottomRows(rows - d).cwiseMax(seen.topRows(rows - d));
  }
  grid_map::Matrix near = along_rows;
  for (int d = 1; d <= std::min(reach, cols - 1); ++d) {
    near.leftCols(cols - d) = near.leftCols(cols - d).cwiseMax(along_rows.rightCols(cols - d));
    near.rightCols(cols - d) = near.rightCols(cols - d).cwiseMax(along_rows.leftCols(cols - d));
  }
  return (1.0F - near.array()).matrix();
}
}  // namespace autoware::costmap_generator
