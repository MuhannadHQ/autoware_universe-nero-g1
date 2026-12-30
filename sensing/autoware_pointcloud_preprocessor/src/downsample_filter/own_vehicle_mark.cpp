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

#include "autoware/pointcloud_preprocessor/downsample_filter/own_vehicle_mark.hpp"

#include "autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

namespace autoware::pointcloud_preprocessor
{
namespace
{
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using Cell = std::array<int, 3>;

constexpr uint32_t mark_offset = 12;  // behind x, y, z: pcl::PointXYZ takes 16 bytes and uses 12

std::optional<uint32_t> offset_of(
  const PointCloud2 & cloud, const std::string & name, const uint8_t datatype)
{
  for (const auto & field : cloud.fields) {
    if (field.name == name && field.datatype == datatype) return field.offset;
  }
  return std::nullopt;
}

/** the voxel of a point, as pcl::VoxelGridNearestCentroid counts it (in float); none for a point
 * that is no number */
class Cells
{
public:
  Cells(const PointCloud2 & cloud, const std::array<float, 3> & voxel_size) : cloud_(cloud)
  {
    const std::array<const char *, 3> names{"x", "y", "z"};
    for (size_t axis = 0; axis < 3; ++axis) {
      const auto offset = offset_of(cloud, names[axis], PointField::FLOAT32);
      readable_ = readable_ && offset;
      offsets_[axis] = offset.value_or(0);
      inverse_[axis] = 1.0f / voxel_size[axis];
    }
  }
  bool readable() const { return readable_; }
  std::optional<Cell> of(const size_t point) const
  {
    Cell cell{};
    for (size_t axis = 0; axis < 3; ++axis) {
      float value;
      std::memcpy(&value, &cloud_.data[point * cloud_.point_step + offsets_[axis]], sizeof(value));
      if (!std::isfinite(value)) return std::nullopt;
      cell[axis] = static_cast<int>(std::floor(value * inverse_[axis]));
    }
    return cell;
  }

private:
  const PointCloud2 & cloud_;
  std::array<uint32_t, 3> offsets_{};
  std::array<float, 3> inverse_{};
  bool readable_{true};
};
}  // namespace

void carry_own_vehicle_mark(
  const PointCloud2 & input, const std::array<float, 3> & voxel_size, PointCloud2 & thinned)
{
  const auto return_type = offset_of(input, "return_type", PointField::UINT8);
  const Cells input_cells(input, voxel_size);
  const Cells thinned_cells(thinned, voxel_size);
  if (!return_type || !input_cells.readable() || !thinned_cells.readable()) return;

  const size_t input_size = static_cast<size_t>(input.width) * input.height;
  const auto is_own = [&](const size_t i) {
    return input.data[i * input.point_step + *return_type] == own_vehicle_return_type;
  };

  // the voxels with an own point (a handful: the vehicle has few parts in view) ...
  std::vector<Cell> own;
  for (size_t i = 0; i < input_size; ++i) {
    if (!is_own(i)) continue;
    if (const auto cell = input_cells.of(i)) own.push_back(*cell);
  }
  if (own.empty()) return;
  std::sort(own.begin(), own.end());
  own.erase(std::unique(own.begin(), own.end()), own.end());

  // ... without those that hold a real point as well
  std::vector<bool> mixed(own.size(), false);
  const auto find = [&own](const Cell & cell) {
    const auto it = std::lower_bound(own.begin(), own.end(), cell);
    return it != own.end() && *it == cell ? std::optional<size_t>(it - own.begin()) : std::nullopt;
  };
  for (size_t i = 0; i < input_size; ++i) {
    if (is_own(i)) continue;
    const auto cell = input_cells.of(i);
    if (!cell) continue;
    if (const auto index = find(*cell)) mixed[*index] = true;
  }

  PointField field;
  field.name = "return_type";
  field.offset = mark_offset;
  field.datatype = PointField::UINT8;
  field.count = 1;
  thinned.fields.push_back(field);
  const size_t thinned_size = static_cast<size_t>(thinned.width) * thinned.height;
  for (size_t i = 0; i < thinned_size; ++i) {
    const auto cell = thinned_cells.of(i);
    const auto index = cell ? find(*cell) : std::nullopt;
    thinned.data[i * thinned.point_step + mark_offset] =
      index && !mixed[*index] ? own_vehicle_return_type : 0;
  }
}

ParkingWord::ParkingWord(const int64_t timeout_ns, const int64_t ahead_ns)
: timeout_ns_(timeout_ns), ahead_ns_(ahead_ns)
{
}

void ParkingWord::take(const int64_t stamp_ns, const bool parks)
{
  yes_stamp_ns_ = parks ? std::optional<int64_t>(stamp_ns) : std::nullopt;
}

bool ParkingWord::parks(const int64_t now_ns) const
{
  if (!yes_stamp_ns_) return false;
  const int64_t age_ns = now_ns - *yes_stamp_ns_;
  return -ahead_ns_ <= age_ns && age_ns <= timeout_ns_;
}
}  // namespace autoware::pointcloud_preprocessor
