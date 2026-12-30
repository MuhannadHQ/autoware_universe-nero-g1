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

#ifndef AUTOWARE__POINTCLOUD_PREPROCESSOR__DOWNSAMPLE_FILTER__OWN_VEHICLE_MARK_HPP_
#define AUTOWARE__POINTCLOUD_PREPROCESSOR__DOWNSAMPLE_FILTER__OWN_VEHICLE_MARK_HPP_

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <array>
#include <cstdint>
#include <optional>

namespace autoware::pointcloud_preprocessor
{
/** Hands the mark of the vehicle's own parts (return_type = own_vehicle_return_type) through the
 *  downsampling, for the outline of a thing that is drawn without them while the vehicle parks.
 *
 *  `thinned` is what VoxelGridNearestCentroid makes of `input` with `voxel_size`: x, y, z in 16
 * bytes a point. It gets the field "return_type" (UINT8) in the unused byte 12:
 * own_vehicle_return_type where ALL points of that voxel are own, whichever of them the filter puts
 * out, else 0. A voxel that holds one real point is never own. Number, order and coordinates stay.
 * Without the field in `input`, or without an own point, `thinned` stays as it is, to the byte. */
void carry_own_vehicle_mark(
  const sensor_msgs::msg::PointCloud2 & input, const std::array<float, 3> & voxel_size,
  sensor_msgs::msg::PointCloud2 & thinned);

/** The last word on "the vehicle parks, pulls in or pulls out". Silence, an old word and a word
 * from the future (the clock ran backwards) are a no. Times in nanoseconds. */
class ParkingWord
{
public:
  /** ahead_ns: both stamps come from one computer, but not from one clock reading */
  explicit ParkingWord(int64_t timeout_ns, int64_t ahead_ns = 100'000'000);
  void take(int64_t stamp_ns, bool parks);
  bool parks(int64_t now_ns) const;

private:
  int64_t timeout_ns_;
  int64_t ahead_ns_;
  std::optional<int64_t> yes_stamp_ns_;
};
}  // namespace autoware::pointcloud_preprocessor

#endif  // AUTOWARE__POINTCLOUD_PREPROCESSOR__DOWNSAMPLE_FILTER__OWN_VEHICLE_MARK_HPP_
