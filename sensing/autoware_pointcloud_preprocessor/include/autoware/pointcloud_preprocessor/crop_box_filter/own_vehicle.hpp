// Copyright 2026 Nero (Ahmed Alqurashi)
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

#ifndef AUTOWARE__POINTCLOUD_PREPROCESSOR__CROP_BOX_FILTER__OWN_VEHICLE_HPP_
#define AUTOWARE__POINTCLOUD_PREPROCESSOR__CROP_BOX_FILTER__OWN_VEHICLE_HPP_

#include <autoware/point_types/types.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace autoware::pointcloud_preprocessor
{
// The return type of a point that is a part of the vehicle itself. CropBoxFilterComponent
// (own_part, grazed_part) writes it, because only there the beam is still known; the point stays in
// the cloud for everyone. The map of the parking moves (autoware_costmap_generator) leaves such
// points out. Not one of the numbers the lidar drivers write (0 to 10), and not 0, which a point
// gets when its cloud has no such field.
constexpr uint8_t own_vehicle_return_type = 255;

// Where a part of the vehicle stands in a lidar's view, in the lidar's own fields.
struct BeamWindow
{
  uint16_t min_channel;
  uint16_t max_channel;
  float middle_azimuth;      // [rad] of the lidar, not of the vehicle
  float half_width_azimuth;  // [rad]
  float min_distance;        // [m] from the lidar
  float max_distance;        // [m]

  bool contains(const autoware::point_types::PointXYZIRCAEDT & point) const;
};

// A part of the vehicle that beams only graze. Such a beam returns a mix of the part and of what
// lies behind it, so its point can stand anywhere along the beam and the distance says nothing. It
// is told from a real thing by standing alone: a thing returns on every beam that hits it, and
// reaches out of so narrow a window.
struct GrazedPart
{
  BeamWindow window;
  uint8_t max_intensity;     // a mix is weak
  float min_height;          // [m] what is lower may stand on the ground: too few beams to tell
  size_t max_points;         // of one group
  float neighbor_distance;   // [m] points no farther apart than this are one group
  uint16_t shadow_channels;  // the part hides a piece of what is behind it: points at the same
  float shadow_azimuth;      // [rad] distance on both sides of its shadow are one group as well
};

// Which points of a cloud are such a mix: all of a group or none of it. The cloud's data are
// PointXYZIRCAEDT, one every point_step bytes, z upwards, the vehicle's body already cut out.
std::vector<size_t> findGrazedPart(
  const std::vector<uint8_t> & data, size_t point_step, const GrazedPart & part);
}  // namespace autoware::pointcloud_preprocessor

#endif  // AUTOWARE__POINTCLOUD_PREPROCESSOR__CROP_BOX_FILTER__OWN_VEHICLE_HPP_
