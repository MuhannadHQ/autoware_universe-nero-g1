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

#include <cstdint>

namespace autoware::pointcloud_preprocessor
{
// The return type of a point that is a part of the vehicle itself. CropBoxFilterComponent
// (own_part) writes it, because only there the beam is still known; the point stays in the cloud
// for everyone. The map of the parking moves (autoware_costmap_generator) leaves such points out.
// Not one of the numbers the lidar drivers write (0 to 10), and not 0, which a point gets when its
// cloud has no such field.
constexpr uint8_t own_vehicle_return_type = 255;
}  // namespace autoware::pointcloud_preprocessor

#endif  // AUTOWARE__POINTCLOUD_PREPROCESSOR__CROP_BOX_FILTER__OWN_VEHICLE_HPP_
