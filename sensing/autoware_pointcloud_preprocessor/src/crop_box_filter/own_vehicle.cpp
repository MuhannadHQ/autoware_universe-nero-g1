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

#include "autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace autoware::pointcloud_preprocessor
{
namespace
{
using autoware::point_types::PointXYZIRCAEDT;

struct Return
{
  size_t index;
  PointXYZIRCAEDT point;
  bool may_be_part;  // on the part's beams, weak and high enough
};

Eigen::Vector3f positionOf(const PointXYZIRCAEDT & point)
{
  return {point.x, point.y, point.z};
}

float azimuthBetween(const float a, const float b)
{
  return std::abs(std::remainder(a - b, 2.0f * static_cast<float>(M_PI)));
}

bool belongTogether(const PointXYZIRCAEDT & a, const PointXYZIRCAEDT & b, const GrazedPart & part)
{
  const bool are_near = (positionOf(a) - positionOf(b)).norm() <= part.neighbor_distance;
  // the road is as far away as many a thing: it says nothing about what is behind the part
  const bool are_beside_the_shadow =
    std::min(a.z, b.z) >= part.min_height &&
    std::abs(a.distance - b.distance) <= part.neighbor_distance &&
    std::abs(static_cast<int>(a.channel) - static_cast<int>(b.channel)) <=
      static_cast<int>(part.shadow_channels) &&
    azimuthBetween(a.azimuth, b.azimuth) <= part.shadow_azimuth;
  return are_near || are_beside_the_shadow;
}

// The group of a return, grown from neighbor to neighbor: true if it ends before it has more than
// max_points and before it meets a return that is not the part's.
bool standsAlone(const Return & first, const std::vector<Return> & around, const GrazedPart & part)
{
  std::vector<Return> group{first};
  for (size_t i = 0; i < group.size(); ++i) {
    const auto member = group[i].point;
    for (const auto & other : around) {
      const bool is_in_group = std::any_of(
        group.begin(), group.end(), [&](const Return & g) { return g.index == other.index; });
      if (is_in_group || !belongTogether(member, other.point, part)) continue;
      if (!other.may_be_part || group.size() >= part.max_points) return false;
      group.push_back(other);
    }
  }
  return true;
}
}  // namespace

bool BeamWindow::contains(const PointXYZIRCAEDT & point) const
{
  return point.channel >= min_channel && point.channel <= max_channel &&
         point.distance >= min_distance && point.distance <= max_distance &&
         azimuthBetween(point.azimuth, middle_azimuth) <= half_width_azimuth;
}

std::vector<size_t> findGrazedPart(
  const std::vector<uint8_t> & data, const size_t point_step, const GrazedPart & part)
{
  const size_t size = data.size() / point_step;
  const auto read = [&](const size_t index) {
    PointXYZIRCAEDT p;
    std::memcpy(&p, &data[index * point_step], sizeof(p));
    const bool may_be_part =
      part.window.contains(p) && p.intensity <= part.max_intensity && p.z >= part.min_height;
    return Return{index, p, may_be_part};
  };

  Eigen::AlignedBox3f room;  // round everything that may be the part
  for (size_t i = 0; i < size; ++i) {
    const auto r = read(i);
    if (r.may_be_part) room.extend(positionOf(r.point));
  }
  if (room.isEmpty()) return {};
  room.min().array() -= part.neighbor_distance;
  room.max().array() += part.neighbor_distance;

  // the few returns that can belong together with one of them
  const auto is_beside_the_shadow = [&part](const PointXYZIRCAEDT & p) {
    return p.channel + part.shadow_channels >= part.window.min_channel &&
           p.channel <= part.window.max_channel + part.shadow_channels &&
           azimuthBetween(p.azimuth, part.window.middle_azimuth) <=
             part.window.half_width_azimuth + part.shadow_azimuth;
  };
  std::vector<Return> around;
  for (size_t i = 0; i < size; ++i) {
    const auto r = read(i);
    if (r.point.return_type == own_vehicle_return_type) continue;  // no thing beside the part
    if (room.contains(positionOf(r.point)) || is_beside_the_shadow(r.point)) around.push_back(r);
  }

  std::vector<size_t> own;
  for (const auto & r : around) {
    if (r.may_be_part && standsAlone(r, around, part)) own.push_back(r.index);
  }
  return own;
}
}  // namespace autoware::pointcloud_preprocessor
