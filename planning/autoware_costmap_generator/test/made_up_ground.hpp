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

#ifndef MADE_UP_GROUND_HPP_
#define MADE_UP_GROUND_HPP_

#include "autoware/costmap_generator/utils/ground_scan.hpp"

#include <cmath>
#include <functional>
#include <limits>

namespace autoware::costmap_generator::test
{
constexpr float nothing = std::numeric_limits<float>::quiet_NaN();
constexpr SelfCropBox crop_box{-0.3, 1.6, -0.55, 0.55};
constexpr double maximum_height = 2.5;
// 12 x 12 m round the vehicle at the origin
constexpr GroundWindow window{-60, -60, 120, 120};

inline int index(const GroundWindow & w, const double x, const double y)
{
  return w.index(
    static_cast<int>(std::floor(x / GroundWindow::cell + 1e-9)) - w.i0,
    static_cast<int>(std::floor(y / GroundWindow::cell + 1e-9)) - w.j0);
}

/// \brief a street on the right of the vehicle (x -2 to 3 m, y -1 to -5 m), a return every 3 cm,
/// uneven by 1 cm \param[in] height: [m] at x, y; nothing = no beam gets there
inline LidarScan street(const std::function<float(double, double)> & height)
{
  LidarScan scan;
  for (int i = 0; i < 167; ++i) {
    for (int j = 0; j < 134; ++j) {
      const double x = -2.0 + 0.03 * i;
      const double y = -1.0 - 0.03 * j;
      const float h = height(x, y);
      if (std::isnan(h)) continue;
      scan.returns.push_back(
        {static_cast<float>(x), static_cast<float>(y), h + 0.005F * ((i * 7 + j * 5) % 3 - 1)});
    }
  }
  return scan;
}

/// \brief a kerb along x whose edge lies on the line y = edge, the ground behind it higher by step
/// \param[in] hidden: [m] so far before and behind the edge no beam gets
inline std::function<float(double, double)> kerb(
  const double edge, const double step, const double hidden = 0.0)
{
  return [=](const double, const double y) {
    if (std::abs(y - edge) < hidden) return nothing;
    return static_cast<float>(y > edge ? 0.0 : step);
  };
}
}  // namespace autoware::costmap_generator::test

#endif  // MADE_UP_GROUND_HPP_
