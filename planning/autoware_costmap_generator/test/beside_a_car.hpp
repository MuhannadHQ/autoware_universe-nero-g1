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

#ifndef BESIDE_A_CAR_HPP_
#define BESIDE_A_CAR_HPP_

#include "autoware/costmap_generator/utils/false_echoes.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

/// \brief one moment of the vehicle's four lidars beside a parked car, beam by beam
namespace autoware::costmap_generator::test
{
using Return = LidarScan::Return;

/// \brief T-2181, 2026-12-31 13:22:51.1: 18 returns of the top lidar in the empty air between the
/// vehicle and a black car, of 5 to 7 of 255. The right lidar measured the car behind them
constexpr std::array<Return, 18> dots_of_t2181{{
  {0.464F, -0.595F, 1.117F}, {0.462F, -0.573F, 1.135F}, {0.465F, -0.658F, 1.104F},
  {0.449F, -0.561F, 1.124F}, {0.448F, -0.600F, 1.116F}, {0.446F, -0.554F, 1.139F},
  {0.445F, -0.598F, 1.130F}, {0.447F, -0.760F, 1.100F}, {0.448F, -0.561F, 1.083F},
  {0.437F, -0.718F, 1.091F}, {0.433F, -0.630F, 1.109F}, {0.430F, -0.664F, 1.102F},
  {0.432F, -0.677F, 1.050F}, {0.413F, -0.659F, 1.103F}, {0.412F, -0.590F, 1.117F},
  {0.412F, -0.785F, 1.028F}, {0.410F, -0.708F, 1.049F}, {0.380F, -0.615F, 1.196F}}};
constexpr uint8_t dark = 6;  // [of 255] what a black car sends back, and these dots

enum Lidar { top, front, left, right };  // as in lidar_topics

struct Mounted
{
  Return at;                    // [m] from the vehicle, where its beams start
  double sideways, up;          // [rad] from one beam to the next
  double lowest, highest;       // [rad]
};
constexpr double deg = M_PI / 180.0;
constexpr std::array<Mounted, 4> lidars{{
  {{0.427F, -0.002F, 1.238F}, 0.229 * deg, 0.69 * deg, -52.0 * deg, 15.0 * deg},
  {{1.141F, 0.032F, 0.211F}, 0.57 * deg, 0.57 * deg, -45.0 * deg, 45.0 * deg},
  {{0.646F, 0.247F, 0.725F}, 0.40 * deg, 0.97 * deg, -60.0 * deg, 60.0 * deg},
  {{0.625F, -0.228F, 0.755F}, 0.40 * deg, 0.97 * deg, -60.0 * deg, 60.0 * deg}}};

/// \brief how far a beam goes from a place in a direction (of length 1) until it meets a thing [m]
using Thing = std::function<double(const Return & from, const Return & towards)>;
constexpr double never = std::numeric_limits<double>::infinity();

inline Thing street()
{
  return [](const Return & from, const Return & d) { return d.z < 0.0F ? -from.z / d.z : never; };
}

/// \brief the side of a car, from the street up to 1.5 m, along x
inline Thing car(const double y)
{
  return [y](const Return & from, const Return & d) {
    if (d.y >= 0.0F) return never;
    const double r = (y - from.y) / d.y;
    const double z = from.z + r * d.z;
    const double x = from.x + r * d.x;
    return z > 0.0 && z < 1.5 && x > -2.0 && x < 3.0 ? r : never;
  };
}

/// \brief something upright: somebody (0.15 m), a stick (0.005 m)
inline Thing upright(
  const double x, const double y, const double radius, const double from_z, const double to_z)
{
  return [=](const Return & from, const Return & d) {
    const double a = d.x * d.x + d.y * d.y;
    const double b = d.x * (from.x - x) + d.y * (from.y - y);
    const double c =
      (from.x - x) * (from.x - x) + (from.y - y) * (from.y - y) - radius * radius;
    const double root = b * b - a * c;
    if (root < 0.0) return never;
    const double r = (-b - std::sqrt(root)) / a;
    const double z = from.z + r * d.z;
    return r > 0.0 && z > from_z && z < to_z ? r : never;
  };
}

/// \brief what each lidar measures to the right of the vehicle
inline std::vector<LidarScan> scans_of(const std::vector<Thing> & things)
{
  std::vector<LidarScan> scans;
  for (const auto & lidar : lidars) {
    LidarScan scan;
    scan.lidar = lidar.at;
    scan.beam = lidar.sideways * lidar.up;
    if (&lidar != &lidars[left]) {  // the vehicle itself is in its way
      for (double el = lidar.lowest; el < lidar.highest; el += lidar.up) {
        for (double az = -150.0 * deg; az < -30.0 * deg; az += lidar.sideways) {
          const Return d{
            static_cast<float>(std::cos(el) * std::cos(az)),
            static_cast<float>(std::cos(el) * std::sin(az)), static_cast<float>(std::sin(el))};
          double r = 20.0;  // [m]
          for (const auto & thing : things) r = std::min(r, thing(lidar.at, d));
          if (r >= 20.0) continue;
          const auto to = static_cast<float>(r);
          scan.returns.push_back(
            {lidar.at.x + to * d.x, lidar.at.y + to * d.y, lidar.at.z + to * d.z});
          scan.intensity.push_back(dark);
        }
      }
    }
    scans.push_back(scan);
  }
  return scans;
}

template <class Returns>
void add(const Returns & returns, const uint8_t intensity, LidarScan & scan)
{
  scan.returns.insert(scan.returns.end(), returns.begin(), returns.end());
  scan.intensity.insert(scan.intensity.end(), returns.size(), intensity);
}
}  // namespace autoware::costmap_generator::test

#endif  // BESIDE_A_CAR_HPP_
