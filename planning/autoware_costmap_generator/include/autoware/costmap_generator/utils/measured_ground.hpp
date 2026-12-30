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

#ifndef AUTOWARE__COSTMAP_GENERATOR__UTILS__MEASURED_GROUND_HPP_
#define AUTOWARE__COSTMAP_GENERATOR__UTILS__MEASURED_GROUND_HPP_

#include "autoware/costmap_generator/utils/ground_scan.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace autoware::costmap_generator
{
/// \brief where the ground is, from the lidars, over the last moments
/// \details the costmap says where something stands. A cell it leaves free can also be one no beam
/// has reached, or have the edge of a kerb in it. A cell is
/// - closed when a step of 0.12 m or more was measured in it (three of six moments). The ground
/// does not move, and the
///   ring beside the vehicle goes blind just when the kerb is closest: it stays closed until both
///   its sides are measured again and no step lies there (three of six).
/// - unknown when it lies between two grounds of different height and no beam has met the edge. It
/// lasts as long.
/// - seen when a level piece of ground was measured within 0.2 m of it (three of six) and it is not
/// unknown.
class MeasuredGround
{
public:
  static constexpr double period = 0.1;  // [s] from one moment to the next, the lidars' own
  static constexpr int moments = 6;      // 0.6 s
  static constexpr int needed = 3;       // a single stray return, a passing leg never do

  /// \param[in] box, maximum_height: see GroundScan
  MeasuredGround(const SelfCropBox & box, const double maximum_height)
  : box_(box), maximum_height_(maximum_height)
  {
  }

  /// \brief what was measured stays on its place; what the window leaves behind is forgotten
  void move_to(const GroundWindow & window);

  /// \brief take in the scans of one moment, at most one of every lidar
  /// \param[in] stamp: [s] a moment that did not come counts as one in which nothing was measured
  void add(const std::vector<LidarScan> & scans, const double stamp);

  /// \brief no scans have come for the time of the memory: nothing is seen any more, what is closed
  /// or unknown stays
  void silence() { let_moments_go_by(moments); }

  void forget();

  [[nodiscard]] const GroundWindow & window() const { return window_; }
  [[nodiscard]] bool closed(const int cell) const { return closed_[cell] != 0; }
  [[nodiscard]] bool unknown(const int cell) const { return unknown_[cell] != 0; }
  [[nodiscard]] bool seen(const int cell) const
  {
    return often(was_seen_[cell]) && unknown_[cell] == 0;
  }

private:
  static bool often(const uint8_t moments_of_it);
  void let_moments_go_by(const int n);
  bool level_now(const int cell) const;
  bool both_sides_now(const int cell) const;

  SelfCropBox box_;
  double maximum_height_;
  GroundWindow window_;
  double last_{0.0};  // [s] stamp of the last moment
  std::vector<GroundScan> scans_;
  size_t measured_{0};  // scans of this moment

  // for every cell, the last moment in the lowest bit: was it so then?
  std::vector<uint8_t> was_step_, was_level_, was_seen_, was_hole_, had_both_sides_;
  std::vector<uint8_t> closed_, unknown_;
  std::vector<std::array<int8_t, 2>> foot_;  // [cells] from a step to the patch on its low side
  std::vector<std::array<int8_t, 4>>
    sides_;  // [cells] from a hole to the patches on both its sides
  std::vector<uint8_t> step_now_, seen_now_, hole_now_;
  // of the lidars that measure the same step or hole in this moment, the one that has it highest
  std::vector<GroundScan::Step> highest_step_;
  std::vector<GroundScan::Sides> highest_hole_;
};
}  // namespace autoware::costmap_generator

#endif  // AUTOWARE__COSTMAP_GENERATOR__UTILS__MEASURED_GROUND_HPP_
