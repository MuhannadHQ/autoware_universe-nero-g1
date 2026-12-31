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

#ifndef AUTOWARE__COSTMAP_GENERATOR__UTILS__FALSE_ECHOES_HPP_
#define AUTOWARE__COSTMAP_GENERATOR__UTILS__FALSE_ECHOES_HPP_

#include "autoware/costmap_generator/utils/ground_scan.hpp"

#include <deque>
#include <vector>

namespace autoware::costmap_generator
{
/// \brief takes out of the scans of one moment what is in the air and is nothing
/// \details Beside a shiny car a lidar reports weak dots in the empty air between the two; one of
/// them on the path stops a parking move for good (T-2181, 2026-12-31: 1 to 19 dots a scan, 0.6 m
/// from the top lidar, for as long as the vehicle stood there).
/// - A return is loose when it is weak and hardly any beam beside it comes back from there. A solid
/// thing that near fills the beams it stands in. Farther off, where few beams meet a thing, no
/// return is loose.
/// - All returns of one lidar within `link` of each other are one thing.
/// - A thing is nothing when all its returns are loose, no other lidar has a return near any of
/// them, and a lidar looks through it. Another lidar does when its beams go past there and come
/// back from farther away. Its own does when such beams, of this moment or of the last few, lie
/// close round every return of it, on all sides: where only one side is free it may be the edge of
/// something too black to be measured.
/// Whatever is not known (the strength of the returns, the place of a lidar, its beams) and more
/// loose returns than clear air ever has leave everything as it is: an obstacle.
/// \param[in,out] scans: of all lidars, measured at the same time
/// \param[in] before: the scans of the moments just before, the lidars in the same order; those
/// older than `memory` do not count
/// \return what was taken out, in the vehicle's frame
std::vector<LidarScan::Return> take_out_false_echoes(
  std::vector<LidarScan> & scans, const std::deque<std::vector<LidarScan>> & before = {});

/// \brief the numbers of it, measured on 2026-12-31. T-2181: all dots go, the car stays. 24 cuts of
/// other trips with dots beside the vehicle: 291 moments with one before, 48 after, 35 of them in a
/// cloud of dust. Four cuts with people, children too (240 moments): 8 lone specks go, none of them
/// within 0.35 m of anything else
struct FalseEchoes
{
  static constexpr int weak = 20;        // [of 255] the dots: 5 to 10; the door handle's: 3 to 16
  static constexpr double disc = 0.05;   // [m] radius of the disc round a return whose beams count
  static constexpr double share = 0.03;  // of these beams come back from there: of the dots 0.2 to
                                         // 2 %, of 99 in 100 weak returns of a thing 9 % and more
  static constexpr double link = 0.25;   // [m]
  static constexpr double beside = 0.2;  // [m] another lidar has a return this near: it sees it too
  static constexpr double through = 0.08;  // [m] so near its beams go past; the lidars lie up to
                                           // some cm apart
  static constexpr double close = 0.02;    // [m] so near its own lidar's beams go past, all round
  static constexpr double farther = 0.3;   // [m] behind it at least these beams come back
  static constexpr double memory = 0.55;   // [s] its own lidar's beams count so long: 6 moments
  static constexpr size_t most = 100;      // loose returns in a scan
};
}  // namespace autoware::costmap_generator

#endif  // AUTOWARE__COSTMAP_GENERATOR__UTILS__FALSE_ECHOES_HPP_
