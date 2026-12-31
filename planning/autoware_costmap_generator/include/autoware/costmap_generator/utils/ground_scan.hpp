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

#ifndef AUTOWARE__COSTMAP_GENERATOR__UTILS__GROUND_SCAN_HPP_
#define AUTOWARE__COSTMAP_GENERATOR__UTILS__GROUND_SCAN_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace autoware::costmap_generator
{
/// \brief a rectangle of cells of 0.1 m, numbered from the origin of its frame: a cell keeps its
/// number when the window moves. Inside, the cell (i, j) has the index i * nj + j.
struct GroundWindow
{
  static constexpr double cell = 0.1;  // [m] what the numbers of GroundScan were measured with

  int i0{0};  // number of the first cell along x
  int j0{0};  // ... along y
  int ni{0};
  int nj{0};

  [[nodiscard]] int size() const { return ni * nj; }
  [[nodiscard]] int index(const int i, const int j) const { return i * nj + j; }
  [[nodiscard]] bool holds(const int i, const int j) const
  {
    return i >= 0 && i < ni && j >= 0 && j < nj;
  }
};

/// \brief one scan of one lidar
struct LidarScan
{
  struct Return
  {
    float x, y, z;  // [m] in the vehicle's frame
  };
  std::vector<Return> returns;
  std::vector<uint8_t> intensity;  // [of 255] of each return, empty = not known
  std::optional<Return> lidar;     // where it sits on the vehicle, none = not known
  double beam{0.0};                // [sr] solid angle of one of its beams, 0 = not known
  double stamp{0.0};  // [s] when they were measured
  double x{0.0};      // where the vehicle was then, in the frame of the window
  double y{0.0};
  double yaw{0.0};
};

/// \brief [m] in the vehicle's frame: the driver of the lidars takes out all returns in it, they
/// are the vehicle's own
struct SelfCropBox
{
  double min_x, max_x, min_y, max_y;
};

/// \brief what one scan of one lidar says about the ground
/// \details Heights are compared inside one scan only: there level ground lies within 1 to 2 cm,
/// between two lidars up to 10 cm apart.
/// - A patch is 0.3 x 0.3 m of level returns, its plane is laid through the patches it hangs
/// together with.
/// - A step is the first raised cell seen from a patch. Its height is that of the ground right
/// behind it, over the
///   plane of the patch drawn to it.
/// - The ground is seen within 0.2 m of a patch, but between two patches only where they belong to
/// the same surface.
///   Between two surfaces lies an edge whose place no beam has met: a hole, it is not known.
class GroundScan
{
public:
  static constexpr double min_step =
    0.105;  // [m] 0.12 (what the vehicle must not drive over) less the error of the
            // height at an edge, 0.015 for 9 of 10
  static constexpr double reach = 0.6;  // [m] between two patches: twice as far as a patch makes
                                        // ground seen, and half a patch and half a cell more
  static constexpr double seen_reach =
    0.2;  // [m] a reverse then goes over seen ground at 89 to 99 % of its cells

  /// \brief a level piece of 0.3 x 0.3 m round a cell
  struct Patch
  {
    int cell;           // index of its middle
    float height;       // [m] middle one of its returns
    bool plane{false};  // enough ground hangs together with it for a plane of its own
    bool ground{
      false};  // it has one, or it lies on the plane of a patch beside it, which it then shares
    bool foot{false};  // it stands before a step
    uint16_t silent{
      0};  // cells round it (bits, in the order of near()) nearer to another surface than to itself
    double slope_x{0.0};
    double slope_y{0.0};
  };

  struct Return
  {
    float height;  // [m]
    int cell;
  };

  /// \brief a cell with the edge of a step in it, and the patch on its low side
  struct Step
  {
    int cell;
    int foot;
    double height;  // [m]
  };

  /// \brief the two patches on both sides of a hole
  struct Sides
  {
    int first;
    int second;
    double height;  // [m] from the lower ground to the higher, in the middle between them
  };

  /// \param[in] box: a cell it cuts has lost returns and is not measured
  /// \param[in] maximum_height: [m] returns from there on, in the vehicle's frame, are left out
  GroundScan(const SelfCropBox & box, const double maximum_height)
  : box_(box), maximum_height_(maximum_height)
  {
  }

  void measure(const LidarScan & scan, const GroundWindow & window);

  /// \brief the patch round a cell, nullptr = none
  [[nodiscard]] const Patch * patch(const int cell) const
  {
    return patch_at_[cell] < 0 ? nullptr : &patches_[patch_at_[cell]];
  }
  [[nodiscard]] const std::vector<Step> & steps() const { return steps_; }
  [[nodiscard]] bool seen(const int cell) const { return seen_[cell] != 0 && hole_[cell] == 0; }
  [[nodiscard]] bool hole(const int cell) const { return hole_[cell] != 0; }
  [[nodiscard]] const std::vector<int> & holes() const { return hole_cells_; }
  /// \brief the cells within seen_reach of the ground, some of them can be holes
  [[nodiscard]] const std::vector<int> & cells_near_ground() const { return seen_cells_; }
  [[nodiscard]] const Sides & sides(const int cell) const { return sides_[cell]; }

  /// \brief the cells within seen_reach of a cell, that one too
  static const std::vector<std::pair<int, int>> & near();

private:
  void forget_last_scan(const GroundWindow & window);
  void sort_returns(const LidarScan & scan);
  void find_patches();
  void lay_planes();
  void find_raised_cells();
  void find_steps();
  void share_planes();
  void find_holes();
  /// \brief end of the returns of a cell the vehicle does not pass under, in heights_
  [[nodiscard]] int below_ceiling(const int cell) const;
  float height_behind(const int cell);

  /// \brief the lowest and the highest of something in blocks of 6 x 6 cells: is a patch worth a
  /// closer look?
  struct Blocks
  {
    static constexpr int size = 6;  // [cells] reach: a patch asks its own block and those round it
    int ni{0};
    int nj{0};
    std::vector<double> low, high;
    void clear(const GroundWindow & window);
    void add(const int i, const int j, const double lowest, const double highest);
    [[nodiscard]] std::pair<double, double> round(const int i, const int j) const;
  };

  /// \brief a bit for every cell
  struct Marks
  {
    int words{0};  // of a row
    std::vector<uint64_t> bits;
    void clear(const GroundWindow & window);
    void set(const int i, const int j) { bits[i * words + j / 64] |= uint64_t{1} << (j % 64); }
    /// \brief n cells of the row i from j on, those outside the window are 0
    [[nodiscard]] uint64_t row(const int i, const int j, const int n) const;
    /// \brief the marked cells in the order of their index
    void list(const GroundWindow & window, std::vector<int> & cells) const;
  };

  SelfCropBox box_;
  double maximum_height_;
  GroundWindow window_;

  std::vector<Return> returns_, spare_;  // from the lowest to the highest
  // Most cells hold nothing: what is kept for every cell is taken back cell by cell before the next
  // scan, and only the cells that hold something are gone through.
  Marks marks_;
  std::vector<int> cells_;  // that hold returns, by their index
  std::vector<int> count_,
    first_;                       // returns of a cell; where they begin in heights_, if it has any
  std::vector<float> heights_;    // [m] cell by cell, the lowest of a cell first
  std::vector<int> round_cells_;  // the same for the 3 x 3 cells round a cell, in round_heights_
  std::vector<int> round_count_, round_first_;
  std::vector<float> round_heights_;
  std::vector<int> next_;
  std::vector<float> level_;       // [m] height of the patch round a cell, NaN = none
  std::vector<int> patch_at_;      // -1 = none
  std::vector<Patch> patches_;     // in the order of their cells
  double lowest_patch_{0.0};       // [m]
  std::vector<int> raised_cells_;  // that may be raised over the street round them
  std::vector<float> share_;  // [m] height a quarter of their returns reach, NaN = no such cell
  std::vector<float> top_;    // [m] height a tenth of them reach
  std::vector<int> behind_cells_;
  std::vector<float> behind_;  // [m] middle height of the returns in the 0.3 x 0.3 m round these
  std::vector<uint8_t> has_behind_;
  Blocks street_, ground_;
  std::vector<Step> steps_;
  std::vector<int> seen_cells_, hole_cells_;
  std::vector<uint8_t> seen_, hole_;
  std::vector<Sides> sides_;

  struct Hit
  {
    int cell;
    double height;
    int patch;
    int offset;
  };
  std::vector<Hit> hits_;
  struct Surface
  {
    int patch;
    double height;  // [m] between it and the other one
  };
  std::vector<std::vector<Surface>>
    surfaces_;  // for every offset the patches that have another surface there
  std::vector<uint64_t> links_;
  std::vector<float> work_;
};
}  // namespace autoware::costmap_generator

#endif  // AUTOWARE__COSTMAP_GENERATOR__UTILS__GROUND_SCAN_HPP_
