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

#include "autoware/costmap_generator/utils/ground_scan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <tuple>
#include <utility>

namespace autoware::costmap_generator
{
namespace
{
constexpr double cell = GroundWindow::cell;
constexpr double cells_a_metre = 1.0 / cell;
constexpr double min_step = GroundScan::min_step;
constexpr double reach = GroundScan::reach;

constexpr int patch_returns = 5;  // 81 to 87 % of the ground has as many in 0.3 x 0.3 m of one scan
constexpr double patch_band =
  0.04;  // [m] holds the middle 80 % of them: twice the scatter of level ground
constexpr int plane_spacing = 3;  // [cells] patches side by side: they share no return
constexpr int plane_reach = 4;    // [patches] 1.2 m
constexpr float plane_link =
  0.06F;  // [m] from one patch to the next; half a step is no longer the same ground
constexpr int plane_spread = 4;  // [patches] 1.2 m = root(number) x spread: then a scatter of 2 cm
                                 // tilts the plane by 1 cm at most at 0.6 m
constexpr double min_raised = min_step / 2.0;  // [m] half way up a step is on it
constexpr int raised_returns = 3;  // the smallest number whose middle one is not a stray
constexpr double raised_share =
  0.25;  // of a cell's returns: a thing one cell wide fills half of some cell each way
constexpr double top_share =
  0.1;  // the upper 1.5 cm of a face of 12 cm hold an eighth of its returns
constexpr double passed_under = 1.30;  // [m] over the ground: the upper limit of the ground filter
constexpr int behind = 2;  // [cells] from the edge to the middle of the ground behind it

constexpr float none = std::numeric_limits<float>::quiet_NaN();
constexpr double infinite = std::numeric_limits<double>::infinity();
constexpr double rounding = 1e-9;  // [m] for what only saves work: never skip by rounding

using Offset = std::pair<int, int>;

int square(const Offset & o)
{
  return o.first * o.first + o.second * o.second;
}

std::vector<Offset> disc(const double radius)
{
  const int n = static_cast<int>(std::lround(radius / cell));
  std::vector<Offset> offsets;
  for (int i = -n; i <= n; ++i) {
    for (int j = -n; j <= n; ++j) {
      if (i * i + j * j <= n * n) offsets.emplace_back(i, j);
    }
  }
  return offsets;
}

// everything about two cells at most `reach` apart that does not depend on what was measured
struct Pairs
{
  std::vector<Offset> offsets;  // nearest first, the cell itself in front
  std::vector<int> number;  // of the offset at each place of the square round the disc, -1 = none
  std::vector<int> before;  // the offset one cell back on the straight line, -1 = none
  std::vector<Offset> window;                // middle of the ground right behind a step there
  std::vector<uint16_t> silent;              // cells near the one that are nearer to the other
  std::vector<int> opposite;                 // the offset seen from the other
  std::vector<std::vector<Offset>> between;  // cells at most seen_reach and one cell from both

  Pairs()
  {
    offsets = disc(reach);
    std::stable_sort(offsets.begin(), offsets.end(), [](const Offset & a, const Offset & b) {
      return square(a) < square(b);
    });
    const int n_reach = -std::min_element(offsets.begin(), offsets.end())->first;
    const int side = 2 * n_reach + 1;
    const auto at = [&](const int i, const int j) { return (i + n_reach) * side + j + n_reach; };
    number.assign(side * side, -1);
    for (size_t n = 0; n < offsets.size(); ++n) {
      number[at(offsets[n].first, offsets[n].second)] = static_cast<int>(n);
    }
    const auto whole = [](const double v) { return static_cast<int>(std::nearbyint(v)); };
    const auto around = disc(GroundScan::seen_reach + cell);
    const auto & near = GroundScan::near();
    for (const auto & o : offsets) {
      const auto [i, j] = o;
      const int d = std::max(std::abs(i), std::abs(j));
      const double length = std::max(1e-9, std::hypot(i, j));
      before.push_back(
        d == 0 ? -1
               : number[at(
                   whole(static_cast<double>(i * (d - 1)) / d),
                   whole(static_cast<double>(j * (d - 1)) / d))]);
      window.emplace_back(i + whole(behind * i / length), j + whole(behind * j / length));
      opposite.push_back(number[at(-i, -j)]);
      uint16_t bits = 0;
      for (size_t n = 0; n < near.size(); ++n) {
        if (square({near[n].first - i, near[n].second - j}) < square(o)) bits |= 1U << n;
      }
      silent.push_back(bits);
      between.emplace_back();
      for (const auto & a : around) {
        if (square({a.first - i, a.second - j}) <= square(around.front())) {
          between.back().push_back(a);
        }
      }
    }
  }
};

// by three times eleven bits of the number: it grows with the height once a negative one is turned
// over
void sort_by_height(
  std::vector<GroundScan::Return> & returns, std::vector<GroundScan::Return> & spare)
{
  constexpr int bits = 11;
  constexpr uint32_t mask = (1U << bits) - 1U;
  const auto key = [](const float height) {
    uint32_t k = 0;
    std::memcpy(&k, &height, sizeof(k));
    return (k >> 31U) != 0 ? ~k : k | 1U << 31U;
  };
  std::array<std::array<uint32_t, mask + 1>, 3> next{};
  for (const auto & r : returns) {
    for (int d = 0; d < 3; ++d) ++next[d][key(r.height) >> (d * bits) & mask];
  }
  spare.resize(returns.size());
  for (int d = 0; d < 3; ++d) {
    uint32_t from = 0;
    for (auto & n : next[d]) from += std::exchange(n, from);
    for (const auto & r : returns) spare[next[d][key(r.height) >> (d * bits) & mask]++] = r;
    returns.swap(spare);
  }
}

const Pairs & pairs()
{
  static const Pairs p;
  return p;
}
}  // namespace

const std::vector<std::pair<int, int>> & GroundScan::near()
{
  static const auto n = disc(seen_reach);
  return n;
}

void GroundScan::Blocks::clear(const GroundWindow & window)
{
  ni = window.ni / size + 1;
  nj = window.nj / size + 1;
  low.assign(ni * nj, infinite);
  high.assign(ni * nj, -infinite);
}

void GroundScan::Blocks::add(const int i, const int j, const double lowest, const double highest)
{
  const int b = i / size * nj + j / size;
  low[b] = std::min(low[b], lowest);
  high[b] = std::max(high[b], highest);
}

std::pair<double, double> GroundScan::Blocks::round(const int i, const int j) const
{
  std::pair<double, double> r{infinite, -infinite};
  for (int a = std::max(0, i / size - 1); a <= std::min(ni - 1, i / size + 1); ++a) {
    for (int b = std::max(0, j / size - 1); b <= std::min(nj - 1, j / size + 1); ++b) {
      r.first = std::min(r.first, low[a * nj + b]);
      r.second = std::max(r.second, high[a * nj + b]);
    }
  }
  return r;
}

void GroundScan::Marks::clear(const GroundWindow & window)
{
  words = window.nj / 64 + 1;
  bits.assign(static_cast<size_t>(words) * window.ni, 0);
}

uint64_t GroundScan::Marks::row(const int i, const int j, const int n) const
{
  const auto * w = &bits[static_cast<size_t>(i) * words];
  const uint64_t all = (uint64_t{1} << n) - 1U;
  if (j < 0) return w[0] << -j & all;
  const int k = j / 64;
  const int shift = j % 64;
  const uint64_t next = k + 1 < words && shift != 0 ? w[k + 1] << (64 - shift) : 0U;
  return (w[k] >> shift | next) & all;
}

void GroundScan::Marks::list(const GroundWindow & window, std::vector<int> & cells) const
{
  cells.clear();
  for (int i = 0; i < window.ni; ++i) {
    for (int w = 0; w < words; ++w) {
      for (uint64_t left = bits[i * words + w]; left != 0; left &= left - 1) {
        cells.push_back(window.index(i, 64 * w + __builtin_ctzll(left)));
      }
    }
  }
}

void GroundScan::forget_last_scan(const GroundWindow & window)
{
  if (window.ni == window_.ni && window.nj == window_.nj) {
    for (const int k : cells_) count_[k] = 0;
    for (const int k : round_cells_) round_count_[k] = 0;
    for (const auto & p : patches_) {
      level_[p.cell] = none;
      patch_at_[p.cell] = -1;
    }
    for (const int k : raised_cells_) share_[k] = none;
    for (const int k : behind_cells_) has_behind_[k] = 0;
    for (const int k : seen_cells_) seen_[k] = 0;
    for (const int k : hole_cells_) hole_[k] = 0;
  } else {
    const auto n = static_cast<size_t>(window.size());
    count_.assign(n, 0);
    round_count_.assign(n, 0);
    level_.assign(n, none);
    patch_at_.assign(n, -1);
    share_.assign(n, none);
    has_behind_.assign(n, 0);
    seen_.assign(n, 0);
    hole_.assign(n, 0);
    for (auto * v : {&first_, &round_first_, &next_}) v->resize(n);
    for (auto * v : {&top_, &behind_}) v->resize(n);
    sides_.resize(n);
  }
  window_ = window;
}

void GroundScan::measure(const LidarScan & scan, const GroundWindow & window)
{
  forget_last_scan(window);
  sort_returns(scan);
  find_patches();
  lay_planes();
  find_raised_cells();
  find_steps();
  share_planes();
  find_holes();
}

void GroundScan::sort_returns(const LidarScan & scan)
{
  const double c = std::cos(scan.yaw);
  const double s = std::sin(scan.yaw);
  // a cell is cut by the box when its square, seen from the box, reaches into it
  const double half = cell / 2.0 * (std::abs(c) + std::abs(s));
  const auto cut = [&](const int i, const int j) {
    const double x = (window_.i0 + i + 0.5) * cell - scan.x;
    const double y = (window_.j0 + j + 0.5) * cell - scan.y;
    const double u = c * x + s * y;
    const double v = -s * x + c * y;
    return u > box_.min_x - half && u < box_.max_x + half && v > box_.min_y - half &&
           v < box_.max_y + half;
  };
  const double far_x = std::max(std::abs(box_.min_x), std::abs(box_.max_x));
  const double far_y = std::max(std::abs(box_.min_y), std::abs(box_.max_y));
  const double cut_reach = std::hypot(far_x, far_y) + 2.0 * cell;

  returns_.clear();
  marks_.clear(window_);
  for (const auto & r : scan.returns) {
    if (!std::isfinite(r.x) || !std::isfinite(r.y) || !std::isfinite(r.z)) continue;
    if (r.z >= maximum_height_) continue;
    const double x = c * r.x - s * r.y + scan.x;
    const double y = s * r.x + c * r.y + scan.y;
    const int i = static_cast<int>(std::floor(x * cells_a_metre)) - window_.i0;
    const int j = static_cast<int>(std::floor(y * cells_a_metre)) - window_.j0;
    // the outermost cells have no window of returns round them
    if (i < 1 || i >= window_.ni - 1 || j < 1 || j >= window_.nj - 1) continue;
    if (std::abs(r.x) < cut_reach && std::abs(r.y) < cut_reach && cut(i, j)) continue;
    const int k = window_.index(i, j);
    returns_.push_back({r.z, k});
    if (count_[k]++ == 0) marks_.set(i, j);
  }
  marks_.list(window_, cells_);

  // Dealt out from the lowest to the highest, they lie sorted in every cell, and in the 3 x 3 cells
  // round every cell.
  sort_by_height(returns_, spare_);
  const auto begin_at = [this](
                          const std::vector<int> & cells, const std::vector<int> & count,
                          std::vector<int> & first, std::vector<float> & heights) {
    int n = 0;
    for (const int k : cells) {
      next_[k] = first[k] = n;
      n += count[k];
    }
    heights.resize(n);
  };
  begin_at(cells_, count_, first_, heights_);
  for (const auto & r : returns_) heights_[next_[r.cell]++] = r.height;

  const int nj = window_.nj;
  for (const int k : cells_) {
    for (const int middle : {k - nj, k, k + nj}) {
      for (int c = middle - 1; c <= middle + 1; ++c) {
        if (round_count_[c] == 0) marks_.set(c / nj, c % nj);
        round_count_[c] += count_[k];
      }
    }
  }
  marks_.list(window_, round_cells_);
  begin_at(round_cells_, round_count_, round_first_, round_heights_);
  for (const auto & r : returns_) {
    for (const int middle : {r.cell - nj, r.cell, r.cell + nj}) {
      for (int k = middle - 1; k <= middle + 1; ++k) round_heights_[next_[k]++] = r.height;
    }
  }
}

void GroundScan::find_patches()
{
  patches_.clear();
  lowest_patch_ = infinite;
  for (const int k : round_cells_) {
    const int n = round_count_[k];
    if (n < patch_returns) continue;
    const float * height = round_heights_.data() + round_first_[k];
    const double low = height[static_cast<int>(std::nearbyint(0.1 * (n - 1)))];
    const double high = height[static_cast<int>(std::nearbyint(0.9 * (n - 1)))];
    if (high - low > patch_band) continue;
    Patch p;
    p.cell = k;
    p.height = height[n / 2];
    level_[k] = p.height;
    patch_at_[k] = static_cast<int>(patches_.size());
    lowest_patch_ = std::min(lowest_patch_, static_cast<double>(p.height));
    patches_.push_back(p);
  }
}

void GroundScan::lay_planes()
{
  // The patches in steps of three cells form lattices of their own, three phases along y. A row of
  // a lattice is a row of bits: is there a link to the next patch along x, along y? Nine rows of
  // nine bits are all a plane can use.
  constexpr int across = 2 * plane_reach + 1;
  const int nj = window_.nj;
  const int words = (nj / plane_spacing + across + 63) / 64 + 1;
  const int margin = plane_reach * plane_spacing;
  const auto row = [&](const int i, const int phase, const int along_y) {
    return (((i + margin) * plane_spacing + phase) * 2 + along_y) * words;
  };
  links_.assign(row(window_.ni + margin, 0, 0), 0);
  const auto linked = [&](const int k, const int to) {
    return std::abs(level_[k] - level_[to]) < plane_link;  // NaN: no patch
  };
  for (const auto & p : patches_) {
    const int i = p.cell / nj;
    const int j = p.cell % nj;
    const int bit = j / plane_spacing + plane_reach;
    const uint64_t value = uint64_t{1} << (bit % 64);
    if (i + plane_spacing < window_.ni && linked(p.cell, p.cell + plane_spacing * nj)) {
      links_[row(i, j % plane_spacing, 0) + bit / 64] |= value;
    }
    if (j + plane_spacing < nj && linked(p.cell, p.cell + plane_spacing)) {
      links_[row(i, j % plane_spacing, 1) + bit / 64] |= value;
    }
  }

  struct Row
  {
    int n{0}, sum{0}, squares{0};
  };
  static const auto rows = [] {
    std::array<Row, 1U << across> t;
    for (unsigned r = 0; r < t.size(); ++r) {
      for (int b = 0; b < across; ++b) {
        if ((r >> b & 1U) == 0) continue;
        ++t[r].n;
        t[r].sum += b - plane_reach;
        t[r].squares += (b - plane_reach) * (b - plane_reach);
      }
    }
    return t;
  }();
  // The nine rows as one square of bits: the upper five and the lower five, the middle one is in
  // both.
  struct Square
  {
    uint64_t upper{0}, lower{0};
  };
  constexpr int middle =
    plane_reach * across;  // its place in the upper half; in the lower half it is the first
  constexpr uint64_t one_row = (uint64_t{1} << across) - 1U;
  static const auto inside = [] {
    Square t;
    for (int a = 0; a < across; ++a) {
      for (int b = 0; b < across; ++b) {
        const int u = a - plane_reach;
        const int v = b - plane_reach;
        if (u * u + v * v > plane_reach * plane_reach) continue;
        if (a <= plane_reach) t.upper |= uint64_t{1} << (a * across + b);
        if (a >= plane_reach) t.lower |= uint64_t{1} << (u * across + b);
      }
    }
    return t;
  }();

  for (auto & p : patches_) {
    const int i = p.cell / nj;
    const int j = p.cell % nj;
    const int word = j / plane_spacing / 64;
    const int shift = j / plane_spacing % 64;
    const uint64_t * bits = &links_[row(i - margin, j % plane_spacing, 0) + word];
    const int next_row = plane_spacing * plane_spacing * 2 * words;
    const auto cut = [&](const uint64_t * w) {
      return (shift == 0 ? w[0] : w[0] >> shift | w[1] << (64 - shift)) & one_row;
    };
    Square down;
    Square right;
    for (int a = 0; a < across; ++a, bits += next_row) {
      const uint64_t d = cut(bits);
      const uint64_t r = cut(bits + words);
      if (a <= plane_reach) {
        down.upper |= d << (a * across);
        right.upper |= r << (a * across);
      }
      if (a >= plane_reach) {
        down.lower |= d << ((a - plane_reach) * across);
        right.lower |= r << ((a - plane_reach) * across);
      }
    }
    // all patches that hang together with this one: along every link, until none leads out of them
    // (from the end of one row a bit slips to the begin of the next: that is outside the circle)
    const auto spread = [](uint64_t f, const uint64_t d, const uint64_t r, const uint64_t in) {
      for (uint64_t last = 0; f != last;) {
        last = f;
        f |= ((f & r) << 1 | (f >> 1 & r) | (f & d) << across | (f >> across & d)) & in;
      }
      return f;
    };
    Square found;
    found.upper = uint64_t{1} << (middle + plane_reach);
    for (uint64_t last = 0; found.upper != last;) {
      found.upper = last = spread(found.upper, down.upper, right.upper, inside.upper);
      found.lower =
        spread(found.lower | found.upper >> middle, down.lower, right.lower, inside.lower);
      found.upper |= (found.lower & one_row) << middle;
    }
    const auto found_in = [&](const int a) {
      return static_cast<unsigned>(
        (a <= plane_reach ? found.upper >> (a * across)
                          : found.lower >> ((a - plane_reach) * across)) &
        one_row);
    };

    int n = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
    double sz = 0.0, sxz = 0.0, syz = 0.0;
    for (int a = 0; a < across; ++a) {
      const unsigned found_here = found_in(a);
      if (found_here == 0) continue;
      const int u = a - plane_reach;
      const auto & r = rows[found_here];
      n += r.n;
      sx += u * r.n;
      sy += r.sum;
      sxx += u * u * r.n;
      syy += r.squares;
      sxy += u * r.sum;
      const float * level = &level_[p.cell + u * plane_spacing * nj];
      double z = 0.0;
      for (unsigned left = found_here; left != 0; left &= left - 1) {
        const int v = __builtin_ctz(left) - plane_reach;
        const double h = level[v * plane_spacing];
        z += h;
        syz += v * h;
      }
      sz += z;
      sxz += u * z;
    }
    // Their scatter in the direction in which it is smallest: n x the smaller eigenvalue is at
    // least plane_spread squared. In whole numbers: on a lattice the limit is hit exactly.
    const int64_t xx = int64_t{n} * sxx - int64_t{sx} * sx;
    const int64_t yy = int64_t{n} * syy - int64_t{sy} * sy;
    const int64_t xy = int64_t{n} * sxy - int64_t{sx} * sy;
    const int64_t limit = int64_t{n} * plane_spread * plane_spread;
    if (xx < limit || yy < limit || (xx - limit) * (yy - limit) < xy * xy) continue;
    const double xz = n * sxz - sx * sz;
    const double yz = n * syz - sy * sz;
    const double d = static_cast<double>(xx * yy - xy * xy) * plane_spacing * cell;
    p.plane = p.ground = true;
    p.slope_x = (xz * static_cast<double>(yy) - yz * static_cast<double>(xy)) / d;
    p.slope_y = (yz * static_cast<double>(xx) - xz * static_cast<double>(xy)) / d;
  }
}

int GroundScan::below_ceiling(const int k) const
{
  const int end = first_[k] + count_[k];
  if (heights_[end - 1] <= lowest_patch_ + passed_under) return end;
  // over the lowest ground beside it
  const int i = k / window_.nj;
  const int j = k % window_.nj;
  double lowest = infinite;
  for (const auto & [a, b] : pairs().offsets) {
    if (!window_.holds(i + a, j + b)) continue;
    const float h = level_[(i + a) * window_.nj + j + b];
    if (h < lowest) lowest = h;
  }
  const auto from = heights_.begin();
  return static_cast<int>(
    std::upper_bound(from + first_[k], from + end, lowest + passed_under) - from);
}

void GroundScan::find_raised_cells()
{
  raised_cells_.clear();
  street_.clear(window_);
  const int nj = window_.nj;
  for (const auto & p : patches_) {
    if (!p.plane) continue;
    const double bend = reach * std::hypot(p.slope_x, p.slope_y);
    street_.add(p.cell / nj, p.cell % nj, p.height - bend, p.height + bend);
  }
  marks_.clear(window_);
  for (const int k : cells_) {
    if (count_[k] < raised_returns) continue;
    const int i = k / nj;
    const int j = k % nj;
    if (heights_[first_[k] + count_[k] - 1] - street_.round(i, j).first < min_raised - rounding) {
      continue;
    }
    const int n = below_ceiling(k) - first_[k];
    if (n < raised_returns) continue;
    const auto reached_by = [&](const double share) {
      const int m = std::max(raised_returns, static_cast<int>(std::ceil(share * n - 1e-9)));
      return heights_[first_[k] + n - m];
    };
    share_[k] = reached_by(raised_share);
    top_[k] = reached_by(top_share);
    raised_cells_.push_back(k);
    marks_.set(i, j);
  }
}

float GroundScan::height_behind(const int k)
{
  if (has_behind_[k] != 0) return behind_[k];
  has_behind_[k] = 1;
  behind_cells_.push_back(k);
  behind_[k] = none;
  const int nj = window_.nj;
  const int i = k / nj;
  const int j = k % nj;
  const int all = round_count_[k];
  if (all < raised_returns) return none;
  const int from = round_first_[k];
  if (round_heights_[from + all - 1] <= lowest_patch_ + passed_under) {
    return behind_[k] = round_heights_[from + all / 2];
  }
  work_.clear();
  for (int a = std::max(0, i - 1); a <= std::min(window_.ni - 1, i + 1); ++a) {
    for (int b = std::max(0, j - 1); b <= std::min(nj - 1, j + 1); ++b) {
      const int c = a * nj + b;
      if (count_[c] == 0) continue;
      work_.insert(work_.end(), heights_.begin() + first_[c], heights_.begin() + below_ceiling(c));
    }
  }
  if (static_cast<int>(work_.size()) < raised_returns) return none;
  const auto middle = work_.begin() + static_cast<int>(work_.size()) / 2;
  std::nth_element(work_.begin(), middle, work_.end());
  return behind_[k] = *middle;
}

void GroundScan::find_steps()
{
  steps_.clear();
  hits_.clear();
  behind_cells_.clear();
  const auto & to = pairs();
  const int nj = window_.nj;
  constexpr int n_reach = Blocks::size;
  constexpr int side = 2 * n_reach + 1;
  std::vector<uint8_t> raised(to.offsets.size());
  std::vector<int> found;
  for (size_t f = 0; f < patches_.size(); ++f) {
    auto & p = patches_[f];
    if (!p.plane) continue;
    const int i = p.cell / nj;
    const int j = p.cell % nj;
    found.clear();
    for (int a = std::max(0, i - n_reach); a <= std::min(window_.ni - 1, i + n_reach); ++a) {
      for (auto left = marks_.row(a, j - n_reach, side); left != 0; left &= left - 1) {
        const int u = a - i;
        const int v = __builtin_ctzll(left) - n_reach;
        const int o = to.number[(u + n_reach) * side + v + n_reach];
        if (o < 0) continue;  // in a corner, out of reach
        const double street = p.height + p.slope_x * u * cell + p.slope_y * v * cell;
        if (!(share_[p.cell + u * nj + v] - street >= min_raised)) continue;
        raised[o] = 1;
        found.push_back(o);
      }
    }
    for (const int o : found) {
      // is it the first one on the line from the patch?
      int before = to.before[o];
      while (before >= 0 && raised[before] == 0) before = to.before[before];
      if (before >= 0) continue;
      const auto [a, b] = to.offsets[o];
      const int k = p.cell + a * nj + b;
      const double street = p.height + p.slope_x * a * cell + p.slope_y * b * cell;
      double height = top_[k];
      const auto [u, v] = to.window[o];
      if (window_.holds(i + u, j + v)) {
        const double h = height_behind((i + u) * nj + j + v);
        if (height - h <= patch_band) height = h;  // NaN: nothing measured there
      }
      height -= street;
      hits_.push_back({k, height, static_cast<int>(f), o});
      p.foot = p.foot || height >= min_step;
    }
    for (const int o : found) raised[o] = 0;
  }

  // all patches that see the same edge answer, the middle one counts
  std::sort(hits_.begin(), hits_.end(), [](const Hit & a, const Hit & b) {
    return std::tie(a.cell, a.height, a.patch, a.offset) <
           std::tie(b.cell, b.height, b.patch, b.offset);
  });
  for (size_t from = 0, end = 0; from < hits_.size(); from = end) {
    while (end < hits_.size() && hits_[end].cell == hits_[from].cell) ++end;
    if (hits_[from + (end - from) / 2].height < min_step) continue;
    const auto nearest = std::min_element(
      hits_.begin() + from, hits_.begin() + end, [&](const Hit & a, const Hit & b) {
        return square(to.offsets[a.offset]) < square(to.offsets[b.offset]);
      });
    steps_.push_back(
      {nearest->cell, patches_[nearest->patch].cell, hits_[from + (end - from) / 2].height});
  }
}

void GroundScan::share_planes()
{
  // where the rows of a lidar lie too far apart for a plane: on the plane of the nearest patch
  // beside it?
  const auto & to = pairs();
  const int nj = window_.nj;
  for (auto & p : patches_) {
    if (p.plane) continue;
    const int i = p.cell / nj;
    const int j = p.cell % nj;
    const auto [low, high] = street_.round(i, j);
    if (p.height - high > min_step + rounding || low - p.height > min_step + rounding) continue;
    for (size_t o = 1; o < to.offsets.size(); ++o) {
      const auto [a, b] = to.offsets[o];
      if (!window_.holds(i + a, j + b)) continue;
      const auto * q = patch((i + a) * nj + j + b);
      if (q == nullptr || !q->plane) continue;
      const double there = q->height - (q->slope_x * a + q->slope_y * b) * cell;
      if (std::abs(p.height - there) >= min_step) continue;
      p.ground = true;
      p.slope_x = q->slope_x;
      p.slope_y = q->slope_y;
      break;
    }
  }
}

void GroundScan::find_holes()
{
  const auto & to = pairs();
  const int nj = window_.nj;
  const auto bend = [](const Patch & p) { return reach / 2.0 * std::hypot(p.slope_x, p.slope_y); };
  ground_.clear(window_);
  for (const auto & p : patches_) {
    if (p.ground) {
      ground_.add(p.cell / nj, p.cell % nj, p.height - bend(p), p.height + bend(p));
    }
  }

  // two patches whose planes, drawn to the middle between them, lie a step apart: two surfaces
  surfaces_.resize(to.offsets.size());
  for (auto & s : surfaces_) s.clear();
  for (size_t f = 0; f < patches_.size(); ++f) {
    auto & p = patches_[f];
    if (!p.ground) continue;
    const int i = p.cell / nj;
    const int j = p.cell % nj;
    const auto [low, high] = ground_.round(i, j);
    if (
      high - (p.height - bend(p)) < min_step - rounding &&
      p.height + bend(p) - low < min_step - rounding) {
      continue;
    }
    for (size_t o = 1; o < to.offsets.size(); ++o) {
      if (to.offsets[o] < Offset{0, 0}) continue;  // every two patches once
      const auto [a, b] = to.offsets[o];
      if (!window_.holds(i + a, j + b)) continue;
      const int k = (i + a) * nj + j + b;
      if (patch_at_[k] < 0) continue;
      auto & q = patches_[patch_at_[k]];
      if (!q.ground) continue;
      const double here = p.height + (p.slope_x * a + p.slope_y * b) * cell / 2.0;
      const double there = q.height - (q.slope_x * a + q.slope_y * b) * cell / 2.0;
      const double height = std::abs(there - here);
      if (height < min_step) continue;
      p.silent |= to.silent[o];
      q.silent |= to.silent[to.opposite[o]];
      surfaces_[o].push_back({static_cast<int>(f), height});
    }
  }

  seen_cells_.clear();
  hole_cells_.clear();
  const auto set_hole = [&](const int k, const Sides & sides) {
    if (hole_[k] == 0) hole_cells_.push_back(k);
    hole_[k] = 1;
    sides_[k] = sides;
  };
  // what lies near both
  for (size_t o = 0; o < surfaces_.size(); ++o) {
    const auto [a, b] = to.offsets[o];
    for (const auto & [u, v] : to.between[o]) {
      for (const auto & s : surfaces_[o]) {
        const int k = patches_[s.patch].cell;
        if (!window_.holds(k / nj + u, k % nj + v)) continue;
        set_hole(k + u * nj + v, {k, k + a * nj + b, s.height});
      }
    }
  }
  for (const auto & p : patches_) {
    if (!p.ground) continue;
    for (size_t n = 0; n < near().size(); ++n) {
      const auto [u, v] = near()[n];
      if ((p.silent >> n & 1U) != 0 || !window_.holds(p.cell / nj + u, p.cell % nj + v)) continue;
      const int k = p.cell + u * nj + v;
      if (seen_[k] == 0) seen_cells_.push_back(k);
      seen_[k] = 1;
    }
  }
  // and what only one of the two would have made seen, from the far side of the hole
  for (size_t o = 0; o < surfaces_.size(); ++o) {
    if (surfaces_[o].empty()) continue;
    const auto [a, b] = to.offsets[o];
    for (size_t n = 0; n < near().size(); ++n) {
      const auto [u, v] = near()[n];
      for (const bool other : {false, true}) {
        if (((other ? to.silent[to.opposite[o]] : to.silent[o]) >> n & 1U) == 0) continue;
        for (const auto & s : surfaces_[o]) {
          const int k = patches_[s.patch].cell;
          const int l = k + a * nj + b;
          const int from = other ? l : k;
          if (!window_.holds(from / nj + u, from % nj + v)) continue;
          const int c = from + u * nj + v;
          if (seen_[c] == 0 && hole_[c] == 0) set_hole(c, {k, l, s.height});
        }
      }
    }
  }
}
}  // namespace autoware::costmap_generator
