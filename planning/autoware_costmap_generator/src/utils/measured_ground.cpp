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

#include "autoware/costmap_generator/utils/measured_ground.hpp"

#include <algorithm>
#include <bitset>
#include <cmath>
#include <future>
#include <limits>
#include <tuple>

namespace autoware::costmap_generator
{
namespace
{
constexpr uint8_t all_moments = (1U << MeasuredGround::moments) - 1U;

uint8_t next(const uint8_t was, const bool now)
{
  return static_cast<uint8_t>((was << 1U | static_cast<unsigned>(now)) & all_moments);
}
}  // namespace

bool MeasuredGround::often(const uint8_t moments_of_it)
{
  static const auto table = [] {
    std::array<uint8_t, 1U << moments> t{};
    for (size_t n = 0; n < t.size(); ++n) t[n] = std::bitset<moments>(n).count() >= needed ? 1 : 0;
    return t;
  }();
  return table[moments_of_it] != 0;
}

void MeasuredGround::move_to(const GroundWindow & window)
{
  if (
    window.i0 == window_.i0 && window.j0 == window_.j0 && window.ni == window_.ni &&
    window.nj == window_.nj) {
    return;
  }
  const int di = window.i0 - window_.i0;
  const int dj = window.j0 - window_.j0;
  const bool same_size = window.ni == window_.ni && window.nj == window_.nj;
  const auto move = [&](auto & cells) {
    using Cells = std::remove_reference_t<decltype(cells)>;
    // in place while only the position changes: it does in most cycles while the vehicle drives
    Cells other(same_size ? 0 : window.size());
    Cells & moved = same_size ? cells : other;
    const typename Cells::value_type empty{};
    for (int n = 0; n < window.ni; ++n) {
      const int i = di >= 0 ? n : window.ni - 1 - n;  // never over a row still to be moved
      const auto to = moved.begin() + i * window.nj;
      const int from_j = std::clamp(-dj, 0, window.nj);
      const int to_j = std::clamp(window_.nj - dj, from_j, window.nj);
      if (i + di < 0 || i + di >= window_.ni || from_j == to_j) {
        std::fill(to, to + window.nj, empty);
        continue;
      }
      const auto from = cells.begin() + ((i + di) * window_.nj + dj + from_j);
      if (di > 0 || (di == 0 && dj >= 0)) {
        std::copy(from, from + (to_j - from_j), to + from_j);
      } else {
        std::copy_backward(from, from + (to_j - from_j), to + to_j);
      }
      std::fill(to, to + from_j, empty);
      std::fill(to + to_j, to + window.nj, empty);
    }
    if (!same_size) cells.swap(other);
  };
  move(was_step_);
  move(was_level_);
  move(was_seen_);
  move(was_hole_);
  move(had_both_sides_);
  move(closed_);
  move(unknown_);
  move(foot_);
  move(sides_);
  window_ = window;
}

void MeasuredGround::forget()
{
  const auto window = window_;
  window_ = GroundWindow{};
  move_to(window);
}

void MeasuredGround::let_moments_go_by(const int n)
{
  if (n <= 0) return;
  for (auto * was : {&was_step_, &was_level_, &was_seen_, &was_hole_, &had_both_sides_}) {
    for (auto & w : *was) w = static_cast<uint8_t>(w << n & all_moments);
  }
}

void MeasuredGround::add(const std::vector<LidarScan> & scans, const double stamp)
{
  const double since = std::min(std::abs(stamp - last_) / period, 1.0 + moments);
  let_moments_go_by(static_cast<int>(std::lround(since)) - 1);
  last_ = stamp;

  step_now_.assign(window_.size(), 0);
  seen_now_.assign(window_.size(), 0);
  hole_now_.assign(window_.size(), 0);
  highest_step_.resize(window_.size());
  highest_hole_.resize(window_.size());
  while (scans_.size() < scans.size()) scans_.emplace_back(box_, maximum_height_);
  measured_ = scans.size();
  const int nj = window_.nj;
  const auto away = [&](const int from, const int to) {
    return std::array<int8_t, 2>{
      static_cast<int8_t>(to / nj - from / nj), static_cast<int8_t>(to % nj - from % nj)};
  };
  // each scan is measured on its own: side by side
  std::vector<std::future<void>> others;
  for (size_t s = 1; s < measured_; ++s) {
    others.push_back(
      std::async(std::launch::async, [&, s] { scans_[s].measure(scans[s], window_); }));
  }
  if (measured_ > 0) scans_[0].measure(scans[0], window_);
  for (auto & o : others) o.get();
  // Lidars that measure the same step or hole need not agree on where its two sides are. The one
  // that has it highest tells: its low ground lies lowest. So the order of the lidars says nothing.
  for (size_t s = 0; s < measured_; ++s) {
    const auto & scan = scans_[s];
    for (const auto & step : scan.steps()) {
      auto & highest = highest_step_[step.cell];
      if (
        step_now_[step.cell] != 0 &&
        std::tie(step.height, step.foot) <= std::tie(highest.height, highest.foot)) {
        continue;
      }
      step_now_[step.cell] = 1;
      highest = step;
      foot_[step.cell] = away(step.cell, step.foot);
    }
    for (const int k : scan.cells_near_ground()) {
      if (scan.seen(k)) seen_now_[k] = 1;
    }
    for (const int k : scan.holes()) {
      const auto & sides = scan.sides(k);
      auto & highest = highest_hole_[k];
      if (
        hole_now_[k] != 0 && std::tie(sides.height, sides.first, sides.second) <=
                               std::tie(highest.height, highest.first, highest.second)) {
        continue;
      }
      hole_now_[k] = 1;
      highest = sides;
      const auto to_a = away(k, sides.first);
      const auto to_b = away(k, sides.second);
      sides_[k] = {to_a[0], to_a[1], to_b[0], to_b[1]};
    }
  }

  for (int k = 0; k < window_.size(); ++k) {
    // most cells: nothing is known of them and nothing was measured there
    if (
      (step_now_[k] | seen_now_[k] | hole_now_[k] | was_step_[k] | was_seen_[k] | was_hole_[k] |
       closed_[k] | unknown_[k]) == 0) {
      continue;
    }
    was_step_[k] = next(was_step_[k], step_now_[k] != 0);
    if (often(was_step_[k])) {
      closed_[k] = 1;
      was_level_[k] = 0;
    }
    if (closed_[k] != 0) {
      was_level_[k] = next(was_level_[k], level_now(k));
      if (was_step_[k] == 0 && often(was_level_[k])) closed_[k] = 0;
    }

    // not known beats seen: a lidar that saw only the street says nothing against the one that saw
    // both
    const bool hole = hole_now_[k] != 0;
    was_seen_[k] = next(was_seen_[k], seen_now_[k] != 0 && !hole);
    was_hole_[k] = next(was_hole_[k], hole);
    had_both_sides_[k] = next(had_both_sides_[k], unknown_[k] != 0 && !hole && both_sides_now(k));
    if (often(was_hole_[k])) {
      unknown_[k] = 1;
      had_both_sides_[k] = 0;
    }
    if (was_hole_[k] == 0 && often(had_both_sides_[k])) unknown_[k] = 0;
  }
}

bool MeasuredGround::level_now(const int cell) const
{
  // does one scan measure the ground on both sides of a closed cell, and no step belongs to it?
  if (step_now_[cell] != 0) return false;
  constexpr double size = GroundWindow::cell;
  const int nj = window_.nj;
  const int i = cell / nj;
  const int j = cell % nj;
  const int di = foot_[cell][0];
  const int dj = foot_[cell][1];
  const double away = std::hypot(di, dj);
  for (size_t s = 0; s < measured_; ++s) {
    const auto & scan = scans_[s];
    // at the cell or behind it, seen from its low side
    double high = -std::numeric_limits<double>::infinity();
    for (const auto & [a, b] : GroundScan::near()) {
      if (a * di + b * dj > 0 || !window_.holds(i + a, j + b)) continue;
      const auto * p = scan.patch((i + a) * nj + j + b);
      if (p != nullptr && p->plane) high = std::max(high, static_cast<double>(p->height));
    }
    if (std::isinf(high)) continue;
    // on its low side, not nearer: level with it, or their step is another one by now
    bool low_side = false;
    bool level = true;
    for (const auto & [a, b] : GroundScan::near()) {
      const int u = di + a;
      const int v = dj + b;
      if (std::hypot(u, v) < away - 0.5 || !window_.holds(i + u, j + v)) continue;
      const auto * p = scan.patch((i + u) * nj + j + v);
      if (p == nullptr || !p->plane) continue;
      low_side = true;
      const double street = p->height - (p->slope_x * u + p->slope_y * v) * size;
      level = level && (p->foot || high - street < GroundScan::min_step);
    }
    if (low_side && level) return true;
  }
  return false;
}

bool MeasuredGround::both_sides_now(const int cell) const
{
  const int nj = window_.nj;
  const auto ground_at = [&](const GroundScan & scan, const int i, const int j) {
    return std::any_of(GroundScan::near().begin(), GroundScan::near().end(), [&](const auto & o) {
      if (!window_.holds(i + o.first, j + o.second)) return false;
      const auto * p = scan.patch((i + o.first) * nj + j + o.second);
      return p != nullptr && p->ground;
    });
  };
  const int i = cell / nj;
  const int j = cell % nj;
  const auto & to = sides_[cell];
  return std::any_of(scans_.begin(), scans_.begin() + measured_, [&](const GroundScan & scan) {
    return ground_at(scan, i + to[0], j + to[1]) && ground_at(scan, i + to[2], j + to[3]);
  });
}
}  // namespace autoware::costmap_generator
