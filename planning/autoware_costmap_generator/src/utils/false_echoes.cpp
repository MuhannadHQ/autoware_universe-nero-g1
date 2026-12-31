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

#include "autoware/costmap_generator/utils/false_echoes.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <numeric>
#include <utility>
#include <vector>

namespace autoware::costmap_generator
{
namespace
{
using Return = LidarScan::Return;
using Numbers = FalseEchoes;

double square_distance(const Return & a, const Return & b)
{
  const double x = a.x - b.x;
  const double y = a.y - b.y;
  const double z = a.z - b.z;
  return x * x + y * y + z * z;
}

bool judged(const LidarScan & scan)
{
  return scan.lidar && scan.beam > 0.0 && scan.intensity.size() == scan.returns.size();
}

/// \brief the returns of a scan round its lidar, sorted into cubes as wide as the disc
class Near
{
public:
  Near(const LidarScan & scan, const double radius) : scan_(scan)
  {
    for (size_t n = 0; n < scan.returns.size(); ++n) {
      if (square_distance(scan.returns[n], *scan.lidar) < radius * radius) {
        sorted_.emplace_back(key(cube(scan.returns[n])), static_cast<uint32_t>(n));
      }
    }
    std::sort(sorted_.begin(), sorted_.end());
  }

  /// \brief do as many beams as a thing would send back come back from round this return?
  [[nodiscard]] bool full(const Return & r) const
  {
    const double d2 = square_distance(r, *scan_.lidar);
    // beams through the disc: its solid angle by that of a beam
    const double needed = Numbers::share * M_PI * Numbers::disc * Numbers::disc / (d2 * scan_.beam);
    int came = 0;
    const auto [i, j, k] = cube(r);
    for (int a = i - 1; a <= i + 1; ++a) {
      for (int b = j - 1; b <= j + 1; ++b) {
        // the three cubes above each other follow each other
        const auto from =
          std::lower_bound(sorted_.begin(), sorted_.end(), Entry{key({a, b, k - 1}), 0});
        const auto last = key({a, b, k + 1});
        for (auto e = from; e != sorted_.end() && e->first <= last; ++e) {
          if (
            square_distance(scan_.returns[e->second], r) <= Numbers::disc * Numbers::disc &&
            ++came >= needed) {
            return true;
          }
        }
      }
    }
    return false;
  }

  [[nodiscard]] auto begin() const { return sorted_.begin(); }
  [[nodiscard]] auto end() const { return sorted_.end(); }

private:
  using Entry = std::pair<uint64_t, uint32_t>;  // cube, number of the return
  using Cube = std::array<int, 3>;

  static Cube cube(const Return & r)
  {
    const auto of = [](const float v) { return static_cast<int>(std::floor(v / Numbers::disc)); };
    return {of(r.x), of(r.y), of(r.z)};
  }
  static uint64_t key(const Cube & c)
  {
    const auto bits = [](const int v) { return static_cast<uint64_t>(v + (1 << 20)); };
    return bits(c[0]) << 42U | bits(c[1]) << 21U | bits(c[2]);
  }

  const LidarScan & scan_;
  std::vector<Entry> sorted_;
};

/// \brief the things of a scan all of whose returns are loose, by the numbers of their returns
std::vector<std::vector<uint32_t>> loose_things(const LidarScan & scan)
{
  // from here on even a lone return is as much as a thing would send back
  const double reach =
    std::sqrt(Numbers::share * M_PI * Numbers::disc * Numbers::disc / scan.beam);
  const Near near(scan, reach + Numbers::link + Numbers::disc);

  std::vector<uint32_t> loose;
  for (const auto & entry : near) {
    const auto n = entry.second;
    if (scan.intensity[n] > Numbers::weak || near.full(scan.returns[n])) continue;
    loose.push_back(n);
    if (loose.size() > Numbers::most) return {};
  }

  std::vector<size_t> thing(loose.size());
  std::iota(thing.begin(), thing.end(), 0);
  std::vector<bool> solid(loose.size(), false);  // a return that is not loose belongs to it
  constexpr double link2 = Numbers::link * Numbers::link;
  for (size_t a = 0; a < loose.size(); ++a) {
    for (size_t b = 0; b < a; ++b) {
      if (thing[a] == thing[b]) continue;
      if (square_distance(scan.returns[loose[a]], scan.returns[loose[b]]) > link2) continue;
      std::replace(thing.begin(), thing.end(), size_t{thing[a]}, size_t{thing[b]});
    }
  }
  for (size_t a = 0; a < loose.size(); ++a) {
    if (solid[thing[a]]) continue;
    for (const auto & entry : near) {
      const auto & r = scan.returns[entry.second];
      if (square_distance(scan.returns[loose[a]], r) > link2) continue;
      if (std::find(loose.begin(), loose.end(), entry.second) != loose.end()) continue;
      solid[thing[a]] = true;
      break;
    }
  }

  std::vector<std::vector<uint32_t>> things(loose.size());
  for (size_t a = 0; a < loose.size(); ++a) {
    if (!solid[thing[a]]) things[thing[a]].push_back(loose[a]);
  }
  things.erase(
    std::remove_if(things.begin(), things.end(), [](const auto & t) { return t.empty(); }),
    things.end());
  return things;
}

/// \brief a place as a lidar sees it
struct Place
{
  Return at;  // from the lidar
  double distance;
};

double dot(const Return & a, const Return & b)
{
  return double{a.x} * b.x + double{a.y} * b.y + double{a.z} * b.z;
}

Return from_lidar(const LidarScan & scan, const Return & r)
{
  return {r.x - scan.lidar->x, r.y - scan.lidar->y, r.z - scan.lidar->z};
}

Place place(const LidarScan & scan, const Return & r)
{
  const auto at = from_lidar(scan, r);
  return {at, std::sqrt(dot(at, at))};
}

/// \brief does a beam that came back from r (at r2 = distance squared) go past a place this near?
bool goes_past(const Place & p, const Return & r, const double r2, const double near)
{
  const double along = dot(r, p.at);
  return along > 0.0 && p.distance * p.distance * r2 - along * along <= near * near * r2;
}

/// \brief a return in the frame the vehicle had in one scan, put into the one it had in another
Return moved(const Return & r, const LidarScan & now, const LidarScan & then)
{
  const double x = now.x + r.x * std::cos(now.yaw) - r.y * std::sin(now.yaw) - then.x;
  const double y = now.y + r.x * std::sin(now.yaw) + r.y * std::cos(now.yaw) - then.y;
  return {
    static_cast<float>(x * std::cos(then.yaw) + y * std::sin(then.yaw)),
    static_cast<float>(-x * std::sin(then.yaw) + y * std::cos(then.yaw)), r.z};
}

/// \brief the beams of one lidar that go past the returns of a thing, close round each of them
class CloseRound
{
public:
  CloseRound(const LidarScan & now, const std::vector<Return> & thing)
  : now_(now), thing_(thing), sides_(thing.size())
  {
  }

  /// \brief the beams of a scan of this lidar, of now or of a moment before
  void add(const LidarScan & scan)
  {
    struct Seen
    {
      Place place;
      std::array<float, 2> left;  // two directions across the line of sight
      std::array<float, 3> up;
    };
    std::vector<Seen> places;
    double reach = 0.0;
    for (const auto & r : thing_) {
      const auto p = place(scan, moved(r, now_, scan));
      const double flat = std::hypot(p.at.x, p.at.y);
      if (flat < 1e-3) return;
      const auto x = static_cast<float>(-p.at.y / flat);
      const auto y = static_cast<float>(p.at.x / flat);
      const auto z = static_cast<float>(p.at.z / p.distance);
      places.push_back({p, {x, y}, {-y * z, x * z, static_cast<float>(flat / p.distance)}});
      reach = std::max(reach, square_distance(p.at, places.front().place.at));
    }
    const auto & first = places.front().place;
    reach = std::sqrt(reach) + Numbers::close;
    const bool in_front = first.distance > reach;  // of the lidar, not round it
    for (const auto & measured : scan.returns) {
      const auto r = from_lidar(scan, measured);
      const double r2 = dot(r, r);
      if (in_front && !goes_past(first, r, r2, reach)) continue;
      for (size_t n = 0; n < places.size(); ++n) {
        const auto & [p, left, up] = places[n];
        if (!goes_past(p, r, r2, Numbers::close)) continue;
        if (std::sqrt(r2) < p.distance + Numbers::farther) continue;
        sides_[n].push_back(std::atan2(
          r.x * up[0] + r.y * up[1] + r.z * up[2], r.x * left[0] + r.y * left[1]));
      }
    }
  }

  /// \brief do they go past every return on all sides?
  [[nodiscard]] bool on_all_sides()
  {
    return std::all_of(sides_.begin(), sides_.end(), [](auto & sides) {
      if (sides.size() < 3) return false;
      std::sort(sides.begin(), sides.end());
      double gap = sides.front() + 2.0 * M_PI - sides.back();
      for (size_t n = 1; n < sides.size(); ++n) gap = std::max(gap, sides[n] - sides[n - 1]);
      return gap < M_PI;
    });
  }

private:
  const LidarScan & now_;
  const std::vector<Return> & thing_;
  std::vector<std::vector<double>> sides_;  // [rad] of each return, where beams go past it
};

enum class Sight { sees_it, not_known, through };

/// \brief what a lidar says about a thing of another one
Sight look(const LidarScan & scan, const std::vector<Return> & thing)
{
  struct Beams
  {
    Place place;
    bool go_past{false};
    bool end_there{false};
  };
  std::vector<Beams> places;
  for (const auto & r : thing) places.push_back({place(scan, r)});
  // only the beams that go past within reach of its first return can say anything
  const auto & first = places.front().place;
  double reach = 0.0;
  for (const auto & p : places) reach = std::max(reach, square_distance(p.place.at, first.at));
  reach = std::sqrt(reach) + Numbers::beside;
  const bool in_front = first.distance > reach;  // of the lidar, not round it

  for (const auto & measured : scan.returns) {
    const auto r = from_lidar(scan, measured);
    const double r2 = dot(r, r);
    if (in_front && !goes_past(first, r, r2, reach)) continue;
    for (auto & p : places) {
      if (square_distance(r, p.place.at) < Numbers::beside * Numbers::beside) return Sight::sees_it;
      if (!goes_past(p.place, r, r2, Numbers::through)) continue;
      p.go_past = true;
      if (std::sqrt(r2) < p.place.distance + Numbers::farther) p.end_there = true;
    }
  }
  const bool through = std::any_of(places.begin(), places.end(), [](const auto & p) {
    return p.go_past && !p.end_there;
  });
  return through ? Sight::through : Sight::not_known;
}
}  // namespace

std::vector<Return> take_out_false_echoes(
  std::vector<LidarScan> & scans, const std::deque<std::vector<LidarScan>> & before)
{
  std::vector<Return> taken_out;
  if (!std::all_of(scans.begin(), scans.end(), judged)) return taken_out;

  std::vector<std::vector<uint32_t>> nothing(scans.size());
  for (size_t own = 0; own < scans.size(); ++own) {
    for (const auto & numbers : loose_things(scans[own])) {
      std::vector<Return> thing;
      for (const auto n : numbers) thing.push_back(scans[own].returns[n]);
      bool seen = false;
      bool looked_through = false;
      for (size_t other = 0; other < scans.size() && !seen; ++other) {
        if (other == own) continue;
        const auto sight = look(scans[other], thing);
        seen = sight == Sight::sees_it;
        looked_through = looked_through || sight == Sight::through;
      }
      if (seen) continue;
      if (!looked_through) {
        CloseRound beams(scans[own], thing);
        beams.add(scans[own]);
        for (const auto & moment : before) {
          if (own >= moment.size() || !moment[own].lidar) continue;
          const double age = scans[own].stamp - moment[own].stamp;
          if (age > 0.0 && age < Numbers::memory) beams.add(moment[own]);
        }
        looked_through = beams.on_all_sides();
      }
      if (!looked_through) continue;
      nothing[own].insert(nothing[own].end(), numbers.begin(), numbers.end());
    }
  }

  for (size_t own = 0; own < scans.size(); ++own) {
    auto & scan = scans[own];
    std::sort(nothing[own].begin(), nothing[own].end(), std::greater<>());
    for (const auto n : nothing[own]) {
      taken_out.push_back(scan.returns[n]);
      scan.returns.erase(scan.returns.begin() + n);
      scan.intensity.erase(scan.intensity.begin() + n);
    }
  }
  return taken_out;
}
}  // namespace autoware::costmap_generator
