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
#include "autoware/behavior_path_lane_change_module/decision/car_filter.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

namespace autoware::behavior_path_planner::lane_change::decision
{
namespace
{
constexpr double time_tolerance = 1e-3;

/// least squares slope of value(row) over time
template <class Iterator, class Value>
double slope(const Iterator begin, const Iterator end, const Value & value)
{
  const auto n = static_cast<double>(std::distance(begin, end));
  if (n < 2.0) return 0.0;
  double mean_time = 0.0;
  double mean_value = 0.0;
  for (auto row = begin; row != end; ++row) {
    mean_time += row->time / n;
    mean_value += value(*row) / n;
  }
  double covariance = 0.0;
  double variance = 0.0;
  for (auto row = begin; row != end; ++row) {
    const double dt = row->time - mean_time;
    covariance += dt * (value(*row) - mean_value);
    variance += dt * dt;
  }
  return variance > 1e-6 ? covariance / variance : 0.0;
}

double middle(std::vector<double> values)
{
  const auto half = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), half, values.end());
  return *half;
}
}  // namespace

bool is_far_and_new(const FilteredCar & car)
{
  constexpr double far_away = 10.0;       // [m]
  constexpr double min_known_time = 0.3;  // [s]
  return std::abs(car.x) > far_away && car.known_for < min_known_time - time_tolerance;
}

void CarFilter::update(
  const double time, const double lane_width, const std::vector<ObservedCar> & cars,
  const double ego_speed)
{
  // the clock went back: what is known belongs to another run
  if (time < updated_) tracks_.clear();
  const double step = time - updated_;
  updated_ = time;
  if (!tracks_.empty()) travelled_ += ego_speed * step;
  for (const auto & seen : cars) {
    const auto [entry, is_new] = tracks_.try_emplace(seen.id);
    auto & track = entry->second;
    if (is_new) track.first_seen = time;
    if (!track.rows.empty() && time == track.rows.back().time) track.rows.pop_back();
    track.rows.push_back({time, seen.speed, seen.lateral, travelled_ + seen.x});
    while (time - track.rows.front().time > parameters_.window + time_tolerance) {
      track.rows.pop_front();
    }
    track.car.x = seen.x;
    track.car.lateral = seen.lateral;
    track.car.length = seen.length;
    track.car.width = seen.width;
    filter(track, time, lane_width);
  }
  for (auto entry = tracks_.begin(); entry != tracks_.end();) {
    auto & track = entry->second;
    const double unseen_for = time - track.rows.back().time;
    if (unseen_for > 0.0) track.car.x += (track.car.speed - ego_speed) * step;
    const bool is_lost = unseen_for > parameters_.lost_track_time + time_tolerance;
    entry = is_lost ? tracks_.erase(entry) : std::next(entry);
  }
}

void CarFilter::filter(Track & track, const double time, const double lane_width) const
{
  const auto & p = parameters_;
  const auto & rows = track.rows;
  auto & car = track.car;
  // The reported speed of a new track runs up from nowhere: that is not a car that speeds up.
  const auto settled = std::find_if(rows.begin(), rows.end(), [&](const Row & row) {
    return row.time - track.first_seen >= p.settling_time - time_tolerance;
  });
  const double start = settled == rows.end() ? time : settled->time;
  const double span = time - rows.front().time;
  const auto speed_of = [](const Row & row) { return row.speed; };
  const auto lateral_of = [](const Row & row) { return row.lateral; };

  std::vector<double> newest;
  std::vector<double> oldest;
  for (const auto & row : rows) {
    if (time - row.time < p.speed_window - time_tolerance) newest.push_back(row.speed);
    const double since_start = row.time - start;
    if (since_start >= 0.0 && since_start < p.speed_window - time_tolerance) {
      oldest.push_back(row.speed);
    }
  }
  car.speed = middle(std::move(newest));

  constexpr double min_place_span = 0.2;  // [s] less says nothing about the way it drives
  const auto recent = std::find_if(rows.begin(), rows.end(), [&](const Row & row) {
    return time - row.time < p.speed_window - time_tolerance;
  });
  car.place_speed.reset();
  if (time - recent->time >= min_place_span - time_tolerance) {
    car.place_speed = slope(recent, rows.end(), [](const Row & row) { return row.place; });
  }

  const bool is_known = settled != rows.end() && time - start >= p.min_span - time_tolerance;
  car.speed_gain = is_known ? car.speed - middle(std::move(oldest)) : 0.0;
  const double acceleration = is_known ? slope(settled, rows.end(), speed_of) : 0.0;
  car.acceleration = std::abs(acceleration) < p.min_acceleration
                       ? 0.0
                       : std::clamp(acceleration, -p.max_deceleration, p.max_acceleration);

  car.lateral_speed = 0.0;
  if (span >= p.min_lateral_span - time_tolerance) {
    const auto half = rows.begin() + static_cast<std::ptrdiff_t>(rows.size() / 2);
    const double first = slope(rows.begin(), std::next(half), lateral_of);
    const double second = slope(half, rows.end(), lateral_of);
    if (first * second > 0.0) {
      const double whole = slope(rows.begin(), rows.end(), lateral_of);
      car.lateral_speed =
        std::copysign(std::min({std::abs(first), std::abs(second), std::abs(whole)}), first);
    }
  }

  car.known_for = time - track.first_seen;
  const double overlap = std::min(car.lateral + car.width / 2.0, 1.5 * lane_width) -
                         std::max(car.lateral - car.width / 2.0, 0.5 * lane_width);
  car.in_target_lane = overlap > (car.in_target_lane ? p.leave_lane_overlap : p.enter_lane_overlap);
}

const FilteredCar * CarFilter::find(const std::string & id) const
{
  const auto found = tracks_.find(id);
  return found == tracks_.end() ? nullptr : &found->second.car;
}

bool CarFilter::is_seen(const std::string & id) const
{
  const auto found = tracks_.find(id);
  return found != tracks_.end() && found->second.rows.back().time == updated_;
}

std::map<std::string, FilteredCar> CarFilter::cars() const
{
  std::map<std::string, FilteredCar> result;
  for (const auto & [id, track] : tracks_) {
    result.emplace(id, track.car);
  }
  return result;
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
