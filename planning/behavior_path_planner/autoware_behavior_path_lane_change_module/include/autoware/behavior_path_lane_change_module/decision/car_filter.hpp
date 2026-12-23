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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__CAR_FILTER_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__CAR_FILTER_HPP_

#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
/// One car as the tracker reports it, in the frame of the lane change: `x` runs along the lane from
/// the ego base link to the car's centre, `lateral` from the centre line of the ego lane towards
/// the target lane.
struct ObservedCar
{
  std::string id;
  double x{0.0};
  double lateral{0.0};
  double speed{0.0};
  double length{0.0};
  double width{0.0};
};

/// The same car after the filter.
struct FilteredCar
{
  double x{0.0};
  double lateral{0.0};
  double speed{0.0};          ///< middle value of the last `speed_window`
  double acceleration{0.0};   ///< slope of the speed over `window`, 0 when it is small
  double speed_gain{0.0};     ///< speed now minus speed at the start of `window`
  double lateral_speed{0.0};  ///< 0 unless both halves of `window` agree that it moves sideways
  double length{0.0};
  double width{0.0};
  double known_for{0.0};  ///< seconds since the first row
  /// [m/s] along the road from its places alone, over `speed_window`: a tracker finds the direction
  /// of a new car only after some rows. Nothing before its places can say it.
  std::optional<double> place_speed{};
  bool in_target_lane{false};
};

/// Far away and only just found: its speed may still be wrong. No reason to take back a change.
[[nodiscard]] bool is_far_and_new(const FilteredCar & car);

struct CarFilterParameters
{
  double window{1.0};              // [s]
  double speed_window{0.5};        // [s]
  double min_span{0.5};            // [s] no acceleration from less than this
  double min_lateral_span{0.6};    // [s] no lateral speed from less than this
  double settling_time{0.5};       // [s] the tracker is still finding the speed of a new car
  double max_acceleration{2.0};    // [m/s2]
  double max_deceleration{4.0};    // [m/s2]
  double min_acceleration{0.5};    // [m/s2] smaller values are noise
  double enter_lane_overlap{0.3};  // [m] of its body in the target lane: it is in it
  double leave_lane_overlap{0.1};  // [m] less than this: it is out again
  double lost_track_time{1.0};     // [s] a track that drops out is kept this long
};

/// Turns the raw rows of the tracker into cars a rule can trust. One wild row changes nothing.
class CarFilter
{
public:
  explicit CarFilter(const CarFilterParameters & parameters = {}) : parameters_(parameters) {}

  void reset() { tracks_.clear(); }
  /// A car that is not among `cars` is kept for a while and moves on at its own speed, seen from an
  /// ego at `ego_speed`.
  void update(
    double time, double lane_width, const std::vector<ObservedCar> & cars, double ego_speed);
  void set_parameters(const CarFilterParameters & parameters) { parameters_ = parameters; }
  [[nodiscard]] std::map<std::string, FilteredCar> cars() const;
  [[nodiscard]] const FilteredCar * find(const std::string & id) const;
  /// was it among the cars of the last update?
  [[nodiscard]] bool is_seen(const std::string & id) const;

private:
  struct Row
  {
    double time;
    double speed;
    double lateral;
    double place;  // [m] along the road, wherever the ego has driven since
  };
  struct Track
  {
    std::deque<Row> rows;
    double first_seen{0.0};
    FilteredCar car;
  };

  void filter(Track & track, double time, double lane_width) const;

  CarFilterParameters parameters_;
  std::map<std::string, Track> tracks_;
  double updated_{0.0};    // [s] time of the last update
  double travelled_{0.0};  // [m] by the ego
};
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__CAR_FILTER_HPP_
