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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__WAIT_PLAN_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__WAIT_PLAN_HPP_

#include "autoware/behavior_path_lane_change_module/decision/gap_decision.hpp"

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
/// How fast to roll while a change waits for its gap.
struct WaitPlanParameters
{
  double horizon{10.0};       // [s] gaps are looked for this far ahead
  double step{0.5};           // [s] of the look ahead
  double speed_step{0.5};     // [m/s] between the waiting speeds that are tried
  double acceleration{0.4};   // [m/s2] of the ego toward a waiting speed
  double brake{0.6};          // [m/s2] ... and to the stop at the last place
  double firmest_brake{1.0};  // [m/s2] the stop never asks for more
  double min_speed{0.6};      // [m/s] it keeps rolling at least this fast up to the last place
  double run_out_time{8.0};   // [s] slower than its lane only when less than this is left: the
                              // speed is the distance left over this time
  double another_gap{0.8};    // [s] another speed has to lose this much less time
  double pass_speed{3.0};     // [m/s] the road goes on: the last place is passed at least this fast
  double pass_brake{0.5};     // [m/s2] down to that speed
  double passer_time{8.0};  // [s] the road goes on: a gap that comes within this time is waited for
  double max_stand{10.0};   // [s] ... standing for at most this long
  double min_to_line{5.0};  // [m] no change path is on the line sooner
  double to_line_time{2.0};   // [s] the way to the line grows by this with the speed
  double lead_distance{3.0};  // [m] kept to a car ahead in the ego lane
};

struct WaitSituation
{
  double time{0.0};
  double ego_speed{0.0};
  double lane_width{3.0};
  double ego_lateral{0.0};     ///< [m] from the ego lane's centre, + towards the target lane
  double ego_half_width{0.6};  ///< [m]
  double to_line{7.0};         ///< [m] to drive until the body is on the line, when it goes now
  double to_last_place{0.0};   ///< [m] ahead: where it waits, `reserve` before the last place
  double reserve{0.0};         ///< [m] from there the change can still start
  double free_speed{0.0};      ///< [m/s] what the road ahead allows
  bool goes_on{false};         ///< the change may be missed: the map has another way
};

enum class Waiting {
  for_go,      ///< the gap is here: keep the speed
  for_gap,     ///< timed to go in behind the car that passes
  for_any,     ///< no gap in sight: slower step by step
  passing_on,  ///< no gap in sight and the road goes on
};

[[nodiscard]] const char * to_string(Waiting waiting);

struct WaitPlan
{
  Waiting waiting{Waiting::for_any};
  double speed{0.0};         ///< [m/s] to aim for
  bool stops{false};         ///< it must not roll past the last place
  double to_stop{0.0};       ///< [m] ahead: where it stops then
  double gap_in{0.0};        ///< [s] until the gap that is waited for
  std::string gap_behind{};  ///< the car that opens it
};

/// Looks ahead with the question that decides the change itself (judge_car): which waiting speed
/// brings the ego over the line with the least time lost against a drive at the free speed?
class WaitPlanner
{
public:
  explicit WaitPlanner(const WaitPlanParameters & parameters = {}) : parameters_(parameters) {}

  void set_parameters(const WaitPlanParameters & parameters) { parameters_ = parameters; }
  void reset();

  /// Once per planning cycle while a change waits.
  WaitPlan plan(
    const WaitSituation & situation, const std::map<std::string, FilteredCar> & cars,
    const GapDecisionParameters & gap);

  /// [m/s] the speed limit of the plan `distance` ahead of the ego
  [[nodiscard]] double speed_at(
    double distance, const WaitPlan & plan, const WaitSituation & situation) const;

private:
  struct Moment;  // one step of the look ahead: the cars, seen from where the ego is now
  struct Way;     // what one waiting speed leads to

  [[nodiscard]] std::vector<Moment> look_ahead(
    const WaitSituation & situation, const std::map<std::string, FilteredCar> & cars,
    const GapDecisionParameters & gap) const;
  [[nodiscard]] std::optional<Way> try_speed(
    double speed, const WaitSituation & situation, const std::vector<Moment> & moments,
    const GapDecisionParameters & gap) const;
  /// [m/s] the slowest waiting speed that makes sense with the road that is left
  [[nodiscard]] double slowest(
    const WaitSituation & situation, const std::map<std::string, FilteredCar> & cars,
    const GapDecisionParameters & gap) const;
  void note_stand(const WaitSituation & situation);

  WaitPlanParameters parameters_;
  std::optional<double> speed_;  // [m/s] of the last plan that was timed to a gap
  std::optional<double> last_time_;
  double stood_{0.0};          // [s] at the last place, in this wait
  bool waits_for_gap_{false};  // the road goes on, but it stops for a gap that is there or soon
};
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__WAIT_PLAN_HPP_
