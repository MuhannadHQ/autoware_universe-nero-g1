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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__CHANGE_LOG_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__CHANGE_LOG_HPP_

#include "autoware/behavior_path_lane_change_module/utils/decision_trace.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace autoware::behavior_path_planner::lane_change
{
/// A step of a lane change that somebody who reads the log, or the operator, has to know about.
enum class Step : std::uint8_t {
  wanted,        ///< it waits for its gap from here on
  approved,      ///< it runs
  stays,         ///< it waits at its place across the lanes
  finishes,      ///< it goes on after it stayed
  taken_back,    ///< it was approved and goes back
  withdrawn,     ///< it was not approved yet, and is not wanted any more
  missed,        ///< the last place where it could start is behind
  asks_route,    ///< it asks the mission planner for a new route
  made,          ///< the robot is in the target lane
  takeover,      ///< the operator drives; the change waits or runs on
  dropped,       ///< the planner manager took it out
  broken_input,  ///< it runs, and something it needs is not there
};
[[nodiscard]] const char * to_string(Step step);

/// "-" for a number that is not known, so that every line and message has the same fields.
[[nodiscard]] std::string to_text(double value, const char * format);

enum class LogLevel : std::uint8_t { info, warn, error };

struct LogLine
{
  LogLevel level{LogLevel::info};
  std::string text;
};

/// Where the robot is when something is told.
struct Moment
{
  double time{0.0};                      ///< [s] ROS time
  std::string direction;                 ///< "left" or "right"
  std::string attempt;                   ///< as in the decision trace
  double to_last_place{trace::unknown};  ///< [m] where the change can still start
  double across{trace::unknown};         ///< [m] from the centre of its lane toward the target lane
};

/// How many since the start of the node.
struct ChangeCounts
{
  std::size_t made{0};
  std::size_t taken_back{0};
  std::size_t withdrawn{0};
  std::size_t missed{0};
  std::size_t dropped{0};
  std::size_t takeovers{0};
  std::size_t broken_inputs{0};
  std::size_t without_reason{0};  ///< steps of any kind that did not say why: a fault in the code
};

/// The changes to one side at one moment, for monitoring.
struct ChangeHealth
{
  bool is_wanted{false};
  std::string state;    ///< in words
  double waiting{0.0};  ///< [s] for its gap, or at its place across the lanes
  std::optional<trace::Reason> waits_on;
  double to_last_place{trace::unknown};  ///< [m]
  ChangeCounts counts;
  [[nodiscard]] bool is_ok() const { return counts.without_reason == 0; }
};

/**
 * @brief Knows which step the lane change to one side is at, and says so once per step.
 *
 * It gives one line for every step that changes the state, counts them, and answers for the health
 * output. It only observes: no decision reads it. It holds no node, whoever tells it something logs
 * the line. One per direction, in ChangeMemory: a cancel ends the module instance, not the story.
 */
class ChangeLog
{
public:
  /// The line for this step; nothing when the change is at it already, so a step may be told in
  /// every cycle. A missed place and a takeover are told once by their caller: they may come again.
  std::optional<LogLine> tell(Step step, const trace::Reason & reason, const Moment & now);

  /// In every cycle of a running change: what is missing of its input, if anything is.
  std::optional<LogLine> check_input(
    const std::optional<trace::Reason> & missing, const Moment & now);

  /// In every cycle while a change waits or runs: the rule that decides. Gives no line.
  void observe(const trace::Reason & decides, const Moment & now);

  /// `time` [s]: a change that nobody has asked for since a while is not wanted any more.
  [[nodiscard]] ChangeHealth health(double time) const;

  /// The rule that decided in the last cycle.
  [[nodiscard]] const std::optional<trace::Reason> & decided_last() const { return decides_; }

private:
  enum class State : std::uint8_t { idle, waits, runs, stays, goes_back, missed, asks_route };
  [[nodiscard]] static const char * to_string(State state);
  [[nodiscard]] static bool is_waiting(State state);
  /// The state this step leads to; nothing when it says nothing new.
  [[nodiscard]] static std::optional<State> after(State state, Step step);
  [[nodiscard]] bool is_asked_for(double time) const;
  void count(Step step);
  [[nodiscard]] std::string text(Step step, const trace::Reason & reason, const Moment & now) const;

  State state_{State::idle};
  std::optional<double> since_;  // [s] in this state; nothing before the first step
  double waits_since_{0.0};      // [s] for this gap, also past the last place
  double last_time_{0.0};        // [s] of the last cycle of a change
  bool is_input_broken_{false};
  double to_last_place_{trace::unknown};
  std::optional<trace::Reason> decides_;
  ChangeCounts counts_;
};
}  // namespace autoware::behavior_path_planner::lane_change

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__CHANGE_LOG_HPP_
