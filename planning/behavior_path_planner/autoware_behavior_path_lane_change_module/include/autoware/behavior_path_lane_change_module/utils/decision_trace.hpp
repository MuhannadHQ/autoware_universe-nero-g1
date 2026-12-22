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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__DECISION_TRACE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__DECISION_TRACE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace autoware::behavior_path_planner::lane_change
{
/**
 * @brief What the lane change module decided in one planning cycle, and with which numbers.
 *
 * One record per cycle while a lane change waits, runs or is taken back; nothing is recorded and
 * nothing is published while no change is wanted. The record only observes: no decision reads it.
 * It holds plain numbers and short strings, so it can be filled and turned into text in a unit test
 * without a node, and its cost is a few microseconds per cycle.
 *
 * Published as one line of JSON on ~/debug/lane_change/decision_trace
 * (autoware_internal_debug_msgs/StringStamped). The ROS parameter lane_change.decision_trace.enable
 * (default true) switches the topic; the record itself is always made, the log lines and the health
 * output (utils/change_log.hpp) take their reasons from it. tools/lc_report.py (vehicle-enhancement
 * kit) turns a bag of them into one row per attempt. Unknown numbers are left out of the JSON.
 */
namespace trace
{
using ObjectId = std::array<std::uint8_t, 16>;

constexpr double unknown = 1.0e9;
[[nodiscard]] bool is_known(double value);

/// Where the object is, seen from the change.
enum class Relation : std::uint8_t {
  unclassified = 0,
  target_behind,  ///< in the target lane, its front behind the robot's rear
  target_beside,  ///< in the target lane, overlapping the robot along the lane
  target_ahead,   ///< in the target lane, its rear ahead of the robot's front
  own_behind,     ///< in the robot's own lane, behind (its follower)
  own_ahead,      ///< in the robot's own lane, ahead
  other_lane      ///< neither lane: beyond the target lane, a side street, the other direction
};
std::string_view to_string(Relation relation);

struct Object
{
  ObjectId id{};
  Relation relation{Relation::unclassified};
  double gap{unknown};  ///< [m] bumper to bumper along the lane now; + ahead, - behind, 0 beside
  double lateral{unknown};    ///< [m] its centre from the robot's, across the robot's heading; +
                              ///< toward the target lane
  double speed{unknown};      ///< [m/s]
  double rel_speed{unknown};  ///< [m/s] its speed - the robot's
  double accel{unknown};      ///< [m/s2] as the checks use it
  bool checked{false};        ///< a collision check judged it this cycle
  bool safe{true};            ///< that check's verdict
  double pred_gap{unknown};   ///< [m] bumper to bumper at the predicted step that decided
  double need{unknown};       ///< [m] what the check asked for at that step
  std::string rule;           ///< the check or the rule that let it out / failed it
};

/// Something that holds, ends or changes a lane change in this cycle.
struct Event
{
  std::string what;       ///< "hold", "cancel", "abort", "lean", ...
  std::string why;        ///< the check or rule, as named in the code
  std::string object;     ///< first 8 hex digits of the object that caused it, if one did
  double value{unknown};  ///< the number that was compared
  double limit{unknown};  ///< what it was compared to
};

/// Why a change ends or goes back. There is no reason without a rule.
struct Reason
{
  std::string rule;       ///< in words, or the name of the check
  std::string object;     ///< who it is about, if it is about somebody
  double value{unknown};  ///< the number that was compared
  double limit{unknown};  ///< what it was compared to

  explicit Reason(
    const std::string_view rule, const std::string_view object = {}, const double value = unknown,
    const double limit = unknown)
  : rule(rule), object(object), value(value), limit(limit)
  {
  }
};

/// On the way to the last place of one change: the seconds in which each reason held it.
class Approach
{
public:
  /// Once per cycle while the change waits. `place` is the lane it has to leave.
  void held(double time, std::int64_t place, std::string_view why);
  void reset() { *this = Approach(); }
  /// "a car is beside 14.0 s, the view back is too short 6.2 s", the longest first
  [[nodiscard]] std::string text() const;
  [[nodiscard]] double seconds() const;
  /// The change was not made at this place. True once per place.
  [[nodiscard]] bool is_missed_now();

private:
  std::int64_t place_{0};
  std::map<std::string, double> seconds_;
  std::optional<double> last_time_;
  bool is_told_{false};
};

struct Lean
{
  double now{unknown};     ///< [m] the robot's offset from its lane centre toward the target lane
  double target{unknown};  ///< [m] the offset the waiting path asks for
  double cap{unknown};     ///< [m] the most a car beside allows
  std::string cap_object;  ///< that car
};

struct Wait
{
  std::string why;                ///< what the waiting speed is for
  double speed{unknown};          ///< [m/s] aimed for
  double to_last_place{unknown};  ///< [m]
  double to_line{unknown};        ///< [m] on the candidate path
  double gap_in{unknown};         ///< [s] until the gap it is timed to
  std::string behind;             ///< the car it goes in behind
};

struct Cycle
{
  double stamp{0.0};    ///< [s] ROS time
  std::string module;   ///< "lane_change_left" / "lane_change_right"
  std::string attempt;  ///< the module instance: the same for all cycles of one attempt
  std::string state;    ///< "waiting", "approved", "aborting"
  std::string gate;     ///< the interface's transition verdict, e.g. "SafeToCancel"
  std::string phase;    ///< of the decision (decision/change_phase.hpp): "lean", "merge", ...
  int stays{-1};        ///< 1: it waits at its place across the lanes; -1 none
  double phase_s{unknown};        ///< [s] in this phase, staying or not
  std::optional<Reason> decides;  ///< the rule that decided in this cycle, and about whom
  double ego_speed{unknown};
  double ego_accel{unknown};
  double to_last_start{unknown};  ///< [m] to the last place this change can start
  double to_lane_end{unknown};    ///< [m]
  bool path_valid{false};
  int raw_safe{-1};  ///< this cycle's own verdict (waiting: the search; approved: the approved
                     ///< path's check); -1 none
  int safe{-1};  ///< the verdict acted on, after the holds and the safe-cycle / hysteresis counts
  double prepare_s{unknown};
  double changing_s{unknown};
  double path_safe_for{-1.0};    ///< [s] a safe path was found in every search for this long
  double last_cost_ms{unknown};  ///< what filling, writing and publishing the previous record took
  Lean lean;
  Wait wait;
  std::vector<Object> objects;
  std::vector<Event> events;
};

/// First 8 hex digits, the way the logs and the replay tools name objects.
std::string short_id(const ObjectId & id);

/// One line of JSON. Unknown numbers and empty strings are left out.
std::string to_json(const Cycle & cycle);

/// Collects one cycle. Every call is a no-op while it is off.
class Recorder
{
public:
  /// Objects beyond this are dropped from the message, the unsafe and the nearest ones are kept.
  static constexpr std::size_t max_objects = 10;
  static constexpr std::size_t max_events = 16;  ///< of the path search; the others always fit

  void enable(const bool on) { enabled_ = on; }
  [[nodiscard]] bool on() const { return enabled_ && active_; }

  /// Starts a cycle; what the last one left is dropped.
  void begin();
  void end() { active_ = false; }

  /// The entry of this object, added when it is new. Only to be called while on().
  Object & object(const ObjectId & id);

  /// A rule let this object out of the check, or failed it.
  void rule(const ObjectId & id, std::string_view rule);

  void event(
    std::string_view what, std::string_view why, std::string_view object = {},
    double value = unknown, double limit = unknown);

  /// The change ends ("cancel") or goes back ("abort"), and why.
  void ends(std::string_view what, std::string_view gate, const Reason & reason);

  [[nodiscard]] Cycle & cycle() { return cycle_; }
  [[nodiscard]] const Cycle & cycle() const { return cycle_; }

  /// Drops all but the max_objects that matter: unsafe first, then those a rule acted on, then the
  /// nearest.
  void trim();

private:
  bool enabled_{false};
  bool active_{false};
  Cycle cycle_;
};
}  // namespace trace
}  // namespace autoware::behavior_path_planner::lane_change

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__UTILS__DECISION_TRACE_HPP_
