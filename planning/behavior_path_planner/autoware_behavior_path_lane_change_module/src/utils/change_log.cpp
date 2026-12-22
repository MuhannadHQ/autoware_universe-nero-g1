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
#include "autoware/behavior_path_lane_change_module/utils/change_log.hpp"

#include <array>
#include <cstdio>
#include <string>

namespace autoware::behavior_path_planner::lane_change
{
namespace
{
constexpr double longest_pause = 1.0;  // [s] without a cycle: nobody asks for the change any more

/// " (object a500000f, 3.20, limit 2.50)", with what the reason has of it
std::string details(const trace::Reason & reason)
{
  std::string text;
  const auto add = [&](const std::string & part) { text += (text.empty() ? " (" : ", ") + part; };
  if (!reason.object.empty()) add("object " + reason.object);
  if (trace::is_known(reason.value)) add(to_text(reason.value, "%.2f"));
  if (trace::is_known(reason.limit)) add("limit " + to_text(reason.limit, "%.2f"));
  return text.empty() ? text : text + ")";
}

LogLevel level_of(const Step step)
{
  switch (step) {
    case Step::taken_back:
    case Step::missed:
    case Step::asks_route:
    case Step::takeover:
    case Step::dropped:
      return LogLevel::warn;  // the operator sees the robot do it
    case Step::broken_input:
      return LogLevel::error;
    default:
      return LogLevel::info;
  }
}
}  // namespace

std::string to_text(const double value, const char * format)
{
  if (!trace::is_known(value)) return "-";
  std::array<char, 32> text{};
  std::snprintf(text.data(), text.size(), format, value);
  return text.data();
}

const char * to_string(const Step step)
{
  switch (step) {
    case Step::wanted:
      return "wanted";
    case Step::approved:
      return "approved";
    case Step::stays:
      return "stays across";
    case Step::finishes:
      return "finishes";
    case Step::taken_back:
      return "taken back";
    case Step::withdrawn:
      return "not wanted any more";
    case Step::missed:
      return "missed";
    case Step::asks_route:
      return "asks for a new route";
    case Step::made:
      return "made";
    case Step::takeover:
      return "given to the operator";
    case Step::dropped:
      return "dropped";
    case Step::broken_input:
      return "broken input";
  }
  return "";
}

const char * ChangeLog::to_string(const State state)
{
  switch (state) {
    case State::idle:
      return "not wanted";
    case State::waits:
      return "waits";
    case State::runs:
      return "runs";
    case State::stays:
      return "stays across";
    case State::goes_back:
      return "goes back";
    case State::missed:
      return "missed";
    case State::asks_route:
      return "waits for a new route";
  }
  return "";
}

bool ChangeLog::is_waiting(const State state)
{
  return state == State::waits || state == State::missed || state == State::asks_route;
}

bool ChangeLog::is_asked_for(const double time) const
{
  return state_ != State::idle && time - last_time_ <= longest_pause;
}

std::optional<ChangeLog::State> ChangeLog::after(const State state, const Step step)
{
  const auto if_new = [&](const bool is_new, const State next) {
    return is_new ? std::optional<State>{next} : std::nullopt;
  };
  const bool is_across_or_runs = state == State::runs || state == State::stays;
  switch (step) {
    case Step::wanted:
      return if_new(!is_waiting(state), State::waits);
    case Step::approved:
      return if_new(!is_across_or_runs, State::runs);
    case Step::stays:
      return if_new(state == State::runs, State::stays);
    case Step::finishes:
      return if_new(state == State::stays, State::runs);
    case Step::taken_back:
      return if_new(is_across_or_runs, State::goes_back);
    case Step::withdrawn:
      return if_new(is_waiting(state), State::idle);
    case Step::missed:
      return State::missed;
    case Step::asks_route:
      return if_new(state != State::asks_route, State::asks_route);
    case Step::made:
      return if_new(is_across_or_runs, State::idle);
    case Step::takeover:
      return if_new(state != State::idle, state);
    case Step::dropped:
      return if_new(state != State::idle, State::idle);
    case Step::broken_input:
      return state;
  }
  return {};
}

void ChangeLog::count(const Step step)
{
  switch (step) {
    case Step::made:
      ++counts_.made;
      break;
    case Step::taken_back:
      ++counts_.taken_back;
      break;
    case Step::withdrawn:
      ++counts_.withdrawn;
      break;
    case Step::missed:
      ++counts_.missed;
      break;
    case Step::dropped:
      ++counts_.dropped;
      break;
    case Step::takeover:
      ++counts_.takeovers;
      break;
    case Step::broken_input:
      ++counts_.broken_inputs;
      break;
    default:
      break;
  }
}

std::string ChangeLog::text(const Step step, const trace::Reason & reason, const Moment & now) const
{
  const auto rule = reason.rule.empty() ? std::string("NO REASON GIVEN") : reason.rule;
  const double seconds = since_ ? now.time - *since_ : trace::unknown;
  return now.direction + " " + now.attempt + " " + lane_change::to_string(step) + ": " + rule +
         details(reason) + "; " + to_text(now.to_last_place, "%.1f") + " m to the last place, " +
         to_text(now.across, "%.2f") + " m across, " + to_text(seconds, "%.1f") + " s \"" +
         to_string(state_) + "\" before";
}

std::optional<LogLine> ChangeLog::tell(
  const Step step, const trace::Reason & reason, const Moment & now)
{
  if (step == Step::wanted && state_ != State::idle && !is_asked_for(now.time)) {
    state_ = State::idle;
    since_ = last_time_;
  }
  last_time_ = now.time;
  to_last_place_ = now.to_last_place;
  const auto next = after(state_, step);
  if (!next) return {};

  LogLine line{level_of(step), text(step, reason, now)};
  count(step);
  if (reason.rule.empty()) {
    ++counts_.without_reason;
    if (line.level == LogLevel::info) line.level = LogLevel::warn;
  }
  if (step == Step::approved) is_input_broken_ = false;
  if (*next != state_) {
    if (is_waiting(*next) && !is_waiting(state_)) waits_since_ = now.time;
    since_ = now.time;
    state_ = *next;
  }
  return line;
}

std::optional<LogLine> ChangeLog::check_input(
  const std::optional<trace::Reason> & missing, const Moment & now)
{
  const bool is_new = missing && !is_input_broken_;
  is_input_broken_ = missing.has_value();
  return is_new ? tell(Step::broken_input, *missing, now) : std::nullopt;
}

void ChangeLog::observe(const trace::Reason & decides, const Moment & now)
{
  last_time_ = now.time;
  to_last_place_ = now.to_last_place;
  decides_ = decides;
}

ChangeHealth ChangeLog::health(const double time) const
{
  ChangeHealth health;
  health.counts = counts_;
  health.is_wanted = is_asked_for(time);
  const auto state = health.is_wanted ? state_ : State::idle;
  health.state = to_string(state);
  if (!health.is_wanted) return health;
  health.to_last_place = to_last_place_;
  if (!is_waiting(state) && state != State::stays) return health;
  health.waiting = last_time_ - (is_waiting(state) ? waits_since_ : since_.value_or(last_time_));
  health.waits_on = decides_;
  return health;
}
}  // namespace autoware::behavior_path_planner::lane_change
