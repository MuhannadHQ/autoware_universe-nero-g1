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
#include "autoware/behavior_path_lane_change_module/utils/decision_trace.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::trace
{
bool is_known(const double value)
{
  return std::isfinite(value) && std::abs(value) < 0.5 * unknown;
}

namespace
{
/// Writes `"key":value` pairs into one string, commas included.
class Writer
{
public:
  explicit Writer(std::string & out) : out_(out) {}

  void number(const char * key, const double value, const char * format = "%.2f")
  {
    if (!is_known(value)) return;
    char text[40];
    std::snprintf(text, sizeof(text), format, value);
    key_(key);
    out_ += text;
  }

  void integer(const char * key, const int value)
  {
    key_(key);
    out_ += std::to_string(value);
  }

  void text(const char * key, const std::string_view value)
  {
    if (value.empty()) return;
    key_(key);
    out_ += '"';
    for (const char c : value) {
      if (c == '"' || c == '\\') {
        out_ += '\\';
        out_ += c;
      } else {
        out_ += static_cast<unsigned char>(c) < 0x20 ? ' ' : c;
      }
    }
    out_ += '"';
  }

  void open(const char * key, const char bracket)
  {
    key_(key);
    out_ += bracket;
    first_ = true;
  }

  void open_item()
  {
    if (!first_) out_ += ',';
    out_ += '{';
    first_ = true;
  }

  void close(const char bracket)
  {
    out_ += bracket;
    first_ = false;
  }

private:
  void key_(const char * key)
  {
    if (!first_) out_ += ',';
    first_ = false;
    out_ += '"';
    out_ += key;
    out_ += "\":";
  }

  std::string & out_;
  bool first_{true};
};
}  // namespace

std::string_view to_string(const Relation relation)
{
  switch (relation) {
    case Relation::target_behind:
      return "target_behind";
    case Relation::target_beside:
      return "target_beside";
    case Relation::target_ahead:
      return "target_ahead";
    case Relation::own_behind:
      return "own_behind";
    case Relation::own_ahead:
      return "own_ahead";
    case Relation::other_lane:
      return "other_lane";
    default:
      return "unclassified";
  }
}

std::string short_id(const ObjectId & id)
{
  static constexpr char digits[] = "0123456789abcdef";
  std::string text;
  text.reserve(8);
  for (std::size_t i = 0; i < 4; ++i) {
    text += digits[id[i] >> 4U];
    text += digits[id[i] & 0x0FU];
  }
  return text;
}

std::string to_json(const Cycle & c)
{
  std::string out;
  out.reserve(512 + 160 * c.objects.size() + 96 * c.events.size());
  out += '{';
  Writer w(out);
  w.integer("v", 1);
  w.number("t", c.stamp, "%.3f");
  w.text("module", c.module);
  w.text("attempt", c.attempt);
  w.text("state", c.state);
  w.text("gate", c.gate);
  w.text("phase", c.phase);
  if (c.stays >= 0) w.integer("stays", c.stays);
  w.number("phase_s", c.phase_s, "%.1f");
  if (c.decides) {
    w.open("decides", '{');
    w.text("why", c.decides->rule);
    w.text("id", c.decides->object);
    w.number("x", c.decides->value);
    w.number("lim", c.decides->limit);
    w.close('}');
  }
  w.number("ego_v", c.ego_speed);
  w.number("ego_a", c.ego_accel);
  w.number("to_last_start", c.to_last_start, "%.1f");
  w.number("to_lane_end", c.to_lane_end, "%.1f");
  w.integer("path_valid", c.path_valid ? 1 : 0);
  if (c.raw_safe >= 0) w.integer("raw_safe", c.raw_safe);
  if (c.safe >= 0) w.integer("safe", c.safe);
  w.number("prepare_s", c.prepare_s, "%.1f");
  w.number("changing_s", c.changing_s, "%.1f");
  if (c.path_safe_for >= 0.0) w.number("path_safe_for", c.path_safe_for);
  w.number("last_cost_ms", c.last_cost_ms, "%.3f");
  if (
    is_known(c.lean.now) || is_known(c.lean.target) || is_known(c.lean.cap) ||
    !c.lean.cap_object.empty()) {
    w.open("lean", '{');
    w.number("now", c.lean.now);
    w.number("target", c.lean.target);
    w.number("cap", c.lean.cap);
    w.text("cap_by", c.lean.cap_object);
    w.close('}');
  }
  if (!c.wait.why.empty()) {
    w.open("wait", '{');
    w.text("why", c.wait.why);
    w.number("speed", c.wait.speed);
    w.number("to_last_place", c.wait.to_last_place, "%.1f");
    w.number("to_line", c.wait.to_line, "%.1f");
    w.number("gap_in", c.wait.gap_in);
    w.text("behind", c.wait.behind);
    w.close('}');
  }
  if (!c.objects.empty()) {
    w.open("objects", '[');
    for (const auto & o : c.objects) {
      w.open_item();
      w.text("id", short_id(o.id));
      w.text("rel", to_string(o.relation));
      w.number("gap", o.gap, "%.1f");
      w.number("lat", o.lateral, "%.1f");
      w.number("v", o.speed, "%.1f");
      w.number("dv", o.rel_speed, "%.1f");
      w.number("a", o.accel);
      if (o.checked) w.integer("safe", o.safe ? 1 : 0);
      w.number("pred_gap", o.pred_gap, "%.1f");
      w.number("need", o.need, "%.1f");
      w.text("rule", o.rule);
      w.close('}');
    }
    w.close(']');
  }
  if (!c.events.empty()) {
    w.open("events", '[');
    for (const auto & e : c.events) {
      w.open_item();
      w.text("what", e.what);
      w.text("why", e.why);
      w.text("id", e.object);
      w.number("x", e.value);
      w.number("lim", e.limit);
      w.close('}');
    }
    w.close(']');
  }
  out += '}';
  return out;
}

void Recorder::begin()
{
  active_ = enabled_;
  if (!active_) return;
  auto objects = std::move(cycle_.objects);  // keep the memory
  auto events = std::move(cycle_.events);
  objects.clear();
  events.clear();
  cycle_ = Cycle{};
  cycle_.objects = std::move(objects);
  cycle_.events = std::move(events);
}

Object & Recorder::object(const ObjectId & id)
{
  for (auto & o : cycle_.objects) {
    if (o.id == id) return o;
  }
  cycle_.objects.emplace_back();
  cycle_.objects.back().id = id;
  return cycle_.objects.back();
}

void Recorder::rule(const ObjectId & id, const std::string_view rule)
{
  if (!on()) return;
  auto & o = object(id);
  if (o.rule != rule) o.rule = rule;
}

void Recorder::ends(
  const std::string_view what, const std::string_view gate, const Reason & reason)
{
  event(what, gate);
  event("because", reason.rule, reason.object, reason.value, reason.limit);
}

void Approach::held(const double time, const std::int64_t place, const std::string_view why)
{
  if (place != place_) {
    reset();
    place_ = place;
  }
  constexpr double longest = 0.5;  // [s] not seen for longer: another module had the plan
  constexpr double cycle = 0.1;    // [s]
  const double since = last_time_ ? time - *last_time_ : longest;
  last_time_ = time;
  seconds_[std::string(why)] += since > 0.0 && since < longest ? since : cycle;
}

double Approach::seconds() const
{
  double sum = 0.0;
  for (const auto & [why, seconds] : seconds_) sum += seconds;
  return sum;
}

std::string Approach::text() const
{
  std::vector<std::pair<std::string, double>> reasons(seconds_.begin(), seconds_.end());
  std::stable_sort(reasons.begin(), reasons.end(), [](const auto & a, const auto & b) {
    return a.second > b.second;
  });
  std::string text;
  for (const auto & [why, seconds] : reasons) {
    std::array<char, 24> number{};
    std::snprintf(number.data(), number.size(), " %.1f s", seconds);
    text += (text.empty() ? "" : ", ") + why + number.data();
  }
  return text;
}

bool Approach::is_missed_now()
{
  if (is_told_ || seconds_.empty()) return false;
  is_told_ = true;
  return true;
}

void Recorder::event(
  const std::string_view what, const std::string_view why, const std::string_view object,
  const double value, const double limit)
{
  if (!on() || (what == "candidate" && cycle_.events.size() >= max_events)) return;
  for (auto & e : cycle_.events) {  // the last word of a check that runs twice in a cycle
    if (e.what == what && e.why == why) {
      e.object = object;
      e.value = value;
      e.limit = limit;
      return;
    }
  }
  cycle_.events.push_back({std::string(what), std::string(why), std::string(object), value, limit});
}

void Recorder::trim()
{
  auto & objects = cycle_.objects;
  const auto rank = [](const Object & o) {
    const int level = (o.checked && !o.safe) ? 0 : (!o.rule.empty() ? 1 : 2);
    return std::make_tuple(level, std::abs(o.gap));
  };
  std::sort(objects.begin(), objects.end(), [&](const auto & a, const auto & b) {
    return rank(a) < rank(b);
  });
  if (objects.size() > max_objects) objects.resize(max_objects);
}
}  // namespace autoware::behavior_path_planner::lane_change::trace
