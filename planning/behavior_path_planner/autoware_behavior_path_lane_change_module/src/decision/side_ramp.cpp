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
#include "autoware/behavior_path_lane_change_module/decision/side_ramp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace autoware::behavior_path_planner::lane_change::decision
{
SideState quintic_to_rest(
  const SideState & from, const double target, const double length, const double distance)
{
  if (length <= 0.0 || distance >= length) return {target, 0.0, 0.0};
  const double l = length;
  const double d0 = from.offset;
  const double d1 = from.slope * l;
  const double d2 = from.curvature * l * l / 2.0;
  const double rest = target - d0 - d1 - d2;
  const double slope_rest = -d1 - 2.0 * d2;
  const double curvature_rest = -2.0 * d2;
  const double c3 = 10.0 * rest - 4.0 * slope_rest + 0.5 * curvature_rest;
  const double c4 = -15.0 * rest + 7.0 * slope_rest - curvature_rest;
  const double c5 = 6.0 * rest - 3.0 * slope_rest + 0.5 * curvature_rest;
  const double u = std::max(distance, 0.0) / l;
  SideState state;
  state.offset = d0 + u * (d1 + u * (d2 + u * (c3 + u * (c4 + u * c5))));
  state.slope = (d1 + u * (2.0 * d2 + u * (3.0 * c3 + u * (4.0 * c4 + u * 5.0 * c5)))) / l;
  state.curvature = (2.0 * d2 + u * (6.0 * c3 + u * (12.0 * c4 + u * 20.0 * c5))) / (l * l);
  return state;
}

Felt felt_on(
  const SideState & from, const double target, const double length, const double begin,
  const double speed)
{
  constexpr int samples = 40;
  const double step = (length - begin) / samples;
  Felt felt;
  if (step <= 0.0) return felt;
  double last = quintic_to_rest(from, target, length, begin).curvature;
  for (int i = 1; i <= samples; ++i) {
    const double curvature = quintic_to_rest(from, target, length, begin + step * i).curvature;
    felt.acceleration = std::max(felt.acceleration, std::abs(curvature) * speed * speed);
    felt.jerk = std::max(felt.jerk, std::abs(curvature - last) / step * speed * speed * speed);
    last = curvature;
  }
  return felt;
}

namespace
{
/// length of a ramp from rest to rest that keeps the limits at `speed`
double comfortable_length(const double offset, const double speed, const SideRampLimits & limits)
{
  // peak of a quintic from rest to rest: acceleration 5.774 D / T^2, jerk 60 D / T^3
  const double d = std::abs(offset);
  const double duration = std::max(
    {std::sqrt(5.774 * d / limits.lateral_acceleration), std::cbrt(60.0 * d / limits.lateral_jerk),
     limits.min_duration});
  return std::max({speed * duration, d / limits.mean_slope, limits.min_length});
}

double view_ahead(const double speed, const SideRampLimits & limits)
{
  return std::max(limits.view_distance, limits.view_time * speed);
}

/// how much of its length a quintic from rest to rest needs for this share of its way, at most half
double part_for(const double share)
{
  double low = 0.0;
  double high = 0.5;
  for (int i = 0; i < 20; ++i) {
    const double u = 0.5 * (low + high);
    (u * u * u * (10.0 + u * (6.0 * u - 15.0)) < share ? low : high) = u;
  }
  return high;
}

/// How far ahead a ramp from rest starts, so that the plan in view does not jump: by `view_step` at
/// most, and never back. The plan before had `old_slope` (away from the target it has taken a part
/// of the step already), or it was a ramp that comes `gone` closer to the target in view.
double lead_in(
  const double offset, const double old_slope, const double gone, const double length,
  const double speed, const SideRampLimits & limits)
{
  const double view = view_ahead(speed, limits);
  const double away = std::max(0.0, std::copysign(1.0, -offset) * old_slope) * view;
  const double step = std::max(0.0, limits.view_step - away);
  // a quintic from rest is below 10 u^3
  const double d = std::max(std::abs(offset), limits.view_step);
  const double u =
    std::max(std::min(0.5, std::cbrt((gone + step) / (10.0 * d))), part_for(gone / d));
  return std::clamp(view - u * length, 0.0, view);
}

/// The length of one quintic from here to rest at the target, if that goes there straight: not away
/// from the target first, and not past it.
std::optional<double> length_straight_to(
  const SideState & from, const double target, const double speed, const SideRampLimits & limits,
  const SideRampLimits & firmest)
{
  const double offset = target - from.offset;
  if (from.slope * offset < 0.0 || from.curvature * offset < 0.0) return {};
  double longest = std::numeric_limits<double>::max();
  if (from.slope != 0.0) {
    longest = 2.0 * offset / from.slope;  // a longer curve goes past the target and comes back
    const SidewaysStop stop(from.slope, speed, firmest.lateral_acceleration, firmest.lateral_jerk);
    if (stop.length > longest) return {};
  }
  double length = std::min(longest, comfortable_length(offset, speed, limits));
  constexpr int max_tries = 24;
  for (int tries = 0; tries < max_tries && length < longest; ++tries) {
    const auto felt = felt_on(from, target, length, 0.0, speed);
    const double now = std::abs(from.curvature) * speed * speed;
    if (
      felt.acceleration <= std::max(limits.lateral_acceleration, now) * 1.02 &&
      felt.jerk <= limits.lateral_jerk * 1.02) {
      break;
    }
    length = std::min(longest, length * 1.15);
  }
  constexpr int samples = 20;
  constexpr double tolerance = 0.01;  // [m]
  for (int i = 1; i < samples; ++i) {
    const double gone = quintic_to_rest(from, target, length, length * i / samples).offset;
    const double part = (gone - from.offset) * std::copysign(1.0, offset);
    if (part < -tolerance || part > std::abs(offset) + tolerance) return {};
  }
  return length;
}
}  // namespace

SidewaysStop::SidewaysStop(
  const double slope_at_start, const double speed, const double lateral_acceleration,
  const double lateral_jerk)
: slope(slope_at_start)
{
  // slope = s0 (1 - 3 u^2 + 2 u^3): peak acceleration 1.5 v s0 / T, peak jerk 6 v s0 / T^2
  const double lateral_speed = std::abs(slope_at_start) * speed;
  duration = std::max(
    1.5 * lateral_speed / lateral_acceleration, std::sqrt(6.0 * lateral_speed / lateral_jerk));
  length = speed * duration;
}

SideState SidewaysStop::at(const double distance) const
{
  if (length <= 0.0) return {};
  const double u = std::clamp(distance / length, 0.0, 1.0);
  SideState state;
  state.offset = slope * length * u * (1.0 + u * u * (u / 2.0 - 1.0));
  state.slope = slope * (1.0 + u * u * (2.0 * u - 3.0));
  state.curvature = slope / length * 6.0 * u * (u - 1.0);
  return state;
}

SidewaysEase::SidewaysEase(const SideState & start, const double speed, const double lateral_jerk)
: from(start), length(std::abs(start.curvature) * speed * speed / lateral_jerk * speed)
{
}

SideState SidewaysEase::at(const double distance) const
{
  if (length <= 0.0) return from;
  const double s = std::clamp(distance, 0.0, length);
  const double u = s / length;
  SideState state;
  state.offset = from.offset + s * (from.slope + s * from.curvature * (0.5 - u / 6.0));
  state.slope = from.slope + s * from.curvature * (1.0 - u / 2.0);
  state.curvature = from.curvature * (1.0 - u);
  return state;
}

double end_of_move(
  const SideState & now, const double speed, const SideRampLimits & limits,
  const SideRampParameters & parameters)
{
  const double v = std::max(speed, parameters.min_design_speed) * parameters.speed_margin;
  const SidewaysEase ease(now, v, limits.lateral_jerk);
  const auto eased = ease.at(ease.length);
  return eased.offset +
         SidewaysStop(eased.slope, v, limits.lateral_acceleration, limits.lateral_jerk).end_offset();
}

double SideRamp::soonest_end(
  const double station, const double speed, const SideRampLimits & limits) const
{
  if (is_stopping_ && station < begin_) return from_.offset;  // the stop that runs goes on
  auto firm = limits;
  firm.lateral_acceleration = std::max(firm.lateral_acceleration, firmest_.lateral_acceleration);
  firm.lateral_jerk = std::max(firm.lateral_jerk, firmest_.lateral_jerk);
  return end_of_move(at(station), speed, firm, parameters_);
}

void SideRamp::start(const double station, const SideState & previous_plan)
{
  const auto parameters = parameters_;
  *this = SideRamp(parameters);
  from_ = previous_plan;
  target_ = previous_plan.offset;
  begin_ = station;
  is_started_ = true;
}

void SideRamp::aim(
  const double station, const double target, const double speed, const SideRampLimits & limits)
{
  const bool is_new_target = std::abs(target - target_) > parameters_.target_tolerance;
  if (is_new_target || is_started_) {
    redraw(station, target, speed, limits);
    return;
  }
  if (station >= end_station() || speed <= design_speed_) return;
  // faster than it was drawn for: the curve stays as long as the rest of it is comfortable
  const double v = speed * parameters_.speed_margin;
  const auto felt = felt_on(from_, target_, length_, std::max(0.0, station - begin_), v);
  if (felt.acceleration <= limits.lateral_acceleration && felt.jerk <= limits.lateral_jerk) {
    design_speed_ = v;
    return;
  }
  redraw(station, target, speed, limits);
}

void SideRamp::be_there_within(
  const double station, const double room, const double steepest, const double speed,
  SideRampLimits limits)
{
  constexpr double least_room = 1.0;  // [m]
  constexpr double worth = 0.3;       // [m]
  const double length = std::max(least_room, room);
  if (end_station() - station <= length) return;
  limits.min_length = 0.0;
  limits.mean_slope =
    std::clamp(std::abs(target_ - at(station).offset) / length, limits.mean_slope, steepest);
  auto sooner = *this;
  sooner.redraw(station, target_, speed, limits);
  if (sooner.end_station() < end_station() - worth) *this = sooner;
}

void SideRamp::redraw(
  const double station, const double target, const double speed, const SideRampLimits & limits)
{
  const double v = std::max(speed, parameters_.min_design_speed) * parameters_.speed_margin;
  design_speed_ = v;
  if (is_stopping_ && station < begin_) {
    // the stop that runs goes on, or a target that moves in every cycle would never let it end
    auto goes_on = *this;
    goes_on.draw_after_stop(target, v, limits);
    draw(station, target, v, limits);
    if (goes_on.end_station() <= end_station()) *this = goes_on;
    return;
  }
  draw(station, target, v, limits);
}

void SideRamp::draw(
  const double station, const double target, const double design_speed,
  const SideRampLimits & limits)
{
  const double in_view = station + view_ahead(design_speed, limits);
  const double old_plan_in_view = length_ > 0.0 ? at(in_view).offset : from_.offset;
  const bool waits_for_ramp =
    !is_started_ && station < begin_ && ease_.length <= 0.0 && !is_stopping_;
  if (waits_for_ramp) {
    draw_from_rest(station, target, design_speed, limits, old_plan_in_view);
    return;
  }
  if (length_ > 0.0) from_ = at(station);  // on the curve to the old target
  is_started_ = false;
  is_stopping_ = false;
  begin_ = station;
  ease_ = {};
  settle_ = {};
  settle_begin_ = station;
  // The last plan is never quite straight: a centimetre per metre is its noise. It settles first,
  // so that the ramp starts from rest, and gently.
  constexpr double small_slope = 0.02;
  constexpr double no_curvature = 1e-3;  // [1/m]
  if (std::abs(from_.slope) >= small_slope || std::abs(from_.curvature) >= no_curvature) {
    firmest_.lateral_acceleration =
      std::max(firmest_.lateral_acceleration, limits.lateral_acceleration);
    firmest_.lateral_jerk = std::max(firmest_.lateral_jerk, limits.lateral_jerk);
    draw_on_the_move(station, target, design_speed, limits);
    return;
  }
  settle_ =
    SidewaysStop(from_.slope, design_speed, limits.lateral_acceleration, limits.lateral_jerk);
  settle_from_ = from_.offset;
  from_ = {from_.offset + settle_.end_offset(), 0.0, 0.0};
  begin_ = std::numeric_limits<double>::max();
  draw_from_rest(station, target, design_speed, limits, old_plan_in_view);
}

void SideRamp::draw_from_rest(
  const double station, const double target, const double design_speed,
  const SideRampLimits & limits, const double old_plan_in_view)
{
  target_ = target;
  firmest_ = limits;
  const double offset = target - from_.offset;
  length_ = comfortable_length(offset, design_speed, limits);
  const double gone = (old_plan_in_view - from_.offset) * std::copysign(1.0, offset);
  const double ahead =
    lead_in(offset, settle_.slope, std::max(0.0, gone), length_, design_speed, limits);
  // a ramp that was to begin sooner still does
  begin_ = std::max(std::min(begin_, station + ahead), settled_at());
}

void SideRamp::draw_on_the_move(
  const double station, const double target, const double design_speed,
  const SideRampLimits & limits)
{
  target_ = target;
  if (const auto length = length_straight_to(from_, target, design_speed, limits, firmest_)) {
    length_ = *length;
    return;
  }
  ease_ = SidewaysEase(from_, design_speed, firmest_.lateral_jerk);
  ease_begin_ = station;
  begin_ = station + ease_.length;
  from_ = ease_.at(ease_.length);
  if (const auto length = length_straight_to(from_, target, design_speed, limits, firmest_)) {
    length_ = *length;
    return;
  }
  settle_ =
    SidewaysStop(from_.slope, design_speed, firmest_.lateral_acceleration, firmest_.lateral_jerk);
  settle_begin_ = begin_;
  settle_from_ = from_.offset;
  from_ = {from_.offset + settle_.end_offset(), 0.0, 0.0};
  begin_ = settled_at();
  is_stopping_ = true;
  draw_after_stop(target, design_speed, limits);
}

void SideRamp::draw_after_stop(
  const double target, const double design_speed, const SideRampLimits & limits)
{
  target_ = target;
  length_ = comfortable_length(target - from_.offset, design_speed, limits);
}

SideState SideRamp::at(const double station) const
{
  if (is_started_) return {from_.offset + from_.slope * (station - begin_), from_.slope, 0.0};
  if (length_ <= 0.0) return {target_, 0.0, 0.0};
  if (ease_.length > 0.0 && station < ease_begin_ + ease_.length) {
    return ease_.at(station - ease_begin_);
  }
  if (settle_.length > 0.0 && station < settled_at()) {
    auto state = settle_.at(station - settle_begin_);
    state.offset += settle_from_;
    return state;
  }
  return quintic_to_rest(from_, target_, length_, station - begin_);
}
}  // namespace autoware::behavior_path_planner::lane_change::decision
