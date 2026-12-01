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

// NERO rule (xhead 2026-11-29, not in upstream): NERO_MVRO_MOTION_CHECK=<window_s>,<ratio>
// A vehicle is a mv_run_out target only once its OWN POSITION has moved along its reported heading by
// at least <ratio> x (reported speed x elapsed time) over the last <window_s> seconds. A track whose
// published speed / heading points at the robot's path but whose box stays where it is (the field
// ghosts: a tracker coasting a yielded car at 4.1 m/s, a mirrored heading, a false birth speed) is
// never taken as a new target. Objects reported slower than 0.3 m/s are not checked (nothing to
// confirm; their predicted paths stand still anyway). An object already decided on (stop, or a
// collision in its last decision) is never dropped by this rule. Unset = upstream's behaviour.

#ifndef NERO_MOTION_HPP_
#define NERO_MOTION_HPP_

#include <autoware/motion_velocity_planner_common/planner_data.hpp>
#include <autoware/universe_utils/ros/uuid_helper.hpp>

#include <tf2/utils.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::motion_velocity_planner::run_out::nero_motion
{
struct Params
{
  bool enabled = false;
  double window_s = 0.5;
  double ratio = 0.5;
  double min_checked_speed = 0.3;  // [m/s] below this the object is not checked
};

inline Params read_from_env()
{
  Params p;
  const char * e = std::getenv("NERO_MVRO_MOTION_CHECK");
  if (e == nullptr || e[0] == '\0' || std::string(e) == "0") {
    return p;
  }
  double w = 0.0;
  double r = 0.0;
  const int n = std::sscanf(e, "%lf,%lf", &w, &r);
  p.enabled = true;
  if (n >= 1 && w > 0.05) {
    p.window_s = w;
  }
  if (n >= 2 && r > 0.0) {
    p.ratio = r;
  }
  return p;
}

struct Sample
{
  double t;
  double x;
  double y;
  double v;  // reported speed
};

/// NERO rule NERO_MVRO_BRAKE_STOP=<min_decel m/s2>,<margin m> (xhead 2026-11-29): a vehicle whose own reported
/// speed falls at >= min_decel over the window and whose stopping distance (v^2 / 2a) + margin ends before it
/// would reach the overlap with ego (v x its predicted enter time) stops before the robot's path: that overlap
/// is no collision for this module (a car braking to its mouth / a yielding driver). obstacle_stop / AEB unchanged.
struct BrakeParams
{
  bool enabled = false;
  double min_decel = 1.0;
  double margin_m = 1.0;
};

inline BrakeParams read_brake_from_env()
{
  BrakeParams p;
  const char * e = std::getenv("NERO_MVRO_BRAKE_STOP");
  if (e == nullptr || e[0] == '\0' || std::string(e) == "0") {
    return p;
  }
  double a = 0.0;
  double m = 0.0;
  const int n = std::sscanf(e, "%lf,%lf", &a, &m);
  p.enabled = true;
  if (n >= 1 && a > 0.0) {
    p.min_decel = a;
  }
  if (n >= 2 && m >= 0.0) {
    p.margin_m = m;
  }
  return p;
}

struct Verdict
{
  bool checked = false;   // false = slower than min_checked_speed: not checked, kept
  bool moves = true;      // the rule's answer (kept when true)
  double span_s = 0.0;    // history length used
  double along_m = 0.0;   // displacement along the reported heading over span_s
  double expect_m = 0.0;  // reported speed x span_s
};

class History
{
public:
  /// @brief store the current position of every object, forget objects unseen for 2 s
  void update(
    const std::vector<std::shared_ptr<motion_velocity_planner::PlannerData::Object>> & objects,
    const double now, const double window_s)
  {
    for (const auto & o : objects) {
      const auto & p = o->predicted_object.kinematics.initial_pose_with_covariance.pose.position;
      const auto & tw = o->predicted_object.kinematics.initial_twist_with_covariance.twist.linear;
      auto & h = hist_[universe_utils::toHexString(o->predicted_object.object_id)];
      if (!h.empty() && now - h.back().t < 1e-3) {
        continue;
      }
      const double v = std::hypot(tw.x, tw.y);
      // the same perception message seen by a second planning cycle (identical pose and speed) is not a new
      // sample: storing it under the later time made the measured deceleration dip under the threshold on that
      // cycle and flicker the brake-stop rule (xhead run 1129-152948 d_brake: 4.33/4.33, 3.32/3.32 -> collision)
      if (!h.empty() && h.back().x == p.x && h.back().y == p.y && h.back().v == v) {
        continue;
      }
      h.push_back({now, p.x, p.y, v});
      while (h.size() > 2 && now - h[1].t >= window_s) {
        h.pop_front();
      }
    }
    for (auto it = hist_.begin(); it != hist_.end();) {
      if (it->second.empty() || now - it->second.back().t > 2.0) {
        it = hist_.erase(it);
      } else {
        ++it;
      }
    }
  }

  /// @brief does the object's own position confirm its reported motion over the window?
  Verdict check(
    const std::string & uuid, const motion_velocity_planner::PlannerData::Object & object,
    const Params & params) const
  {
    Verdict v;
    const auto & k = object.predicted_object.kinematics;
    const auto & tw = k.initial_twist_with_covariance.twist.linear;
    const double speed = std::hypot(tw.x, tw.y);
    if (speed < params.min_checked_speed) {
      return v;  // not checked: kept
    }
    v.checked = true;
    const auto it = hist_.find(uuid);
    if (it == hist_.end() || it->second.size() < 3) {
      v.moves = false;  // too little history to confirm (a new track waits ~window_s)
      return v;
    }
    const auto & h = it->second;
    const auto & a = h.front();
    const auto & b = h.back();
    v.span_s = b.t - a.t;
    if (v.span_s < 0.8 * params.window_s) {
      v.moves = false;
      return v;
    }
    const double heading =
      tf2::getYaw(k.initial_pose_with_covariance.pose.orientation) + std::atan2(tw.y, tw.x);
    v.along_m = (b.x - a.x) * std::cos(heading) + (b.y - a.y) * std::sin(heading);
    v.expect_m = speed * v.span_s;
    v.moves = v.along_m >= params.ratio * v.expect_m;
    return v;
  }

  /// @brief deceleration of the reported speed over the stored window [m/s2] (+ = slowing); nullopt = too short
  std::optional<double> deceleration(const std::string & uuid, const double min_span) const
  {
    const auto it = hist_.find(uuid);
    if (it == hist_.end() || it->second.size() < 3) {
      return std::nullopt;
    }
    const auto & a = it->second.front();
    const auto & b = it->second.back();
    if (b.t - a.t < min_span) {
      return std::nullopt;
    }
    return (a.v - b.v) / (b.t - a.t);
  }

private:
  std::unordered_map<std::string, std::deque<Sample>> hist_;
};
}  // namespace autoware::motion_velocity_planner::run_out::nero_motion

#endif  // NERO_MOTION_HPP_
