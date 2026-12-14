// Copyright 2026 Nero (camveh). Licensed under the Apache License, Version 2.0.
//
// NERO_MOT_CAM_VEHICLE_PUB=<v_on m/s>,<t_on s>[,<mover_front 0|1>] (camveh-2, 2026-12-14, Ahmed 22:40: "add the labels of the camera ... esure it
// improves the driving in the sim and it doesnt make it hesitant"; TASK-1214: "a camera-made vehicle label keeps at least UNKNOWN's stop
// margins"). Unset = nothing changes.
// A CAMERA-ONLY vehicle track = a POLYGON track (the lidar hull: NERO_SHAPE_CAMERA_HULL keeps a camera-labelled cluster's hull) whose class
// is CAR / TRUCK / BUS / TRAILER / BICYCLE / MOTORCYCLE and which no box-shaped vehicle measurement (CenterPoint, detection_by_tracker)
// ever updated. Its label lives inside the tracker (association, survival, NERO_MOT_VRU_NO_ABSORB_VEHICLE). What planning gets:
// - until it has MOVED (published speed >= v_on for t_on s, latched for the track's life): [UNKNOWN 1.0], the object exactly as the car
//   publishes a lidar cluster today: obstacle_stop keeps UNKNOWN's 0.3 m side margin, static_obstacle_avoidance treats it as an UNKNOWN
//   (no "not parked" vehicle wait), no intersection / crosswalk stuck-vehicle stop, no obstacle_slow_down / kerb holds, no speed-noise
//   vehicle stops (module audit research/module_audit.md rows 1-3, 8-10). A box never changes: the outline stays the lidar hull.
// - once it has moved: mover_front 0 (default) = [UNKNOWN 0.95 p, <label> p]: the first entry (obstacle_stop margin, obstacle_slow_down,
//   obstacle_cruise, map_based_prediction) stays UNKNOWN, the highest-probability label (lane change / blind spot / run_out / intersection
//   checks, static_obstacle_avoidance) is the camera's; mover_front 1 = the label first (full vehicle treatment).
#ifndef AUTOWARE__MULTI_OBJECT_TRACKER__TRACKER__NERO__NERO_CAM_VEHICLE_PUB_HPP_
#define AUTOWARE__MULTI_OBJECT_TRACKER__TRACKER__NERO__NERO_CAM_VEHICLE_PUB_HPP_

#include "autoware/multi_object_tracker/object_model/classes.hpp"
#include "autoware/multi_object_tracker/types.hpp"

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace autoware::multi_object_tracker::nero_cam_vehicle_pub
{
struct Params
{
  bool enabled{false};
  double v_on{2.0};
  double t_on{1.0};
  int mover_front{0};
};

inline const Params & params()
{
  static const Params p = [] {
    Params q;
    if (const char * e = std::getenv("NERO_MOT_CAM_VEHICLE_PUB")) {
      double v = 0.0, t = 0.0;
      int f = 0;
      const int n = std::sscanf(e, "%lf,%lf,%d", &v, &t, &f);
      if (n >= 2 && v > 0.0 && t >= 0.0) {
        q.enabled = true;
        q.v_on = v;
        q.t_on = t;
        q.mover_front = (n >= 3 && f == 1) ? 1 : 0;
        std::fprintf(
          stderr,
          "[NERO_MOT_CAM_VEHICLE_PUB] on: a camera-only vehicle track is published UNKNOWN until it moved (>= %.2f m/s for %.2f s); "
          "then %s\n",
          q.v_on, q.t_on, q.mover_front ? "its label first" : "UNKNOWN first + its label highest");
      }
    }
    return q;
  }();
  return p;
}

inline bool isCameraClass(const classes::Label l)
{
  return l == classes::Label::CAR || l == classes::Label::TRUCK || l == classes::Label::BUS ||
         l == classes::Label::TRAILER || l == classes::Label::BICYCLE || l == classes::Label::MOTORCYCLE;
}

// State kept on the tracker: box_seen (a box-shaped vehicle measurement updated it), move_since (s, < 0 = not moving), moved (latched).
inline void apply(
  const bool is_polygon_track, const bool box_seen, double & move_since, bool & moved, const rclcpp::Time & time,
  types::DynamicObject & obj)
{
  const Params & p = params();
  if (!p.enabled || !is_polygon_track || box_seen || obj.classification.empty()) return;
  const auto label = classes::getHighestProbLabel(obj.classification);
  if (!isCameraClass(label)) return;
  const double t = time.seconds();
  const double speed = std::hypot(obj.twist.linear.x, obj.twist.linear.y);
  if (!moved) {
    if (speed >= p.v_on) {
      if (move_since < 0.0 || t < move_since) {
        move_since = t;
      }
      if (t - move_since >= p.t_on) moved = true;
    } else {
      move_since = -1.0;
    }
  }
  static int n_stand = 0, n_move = 0;
  static double last_print = -1e9;
  if (!moved) {
    obj.classification.assign(1, classes::Classification{classes::Label::UNKNOWN, 1.0F});
    ++n_stand;
  } else {
    float p_l = 0.0F;
    for (const auto & c : obj.classification) {
      if (c.label == label) p_l = c.probability;
    }
    if (p.mover_front == 0) {
      obj.classification = {
        classes::Classification{classes::Label::UNKNOWN, 0.95F * p_l}, classes::Classification{label, p_l}};
    } else {
      std::stable_partition(
        obj.classification.begin(), obj.classification.end(),
        [label](const classes::Classification & c) { return c.label == label; });
    }
    ++n_move;
  }
  if (t - last_print >= 1.0 || t < last_print) {
    std::fprintf(
      stderr, "[NERO_MOT_CAM_VEHICLE_PUB] %.2f %s %s %.1f m/s (since last line: %d standing -> UNKNOWN, %d moved)\n", t,
      classes::toString(label).c_str(), moved ? "moved" : "standing", speed, n_stand, n_move);
    last_print = t;
    n_stand = 0;
    n_move = 0;
  }
}
}  // namespace autoware::multi_object_tracker::nero_cam_vehicle_pub

#endif  // AUTOWARE__MULTI_OBJECT_TRACKER__TRACKER__NERO__NERO_CAM_VEHICLE_PUB_HPP_
