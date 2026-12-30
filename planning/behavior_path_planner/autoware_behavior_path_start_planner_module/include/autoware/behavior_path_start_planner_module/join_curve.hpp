// Copyright 2022 TIER IV, Inc.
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

#ifndef AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__JOIN_CURVE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__JOIN_CURVE_HPP_

// The curve on which a pull-out joins the lane from the robot's own pose (ShiftPullOut, NERO_SP_HEADING_JOIN): pure geometry, no
// ROS, so that it is tested alone (test/test_join_curve.cpp)
namespace autoware::behavior_path_planner
{
// normalized quintic on x in [0, 1]: n(0) = 1, n'(0) = -p, n''(0) = q, n(1) = n'(1) = n''(1) = 0 (lateral = d0 * n(s / D))
struct JoinQuintic
{
  double c[6];
  JoinQuintic(const double p, const double q)
  {
    c[0] = 1.0;
    c[1] = -p;
    c[2] = 0.5 * q;
    const double b1 = -(c[0] + c[1] + c[2]);
    const double b2 = -(c[1] + 2.0 * c[2]);
    const double b3 = -(2.0 * c[2]);
    c[3] = 10.0 * b1 - 4.0 * b2 + 0.5 * b3;
    c[4] = -15.0 * b1 + 7.0 * b2 - b3;
    c[5] = 6.0 * b1 - 3.0 * b2 + 0.5 * b3;
  }
  double n(const double x) const
  {
    return c[0] + x * (c[1] + x * (c[2] + x * (c[3] + x * (c[4] + x * c[5]))));
  }
  double n1(const double x) const
  {
    return c[1] + x * (2.0 * c[2] + x * (3.0 * c[3] + x * (4.0 * c[4] + x * 5.0 * c[5])));
  }
  double n2(const double x) const
  {
    return 2.0 * c[2] + x * (6.0 * c[3] + x * (12.0 * c[4] + x * 20.0 * c[5]));
  }
};

struct JoinChoice
{
  bool ok{false};
  double D{0.0};
  double q{0.0};
  double heading_max_deg{0.0};
  double kappa_max{0.0};
  bool monotone{false};
};

// the start curvature for one join length D (real units: offset d0 [m, + left], heading to the lane th0 [rad, + left]), or ok =
// false when no curve of this length keeps the limits: not more than 0.02 m across the centre line, not tighter than kappa_lim, not
// farther outward than room. room = how far the path may swing further out than the robot stands (to its lane bound on that side,
// >= 0.05 m): a start that points away from the lane has to turn back, and that excursion must stay in the lane (the departure
// check may be overridden)
JoinChoice chooseJoin(
  const double d0, const double th0, const double D, const double kappa_lim, const double room);

}  // namespace autoware::behavior_path_planner

#endif  // AUTOWARE__BEHAVIOR_PATH_START_PLANNER_MODULE__JOIN_CURVE_HPP_
