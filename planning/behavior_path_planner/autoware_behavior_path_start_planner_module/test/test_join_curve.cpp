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

// The curve on which a pull-out joins the lane, alone. The robot is nero-g0-002 (1.25 m ahead of the rear axle, 0.35 m behind it,
// 0.41 m to each side); + = left of the lane's middle, a negative heading at a negative offset points AWAY from the lane.

#include "autoware/behavior_path_start_planner_module/join_curve.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
constexpr double KAPPA = 0.18;  // [1/m] the car's NERO_SP_HEADING_JOIN
constexpr double ROOM = 0.05;   // [m] what is left when the body reaches over the lane's edge
const BodyOutline BODY{1.25, -0.35, 0.4105};

double rad(const double deg) { return deg * M_PI / 180.0; }

// the join lengths ShiftPullOut asks with the car's settings (18 to 4 m per m of offset, step 2, 3 to 30 m)
std::vector<double> lengths(const double d0)
{
  std::vector<double> out;
  for (double ratio = 18.0; ratio >= 4.0 - 1e-6; ratio -= 2.0) {
    const double D = std::clamp(ratio * std::abs(d0), 3.0, 30.0);
    if (out.empty() || std::abs(out.back() - D) > 0.25) out.push_back(D);
  }
  return out;
}

int found(const double d0, const double th0, const std::optional<BodyOutline> & body)
{
  int n = 0;
  for (const double D : lengths(d0)) n += chooseJoin(d0, th0, D, KAPPA, ROOM, body).ok;
  return n;
}

// the outermost corner of the body, from the lane's middle outward, `lat` = the axle's offset, `th` = the heading to the lane
double outermost(const double side, const double lat, const double th)
{
  double out = -1e9;
  for (const double x : {BODY.front_m, BODY.rear_m}) {
    out = std::max(out, side * (lat + x * std::sin(th) + side * BODY.half_width_m * std::cos(th)));
  }
  return out;
}

// how much farther out than at the start the body gets on the chosen curve, sampled ten times finer than the search does
double bodySwing(const double d0, const double th0, const JoinChoice & c)
{
  const JoinQuintic f(-std::tan(th0) * c.D / d0, c.q);
  const double side = d0 < 0.0 ? -1.0 : 1.0;
  double swing = 0.0;
  for (int i = 0; i <= 600; ++i) {
    const double x = i / 600.0;
    swing = std::max(
      swing, outermost(side, d0 * f.n(x), std::atan(d0 * f.n1(x) / c.D)) - outermost(side, d0, th0));
  }
  return swing;
}
}  // namespace

// the customer of 2026-12-30, 14:50: 0.36 m outside the lane, pointing 10.93 deg away. Turning back takes the axle 0.10 m farther
// out at the tightest curve; the body gets no farther out than it stands
TEST(JoinCurve, TheCustomerOf1450HasAWayOut)
{
  EXPECT_EQ(found(-1.99, rad(-10.93), std::nullopt), 0) << "asked of the axle: what the car answered";
  EXPECT_EQ(found(-1.99, rad(-10.93), BODY), 5);
}

// the same place after the operator had turned the robot toward the lane: the car found a way at every length
TEST(JoinCurve, TheSamePlaceTurnedTowardTheLane)
{
  EXPECT_EQ(found(-2.00, rad(5.87), std::nullopt), 7);
  EXPECT_EQ(found(-2.00, rad(5.87), BODY), 7);
}

// no curve takes the body more than the room farther out than it stands, over the whole way (0.003: the search samples the curve
// at 61 places and allows 0.001 m)
TEST(JoinCurve, TheBodyStaysInTheRoom)
{
  for (const double d0 : {-2.5, -1.99, -1.70, -1.50}) {
    for (double deg = 0.0; deg <= 40.0; deg += 0.5) {
      for (const double D : lengths(d0)) {
        const auto c = chooseJoin(d0, rad(-deg), D, KAPPA, ROOM, BODY);
        if (c.ok) {
          EXPECT_LE(bodySwing(d0, rad(-deg), c), ROOM + 0.003) << d0 << " m, " << deg << " deg away, " << D << " m";
        }
      }
    }
  }
}

// a start that stands straight or points toward the lane needs no room outward: whom it is asked of changes nothing
TEST(JoinCurve, TowardTheLaneNothingMoves)
{
  for (const double d0 : {-2.5, -1.99, -1.50}) {
    for (double deg = 0.0; deg <= 40.0; deg += 1.0) {
      for (const double D : lengths(d0)) {
        const auto axle = chooseJoin(d0, rad(deg), D, KAPPA, ROOM), body = chooseJoin(d0, rad(deg), D, KAPPA, ROOM, BODY);
        EXPECT_EQ(axle.ok, body.ok) << d0 << " m, " << deg << " deg, " << D << " m";
        EXPECT_DOUBLE_EQ(axle.q, body.q) << d0 << " m, " << deg << " deg, " << D << " m";
      }
    }
  }
}

// too far turned away: no curve within the curvature keeps the body in the room
TEST(JoinCurve, TwentyFiveDegreesAwayStaysRefused)
{
  EXPECT_EQ(found(-1.99, rad(-25.0), BODY), 0);
}

// whom the room is asked of, right of the lane: the body when its outermost corner reaches over the edge, the axle when it is inside
TEST(JoinCurve, WhomTheRoomIsAskedOf)
{
  const auto outside = roomToTheRight(rad(-10.93), -0.36, BODY);
  EXPECT_TRUE(outside.body.has_value());
  EXPECT_DOUBLE_EQ(outside.room, 0.05);
  // 0.07 m beside a straight body, but the front corner is 0.16 m over the edge
  const auto corner_out = roomToTheRight(rad(-10.93), 0.4105 + 0.07, BODY);
  EXPECT_TRUE(corner_out.body.has_value());
  EXPECT_DOUBLE_EQ(corner_out.room, 0.05);
  const auto inside = roomToTheRight(rad(-10.93), 0.4105 + 0.30, BODY);
  EXPECT_FALSE(inside.body.has_value());
  EXPECT_NEAR(inside.room, 0.30, 1e-12);
  const auto straight = roomToTheRight(0.0, 0.4105 + 0.02, BODY);
  EXPECT_FALSE(straight.body.has_value());
  EXPECT_DOUBLE_EQ(straight.room, 0.05);
}

// more room never means fewer ways
TEST(JoinCurve, MoreRoomNeverMeansFewerWays)
{
  for (double deg = 0.0; deg <= 18.0; deg += 1.0) {
    bool before = false;
    for (double to_edge = -0.5; to_edge <= 1.2; to_edge += 0.01) {
      const auto q = roomToTheRight(rad(-deg), to_edge, BODY);
      bool any = false;
      for (const double D : lengths(-1.7)) any = any || chooseJoin(-1.7, rad(-deg), D, KAPPA, q.room, q.body).ok;
      EXPECT_TRUE(any || !before) << deg << " deg away, " << to_edge << " m from the edge";
      before = any;
    }
  }
}

// left and right are mirror images
TEST(JoinCurve, LeftMirrorsRight)
{
  for (const double deg : {-10.93, -4.7, 0.0, 5.87}) {
    for (const double D : lengths(1.99)) {
      const auto right = chooseJoin(-1.99, rad(deg), D, KAPPA, ROOM, BODY);
      const auto left = chooseJoin(1.99, rad(-deg), D, KAPPA, ROOM, BODY);
      EXPECT_EQ(right.ok, left.ok) << deg << " deg, " << D << " m";
      EXPECT_DOUBLE_EQ(right.q, left.q) << deg << " deg, " << D << " m";
    }
  }
}

// GOLDEN: the answers of the function of 2026-12-30 (f61ab3622), room asked of the axle; they must not move
struct Golden
{
  double d0, deg, room, D, q, kappa;
  bool ok;
};
#include "join_curve_golden.inc"
TEST(JoinCurve, AskedOfTheAxleNothingMoves)
{
  for (const auto & g : GOLDEN) {
    const auto c = chooseJoin(g.d0, rad(g.deg), g.D, KAPPA, g.room);
    EXPECT_EQ(c.ok, g.ok) << g.d0 << " m, " << g.deg << " deg, room " << g.room << ", " << g.D << " m";
    if (c.ok && g.ok) {
      EXPECT_DOUBLE_EQ(c.q, g.q) << g.d0 << " m, " << g.deg << " deg, room " << g.room << ", " << g.D << " m";
      EXPECT_NEAR(c.kappa_max, g.kappa, 1e-12);
    }
  }
}

}  // namespace autoware::behavior_path_planner
