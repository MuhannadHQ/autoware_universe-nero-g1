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

#include "autoware/costmap_generator/utils/measured_ground.hpp"
#include "made_up_ground.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace autoware::costmap_generator
{
using test::crop_box;
using test::index;
using test::kerb;
using test::maximum_height;
using test::nothing;
using test::street;
using test::window;

class MeasuredGroundTest : public ::testing::Test
{
protected:
  MeasuredGroundTest() { ground_.move_to(window); }

  void moments(const int n, const std::vector<LidarScan> & scans)
  {
    for (int i = 0; i < n; ++i) ground_.add(scans, now_ += MeasuredGround::period);
  }

  // over the line y = -3 m, half a metre to both sides, at x = 0.55 m
  int closed()
  {
    return count([this](const int k) { return ground_.closed(k); });
  }
  int unknown()
  {
    return count([this](const int k) { return ground_.unknown(k); });
  }
  int seen()
  {
    return count([this](const int k) { return ground_.seen(k); });
  }

  template <class F>
  int count(F && f)
  {
    int n = 0;
    for (int j = 0; j < 10; ++j) n += f(index(ground_.window(), 0.55, -3.45 + 0.1 * j)) ? 1 : 0;
    return n;
  }

  double now_{1.8e9};
  MeasuredGround ground_{crop_box, maximum_height};
  const LidarScan level_ = street(kerb(-3.0, 0.0));
  const LidarScan kerb_ = street(kerb(-3.0, 0.12));
  const LidarScan hole_ = street(kerb(-3.0, 0.12, 0.15));
};

TEST_F(MeasuredGroundTest, threeMomentsOfSix)
{
  EXPECT_EQ(seen(), 0);
  moments(2, {kerb_});
  EXPECT_EQ(closed() + seen(), 0);
  moments(1, {kerb_});
  EXPECT_GE(closed(), 1);
  EXPECT_GE(seen(), 5);

  ground_.forget();
  EXPECT_EQ(closed() + seen(), 0);
  moments(6, {level_});
  EXPECT_EQ(seen(), 10);
  moments(2, {kerb_});  // a leg that passes
  moments(6, {level_});
  EXPECT_EQ(closed(), 0);
}

TEST_F(MeasuredGroundTest, closedUntilBothSidesAreMeasuredLevel)
{
  moments(6, {kerb_});
  const int edge = closed();
  ASSERT_GE(edge, 1);
  // the pavement goes out of sight, then all of it: the blind ring beside the vehicle
  moments(10, {street([](double, double y) { return y < -2.7 ? nothing : 0.0F; })});
  EXPECT_EQ(closed(), edge);
  moments(10, {LidarScan{}});
  EXPECT_EQ(closed(), edge);
  // what stood there has gone
  moments(2, {level_});
  EXPECT_EQ(closed(), edge);
  moments(1, {level_});
  EXPECT_EQ(closed(), 0);
  // while it is in sight: not before the last step is six moments old
  moments(6, {kerb_});
  moments(5, {level_});
  EXPECT_EQ(closed(), edge);
  moments(1, {level_});
  EXPECT_EQ(closed(), 0);
}

TEST_F(MeasuredGroundTest, notKnownUntilBothSidesAreMeasuredLevel)
{
  moments(6, {level_});
  ASSERT_EQ(seen(), 10);
  moments(2, {hole_});
  EXPECT_EQ(unknown(), 0);
  moments(1, {hole_});
  const int hole = unknown();
  ASSERT_GE(hole, 1);
  EXPECT_LE(seen(), 10 - hole);
  moments(10, {street([](double, double y) { return y < -2.7 ? nothing : 0.0F; })});
  EXPECT_EQ(unknown(), hole);
  moments(2, {level_});
  EXPECT_EQ(unknown(), hole);
  moments(1, {level_});
  EXPECT_EQ(unknown(), 0);
  EXPECT_EQ(seen(), 10);
}

TEST_F(MeasuredGroundTest, aLidarThatSawOneSideSaysNothingAgainstTheOneThatSawBoth)
{
  // the other one has a return on the street up to the edge and over it
  moments(6, {street([](double, double y) { return y < -3.1 ? nothing : 0.0F; }), hole_});
  EXPECT_GE(unknown(), 1);
}

TEST_F(MeasuredGroundTest, twoLidarsWhoseHeightsDiffer)
{
  // the same level street, for the one 0.12 m higher than for the other
  const auto higher = street(kerb(0.0, 0.12));
  moments(6, {level_, higher});
  EXPECT_EQ(closed() + unknown(), 0);
  EXPECT_EQ(seen(), 10);
}

TEST_F(MeasuredGroundTest, theOrderOfTheLidarsSaysNothing)
{
  // A ridge 0.1 m wide: one lidar measures it from the ground before it, the other from the ground behind it, which
  // lies 5 cm lower. And a hole: the other one measures its edges farther apart and the step higher.
  const auto before = street([](double, double y) { return y > -3.0 ? 0.0F : y > -3.1 ? 0.2F : nothing; });
  const auto behind =
    street([](double, double y) { return y > -3.0 ? nothing : y > -3.1 ? 0.2F : -0.05F; });
  const auto wide_hole = street([](double, double y) {
    return y > -2.95 ? 0.0F : y > -3.35 ? nothing : 0.16F;
  });
  // later there is level ground, but not as far as the lower side of the ridge or the far side of the wide hole
  const auto not_far = street([](double, double y) { return y > -3.1 ? 0.0F : nothing; });

  MeasuredGround other{crop_box, maximum_height};
  other.move_to(window);
  const auto both_orders = [&](const int n, const LidarScan & a, const LidarScan & b) {
    int differ = 0;
    for (int i = 0; i < n; ++i) {
      moments(1, {a, b});
      other.add({b, a}, now_);
      for (int k = 0; k < window.size(); ++k) {
        differ += ground_.closed(k) != other.closed(k) || ground_.unknown(k) != other.unknown(k) ||
                  ground_.seen(k) != other.seen(k);
      }
    }
    return differ;
  };
  EXPECT_EQ(both_orders(6, before, behind), 0);
  const int ridge = closed();
  ASSERT_GE(ridge, 1);
  EXPECT_EQ(both_orders(10, not_far, not_far), 0);
  EXPECT_EQ(closed(), ridge);  // its lower side has not been measured again

  ground_.forget();
  other.forget();
  EXPECT_EQ(both_orders(6, hole_, wide_hole), 0);
  const int hole = unknown();
  ASSERT_GE(hole, 1);
  EXPECT_EQ(both_orders(10, not_far, not_far), 0);
  EXPECT_GE(unknown(), 1);
}

TEST_F(MeasuredGroundTest, everythingStaysOnItsPlaceWhenTheWindowMoves)
{
  moments(6, {kerb_});
  const int before = closed();
  const int seen_before = seen();
  auto moved = window;
  moved.i0 += 13;
  moved.j0 -= 7;
  moved.nj += 5;
  ground_.move_to(moved);
  EXPECT_EQ(closed(), before);
  EXPECT_EQ(seen(), seen_before);
  moments(6, {level_});  // the low side of every step has moved with it
  EXPECT_EQ(closed(), 0);

  moments(6, {hole_});
  ASSERT_GE(unknown(), 1);
  auto away = window;
  away.i0 += 500;
  ground_.move_to(away);
  ground_.move_to(window);
  EXPECT_EQ(closed() + unknown() + seen(), 0);
}

TEST_F(MeasuredGroundTest, placedWhereTheVehicleWas)
{
  // it drives 0.4 m ahead and turns while the same kerb is measured
  for (int n = 0; n < 6; ++n) {
    auto scan = kerb_;
    scan.x = 0.08 * n;
    scan.yaw = 0.02 * n;
    const double c = std::cos(scan.yaw);
    const double s = std::sin(scan.yaw);
    for (auto & r : scan.returns) {
      const double x = r.x - scan.x;
      const double y = r.y - scan.y;
      r.x = static_cast<float>(c * x + s * y);
      r.y = static_cast<float>(-s * x + c * y);
    }
    moments(1, {scan});
  }
  const int turning = closed();
  ground_.forget();
  moments(6, {kerb_});
  EXPECT_EQ(turning, closed());
}

TEST_F(MeasuredGroundTest, withoutScansNothingIsSeen)
{
  moments(6, {kerb_});
  const int edge = closed();
  ASSERT_GE(seen(), 5);
  ground_.silence();
  EXPECT_EQ(seen(), 0);
  EXPECT_EQ(closed(), edge);
  // as if it began anew, also when the clock was set back meanwhile
  now_ -= 100.0;
  moments(2, {level_});
  EXPECT_EQ(seen(), 0);
  moments(1, {level_});
  EXPECT_EQ(seen(), 10);
}

TEST_F(MeasuredGroundTest, aMomentThatDidNotComeCountsAsNothingMeasured)
{
  moments(3, {level_});
  ASSERT_EQ(seen(), 10);
  now_ += 3 * MeasuredGround::period;  // the next is the seventh: of the last six, two and itself
  moments(1, {level_});
  EXPECT_EQ(seen(), 10);
  now_ += 3 * MeasuredGround::period;
  moments(1, {level_});
  EXPECT_EQ(seen(), 0);
}
}  // namespace autoware::costmap_generator
