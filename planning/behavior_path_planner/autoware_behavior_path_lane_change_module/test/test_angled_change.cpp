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
#include "autoware/behavior_path_lane_change_module/decision/angled_change.hpp"

#include <gtest/gtest.h>

#include <limits>

using autoware::behavior_path_planner::lane_change::decision::ShiftShape;
using autoware::behavior_path_planner::lane_change::decision::time_until_inside;

namespace
{
constexpr double body_width = 0.8;
}

TEST(AngledChange, isInsideBeforeTheShiftIsOver)
{
  // 3.1 m at jerk 1 and acceleration 1 take 4.65 s to be straight again
  const double inside = time_until_inside({3.1, 1.0, 1.0}, body_width);
  EXPECT_GT(inside, 2.33);  // half of the shift
  EXPECT_LT(inside, 3.3);
}

TEST(AngledChange, aWiderBodyNeedsLonger)
{
  EXPECT_GT(time_until_inside({3.1, 1.0, 1.0}, 1.8), time_until_inside({3.1, 1.0, 1.0}, 0.8));
}

TEST(AngledChange, isNeverLongerThanTheWholeShift)
{
  // the body fills the lane: it is inside when the shift is over
  const double inside = time_until_inside({3.1, 1.0, 1.0}, 2.9);
  EXPECT_GT(inside, 4.2);
  EXPECT_LT(inside, 4.7);
}

TEST(AngledChange, softJerkHasNoConstantPart)
{
  EXPECT_LT(time_until_inside({1.0, 0.5, 1.0}, 0.4), 4.0);
}

TEST(AngledChange, nothingToShift)
{
  EXPECT_EQ(time_until_inside({0.0, 1.0, 1.0}, body_width), std::numeric_limits<double>::max());
}
