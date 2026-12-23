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

#include "autoware/behavior_path_lane_change_module/decision/across.hpp"
#include "autoware/behavior_path_lane_change_module/decision/side_ramp.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <functional>
#include <iterator>
#include <map>
#include <ostream>
#include <string>
#include <vector>

namespace decision = autoware::behavior_path_planner::lane_change::decision;
using decision::Across;
using decision::AcrossAnswer;
using decision::Answer;
using decision::EgoAcross;
using decision::FilteredCar;
using decision::SideRamp;
using decision::SideRampLimits;
using Cars = std::map<std::string, FilteredCar>;

namespace autoware::behavior_path_planner::lane_change::decision
{
// the word for an answer in a failure, not its number
static void PrintTo(const Answer answer, std::ostream * os)
{
  *os << (answer == Answer::yes ? "yes" : answer == Answer::stay ? "stay" : "no");
}
}  // namespace autoware::behavior_path_planner::lane_change::decision

namespace
{
constexpr double lane_width = 3.1;
constexpr double half_width = 0.65;
constexpr double front = 1.25;
constexpr double rear = 0.35;
constexpr double car_length = 4.5;
constexpr double car_width = 1.9;
const decision::AcrossParameters parameters;
const SideRampLimits stay_limits{0.8, 3.0, 0.2, 4.0, 0.0, 0.0, 0.04, 0.0};
const SideRampLimits finish_limits{0.7, 1.5, 0.2, 6.0, 0.0, 3.0, 0.04, 0.0};
const SideRampLimits firm_limits{1.5, 4.0, 0.2, 4.0, 1.5, 0.0, 0.04, 0.0};

FilteredCar car_at(const double x, const double speed, const double lateral)
{
  FilteredCar car;
  car.x = x;
  car.speed = speed;
  car.lateral = lateral;
  car.length = car_length;
  car.width = car_width;
  car.known_for = 3.0;
  return car;
}

/// It cannot get out of there while the car is beside.
void stays_at(EgoAcross & ego, const double lateral)
{
  ego.lateral_staying = [lateral](double, bool, double, double) { return lateral; };
}

/// over the line, on the way to the centre of the target lane: 0.1 m sideways per metre
EgoAcross crossing(const double lateral, const double speed = 5.5)
{
  EgoAcross ego{speed, lateral, half_width, front, rear, {}, {}};
  ego.lateral_ahead = [lateral](const double ahead) {
    return std::min(lane_width, lateral + 0.1 * ahead);
  };
  stays_at(ego, lateral);
  return ego;
}

/// where the middle of a car is that leaves this much room to the robot at `ego_lateral`
double lateral_with_room(const double ego_lateral, const double room)
{
  return ego_lateral + half_width + room + car_width / 2.0;
}

/// in the target lane, so many metres behind the robot's rear bumper
FilteredCar car_behind(const double gap, const double speed)
{
  return car_at(-rear - gap - car_length / 2.0, speed, lane_width);
}

AcrossAnswer ask(const Cars & cars, const EgoAcross & ego)
{
  return Across{}.ask(cars, ego, parameters);
}

/// The robot waits already for the car "a", which passed with 1.3 m of room up to now.
Across waiting_for_a(const EgoAcross & ego)
{
  Across across;
  const double stays = ego.lateral_staying(ego.lateral, false, 0.0, 0.0);
  const auto car = car_at(-2.0, ego.speed + 3.0, lateral_with_room(stays, 1.3));
  EXPECT_EQ(across.ask({{"a", car}}, ego, parameters).answer, Answer::stay);
  return across;
}
}  // namespace

// The cases of the running changes that went wrong.

TEST(Across, itStaysForACarHalfInTheLaneBeyond)
{
  // 13:38:44 on 20 December: 42 km/h, half in the target lane and half in the one beyond
  const Cars cars{{"294", car_at(-16.0, 11.7, 1.5 * lane_width)}};
  const auto answer = ask(cars, crossing(1.3));
  ASSERT_EQ(answer.answer, Answer::stay);
  EXPECT_EQ(answer.car, "294");
  const double room = 1.5 * lane_width - car_width / 2.0 - (*answer.place + half_width);
  EXPECT_NEAR(room, parameters.side_room, 1e-9);
  EXPECT_GE(room, 1.18);  // measured that day, when the robot turned back
}

TEST(Across, aCarInTheMiddleOfTheLaneBeyondIsNoReasonToWait)
{
  const Cars cars{{"far", car_at(-16.0, 11.7, 2.0 * lane_width)}};
  EXPECT_EQ(ask(cars, crossing(1.3)).answer, Answer::yes);
}

TEST(Across, aCarThatCanFollowGentlyIsNotWaitedFor)
{
  // 22 December, 13:40 in the simulator: 18.5 m behind and 5 m/s faster, slowing down all the time.
  // The robot rolled on across the line for 9 s and had no road left for its second change.
  const auto ego = crossing(1.3, 2.25);
  auto car = car_at(-rear - 18.5 - car_length / 2.0, 7.3, 1.5 * lane_width);
  EXPECT_EQ(ask({{"a", car}}, ego).answer, Answer::yes);
  // nearer it has to brake more than at the start of a change: it passes
  car.x += 5.0;
  EXPECT_EQ(ask({{"a", car}}, ego).answer, Answer::stay);
  // the robot waits for it, and it has dropped back: 9.3 m behind, 2.1 m/s faster
  auto across = waiting_for_a(ego);
  car = car_at(-rear - 9.3 - car_length / 2.0, 4.35, 1.5 * lane_width);
  car.acceleration = -0.8;
  EXPECT_EQ(across.ask({{"a", car}}, ego, parameters).answer, Answer::yes);
}

TEST(Across, aCarThatIsPastOrTooFarBehindIsNoReasonToWait)
{
  const double on_line = 1.5 * lane_width;
  EXPECT_EQ(ask({{"past", car_at(8.0, 11.7, on_line)}}, crossing(1.3)).answer, Answer::yes);
  EXPECT_EQ(ask({{"later", car_at(-60.0, 11.7, on_line)}}, crossing(1.3)).answer, Answer::yes);
}

TEST(Across, aCarThatComesInIsTakenAtItsPlaceBesideTheRobot)
{
  auto car = car_at(-16.0, 11.7, 1.95 * lane_width);
  EXPECT_EQ(ask({{"in", car}}, crossing(1.3)).answer, Answer::yes);
  car.lateral_speed = -0.6;
  EXPECT_EQ(ask({{"in", car}}, crossing(1.3)).answer, Answer::stay);
}

TEST(Across, aCarItWaitsForIsWaitedForWhateverItsSpeedDoes)
{
  // it slows down beside the robot: the robot does not go on into its side
  const auto ego = crossing(1.3);
  const double on_line = 1.5 * lane_width;
  auto across = waiting_for_a(ego);
  EXPECT_EQ(across.ask({{"a", car_at(0.5, 5.0, on_line)}}, ego, parameters).answer, Answer::stay);
  // past, or back behind and no longer faster: the change goes on
  EXPECT_EQ(across.ask({{"a", car_at(5.0, 5.0, on_line)}}, ego, parameters).answer, Answer::yes);
  across = waiting_for_a(ego);
  EXPECT_EQ(across.ask({{"a", car_at(-5.0, 5.0, on_line)}}, ego, parameters).answer, Answer::yes);
}

TEST(Across, aCarThatBrakesBehindTheRobotLetsItIn)
{
  // 16:27 in the simulator: it braked from 28 to 16 km/h behind the robot, which stayed half in the
  // lane until the car had finished braking. The car speeded up again and drove into its side.
  const auto ego = crossing(1.63, 3.55);
  const double lateral = 1.65 + 3.0;
  auto car = car_at(-rear - 5.3 - car_length / 2.0, 6.3, lateral);
  EXPECT_EQ(ask({{"a", car}}, ego).answer, Answer::stay);
  car.acceleration = -2.0;
  EXPECT_EQ(ask({{"a", car}}, ego).answer, Answer::yes);
  // One it waited for may let go of the brake and pass: the robot goes on now, 0.9 m farther, and
  // keeps the least room to it until it no longer comes closer.
  const auto lets_in = waiting_for_a(ego).ask({{"a", car}}, ego, parameters);
  EXPECT_TRUE(lets_in.is_let_in());
  EXPECT_NEAR(
    lateral - car_width / 2.0 - *lets_in.place - half_width, parameters.least_room, 1e-9);
  EXPECT_GT(*lets_in.place, ego.lateral + 0.9);
  car.speed = ego.speed;
  EXPECT_EQ(waiting_for_a(ego).ask({{"a", car}}, ego, parameters).answer, Answer::yes);
  // not hard enough: it is beside the robot before it is as slow as the robot
  car.speed = 9.0;
  EXPECT_EQ(waiting_for_a(ego).ask({{"a", car}}, ego, parameters).answer, Answer::stay);
  // beside the robot already
  car = car_at(-1.0, 6.3, lateral);
  car.acceleration = -2.0;
  EXPECT_EQ(waiting_for_a(ego).ask({{"a", car}}, ego, parameters).answer, Answer::stay);
}

TEST(Across, aTouchOfTheBrakesDoesNotLetTheRobotIn)
{
  auto ego = crossing(1.63, 3.55);
  const double lateral = 1.65 + 3.0;
  auto car = car_at(-rear - 8.0 - car_length / 2.0, 7.5, lateral);
  // 3.95 m/s faster and braking with 2 m/s2: that would have to last for 2 s
  car.acceleration = -2.0;
  EXPECT_EQ(ask({{"touch", car}}, ego).answer, Answer::stay);
  // the robot brakes for the same queue: the car behind does not drop back
  car = car_at(-rear - 5.3 - car_length / 2.0, 6.3, lateral);
  car.acceleration = -2.0;
  EXPECT_EQ(ask({{"queue", car}}, ego).answer, Answer::yes);
  ego.acceleration = -1.0;
  EXPECT_EQ(ask({{"queue", car}}, ego).answer, Answer::stay);
}

TEST(Across, aCarStaysTheOneItWaitsForUntilItIsPast)
{
  const auto ego = crossing(1.3);
  const auto close = car_at(-10.0, 12.0, lateral_with_room(1.3, 0.4));
  EXPECT_NE(ask({{"a", close}}, ego).answer, Answer::stay);  // too little room for a new one
  auto across = waiting_for_a(ego);
  EXPECT_EQ(across.ask({{"a", close}}, ego, parameters).answer, Answer::stay);
  // it brakes for a moment, the change goes on, and it comes on: still the same car
  auto brakes = close;
  brakes.speed = 5.0;
  EXPECT_EQ(across.ask({{"a", brakes}}, ego, parameters).answer, Answer::yes);
  EXPECT_EQ(across.ask({{"a", close}}, ego, parameters).answer, Answer::stay);
  // it was past: whoever comes from behind now is a new one
  EXPECT_EQ(
    across.ask({{"a", car_at(8.0, 9.0, close.lateral)}}, ego, parameters).answer, Answer::yes);
  EXPECT_NE(across.ask({{"a", close}}, ego, parameters).answer, Answer::stay);
}

TEST(Across, aCarItWaitsForIsWaitedForAlsoWhenItComesCloser)
{
  // over_line in the simulator: 1 m to the robot and moving over. The hold let go of it for 0.4 s,
  // and the robot went on toward the car that then passed.
  const auto ego = crossing(1.3);
  auto car = car_at(-10.0, 9.0, lateral_with_room(1.3, 1.0));
  car.lateral_speed = -0.8;
  EXPECT_NE(ask({{"a", car}}, ego).answer, Answer::stay);
  auto across = waiting_for_a(ego);
  EXPECT_EQ(across.ask({{"a", car}}, ego, parameters).answer, Answer::stay);
  // once it is behind the robot it does not pass beside it: it can only follow
  car.lateral = 1.3 + 0.5;
  EXPECT_EQ(across.ask({{"a", car}}, ego, parameters).answer, Answer::yes);
}

TEST(Across, aCarThatPressesInBesideTheRobotIsADanger)
{
  const auto ego = crossing(1.3);
  auto across = waiting_for_a(ego);
  auto car = car_at(0.5, 6.5, lateral_with_room(1.3, 0.5));
  EXPECT_EQ(across.ask({{"a", car}}, ego, parameters).answer, Answer::stay);
  car.lateral -= 0.4;  // 0.1 m left: the robot does not go on, and may go back
  const auto answer = across.ask({{"a", car}}, ego, parameters);
  EXPECT_EQ(answer.answer, Answer::no);
  EXPECT_TRUE(answer.is_danger);
  EXPECT_EQ(answer.car, "a");
}

TEST(Across, aFewCentimetresDoNotEndTheWaitRightBeforeTheCarIsBeside)
{
  // 14:38:50 in the simulator: 0.65 m to a car that is beside the robot in 0.4 s and drifts by 0.1
  // m/s
  const auto ego = crossing(1.75, 3.3);
  auto car = car_at(-rear - 3.4 - car_length / 2.0, 8.8, lateral_with_room(1.75, 0.65));
  car.lateral_speed = -0.1;
  car.acceleration = -0.6;
  EXPECT_EQ(waiting_for_a(ego).ask({{"a", car}}, ego, parameters).answer, Answer::stay);
  // with time to go back it does not begin to wait with so little room
  car.x -= 15.0;
  EXPECT_NE(ask({{"a", car}}, ego).answer, Answer::stay);
}

TEST(Across, aCarThatStopsBesideTheRobotLetsItIn)
{
  // both would wait for each other: the robot goes on past it with the room it keeps to parked cars
  const auto ego = crossing(1.3);
  const double lateral = lateral_with_room(1.3, 0.45);
  const auto passing = waiting_for_a(ego).ask({{"a", car_at(0.5, 7.0, lateral)}}, ego, parameters);
  const auto standing = waiting_for_a(ego).ask({{"a", car_at(0.5, 0.0, lateral)}}, ego, parameters);
  ASSERT_EQ(passing.answer, Answer::stay);
  ASSERT_EQ(standing.answer, Answer::stay);
  EXPECT_FALSE(passing.is_let_in());
  EXPECT_TRUE(standing.is_let_in());
  EXPECT_LT(*passing.place, ego.lateral);
  EXPECT_DOUBLE_EQ(*standing.place, ego.lateral);  // it does not go back from a car that stands
  // when finishing leaves that room the change goes on
  const double beside_centre = lateral_with_room(lane_width, 0.6);
  EXPECT_EQ(ask({{"a", car_at(0.5, 0.0, beside_centre)}}, ego).answer, Answer::yes);
  EXPECT_EQ(ask({{"a", car_at(0.5, 7.0, beside_centre)}}, ego).answer, Answer::stay);
}

TEST(Across, theRoomIsLookedAtWhereTheRobotIsWhenTheCarIsBeside)
{
  // 1.3 m now, but the move that runs carries the robot 0.4 m closer until then
  const Cars cars{{"car", car_at(-10.0, 9.0, lateral_with_room(1.3, 1.3))}};
  auto ego = crossing(1.3);
  EXPECT_EQ(ask(cars, ego).answer, Answer::stay);
  stays_at(ego, 1.7);
  EXPECT_EQ(ask(cars, ego).answer, Answer::no);
  // with less than 0.5 m it cannot pass: it follows
  stays_at(ego, 2.2);
  EXPECT_EQ(ask(cars, ego).answer, Answer::yes);
}

TEST(Across, itDoesNotStayWithLittleRoomWhenItCouldGoBack)
{
  // 16:27 in the simulator: just over the line, a car 8 m behind and 6 m/s faster. The robot stayed
  // with 0.65 m, the car came closer on its way and passed at 0.31 m.
  auto ego = crossing(1.28, 3.3);
  stays_at(ego, 1.64);
  const auto car = car_at(-rear - 8.15 - car_length / 2.0, 9.4, lateral_with_room(1.64, 0.65));
  const auto answer = ask({{"a", car}}, ego);
  EXPECT_EQ(answer.answer, Answer::no);
  EXPECT_TRUE(answer.is_danger);
  // it waits for this car already: going back right before the car is beside helps nobody
  EXPECT_EQ(waiting_for_a(ego).ask({{"a", car}}, ego, parameters).answer, Answer::stay);
}

// What the one measure says about the rest.

TEST(Across, fromOneMetreOnItIsEnoughToStay)
{
  // Ahmed's labels of 22 December: 47 m behind and half in the lane, room for 1.1 m where the move
  // can end: "go", "commit while monitoring him". 6 m behind and room for 0.98 m: back was right.
  auto ego = crossing(2.09, 5.2);
  stays_at(ego, 2.24);
  const auto far = car_at(-rear - 47.0 - car_length / 2.0, 15.0, lateral_with_room(2.24, 1.09));
  EXPECT_EQ(ask({{"a", far}}, ego).answer, Answer::stay);
  ego = crossing(1.4, 3.3);
  stays_at(ego, 1.7);
  const auto near = car_at(-rear - 6.4 - car_length / 2.0, 7.9, lateral_with_room(1.7, 0.98));
  EXPECT_EQ(ask({{"a", near}}, ego).answer, Answer::no);
}

TEST(Across, aCarThatKeepsPaceBesideIsWaitedFor)
{
  const auto answer =
    ask({{"beside", car_at(0.0, 5.5, lateral_with_room(1.3, 1.4))}}, crossing(1.3));
  EXPECT_EQ(answer.answer, Answer::stay);
  EXPECT_NEAR(answer.room, 1.4, 1e-9);
}

TEST(Across, aCarThatCannotPassMayHaveToBrakeALittle)
{
  // 3.5 m/s faster: after 0.7 s it has 3 m to get as slow as the robot 1 m behind it
  const auto brakes_with = [](const double brake) {
    const double closing = 3.5;
    const double room = closing * closing / (2.0 * brake);
    return car_behind(
      room + parameters.follower_gap + closing * parameters.follower_reaction_time, 5.5 + closing);
  };
  EXPECT_EQ(ask({{"behind", brakes_with(2.0)}}, crossing(1.3)).answer, Answer::yes);
  EXPECT_EQ(ask({{"behind", brakes_with(2.9)}}, crossing(1.3)).answer, Answer::yes);
  // 2.1 m/s2 keep it from touching the robot: it is a no, but not a danger
  auto answer = ask({{"behind", brakes_with(3.2)}}, crossing(1.3));
  EXPECT_EQ(answer.answer, Answer::no);
  EXPECT_NEAR(answer.brake, 3.2, 1e-6);
  EXPECT_FALSE(answer.is_danger);
  // 1.2 m to stay behind, 2.2 m until it touches: 2.8 m/s2
  answer = ask({{"behind", brakes_with(5.1)}}, crossing(1.3));
  EXPECT_EQ(answer.answer, Answer::no);
  EXPECT_TRUE(answer.is_danger);
}

TEST(Across, aCarBesideWithoutRoomIsADanger)
{
  const auto answer =
    ask({{"beside", car_at(0.0, 5.5, lateral_with_room(1.3, 0.1))}}, crossing(1.3));
  EXPECT_EQ(answer.answer, Answer::no);
  EXPECT_TRUE(answer.is_danger);
  EXPECT_EQ(answer.car, "beside");
}

TEST(Across, aCarThatComesTowardTheRobotInTheTargetLaneIsANo)
{
  EXPECT_EQ(ask({{"wrong way", car_at(40.0, -5.0, lane_width)}}, crossing(1.3)).answer, Answer::no);
  // in the lane beyond it passes with room
  EXPECT_EQ(
    ask({{"other side", car_at(40.0, -5.0, 2.0 * lane_width)}}, crossing(1.3)).answer, Answer::yes);
}

TEST(Across, theOtherDirectionOfTheRoadIsNoReasonToGoBack)
{
  // 12:03 on 17 December in the simulator: 1.2 m across, a car came by on the other carriageway at
  // 66 km/h, 20 m to the left. Where the target lane bends its way seemed to lead to the robot: "a
  // car comes toward the robot", the change was taken back and missed.
  auto car = car_at(38.0, -18.0, -7.0);
  car.lateral_speed = 3.0;
  EXPECT_EQ(ask({{"a", car}}, crossing(1.2)).answer, Answer::yes);
  car.lateral = lane_width;  // in the target lane it is one
  car.lateral_speed = 0.0;
  EXPECT_EQ(ask({{"a", car}}, crossing(1.2)).answer, Answer::no);
}

TEST(Across, whatIsAheadIsNeverANo)
{
  // the change goes on and stops behind it
  for (const double speed : {0.0, 2.0, 5.5, 12.0}) {
    EXPECT_EQ(ask({{"ahead", car_at(12.0, speed, lane_width)}}, crossing(1.3)).answer, Answer::yes)
      << speed;
  }
}

TEST(Across, aCarThatStandsCloseAheadIsNotANoEither)
{
  // the robot has stopped behind it with 0.8 m between the bumpers
  const auto close = car_at(front + 0.8 + car_length / 2.0, 0.0, lane_width);
  EXPECT_NE(ask({{"ahead", close}}, crossing(1.3, 0.0)).answer, Answer::no);
}

TEST(Across, aCarThatPassesInTheLaneTheRobotLeavesIsNoReasonToWait)
{
  // the robot moves away from it: 0.7 m between the two now, 1.5 m in the end
  for (const double x : {-6.0, 0.0}) {
    EXPECT_EQ(ask({{"follower", car_at(x, 9.0, 0.0)}}, crossing(2.3)).answer, Answer::yes) << x;
  }
}

TEST(Across, aCarThatSwingsAroundTheRobotOnTheSideItLeavesIsNoReasonToWait)
{
  // 13:40 in the simulator, build k28: the car that had let the robot in went around it on the left,
  // half a metre of its body still in the target lane. It was "a car beside presses in", and the
  // robot, 3.16 of 3.17 m across, stayed "across the lanes" until the end.
  for (const double lateral : {1.9, 3.0}) {
    for (const double x : {-3.5, -1.0, 1.0}) {
      auto car = car_at(x, 4.6, lateral - half_width - 0.5 - car_width / 2.0);
      car.in_target_lane = true;
      car.lateral_speed = -0.4;
      EXPECT_EQ(ask({{"a", car}}, crossing(lateral, 1.2)).answer, Answer::yes) << lateral << " " << x;
      // back toward the robot it counts, and so does one behind whose way the robot is in
      car.lateral_speed = 0.6;
      EXPECT_NE(ask({{"a", car}}, crossing(lateral, 1.2)).answer, Answer::yes) << lateral << " " << x;
    }
    auto follower = car_at(-rear - 1.5 - car_length / 2.0, 4.6, lateral - 0.3);
    follower.in_target_lane = true;
    EXPECT_EQ(ask({{"a", follower}}, crossing(lateral, 1.2)).answer, Answer::no) << lateral;
  }
}

TEST(Across, aFollowerThatSwingsOutToPassIsNotSkipped)
{
  // 7 m behind at 8 m/s, still in the lane the robot leaves, and on its way into the target lane
  auto car = car_at(-rear - 7.0 - car_length / 2.0, 8.0, 0.6);
  EXPECT_EQ(ask({{"a", car}}, crossing(1.5, 3.0)).answer, Answer::yes);
  car.lateral_speed = 0.6;  // slower to the side than the robot: it was skipped to the end
  const auto answer = ask({{"a", car}}, crossing(1.5, 3.0));
  EXPECT_EQ(answer.answer, Answer::no);
  EXPECT_GT(answer.brake, parameters.follower_brake);
}

TEST(Across, aFarCarCountsOnceTheTrackerKnowsIt)
{
  auto car = car_at(-20.0, 16.0, lane_width);
  EXPECT_EQ(ask({{"a", car}}, crossing(1.3)).answer, Answer::no);
  car.known_for = 0.1;
  EXPECT_EQ(ask({{"a", car}}, crossing(1.3)).answer, Answer::yes);
  car.x = -8.0;  // near it counts at once
  EXPECT_EQ(ask({{"a", car}}, crossing(1.3)).answer, Answer::no);
}

TEST(Across, somebodyFarBehindInTheWonLaneFollows)
{
  // 16:14 on 22 December in the simulator: the robot stayed across for 14 s, its whole body in the
  // new lane, for a bicycle 37 m behind at 23 km/h
  using decision::can_follow_gently;
  EXPECT_TRUE(can_follow_gently(36.9, 6.4, 3.5, parameters));
  EXPECT_TRUE(can_follow_gently(15.2, 3.9, 1.8, parameters));
  EXPECT_FALSE(can_follow_gently(4.0, 6.4, 3.5, parameters));  // it may come beside
  EXPECT_FALSE(can_follow_gently(-0.5, 2.0, 3.5, parameters));  // it is beside
}

TEST(Across, inItsNewLaneACarBehindIsAnOrdinaryFollower)
{
  // 13:40 in the simulator: 3.05 of 3.19 m across, and a car came up behind. It was a no, the
  // robot stayed "across the lanes" in the middle of its new lane, and the change never ended.
  auto ego = crossing(lane_width - 0.14, 1.3);
  const auto car = car_behind(2.3, 3.5);
  EXPECT_EQ(ask({{"a", car}}, ego).answer, Answer::no);
  ego.is_in_target_lane = true;
  EXPECT_EQ(ask({{"a", car}}, ego).answer, Answer::yes);
  // one that rides on the line beyond still needs its room
  ego = crossing(2.1, 1.3);
  ego.is_in_target_lane = true;
  const auto rides = car_at(-8.0, 6.0, lateral_with_room(2.1, 0.7));
  EXPECT_EQ(ask({{"a", rides}}, ego).answer, Answer::no);
}

TEST(Across, aStayAndANoAlwaysSayWhy)
{
  const auto ego = crossing(1.3);
  using decision::AcrossWhy;
  EXPECT_EQ(ask({{"a", car_at(-16.0, 11.7, 1.5 * lane_width)}}, ego).why, AcrossWhy::passes);
  EXPECT_EQ(
    ask({{"a", car_at(-10.0, 9.0, lateral_with_room(1.3, 0.8))}}, ego).why,
    AcrossWhy::passes_closely);
  EXPECT_EQ(ask({{"a", car_behind(3.0, 9.0)}}, ego).why, AcrossWhy::cannot_brake);
  EXPECT_EQ(
    ask({{"a", car_at(0.0, 5.5, lateral_with_room(1.3, 0.1))}}, ego).why, AcrossWhy::presses_in);
  EXPECT_EQ(ask({{"a", car_at(40.0, -5.0, lane_width)}}, ego).why, AcrossWhy::comes_toward);
  EXPECT_EQ(ask({}, ego).why, AcrossWhy::none);
}

TEST(Across, aCarComesTowardTheRobotWhenItsPlacesSaySo)
{
  // 19:40 in the simulator, a track of the car's own record: three rows in half a second, 11.5 m
  // ahead in the target lane. Its direction was the wrong way round at first, it drove away. The
  // robot stood across the lanes for 1.9 s, and the car behind it touched it.
  using decision::AcrossWhy;
  struct Row
  {
    double time;
    double moved;  // [m] along the road
    double speed;  // [m/s] as reported
  };
  constexpr double dt = 0.1;
  const auto ego = crossing(1.4, 1.5);
  // the answers from the first cycle on, as the tracker repeats its last row until the next one
  const auto answers = [&](const std::vector<Row> & rows, const double x, const double until) {
    decision::CarFilter filter;
    std::vector<AcrossWhy> whys;
    for (double time = 0.0; time < until; time += dt) {
      std::vector<decision::ObservedCar> seen;
      const auto next =
        std::find_if(rows.begin(), rows.end(), [&](const Row & row) { return row.time > time; });
      if (time <= rows.back().time + dt) {
        const auto & row = *std::prev(next);
        const double place = x + row.moved - ego.speed * time;
        seen.push_back({"a", place, lane_width, row.speed, car_length, car_width});
      }
      filter.update(time, lane_width, seen, ego.speed);
      whys.push_back(ask(filter.cars(), ego).why);
    }
    return whys;
  };
  for (const auto why :
       answers({{0.0, 0.0, 0.0}, {0.23, -0.29, -3.3}, {0.52, 0.78, 3.5}}, 13.7, 1.6)) {
    EXPECT_EQ(why, AcrossWhy::none);
  }
  // reported the wrong way round to its end: still it drives away
  for (const auto why :
       answers({{0.0, 0.0, -3.5}, {0.2, 0.7, -3.5}, {0.4, 1.4, -3.5}}, 13.7, 1.4)) {
    EXPECT_EQ(why, AcrossWhy::none);
  }
  // who really comes is judged from the first cycle on, as before
  for (const double speed : {2.0, 4.0, 8.0}) {
    std::vector<Row> rows;
    for (double time = 0.0; time < 1.0; time += dt) rows.push_back({time, -speed * time, -speed});
    const auto whys = answers(rows, 11.0, 0.7);
    // farther than 10 m and new: 0.3 s, as for every car
    for (std::size_t i = 3; i < whys.size(); ++i) {
      EXPECT_EQ(whys.at(i), AcrossWhy::comes_toward) << speed << " m/s, cycle " << i;
    }
    EXPECT_EQ(answers(rows, 9.0, 0.15).front(), AcrossWhy::comes_toward) << speed;
  }
}

TEST(Across, withoutCarsItFinishes)
{
  EXPECT_EQ(ask({}, crossing(1.3)).answer, Answer::yes);
}

TEST(Across, theTightestOfTheCarsCountsAndANoCountsMost)
{
  const auto ego = crossing(1.3);
  const auto wide = car_at(-6.0, 9.0, lateral_with_room(1.3, 1.6));
  const auto tight = car_at(-14.0, 11.0, lateral_with_room(1.3, 1.3));
  const auto presses = car_at(0.0, 5.5, lateral_with_room(1.3, 0.1));
  for (const bool is_first : {true, false}) {  // whatever the tracker calls them
    const std::string one = is_first ? "a" : "c";
    const std::string other = is_first ? "c" : "a";
    auto answer = ask({{one, wide}, {other, tight}}, ego);
    EXPECT_EQ(answer.answer, Answer::stay);
    EXPECT_EQ(answer.car, other);
    answer = ask({{one, presses}, {other, tight}}, ego);
    EXPECT_EQ(answer.answer, Answer::no);
    EXPECT_EQ(answer.car, one);
  }
}

TEST(Across, itStillWaitsForTheCarBesideWhenAnotherOneComesUp)
{
  // one has stopped beside the robot and leaves 0.4 m, the next one comes up behind it
  const auto ego = crossing(1.3, 2.0);
  const auto stands = car_at(-1.0, 0.0, lateral_with_room(1.3, 0.4));
  const auto comes = car_at(-14.0, 6.0, lateral_with_room(1.3, 1.3));
  auto across = waiting_for_a(ego);
  EXPECT_EQ(across.ask({{"a", stands}}, ego, parameters).answer, Answer::stay);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(across.ask({{"a", stands}, {"b", comes}}, ego, parameters).answer, Answer::stay) << i;
  }
}

TEST(Across, aDangerIsOneWhateverTheTrackerCallsTheCar)
{
  // One has crept up to 1.75 m, 1 m/s faster. The other would have to brake with 3.6 m/s2 not to
  // touch the robot.
  const auto creeps = car_behind(1.75, 6.5);
  const auto fast = car_behind(14.6, 13.5);
  EXPECT_FALSE(ask({{"a", creeps}}, crossing(1.3)).is_danger);
  EXPECT_TRUE(ask({{"a", fast}}, crossing(1.3)).is_danger);
  EXPECT_TRUE(ask({{"a", fast}, {"b", creeps}}, crossing(1.3)).is_danger);
  EXPECT_TRUE(ask({{"a", creeps}, {"b", fast}}, crossing(1.3)).is_danger);
}

TEST(Across, itIsSlowerOnlyWhenTheChangeWouldEndTooLate)
{
  using decision::speed_to_finish_before;
  EXPECT_FALSE(speed_to_finish_before(30.0, 9.0, 3.0).has_value());
  EXPECT_FALSE(speed_to_finish_before(9.0, 9.0, 3.0).has_value());  // just in time
  ASSERT_TRUE(speed_to_finish_before(7.0, 9.0, 3.0).has_value());
  EXPECT_DOUBLE_EQ(*speed_to_finish_before(7.0, 9.0, 3.0), 2.0);
  EXPECT_DOUBLE_EQ(*speed_to_finish_before(2.0, 9.0, 3.0), 1.5);
  EXPECT_FALSE(speed_to_finish_before(0.5, 9.0, 3.0).has_value());  // it is lost
}

// The answer moves the robot, and the robot changes the answer: driven in a closed loop.

namespace
{
/// [m] across: the robot goes no farther back than this for a passing car's room.
double keeps_at(const double lateral)
{
  constexpr double line = lane_width / 2.0;
  return lateral - half_width >= line ? line + half_width : line - half_width;
}
constexpr double inside_own_lane = lane_width / 2.0 - half_width;

/// The robot on its way across, on a ramp as the module draws it.
struct Driven
{
  double least_room{1e3};  ///< [m] between the two while the car is beside the robot
  bool was_no{false};
  double farthest_back{1e3};  ///< [m] across the lanes
};

/// `drive` moves the car for a cycle. The own lane is free, or not.
Driven drive_past(
  Across across, SideRamp ramp, const double ego_speed, FilteredCar car,
  const std::function<void(double time, FilteredCar & car)> & drive, const bool is_free = true)
{
  constexpr double cycle = 0.1;
  Driven driven;
  double station = 0.0;
  for (double time = 0.0; car.x < 4.0 && time < 20.0; time += cycle) {
    drive(time, car);
    car.x += (car.speed - ego_speed) * cycle;
    car.lateral += car.lateral_speed * cycle;
    station += ego_speed * cycle;
    const auto now = ramp.at(station);
    const auto staying = [&](const double place, const bool firmly) {
      auto stays = ramp;
      stays.aim(
        station, std::min(place, ramp.target()), ego_speed, firmly ? firm_limits : stay_limits);
      return stays;
    };
    auto ego = crossing(now.offset, ego_speed);
    ego.keeps = keeps_at(now.offset);
    if (is_free) ego.evades_to = inside_own_lane;
    ego.lateral_staying = [&](
                            const double place, const bool firmly, const double from,
                            const double to) {
      const auto stays = staying(place, firmly);
      double farthest = stays.at(station + from).offset;
      for (double s = from; s < to; s += 0.5) {
        farthest = std::max(farthest, stays.at(station + s).offset);
      }
      return farthest;
    };
    const auto answer = across.ask({{"a", car}}, ego, parameters);
    driven.was_no = driven.was_no || answer.answer == Answer::no;
    if (answer.answer == Answer::yes) {
      ramp.aim(station, lane_width, ego_speed, finish_limits);
    } else if (answer.place) {
      ramp = staying(*answer.place, answer.is_evading);
    }
    driven.farthest_back = std::min(driven.farthest_back, ramp.at(station).offset);
    if (car.x + car.length / 2.0 < -rear || car.x - car.length / 2.0 > front) continue;
    driven.least_room =
      std::min(driven.least_room, car.lateral - car.width / 2.0 - now.offset - half_width);
  }
  return driven;
}

/// The robot stays at 1.3 m already.
double least_room_when_it_passes(
  const double ego_speed, const FilteredCar & car,
  const std::function<void(double time, FilteredCar & car)> & drive)
{
  constexpr double at = 1.3;
  SideRamp ramp;
  ramp.start(0.0, {at, 0.0, 0.0});
  ramp.aim(0.0, at, ego_speed, stay_limits);
  return drive_past(waiting_for_a(crossing(at, ego_speed)), ramp, ego_speed, car, drive).least_room;
}

/// It brakes with 3.5 m/s2 after half a second, for so long, and comes on.
std::function<void(double, FilteredCar &)> brakes_for(
  const double seconds, const double first_speed)
{
  constexpr double braking = 3.5;
  return [seconds, first_speed](const double time, FilteredCar & car) {
    const double lost = braking * std::clamp(time - 0.5, 0.0, seconds);
    car.speed = first_speed - lost;
    // the filter's slope over 1 s goes on after the brake is released
    car.acceleration = braking * std::clamp(time - 1.5, 0.0, seconds) - lost;
  };
}
}  // namespace

TEST(Across, whoBrakesForAMomentStillGetsItsRoom)
{
  // The robot used to let go of it as if it braked on, and then took it for a new car without room.
  for (const double from : {-8.0, -7.0, -6.0, -5.0}) {
    auto motorcycle = car_at(from, 5.0, 0.0);
    motorcycle.length = 2.0;
    motorcycle.width = 0.8;
    motorcycle.lateral = 1.3 + half_width + 0.55 + motorcycle.width / 2.0;
    EXPECT_GT(least_room_when_it_passes(2.5, motorcycle, brakes_for(0.3, 5.0)), 0.4) << from;
  }
  // a longer brake: it has to be remembered until it comes on
  const auto car = car_at(-11.0, 8.5, lateral_with_room(1.3, 0.55));
  EXPECT_GT(least_room_when_it_passes(4.0, car, brakes_for(0.8, 8.5)), 0.4);
}

TEST(Across, itEasesBackToThePlaceThatLeavesTheRoom)
{
  // farpass and farpass_in in the simulator, build k30: 2 m across and moving over at 0.5 m/s, a car
  // comes from 52 m behind at 54 km/h, half in the target lane. The move ended 2.5 m across. The
  // robot stood there for 5 s, 0.4 m too far out, and the car passed at 0.89 and 0.46 m.
  constexpr double ego_speed = 5.56;
  SideRamp ramp;
  ramp.start(0.0, {1.99, 0.09, 0.0});
  ramp.aim(0.0, lane_width, ego_speed, finish_limits);
  ASSERT_GT(ramp.soonest_end(0.0, ego_speed, stay_limits), 2.2);
  auto car = car_at(-rear - 52.6 - car_length / 2.0, 15.0, lateral_with_room(2.1, 1.25));
  const auto keeps_on = [](double, FilteredCar &) {};
  auto driven = drive_past(Across{}, ramp, ego_speed, car, keeps_on);
  EXPECT_FALSE(driven.was_no);
  EXPECT_GT(driven.least_room, 1.2);
  // so near that the robot cannot be back in time: a no, and it goes there all the same
  car.x = -rear - 14.0 - car_length / 2.0;
  driven = drive_past(Across{}, ramp, ego_speed, car, keeps_on);
  EXPECT_TRUE(driven.was_no);
  EXPECT_GT(driven.least_room, 0.75);
}

TEST(Across, aLaneThatIsWonIsNotGivenBackForRoom)
{
  // Ahmed, 22 December 16:11:31: "we were already well in the lane he was too far". trip_drift in
  // the simulator, build k31: 3.26 of 3.30 m across the robot eased back for a car, as far as the
  // line, and stood between the lanes.
  auto ego = crossing(lane_width - 0.1);
  ego.is_in_target_lane = true;
  ego.keeps = keeps_at(ego.lateral);
  ego.evades_to = inside_own_lane;
  ego.lateral_staying = [](const double place, bool, double, double) { return place; };
  const auto rides = [&](const double room) {
    return car_at(-14.0, 12.0, lateral_with_room(ego.keeps, room));
  };
  // on the line beyond: it gets what the target lane leaves, not more
  const auto answer = ask({{"a", rides(0.9)}}, ego);
  ASSERT_TRUE(answer.place.has_value());
  EXPECT_DOUBLE_EQ(*answer.place, ego.keeps);
  EXPECT_FALSE(answer.is_evading);
  EXPECT_NEAR(answer.room, 0.9, 1e-9);
  // who comes from behind in that lane follows
  EXPECT_EQ(ask({{"a", car_behind(31.0, 14.0)}}, ego).answer, Answer::yes);
}

TEST(Across, onlyToAvoidATouchItLeavesALaneThatIsWon)
{
  auto ego = crossing(lane_width - 0.6);
  ego.keeps = keeps_at(ego.lateral);
  ego.lateral_staying = [](const double place, bool, double, double) { return place; };
  const auto car = car_at(-14.0, 12.0, lateral_with_room(ego.keeps, 0.3));
  auto answer = ask({{"a", car}}, ego);
  EXPECT_DOUBLE_EQ(*answer.place, ego.keeps);  // somebody is in its own lane
  EXPECT_FALSE(answer.is_evading);
  ego.evades_to = inside_own_lane;
  answer = ask({{"a", car}}, ego);
  EXPECT_TRUE(answer.is_evading);
  // no farther than it takes: for its whole room the robot would be back in its own lane (13:40)
  EXPECT_NEAR(*answer.place, ego.keeps + 0.3 - parameters.least_room, 1e-9);
}

TEST(Across, itMovesAwayFromACarThatSwingsIn)
{
  // farpass_in, build k30: a car half in the target lane at 54 km/h swings 1.1 m toward the robot
  // when it is 13 m behind. The robot held its place, 2.45 m across, and was touched.
  constexpr double ego_speed = 5.56;
  constexpr double swing = 1.1;  // [m] in one second
  SideRamp ramp;
  ramp.start(0.0, {1.97, 0.09, 0.0});
  ramp.aim(0.0, lane_width, ego_speed, finish_limits);
  const auto car = car_at(-rear - 45.0 - car_length / 2.0, 15.0, lateral_with_room(2.1, 1.25));
  const auto swings_in_at = [&](const double begin) {
    return [=](const double time, FilteredCar & car) {
      // the filter sees the side speed 0.6 s later; the car moves all the same
      const bool is_swinging = time >= begin && time < begin + 1.0;
      if (is_swinging) car.lateral -= swing * 0.1;
      car.lateral_speed = time >= begin + 0.6 && time < begin + 1.3 ? -swing : 0.0;
      if (car.lateral_speed < 0.0) car.lateral += swing * 0.1;  // drive_past moves it by that
    };
  };
  constexpr double beside_at = 45.0 / (15.0 - ego_speed);
  // it would be 0.15 m at the place that left 1.25 m before the swing
  for (const auto & [before, room] :
       {std::pair{2.0, 0.7}, std::pair{1.4, 0.35}, std::pair{1.0, 0.2}}) {
    const auto driven =
      drive_past(Across{}, ramp, ego_speed, car, swings_in_at(beside_at - before));
    EXPECT_GT(driven.least_room, room) << before;
    EXPECT_GE(driven.farthest_back, inside_own_lane - 0.05) << before;
  }
}
