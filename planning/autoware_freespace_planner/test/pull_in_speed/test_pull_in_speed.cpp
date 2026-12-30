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

// How fast it rolls while it pulls in. The lidars cannot tell a child from a post: so near anything on the map it goes slowly, whether the
// list of objects knows it or not (T-2119_corner_points, 2026-12-30: past somebody who was not in the list at 0.23 m with 0.61 m/s).
// In a program of its own, with the car's own parking switches: they are read once per process (see CMakeLists.txt).

#include "../place_along_lane/lane_fixture.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;
using autoware_planning_msgs::msg::TrajectoryPoint;

class TestPullInSpeed : public TestFreespacePlanner
{
protected:
  static constexpr double top = 1.0;         // [m/s] of the plan, and of the move ahead
  static constexpr double backwards = 0.35;  // [m/s] pull_in.fastest_backwards_mps
  static constexpr double slowest = 0.28;    // [m/s]
  static constexpr double half_width = 0.41, nose = 1.25, tail = 0.35;  // [m] of the body
  static constexpr double thing_x = stop_x + 4.05;                      // beside the move ahead, 2.8 m before the nose
  static constexpr double thing_y = lane_y + 0.75;                      // 0.29 m beside the body when it passes: the plan is free with it

  void SetUp() override
  {
    TestFreespacePlanner::SetUp();
    set_map(false, false, true);
    stops_at_once();
    arrive();
  }
  void one_cycle(const Pose & robot = pose_at(stop_x, lane_y, 0.0)) { cycle_with(parking(true), robot); }
  // it has found its place with nothing round it, stands at its stop and begins the move ahead
  void begins_the_move_ahead()
  {
    for (int i = 0; i < 20 && !said_to_move(); ++i) one_cycle();
    ASSERT_TRUE(said_to_move());
    ASSERT_GT(speed_out(said().points.front()), 0.0);
  }
  // ... stands at the turning point and begins the reverse
  void begins_the_reverse()
  {
    ASSERT_NO_FATAL_FAILURE(begins_the_move_ahead());
    turning_point_ = turning_point();
    for (int i = 0; i < 20 && !(said_to_move() && speed_out(said().points.front()) < 0.0); ++i) one_cycle(turning_point_);
    ASSERT_TRUE(said_to_move());
    ASSERT_LT(speed_out(said().points.front()), 0.0);
  }
  static double speed_out(const TrajectoryPoint & p) { return p.longitudinal_velocity_mps; }
  static double speed(const TrajectoryPoint & p) { return std::abs(speed_out(p)); }
  // the points of the piece that moves; what is published behind its end has no speed
  static std::vector<TrajectoryPoint> moving(const Trajectory & piece)
  {
    const auto end = std::find_if(piece.points.begin(), piece.points.end(), [](const auto & p) { return speed(p) == 0.0; });
    return {piece.points.begin(), end};
  }
  double slowest_said() const
  {
    double v = 9.0;
    for (const auto & p : moving(said())) v = std::min(v, speed(p));
    return v;
  }
  // At every point it is no faster than the room, in metres, wherever it can be until it stands: 0.5 s until the brake, then 0.6 m/s2.
  // And not slower than that and `most` ask for. (The robot stands on its plan)
  void expect_as_fast_as_there_is_room(const double most) const
  {
    const auto piece = moving(said());
    ASSERT_GT(piece.size(), 10u);
    auto on = piece;
    on.push_back(said().points.at(piece.size()));  // its end
    std::vector<double> room;
    for (const auto & p : on) room.push_back(room_at(p.pose));
    const auto fits = [&](const size_t i, const double v) {
      double d = 0.0;
      for (size_t j = i; j < on.size() && d <= 0.5 * v + v * v / 1.2; ++j) {
        if (v > std::max(slowest, room[j])) return false;
        if (j + 1 < on.size()) d += autoware_utils::calc_distance2d(on[j], on[j + 1]);
      }
      return true;
    };
    for (size_t i = 0; i < piece.size(); ++i) {
      const double v = speed(piece[i]);
      EXPECT_TRUE(fits(i, v - 0.01)) << i << ": " << v << " m/s, " << room[i] << " m of room";
      EXPECT_TRUE(v > most - 0.01 || !fits(i, v + 0.06)) << i << ": only " << v << " m/s, " << room[i] << " m of room";
    }
  }

  Pose turning_point_;
};

TEST_F(TestPullInSpeed, SlowlyPastAThingBesideItsWay)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_move_ahead());
  EXPECT_NEAR(slowest_said(), top, 0.01);  // nothing there yet
  occupy(thing_x, thing_y);                // nobody in the list of objects
  one_cycle();
  ASSERT_TRUE(said_to_move());
  EXPECT_NEAR(slowest_said(), 0.29, 0.02);
  EXPECT_NEAR(speed(said().points.front()), top, 0.01);  // it stands long before
  expect_as_fast_as_there_is_room(top);
}

// Somebody who steps behind the tail without looking is touched at about the speed it backs up with: at a customer it asks for 0.35 m/s
// at most (Ahmed, 2026-12-30). The move ahead before it and the plan itself keep theirs
TEST_F(TestPullInSpeed, BacksUpSlowlyWithNothingRoundIt)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_move_ahead());
  for (const auto & p : moving(said())) EXPECT_NEAR(speed_out(p), top, 0.01);
  ASSERT_NO_FATAL_FAILURE(begins_the_reverse());
  const auto piece = moving(said());
  ASSERT_GT(piece.size(), 10u);
  for (const auto & p : piece) EXPECT_NEAR(speed_out(p), -backwards, 1e-3);
  EXPECT_NEAR(fastest_planned_in_reverse(), top, 0.01);
}

// what stands behind its place: the lower of the two speeds counts. (How long before it is near: SpeedByRoom in test_room.cpp)
TEST_F(TestPullInSpeed, SlowerStillNearWhatStandsBehindItsTail)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_reverse());
  const auto its_place = place();
  for (double y = -0.4; y < 0.45; y += resolution) {
    occupy(its_place.position.x - tail - 0.3, its_place.position.y + y);
  }
  one_cycle(turning_point_);
  ASSERT_TRUE(said_to_move());
  const double at_the_end = room_at(its_place);
  ASSERT_LT(at_the_end, 0.31);
  EXPECT_NEAR(slowest_said(), std::max(at_the_end, slowest), 0.02);
  EXPECT_NEAR(speed(said().points.front()), backwards, 1e-3);
  expect_as_fast_as_there_is_room(backwards);
}

// one cell there and gone from map to map
TEST_F(TestPullInSpeed, AThingThatFlickersMakesNoJerks)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_move_ahead());
  occupy(thing_x, thing_y);
  one_cycle();
  const auto with = said();
  EXPECT_NEAR(slowest_said(), 0.29, 0.02);
  for (int i = 0; i < 6; ++i) {
    clear();
    if (i % 2) occupy(thing_x, thing_y);
    one_cycle();
    ASSERT_EQ(said().points.size(), with.points.size());
    for (size_t k = 0; k < with.points.size(); ++k) {
      EXPECT_NEAR(speed(said().points[k]), speed(with.points[k]), 0.01) << i << " " << k;
    }
  }
  clear();  // gone for good: as fast as ever after a second
  rclcpp::sleep_for(std::chrono::milliseconds(1100));
  one_cycle();
  EXPECT_NEAR(slowest_said(), top, 0.01);
}

// Somebody so near that the way is blocked: it waits. The lidars lose him for a moment, the way is free: it goes on, but not at full speed
TEST_F(TestPullInSpeed, WhoWasTooNearAMomentAgoIsNotForgotten)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_move_ahead());
  occupy(thing_x, lane_y + 0.55);
  for (int i = 0; i < 4; ++i) {
    one_cycle();
    EXPECT_TRUE(said_a_plan());
    EXPECT_FALSE(said_to_move()) << i;
  }
  clear();
  one_cycle();
  ASSERT_TRUE(said_to_move());
  EXPECT_NEAR(slowest_said(), slowest, 0.01);
  rclcpp::sleep_for(std::chrono::milliseconds(1100));
  one_cycle();
  EXPECT_NEAR(slowest_said(), top, 0.01);
}

// The vehicle is not exactly on its plan (up to 0.3 m beside it were measured): the room beside the vehicle counts, not that beside the plan
TEST_F(TestPullInSpeed, TheRoomBesideWhereItReallyIs)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_move_ahead());
  occupy(thing_x, lane_y + 0.95);  // 0.49 m beside the plan's body
  const auto speed_beside_it = [&](const double left) {  // from the vehicle on, not where it has been
    const double x = thing_x - 0.45;
    rclcpp::sleep_for(std::chrono::milliseconds(1100));
    one_cycle(pose_at(x, lane_y + left, 0.0));
    EXPECT_TRUE(said_to_move());
    double v = 9.0;
    for (const auto & p : moving(said())) {
      if (p.pose.position.x > x - 0.05) v = std::min(v, speed(p));
    }
    return v;
  };
  EXPECT_NEAR(speed_beside_it(0.0), 0.49, 0.03);
  EXPECT_NEAR(speed_beside_it(0.15), 0.34, 0.03);
  EXPECT_NEAR(speed_beside_it(-0.15), 0.49, 0.03);  // on the far side: the controller takes it back onto its plan
}

// ... nor when it takes another way: its place is taken, somebody stands close before its nose and is lost just when the new way begins
TEST_F(TestPullInSpeed, WhoStandsThereWhenAnotherWayIsTakenIsNotForgotten)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_reverse());
  const auto first = place();
  occupy(first.position.x + 0.45, first.position.y);
  const double before_its_nose = turning_point_.position.x + nose + 0.3;
  occupy(before_its_nose, turning_point_.position.y);
  const double room = room_at(turning_point_);
  ASSERT_LT(room, 0.31);  // or `backwards` alone would be slow enough
  for (int i = 0; i < 150 && autoware_utils::calc_distance2d(place(), first) < 0.3; ++i) one_cycle(turning_point_);
  ASSERT_GT(autoware_utils::calc_distance2d(place(), first), 0.3);
  at(grid_, before_its_nose, turning_point_.position.y) = 0;
  one_cycle(turning_point_);
  ASSERT_TRUE(said_to_move());
  EXPECT_NEAR(speed(said().points.front()), std::max(room, slowest), 0.02);
}

// a person the list knows has 0.45 m more round them on the map (expand_person_size). (Green on the version before, too)
TEST_F(TestPullInSpeed, BesideAKnownPersonNoFasterThanBefore)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_move_ahead());
  const double y = lane_y + half_width + 0.9 + 0.3;  // 0.9 m between the bodies when it passes
  PredictedObject person;
  person.classification.resize(1);
  person.classification[0].label = ObjectClassification::PEDESTRIAN;
  person.classification[0].probability = 0.9;
  person.kinematics.initial_pose_with_covariance.pose = pose_at(thing_x, y, 0.0);
  person.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  person.shape.dimensions.x = person.shape.dimensions.y = 0.6;
  put(person, false);
  for (double dx = -0.75; dx < 0.8; dx += resolution) {
    for (double dy = -0.75; dy < 0.8; dy += resolution) occupy(thing_x + dx, y + dy);
  }
  one_cycle();
  ASSERT_TRUE(said_to_move());
  int beside = 0;
  for (const auto & p : moving(said())) {
    if (p.pose.position.x + nose < thing_x || p.pose.position.x - tail > thing_x) continue;
    EXPECT_LE(speed(p), 0.5);
    ++beside;
  }
  EXPECT_GE(beside, 10);
}

// Parking at home stays as it is (Ahmed, 2026-12-29), also when the vehicle has just pulled in somewhere. (Green on the version before, too)
TEST_F(TestPullInSpeed, NoOtherParkingMoveIsSlower)
{
  ASSERT_NO_FATAL_FAILURE(begins_the_move_ahead());
  occupy(stop_x - 3.0, lane_y + 0.85);
  auto order = parking(false);
  order.activating_scenarios.resize(1);  // a parking move that is no pull-in
  for (int i = 0; i < 5 && !(i > 0 && said_to_move()); ++i) cycle_with(order, pose_at(stop_x - 6.0, lane_y, 0.0));
  ASSERT_TRUE(said_to_move());
  double least_room = 9.0;
  const auto piece = moving(said());
  for (const auto & p : piece) {
    least_room = std::min(least_room, room_at(p.pose));
    EXPECT_NEAR(speed(p), speed(piece.front()), 1e-6);
  }
  EXPECT_LT(least_room, 0.8);

  // nor when it backs up
  clear();
  new_route();
  order = parking(false);
  order.activating_scenarios.resize(1);
  for (int i = 0; i < 5 && !(i > 0 && said_to_move()); ++i) cycle_with(order, pose_at(stop_x + 4.0, lane_y, 0.0));
  ASSERT_TRUE(said_to_move());
  for (const auto & p : moving(said())) EXPECT_LT(speed_out(p), -(top - 0.01));
}
