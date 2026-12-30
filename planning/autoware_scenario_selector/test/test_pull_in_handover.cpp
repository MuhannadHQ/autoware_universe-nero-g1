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

// Who drives at a customer: lane driving to the stop, then the parking planner pulls in beside the
// lane. Only over the topics, as on the vehicle.

#include "autoware/scenario_selector/node.hpp"

#include <autoware/freespace_planner/ends_with_pull_in.hpp>

#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_utils/geometry/geometry.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/utility/Utilities.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

using autoware::scenario_selector::ScenarioSelectorNode;
using autoware_adapi_v1_msgs::msg::OperationModeState;
using autoware_internal_planning_msgs::msg::Scenario;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::Trajectory;

namespace
{
constexpr double lane_y = 20.0;  // [m] a lane along +x, 3 m to either side
constexpr double goal_x = 60.0;  // [m]
geometry_msgs::msg::Pose pose_at(const double x, const double y)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation.w = 1.0;
  return p;
}
}  // namespace

class TestPullInHandover : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    auto options = rclcpp::NodeOptions{};
    options.append_parameter_override("update_rate", 10.0);
    options.append_parameter_override("th_max_message_delay_sec", 1.0);
    options.append_parameter_override("th_arrived_distance_m", 1.0);
    options.append_parameter_override("th_stopped_time_sec", 1.0);
    options.append_parameter_override("th_stopped_velocity_mps", 0.01);
    options.append_parameter_override("enable_mode_switching", true);
    node_ = std::make_shared<ScenarioSelectorNode>(options);
    helper_ = std::make_shared<rclcpp::Node>("vehicle");
    const auto latched = rclcpp::QoS{1}.transient_local();
    map_pub_ = helper_->create_publisher<autoware_map_msgs::msg::LaneletMapBin>(
      "input/lanelet_map", latched);
    route_pub_ = helper_->create_publisher<LaneletRoute>("input/route", latched);
    mode_pub_ =
      helper_->create_publisher<OperationModeState>("input/operation_mode_state", latched);
    odom_pub_ = helper_->create_publisher<nav_msgs::msg::Odometry>("input/odometry", 100);
    lane_pub_ = helper_->create_publisher<Trajectory>("input/lane_driving/trajectory", 1);
    parking_pub_ = helper_->create_publisher<Trajectory>("input/parking/trajectory", 1);
    done_pub_ = helper_->create_publisher<std_msgs::msg::String>("input/parking/completed", 1);
    scenario_sub_ = helper_->create_subscription<Scenario>(
      "output/scenario", 1, [this](const Scenario & s) {
        namespace parking_task = autoware::freespace_planner::parking_task;
        scenario_ = s.current_scenario;
        ordered_ = parking_task::ordered(s);
        pulling_in_ = ordered_ == parking_task::pull_in(route_);
        done_ = parking_task::is_done(s, ordered_);
      });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(helper_);
    OperationModeState mode;
    mode.mode = OperationModeState::AUTONOMOUS;
    mode.is_autoware_control_enabled = true;
    mode_pub_->publish(mode);
  }
  void TearDown() override
  {
    executor_ = nullptr;
    node_ = nullptr;
    helper_ = nullptr;
    rclcpp::shutdown();
  }

  // the street, with or without a parking lot at the customer, and the route that ends there. home_x: it
  // begins in the vehicle's spot at home, right of the lane in a parking lot of the map
  void route_to_customer(const bool lot, const std::optional<double> home_x = std::nullopt)
  {
    const auto point = [](const double x, const double y) {
      return lanelet::Point3d(lanelet::utils::getId(), x, y, 0.0);
    };
    lanelet::Lanelet lane(
      100,
      lanelet::LineString3d(
        lanelet::utils::getId(), {point(0.0, lane_y + 3.0), point(100.0, lane_y + 3.0)}),
      lanelet::LineString3d(
        lanelet::utils::getId(), {point(0.0, lane_y - 3.0), point(100.0, lane_y - 3.0)}));
    for (const auto & a : std::vector<std::pair<std::string, std::string>>{
           {"type", "lanelet"},
           {"subtype", "road"},
           {"location", "urban"},
           {"one_way", "yes"},
           {"participant:vehicle", "yes"},
           {"speed_limit", "20"}}) {
      lane.attributes()[a.first] = a.second;
    }
    auto map = std::make_shared<lanelet::LaneletMap>();
    map->add(lane);
    if (lot) {
      lanelet::Polygon3d area(
        lanelet::utils::getId(),
        {point(goal_x - 15.0, lane_y - 6.0), point(goal_x + 15.0, lane_y - 6.0),
         point(goal_x + 15.0, lane_y + 3.0), point(goal_x - 15.0, lane_y + 3.0)});
      area.attributes()["type"] = "parking_lot";
      map->add(area);
    }
    if (home_x) {
      lanelet::Polygon3d home(
        lanelet::utils::getId(),
        {point(*home_x - 4.0, lane_y - 9.0), point(*home_x + 4.0, lane_y - 9.0),
         point(*home_x + 4.0, lane_y - 3.5), point(*home_x - 4.0, lane_y - 3.5)});
      home.attributes()["type"] = "parking_lot";
      map->add(home);
    }
    autoware_map_msgs::msg::LaneletMapBin bin;
    lanelet::utils::conversion::toBinMsg(map, &bin);
    bin.header.frame_id = "map";
    map_pub_->publish(bin);
    LaneletRoute route;
    route.header.frame_id = "map";
    route.header.stamp = helper_->now();
    route.start_pose = home_x ? pose_at(*home_x, lane_y - 6.0) : pose_at(5.0, lane_y);
    route.goal_pose = pose_at(goal_x, lane_y);
    route.uuid.uuid[0] = ++routes_;
    autoware_planning_msgs::msg::LaneletSegment segment;
    segment.preferred_primitive.id = 100;
    segment.preferred_primitive.primitive_type = "lane";
    segment.primitives.push_back(segment.preferred_primitive);
    route.segments.push_back(segment);
    route_ = route;
    route_pub_->publish(route);
  }

  // the robot at (x, y) for some seconds; the lane plan stops at `stop_x`. How long until the
  // scenario was `wanted`
  // (-1 = never)
  double hold(
    const double seconds, const double x, const double y, const double speed, const double stop_x,
    const std::string & wanted = "", const bool done = false)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const auto passed = [&]() {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };
    scenario_.clear();
    while (passed() < seconds) {
      nav_msgs::msg::Odometry odom;
      odom.header.frame_id = "map";
      odom.header.stamp = helper_->now();
      odom.pose.pose = pose_at(x, y);
      odom.twist.twist.linear.x = speed;
      odom_pub_->publish(odom);
      Trajectory lane, parking;
      lane.header = parking.header = odom.header;
      for (int i = 30; i >= 0; --i) {
        autoware_planning_msgs::msg::TrajectoryPoint p;
        p.pose = pose_at(stop_x - 0.5 * i, lane_y);
        p.longitudinal_velocity_mps = i == 0 ? 0.0 : 1.0;
        lane.points.push_back(p);
      }
      for (int i = 0; i < 5; ++i) {
        autoware_planning_msgs::msg::TrajectoryPoint p;
        p.pose = pose_at(x + 0.1 * i, y);
        parking.points.push_back(p);
      }
      lane_pub_->publish(lane);
      parking_pub_->publish(parking);
      std_msgs::msg::String completed;  // the parking planner: what it was ordered to do, once that is completed
      if (done) completed.data = answer_.empty() ? ordered_ : answer_;
      done_pub_->publish(completed);
      for (int i = 0; i < 5; ++i) {
        executor_->spin_some();
        rclcpp::sleep_for(std::chrono::milliseconds(10));
      }
      if (!wanted.empty() && scenario_ == wanted) return passed();
    }
    return wanted.empty() ? passed() : -1.0;
  }

  std::shared_ptr<ScenarioSelectorNode> node_;
  std::shared_ptr<rclcpp::Node> helper_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;  // (needs rclcpp::init)
  rclcpp::Publisher<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr map_pub_;
  rclcpp::Publisher<LaneletRoute>::SharedPtr route_pub_;
  rclcpp::Publisher<OperationModeState>::SharedPtr mode_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<Trajectory>::SharedPtr lane_pub_, parking_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr done_pub_;
  rclcpp::Subscription<Scenario>::SharedPtr scenario_sub_;
  std::string scenario_;
  std::string ordered_;      // the parking task it orders
  std::string answer_;       // the parking planner names this one instead
  bool pulling_in_ = false;  // ... is the pull-in of this route
  bool done_ = false;        // ... and is over
  LaneletRoute route_;
  uint8_t routes_ = 0;
};

TEST_F(TestPullInHandover, TheParkingPlannerTakesOverAtTheStopAndKeepsTheRobot)
{
  route_to_customer(true);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::LANEDRIVING);
  // within 3 s of standing: after that the bridge counts a robot in lane driving as arrived
  const double after = hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x, Scenario::PARKING);
  EXPECT_GE(after, 0.0);
  EXPECT_LT(after, 2.5);

  // past the place, still in the lane; then parked in it, which this wide lane covers too
  hold(1.5, goal_x + 6.0, lane_y, 0.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::PARKING);
  hold(2.5, goal_x, lane_y - 2.0, 0.0, goal_x, "", true);
  EXPECT_EQ(scenario_, Scenario::PARKING);
}

TEST_F(TestPullInHandover, WhileItRollsToTheStop)
{
  route_to_customer(true);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  const double after = hold(1.0, goal_x - 0.2, lane_y, 0.3, goal_x, Scenario::PARKING);
  EXPECT_GE(after, 0.0);
  EXPECT_LT(after, 0.5);
}

// a person crosses in front of it, 8 m before the customer and inside the parking lot
TEST_F(TestPullInHandover, AStopOnTheWayIsNotTheCustomer)
{
  route_to_customer(true);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_LT(hold(7.0, goal_x - 8.0, lane_y, 0.0, goal_x - 7.9, Scenario::PARKING), 0.0);
  EXPECT_EQ(scenario_, Scenario::LANEDRIVING);
}

// at a customer the map has no parking lot
TEST_F(TestPullInHandover, WithoutAParkingLotInTheMap)
{
  route_to_customer(false);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::LANEDRIVING);
  // within 3 s of standing: after that the bridge counts a robot in lane driving as arrived
  const double after = hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x, Scenario::PARKING);
  EXPECT_GE(after, 0.0);
  EXPECT_LT(after, 2.5);
  hold(1.5, goal_x + 6.0, lane_y, 0.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::PARKING);
  hold(2.5, goal_x, lane_y - 2.0, 0.0, goal_x, "", true);
  EXPECT_EQ(scenario_, Scenario::PARKING);
}

TEST_F(TestPullInHandover, WithoutAParkingLotWhileItRollsToTheStop)
{
  route_to_customer(false);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  const double after = hold(1.0, goal_x - 0.2, lane_y, 0.3, goal_x, Scenario::PARKING);
  EXPECT_GE(after, 0.0);
  EXPECT_LT(after, 0.5);
}

TEST_F(TestPullInHandover, WithoutAParkingLotAStopOnTheWayIsNotTheCustomer)
{
  route_to_customer(false);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_LT(hold(7.0, goal_x - 8.0, lane_y, 0.0, goal_x - 7.9, Scenario::PARKING), 0.0);
  EXPECT_EQ(scenario_, Scenario::LANEDRIVING);
}

// it stands in its place beside the lane at one customer, the next one is a few metres on: the lane planner drives it out
TEST_F(TestPullInHandover, FromBesideTheLaneToACustomerCloseBy)
{
  route_to_customer(false);
  hold(2.5, goal_x - 12.0, lane_y - 5.0, 0.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::LANEDRIVING);
}

// (2026-12-29: the simulator's vehicle left home, came to its goal on the street, and the scenario changed ten times a second.) Every
// trip begins in the spot at home, in a parking lot of the map, and ends where there is none: the hand-over to lane driving on the way
// out of the spot is not meant for the pull-in at the end of the same route
TEST_F(TestPullInHandover, ATripFromTheSpotAtHome)
{
  constexpr double home_x = 10.0;
  route_to_customer(false, home_x);
  hold(1.0, home_x, lane_y - 6.0, 0.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::PARKING);
  EXPECT_FALSE(pulling_in_);
  EXPECT_GE(hold(2.0, home_x + 5.0, lane_y, 1.0, home_x + 10.0, Scenario::LANEDRIVING), 0.0);  // on the roll

  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::LANEDRIVING);
  EXPECT_GE(hold(1.0, goal_x - 0.2, lane_y, 0.3, goal_x, Scenario::PARKING), 0.0);
  EXPECT_TRUE(pulling_in_);
  EXPECT_LT(hold(2.5, goal_x - 0.3, lane_y, 0.0, goal_x, Scenario::LANEDRIVING), 0.0);  // 0.3 m before the end the lane plan still moves
  EXPECT_LT(hold(1.5, goal_x + 6.0, lane_y, 0.0, goal_x, Scenario::LANEDRIVING), 0.0);
  EXPECT_LT(hold(2.5, goal_x, lane_y - 2.0, 0.0, goal_x, Scenario::LANEDRIVING, true), 0.0);
  EXPECT_TRUE(pulling_in_);
}

// On its way into the place it can get far ahead and out to the left of the goal, in a bend all the more: it stays the pull-in
TEST_F(TestPullInHandover, ThePullInToItsEndWhereverTheVehicleIs)
{
  route_to_customer(false);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_GE(hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x, Scenario::PARKING), 0.0);
  hold(1.0, goal_x + 14.5, lane_y + 2.6, 0.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::PARKING);
  EXPECT_TRUE(pulling_in_);
}

// ... and it is over only when the parking planner has completed this very task
TEST_F(TestPullInHandover, SaysWhenThePullInOfThisRouteIsOver)
{
  route_to_customer(false);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_GE(hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x, Scenario::PARKING), 0.0);
  hold(0.5, goal_x, lane_y - 2.0, 0.0, goal_x);
  EXPECT_FALSE(done_);
  // the way out of the spot on the same route; the pull-in of another route; of the same one with another stamp (its first leg)
  namespace parking_task = autoware::freespace_planner::parking_task;
  auto another = route_, first_leg = route_;
  ++another.uuid.uuid[0];
  --first_leg.header.stamp.sec;
  for (const auto & answer : {parking_task::spot(route_), parking_task::pull_in(another), parking_task::pull_in(first_leg)}) {
    answer_ = answer;
    hold(0.4, goal_x, lane_y - 2.0, 0.0, goal_x, "", true);
    EXPECT_FALSE(done_) << answer;
  }
  answer_.clear();
  hold(0.5, goal_x, lane_y - 2.0, 0.0, goal_x, "", true);
  EXPECT_TRUE(done_);
}

// The second leg of a route keeps its uuid and has another goal: the pull-in at the goal of before is no parking move of this one
TEST_F(TestPullInHandover, TheSecondLegBeginsAnew)
{
  route_to_customer(false);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_GE(hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x, Scenario::PARKING), 0.0);
  auto second = route_;
  second.header.stamp = helper_->now();
  second.goal_pose = pose_at(goal_x + 30.0, lane_y);
  route_ = second;
  route_pub_->publish(second);
  hold(0.5, goal_x - 0.2, lane_y, 0.0, goal_x + 30.0);
  EXPECT_EQ(scenario_, Scenario::LANEDRIVING);
  // the lane-change button sends the route again with the same goal: nothing changes
  hold(1.5, goal_x + 10.0, lane_y, 2.0, goal_x + 30.0);
  EXPECT_GE(hold(4.0, goal_x + 29.8, lane_y, 0.0, goal_x + 30.0, Scenario::PARKING), 0.0);
  route_pub_->publish(second);
  EXPECT_LT(hold(1.0, goal_x + 29.8, lane_y, 0.0, goal_x + 30.0, Scenario::LANEDRIVING), 0.0);
  EXPECT_TRUE(pulling_in_);
}

// Somebody drives it on by hand before it has pulled in: there is no pull-in here any more
TEST_F(TestPullInHandover, DrivenAwayByHandThePullInIsOver)
{
  route_to_customer(false);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_GE(hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x, Scenario::PARKING), 0.0);
  hold(0.5, goal_x + 20.0, lane_y, 0.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::LANEDRIVING);
  EXPECT_FALSE(done_);
}

// The route to the same customer is sent again while the vehicle stands at the stop. The selector goes through lane driving within one
// cycle and nobody hears of it: whoever has to know that this is the pull-in must be told
TEST_F(TestPullInHandover, TheSameRouteAgainAtTheStop)
{
  route_to_customer(false);
  hold(1.5, goal_x - 20.0, lane_y, 2.0, goal_x);
  EXPECT_FALSE(pulling_in_);
  EXPECT_GE(hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x, Scenario::PARKING), 0.0);
  EXPECT_TRUE(pulling_in_);
  route_to_customer(false);
  hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::PARKING);
  EXPECT_TRUE(pulling_in_);
}

// the customer lives next door: the spot at home and the way out of it lie where the vehicle will pull in
TEST_F(TestPullInHandover, FromTheSpotAtHomeToTheHouseNextDoor)
{
  constexpr double home_x = goal_x - 12.0;
  route_to_customer(false, home_x);
  hold(1.0, home_x, lane_y - 6.0, 0.0, goal_x);
  EXPECT_EQ(scenario_, Scenario::PARKING);
  EXPECT_FALSE(pulling_in_);
  EXPECT_GE(hold(2.0, home_x + 4.0, lane_y, 0.0, goal_x, Scenario::LANEDRIVING, true), 0.0);
  EXPECT_GE(hold(4.0, goal_x - 0.2, lane_y, 0.0, goal_x, Scenario::PARKING), 0.0);
  EXPECT_TRUE(pulling_in_);
}
