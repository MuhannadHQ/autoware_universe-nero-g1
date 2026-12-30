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

// Which parking move is it, for which trip, and when is it over? Three programs have to agree on that: the scenario
// selector, the parking planner and the arrival check of the mission planner. Here they run in one process, over the
// topics and with the switches they have on the vehicle. The selector and the planner both work at 10 Hz and nobody says
// which of them comes first: the tests run their cycles by hand, in both orders.

#include "../src/mission_planner/arrival_checker.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/freespace_planner/ends_with_pull_in.hpp>
#include <autoware/freespace_planner/freespace_planner_node.hpp>
#include <autoware/scenario_selector/node.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/utility/Utilities.h>
#include <tf2/utils.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using autoware::freespace_planner::FreespacePlannerNode;
using autoware::mission_planner_universe::ArrivalChecker;
using autoware::scenario_selector::ScenarioSelectorNode;
using autoware_adapi_v1_msgs::msg::OperationModeState;
using autoware_internal_planning_msgs::msg::Scenario;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::Trajectory;
using geometry_msgs::msg::Pose;
using nav_msgs::msg::OccupancyGrid;

namespace
{
constexpr double lane_y = 20.0;     // [m] the middle of the street, it runs along +x
constexpr double lane_half = 2.5;   // [m]
constexpr double home_x = 12.0;     // [m] the spot at home, right of the street, nose to the street
constexpr double home_y = lane_y - 5.25;
constexpr double customer_x = 60.0;  // [m]
constexpr double resolution = 0.1;   // [m]

Pose pose_at(const double x, const double y, const double yaw = 0.0)
{
  Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
  return p;
}
const Pose at_customer = pose_at(customer_x, lane_y);
const Pose at_home = pose_at(home_x, home_y, M_PI_2);
}  // namespace

enum class First { selector, planner };

class TestParkingTask : public ::testing::TestWithParam<First>
{
protected:
  const std::string parking_topics = "/planning/scenario_planning/parking/";
  const std::string scenario_topic = "/planning/scenario_planning/scenario";
  const std::string route_topic = "/planning/mission_planning/route";
  const std::string odom_topic = "/localization/kinematic_state";

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    start_selector();
    start_planner();

    rclcpp::NodeOptions mission_options;
    mission_options.parameter_overrides(
      {{"arrival_check_angle_deg", 45.0},
       {"arrival_check_distance", 1.0},
       {"arrival_check_duration", 0.3}});
    mission_ = std::make_shared<rclcpp::Node>("mission_planner", mission_options);
    arrival_ = std::make_unique<ArrivalChecker>(mission_.get());

    world_ = std::make_shared<rclcpp::Node>("world");
    const auto latched = rclcpp::QoS{1}.transient_local();
    map_pub_ = world_->create_publisher<autoware_map_msgs::msg::LaneletMapBin>("/map/vector_map", latched);
    mode_pub_ = world_->create_publisher<OperationModeState>("/system/operation_mode/state", latched);
    route_pub_ = world_->create_publisher<LaneletRoute>(route_topic, latched);
    odom_pub_ = world_->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 100);
    lane_pub_ = world_->create_publisher<Trajectory>("/lane_driving/trajectory", 1);
    grid_pub_ = world_->create_publisher<OccupancyGrid>("/occupancy_grid", 1);
    seen_pub_ = world_->create_publisher<OccupancyGrid>("/seen_ground", 1);
    scenario_sub_ = world_->create_subscription<Scenario>(
      scenario_topic, 1, [this](const Scenario & s) { scenario_ = s; });
    plan_sub_ = world_->create_subscription<Trajectory>(
      parking_topics + "trajectory", 1, [this](const Trajectory & t) {
        plan_ = t;
      });
    mission_cycle_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    mission_cycle_->add_node(mission_);
    world_cycle_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    world_cycle_->add_node(world_);
    OperationModeState mode;
    mode.mode = OperationModeState::AUTONOMOUS;
    mode.is_autoware_control_enabled = true;
    mode_pub_->publish(mode);
    map_ = make_map();
    send_map();
    ASSERT_TRUE(hear_each_other());
  }
  // The programs find each other over the network when they start: on a busy computer that has taken 5 s, and what is sent before is lost,
  // not late. (On the vehicle they have run for minutes when the first trip comes.)
  bool hear_each_other() const
  {
    const auto all = [this] {
      return map_pub_->get_subscription_count() >= 2 && mode_pub_->get_subscription_count() >= 1 &&
             route_pub_->get_subscription_count() >= 2 && odom_pub_->get_subscription_count() >= 2 &&
             lane_pub_->get_subscription_count() >= 1 && grid_pub_->get_subscription_count() >= 1 &&
             seen_pub_->get_subscription_count() >= 1 && scenario_sub_->get_publisher_count() >= 1 &&
             plan_sub_->get_publisher_count() >= 1 && world_->count_publishers(parking_topics + "completed") >= 1 &&
             world_->count_subscribers(parking_topics + "completed") >= 1 && world_->count_subscribers(scenario_topic) >= 3;
    };
    for (int i = 0; i < 1000 && !all(); ++i) rclcpp::sleep_for(std::chrono::milliseconds(10));
    return all();
  }
  // the scenario selector as it is on the vehicle; again: it was started anew
  void start_selector()
  {
    rclcpp::NodeOptions selector_options;
    selector_options.arguments(
      {"--ros-args", "-r", "input/lanelet_map:=/map/vector_map", "-r", "input/route:=" + route_topic, "-r",
       "input/odometry:=" + odom_topic, "-r", "input/operation_mode_state:=/system/operation_mode/state", "-r",
       "input/lane_driving/trajectory:=/lane_driving/trajectory", "-r",
       "input/parking/trajectory:=" + parking_topics + "trajectory", "-r",
       "is_parking_completed:=" + parking_topics + "is_completed", "-r",
       "input/parking/completed:=" + parking_topics + "completed", "-r", "output/scenario:=" + scenario_topic, "-r",
       "output/trajectory:=/planning/scenario_planning/trajectory"});
    selector_options.parameter_overrides(
      {{"update_rate", 10.0},
       {"th_max_message_delay_sec", 1.0},
       {"th_arrived_distance_m", 1.0},
       {"th_stopped_time_sec", 0.3},
       {"th_stopped_velocity_mps", 0.01},
       {"enable_mode_switching", true}});
    selector_cycle_.reset();
    selector_ = std::make_shared<ScenarioSelectorNode>(selector_options);
    selector_cycle_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    selector_cycle_->add_node(selector_);
  }
  // the parking planner; again: it was started anew
  void start_planner()
  {
    rclcpp::NodeOptions planner_options;
    planner_options.arguments(
      {"--ros-args", "--params-file",
       ament_index_cpp::get_package_share_directory("autoware_test_utils") +
         "/config/test_vehicle_info.param.yaml",
       "--params-file",
       ament_index_cpp::get_package_share_directory("autoware_freespace_planner") +
         "/config/freespace_planner.param.yaml",
       "-r", "~/input/route:=" + route_topic, "-r", "~/input/scenario:=" + scenario_topic, "-r",
       "~/input/odometry:=" + odom_topic, "-r", "~/input/occupancy_grid:=/occupancy_grid", "-r",
       "~/input/seen_ground:=/seen_ground", "-r", "~/output/trajectory:=" + parking_topics + "trajectory", "-r",
       "is_completed:=" + parking_topics + "is_completed", "-r", "~/output/completed:=" + parking_topics + "completed"});
    // the vehicle's own body and the margin it drives with
    planner_options.parameter_overrides(
      {{"wheel_radius", 0.21},
       {"wheel_width", 0.12},
       {"wheel_base", 0.85},
       {"wheel_tread", 0.645},
       {"front_overhang", 0.4},
       {"rear_overhang", 0.35},
       {"left_overhang", 0.088},
       {"right_overhang", 0.088},
       {"vehicle_height", 0.52},
       {"max_steer_angle", 0.35},
       {"vehicle_shape_margin_m", 0.4},
       {"th_stopped_time_sec", 0.3}});
    planner_cycle_.reset();
    planner_ = std::make_shared<FreespacePlannerNode>(planner_options);
    planner_cycle_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    planner_cycle_->add_node(planner_);
  }
  void TearDown() override
  {
    for (auto * cycle : {&selector_cycle_, &planner_cycle_, &mission_cycle_, &world_cycle_}) cycle->reset();
    arrival_ = nullptr;
    selector_ = nullptr;
    planner_ = nullptr;
    mission_ = nullptr;
    world_ = nullptr;
    rclcpp::shutdown();
  }

  // a street with a registered spot beside it (home, in a parking lot that reaches over the street) and free ground all round
  static lanelet::LaneletMapPtr make_map()
  {
    const auto id = [] { return lanelet::utils::getId(); };
    const auto point = [&](const double x, const double y) { return lanelet::Point3d(id(), x, y, 0.0); };
    lanelet::Lanelet street(
      100, lanelet::LineString3d(id(), {point(0.0, lane_y + lane_half), point(100.0, lane_y + lane_half)}),
      lanelet::LineString3d(id(), {point(0.0, lane_y - lane_half), point(100.0, lane_y - lane_half)}));
    for (const auto & a : std::vector<std::pair<std::string, std::string>>{
           {"type", "lanelet"},
           {"subtype", "road"},
           {"location", "urban"},
           {"one_way", "yes"},
           {"participant:vehicle", "yes"},
           {"speed_limit", "20"}}) {
      street.attributes()[a.first] = a.second;
    }
    auto map = std::make_shared<lanelet::LaneletMap>();
    map->add(street);
    lanelet::Polygon3d lot(
      id(), {point(home_x - 6.0, home_y - 2.0), point(home_x + 6.0, home_y - 2.0),
             point(home_x + 6.0, lane_y + lane_half), point(home_x - 6.0, lane_y + lane_half)});
    lot.attributes()["type"] = "parking_lot";
    map->add(lot);
    lanelet::LineString3d spot(id(), {point(home_x, home_y - 1.25), point(home_x, home_y + 1.25)});
    spot.attributes()["type"] = "parking_space";
    spot.attributes()["width"] = "2.0";
    spot.attributes()["nero_spot"] = "home";
    map->add(spot);
    return map;
  }
  void send_map()
  {
    autoware_map_msgs::msg::LaneletMapBin bin;
    lanelet::utils::conversion::toBinMsg(map_, &bin);
    bin.header.frame_id = "map";
    map_pub_->publish(bin);
  }

  LaneletRoute new_route(const Pose & from, const Pose & to)
  {
    LaneletRoute r;
    r.header.frame_id = "map";
    r.header.stamp = world_->now();
    r.start_pose = from;
    r.goal_pose = to;
    r.uuid.uuid[0] = ++routes_;
    autoware_planning_msgs::msg::LaneletSegment segment;
    segment.preferred_primitive.id = 100;
    segment.preferred_primitive.primitive_type = "lane";
    segment.primitives.push_back(segment.preferred_primitive);
    r.segments.push_back(segment);
    return r;
  }
  // as MissionPlanner::change_route(): its own arrival check first, then the topic; selector and planner have it before
  // their next cycle
  void send(const LaneletRoute & r)
  {
    route_ = r;
    plan_ = Trajectory();  // (what the test has heard on the route before)
    scenario_ = Scenario();
    ArrivalChecker::PoseWithUuidStamped goal;
    goal.header = r.header;
    goal.pose = r.goal_pose;
    goal.uuid = r.uuid;
    arrival_->set_goal(
      goal, autoware::freespace_planner::ends_with_pull_in(map_, goal.pose.position));
    route_pub_->publish(r);
    rclcpp::sleep_for(std::chrono::milliseconds(10));
    if (GetParam() == First::selector) selector_cycle_->spin_some();
    planner_cycle_->spin_some();
    if (GetParam() == First::planner) selector_cycle_->spin_some();
  }

  // 0.1 s: the world as it is now, then one cycle of the selector and one of the planner, in the order of the test
  void step()
  {
    plan_ = Trajectory();
    const auto stamp = world_->now();
    const bool ordered = says_this_trip();
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = "map";
    odom.header.stamp = stamp;
    odom.pose.pose = robot_;
    odom.twist.twist.linear.x = speed_;
    odom_pub_->publish(odom);
    OccupancyGrid grid;
    grid.header = odom.header;
    grid.info.resolution = resolution;
    grid.info.width = 1000;
    grid.info.height = 400;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(400000, 0);
    grid_pub_->publish(grid);
    seen_pub_->publish(grid);
    Trajectory lane;  // lane driving's: to the route's goal, or to where it stands past it
    lane.header = odom.header;
    for (int i = 30; i >= 0; --i) {
      autoware_planning_msgs::msg::TrajectoryPoint p;
      p.pose = pose_at(route_.goal_pose.position.x - 0.5 * i, lane_y);
      p.longitudinal_velocity_mps = i == 0 ? 0.0 : 1.0;
      lane.points.push_back(p);
    }
    if (lane_plans_) lane_pub_->publish(lane);

    // the timers of the two are due 0.1 s after the cycle before
    std::this_thread::sleep_until(next_);
    next_ = std::max(next_, std::chrono::steady_clock::now()) + std::chrono::milliseconds(105);
    const auto cycle = [this](rclcpp::executors::SingleThreadedExecutor & e) {
      e.spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(5));  // until what it said has arrived
    };
    if (GetParam() == First::selector) {
      cycle(*selector_cycle_);
      cycle(*planner_cycle_);
    } else {
      cycle(*planner_cycle_);
      cycle(*selector_cycle_);
    }
    mission_cycle_->spin_some();
    world_cycle_->spin_some();
    made_now_ = rclcpp::Time(plan_.header.stamp) >= stamp;
    ordered_ = ordered;
  }
  // so many cycles; true as soon as it has arrived. `drives`: it does what the parking planner says (at once at the end
  // of every move)
  bool arrives(const double seconds, const bool drives = true)
  {
    for (int i = 0; i < static_cast<int>(seconds * 10.0); ++i) {
      step();
      if (arrived()) return true;
      if (drives && told_to_move()) robot_ = end_of_the_move();
    }
    return false;
  }
  bool arrived() const
  {
    ArrivalChecker::PoseStamped p;
    p.header.frame_id = "map";
    p.pose = robot_;
    return arrival_->is_arrived(p);
  }
  bool parking() const { return scenario_.current_scenario == Scenario::PARKING; }
  bool moves() const
  {
    return plan_.points.size() > 1 &&
           std::any_of(plan_.points.begin(), plan_.points.end(), [](const auto & p) {
             return std::abs(p.longitudinal_velocity_mps) > 0.05;
           });
  }
  // The selector has named the parking move of this trip
  bool says_this_trip() const
  {
    const auto trip = autoware_utils::to_hex_string(route_.uuid);
    const auto & words = scenario_.activating_scenarios;
    return std::any_of(
      words.begin(), words.end(), [&](const auto & word) { return word.find(trip) != std::string::npos; });
  }
  // The vehicle of this test is at the end of a move at once, so it follows only a plan made in this cycle, after the order for this
  // trip. (The planner can send its plan for the trip before once more, when the new trip is there and it has not read it yet: a real
  // vehicle rolls some centimetres in that cycle, this one would be metres past the stop before the selector looks.)
  bool told_to_move() const { return ordered_ && made_now_ && parking() && moves(); }
  // where the move of now ends (a move can be published longer than it is, at 0 m/s)
  Pose end_of_the_move() const
  {
    size_t i = plan_.points.size() - 1;
    while (i > 0 && std::abs(plan_.points[i - 1].longitudinal_velocity_mps) < 0.05) --i;
    return plan_.points[i].pose;
  }
  bool waits_for_a_move(const double seconds)
  {
    for (int i = 0; i < static_cast<int>(seconds * 10.0) && !told_to_move(); ++i) step();
    return told_to_move();
  }
  // the map comes again when it has done a third of its move: the way goes on as it was, in every cycle (a new one would begin where it is)
  void goes_on_when_the_map_comes_again()
  {
    ASSERT_TRUE(waits_for_a_move(10.0));
    const auto begin = plan_.points.front().pose;
    const auto end = end_of_the_move();
    robot_ = plan_.points.at(plan_.points.size() / 3).pose;
    ASSERT_GT(autoware_utils::calc_distance2d(robot_, begin), 0.3);
    send_map();
    for (int i = 0; i < 5; ++i) {
      step();
      ASSERT_TRUE(moves());
      EXPECT_LT(autoware_utils::calc_distance2d(plan_.points.front().pose, begin), 0.01);
      EXPECT_LT(autoware_utils::calc_distance2d(end_of_the_move(), end), 0.01);
    }
  }
  double right() const { return lane_y - robot_.position.y; }  // [m] of the lane's middle
  double from_goal() const
  {
    return autoware_utils::calc_distance2d(robot_, route_.goal_pose);
  }

  // it has driven to the customer and pulled in there
  void pull_in_at_the_customer()
  {
    robot_ = at_customer;
    send(new_route(pose_at(30.0, lane_y), at_customer));
    ASSERT_TRUE(arrives(20.0));
    ASSERT_GT(right(), 0.9);
  }
  // it stands at its stop in the lane at the customer and the selector has just handed over to the parking planner
  void stand_at_the_customer(const double short_of_it = 0.0)
  {
    robot_ = pose_at(customer_x - short_of_it, lane_y);
    send(new_route(pose_at(30.0, lane_y), at_customer));
    for (int i = 0; i < 100 && !parking(); ++i) step();
    ASSERT_TRUE(parking());
    step();
    ASSERT_FALSE(arrived());
  }

  std::shared_ptr<ScenarioSelectorNode> selector_;
  std::shared_ptr<FreespacePlannerNode> planner_;
  rclcpp::Node::SharedPtr mission_, world_;
  std::unique_ptr<ArrivalChecker> arrival_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> selector_cycle_, planner_cycle_, mission_cycle_,
    world_cycle_;
  rclcpp::Publisher<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr map_pub_;
  rclcpp::Publisher<OperationModeState>::SharedPtr mode_pub_;
  rclcpp::Publisher<LaneletRoute>::SharedPtr route_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<Trajectory>::SharedPtr lane_pub_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr grid_pub_, seen_pub_;
  rclcpp::Subscription<Scenario>::SharedPtr scenario_sub_;
  rclcpp::Subscription<Trajectory>::SharedPtr plan_sub_;
  lanelet::LaneletMapPtr map_;
  LaneletRoute route_;
  Scenario scenario_;
  Trajectory plan_;
  Pose robot_ = at_customer;
  double speed_ = 0.0;
  bool lane_plans_ = true;  // lane driving has a plan
  bool made_now_ = false;   // the plan heard in this cycle was made in it, it is not a late one
  bool ordered_ = false;    // the selector had named this trip before this cycle
  uint8_t routes_ = 0;
  std::chrono::steady_clock::time_point next_ = std::chrono::steady_clock::now();
};

// a trip to a customer: it pulls in beside the lane, and has arrived there and not before
TEST_P(TestParkingTask, ArrivesInItsPlaceAtTheCustomer)
{
  pull_in_at_the_customer();
}

// It stands at the stop in the lane and a new trip to the same customer comes (sent again, "New plan", planned again by
// itself): it pulls in for this one as well
TEST_P(TestParkingTask, AnotherTripToTheSameCustomerPullsInToo)
{
  stand_at_the_customer();
  send(new_route(robot_, at_customer));
  EXPECT_TRUE(arrives(20.0));
  EXPECT_GT(right(), 0.9) << "arrived " << from_goal() << " m from the goal";
}
TEST_P(TestParkingTask, AnotherTripWhenItStoppedShortOfTheCustomer)
{
  stand_at_the_customer(0.8);
  send(new_route(robot_, at_customer));
  EXPECT_TRUE(arrives(20.0));
  EXPECT_GT(right(), 0.9) << "arrived " << from_goal() << " m from the goal";
}

// it stands in its place at one customer, the next one lives 30 m on
TEST_P(TestParkingTask, TheTripToTheNextCustomerHasNotArrivedAtThisOne)
{
  pull_in_at_the_customer();
  send(new_route(robot_, pose_at(customer_x + 30.0, lane_y)));
  EXPECT_FALSE(arrives(3.0));
  EXPECT_FALSE(parking());
}

// a new trip while it is half-way, at the change of direction, on to the next customer or to this one again: this plan is over at once
TEST_P(TestParkingTask, ANewTripHalfWayIntoThePlace)
{
  for (const double customer : {customer_x + 30.0, customer_x}) {
    stand_at_the_customer();
    ASSERT_TRUE(waits_for_a_move(10.0));
    robot_ = end_of_the_move();
    step();
    ASSERT_GT(from_goal(), 1.0);
    send(new_route(robot_, pose_at(customer, lane_y)));
    for (int i = 0; i < 3; ++i) step();
    EXPECT_EQ(scenario_.current_scenario, Scenario::LANEDRIVING) << customer;
    EXPECT_FALSE(moves()) << customer;
    EXPECT_FALSE(arrives(2.0, false)) << customer;
  }
}

// the very same message again while it stands in its place (the lane-change button): it has arrived and stays
TEST_P(TestParkingTask, TheSameMessageAgain)
{
  pull_in_at_the_customer();
  const auto place = robot_;
  send(route_);
  EXPECT_TRUE(arrives(5.0));
  EXPECT_LT(autoware_utils::calc_distance2d(robot_, place), 0.01);
}

// the route of a stop for an emergency comes between, then the trip goes on: the old message, the old name
TEST_P(TestParkingTask, TheTripGoesOnAfterAnotherRoute)
{
  stand_at_the_customer();
  const auto trip = route_;
  send(new_route(robot_, pose_at(customer_x + 30.0, lane_y)));
  for (int i = 0; i < 3; ++i) step();
  send(trip);
  EXPECT_TRUE(arrives(20.0));
  EXPECT_GT(right(), 0.9) << "arrived " << from_goal() << " m from the goal";
}

// one program starts anew while it stands at the stop or pulls in
TEST_P(TestParkingTask, TheParkingPlannerStartsAnew)
{
  stand_at_the_customer();
  start_planner();
  ASSERT_TRUE(hear_each_other());
  EXPECT_TRUE(arrives(20.0));
  EXPECT_GT(right(), 0.9) << "arrived " << from_goal() << " m from the goal";
}
TEST_P(TestParkingTask, TheSelectorStartsAnew)
{
  stand_at_the_customer();
  ASSERT_TRUE(waits_for_a_move(10.0));
  robot_ = end_of_the_move();  // it does not know any more that it pulls in here: lane driving, and not arrived
  start_selector();
  ASSERT_TRUE(hear_each_other());
  EXPECT_FALSE(arrives(3.0, false)) << "arrived " << from_goal() << " m from the goal";
  EXPECT_EQ(scenario_.current_scenario, Scenario::LANEDRIVING);
}

// the second leg of a route keeps its uuid and has another goal, up to 150 m on
TEST_P(TestParkingTask, TheSecondLegHasNotArrivedAtTheFirst)
{
  stand_at_the_customer();
  auto second = new_route(robot_, pose_at(customer_x + 30.0, lane_y));
  second.uuid = route_.uuid;
  send(second);
  EXPECT_FALSE(arrives(5.0, false)) << "arrived " << from_goal() << " m from the goal";
  EXPECT_FALSE(parking());
}

// ... or its goal is the spot at home: that is no pull-in, and nothing to park here
TEST_P(TestParkingTask, TheSecondLegGoesHome)
{
  stand_at_the_customer();
  auto second = new_route(robot_, at_home);
  second.uuid = route_.uuid;
  send(second);
  EXPECT_FALSE(arrives(3.0, false));
  EXPECT_FALSE(parking());
}

// somebody drives it away by hand before it has pulled in, the trip stays as it is
TEST_P(TestParkingTask, DrivenAwayByHandItHasNotArrivedAlongTheStreet)
{
  stand_at_the_customer();
  robot_ = pose_at(customer_x + 25.0, lane_y);
  EXPECT_FALSE(arrives(25.0, false)) << "arrived " << from_goal() << " m from the goal";
  EXPECT_FALSE(parking());
}

// the map comes again while it pulls in on a trip that began in the spot at home, while it drives out of that spot, and into it
TEST_P(TestParkingTask, TheMapAgain)
{
  robot_ = at_customer;
  send(new_route(at_home, at_customer));
  goes_on_when_the_map_comes_again();
  EXPECT_TRUE(arrives(20.0));
  EXPECT_GT(right(), 0.9) << "arrived " << from_goal() << " m from the goal";

  robot_ = at_home;
  send(new_route(at_home, at_customer));
  goes_on_when_the_map_comes_again();

  robot_ = pose_at(home_x + 4.0, lane_y);
  send(new_route(pose_at(0.0, lane_y), at_home));
  goes_on_when_the_map_comes_again();
}

// home: into the registered spot and arrived there, not before; "home" once more while it stands in it; and out of it for the next trip
TEST_P(TestParkingTask, HomeAndHomeAgainAndTheNextTrip)
{
  robot_ = pose_at(home_x + 4.0, lane_y);
  send(new_route(pose_at(0.0, lane_y), at_home));
  EXPECT_TRUE(arrives(10.0));
  EXPECT_LT(from_goal(), 0.6);
  const auto spot = robot_;
  send(new_route(robot_, at_home));
  EXPECT_TRUE(arrives(5.0));
  EXPECT_LT(autoware_utils::calc_distance2d(robot_, spot), 0.01);
  send(new_route(robot_, at_customer));
  for (int i = 0; i < 10 && !(parking() && moves()); ++i) {
    step();
    EXPECT_FALSE(arrived());
  }
  EXPECT_TRUE(parking() && moves());
}

// a new trip while it rolls out of the spot: it stops first and plans then, from where it stands
TEST_P(TestParkingTask, ANewTripWhileItRollsOutOfTheSpot)
{
  robot_ = at_home;
  send(new_route(at_home, at_customer));
  ASSERT_TRUE(waits_for_a_move(5.0));
  robot_ = pose_at(home_x, home_y + 0.3, M_PI_2);
  speed_ = 0.3;
  for (int i = 0; i < 4; ++i) step();
  send(new_route(robot_, pose_at(customer_x + 10.0, lane_y)));
  for (int i = 0; i < 4; ++i) {
    step();
    EXPECT_FALSE(plan_.points.empty());
    EXPECT_FALSE(made_now_ && moves());  // (the plan before comes once more, 0.04 s after the new trip)
  }
  speed_ = 0.0;
  EXPECT_TRUE(waits_for_a_move(2.0));
}

// out of the spot at home, and lane driving has no plan yet: it stands at the end of that move and has not arrived, wherever the customer
// lives. Then lane driving takes over, and at the customer next door it pulls in
TEST_P(TestParkingTask, TheWayOutOfTheSpotIsNoArrival)
{
  for (const double customer : {customer_x, home_x + 8.0}) {
    lane_plans_ = false;
    for (int i = 0; i < 12; ++i) step();  // until its last one is too old to be passed on (1 s)
    robot_ = at_home;
    send(new_route(at_home, pose_at(customer, lane_y)));
    ASSERT_TRUE(waits_for_a_move(5.0));
    int stood = 0;
    for (int i = 0; i < 300 && stood < 20; ++i) {
      step();
      ASSERT_FALSE(arrived()) << "arrived " << from_goal() << " m from the goal";
      ASSERT_TRUE(parking());
      if (moves()) robot_ = end_of_the_move();
      const bool out = autoware_utils::calc_distance2d(robot_, pose_at(home_x + 8.0, lane_y)) < 0.5;
      stood = out && !moves() ? stood + 1 : 0;
    }
    ASSERT_EQ(stood, 20);
    lane_plans_ = true;
    for (int i = 0; i < 5 && parking(); ++i) step();
    EXPECT_FALSE(parking());
    EXPECT_FALSE(arrived());
  }
  EXPECT_TRUE(arrives(20.0));  // next door
  EXPECT_GT(right(), 0.9) << "arrived " << from_goal() << " m from the goal";
}

INSTANTIATE_TEST_SUITE_P(
  BothOrders, TestParkingTask, ::testing::Values(First::selector, First::planner),
  [](const auto & i) { return i.param == First::selector ? "SelectorFirst" : "PlannerFirst"; });
