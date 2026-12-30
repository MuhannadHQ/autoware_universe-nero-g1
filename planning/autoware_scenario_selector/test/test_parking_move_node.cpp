// Copyright 2026 Nero (Ahmed Alqurashi)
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

// Who says "it parks": the scenario selector as it runs on the vehicle, only over the topics.
// Every "no" stands behind a "yes" of the same run, or is counted: a word that never comes is no
// "no".

#include "autoware/scenario_selector/node.hpp"

#include <autoware_lanelet2_extension/utility/message_conversion.hpp>

#include <autoware_internal_debug_msgs/msg/bool_stamped.hpp>
#include <tier4_rtc_msgs/msg/cooperate_status_array.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/utility/Utilities.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using autoware::scenario_selector::ScenarioSelectorNode;
using autoware_adapi_v1_msgs::msg::OperationModeState;
using autoware_internal_debug_msgs::msg::BoolStamped;
using autoware_internal_planning_msgs::msg::Scenario;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::Trajectory;
using tier4_rtc_msgs::msg::CooperateStatus;
using tier4_rtc_msgs::msg::CooperateStatusArray;

namespace
{
constexpr double lane_y = 20.0;  // [m] a lane along +x, 3 m to either side

geometry_msgs::msg::Pose pose_at(const double x, const double y)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation.w = 1.0;
  return p;
}

struct Entry  // start_planner's in the cooperate status
{
  double age;  // [s] of the entry itself; the list around it is always fresh
  bool safe;   // false: it has no way that it may drive
};
struct Vehicle
{
  double x, y;
  double speed;
  std::optional<Entry> entry;  // none: start_planner publishes nothing
};
const Vehicle in_the_lane{20.0, lane_y, 0.0, std::nullopt};
const Vehicle in_the_parking_lot{35.0, 10.0, 0.0, std::nullopt};
Vehicle with(Vehicle v, const double speed, const std::optional<Entry> & entry)
{
  v.speed = speed;
  v.entry = entry;
  return v;
}
}  // namespace

class WhoSaysItParks : public ::testing::Test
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
    status_pub_ = helper_->create_publisher<CooperateStatusArray>("input/start_planner_status", 1);
    scenario_sub_ = helper_->create_subscription<Scenario>(
      "output/scenario", 1, [this](const Scenario & s) { scenario_ = s.current_scenario; });
    word_sub_ = helper_->create_subscription<BoolStamped>(
      "output/is_parking_move", 10, [this](const BoolStamped & w) {
        words_.push_back(w.data);
        word_ages_.push_back((helper_->now() - rclcpp::Time(w.stamp)).seconds());
      });
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(helper_);
    OperationModeState mode;
    mode.mode = OperationModeState::AUTONOMOUS;
    mode.is_autoware_control_enabled = true;
    mode_pub_->publish(mode);
    publish_map();
  }
  void TearDown() override
  {
    executor_ = nullptr;
    node_ = nullptr;
    helper_ = nullptr;
    rclcpp::shutdown();
  }

  // a street of 100 m and, 3 m beside it, a parking lot
  void publish_map()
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
    lanelet::Polygon3d lot(
      lanelet::utils::getId(),
      {point(30.0, 6.0), point(40.0, 6.0), point(40.0, 14.0), point(30.0, 14.0)});
    lot.attributes()["type"] = "parking_lot";
    auto map = std::make_shared<lanelet::LaneletMap>();
    map->add(lane);
    map->add(lot);
    autoware_map_msgs::msg::LaneletMapBin bin;
    lanelet::utils::conversion::toBinMsg(map, &bin);
    bin.header.frame_id = "map";
    map_pub_->publish(bin);
  }

  void publish_route()
  {
    LaneletRoute route;
    route.header.frame_id = "map";
    route.header.stamp = helper_->now();
    route.start_pose = pose_at(5.0, lane_y);
    route.goal_pose = pose_at(90.0, lane_y);
    route.uuid.uuid[0] = 1;
    autoware_planning_msgs::msg::LaneletSegment segment;
    segment.preferred_primitive.id = 100;
    segment.preferred_primitive.primitive_type = "lane";
    segment.primitives.push_back(segment.preferred_primitive);
    route.segments.push_back(segment);
    route_pub_->publish(route);
  }

  // the vehicle is so for some seconds: speed 50 times a second, plans and start_planner's list 10
  void run(const Vehicle & v, const double seconds)
  {
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0;; ++i) {
      if (std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(seconds)) return;
      const auto now = helper_->now();
      nav_msgs::msg::Odometry odom;
      odom.header.frame_id = "map";
      odom.header.stamp = now;
      odom.pose.pose = pose_at(v.x, v.y);
      odom.twist.twist.linear.x = v.speed;
      odom_pub_->publish(odom);
      if (i % 5 == 0) {
        Trajectory plan;
        plan.header = odom.header;
        for (int k = 0; k < 30; ++k) {
          autoware_planning_msgs::msg::TrajectoryPoint p;
          p.pose = pose_at(v.x + 0.5 * k, v.y);
          p.longitudinal_velocity_mps = 1.0;
          plan.points.push_back(p);
        }
        lane_pub_->publish(plan);
        parking_pub_->publish(plan);
        if (v.entry) {
          CooperateStatusArray list;
          list.stamp = now;
          CooperateStatus entry;
          entry.stamp = now - rclcpp::Duration::from_seconds(v.entry->age);
          entry.safe = v.entry->safe;
          entry.auto_mode = true;
          entry.state.type = tier4_rtc_msgs::msg::State::RUNNING;
          list.statuses.push_back(entry);
          status_pub_->publish(list);
        }
      }
      executor_->spin_some(std::chrono::milliseconds(10));
      std::this_thread::sleep_until(t0 + std::chrono::milliseconds(20 * (i + 1)));
    }
  }

  // ... and after `settle` seconds every word is `wanted`, about ten a second
  void expect_word(
    const std::string & move, const Vehicle & v, const bool wanted, const double settle = 0.4)
  {
    SCOPED_TRACE(move);
    run(v, settle);
    words_.clear();
    word_ages_.clear();
    run(v, 0.8);
    ASSERT_GE(words_.size(), 4u) << "nobody says whether it parks (scenario " << scenario_ << ")";
    for (size_t i = 0; i < words_.size(); ++i) {
      EXPECT_EQ(words_[i], wanted) << "word " << i << " of " << words_.size();
      EXPECT_GE(word_ages_[i], 0.0);
      EXPECT_LT(word_ages_[i], 0.3) << "the word's stamp is not the time it was said";
    }
  }

  std::shared_ptr<ScenarioSelectorNode> node_;
  rclcpp::Node::SharedPtr helper_;
  rclcpp::Publisher<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr map_pub_;
  rclcpp::Publisher<LaneletRoute>::SharedPtr route_pub_;
  rclcpp::Publisher<OperationModeState>::SharedPtr mode_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<Trajectory>::SharedPtr lane_pub_;
  rclcpp::Publisher<Trajectory>::SharedPtr parking_pub_;
  rclcpp::Publisher<CooperateStatusArray>::SharedPtr status_pub_;
  rclcpp::Subscription<Scenario>::SharedPtr scenario_sub_;
  rclcpp::Subscription<BoolStamped>::SharedPtr word_sub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::string scenario_;
  std::vector<bool> words_;
  std::vector<double> word_ages_;
};

TEST_F(WhoSaysItParks, WhileDataIsMissingNothingIsSaid)
{
  const auto leaving = with(in_the_lane, 0.0, Entry{0.0, false});
  run(leaving, 1.5);  // no route yet
  EXPECT_EQ(scenario_, "") << "the scene is wrong: the selector has all it needs";
  EXPECT_EQ(words_.size(), 0u);
  publish_route();
  expect_word("with the route", leaving, true, 1.0);
}

TEST_F(WhoSaysItParks, InTheParkingLotAlways)
{
  publish_route();
  expect_word("out of the spot, stands", in_the_parking_lot, true, 1.5);
  ASSERT_EQ(scenario_, Scenario::PARKING) << "the scene is wrong";
  expect_word("out of the spot, rolls", with(in_the_parking_lot, 0.5, std::nullopt), true);
}

TEST_F(WhoSaysItParks, InTheLaneWithoutStartPlannerNever)
{
  publish_route();
  expect_word("stands at a light", in_the_lane, false, 1.5);
  ASSERT_EQ(scenario_, Scenario::LANEDRIVING) << "the scene is wrong";
  expect_word("drives", with(in_the_lane, 5.5, std::nullopt), false);
}

TEST_F(WhoSaysItParks, LeavingACustomerUntilItRollsOrHasAWay)
{
  publish_route();
  expect_word("stands, no way", with(in_the_lane, 0.0, Entry{0.0, false}), true, 1.5);
  ASSERT_EQ(scenario_, Scenario::LANEDRIVING) << "the scene is wrong";
  expect_word("begins to roll", with(in_the_lane, 0.05, Entry{0.0, false}), false, 0.25);
  expect_word("stands again, no way", with(in_the_lane, 0.0, Entry{0.0, false}), true, 1.5);
  expect_word("stands, has a way", with(in_the_lane, 0.0, Entry{0.0, true}), false);
  expect_word("New plan while it rolls", with(in_the_lane, 2.0, Entry{0.0, false}), false);
}

// the list is stamped anew every cycle, an entry that is finished stays in it for 10 s
TEST_F(WhoSaysItParks, AnOldEntryInAFreshListSaysNothing)
{
  publish_route();
  expect_word("stands, no way", with(in_the_lane, 0.0, Entry{0.0, false}), true, 1.5);
  expect_word("the entry is 3 s old", with(in_the_lane, 0.0, Entry{3.0, false}), false);
}

TEST_F(WhoSaysItParks, WhenStartPlannerFallsSilentItIsNo)
{
  publish_route();
  expect_word("stands, no way", with(in_the_lane, 0.0, Entry{0.0, false}), true, 1.5);
  expect_word("no list any more", in_the_lane, false, 1.3);
}
