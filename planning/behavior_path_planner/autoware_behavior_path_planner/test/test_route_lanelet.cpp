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

// In which lane of the route the planner takes the robot to be.

#include "autoware/behavior_path_planner/planner_manager.hpp"
#include "autoware_test_utils/autoware_test_utils.hpp"
#include "autoware_test_utils/mock_data_parser.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
using autoware::behavior_path_planner::PlannerData;
using autoware::behavior_path_planner::BehaviorModuleOutput;
using autoware::behavior_path_planner::CandidateOutput;
using autoware::behavior_path_planner::PlannerManager;
using autoware::behavior_path_planner::SceneModuleInterface;
using autoware::behavior_path_planner::SceneModuleManagerInterface;
using autoware::behavior_path_planner::SceneModuleVisitor;
using autoware::route_handler::RouteHandler;
using autoware::test_utils::get_absolute_path_to_config;
using autoware_adapi_v1_msgs::msg::OperationModeState;

/// What a test tells a module to do.
struct Script
{
  bool wanted{true};
  bool finished{false};
  bool moves_to_another_lane{false};
  bool keeps_its_path{false};  // goes on with the path of its first cycle, as a pull-out does
  double beside{0.0};          // [m] its path beside the one it gets, + to the left
};

class ScriptedModule : public SceneModuleInterface
{
public:
  ScriptedModule(const std::string & name, rclcpp::Node & node, const Script & script)
  : SceneModuleInterface{name, node, {}, {}, nullptr}, script_{script}
  {
  }
  void updateModuleParams(const std::any &) override {}
  void acceptVisitor(const std::shared_ptr<SceneModuleVisitor> &) const override {}
  bool isExecutionRequested() const override { return script_.wanted; }
  bool isExecutionReady() const override { return true; }
  bool isCurrentRouteLaneletToBeReset() const override { return script_.moves_to_another_lane; }

private:
  bool canTransitSuccessState() override { return script_.finished; }
  bool canTransitFailureState() override { return false; }
  CandidateOutput planCandidate() const override { return CandidateOutput{}; }
  BehaviorModuleOutput plan() override
  {
    if (first_ && script_.keeps_its_path) {
      return *first_;
    }
    auto output = getPreviousModuleOutput();
    for (auto & point : output.path.points) {
      point.point.pose.position.y += script_.beside;
    }
    first_ = output;
    return output;
  }

  const Script & script_;
  std::optional<BehaviorModuleOutput> first_;
};

class ScriptedManager : public SceneModuleManagerInterface
{
public:
  ScriptedManager(const std::string & name, rclcpp::Node & node)
  : SceneModuleManagerInterface{name}
  {
    init(&node);
  }
  void init(rclcpp::Node * node) override { initInterface(node, {}); }
  void updateModuleParams(const std::vector<rclcpp::Parameter> &) override {}

  Script script;

private:
  std::unique_ptr<SceneModuleInterface> createNewSceneModuleInstance() override
  {
    return std::make_unique<ScriptedModule>(name_, *node_, script);
  }
};

class RouteLanelet : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    const std::string utils{"autoware_test_utils"};
    const std::string planner{"autoware_behavior_path_planner"};
    autoware::test_utils::updateNodeOptions(
      options, {get_absolute_path_to_config(utils, "test_common.param.yaml"),
                get_absolute_path_to_config(utils, "test_nearest_search.param.yaml"),
                get_absolute_path_to_config(utils, "test_vehicle_info.param.yaml"),
                get_absolute_path_to_config(planner, "behavior_path_planner.param.yaml"),
                get_absolute_path_to_config(planner, "drivable_area_expansion.param.yaml"),
                get_absolute_path_to_config(planner, "scene_module_manager.param.yaml")});
    node_ = std::make_shared<rclcpp::Node>("test_route_lanelet", options);
    manager_ = std::make_unique<PlannerManager>(*node_);
    data_->init_parameters(*node_);
    const auto map = autoware::test_utils::make_map_bin_msg(
      autoware::test_utils::get_absolute_path_to_lanelet_map(utils, "2km_test.osm"), 5.0);
    data_->route_handler = std::make_shared<RouteHandler>(map);
    const auto route =
      autoware::test_utils::parse<std::optional<autoware_planning_msgs::msg::LaneletRoute>>(
        autoware::test_utils::get_absolute_path_to_route(
          "autoware_route_handler", "lane_change_test_route.yaml"));
    ASSERT_TRUE(route.has_value());
    data_->route_handler->setRoute(*route);
    data_->dynamic_object = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
  }

  void TearDown() override
  {
    manager_.reset();
    data_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  /// [m] beside the middle between the two lanes of the route's start, + to the left
  void drive_at(const double lateral, const std::uint8_t mode)
  {
    nav_msgs::msg::Odometry odometry;
    odometry.header.frame_id = "map";
    odometry.pose.pose = autoware::test_utils::createPose(-50.0, lateral, 0.0, 0.0, 0.0, 0.0);
    data_->self_odometry = std::make_shared<nav_msgs::msg::Odometry>(odometry);
    OperationModeState state;
    state.mode = mode;
    state.is_autoware_control_enabled = true;
    data_->operation_mode = std::make_shared<OperationModeState>(state);
  }

  /// The planned path goes along the lane the robot stands in.
  bool is_planned_in_its_lane()
  {
    const auto path = manager_->run(data_).path;
    const auto & ego = data_->self_odometry->pose.pose.position;
    return std::any_of(path.points.begin(), path.points.end(), [&](const auto & point) {
      const auto & at = point.point.pose.position;
      return std::hypot(at.x - ego.x, at.y - ego.y) < 2.0;
    });
  }

  /// A module of its own slot behind those that are there already.
  std::shared_ptr<ScriptedManager> add_slot(const std::string & name)
  {
    auto manager = std::make_shared<ScriptedManager>(name, *node_);
    manager_->registerSceneModuleManager(manager);
    manager_->configureModuleSlot({{name}});
    return manager;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<PlannerManager> manager_;
  std::shared_ptr<PlannerData> data_ = std::make_shared<PlannerData>();
};
}  // namespace

TEST_F(RouteLanelet, followsTheOperatorIntoAnotherLaneOfTheRoute)
{
  // 19:48 on 22 December: the operator drove the robot by remote into the lane it needed and gave
  // it back. The planner still took it to be in the lane beside, ran a change into the lane it
  // stood in, cancelled that and steered 3 m out of it.
  constexpr double one_lane = 1.75;
  constexpr double other_lane = -1.75;
  drive_at(one_lane, OperationModeState::AUTONOMOUS);
  ASSERT_TRUE(is_planned_in_its_lane());
  drive_at(other_lane, OperationModeState::REMOTE);
  EXPECT_TRUE(is_planned_in_its_lane());
  drive_at(other_lane, OperationModeState::AUTONOMOUS);
  EXPECT_TRUE(is_planned_in_its_lane());
}

TEST_F(RouteLanelet, endsAPullOutWithTheLaneThatAChangeHasLeft)
{
  // 16:12 on 22 December, in the simulator: a change that was made while the pull-out of the start
  // still ran. When it ended, the path of the pull-out, in the lane it had left, was the plan for
  // 0.4 s, 3.2 m beside the robot: an emergency stop.
  constexpr double old_lane = -1.75;
  constexpr double new_lane = 1.75;
  const auto pull_out = add_slot("start_planner");
  const auto change = add_slot("lane_change_left");
  pull_out->script.keeps_its_path = true;
  change->script.moves_to_another_lane = true;
  change->script.beside = new_lane - old_lane;
  drive_at(old_lane, OperationModeState::AUTONOMOUS);
  manager_->run(data_);
  ASSERT_EQ(manager_->approved_modules().size(), 2UL);

  drive_at(new_lane, OperationModeState::AUTONOMOUS);
  change->script.finished = true;
  change->script.wanted = false;
  pull_out->script.wanted = false;
  EXPECT_TRUE(is_planned_in_its_lane());  // the last path of the change itself
  EXPECT_TRUE(is_planned_in_its_lane());
  EXPECT_TRUE(manager_->approved_modules().empty());
}

TEST_F(RouteLanelet, goesOnWithAPullOutAfterAModuleThatStaysInItsLane)
{
  constexpr double lane = 1.75;
  const auto pull_out = add_slot("start_planner");
  const auto other = add_slot("static_obstacle_avoidance");
  drive_at(lane, OperationModeState::AUTONOMOUS);
  manager_->run(data_);
  ASSERT_EQ(manager_->approved_modules().size(), 2UL);

  other->script.finished = true;
  other->script.wanted = false;
  manager_->run(data_);
  ASSERT_EQ(manager_->approved_modules().size(), 1UL);
  EXPECT_EQ(manager_->approved_modules().front()->name(), "start_planner");
}
