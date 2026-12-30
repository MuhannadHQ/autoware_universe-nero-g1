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

#include "interface.hpp"
#include "manager.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_test_utils/mock_data_parser.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace
{
using autoware::behavior_path_planner::AvoidanceByLaneChangeInterface;
using autoware::behavior_path_planner::AvoidanceByLaneChangeModuleManager;
using autoware::behavior_path_planner::BehaviorModuleOutput;
using autoware::behavior_path_planner::LaneChangeBase;
using autoware::behavior_path_planner::PlannerData;
using autoware::behavior_path_planner::SceneModuleInterface;
using autoware::route_handler::Direction;
using autoware::route_handler::RouteHandler;
using autoware_perception_msgs::msg::PredictedObjects;

/// The way from the module that the manager makes to the lane change inside it.
struct Opened : public AvoidanceByLaneChangeInterface
{
  static const LaneChangeBase & lane_change_in(const SceneModuleInterface & module)
  {
    return *(dynamic_cast<const AvoidanceByLaneChangeInterface &>(module).*(&Opened::module_type_));
  }
};

/// A car that stands in the lane at y = -1.75, `beside` [m] from its middle, + to the left.
PredictedObjects car_that_stands(const double x, const double beside)
{
  autoware_perception_msgs::msg::PredictedObject car;
  car.object_id.uuid.fill(7);
  car.existence_probability = 1.0;
  car.classification.resize(1);
  car.classification.front().label = autoware_perception_msgs::msg::ObjectClassification::CAR;
  car.classification.front().probability = 1.0;
  car.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  car.shape.dimensions.x = 4.5;
  car.shape.dimensions.y = 1.8;
  car.shape.dimensions.z = 1.5;
  const auto pose = autoware::test_utils::createPose(x, -1.75 + beside, 0.0, 0.0, 0.0, 0.0);
  car.kinematics.initial_pose_with_covariance.pose = pose;
  autoware_perception_msgs::msg::PredictedPath stays;
  stays.confidence = 1.0;
  stays.time_step = rclcpp::Duration::from_seconds(0.5);
  stays.path.assign(21, pose);
  car.kinematics.predicted_paths = {stays};
  PredictedObjects objects;
  objects.objects = {car};
  return objects;
}
}  // namespace

class SideWithinACycle : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // as on the vehicle: without it a module that waits never finds anything in its way
    setenv("NERO_ABLC_LANES", "1", 1);
    rclcpp::init(0, nullptr);
    using autoware::test_utils::get_absolute_path_to_config;
    auto options = rclcpp::NodeOptions{};
    const auto module_config = [](const std::string & module) {
      return get_absolute_path_to_config(
        "autoware_behavior_path_" + module + "_module", module + ".param.yaml");
    };
    autoware::test_utils::updateNodeOptions(
      options,
      {get_absolute_path_to_config("autoware_test_utils", "test_common.param.yaml"),
       get_absolute_path_to_config("autoware_test_utils", "test_nearest_search.param.yaml"),
       get_absolute_path_to_config("autoware_test_utils", "test_vehicle_info.param.yaml"),
       get_absolute_path_to_config(
         "autoware_behavior_path_planner", "behavior_path_planner.param.yaml"),
       get_absolute_path_to_config(
         "autoware_behavior_path_planner", "drivable_area_expansion.param.yaml"),
       get_absolute_path_to_config(
         "autoware_behavior_path_planner", "scene_module_manager.param.yaml"),
       module_config("lane_change"), module_config("static_obstacle_avoidance"),
       module_config("avoidance_by_lane_change")});
    // the test asks what is decided, not how fast this machine is
    options.append_parameter_override("lane_change.time_limit", 1.0e6);
    node_ = std::make_shared<rclcpp::Node>("test_side_within_a_cycle", options);

    planner_data_->init_parameters(*node_);
    auto route_handler = std::make_shared<RouteHandler>(autoware::test_utils::make_map_bin_msg(
      autoware::test_utils::get_absolute_path_to_lanelet_map("autoware_test_utils", "2km_test.osm"),
      5.0));
    const auto route =
      autoware::test_utils::parse<std::optional<autoware_planning_msgs::msg::LaneletRoute>>(
        autoware::test_utils::get_absolute_path_to_route(
          "autoware_route_handler", "lane_change_test_route.yaml"));
    ASSERT_TRUE(route);
    route_handler->setRoute(*route);
    planner_data_->route_handler = route_handler;

    manager_.init(node_.get());
    module_ = manager_.createNewSceneModuleInstance();
  }

  void TearDown() override
  {
    module_ = nullptr;
    planner_data_ = nullptr;
    node_ = nullptr;
    rclcpp::shutdown();
  }

  /// One cycle of the planner, 5 m/s in the middle of the right lane, a tenth of a second later.
  void run_cycle(const PredictedObjects & objects)
  {
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = rclcpp::Time(100, 100000000U * cycle_);
    odometry.pose.pose =
      autoware::test_utils::createPose(1.0 + 0.5 * cycle_, -1.75, 0.0, 0.0, 0.0, 0.0);
    odometry.twist.twist.linear.x = 5.0;
    ++cycle_;
    planner_data_->self_odometry = std::make_shared<nav_msgs::msg::Odometry>(odometry);
    planner_data_->self_acceleration =
      std::make_shared<geometry_msgs::msg::AccelWithCovarianceStamped>();
    planner_data_->dynamic_object = std::make_shared<PredictedObjects>(objects);

    const auto & route_handler = *planner_data_->route_handler;
    lanelet::ConstLanelet lane;
    ASSERT_TRUE(route_handler.getClosestLaneletWithinRoute(odometry.pose.pose, &lane));
    BehaviorModuleOutput before;
    before.path = route_handler.getCenterLinePath(
      route_handler.getLaneletSequence(
        lane, odometry.pose.pose, planner_data_->parameters.backward_path_length,
        planner_data_->parameters.forward_path_length),
      0.0, std::numeric_limits<double>::max());
    before.reference_path = before.path;

    module_->setData(planner_data_);
    module_->setPreviousModuleOutput(before);
    if (cycle_ == 1) module_->onEntry();
    module_->updateData();
  }

  [[nodiscard]] Direction side() const { return Opened::lane_change_in(*module_).getDirection(); }

  std::uint32_t cycle_{0};
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<PlannerData> planner_data_ = std::make_shared<PlannerData>();
  AvoidanceByLaneChangeModuleManager manager_;
  std::unique_ptr<SceneModuleInterface> module_;
};

TEST_F(SideWithinACycle, thePathOfThisCycleIsMeasuredOnTheSideThatItWasSearchedFor)
{
  // The side is chosen anew in the middle of a cycle, after the lanes of this cycle are known:
  // they, the search and what the body may not cross belong to the side before.
  constexpr double on_the_right = -1.2;
  constexpr double on_the_left = 1.2;
  constexpr int most_cycles = 10;  // nobody is in the way: it may go after half a second
  for (int i = 0; i < most_cycles && !module_->isExecutionReady(); ++i) {
    run_cycle(car_that_stands(60.0, on_the_right));
    ASSERT_EQ(side(), Direction::LEFT);
  }
  ASSERT_TRUE(module_->isExecutionReady()) << cycle_ << " cycles";

  run_cycle(car_that_stands(60.0, on_the_left));
  ASSERT_EQ(side(), Direction::RIGHT);
  EXPECT_TRUE(module_->isExecutionReady());
}
