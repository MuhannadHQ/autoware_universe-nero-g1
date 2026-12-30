// Copyright 2024 TIER IV, Inc.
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

#include "autoware/behavior_path_lane_change_module/decision/stop_place.hpp"
#include "autoware/behavior_path_lane_change_module/interface.hpp"
#include "autoware/behavior_path_lane_change_module/manager.hpp"
#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/structs/data.hpp"
#include "autoware/behavior_path_lane_change_module/utils/path.hpp"
#include "autoware/behavior_path_planner_common/data_manager.hpp"
#include "autoware_test_utils/autoware_test_utils.hpp"
#include "autoware_test_utils/mock_data_parser.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <autoware/motion_utils/trajectory/interpolation.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_sampler_common/transform/spline_transform.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>

#include <dlfcn.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using autoware::behavior_path_planner::FilteredLanesObjects;
using autoware::behavior_path_planner::LaneChangeInterface;
using autoware::behavior_path_planner::LaneChangeModuleManager;
using autoware::behavior_path_planner::LaneChangeModuleType;
using autoware::behavior_path_planner::NormalLaneChange;
using autoware::behavior_path_planner::PlannerData;
using autoware::behavior_path_planner::lane_change::CommonDataPtr;
using autoware::behavior_path_planner::lane_change::LCParamPtr;
using autoware::behavior_path_planner::lane_change::RouteHandlerPtr;
using autoware::route_handler::Direction;
using autoware::route_handler::RouteHandler;
using autoware::test_utils::get_absolute_path_to_config;
using autoware::test_utils::get_absolute_path_to_lanelet_map;
using autoware::test_utils::get_absolute_path_to_route;
using autoware_internal_planning_msgs::msg::PathWithLaneId;
using autoware_map_msgs::msg::LaneletMapBin;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_planning_msgs::msg::LaneletRoute;
using geometry_msgs::msg::Pose;

/// Counts what one search asks for, and how often for the very same thing: the line of the target
/// lane, the curve through it, the lanes of a point. The module calls them through its library's
/// table, so these definitions come first and hand on to the real ones.
namespace asked
{
struct Count
{
  std::map<std::vector<double>, int> inputs;
  void note(std::vector<double> input) { ++inputs[std::move(input)]; }
  [[nodiscard]] int all() const
  {
    int sum = 0;
    for (const auto & [input, times] : inputs) sum += times;
    return sum;
  }
  [[nodiscard]] int again() const { return all() - static_cast<int>(inputs.size()); }
};
Count line;        // NOLINT
Count curve;       // NOLINT
int lane_ids = 0;  // NOLINT, how often the lanes of a point are looked up
int whole_edges = 0;  // NOLINT, how often a whole edge of a lane is searched for one point
int joined = 0;       // NOLINT, how often the target lanes are joined into one
int lengths = 0;      // NOLINT, how often a length along a path is summed from a position

template <class F>
F real(const char * name)
{
  return reinterpret_cast<F>(dlsym(RTLD_NEXT, name));  // NOLINT
}
}  // namespace asked

using PathPoints = std::vector<autoware_internal_planning_msgs::msg::PathPointWithLaneId>;
extern "C" double length_from_a_position(
  const PathPoints & points, const geometry_msgs::msg::Point & position, size_t index)
  __asm__("_ZN8autoware12motion_utils19calcSignedArcLengthISt6vectorIN31autoware_internal_planning_"
          "msgs3msg20PathPointWithLaneId_ISaIvEEESaIS7_EEEEdRKT_RKN13geometry_msgs3msg6Point_IS6_"
          "EEm");
double length_from_a_position(
  const PathPoints & points, const geometry_msgs::msg::Point & position, size_t index)
{
  ++asked::lengths;
  static const auto sum = asked::real<decltype(&length_from_a_position)>(
    "_ZN8autoware12motion_utils19calcSignedArcLengthISt6vectorIN31autoware_internal_planning_msgs3"
    "msg20PathPointWithLaneId_ISaIvEEESaIS7_EEEEdRKT_RKN13geometry_msgs3msg6Point_IS6_EEm");
  return sum(points, position, index);
}

namespace autoware::sampler_common::transform
{
Spline2D::Spline2D(const std::vector<double> & x, const std::vector<double> & y)
{
  auto input = x;
  input.insert(input.end(), y.begin(), y.end());
  asked::curve.note(std::move(input));
  using Build = void (*)(Spline2D *, const std::vector<double> &, const std::vector<double> &);
  static const auto build =
    asked::real<Build>("_ZN8autoware14sampler_common9transform8Spline2DC1ERKSt6vectorIdSaIdEES7_");
  build(this, x, y);
}
}  // namespace autoware::sampler_common::transform

namespace autoware::behavior_path_planner::utils
{
PathWithLaneId resamplePathWithSpline(
  const PathWithLaneId & path, const double interval, const bool keep_input_points,
  const std::pair<double, double> target_section)
{
  std::vector<double> input{interval, target_section.first, target_section.second};
  for (const auto & p : path.points) {
    input.push_back(p.point.pose.position.x);
    input.push_back(p.point.pose.position.y);
  }
  asked::line.note(std::move(input));
  using Resample =
    PathWithLaneId (*)(const PathWithLaneId &, double, bool, std::pair<double, double>);
  static const auto resample = asked::real<Resample>(
    "_ZN8autoware21behavior_path_planner5utils22resamplePathWithSplineERKN31autoware_internal_"
    "planning_msgs3msg15PathWithLaneId_ISaIvEEEdbSt4pairIddE");
  return resample(path, interval, keep_input_points, target_section);
}
}  // namespace autoware::behavior_path_planner::utils

namespace autoware::behavior_path_planner::utils
{
double getSignedDistanceFromLaneBoundary(
  const lanelet::ConstLanelet & lanelet, const geometry_msgs::msg::Point & position, bool left_side)
{
  ++asked::whole_edges;
  using Ask = double (*)(const lanelet::ConstLanelet &, const geometry_msgs::msg::Point &, bool);
  static const auto ask = asked::real<Ask>(
    "_ZN8autoware21behavior_path_"
    "planner5utils33getSignedDistanceFromLaneBoundaryERKN7lanelet12Const"
    "LaneletERKN13geometry_msgs3msg6Point_ISaIvEEEb");
  return ask(lanelet, position, left_side);
}
}  // namespace autoware::behavior_path_planner::utils

namespace lanelet::utils
{
lanelet::ConstLanelet combineLaneletsShape(const lanelet::ConstLanelets & lanelets)
{
  ++asked::joined;
  using Join = lanelet::ConstLanelet (*)(const lanelet::ConstLanelets &);
  static const auto join = asked::real<Join>(
    "_ZN7lanelet5utils20combineLaneletsShapeERKSt6vectorINS_12ConstLaneletESaIS2_EE");
  return join(lanelets);
}
}  // namespace lanelet::utils

namespace autoware::behavior_path_planner::utils::lane_change
{
std::vector<int64_t> replace_with_sorted_ids(
  const std::vector<int64_t> & current_lane_ids,
  const std::vector<std::vector<int64_t>> & sorted_lane_ids, std::vector<int64_t> & prev_lane_ids,
  std::vector<int64_t> & prev_sorted_lane_ids)
{
  ++asked::lane_ids;
  using Replace = std::vector<int64_t> (*)(
    const std::vector<int64_t> &, const std::vector<std::vector<int64_t>> &, std::vector<int64_t> &,
    std::vector<int64_t> &);
  static const auto replace = asked::real<Replace>(
    "_ZN8autoware21behavior_path_planner5utils11lane_change23replace_with_sorted_"
    "idsERKSt6vectorIlSa"
    "IlEERKS3_IS5_SaIS5_EERS5_SC_");
  return replace(current_lane_ids, sorted_lane_ids, prev_lane_ids, prev_sorted_lane_ids);
}
}  // namespace autoware::behavior_path_planner::utils::lane_change

namespace
{
/// The lane change with what the way back is drawn from.
class OpenLaneChange : public NormalLaneChange
{
public:
  using NormalLaneChange::across_;
  using NormalLaneChange::angled_;
  using NormalLaneChange::ask_across;
  using NormalLaneChange::body_over_line;
  using NormalLaneChange::covers_prepare_phase;
  using NormalLaneChange::direction_;
  using NormalLaneChange::distance_to_waiting_place;
  using NormalLaneChange::ego_lateral;
  using NormalLaneChange::end_of_change_on;
  using NormalLaneChange::end_reason_;
  using NormalLaneChange::evades_to;
  using NormalLaneChange::filtered_objects_;
  using NormalLaneChange::gap_lane_width_;
  using NormalLaneChange::gentle_shapes;
  using NormalLaneChange::get_lane_change_paths;
  using NormalLaneChange::get_target_lanes;
  using NormalLaneChange::get_target_objects;
  using NormalLaneChange::is_body_in_target_lane;
  using NormalLaneChange::isLaneChangePathSafe;
  using NormalLaneChange::keeps_place;
  using NormalLaneChange::lean_offset;
  using NormalLaneChange::lean_while_waiting;
  using NormalLaneChange::may_feel_out;
  using NormalLaneChange::memory_;
  using NormalLaneChange::needed_view_;
  using NormalLaneChange::NormalLaneChange;
  using NormalLaneChange::passes_standing_object_closely;
  using NormalLaneChange::path_search_;
  using NormalLaneChange::phase_;
  using NormalLaneChange::prev_module_output_;
  using NormalLaneChange::rear_view_;
  using NormalLaneChange::slow_down_to;
  using NormalLaneChange::standing_vehicles_passed_with_room;
  using NormalLaneChange::status_;
  using NormalLaneChange::stay_for_passing;
  using NormalLaneChange::stop_place_;
  using NormalLaneChange::update_phase;
  using NormalLaneChange::way_back_closed_by_;
  using NormalLaneChange::what_check_found;
};

/// Something 5.7 m long and 2.1 m wide that points along the road.
autoware_perception_msgs::msg::PredictedObject object_at(
  const std::uint8_t label, const double x, const double y, const double speed)
{
  autoware_perception_msgs::msg::PredictedObject object;
  object.object_id.uuid.fill(7);
  object.existence_probability = 1.0;
  autoware_perception_msgs::msg::ObjectClassification classification;
  classification.label = label;
  classification.probability = 1.0;
  object.classification = {classification};
  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 5.7;
  object.shape.dimensions.y = 2.1;
  object.shape.dimensions.z = 2.5;
  const auto pose = autoware::test_utils::createPose(x, y, 0.0, 0.0, 0.0, 0.0);
  object.kinematics.initial_pose_with_covariance.pose = pose;
  object.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
  autoware_perception_msgs::msg::PredictedPath stays;
  stays.confidence = 1.0;
  stays.time_step = rclcpp::Duration::from_seconds(0.5);
  stays.path.assign(41, pose);
  object.kinematics.predicted_paths = {stays};
  return object;
}

/// A change that drives at y = `from` up to x = `start` and is at y = -1.75 `length` farther on.
autoware::behavior_path_planner::LaneChangePath change_at(
  const double from, const double start, const double length, const double speed)
{
  autoware::behavior_path_planner::LaneChangePath change;
  constexpr double to = -1.75;
  for (double x = 20.0; x <= 120.0; x += 1.0) {
    const double share = std::clamp((x - start) / length, 0.0, 1.0);
    const double slope = (to - from) * M_PI / (2.0 * length) * std::sin(M_PI * share);
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose = autoware::test_utils::createPose(
      x, from + (to - from) * (1.0 - std::cos(M_PI * share)) / 2.0, 0.0, 0.0, 0.0,
      std::atan(slope));
    point.point.longitudinal_velocity_mps = static_cast<float>(speed);
    change.path.points.push_back(point);
  }
  change.info.lane_changing_start =
    autoware::test_utils::createPose(start, from, 0.0, 0.0, 0.0, 0.0);
  change.info.lane_changing_end =
    autoware::test_utils::createPose(start + length, to, 0.0, 0.0, 0.0, 0.0);
  return change;
}

/// The module around it, as the planner manager asks it.
class OpenInterface : public LaneChangeInterface
{
public:
  using LaneChangeInterface::canTransitSuccessState;
  using LaneChangeInterface::clearWaitingApproval;
  using LaneChangeInterface::LaneChangeInterface;
  using LaneChangeInterface::waitApproval;
};
using RtcMap =
  std::unordered_map<std::string, std::shared_ptr<autoware::rtc_interface::RTCInterface>>;
using MarkerMap = std::unordered_map<
  std::string,
  std::shared_ptr<
    autoware::objects_of_interest_marker_interface::ObjectsOfInterestMarkerInterface>>;
}  // namespace

class TestNormalLaneChange : public ::testing::Test
{
public:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    init_param();
    init_module();
  }

  void init_param()
  {
    auto node_options = get_node_options();
    auto node = rclcpp::Node(name_, node_options);
    planner_data_->init_parameters(node);
    lc_param_ptr_ = LaneChangeModuleManager::set_params(&node, node.get_name());
    planner_data_->route_handler = init_route_handler();

    ego_pose_ = autoware::test_utils::createPose(-50.0, 1.75, 0.0, 0.0, 0.0, 0.0);
    planner_data_->self_odometry = set_odometry(ego_pose_);
    const auto objects_file =
      ament_index_cpp::get_package_share_directory("autoware_behavior_path_lane_change_module") +
      "/test_data/test_object_filter.yaml";

    YAML::Node yaml_node = YAML::LoadFile(objects_file);
    const auto objects = autoware::test_utils::parse<PredictedObjects>(yaml_node);
    planner_data_->dynamic_object = std::make_shared<PredictedObjects>(objects);
  }

  void init_module()
  {
    normal_lane_change_ =
      std::make_shared<OpenLaneChange>(lc_param_ptr_, lc_type_, lc_direction_);
    normal_lane_change_->setData(planner_data_);
    set_previous_approved_path();
  }

  [[nodiscard]] const CommonDataPtr & get_common_data_ptr() const
  {
    return normal_lane_change_->common_data_ptr_;
  }

  [[nodiscard]] rclcpp::NodeOptions get_node_options() const
  {
    auto node_options = rclcpp::NodeOptions{};

    const auto common_param =
      get_absolute_path_to_config(test_utils_dir_, "test_common.param.yaml");
    const auto nearest_search_param =
      get_absolute_path_to_config(test_utils_dir_, "test_nearest_search.param.yaml");
    const auto vehicle_info_param =
      get_absolute_path_to_config(test_utils_dir_, "test_vehicle_info.param.yaml");

    std::string bpp_dir{"autoware_behavior_path_planner"};
    const auto bpp_param = get_absolute_path_to_config(bpp_dir, "behavior_path_planner.param.yaml");
    const auto drivable_area_expansion_param =
      get_absolute_path_to_config(bpp_dir, "drivable_area_expansion.param.yaml");
    const auto scene_module_manager_param =
      get_absolute_path_to_config(bpp_dir, "scene_module_manager.param.yaml");

    std::string lc_dir{"autoware_behavior_path_lane_change_module"};
    const auto lc_param = get_absolute_path_to_config(lc_dir, "lane_change.param.yaml");

    autoware::test_utils::updateNodeOptions(
      node_options, {common_param, nearest_search_param, vehicle_info_param, bpp_param,
                     drivable_area_expansion_param, scene_module_manager_param, lc_param});
    return node_options;
  }

  [[nodiscard]] RouteHandlerPtr init_route_handler() const
  {
    std::string autoware_route_handler_dir{"autoware_route_handler"};
    std::string lane_change_right_test_route_filename{"lane_change_test_route.yaml"};
    std::string lanelet_map_filename{"2km_test.osm"};
    const auto lanelet2_path =
      get_absolute_path_to_lanelet_map(test_utils_dir_, lanelet_map_filename);
    const auto map_bin_msg = autoware::test_utils::make_map_bin_msg(lanelet2_path, 5.0);
    auto route_handler_ptr = std::make_shared<RouteHandler>(map_bin_msg);
    const auto rh_test_route =
      get_absolute_path_to_route(autoware_route_handler_dir, lane_change_right_test_route_filename);
    if (
      const auto route_opt =
        autoware::test_utils::parse<std::optional<LaneletRoute>>(rh_test_route)) {
      route_handler_ptr->setRoute(*route_opt);
    }

    return route_handler_ptr;
  }

  static std::shared_ptr<nav_msgs::msg::Odometry> set_odometry(const Pose & pose)
  {
    nav_msgs::msg::Odometry odom;
    odom.pose.pose = pose;
    return std::make_shared<nav_msgs::msg::Odometry>(odom);
  }

  [[nodiscard]] FilteredLanesObjects & get_filtered_objects() const
  {
    return normal_lane_change_->filtered_objects_;
  }

  /// The plan of the first cycle after a change that stayed across the lanes was given up.
  [[nodiscard]] PathWithLaneId draw_way_back(const PathWithLaneId & last_plan) const
  {
    using autoware::behavior_path_planner::lane_change::SidePlan;
    auto & module = *normal_lane_change_;
    auto & plan = module.memory_->side_plan;
    plan.beside = SidePlan::Beside::lanes;
    plan.last_time = rclcpp::Time(planner_data_->self_odometry->header.stamp);
    plan.way_back = lc_param_ptr_->cancel.firm_return;
    module.note_path(last_plan);
    module.lean_while_waiting();
    return module.prev_module_output_.path;
  }

  /// The reasons for which `FrenetCandidates` refuses these prepare lengths, in their order.
  std::vector<std::pair<std::string, double>> refused_after(
    const std::vector<double> & lengths,
    const std::function<void(autoware::behavior_path_planner::lane_change::CommonData &)> & change);

  void set_previous_approved_path()
  {
    normal_lane_change_->prev_module_output_.path = create_previous_approved_path();
  }

  [[nodiscard]] PathWithLaneId create_previous_approved_path() const
  {
    const auto & common_data_ptr = get_common_data_ptr();
    const auto & route_handler_ptr = common_data_ptr->route_handler_ptr;
    lanelet::ConstLanelet closest_lane;
    const auto current_pose = planner_data_->self_odometry->pose.pose;
    route_handler_ptr->getClosestLaneletWithinRoute(current_pose, &closest_lane);
    const auto backward_distance = common_data_ptr->bpp_param_ptr->backward_path_length;
    const auto forward_distance = common_data_ptr->bpp_param_ptr->forward_path_length;
    const auto current_lanes = route_handler_ptr->getLaneletSequence(
      closest_lane, current_pose, backward_distance, forward_distance);

    return route_handler_ptr->getCenterLinePath(
      current_lanes, 0.0, std::numeric_limits<double>::max());
  }

  void TearDown() override
  {
    normal_lane_change_ = nullptr;
    lc_param_ptr_ = nullptr;
    planner_data_ = nullptr;
    rclcpp::shutdown();
  }

  LCParamPtr lc_param_ptr_;
  std::shared_ptr<OpenLaneChange> normal_lane_change_;
  std::shared_ptr<PlannerData> planner_data_ = std::make_shared<PlannerData>();
  LaneChangeModuleType lc_type_{LaneChangeModuleType::NORMAL};
  Direction lc_direction_{Direction::RIGHT};
  std::string name_{"test_lane_change_scene"};
  std::string test_utils_dir_{"autoware_test_utils"};
  Pose ego_pose_;
};

TEST_F(TestNormalLaneChange, testBaseClassInitialize)
{
  const auto type = normal_lane_change_->getModuleType();
  const auto type_str = normal_lane_change_->getModuleTypeStr();

  ASSERT_EQ(type, LaneChangeModuleType::NORMAL);
  const auto is_type_str = type_str == "NORMAL";
  ASSERT_TRUE(is_type_str);

  ASSERT_EQ(normal_lane_change_->getDirection(), Direction::RIGHT);

  ASSERT_TRUE(get_common_data_ptr());

  ASSERT_TRUE(get_common_data_ptr()->is_data_available());
  ASSERT_FALSE(get_common_data_ptr()->is_lanes_available());
}

TEST_F(TestNormalLaneChange, testUpdateLanes)
{
  constexpr auto is_approved = true;

  normal_lane_change_->update_lanes(is_approved);

  ASSERT_FALSE(get_common_data_ptr()->is_lanes_available());

  normal_lane_change_->update_lanes(!is_approved);

  ASSERT_TRUE(get_common_data_ptr()->is_lanes_available());
}

TEST_F(TestNormalLaneChange, testGetPathWhenInvalid)
{
  constexpr auto is_approved = true;
  normal_lane_change_->update_lanes(!is_approved);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(!is_approved);
  normal_lane_change_->updateLaneChangeStatus();
  const auto & lc_status = normal_lane_change_->getLaneChangeStatus();

  ASSERT_FALSE(lc_status.is_valid_path);
}

// TODO(Azu, Quda): Fix this test
TEST_F(TestNormalLaneChange, DISABLED_testFilteredObjects)
{
  constexpr auto is_approved = true;
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  set_previous_approved_path();

  normal_lane_change_->update_lanes(!is_approved);
  normal_lane_change_->update_filtered_objects();

  const auto & filtered_objects = get_filtered_objects();

  const auto filtered_size =
    filtered_objects.current_lane.size() + filtered_objects.target_lane_leading.size() +
    filtered_objects.target_lane_trailing.size() + filtered_objects.others.size();
  EXPECT_EQ(filtered_size, planner_data_->dynamic_object->objects.size());
  EXPECT_EQ(filtered_objects.current_lane.size(), 1);
  EXPECT_EQ(filtered_objects.target_lane_leading.size(), 2);
  EXPECT_EQ(filtered_objects.target_lane_trailing.size(), 0);
  EXPECT_EQ(filtered_objects.others.size(), 1);
}

TEST_F(TestNormalLaneChange, testGetPathWhenValid)
{
  constexpr auto is_approved = true;
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(!is_approved);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(!is_approved);
  const auto lane_change_required = normal_lane_change_->isLaneChangeRequired();

  ASSERT_TRUE(lane_change_required);

  normal_lane_change_->updateLaneChangeStatus();
  const auto & lc_status = normal_lane_change_->getLaneChangeStatus();

  ASSERT_TRUE(lc_status.is_valid_path);
}

TEST_F(TestNormalLaneChange, aChangePlannedFromAStandIsNotHeldAtItsFirstSpeed)
{
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->trajectory.max_longitudinal_acc = 0.3;  // as on the robot
  parameters->trajectory.min_lane_changing_velocity = 2.0;
  lc_param_ptr_ = parameters;
  init_module();
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 0.0;
  planner_data_->self_odometry = odometry;
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  normal_lane_change_->updateLaneChangeStatus();
  const auto & status = normal_lane_change_->getLaneChangeStatus();
  ASSERT_TRUE(status.is_valid_path);
  const auto & change = status.lane_change_path;
  const double drawn_for = change.info.velocity.lane_changing +
                           change.info.longitudinal_acceleration.lane_changing *
                             change.info.duration.lane_changing;
  EXPECT_LT(drawn_for, 8.0);
  EXPECT_GT(change.info.speed_limit, 1.3 * drawn_for);
  const auto fastest = std::max_element(
    change.path.points.begin(), change.path.points.end(), [](const auto & a, const auto & b) {
      return a.point.longitudinal_velocity_mps < b.point.longitudinal_velocity_mps;
    });
  EXPECT_GT(fastest->point.longitudinal_velocity_mps, 1.3 * drawn_for);
}

TEST_F(TestNormalLaneChange, theWayBackFromAcrossTheLanesNeverGoesOnTowardTheTargetLane)
{
  // 14:38:50 in the simulator: the robot held 1.75 m across for a car that passed. The way back
  // began on the change as it was planned, 1 m farther out, and the robot drove into the car.
  constexpr double centre = 1.75;
  constexpr double held = 1.2;  // [m] to the right
  ego_pose_ = autoware::test_utils::createPose(1.0, centre, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  normal_lane_change_->updateLaneChangeStatus();
  ASSERT_TRUE(normal_lane_change_->getLaneChangeStatus().is_valid_path);

  // the place where the planned change is as far across as the robot is held
  const auto planned = normal_lane_change_->getLaneChangePath().path;
  const auto place = std::find_if(planned.points.begin(), planned.points.end(), [](const auto & p) {
    return p.point.pose.position.y <= centre - held;
  });
  ASSERT_NE(place, planned.points.end());
  ego_pose_.position.x = place->point.pose.position.x;
  ego_pose_.position.y = centre - held;
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 3.3;
  planner_data_->self_odometry = odometry;
  normal_lane_change_->setData(planner_data_);
  normal_lane_change_->update_transient_data(true);
  set_previous_approved_path();

  auto driven = create_previous_approved_path();
  for (auto & point : driven.points) point.point.pose.position.y -= held;
  const auto way_back = draw_way_back(driven);
  double farthest = 0.0;
  for (const auto & point : way_back.points) {
    farthest = std::max(farthest, centre - point.point.pose.position.y);
  }
  EXPECT_NEAR(farthest, held, 0.05);
  EXPECT_LT(centre - way_back.points.back().point.pose.position.y, held);
}

TEST_F(TestNormalLaneChange, theWayBackEndsBeforeTheRobotStands)
{
  // 13:40 in the simulator, build k44: a go was taken back 5.3 m before the last place, 1.12 m out,
  // at 1.7 m/s and turned outward. The way back needed 7 m, the robot stopped after 3 and stood
  // 1.28 m out for 13 s.
  using autoware::behavior_path_planner::lane_change::SidePlan;
  constexpr double centre = 1.75;
  constexpr double reserve = 2.5;  // [m] the waiting stop is so far before the last place
  lc_param_ptr_->stop_before_last_place = reserve;
  // the lean it had there, whatever the width of this vehicle and this lane
  const auto lean_is = [&](const double lean) {
    const double half_width = planner_data_->parameters.vehicle_info.vehicle_width_m / 2.0;
    lc_param_ptr_->lean.inside_line = centre - half_width - lean;
  };
  lean_is(0.94);
  ego_pose_ = autoware::test_utils::createPose(1.0, centre, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  init_module();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  const double to_last_place = get_common_data_ptr()->transient_data.dist_to_terminal_start;

  struct Moment
  {
    double speed;  // [m/s]
    double road;   // [m] to the last place
    double out;    // [m] from the centre of its lane
    double slope;  // [m/m] still going out
  };
  // where it stops, and how much farther out than its lean it is then
  const auto stand_after = [&](const Moment & now) {
    const double x = 1.0 + to_last_place - now.road;
    ego_pose_ = autoware::test_utils::createPose(x, centre - now.out, 0.0, 0.0, 0.0, 0.0);
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = now.speed;
    odometry->header.stamp = rclcpp::Time(100, 0);
    planner_data_->self_odometry = odometry;
    init_module();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    auto driven = create_previous_approved_path();
    for (auto & point : driven.points) {
      auto & position = point.point.pose.position;
      position.y -= now.out + now.slope * (position.x - x);
    }
    normal_lane_change_->note_path(driven);
    auto & plan = normal_lane_change_->memory_->side_plan;
    plan.beside = SidePlan::Beside::change_path;
    plan.last_time = rclcpp::Time(odometry->header.stamp);
    plan.way_back = lc_param_ptr_->cancel.gentle_return;
    normal_lane_change_->update_transient_data(false);  // it draws the lean

    auto path = normal_lane_change_->prev_module_output_.path;
    constexpr bool is_waiting = true;
    normal_lane_change_->insert_stop_point(
      normal_lane_change_->get_current_lanes(), path, is_waiting);
    const auto stop = normal_lane_change_->getStopPose();
    EXPECT_TRUE(stop);
    const double ahead = stop ? stop->pose.position.x - x : 0.0;
    return std::pair{ahead, normal_lane_change_->lean_offset(ahead) - plan.ramp.target()};
  };
  for (const auto & moment :
       {Moment{1.7, 5.3, 1.12, 0.18}, Moment{1.2, 4.5, 1.1, 0.1}, Moment{1.5, 6.0, 1.2, 0.1}}) {
    const auto [ahead, farther_out] = stand_after(moment);
    EXPECT_LT(farther_out, 0.05) << moment.road << " m before the last place";
    EXPECT_LT(ahead, moment.road - 0.4) << "it stands on its last place";
  }
  // three times as far to come back in the same moment: what is left is small
  lean_is(0.55);
  EXPECT_LT(stand_after({1.7, 5.3, 1.12, 0.18}).second, 0.1);
  lean_is(0.94);
  // it has not reached its lean yet: moving out is no way back, and the stop does not wait for it
  EXPECT_NEAR(stand_after({1.7, 5.3, 0.3, 0.0}).first, 5.3 - reserve, 0.3);
  // with road enough it stops where it always waits
  const auto [ahead, farther_out] = stand_after({1.7, 25.0, 1.12, 0.18});
  EXPECT_NEAR(ahead, 25.0 - reserve, 0.3);
  EXPECT_LT(farther_out, 0.05);
}

TEST_F(TestNormalLaneChange, theNextInstanceGoesOnWithThePlanInTheCycleInWhichAChangeIsTakenBack)
{
  // 16:27 in the simulator: back inside its own lane the change ended, and the next instance drew no
  // lean in that cycle, because a change still ran in it. The plan jumped by 1.2 m to the centre of
  // the lane, and the robot stopped hard.
  constexpr double centre = 1.75;
  constexpr double leaned = 0.7;  // [m] to the right
  ego_pose_ = autoware::test_utils::createPose(1.0, centre, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  normal_lane_change_->updateLaneChangeStatus();
  ASSERT_TRUE(normal_lane_change_->getLaneChangeStatus().is_valid_path);

  const auto planned = normal_lane_change_->getLaneChangePath().path;
  const auto place = std::find_if(planned.points.begin(), planned.points.end(), [](const auto & p) {
    return p.point.pose.position.y <= centre - leaned;
  });
  ASSERT_NE(place, planned.points.end());
  ego_pose_.position.x = place->point.pose.position.x;
  ego_pose_.position.y = centre - leaned;
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 1.6;
  odometry->header.stamp = rclcpp::Time(100, 0);
  planner_data_->self_odometry = odometry;
  normal_lane_change_->setData(planner_data_);
  normal_lane_change_->update_transient_data(true);
  set_previous_approved_path();
  auto driven = create_previous_approved_path();
  for (auto & point : driven.points) point.point.pose.position.y -= leaned;
  normal_lane_change_->note_path(driven);

  using autoware::behavior_path_planner::lane_change::decision::Answer;
  using autoware::behavior_path_planner::lane_change::decision::PhaseInput;
  normal_lane_change_->begin_change();
  normal_lane_change_->note_path(normal_lane_change_->generateOutput().path);
  PhaseInput now;
  now.is_approved = true;
  now.over_line = -0.4;
  now.answer = Answer::no;
  now.is_danger = true;
  normal_lane_change_->update_phase(now);
  ASSERT_FALSE(normal_lane_change_->phase().is_running());
  normal_lane_change_->leave_plan();

  const auto before = normal_lane_change_;
  init_module();
  normal_lane_change_->share_memory(before->memory_);
  normal_lane_change_->setData(planner_data_);
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);  // it draws the lean
  const auto & path = normal_lane_change_->prev_module_output_.path;
  const auto offset =
    autoware::motion_utils::calcLateralOffset(path.points, ego_pose_.position);
  EXPECT_NEAR(offset, 0.0, 0.05);
}

TEST_F(TestNormalLaneChange, atWalkingPaceItFeelsItsWayIntoAHiddenLaneAtOnce)
{
  // Ahmed's labels of 22 December, 13:40: "Go now", three times. The robot rolled at 0.8 m/s and
  // waited 6 s for its lean before it moved out to see.
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  for (const double speed : {0.0, 0.8, 1.5, 3.0, 5.5}) {
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = speed;
    planner_data_->self_odometry = odometry;
    normal_lane_change_->setData(planner_data_);
    set_previous_approved_path();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);
    normal_lane_change_->observe_cars();
    EXPECT_EQ(normal_lane_change_->may_feel_out(), speed <= 1.5) << speed;
  }
}

TEST_F(TestNormalLaneChange, intoAHiddenLaneItGoesBriskly)
{
  // 19:29:51 on 22 December in the simulator, build k34: into a lane it saw 21 m far the robot took
  // a gentle shape of 10 s. After 7 s it was 0.3 m over; then a car came, and the change was taken
  // back.
  using autoware::behavior_path_planner::lane_change::GentleShapes;
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 1.5;
  planner_data_->self_odometry = odometry;
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  normal_lane_change_->observe_cars();
  ASSERT_TRUE(normal_lane_change_->rear_view_.has_value());
  constexpr double shift = 3.5;
  normal_lane_change_->needed_view_ = 36.0;
  normal_lane_change_->rear_view_->length = 60.0;
  EXPECT_NE(normal_lane_change_->gentle_shapes(shift, 1.5), GentleShapes::none);
  normal_lane_change_->rear_view_->length = 21.0;
  EXPECT_EQ(normal_lane_change_->gentle_shapes(shift, 1.5), GentleShapes::none);
}

TEST_F(TestNormalLaneChange, aStandingTruckDoesNotTakeBackAGoInTheNextCycle)
{
  // 19:40:20 on 22 December in the simulator, build k37: beside a truck that stood in the turn lane
  // the change was approved and taken back three and four times, each time within a second.
  using autoware_perception_msgs::msg::ObjectClassification;
  using autoware_perception_msgs::msg::Shape;
  const auto look = [&] {
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);
  };
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  init_module();
  look();
  const double to_last_place = get_common_data_ptr()->transient_data.dist_to_terminal_start;
  int goes = 0;
  int holds = 0;
  for (const auto & [speed, left] :
       {std::pair{2.0, 5.0}, std::pair{2.0, 15.0}, std::pair{4.0, 15.0}, std::pair{4.0, 30.0}}) {
    // so near its last place it does not wait until it has passed the truck
    const double x = 1.0 + to_last_place - left;
    ego_pose_ = autoware::test_utils::createPose(x, 1.75, 0.0, 0.0, 0.0, 0.0);
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = speed;
    planner_data_->self_odometry = odometry;
    for (double ahead = 5.0; ahead < 90.0; ahead += 1.0) {
      autoware_perception_msgs::msg::PredictedObject truck;
      truck.object_id.uuid.fill(7);
      truck.existence_probability = 1.0;
      ObjectClassification label;
      label.label = ObjectClassification::TRUCK;
      label.probability = 1.0;
      truck.classification = {label};
      truck.shape.type = Shape::BOUNDING_BOX;
      truck.shape.dimensions.x = 5.7;
      truck.shape.dimensions.y = 2.1;
      truck.shape.dimensions.z = 2.5;
      const auto pose = autoware::test_utils::createPose(
        ego_pose_.position.x + ahead, -1.75, 0.0, 0.0, 0.0, 0.0);
      truck.kinematics.initial_pose_with_covariance.pose = pose;
      autoware_perception_msgs::msg::PredictedPath stands;
      stands.confidence = 1.0;
      stands.time_step = rclcpp::Duration::from_seconds(0.5);
      stands.path.assign(21, pose);
      truck.kinematics.predicted_paths = {stands};
      auto objects = std::make_shared<PredictedObjects>();
      objects->header.stamp = odometry->header.stamp;
      objects->objects = {truck};
      planner_data_->dynamic_object = objects;
      init_module();
      look();
      normal_lane_change_->observe_cars();
      normal_lane_change_->updateLaneChangeStatus();
      if (!normal_lane_change_->path_search_.safe_since) {  // no path is clear
        ++holds;
        continue;
      }
      ++goes;
      EXPECT_TRUE(normal_lane_change_->isApprovedPathSafe().is_safe)
        << "truck " << ahead << " m ahead, " << speed << " m/s, " << left << " m to the last place";
    }
  }
  EXPECT_GT(goes, 10);
  EXPECT_GT(holds, 10);
}

TEST_F(TestNormalLaneChange, whoeverStandsIsPassedWithRoomNotWithABox)
{
  // 19:40:20 on 22 December in the simulator, builds k37 to k45: the change goes around the front
  // of a truck that stands in the turn lane, 1 m beside it and 3.7 m or more in front of it, and
  // was refused and taken back as "too close in front of it".
  using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebugMap;
  using autoware::behavior_path_planner::utils::path_safety_checker::PoseWithVelocityStamped;
  using autoware_perception_msgs::msg::ObjectClassification;
  // the numbers the car drives with (autoware_launch)
  auto & safety = lc_param_ptr_->safety;
  safety.th_stopped_object_velocity = 0.3;
  safety.rss_params_for_abort.lateral_distance_max_threshold = 0.5;
  safety.rss_params_for_abort.longitudinal_distance_min_threshold = 2.0;
  safety.rss_params_for_abort.longitudinal_velocity_delta_time = 0.8;
  safety.rss_params_for_abort.rear_vehicle_reaction_time = 0.8;
  safety.rss_params_for_abort.rear_vehicle_safety_time_margin = 0.4;
  safety.rss_params_for_abort.rear_vehicle_deceleration = -2.5;
  constexpr double truck_front = 56.0;
  // the robot drives `beside` the truck's side line until its rear is `past` the truck's front,
  // then it goes over into the truck's lane
  const auto ask = [&](
                     const std::uint8_t label, const double object_speed, const double speed,
                     const double beside, const double past, const double length) {
    const auto & vehicle = planner_data_->parameters.vehicle_info;
    const double y = -1.75 + 1.05 + beside + vehicle.vehicle_width_m / 2.0;
    ego_pose_ = autoware::test_utils::createPose(40.0, y, 0.0, 0.0, 0.0, 0.0);
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = speed;
    planner_data_->self_odometry = odometry;
    planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
    init_module();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);

    const auto object = object_at(label, truck_front - 2.85, -1.75, object_speed);
    const double start = truck_front + past + vehicle.rear_overhang_m;
    const auto change = change_at(y, start, length, speed);
    std::vector<PoseWithVelocityStamped> drive;
    for (double t = 0.0; speed * t < start + length - 40.0 + 2.0 * speed; t += 0.5) {
      drive.emplace_back(
        t,
        autoware::motion_utils::calcInterpolatedPose(change.path.points, 20.0 + speed * t), speed);
    }
    const auto seen =
      autoware::behavior_path_planner::utils::lane_change::transform(object, *lc_param_ptr_);
    CollisionCheckDebugMap checked;
    constexpr bool is_running = true;
    return normal_lane_change_
      ->isLaneChangePathSafe(
        change, {drive}, {{seen}, {}}, safety.rss_params_for_abort, 0.0, checked, is_running)
      .is_safe;
  };

  constexpr auto truck = ObjectClassification::TRUCK;
  for (const double speed : {1.0, 2.0, 4.0, 6.0}) {
    // the least room beside it and in front of it
    EXPECT_TRUE(ask(truck, 0.0, speed, 1.0, -1.0, 10.0)) << "1.0 and 3.8 m, " << speed << " m/s";
    EXPECT_TRUE(ask(truck, 0.0, speed, 1.0, -2.0, 10.0)) << "0.9 and 2.8 m, " << speed << " m/s";
    EXPECT_TRUE(ask(truck, 0.0, speed, 0.6, 0.0, 10.0)) << "0.6 and 4.1 m, " << speed << " m/s";
    EXPECT_FALSE(ask(truck, 0.0, speed, 1.0, -2.5, 8.0)) << "0.7 and 1.5 m, " << speed << " m/s";
    EXPECT_FALSE(ask(truck, 0.0, speed, 0.4, 3.0, 10.0)) << "0.4 m beside it, " << speed << " m/s";
    EXPECT_FALSE(ask(truck, 0.0, speed, 1.0, -7.0, 10.0)) << "through it, " << speed << " m/s";
  }
  // one that rolls may be about to go; people, bicycles, motorcycles, unknown objects: as before
  EXPECT_FALSE(ask(truck, 0.5, 4.0, 1.0, -2.0, 10.0));
  for (const auto label :
       {ObjectClassification::PEDESTRIAN, ObjectClassification::BICYCLE,
        ObjectClassification::MOTORCYCLE, ObjectClassification::UNKNOWN}) {
    EXPECT_FALSE(ask(label, 0.0, 4.0, 1.0, -2.0, 10.0)) << static_cast<int>(label);
  }
}

TEST_F(TestNormalLaneChange, behindSomebodySlowTheRobotCanBrake)
{
  // 13:59 on 20 December in the simulator, build k44, 73.5 and 78.7 s: a car crept 14.8 and 12.8 m
  // ahead in the target lane, the change ended 7 m behind it, and it was taken back as "too close
  // behind it". Ahmed, both times: "Go now". The check let the robot speed up and never brake.
  using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebugMap;
  using autoware::behavior_path_planner::utils::path_safety_checker::PoseWithVelocityStamped;
  using autoware_perception_msgs::msg::ObjectClassification;
  auto & safety = lc_param_ptr_->safety;
  safety.th_stopped_object_velocity = 0.3;
  safety.rss_params_for_abort.lateral_distance_max_threshold = 0.5;
  safety.rss_params_for_abort.longitudinal_distance_min_threshold = 2.0;
  safety.rss_params_for_abort.longitudinal_velocity_delta_time = 0.8;
  safety.rss_params_for_abort.rear_vehicle_reaction_time = 0.8;
  safety.rss_params_for_abort.rear_vehicle_safety_time_margin = 0.4;
  safety.rss_params_for_abort.rear_vehicle_deceleration = -2.5;
  lc_param_ptr_->passed_object_margin = 1.0;
  struct Moment
  {
    double gap;           // [m] from the robot's front to it, now
    double object_speed;  // [m/s] along its heading
    double speed;         // [m/s] of the robot, now
    double rest;          // [m] until the change ends
    double heading{0.0};  // [rad] of the object
    std::uint8_t label{ObjectClassification::CAR};
  };
  const auto ask = [&](const Moment & now, const bool is_running) {
    constexpr double x = 40.0;
    constexpr double y = 1.75;
    const double front = planner_data_->parameters.vehicle_info.max_longitudinal_offset_m;
    ego_pose_ = autoware::test_utils::createPose(x, y, 0.0, 0.0, 0.0, 0.0);
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = now.speed;
    planner_data_->self_odometry = odometry;
    planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
    init_module();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);

    const double half_along =
      now.heading == 0.0 ? 2.85 : 1.05;  // it stands along the lane or across
    auto object = object_at(now.label, x + front + now.gap + half_along, -1.75, now.object_speed);
    object.kinematics.initial_pose_with_covariance.pose = autoware::test_utils::createPose(
      x + front + now.gap + half_along, -1.75, 0.0, 0.0, 0.0, now.heading);
    const auto change = change_at(y, x, now.rest, 4.0);
    // the robot as it is predicted for a running change: it speeds up and never brakes
    std::vector<PoseWithVelocityStamped> drive;
    double driven = 0.0;
    double v = now.speed;
    for (double t = 0.0; driven < now.rest + 2.0 * v; t += 0.5) {
      drive.emplace_back(
        t, autoware::motion_utils::calcInterpolatedPose(change.path.points, x - 20.0 + driven), v);
      v = std::min(std::max(now.speed, 4.0), v + 0.165);
      driven += 0.5 * v;
    }
    const auto seen =
      autoware::behavior_path_planner::utils::lane_change::transform(object, *lc_param_ptr_);
    CollisionCheckDebugMap checked;
    return normal_lane_change_
      ->isLaneChangePathSafe(
        change, {drive}, {{seen}, {}}, is_running ? safety.rss_params_for_abort : safety.rss_params,
        0.0, checked, is_running)
      .is_safe;
  };
  constexpr bool running = true;
  constexpr bool choosing = false;
  // his two marks, and 19:40 of the same build: a car that stands
  for (const auto & moment :
       {Moment{14.8, 0.9, 0.73, 7.0}, Moment{12.8, 0.4, 1.15, 6.3}, Moment{12.6, 0.0, 4.3, 9.0}}) {
    EXPECT_TRUE(ask(moment, running)) << moment.gap << " m ahead";
    EXPECT_TRUE(ask(moment, choosing)) << moment.gap << " m ahead";
  }
  // the change does not end before it: a queue that stands 8 m ahead
  EXPECT_FALSE(ask({8.0, 0.0, 3.0, 10.0}, running));
  EXPECT_FALSE(ask({8.0, 0.0, 3.0, 10.0}, choosing));
  // it ends just behind it: 2.0 m to begin, 1.5 m to go on
  EXPECT_TRUE(ask({11.2, 0.0, 2.0, 9.0}, choosing));
  EXPECT_FALSE(ask({10.8, 0.0, 2.0, 9.0}, choosing));
  EXPECT_TRUE(ask({10.8, 0.0, 2.0, 9.0}, running));
  EXPECT_FALSE(ask({10.3, 0.0, 2.0, 9.0}, running));
  // it would have to brake with 1.3, then with 2.9 m/s2
  EXPECT_FALSE(ask({11.0, 0.0, 4.8, 8.0}, choosing));
  EXPECT_TRUE(ask({11.0, 0.0, 4.8, 8.0}, running));
  EXPECT_FALSE(ask({9.5, 0.0, 6.8, 7.0}, running));
  // it creeps across the way or comes toward the robot: nobody knows where it will be
  EXPECT_FALSE(ask({12.6, 0.6, 4.3, 9.0, M_PI_2}, running));
  EXPECT_FALSE(ask({12.6, -0.6, 4.3, 9.0}, running));
  // it stands across the lane
  EXPECT_TRUE(ask({12.6, 0.0, 4.3, 9.0, M_PI_2}, running));
  EXPECT_FALSE(ask({10.3, 0.0, 2.0, 9.0, M_PI_2}, running));
  // people, bicycles, motorcycles, unknown objects: as before
  for (const auto label :
       {ObjectClassification::PEDESTRIAN, ObjectClassification::BICYCLE,
        ObjectClassification::MOTORCYCLE, ObjectClassification::UNKNOWN}) {
    EXPECT_FALSE(ask({12.6, 0.0, 4.3, 9.0, 0.0, label}, running)) << static_cast<int>(label);
  }
}

TEST_F(TestNormalLaneChange, whoIsNearerAlreadyIsNoReasonToStay)
{
  // The room is measured from where the robot is: beside a truck with 0.9 m, where 1.0 m is asked for,
  // it would have found no path for good (seen for a second at 19:40, build k48).
  using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebugMap;
  using autoware_perception_msgs::msg::ObjectClassification;
  lc_param_ptr_->safety.th_stopped_object_velocity = 0.3;
  lc_param_ptr_->safety.rss_params_for_abort.lateral_distance_max_threshold = 0.5;
  lc_param_ptr_->passed_object_margin = 1.0;
  constexpr double truck_front = 56.0;
  constexpr double truck_side = -1.35;  // it stands at the far side of its lane
  // the robot stands `beside` it, and the path goes `nearer` before it is past the truck
  const auto refuses = [&](const std::uint8_t label, const double beside, const double nearer) {
    const auto & vehicle = planner_data_->parameters.vehicle_info;
    const double y = truck_side + beside + vehicle.vehicle_width_m / 2.0;
    ego_pose_ = autoware::test_utils::createPose(truck_front - 6.0, y, 0.0, 0.0, 0.0, 0.0);
    planner_data_->self_odometry = set_odometry(ego_pose_);
    const auto object = object_at(label, truck_front - 2.85, truck_side - 1.05, 0.0);
    auto objects = std::make_shared<PredictedObjects>();
    objects->objects = {object};
    planner_data_->dynamic_object = objects;
    init_module();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);
    auto change = change_at(y, truck_front + 1.0 + vehicle.rear_overhang_m, 12.0, 2.0);
    for (auto & point : change.path.points) {
      auto & position = point.point.pose.position;
      if (position.x > ego_pose_.position.x + 1.0 && position.x < truck_front) position.y -= nearer;
    }
    const auto seen =
      autoware::behavior_path_planner::utils::lane_change::transform(object, *lc_param_ptr_);
    CollisionCheckDebugMap checked;
    constexpr bool is_running = false;
    const bool is_near = normal_lane_change_->passes_standing_object_closely(change);
    const bool is_safe =
      normal_lane_change_
        ->isLaneChangePathSafe(
          change, {{{0.0, ego_pose_, 0.0}}}, {{seen}, {}}, lc_param_ptr_->safety.rss_params, 0.0,
          checked, is_running)
        .is_safe;
    return std::pair{is_near, !is_safe};
  };
  constexpr auto truck = ObjectClassification::TRUCK;
  const std::pair both{true, true};
  const std::pair none{false, false};
  EXPECT_EQ(refuses(truck, 1.2, 0.0), none);
  EXPECT_EQ(refuses(truck, 0.9, 0.0), none);
  EXPECT_EQ(refuses(truck, 0.6, 0.0), none);
  EXPECT_EQ(refuses(truck, 0.45, 0.0), both);  // with less than a running change keeps nobody starts
  EXPECT_EQ(refuses(truck, 1.2, 0.3), both);
  EXPECT_EQ(refuses(truck, 0.9, 0.2), both);
  // for a person the robot waits
  EXPECT_TRUE(refuses(ObjectClassification::PEDESTRIAN, 0.9, 0.0).first);
  EXPECT_FALSE(refuses(ObjectClassification::PEDESTRIAN, 1.2, 0.0).first);
}

TEST_F(TestNormalLaneChange, withoutAPathNobodyIsPassed)
{
  using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebugMap;
  using autoware_perception_msgs::msg::ObjectClassification;
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  const auto truck = autoware::behavior_path_planner::utils::lane_change::transform(
    object_at(ObjectClassification::TRUCK, ego_pose_.position.x + 10.0, -1.75, 0.0),
    *lc_param_ptr_);
  CollisionCheckDebugMap checked;
  autoware::behavior_path_planner::LaneChangePath none;
  EXPECT_TRUE(normal_lane_change_
                ->isLaneChangePathSafe(
                  none, {{{0.0, ego_pose_, 0.0}}}, {{truck}, {}},
                  lc_param_ptr_->safety.rss_params_for_abort, 0.0, checked, true)
                .is_safe);
  EXPECT_TRUE(normal_lane_change_->standing_vehicles_passed_with_room().empty());
}

TEST_F(TestNormalLaneChange, whoeverStandsAndIsPassedWithRoomLetsNobodyIn)
{
  // 19:40:20 on 22 December in the simulator, build k46: over the line the truck that stood in the
  // turn lane counted as a car that lets the robot in. The robot left its path of 0.8 m for a
  // place 0.5 m beside it.
  using autoware::behavior_path_planner::lane_change::decision::Answer;
  using autoware_perception_msgs::msg::ObjectClassification;
  lc_param_ptr_->safety.th_stopped_object_velocity = 0.3;
  lc_param_ptr_->safety.rss_params_for_abort.lateral_distance_max_threshold = 0.5;
  constexpr double truck_front = 56.0;
  constexpr double truck_side = -1.35;  // it stands at the far side of its lane
  const auto ask = [&](const double beside, const double object_speed) {
    const auto & vehicle = planner_data_->parameters.vehicle_info;
    const double y = truck_side + beside + vehicle.vehicle_width_m / 2.0;
    ego_pose_ = autoware::test_utils::createPose(truck_front - 1.0, y, 0.0, 0.0, 0.0, 0.0);
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = 2.0;
    planner_data_->self_odometry = odometry;
    auto objects = std::make_shared<PredictedObjects>();
    objects->header.stamp = odometry->header.stamp;
    objects->objects = {object_at(
      ObjectClassification::TRUCK, truck_front - 2.85, truck_side - 1.05, object_speed)};
    planner_data_->dynamic_object = objects;
    init_module();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);
    normal_lane_change_->observe_cars();
    normal_lane_change_->status_.lane_change_path =
      change_at(y, truck_front - 1.5 + vehicle.rear_overhang_m, 8.0, 2.0);
    EXPECT_GT(normal_lane_change_->body_over_line(), 0.0);
    return normal_lane_change_->ask_across();
  };
  EXPECT_EQ(ask(0.9, 0.0).answer, Answer::yes);
  // it rolls, or the path does not leave it its room: as before
  EXPECT_NE(ask(0.9, 0.6).answer, Answer::yes);
  EXPECT_NE(ask(0.45, 0.0).answer, Answer::yes);
}

TEST_F(TestNormalLaneChange, theLogSaysTheDistanceThatTheCheckAsksFor)
{
  // 19:40 on 22 December: the log said 5.5 m in front of a truck that stood, the check asked for half
  autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebug check;
  check.unsafe_reason = "overlap_extended_polygon";
  check.inter_vehicle_distance = 5.5;
  EXPECT_DOUBLE_EQ(normal_lane_change_->what_check_found(check).limit, 2.75);
  check.current_twist.linear.x = 3.0;
  EXPECT_DOUBLE_EQ(normal_lane_change_->what_check_found(check).limit, 5.5);
}

TEST_F(TestNormalLaneChange, aRefusedPathNamesWhoIsInTheWay)
{
  // 13:59 on 20 December in the simulator, builds k40 and k44: a cyclist rode 8 to 15 m behind in the
  // target lane, a little faster than the robot. For 10 s every path was refused, and all that the log
  // said was "not clear": nobody by name, no number.
  using autoware_perception_msgs::msg::ObjectClassification;
  using autoware_perception_msgs::msg::Shape;
  ego_pose_ = autoware::test_utils::createPose(40.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 4.0;
  planner_data_->self_odometry = odometry;
  autoware_perception_msgs::msg::PredictedObject cyclist;
  cyclist.object_id.uuid.fill(0x6d);
  cyclist.existence_probability = 1.0;
  ObjectClassification label;
  label.label = ObjectClassification::BICYCLE;
  label.probability = 1.0;
  cyclist.classification = {label};
  cyclist.shape.type = Shape::BOUNDING_BOX;
  cyclist.shape.dimensions.x = 1.8;
  cyclist.shape.dimensions.y = 0.7;
  cyclist.shape.dimensions.z = 1.7;
  constexpr double speed = 5.0;
  const auto place = [&](const double t) {
    return autoware::test_utils::createPose(32.0 + speed * t, -1.75, 0.0, 0.0, 0.0, 0.0);
  };
  cyclist.kinematics.initial_pose_with_covariance.pose = place(0.0);
  cyclist.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
  autoware_perception_msgs::msg::PredictedPath rides;
  rides.confidence = 1.0;
  rides.time_step = rclcpp::Duration::from_seconds(0.5);
  for (int i = 0; i <= 20; ++i) rides.path.push_back(place(0.5 * i));
  cyclist.kinematics.predicted_paths = {rides};
  auto objects = std::make_shared<PredictedObjects>();
  objects->header.stamp = odometry->header.stamp;
  objects->objects = {cyclist};
  planner_data_->dynamic_object = objects;
  init_module();
  normal_lane_change_->decision_trace().enable(true);
  normal_lane_change_->decision_trace().begin();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  normal_lane_change_->observe_cars();
  normal_lane_change_->updateLaneChangeStatus();
  ASSERT_FALSE(normal_lane_change_->path_search_.safe_since);

  namespace trace = autoware::behavior_path_planner::lane_change::trace;
  int refused = 0;
  for (const auto & event : normal_lane_change_->decision_trace().cycle().events) {
    if (event.what != "candidate") continue;
    EXPECT_NE(event.why, "not clear");
    if (event.why.rfind("the path check: ", 0) != 0) continue;
    ++refused;
    EXPECT_EQ(event.object, "6d6d6d6d");
    EXPECT_LT(event.value, trace::unknown);
  }
  EXPECT_GT(refused, 0);
}

TEST_F(TestNormalLaneChange, onlyWhatTheCheckIsGivenHasOutlinesOnItsPredictedWay)
{
  // 24 December, 17:05: every cycle made, copied and freed an outline for every half second of every
  // predicted way of every object, also of those on neither lane, whose outlines nobody reads
  using autoware_perception_msgs::msg::ObjectClassification;
  auto objects = std::make_shared<PredictedObjects>();
  objects->objects = {
    object_at(ObjectClassification::CAR, 40.0, -1.75, 0.0),
    object_at(ObjectClassification::CAR, 60.0, 30.0, 0.0),
    object_at(ObjectClassification::CAR, 50.0, 1.75, 0.0),
    object_at(ObjectClassification::CAR, 5.0, -1.75, 4.0)};
  for (std::size_t i = 0; i < objects->objects.size(); ++i) {
    objects->objects.at(i).object_id.uuid.fill(static_cast<std::uint8_t>(i + 1));
  }
  planner_data_->dynamic_object = objects;
  ego_pose_ = autoware::test_utils::createPose(20.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  init_module();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);

  const auto & sorted = normal_lane_change_->filtered_objects_;
  int places = 0;
  int outlines = 0;
  for (const auto * list :
       {&sorted.others, &sorted.current_lane, &sorted.target_lane_trailing,
        &sorted.target_lane_leading.moving, &sorted.target_lane_leading.stopped,
        &sorted.target_lane_leading.stopped_at_bound}) {
    for (const auto & object : *list) {
      for (const auto & predicted : object.predicted_paths) {
        for (const auto & point : predicted.path) {
          ++places;
          outlines += point.poly.outer().empty() ? 0 : 1;
        }
      }
    }
  }
  EXPECT_GE(places, 4 * 40);
  EXPECT_EQ(outlines, 0) << "of " << places;

  // what the check is given has them, the same as ever
  const auto given =
    normal_lane_change_->get_target_objects(sorted, normal_lane_change_->get_current_lanes());
  ASSERT_FALSE(given.leading.empty());
  ASSERT_FALSE(given.trailing.empty());
  for (const auto * list : {&given.leading, &given.trailing}) {
    for (const auto & object : *list) {
      const auto & original = objects->objects.at(object.uuid.uuid.front() - 1U);
      const auto whole =
        autoware::behavior_path_planner::utils::lane_change::transform(original, *lc_param_ptr_);
      ASSERT_EQ(object.predicted_paths.size(), whole.predicted_paths.size());
      const auto & way = object.predicted_paths.front().path;
      ASSERT_EQ(way.size(), whole.predicted_paths.front().path.size());
      ASSERT_FALSE(way.empty());
      for (std::size_t i = 0; i < way.size(); ++i) {
        const auto expected = autoware_utils::to_polygon2d(way.at(i).pose, original.shape);
        ASSERT_EQ(way.at(i).poly.outer().size(), expected.outer().size());
        for (std::size_t k = 0; k < expected.outer().size(); ++k) {
          EXPECT_EQ(way.at(i).poly.outer().at(k), expected.outer().at(k));
        }
      }
    }
  }
}

TEST_F(TestNormalLaneChange, theLengthsOfAWaitingPathAreSummedOnce)
{
  // 30 December, 21:17: 2.3 ms of every cycle. Each point of the path asked for its length from the
  // robot, and each time the nearest piece was searched again and the path copied
  ego_pose_ = autoware::test_utils::createPose(23.37, 0.4, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 5.0;
  planner_data_->self_odometry = odometry;
  init_module();
  autoware_internal_planning_msgs::msg::PathWithLaneId path;
  for (int i = 0; i < 200; ++i) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose =
      autoware::test_utils::createPose(0.51 * i, 0.3 * std::sin(0.1 * i), 0.0, 0.0, 0.0, 0.0);
    point.point.longitudinal_velocity_mps = 6.0F;
    path.points.push_back(point);
  }
  auto expected = path;
  const auto & position = ego_pose_.position;
  const double brake = lc_param_ptr_->waiting.brake;
  for (auto i = autoware::motion_utils::findNearestIndex(path.points, position);
       i < path.points.size(); ++i) {
    const double ahead =
      std::max(0.0, autoware::motion_utils::calcSignedArcLength(path.points, position, i));
    const double limit = std::max(1.0, std::sqrt(std::max(0.0, 25.0 - 2.0 * brake * ahead)));
    auto & speed = expected.points.at(i).point.longitudinal_velocity_mps;
    speed = std::min(speed, static_cast<float>(limit));
  }
  asked::lengths = 0;
  normal_lane_change_->slow_down_to(1.0, path);
  EXPECT_EQ(asked::lengths, 0) << "for " << path.points.size() << " points";
  EXPECT_EQ(path, expected);
  EXPECT_LT(path.points.back().point.longitudinal_velocity_mps, 5.0F);  // or it proves nothing
}

TEST_F(TestNormalLaneChange, aChangeThatStillRunsNeverEndsBehindTheRobot)
{
  // 13:40 in the simulator, build k37: the drawn move across was over, the robot stood in the middle
  // of its new lane, 5 degrees turned against it, and its own stop for the next change held it there.
  using autoware::behavior_path_planner::lane_change::SidePlan;
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->header.stamp = rclcpp::Time(100, 0);
  planner_data_->self_odometry = odometry;
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  normal_lane_change_->observe_cars();
  auto & plan = normal_lane_change_->memory_->side_plan;
  auto & station = normal_lane_change_->memory_->station;
  const double width = normal_lane_change_->gap_lane_width_;
  plan.beside = SidePlan::Beside::lanes;
  plan.last_time = rclcpp::Time(odometry->header.stamp);
  plan.ramp.start(station, {width - 0.5, 0.0, 0.0});
  plan.ramp.aim(station, width, 2.0, lc_param_ptr_->passing_car_finish);
  const auto path = create_previous_approved_path();
  const double ego =
    autoware::motion_utils::calcSignedArcLength(path.points, size_t{0}, ego_pose_.position);
  EXPECT_GT(normal_lane_change_->end_of_change_on(path), ego + 1.0);
  station = plan.ramp.end_station() + 2.0;
  EXPECT_GE(normal_lane_change_->end_of_change_on(path), ego);
}

TEST_F(TestNormalLaneChange, theSpeedOfItsEndIsNoLimitForTheStartOfAChange)
{
  // 13:59 on 20 December in the simulator, build k37: near its last place the robot speeded up until
  // the go and then slowed down on a free road, a cyclist came closer from behind, and the change was
  // taken back. The whole path had the speed that its end allows.
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->trajectory.max_longitudinal_acc = 0.3;  // as on the robot
  parameters->trajectory.min_lane_changing_velocity = 2.0;
  lc_param_ptr_ = parameters;
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  constexpr double speed = 4.5;
  constexpr double left = 23.0;  // [m] to the last place
  const auto stand_at = [&](const double x) {
    ego_pose_ = autoware::test_utils::createPose(x, 1.75, 0.0, 0.0, 0.0, 0.0);
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = speed;
    planner_data_->self_odometry = odometry;
    init_module();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);
  };
  stand_at(1.0);
  stand_at(1.0 + get_common_data_ptr()->transient_data.dist_to_terminal_start - left);
  normal_lane_change_->observe_cars();
  normal_lane_change_->updateLaneChangeStatus();
  const auto & status = normal_lane_change_->getLaneChangeStatus();
  ASSERT_TRUE(status.is_valid_path);
  const auto & points = status.lane_change_path.shifted_path.path.points;
  ASSERT_GT(points.size(), 3u);
  const auto speed_of = [](const auto & p) { return p.point.longitudinal_velocity_mps; };
  EXPECT_GT(speed_of(points.front()), speed - 0.1);
  EXPECT_LT(speed_of(points.back()), 0.7 * speed);  // it has to stop soon after
  const double brake = std::abs(planner_data_->parameters.min_acc);
  double to_end = 0.0;
  for (auto p = std::next(points.rbegin()); p != points.rend(); ++p) {
    to_end += std::hypot(
      std::prev(p)->point.pose.position.x - p->point.pose.position.x,
      std::prev(p)->point.pose.position.y - p->point.pose.position.y);
    const double end = speed_of(points.back());
    EXPECT_LT(speed_of(*p), std::sqrt(end * end + 2.0 * brake * to_end) + 0.1) << to_end;
  }
}

TEST_F(TestNormalLaneChange, aStandingRobotThatPointsAwayFromTheTargetLaneFindsItsWay)
{
  // 13:40 on 20 December in the simulator, build k42: a go was taken back, the robot turned 6 degrees
  // away from the target lane and came to rest right before its last place. Every path began with a
  // turn of 10.3 degrees or more, the limit for the road was 10: it stood for good, the gap there.
  // Here the plan that it has points away, and the change begins with that turn.
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->trajectory.max_longitudinal_acc = 0.3;  // as on the robot
  parameters->trajectory.min_lane_changing_velocity = 2.0;
  lc_param_ptr_ = parameters;
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  constexpr double lean = 1.13;
  constexpr double away = 16.0 * M_PI / 180.0;  // it can steer 18 degrees on that way
  const auto finds_path = [&](const double left, const double speed) {
    const auto stand_at = [&](const double x) {
      ego_pose_ = autoware::test_utils::createPose(x, 1.75 - lean, 0.0, 0.0, 0.0, away);
      auto odometry = set_odometry(ego_pose_);
      odometry->twist.twist.linear.x = speed;
      planner_data_->self_odometry = odometry;
      init_module();
      // the plan that it has: along where it points, and back to its lean
      for (auto & point : normal_lane_change_->prev_module_output_.path.points) {
        auto & pose = point.point.pose;
        const double ahead = pose.position.x - x;
        constexpr double back_in = 3.0;  // [m]
        const double fades = std::exp(-std::max(0.0, ahead) / back_in);
        pose.position.y = 1.75 - lean + std::tan(away) * ahead * fades;
        pose = autoware::test_utils::createPose(
          pose.position.x, pose.position.y, pose.position.z, 0.0, 0.0,
          std::atan(std::tan(away) * fades * (1.0 - std::max(0.0, ahead) / back_in)));
      }
      normal_lane_change_->update_lanes(false);
      normal_lane_change_->update_filtered_objects();
      normal_lane_change_->update_transient_data(false);
    };
    stand_at(1.0);
    stand_at(1.0 + get_common_data_ptr()->transient_data.dist_to_terminal_start - left);
    normal_lane_change_->observe_cars();
    normal_lane_change_->updateLaneChangeStatus();
    return normal_lane_change_->getLaneChangeStatus().is_valid_path;
  };
  EXPECT_TRUE(finds_path(0.1, 0.0));
  EXPECT_TRUE(finds_path(1.0, 0.7));
  EXPECT_FALSE(finds_path(1.0, 2.0));  // faster, the limit for the road stays
}

TEST_F(TestNormalLaneChange, theSearchBuildsTheLineAndTheCurveOncePerStart)
{
  // 24 December, 17:05, three times: somebody is in the way of every path, the robot stands or
  // creeps 3 m before its last place. 49 candidates begin at 6 places, and for each of them the
  // line of the target lane and the curve through it were built again, until the time limit ended
  // the search.
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->trajectory.max_longitudinal_acc = 0.3;  // as on the robot
  parameters->trajectory.min_lane_changing_velocity = 2.0;
  parameters->time_limit = 1.0e6;  // the test asks what is done, not how fast this machine is
  lc_param_ptr_ = parameters;
  using autoware_perception_msgs::msg::ObjectClassification;
  const auto stand_at = [&](const double x, const double speed) {
    ego_pose_ = autoware::test_utils::createPose(x, 1.75, 0.0, 0.0, 0.0, 0.0);
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = speed;
    planner_data_->self_odometry = odometry;
    auto objects = std::make_shared<PredictedObjects>();
    for (const double ahead : {4.0, 10.0, 16.0, 22.0}) {  // [m] a row of them in the target lane
      objects->objects.push_back(object_at(ObjectClassification::CAR, x + ahead, -1.75, 0.0));
      objects->objects.back().object_id.uuid.fill(static_cast<std::uint8_t>(ahead));
    }
    planner_data_->dynamic_object = objects;
    init_module();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);
    normal_lane_change_->observe_cars();
  };
  for (const double speed : {0.0, 1.4}) {
    stand_at(1.0, speed);
    stand_at(1.0 + get_common_data_ptr()->transient_data.dist_to_terminal_start - 2.9, speed);
    ASSERT_TRUE(get_common_data_ptr()->transient_data.is_ego_near_current_terminal_start);
    asked::line = {};
    asked::curve = {};
    autoware::behavior_path_planner::LaneChangePaths paths;
    ASSERT_FALSE(normal_lane_change_->get_lane_change_paths(paths))
      << speed << " " << normal_lane_change_->getDebugData().frenet_states.size();
    const auto candidates = normal_lane_change_->getDebugData().frenet_states.size();
    EXPECT_GT(candidates, 2 * asked::curve.inputs.size()) << speed;  // or it proves nothing
    EXPECT_GT(asked::curve.inputs.size(), 1u) << speed;
    EXPECT_EQ(asked::line.again(), 0) << "of " << asked::line.all() << " lines at " << speed;
    EXPECT_EQ(asked::curve.again(), 0) << "of " << asked::curve.all() << " curves at " << speed;
  }
}

std::vector<std::pair<std::string, double>> TestNormalLaneChange::refused_after(
  const std::vector<double> & lengths,
  const std::function<void(autoware::behavior_path_planner::lane_change::CommonData &)> & change)
{
  using autoware::behavior_path_planner::LaneChangePhaseMetrics;
  using autoware::behavior_path_planner::utils::lane_change::FrenetCandidates;
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  init_module();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  change(*get_common_data_ptr());
  std::vector<std::pair<std::string, double>> refused;
  FrenetCandidates candidates(
    get_common_data_ptr(), normal_lane_change_->prev_module_output_.path,
    [&](const std::string_view why, const double value, double) {
      refused.emplace_back(why, value);
    });
  for (const double length : lengths) {
    const LaneChangePhaseMetrics metric(1.0, length, 2.0, 0.0, 0.0, 0.0);
    EXPECT_FALSE(candidates.after(metric)) << length;
  }
  return refused;
}

TEST_F(TestNormalLaneChange, aPlaceWhereNothingCanBeginSaysSoForEveryCandidate)
{
  // The reasons go into the decision trace, which keeps the last number of each: a place that says
  // why only once would leave the number of another place there. 5.0 and 5.001 m end at the same
  // point of the path.
  const auto refused = refused_after({5.0, 20.0, 5.001}, [](auto & data) {
    data.transient_data.lane_changing_length.min = 1.0e4;
    asked::line = {};
  });
  ASSERT_EQ(refused.size(), 3u);
  for (const auto & [why, value] : refused) {
    EXPECT_EQ(why, "it leaves too little road for the next change [m]");
  }
  EXPECT_GT(refused.at(0).second, refused.at(1).second + 1.0);
  EXPECT_EQ(refused.at(0).second, refused.at(2).second);
  EXPECT_EQ(asked::line.all(), 0);  // nothing begins there: no line is needed
}

TEST_F(TestNormalLaneChange, aPlaceOutsideOfTheLanesSaysSoForEveryCandidate)
{
  // Whether a change may begin at a place is asked for each candidate: the limit and the number in
  // the decision trace belong to the way there, not to the place. 20.0 and 20.001 m end at the same
  // point of the path.
  const auto refused = refused_after({20.0, 20.001}, [&](auto &) {
    for (auto & point : normal_lane_change_->prev_module_output_.path.points) {
      auto & at = point.point.pose.position;
      if (at.x > 10.0) at.y += 30.0;
    }
  });
  ASSERT_EQ(refused.size(), 2u);
  for (const auto & [why, value] : refused) {
    EXPECT_EQ(why, "its start lies outside of the lanes [m] ahead");
  }
  EXPECT_DOUBLE_EQ(refused.at(0).second, 20.0);
  EXPECT_DOUBLE_EQ(refused.at(1).second, 20.001);
}

TEST_F(TestNormalLaneChange, whenTheFirstPathIsSafeItComesBackAlone)
{
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->trajectory.max_longitudinal_acc = 0.3;  // as on the robot
  parameters->trajectory.min_lane_changing_velocity = 2.0;
  lc_param_ptr_ = parameters;
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  const auto stand_at = [&](const double x) {
    ego_pose_ = autoware::test_utils::createPose(x, 1.75, 0.0, 0.0, 0.0, 0.0);
    planner_data_->self_odometry = set_odometry(ego_pose_);
    init_module();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);
  };
  stand_at(1.0);
  constexpr double left = 10.0;  // [m] to the last place: the lane goes on after the change
  stand_at(1.0 + get_common_data_ptr()->transient_data.dist_to_terminal_start - left);
  ASSERT_TRUE(get_common_data_ptr()->transient_data.is_ego_near_current_terminal_start);
  autoware::behavior_path_planner::LaneChangePaths paths;
  ASSERT_TRUE(normal_lane_change_->get_lane_change_paths(paths));
  EXPECT_EQ(paths.size(), 1u);
  const auto & last = paths.back().path.points.back().point.pose.position;
  const auto & end = paths.back().info.lane_changing_end.position;
  EXPECT_GT(std::hypot(last.x - end.x, last.y - end.y), 2.0) << "the road after it is missing";
}

TEST_F(TestNormalLaneChange, whatASearchFindsOutIsAskedAgainInTheNext)
{
  using autoware::behavior_path_planner::lane_change::CandidateCheck;
  using autoware::behavior_path_planner::lane_change::TargetObjects;
  for (const bool covers : {true, false, true}) {
    auto parameters =
      std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
    parameters->safety.collision_check.enable_for_prepare_phase_in_general_lanes = covers;
    lc_param_ptr_ = parameters;
    init_module();
    CandidateCheck search{TargetObjects{{}, {}}};
    EXPECT_EQ(normal_lane_change_->covers_prepare_phase(search), covers);
    EXPECT_EQ(normal_lane_change_->covers_prepare_phase(search), covers);
  }
}

TEST_F(TestNormalLaneChange, aPlaceThatThrowsIsRefusedToTheNextCandidateToo)
{
  const auto refused = refused_after({5.0, 5.001}, [](auto & data) {
    // the target lane begins only ahead of the place
    using autoware::behavior_path_planner::lane_change::Lanes;
    auto lanes = std::make_shared<Lanes>(*data.lanes_ptr);
    lanes->target.erase(lanes->target.begin(), std::prev(lanes->target.end()));
    data.lanes_ptr = lanes;
  });
  ASSERT_EQ(refused.size(), 2u);
  for (const auto & [why, value] : refused) {
    EXPECT_EQ(why, "lane change start is behind target lanelet!");
  }
}

TEST_F(TestNormalLaneChange, whenNoneIsSafeTheFirstPathIsHandedBackWithoutTheRoadAfterIt)
{
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->trajectory.max_longitudinal_acc = 0.3;  // as on the robot
  parameters->trajectory.min_lane_changing_velocity = 2.0;
  parameters->time_limit = 1.0e6;
  lc_param_ptr_ = parameters;
  using autoware_perception_msgs::msg::ObjectClassification;
  bool is_tried = false;
  // somebody on foot in the target lane, just far enough ahead for the change itself
  for (double ahead = 8.0; ahead < 40.0 && !is_tried; ahead += 0.5) {
    const auto stand_at = [&](const double x) {
      ego_pose_ = autoware::test_utils::createPose(x, 1.75, 0.0, 0.0, 0.0, 0.0);
      planner_data_->self_odometry = set_odometry(ego_pose_);
      auto objects = std::make_shared<PredictedObjects>();
      objects->objects = {object_at(ObjectClassification::PEDESTRIAN, x + ahead, -1.75, 0.0)};
      planner_data_->dynamic_object = objects;
      init_module();
      normal_lane_change_->update_lanes(false);
      normal_lane_change_->update_filtered_objects();
      normal_lane_change_->update_transient_data(false);
      normal_lane_change_->observe_cars();
    };
    stand_at(1.0);
    constexpr double left = 10.0;  // [m] to the last place: the lane goes on after the change
    stand_at(1.0 + get_common_data_ptr()->transient_data.dist_to_terminal_start - left);
    ASSERT_TRUE(get_common_data_ptr()->transient_data.is_ego_near_current_terminal_start);
    auto & trace = normal_lane_change_->decision_trace();
    trace.enable(true);
    trace.begin();
    autoware::behavior_path_planner::LaneChangePaths paths;
    if (normal_lane_change_->get_lane_change_paths(paths)) continue;
    // free to start on, but not to go on: that candidate has had the road after it added
    const auto & events = trace.cycle().events;
    const auto first = std::find_if(
      events.begin(), events.end(), [](const auto & event) { return event.what == "candidate"; });
    is_tried = first != events.end() && first->why.find("but not go on") != std::string::npos;
    if (!is_tried) continue;
    ASSERT_EQ(paths.size(), 1u);
    const auto & path = paths.front();
    const auto & last = path.path.points.back().point.pose.position;
    const auto & end = path.info.lane_changing_end.position;
    EXPECT_LT(std::hypot(last.x - end.x, last.y - end.y), 0.1) << ahead;
    const auto & road = path.frenet_path.start->line.points.back().point.pose.position;
    EXPECT_GT(std::hypot(road.x - end.x, road.y - end.y), 2.0) << "there is no road after it";
  }
  EXPECT_TRUE(is_tried);
}

TEST_F(TestNormalLaneChange, farFromTheLastPlaceARefusedShapeCostsLittle)
{
  // 24 December, 17:06:45, in the replay beside the car's beat: 72 shapes were given up for the
  // turn they begin with, each after the lanes of its 300 m had been looked up point by point. The
  // 73rd was good, after 113 ms of 100.
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->trajectory.max_longitudinal_acc = 0.3;  // as on the robot
  parameters->trajectory.min_lane_changing_velocity = 2.0;
  parameters->trajectory.th_prepare_curvature = 1.0;
  parameters->time_limit = 1.0e6;
  lc_param_ptr_ = parameters;
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  constexpr double away = 15.0 * M_PI / 180.0;  // the plan that it has points away from the lane
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 5.0;
  planner_data_->self_odometry = odometry;
  init_module();
  for (auto & point : normal_lane_change_->prev_module_output_.path.points) {
    const double x = point.point.pose.position.x;
    const double y = 1.75 + std::tan(away) * std::clamp(x - 1.0, 0.0, 8.0);
    point.point.pose = autoware::test_utils::createPose(x, y, 0.0, 0.0, 0.0, away);
  }
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  ASSERT_FALSE(get_common_data_ptr()->transient_data.is_ego_near_current_terminal_start);
  auto & trace = normal_lane_change_->decision_trace();
  trace.enable(true);
  trace.begin();
  asked::lane_ids = 0;
  autoware::behavior_path_planner::LaneChangePaths paths;
  ASSERT_FALSE(normal_lane_change_->get_lane_change_paths(paths));
  EXPECT_TRUE(paths.empty());
  const auto & events = trace.cycle().events;
  EXPECT_FALSE(events.empty());
  for (const auto & event : events) {
    EXPECT_EQ(event.why.rfind("Excessive yaw difference ", 0), 0u) << event.why;
  }
  std::size_t shapes = 0;
  const auto & prepared = normal_lane_change_->getDebugData().lane_change_metrics;
  for (const auto & prepare : prepared) shapes += prepare.lc_metrics.size();
  EXPECT_GE(shapes, 2 * prepared.size());
  EXPECT_EQ(asked::lane_ids, 0) << shapes;
}

TEST_F(TestNormalLaneChange, theWholeEdgeOfTheLaneIsNotSearchedForEveryPointOfThePath)
{
  // 24 December, 17:20:25, a car close behind: every shape was drawn, asked point by point whether
  // the body leaves the target lane, and then given up. That question alone took four fifths of 117
  // ms.
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->safety.enable_target_lane_bound_check = true;
  parameters->time_limit = 1.0e6;
  lc_param_ptr_ = parameters;
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 5.0;
  planner_data_->self_odometry = odometry;
  init_module();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  ASSERT_FALSE(get_common_data_ptr()->transient_data.is_ego_near_current_terminal_start);
  asked::whole_edges = 0;
  autoware::behavior_path_planner::LaneChangePaths paths;
  EXPECT_TRUE(normal_lane_change_->get_lane_change_paths(paths));
  ASSERT_FALSE(paths.empty());
  EXPECT_GT(paths.back().info.velocity.prepare, parameters->trajectory.min_lane_changing_velocity);
  EXPECT_EQ(asked::whole_edges, 0) << paths.back().shifted_path.path.points.size() << " points";
}

TEST_F(TestNormalLaneChange, theEdgeOfTheLaneIsSortedOnceForAllShapes)
{
  // As above, now with the car close behind: every shape is asked, none may be driven.
  using autoware_perception_msgs::msg::ObjectClassification;
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->safety.enable_target_lane_bound_check = true;
  parameters->time_limit = 1.0e6;
  lc_param_ptr_ = parameters;
  auto objects = std::make_shared<PredictedObjects>();
  objects->objects = {object_at(ObjectClassification::CAR, 1.0 - 9.0, -1.75, 6.0)};
  auto & way = objects->objects.front().kinematics.predicted_paths.front().path;
  for (std::size_t i = 0; i < way.size(); ++i) {
    way.at(i).position.x += 6.0 * 0.5 * static_cast<double>(i);
  }
  planner_data_->dynamic_object = objects;
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 5.0;
  planner_data_->self_odometry = odometry;
  init_module();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  ASSERT_FALSE(get_common_data_ptr()->transient_data.is_ego_near_current_terminal_start);
  asked::joined = 0;
  autoware::behavior_path_planner::LaneChangePaths paths;
  EXPECT_FALSE(normal_lane_change_->get_lane_change_paths(paths));
  const auto held_inside = std::count_if(paths.begin(), paths.end(), [&](const auto & path) {
    constexpr double margin = 0.1;  // [m/s] slower than that the body may leave the lane
    const double slowest = parameters->trajectory.min_lane_changing_velocity;
    return path.info.velocity.prepare > slowest + margin;
  });
  ASSERT_GT(held_inside, 1);  // or it proves nothing
  EXPECT_EQ(asked::joined, 1) << "for " << held_inside << " shapes";
}

TEST_F(TestNormalLaneChange, theEdgeLiesOnTheSideThatTheSearchGoesTo)
{
  // The module that goes around an obstacle by a lane change may choose the other side in the
  // middle of a cycle. The lanes and the paths of this cycle still belong to the side before.
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 5.0;
  planner_data_->self_odometry = odometry;
  init_module();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  autoware::behavior_path_planner::LaneChangePaths paths;
  ASSERT_TRUE(normal_lane_change_->get_lane_change_paths(paths));
  using autoware::route_handler::Direction;
  ASSERT_EQ(get_common_data_ptr()->direction, Direction::RIGHT);
  normal_lane_change_->direction_ = Direction::LEFT;
  paths.clear();
  EXPECT_TRUE(normal_lane_change_->get_lane_change_paths(paths));
}

TEST_F(TestNormalLaneChange, theBodyIsHeldInsideTheTargetLaneOnBothSides)
{
  init_module();
  using autoware::behavior_path_planner::utils::lane_change::LaneEdge;
  using autoware::route_handler::Direction;
  constexpr double half_lane = 1.75;
  lanelet::LineString3d left(lanelet::utils::getId());
  lanelet::LineString3d right(lanelet::utils::getId());
  for (int x = 0; x <= 80; ++x) {
    left.push_back(lanelet::Point3d(lanelet::utils::getId(), x, half_lane, 0.0));
    right.push_back(lanelet::Point3d(lanelet::utils::getId(), x, -half_lane, 0.0));
  }
  const lanelet::Lanelet lane(lanelet::utils::getId(), left, right);
  const auto & vehicle = planner_data_->parameters.vehicle_info;
  for (const auto side : {Direction::LEFT, Direction::RIGHT}) {
    const bool is_left = side == Direction::LEFT;
    auto common = std::make_shared<autoware::behavior_path_planner::lane_change::CommonData>(
      *get_common_data_ptr());
    common->direction = side;
    const LaneEdge edge(lane, is_left);
    const auto exceeds = [&](const double to_the_side) {
      PathWithLaneId path;
      for (int x = 5; x < 60; ++x) {
        autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
        const double y = is_left ? to_the_side : -to_the_side;
        point.point.pose = autoware::test_utils::createPose(x, y, 0.0, 0.0, 0.0, 0.0);
        path.points.push_back(point);
      }
      return autoware::behavior_path_planner::utils::lane_change::
        path_footprint_exceeds_target_lane_bound(common, path, vehicle, edge);
    };
    const double room = half_lane - 0.5 * vehicle.vehicle_width_m;
    EXPECT_FALSE(exceeds(room - 0.2)) << is_left;
    EXPECT_TRUE(exceeds(room)) << is_left;
    EXPECT_FALSE(exceeds(-1.0)) << is_left;  // that edge is not this side's business
  }
}

TEST_F(TestNormalLaneChange, aChangeThatLastsToTheEndOfTheLineEndsOnItsLastPoint)
{
  // An invented search with a changing speed of 0.6 m/s: the point after the last one was read, and
  // the planner crashed.
  using autoware::behavior_path_planner::lane_change::ChangeStart;
  using autoware::behavior_path_planner::lane_change::TrajectoryGroup;
  constexpr int lane_of_nobody = 999;
  auto start = std::make_shared<ChangeStart>();
  for (const double x : {0.0, 1.0, 2.0, 3.0, 4.0}) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose = autoware::test_utils::createPose(x, 0.0, 0.1 * x, 0.0, 0.0, 0.0);
    point.lane_ids = {static_cast<int64_t>(x)};
    start->line.points.push_back(point);
    if (x < 4.0) start->line_lengths.push_back(x);
  }
  start->line.points.back().lane_ids = {lane_of_nobody};
  start->line.points.back().point.pose.position.z = lane_of_nobody;
  start->line.points.pop_back();  // what lies in the memory behind the line
  for (const double x : {-2.0, -1.0, 0.0}) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose = autoware::test_utils::createPose(x, 0.0, 0.0, 0.0, 0.0, 0.0);
    start->prepare.points.push_back(point);
  }
  TrajectoryGroup candidate;
  candidate.start = start;
  auto & change = candidate.lane_changing;
  for (const double s : {0.0, 1.5, 3.0}) {
    change.frenet_points.emplace_back(s, 0.0);
    change.poses.push_back(autoware::test_utils::createPose(s, 0.0, 0.0, 0.0, 0.0, 0.0));
    change.longitudinal_velocities.push_back(2.0);
    change.longitudinal_accelerations.push_back(0.0);
    change.lateral_velocities.push_back(0.0);
    change.lateral_accelerations.push_back(0.0);
    change.curvatures.push_back(0.0);
    change.lengths.push_back(s);
  }
  normal_lane_change_->update_lanes(false);
  const auto path = autoware::behavior_path_planner::utils::lane_change::get_candidate_path(
    candidate, get_common_data_ptr(), {});
  ASSERT_TRUE(path);
  const auto & points = path->shifted_path.path.points;
  ASSERT_EQ(points.size(), 3u);
  EXPECT_DOUBLE_EQ(points.at(1).point.pose.position.z, 0.2);
  EXPECT_DOUBLE_EQ(
    points.back().point.pose.position.z, start->line.points.back().point.pose.position.z);
  EXPECT_EQ(points.back().lane_ids, start->line.points.back().lane_ids);
}

TEST_F(TestNormalLaneChange, atWalkingPaceTheWayToTheStartMayBend)
{
  // 12:19 on 22 December, Ahmed's label "Go now", in the simulator, builds k42 and k44: the gap was
  // there, the robot stood for 12 s right before its last place, and every path was refused: the way
  // to its start bent 0.03 to 0.06 1/m, the limit for the road is 0.03.
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  parameters->trajectory.max_longitudinal_acc = 0.3;  // as on the robot
  parameters->trajectory.min_lane_changing_velocity = 2.0;
  parameters->trajectory.th_prepare_curvature = 0.03;
  lc_param_ptr_ = parameters;
  planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
  const auto drive_into_bend = [&](const double bend, const double speed) {
    const auto stand_at = [&](const double x) {
      ego_pose_ = autoware::test_utils::createPose(x, 1.75, 0.0, 0.0, 0.0, 0.0);
      auto odometry = set_odometry(ego_pose_);
      odometry->twist.twist.linear.x = speed;
      planner_data_->self_odometry = odometry;
      init_module();
      // the plan that it has bends for a few metres, then it goes straight on
      for (auto & point : normal_lane_change_->prev_module_output_.path.points) {
        auto & pose = point.point.pose;
        constexpr double bends_for = 4.0;  // [m]
        const double ahead = std::max(0.0, pose.position.x - x);
        const double in_bend = std::min(ahead, bends_for);
        const double yaw = bend * in_bend;
        pose = autoware::test_utils::createPose(
          pose.position.x, 1.75 + 0.5 * bend * in_bend * in_bend + yaw * (ahead - in_bend), 0.0, 0.0,
          0.0, yaw);
      }
      normal_lane_change_->update_lanes(false);
      normal_lane_change_->update_filtered_objects();
      normal_lane_change_->update_transient_data(false);
    };
    stand_at(1.0);
    stand_at(1.0 + get_common_data_ptr()->transient_data.dist_to_terminal_start - 2.6);
  };
  const auto finds_path = [&](const double bend, const double speed) {
    drive_into_bend(bend, speed);
    normal_lane_change_->observe_cars();
    normal_lane_change_->updateLaneChangeStatus();
    return normal_lane_change_->getLaneChangeStatus().is_valid_path;
  };
  EXPECT_TRUE(finds_path(0.0, 0.0));
  EXPECT_TRUE(finds_path(-0.06, 0.0));
  EXPECT_TRUE(finds_path(-0.06, 1.1));

  const auto may_bend = [&](const double bend, const double speed) {
    drive_into_bend(bend, speed);
    std::string why;
    PathWithLaneId way;
    const bool is_taken = autoware::behavior_path_planner::utils::lane_change::get_prepare_segment(
      get_common_data_ptr(), normal_lane_change_->prev_module_output_.path, 2.5, way,
      [&](const std::string_view reason, double, double) { why = reason; });
    EXPECT_EQ(why, is_taken ? "" : "the way to its start bends too much [1/m]") << speed;
    return is_taken;
  };
  EXPECT_TRUE(may_bend(-0.06, 0.0));
  EXPECT_TRUE(may_bend(-0.06, 1.1));
  EXPECT_FALSE(may_bend(-0.06, 5.5));  // on the road the limit stays
  EXPECT_TRUE(may_bend(-0.02, 5.5));
}

TEST_F(TestNormalLaneChange, aStayGoesToThePlaceThatLeavesTheRoom)
{
  // farpass in the simulator, build k30: the robot stood 2.46 m across, where its move had ended. A
  // car came up for 5 s, 2.1 m would have left it 1.25 m, and it passed at 0.89 m.
  using autoware::behavior_path_planner::lane_change::decision::Answer;
  using autoware::behavior_path_planner::lane_change::decision::PhaseInput;
  using autoware::behavior_path_planner::lane_change::trace::Reason;
  constexpr double centre = 1.75;
  constexpr double stood = 2.45;  // [m] to the right
  for (const auto & [place, ends_at] :
       {std::pair{std::optional<double>{2.1}, 2.1}, std::pair{std::optional<double>{}, stood}}) {
    init_module();
    ego_pose_ = autoware::test_utils::createPose(1.0, centre, 0.0, 0.0, 0.0, 0.0);
    planner_data_->self_odometry = set_odometry(ego_pose_);
    normal_lane_change_->setData(planner_data_);
    set_previous_approved_path();
    normal_lane_change_->update_lanes(false);
    normal_lane_change_->update_filtered_objects();
    normal_lane_change_->update_transient_data(false);
    normal_lane_change_->updateLaneChangeStatus();
    ASSERT_TRUE(normal_lane_change_->getLaneChangeStatus().is_valid_path);

    const auto planned = normal_lane_change_->getLaneChangePath().path;
    const auto here = std::find_if(
      planned.points.begin(), planned.points.end(),
      [](const auto & p) { return p.point.pose.position.y <= centre - stood; });
    ASSERT_NE(here, planned.points.end());
    ego_pose_.position.x = here->point.pose.position.x;
    ego_pose_.position.y = centre - stood;
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = 5.5;
    odometry->header.stamp = rclcpp::Time(100, 0);
    planner_data_->self_odometry = odometry;
    normal_lane_change_->setData(planner_data_);
    normal_lane_change_->update_transient_data(true);
    set_previous_approved_path();
    auto driven = create_previous_approved_path();
    for (auto & point : driven.points) point.point.pose.position.y -= stood;
    normal_lane_change_->observe_cars();
    normal_lane_change_->begin_change();
    normal_lane_change_->note_path(driven);

    PhaseInput now;
    now.is_approved = true;
    now.over_line = 1.0;
    now.answer = Answer::stay;
    normal_lane_change_->update_phase(now);
    ASSERT_TRUE(normal_lane_change_->phase_.is_staying());
    normal_lane_change_->across_.place = place;
    const auto path = normal_lane_change_->generateOutput().path;
    double farthest = 0.0;
    double at_end = stood;
    for (const auto & point : path.points) {
      const double ahead = point.point.pose.position.x - ego_pose_.position.x;
      if (ahead < 0.0 || ahead > 40.0) continue;
      at_end = centre - point.point.pose.position.y;
      farthest = std::max(farthest, at_end);
    }
    EXPECT_LT(farthest, stood + 0.05);
    EXPECT_NEAR(at_end, ends_at, 0.05);

    // how far back it may go: not out of a lane it has won, and nowhere when the way back is closed
    const double line = 0.5 * normal_lane_change_->gap_lane_width_;
    const double half_width =
      normal_lane_change_->body_over_line() - normal_lane_change_->ego_lateral() + line;
    const bool is_won = normal_lane_change_->is_body_in_target_lane();
    const auto & change = normal_lane_change_->getLaneChangePath().path;
    normal_lane_change_->way_back_closed_by_.reset();
    EXPECT_NEAR(
      normal_lane_change_->keeps_place(change), is_won ? line + half_width : line - half_width,
      1e-6);
    ASSERT_TRUE(normal_lane_change_->evades_to().has_value());
    EXPECT_NEAR(*normal_lane_change_->evades_to(), line - half_width, 1e-6);
    normal_lane_change_->way_back_closed_by_ = Reason{"a car is beside"};
    EXPECT_FALSE(normal_lane_change_->evades_to().has_value());
    EXPECT_NEAR(
      normal_lane_change_->keeps_place(change), is_won ? line + half_width : stood, 0.1);
  }
}

TEST_F(TestNormalLaneChange, theWayAcrossTheLanesNeverStepsBack)
{
  // 22 December, 19:40, run 1223-221926: the approved path has a step of 9 cm within 0.2 m where the
  // change ends and the lane goes on, and the robot stays 1.6 m beside it. One point came 0.44 m
  // behind the one before it, and the trajectory check stopped the robot.
  using autoware::behavior_path_planner::lane_change::decision::Answer;
  using autoware::behavior_path_planner::lane_change::decision::PhaseInput;
  constexpr double centre = 1.75;
  constexpr double stood = 1.6;  // [m] to the right
  init_module();
  ego_pose_ = autoware::test_utils::createPose(1.0, centre, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  normal_lane_change_->updateLaneChangeStatus();
  ASSERT_TRUE(normal_lane_change_->getLaneChangeStatus().is_valid_path);

  auto & planned = normal_lane_change_->status_.lane_change_path.path.points;
  const auto here = std::find_if(planned.begin(), planned.end(), [](const auto & p) {
    return p.point.pose.position.y <= centre - stood;
  });
  ASSERT_NE(here, planned.end());
  ego_pose_.position.x = here->point.pose.position.x;
  ego_pose_.position.y = centre - stood;
  const auto ends = std::find_if(here, planned.end(), [&](const auto & p) {
    return p.point.pose.position.x > ego_pose_.position.x + 12.0;
  });
  ASSERT_NE(ends, planned.end());
  auto after = *ends;
  after.point.pose.position.x += 0.2;
  const auto step = planned.insert(std::next(ends), after);
  for (auto p = step; p != planned.end(); ++p) p->point.pose.position.y += 0.09;
  autoware::motion_utils::insertOrientation(planned, true);

  auto odometry = set_odometry(ego_pose_);
  odometry->twist.twist.linear.x = 0.6;
  odometry->header.stamp = rclcpp::Time(100, 0);
  planner_data_->self_odometry = odometry;
  normal_lane_change_->setData(planner_data_);
  normal_lane_change_->update_transient_data(true);
  set_previous_approved_path();
  auto driven = create_previous_approved_path();
  for (auto & point : driven.points) point.point.pose.position.y -= stood;
  normal_lane_change_->observe_cars();
  normal_lane_change_->begin_change();
  normal_lane_change_->note_path(driven);

  PhaseInput now;
  now.is_approved = true;
  now.over_line = 0.6;
  now.answer = Answer::stay;
  normal_lane_change_->update_phase(now);
  ASSERT_TRUE(normal_lane_change_->phase_.is_staying());
  normal_lane_change_->across_.place = stood;
  const auto path = normal_lane_change_->generateOutput().path;
  ASSERT_GT(path.points.size(), 10u);
  for (size_t i = 1; i < path.points.size(); ++i) {
    const auto & a = path.points.at(i - 1).point.pose.position;
    const auto & b = path.points.at(i).point.pose.position;
    EXPECT_GT(b.x - a.x, 0.0) << "at " << a.x << ", " << a.y;
  }
}

TEST_F(TestNormalLaneChange, theWaitingPlaceDoesNotJumpWhenTheChangeMayEndAtAnAngle)
{
  // 19:40:34 on 22 December, Ahmed: "stop was unnescessary". In the simulator, build k38, the robot
  // braked to 0.3 m/s for a waiting place 3.3 m ahead; then the last change before the turn was
  // allowed to end at an angle, the place was 5.3 m ahead, and it had to start again.
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  auto & data = get_common_data_ptr()->transient_data;
  auto & angled = normal_lane_change_->angled_;
  EXPECT_DOUBLE_EQ(angled.later, 0.0);  // no turn follows here
  const double usual = normal_lane_change_->distance_to_waiting_place();
  angled.later = 2.1;  // as before a turn: known, the usual last place is not reached yet
  const double before = normal_lane_change_->distance_to_waiting_place();
  EXPECT_NEAR(before, usual + angled.later, 1e-9);
  angled.is_on = true;  // reached: the last place itself moves on
  data.dist_to_terminal_start += angled.later;
  EXPECT_NEAR(normal_lane_change_->distance_to_waiting_place(), before, 1e-9);
}

TEST_F(TestNormalLaneChange, inALaneThatIsWonNoStopIsKept)
{
  // 13:40 on 20 December in the simulator, builds k37 and k38: the stop that was set on the way out was
  // kept while the robot's body was in the new lane. Four seconds later it moved back a little for a
  // car, the old place was 0.8 m in front of it, and it braked with 2.5 m/s2.
  using autoware::behavior_path_planner::lane_change::decision::Answer;
  using autoware::behavior_path_planner::lane_change::decision::gentle_stop_way;
  using autoware::behavior_path_planner::lane_change::decision::PhaseInput;
  constexpr double centre = 1.75;
  constexpr double across = 3.0;  // [m] to the right: the whole body is over the line
  constexpr double speed = 2.3;
  ego_pose_ = autoware::test_utils::createPose(1.0, centre, 0.0, 0.0, 0.0, 0.0);
  planner_data_->self_odometry = set_odometry(ego_pose_);
  normal_lane_change_->setData(planner_data_);
  set_previous_approved_path();
  normal_lane_change_->update_lanes(false);
  normal_lane_change_->update_filtered_objects();
  normal_lane_change_->update_transient_data(false);
  normal_lane_change_->updateLaneChangeStatus();
  ASSERT_TRUE(normal_lane_change_->getLaneChangeStatus().is_valid_path);
  const auto planned = normal_lane_change_->getLaneChangePath().path;
  const auto here = std::find_if(planned.points.begin(), planned.points.end(), [](const auto & p) {
    return p.point.pose.position.y <= centre - across;
  });
  ASSERT_NE(here, planned.points.end());
  ego_pose_.position.x = here->point.pose.position.x;
  ego_pose_.position.y = centre - across;
  const auto drive_at = [&](const int32_t second) {
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = speed;
    odometry->header.stamp = rclcpp::Time(second, 0);
    planner_data_->self_odometry = odometry;
    normal_lane_change_->setData(planner_data_);
    normal_lane_change_->update_transient_data(true);
    set_previous_approved_path();
    normal_lane_change_->observe_cars();
  };
  drive_at(100);
  auto driven = create_previous_approved_path();
  for (auto & point : driven.points) point.point.pose.position.y -= across;
  normal_lane_change_->begin_change();
  normal_lane_change_->note_path(driven);
  PhaseInput now;
  now.is_approved = true;
  now.over_line = 1.0;
  now.answer = Answer::stay;
  normal_lane_change_->update_phase(now);
  ASSERT_TRUE(normal_lane_change_->is_body_in_target_lane());
  normal_lane_change_->generateOutput();

  auto & stop = normal_lane_change_->stop_place_;
  const double station = normal_lane_change_->memory_->station;
  stop.update({station, speed, 5.0, 30.0});  // on the way out, 5 m ahead
  normal_lane_change_->generateOutput();
  const auto later = stop.update({station + 4.2, speed, 1.0, 26.0});
  ASSERT_TRUE(later.has_value());
  EXPECT_GE(*later, gentle_stop_way(speed));
}

TEST_F(TestNormalLaneChange, theStoryOfAChangeGoesOnInTheNextInstance)
{
  // every step has its reason, and the counters outlive the instance that a take-back ends
  using autoware::behavior_path_planner::lane_change::decision::Answer;
  using autoware::behavior_path_planner::lane_change::decision::PhaseInput;
  using autoware::behavior_path_planner::lane_change::trace::Reason;
  ego_pose_ = autoware::test_utils::createPose(1.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  double time = 100.0;
  const auto next_cycle = [&]() {
    time += 0.1;
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = 3.0;
    odometry->header.stamp = rclcpp::Time(static_cast<int64_t>(time * 1e9));
    planner_data_->self_odometry = odometry;
    auto & module = *normal_lane_change_;
    module.setData(planner_data_);
    set_previous_approved_path();
    module.decision_trace().enable(true);
    module.decision_trace().begin();
    module.update_lanes(false);
    module.update_filtered_objects();
    module.update_transient_data(false);
    module.observe_cars();
    module.updateLaneChangeStatus();
  };
  const auto wait_and_start = [&]() {
    for (int i = 0; i < 10; ++i) {
      next_cycle();
      EXPECT_EQ(normal_lane_change_->update_waiting_phase(), "");
      normal_lane_change_->complete_decision_trace(true);
    }
    next_cycle();
    normal_lane_change_->begin_change();
  };
  const auto count_told = [&](const std::string & step) {
    const auto & events = normal_lane_change_->decision_trace().cycle().events;
    return std::count_if(events.begin(), events.end(), [&](const auto & event) {
      return event.what == "told" && event.why.rfind(step + ": ", 0) == 0;
    });
  };

  normal_lane_change_->set_attempt("364263c6");
  next_cycle();
  normal_lane_change_->update_waiting_phase();
  EXPECT_EQ(count_told("wanted"), 1);
  normal_lane_change_->complete_decision_trace(true);
  const auto cycle = normal_lane_change_->decision_trace().cycle();
  EXPECT_EQ(cycle.phase, "lean");
  EXPECT_EQ(cycle.stays, 0);
  ASSERT_TRUE(cycle.decides.has_value());
  EXPECT_FALSE(cycle.decides->rule.empty());
  next_cycle();
  normal_lane_change_->update_waiting_phase();
  EXPECT_EQ(count_told("wanted"), 0);
  wait_and_start();
  EXPECT_EQ(count_told("approved"), 1);

  PhaseInput now;
  now.time = time;
  now.is_approved = true;
  now.over_line = -0.4;
  now.answer = Answer::no;
  now.is_danger = true;
  normal_lane_change_->end_reason_ = Reason{"a car behind would have to brake", "a5", 3.2, 2.5};
  normal_lane_change_->update_phase(now);
  normal_lane_change_->note_end("cancel", "BackInItsLane", false);
  EXPECT_EQ(count_told("taken back"), 1);

  const auto before = normal_lane_change_;
  init_module();
  normal_lane_change_->share_memory(before->memory_);
  normal_lane_change_->set_attempt("b7359f01");
  wait_and_start();
  normal_lane_change_->note_made();
  EXPECT_EQ(count_told("made"), 1);

  const auto health = normal_lane_change_->memory_->change_log.health(time);
  EXPECT_EQ(health.counts.taken_back, 1U);
  EXPECT_EQ(health.counts.made, 1U);
  EXPECT_EQ(health.counts.without_reason, 0U);
  EXPECT_FALSE(health.is_wanted);
}

TEST_F(TestNormalLaneChange, aChangeThatWaitsIsNotFinishedWhenTheRobotSwingsOverTheLine)
{
  // The trip home in the simulator, build k42: a change was taken back while the robot still moved
  // sideways, its middle came 3 cm over the line, and the change that waited there ended as if it
  // were made. For one cycle nobody had the plan, it jumped by 1.6 m: an emergency stop.
  // Driven into the target lane by hand or by remote, the robot needs that change no more.
  using autoware_adapi_v1_msgs::msg::OperationModeState;
  // it has no path yet: the end of one is the origin of the map, behind the robot
  ego_pose_.position.x = 20.0;
  planner_data_->self_odometry = set_odometry(ego_pose_);
  auto module = std::make_unique<OpenLaneChange>(lc_param_ptr_, lc_type_, lc_direction_);
  auto & change = *module;
  change.setData(planner_data_);
  change.prev_module_output_.path = create_previous_approved_path();
  change.update_lanes(false);
  ASSERT_FALSE(change.get_target_lanes().empty());
  rclcpp::Node node("test_waiting_change", get_node_options());
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  MarkerMap markers;
  OpenInterface interface(
    "lane_change_right", node, parameters, RtcMap{}, markers, nullptr, std::move(module));
  interface.waitApproval();

  const auto is_finished_at = [&](const double over_line, const std::uint8_t mode) {
    auto pose = ego_pose_;
    pose.position.y = -over_line;
    planner_data_->self_odometry = set_odometry(pose);
    OperationModeState state;
    state.mode = mode;
    state.is_autoware_control_enabled = true;
    planner_data_->operation_mode = std::make_shared<OperationModeState>(state);
    change.setData(planner_data_);
    return interface.canTransitSuccessState();
  };
  EXPECT_FALSE(is_finished_at(0.03, OperationModeState::AUTONOMOUS));
  EXPECT_FALSE(is_finished_at(-0.5, OperationModeState::REMOTE));  // still in its own lane
  EXPECT_TRUE(is_finished_at(1.75, OperationModeState::REMOTE));
}

TEST_F(TestNormalLaneChange, whoWaitsBehindAShiftThatIsHeldHasNoGo)
{
  // The planner manager locks the way of a change that waits behind an avoidance with a shift in
  // hand: its go would delete that shift. The lock means nothing once the change is approved.
  auto module = std::make_unique<OpenLaneChange>(lc_param_ptr_, lc_type_, lc_direction_);
  module->setData(planner_data_);
  module->status_.is_safe = true;
  ASSERT_TRUE(module->isSafe());
  rclcpp::Node node("test_held_change", get_node_options());
  auto parameters =
    std::make_shared<autoware::behavior_path_planner::LaneChangeParameters>(*lc_param_ptr_);
  MarkerMap markers;
  OpenInterface interface(
    "lane_change_right", node, parameters, RtcMap{}, markers, nullptr, std::move(module));
  interface.waitApproval();
  EXPECT_TRUE(interface.isExecutionReady());
  interface.lockOutputPath();
  EXPECT_FALSE(interface.isExecutionReady());
  interface.unlockOutputPath();
  EXPECT_TRUE(interface.isExecutionReady());
  interface.clearWaitingApproval();
  interface.lockOutputPath();
  EXPECT_TRUE(interface.isExecutionReady());
}

TEST_F(TestNormalLaneChange, whoPassesKeepsHisRoomFromTheGoOn)
{
  // 19:38 on 22 December in the simulator, build k52 (71.1 s): the change was approved while a car
  // came past at 11.6 m/s, the robot drove 5.1. On the way to the line the robot moved over by
  // 0.36 m, the car came 0.9 m nearer by itself, and they touched.
  using autoware_perception_msgs::msg::ObjectClassification;
  constexpr double centre = 1.75;
  constexpr double start = 40.0;     // [m]
  constexpr double speed = 5.1;      // [m/s]
  constexpr double car_speed = 11.6;  // [m/s]
  constexpr double cycle = 0.1;      // [s]
  const auto & vehicle = planner_data_->parameters.vehicle_info;
  const double half_width = 0.5 * vehicle.vehicle_width_m;
  // where the robot is, and where the car's near side is, both from the centre of the robot's lane
  struct Row
  {
    double time;
    double out;
    double near_side;
    bool is_beside;
  };
  const auto drive = [&](const bool with_car, const double comes_nearer) {
    ego_pose_ = autoware::test_utils::createPose(start, centre, 0.0, 0.0, 0.0, 0.0);
    planner_data_->dynamic_object = std::make_shared<PredictedObjects>();
    std::vector<Row> rows;
    for (int i = 0; i < 80; ++i) {
      const double time = i * cycle;
      const auto stamp = rclcpp::Time(100, 0) + rclcpp::Duration::from_seconds(time);
      auto odometry = set_odometry(ego_pose_);
      odometry->twist.twist.linear.x = speed;
      odometry->header.stamp = stamp;
      planner_data_->self_odometry = odometry;
      // so near that it is past when this vehicle, which is wider than the robot, is at the line
      const double car_x = start - 5.0 + car_speed * time;
      const double car_y = -1.45 + comes_nearer * std::clamp(time / 1.5, 0.0, 1.0);
      auto objects = std::make_shared<PredictedObjects>();
      objects->header.stamp = stamp;
      if (with_car) {
        objects->objects = {object_at(ObjectClassification::CAR, car_x, car_y, car_speed)};
      }
      planner_data_->dynamic_object = objects;
      if (i == 0) init_module();
      auto & module = *normal_lane_change_;
      module.setData(planner_data_);
      set_previous_approved_path();
      const bool is_approved = i > 0;
      module.update_lanes(is_approved);
      module.update_filtered_objects();
      module.update_transient_data(is_approved);
      module.observe_cars();
      if (is_approved) {
        module.update_running_phase();
      } else {
        // the change that was approved there: it moves out after half a second
        module.status_.lane_change_path = change_at(centre, start + 2.5, 28.0, speed);
        module.status_.is_valid_path = true;
        module.status_.is_safe = true;
        module.begin_change();
      }
      EXPECT_TRUE(module.phase_.is_running())
        << "taken back after " << time << " s: " << (module.end_reason_ ? module.end_reason_->rule : "")
        << (module.end_reason_ ? module.end_reason_->value : 0.0) << " of "
        << (module.end_reason_ ? module.end_reason_->limit : 0.0);
      if (!module.phase_.is_running()) return rows;
      const auto path = module.generateOutput().path;
      module.note_path(path);
      const auto next = autoware::motion_utils::calcLongitudinalOffsetPoint(
        path.points, ego_pose_.position, speed * cycle);
      if (!next) break;
      const double near_side = centre - car_y - 1.05;
      const bool is_beside = std::abs(car_x - ego_pose_.position.x) < 5.0;
      rows.push_back({time, centre - ego_pose_.position.y, near_side, with_car && is_beside});
      ego_pose_.position = *next;
    }
    return rows;
  };
  const auto over_line_after = [&](const std::vector<Row> & rows) {
    const auto over = std::find_if(rows.begin(), rows.end(), [&](const Row & row) {
      return row.out + half_width >= centre;
    });
    return over == rows.end() ? 99.0 : over->time;
  };
  const double alone = over_line_after(drive(false, 0.0));
  ASSERT_LT(alone, 5.0);
  for (const double comes_nearer : {0.0, 0.5, 0.9}) {
    const auto rows = drive(true, comes_nearer);
    double least = 99.0;
    double gone = 0.0;
    for (const auto & row : rows) {
      if (!row.is_beside) continue;
      const double room = row.near_side - row.out - half_width;
      least = std::min(least, room);
      gone = row.time;
      // the room of a waiting robot, or, when he takes it himself, the robot in its lane's middle
      EXPECT_GT(room, std::min(lc_param_ptr_->lean.side_room, row.near_side - half_width) - 0.1)
        << comes_nearer << " m nearer, " << row.time << " s, the robot " << row.out << " m out";
    }
    ASSERT_LT(least, 99.0);
    // and then it goes, about as soon as a change that starts when he is gone
    EXPECT_LT(over_line_after(rows), gone + alone + 1.2) << comes_nearer;
  }
}

TEST_F(TestNormalLaneChange, whereItStaysForSomebodyWhoPasses)
{
  using autoware::behavior_path_planner::lane_change::decision::Answer;
  using autoware::behavior_path_planner::lane_change::decision::AcrossAnswer;
  using autoware::behavior_path_planner::lane_change::decision::PhaseInput;
  using autoware_perception_msgs::msg::ObjectClassification;
  constexpr double centre = 1.75;
  constexpr double speed = 5.1;     // [m/s]
  constexpr double out = 0.5;       // [m] so far it has moved over
  std::string id;  // of object_at
  for (int i = 0; i < 16; ++i) id += "07";
  const std::vector<std::string> lets_by{id};
  const auto & vehicle = planner_data_->parameters.vehicle_info;
  const double at_line = centre - 0.5 * vehicle.vehicle_width_m;
  double seconds = 0.0;
  const auto look = [&](const double x, const std::vector<double> & car_y, const double own_way) {
    seconds += 0.1;
    const auto stamp = rclcpp::Time(100, 0) + rclcpp::Duration::from_seconds(seconds);
    ego_pose_ = autoware::test_utils::createPose(x, centre - out, 0.0, 0.0, 0.0, 0.0);
    auto odometry = set_odometry(ego_pose_);
    odometry->twist.twist.linear.x = speed;
    odometry->header.stamp = stamp;
    planner_data_->self_odometry = odometry;
    auto objects = std::make_shared<PredictedObjects>();
    objects->header.stamp = stamp;
    for (const double y : car_y) {  // beside the robot and hardly faster
      objects->objects.push_back(object_at(ObjectClassification::CAR, x, y, speed + 1.0));
    }
    planner_data_->dynamic_object = objects;
    auto & module = *normal_lane_change_;
    module.setData(planner_data_);
    set_previous_approved_path();
    for (auto & point : module.prev_module_output_.path.points) {
      point.point.pose.position.y -= own_way;
    }
    module.update_filtered_objects();
    module.update_transient_data(module.phase_.is_running());
    module.observe_cars();
  };
  const auto begin = [&](const double x, const double car_y, const double own_way) {
    ego_pose_ = autoware::test_utils::createPose(x, centre, 0.0, 0.0, 0.0, 0.0);
    planner_data_->self_odometry = set_odometry(ego_pose_);
    init_module();
    normal_lane_change_->update_lanes(false);
    look(x, {car_y}, own_way);
    normal_lane_change_->status_.lane_change_path = change_at(centre, x - 6.0, 28.0, speed);
    for (auto & point : normal_lane_change_->status_.lane_change_path.path.points) {
      point.lane_ids = {1};  // or the resampling leaves it out
    }
    normal_lane_change_->status_.is_valid_path = true;
    normal_lane_change_->status_.is_safe = true;
    normal_lane_change_->begin_change();
    look(x, {car_y}, own_way);  // it runs: the way before it has no lean any more
    return normal_lane_change_->stay_for_passing(lets_by, {});
  };
  constexpr double x = 40.0;
  // one in the middle of his lane leaves room beyond the line: the robot stays inside its own
  auto stay = begin(x, -1.95, 0.0);
  ASSERT_TRUE(stay);
  EXPECT_EQ(stay->answer, Answer::stay);
  EXPECT_NEAR(*stay->place, at_line - lc_param_ptr_->lean.inside_line, 0.02);
  // one near the line: 0.7 m beside him
  stay = begin(x, -1.2, 0.0);
  ASSERT_TRUE(stay);
  EXPECT_NEAR(*stay->place, 1.75 + 1.2 - 1.05 - 0.95 - lc_param_ptr_->lean.side_room, 0.05);
  // he has hardly any left himself: back to the middle of the lane ...
  stay = begin(x, -0.6, 0.0);
  ASSERT_TRUE(stay);
  EXPECT_NEAR(*stay->place, 0.0, 0.02);
  // ... but no farther back than its way is without the change: something stands on the other side
  stay = begin(x, -0.6, 0.4);
  ASSERT_TRUE(stay);
  EXPECT_NEAR(*stay->place, 0.4, 0.02);

  // the tracker loses him for a moment: he is still there
  const auto last = begin(x, -1.2, 0.0);
  ASSERT_TRUE(last);
  look(x + 0.5, {}, 0.0);
  stay = normal_lane_change_->stay_for_passing(lets_by, *last);
  ASSERT_TRUE(stay);
  EXPECT_EQ(*stay->place, *last->place);
  EXPECT_FALSE(normal_lane_change_->stay_for_passing(lets_by, AcrossAnswer{}));
  EXPECT_FALSE(normal_lane_change_->stay_for_passing({}, *last));

  // before the last place it stops where a waiting robot stops: from there the change still fits
  begin(x, -1.2, 0.0);
  const double near_last_place = x + normal_lane_change_->distance_to_waiting_place() - 15.0;
  stay = begin(near_last_place, -1.2, 0.0);
  ASSERT_TRUE(stay);
  normal_lane_change_->across_ = *stay;
  PhaseInput now;
  now.time = 100.0 + seconds;
  now.is_approved = true;
  now.over_line = normal_lane_change_->body_over_line();
  ASSERT_LT(now.over_line, 0.0);
  now.answer = Answer::stay;
  now.keeps_room = true;
  normal_lane_change_->update_phase(now);
  ASSERT_TRUE(normal_lane_change_->phase_.is_staying());
  normal_lane_change_->generateOutput();
  const auto stop = normal_lane_change_->getStopPose();
  ASSERT_TRUE(stop);
  EXPECT_NEAR(
    stop->pose.position.x - ego_pose_.position.x, normal_lane_change_->distance_to_waiting_place(),
    1.0);
}
