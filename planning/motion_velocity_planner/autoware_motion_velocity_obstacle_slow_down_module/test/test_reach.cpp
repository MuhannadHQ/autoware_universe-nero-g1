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

// How far beside our way a thing still sets a limit belongs to its class (31 Dec 2026): a person who stands is passed slowly out to
// 1.5 m, everybody else keeps the common reach. The table, the switches and the robot are the car's.

#include "../src/obstacle_slow_down_module.hpp"

#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::motion_velocity_planner
{
namespace
{
constexpr double half_robot = 0.5 * 0.645 + 0.088;  // [m]
constexpr double robot_speed = 1.94;                // [m/s]

struct Thing
{
  uint8_t label;
  double length, width;
  double speed = 0.0;  // [m/s] along its own heading
  double yaw = 0.0;
  bool on_left = true;
};
const Thing person{ObjectClassification::PEDESTRIAN, 0.6, 0.6};
const Thing parked_car{ObjectClassification::CAR, 4.5, 1.8};

class ReachTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    setenv("NERO_OSD_TYPE_PARAMS", "1", 1);
    setenv("NERO_OSD_NOT_IN_WAY", "3.0,1.1,30,0.2,0.3,1.0,0.5", 1);
    setenv("NERO_OSD_ONCOMING_STILL", "1.4,135,0", 1);
    setenv("NERO_OSD_PERSON", "0.3,0.5,0.3,2,8", 1);
    setenv("NERO_OSD_CLOSE_LEAD", "0.3", 1);
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // the module with the car's table, and 0.8 m/s beside a person who stands; `reach` [m]: theirs, or none of their own
  // `unnamed_slowly`: with a row for things without a name, 0.8 m/s beside those that stand and nothing for those that move
  void start(const std::optional<double> reach, const bool unnamed_slowly = false)
  {
    std::vector<rclcpp::Parameter> p;
    const std::vector<std::pair<std::string, double>> robot = {
      {"wheel_radius", 0.21},  {"wheel_width", 0.12},     {"wheel_base", 0.85},     {"wheel_tread", 0.645},   {"front_overhang", 0.4},
      {"rear_overhang", 0.35}, {"left_overhang", 0.088},  {"right_overhang", 0.088}, {"vehicle_height", 0.52}, {"max_steer_angle", 0.35},
      {"normal.min_acc", -1.0}, {"normal.max_acc", 1.0},  {"normal.min_jerk", -1.0}, {"normal.max_jerk", 1.0}, {"limit.min_acc", -2.5},
      {"limit.max_acc", 1.0},  {"limit.min_jerk", -1.5},  {"limit.max_jerk", 1.5}};
    for (const auto & [name, value] : robot) p.emplace_back(name, value);
    const std::string plan = "obstacle_slow_down.slow_down_planning.";
    const std::string filter = "obstacle_slow_down.obstacle_filtering.";
    const std::vector<std::pair<std::string, double>> planning = {
      {"slow_down_min_acc", -1.0}, {"slow_down_min_jerk", -1.0}, {"lpf_gain_slow_down_vel", 0.9}, {"lpf_gain_lat_dist", 0.9},
      {"lpf_gain_dist_to_slow_down", 0.7}, {"time_margin_on_target_velocity", 1.5}, {"moving_object_speed_threshold", 0.5},
      {"moving_object_hysteresis_range", 0.1}};
    for (const auto & [name, value] : planning) p.emplace_back(plan + name, value);
    const std::string table = plan + "object_type_specified_params.";
    std::vector<std::string> types{"default", "car", "truck", "pedestrian", "bicycle"};
    if (unnamed_slowly) types.push_back("unknown");
    p.emplace_back(table + "types", types);
    const auto row = [&](const std::string & name, const double near, const double far, const double slow, const double fast) {
      p.emplace_back(table + name + ".min_lat_margin", near);
      p.emplace_back(table + name + ".max_lat_margin", far);
      p.emplace_back(table + name + ".min_ego_velocity", slow);
      p.emplace_back(table + name + ".max_ego_velocity", fast);
    };
    for (const std::string name : {"default", "car", "truck"}) row(name + ".moving", 0.2, 0.7, 0.7, 2.78);
    row("default.static", 0.2, 0.6, 1.4, 4.17);
    for (const std::string name : {"car", "truck"}) row(name + ".static", 0.4, 0.5, 1.0, 4.17);
    for (const std::string name : {"pedestrian", "bicycle"}) row(name + ".moving", 0.5, 1.0, 0.6, 2.78);
    row("bicycle.static", 0.5, 1.0, 0.6, 4.17);
    row("pedestrian.static", 0.5, 1.0, 0.6, 0.8);
    if (reach) p.emplace_back(table + "pedestrian.static.reach", *reach);
    if (unnamed_slowly) {
      for (const std::string name : {"unknown.moving", "unknown.static"}) row(name, 0.5, 1.0, 0.8, 0.8);
      p.emplace_back(table + "unknown.moving.reach", 0.0);
    }
    for (const std::string name : {"car", "truck", "bus", "trailer", "motorcycle", "bicycle", "pedestrian"}) {
      p.emplace_back(filter + "object_type." + name, true);
    }
    p.emplace_back(filter + "object_type.unknown", unnamed_slowly);
    p.emplace_back(filter + "object_type.pointcloud", false);
    for (const std::string name : {"voxel_grid_x", "voxel_grid_y"}) p.emplace_back(filter + "pointcloud.pointcloud_" + name, 0.05);
    p.emplace_back(filter + "pointcloud.pointcloud_voxel_grid_z", 100000.0);
    p.emplace_back(filter + "pointcloud.pointcloud_cluster_tolerance", 1.0);
    p.emplace_back(filter + "pointcloud.pointcloud_min_cluster_size", 1);
    p.emplace_back(filter + "pointcloud.pointcloud_max_cluster_size", 100000);
    p.emplace_back(filter + "min_lat_margin", 0.0);
    p.emplace_back(filter + "max_lat_margin", 1.1);
    p.emplace_back(filter + "lat_hysteresis_margin", 0.2);
    p.emplace_back(filter + "successive_num_to_entry_slow_down_condition", 5);
    p.emplace_back(filter + "successive_num_to_exit_slow_down_condition", 5);
    rclcpp::NodeOptions options;
    options.parameter_overrides(p);
    module_.reset();
    node_ = std::make_shared<rclcpp::Node>("test_reach", options);
    module_ = std::make_unique<ObstacleSlowDownModule>();
    module_->init(*node_, "obstacle_slow_down");
    data_ = std::make_shared<PlannerData>(*node_);
    data_->ego_nearest_dist_threshold = 3.0;
    data_->ego_nearest_yaw_threshold = 1.046;
    data_->trajectory_polygon_collision_check.decimate_trajectory_step_length = 2.0;
    data_->trajectory_polygon_collision_check.goal_extended_trajectory_length = 6.0;
    data_->trajectory_polygon_collision_check.enable_to_consider_current_pose = true;
    data_->trajectory_polygon_collision_check.time_to_convergence = 1.5;
    data_->current_odometry.pose.pose = pose(10.0, 0.0, 0.0);
    data_->current_odometry.twist.twist.linear.x = robot_speed;
    way_.clear();
    for (double x = 0.0; x < 60.0; x += 0.5) {
      TrajectoryPoint q;
      q.pose = pose(x, 0.0, 0.0);
      q.longitudinal_velocity_mps = static_cast<float>(robot_speed);
      way_.push_back(q);
    }
  }

  static geometry_msgs::msg::Pose pose(const double x, const double y, const double yaw)
  {
    geometry_msgs::msg::Pose q;
    q.position.x = x;
    q.position.y = y;
    q.orientation = autoware_utils::create_quaternion_from_yaw(yaw);
    return q;
  }

  // one planning cycle with the thing 10 m ahead, `gap` [m] beside the robot's side
  std::vector<SlowdownInterval> cycle(const Thing & thing, const double gap, const uint8_t number = 7, const double x = 20.0)
  {
    PredictedObject o;
    o.object_id.uuid.fill(number);
    o.classification.resize(1);
    o.classification.front().label = thing.label;
    o.classification.front().probability = 1.0;
    const double y = half_robot + gap + 0.5 * thing.width;
    o.kinematics.initial_pose_with_covariance.pose = pose(x, thing.on_left ? y : -y, thing.yaw);
    o.kinematics.initial_twist_with_covariance.twist.linear.x = thing.speed;
    o.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    o.shape.dimensions.x = thing.length;
    o.shape.dimensions.y = thing.width;
    o.shape.dimensions.z = 1.6;
    autoware_perception_msgs::msg::PredictedPath path;
    path.confidence = 1.0;
    path.time_step = rclcpp::Duration::from_seconds(0.5);
    for (int i = 0; i < 20; ++i) {
      path.path.push_back(autoware_utils::calc_offset_pose(o.kinematics.initial_pose_with_covariance.pose, 0.5 * i * thing.speed, 0.0, 0.0));
    }
    o.kinematics.predicted_paths = {path};
    autoware_perception_msgs::msg::PredictedObjects list;
    list.header.stamp = node_->now();
    list.objects = {o};
    data_->process_predicted_objects(list);
    return module_->plan(way_, way_, data_).slowdown_intervals;
  }

  // one planning cycle with nobody on the list
  std::vector<SlowdownInterval> nobody()
  {
    autoware_perception_msgs::msg::PredictedObjects list;
    list.header.stamp = node_->now();
    data_->process_predicted_objects(list);
    return module_->plan(way_, way_, data_).slowdown_intervals;
  }

  static double slowest(const std::vector<SlowdownInterval> & limits)
  {
    double v = 99.0;
    for (const auto & l : limits) v = std::min(v, l.velocity);
    return v;
  }

  // [m/s] the limit after the thing has been on the list for a second; none: it is passed as if it were not there
  std::optional<double> limit(const Thing & thing, const double gap)
  {
    std::vector<SlowdownInterval> last;
    for (int i = 0; i < 10; ++i) last = cycle(thing, gap);
    if (last.empty()) return std::nullopt;
    return std::min_element(last.begin(), last.end(), [](const auto & a, const auto & b) { return a.velocity < b.velocity; })->velocity;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<ObstacleSlowDownModule> module_;
  std::shared_ptr<PlannerData> data_;
  std::vector<TrajectoryPoint> way_;
};

TEST_F(ReachTest, whoStandsIsPassedSlowlyOutToTheirReach)
{
  start(1.5);
  const auto near = limit(person, 0.8);
  ASSERT_TRUE(near.has_value());
  EXPECT_LT(*near, 0.85);
  start(1.5);
  const auto beside = limit(person, 1.3);
  ASSERT_TRUE(beside.has_value());  // the open street of 31 Dec: 1.1 to 1.2 m beside us, they step out 2.5 m before us
  EXPECT_NEAR(*beside, 0.8, 0.05);
  start(1.5);
  EXPECT_FALSE(limit(person, 1.7).has_value());
}

TEST_F(ReachTest, everybodyElseKeepsTheCommonReach)
{
  const std::vector<std::pair<std::string, Thing>> others = {
    {"parked car", parked_car},
    {"parked car on the right", {ObjectClassification::CAR, 4.5, 1.8, 0.0, 0.0, false}},
    {"oncoming car that has stopped", {ObjectClassification::CAR, 4.5, 1.8, 0.0, M_PI}},
    {"oncoming car", {ObjectClassification::CAR, 4.5, 1.8, 3.0, M_PI}},
    {"truck", {ObjectClassification::TRUCK, 7.0, 2.4}},
    {"bus", {ObjectClassification::BUS, 11.0, 2.5}},
    {"motorcycle", {ObjectClassification::MOTORCYCLE, 2.0, 0.8}},
    {"bicycle", {ObjectClassification::BICYCLE, 1.8, 0.6}},
    {"cyclist", {ObjectClassification::BICYCLE, 1.8, 0.6, 2.0, M_PI}},
    {"walker", {ObjectClassification::PEDESTRIAN, 0.6, 0.6, 1.2, M_PI}}};
  for (const auto & [name, thing] : others) {
    for (const double gap : {0.3, 0.6, 0.9, 1.05, 1.15, 1.3, 1.45, 1.6}) {
      start(std::nullopt);
      std::vector<std::vector<SlowdownInterval>> today;
      for (int i = 0; i < 10; ++i) today.push_back(cycle(thing, gap));
      start(1.5);
      for (int i = 0; i < 10; ++i) {
        const auto now = cycle(thing, gap);
        ASSERT_EQ(now.size(), today.at(i).size()) << name << ", " << gap << " m, cycle " << i;
        for (size_t k = 0; k < now.size(); ++k) {
          EXPECT_EQ(now.at(k).velocity, today.at(i).at(k).velocity) << name << ", " << gap << " m";
          EXPECT_EQ(now.at(k).from, today.at(i).at(k).from) << name << ", " << gap << " m";
          EXPECT_EQ(now.at(k).to, today.at(i).at(k).to) << name << ", " << gap << " m";
        }
      }
      if (gap > 1.25) {
        EXPECT_FALSE(limit(thing, gap).has_value()) << name << ", " << gap << " m";
      }
    }
  }
}

TEST_F(ReachTest, atTheEdgeItIsOneSlowDownAndNotOnAndOff)
{
  start(1.5);
  for (int i = 0; i < 3; ++i) cycle(person, 1.35);
  for (int i = 0; i < 30; ++i) {
    EXPECT_FALSE(cycle(person, i % 2 == 0 ? 1.55 : 1.45).empty()) << "cycle " << i;
  }
  start(1.5);
  for (int i = 0; i < 30; ++i) {
    EXPECT_TRUE(cycle(person, i % 2 == 0 ? 1.55 : 1.45).empty()) << "cycle " << i;
  }
}

TEST_F(ReachTest, theFirstStepOfWhoStoodLiftsNothing)
{
  const Thing steps_out{ObjectClassification::PEDESTRIAN, 0.6, 0.6, 1.0, -M_PI_2};
  start(1.5);
  for (int i = 0; i < 10; ++i) cycle(person, 1.3);
  for (int i = 0; i < 12; ++i) {
    EXPECT_LT(slowest(cycle(steps_out, 1.3 - 0.1 * i)), 0.85) << "cycle " << i << " after the first step";
  }
  // who has walked all the time is a walker, as before
  start(1.5);
  for (int i = 0; i < 12; ++i) EXPECT_TRUE(cycle(steps_out, 1.3).empty()) << "cycle " << i;
}

TEST_F(ReachTest, whoStoodIsNotGoneWithOneList)
{
  start(1.5);
  for (int i = 0; i < 10; ++i) cycle(person, 1.3);
  for (int i = 0; i < 4; ++i) EXPECT_LT(slowest(nobody()), 0.85) << "list " << i << " without them";
  for (int i = 0; i < 5; ++i) cycle(person, 1.3);
  const Thing without_a_name{ObjectClassification::UNKNOWN, 0.6, 0.6};
  for (int i = 0; i < 4; ++i) EXPECT_LT(slowest(cycle(without_a_name, 1.3)), 0.85) << "list " << i << " without their name";
  for (int i = 0; i < 6; ++i) nobody();
  EXPECT_TRUE(nobody().empty());  // gone for the module's own five cycles
}

TEST_F(ReachTest, whoStoodIsLetGoWhenTheyAreAwayOrPassed)
{
  const Thing walks_off{ObjectClassification::PEDESTRIAN, 0.6, 0.6, 1.2, M_PI_2};
  start(1.5);
  for (int i = 0; i < 10; ++i) cycle(person, 1.3);
  for (int i = 0; i < 5; ++i) cycle(walks_off, 2.0 + 0.12 * i);
  EXPECT_TRUE(cycle(walks_off, 2.7).empty());
  start(1.5);
  for (int i = 0; i < 10; ++i) cycle(person, 1.3);
  data_->current_odometry.pose.pose = pose(22.0, 0.0, 0.0);
  EXPECT_TRUE(nobody().empty());
}

TEST_F(ReachTest, withoutAReachOfItsOwnARowHasTheCommonOne)
{
  start(std::nullopt);
  EXPECT_FALSE(limit(person, 1.3).has_value());
  start(std::nullopt);
  EXPECT_TRUE(limit(person, 0.9).has_value());
}

// The wall of 31 Dec 2026 (1231-034545): one long outline, on the list under five numbers one after the other while we come and pass.
// It begins 7 m ahead of us, so that there is room to be slow 3 m before its near end, as the module wants it
const Thing outline{ObjectClassification::UNKNOWN, 4.0, 8.0};

TEST_F(ReachTest, whatHasNoNameAndStandsIsPassedSlowly)
{
  start(1.5, true);
  const auto beside = limit(outline, 0.7);
  ASSERT_TRUE(beside.has_value());
  EXPECT_NEAR(*beside, 0.8, 0.05);
  double end = 0.0;
  for (const auto & l : cycle(outline, 0.7)) end = std::max(end, l.to.x);
  EXPECT_GT(end, 22.0 + 0.35);  // slow until our rear is past its far end (x = 22 m), not only our bumper
  start(1.5, true);
  EXPECT_FALSE(limit(outline, 1.3).has_value());
  start(1.5, true);
  EXPECT_FALSE(limit({ObjectClassification::UNKNOWN, 0.6, 0.6, 1.2, M_PI}, 0.7).has_value());  // it moves
  start(1.5);
  EXPECT_FALSE(limit(outline, 0.7).has_value());  // no row: as before
}

TEST_F(ReachTest, anotherNumberForTheSameOutlineLiftsNothing)
{
  start(1.5, true);
  for (int i = 0; i < 10; ++i) cycle(outline, 0.7, 1);
  for (uint8_t number = 2; number < 7; ++number) {
    for (int i = 0; i < 6; ++i) {
      EXPECT_LT(slowest(cycle(outline, 0.7, number)), 0.85) << "number " << static_cast<int>(number) << ", cycle " << i;
    }
  }
}

// 1231-033945 and 1231-035321: numbers that live for two or three lists, one after the other
TEST_F(ReachTest, numbersThatLiveShortlyLiftNothing)
{
  start(1.5, true);
  for (int i = 0; i < 10; ++i) cycle(outline, 0.7, 1);
  for (uint8_t number = 2; number < 14; ++number) {
    for (int i = 0; i < 2; ++i) {
      EXPECT_LT(slowest(cycle(outline, 0.7, number)), 0.85) << "number " << static_cast<int>(number) << ", cycle " << i;
    }
  }
  // elsewhere on our way it is another thing: it has to show itself for the five cycles
  start(1.5, true);
  for (int i = 0; i < 10; ++i) cycle(outline, 0.7, 1);
  for (int i = 0; i < 5; ++i) nobody();
  for (int i = 0; i < 4; ++i) EXPECT_TRUE(cycle(outline, 0.7, 2, 40.0).empty()) << "cycle " << i;
}

// The block stands at the far end of the outline: beside it, the middle of the outline is long behind us (repair-7: in 55 of 86 lists
// before the block of 1231-033945 no outline had its middle still ahead of us)
TEST_F(ReachTest, anOutlineIsPassedWhenItsFarEndIsBehindUs)
{
  const Thing wall{ObjectClassification::UNKNOWN, 12.0, 8.0};  // from 8 m behind to 4 m ahead of us, middle 2 m behind
  start(1.5, true);
  data_->current_odometry.twist.twist.linear.x = 0.8;
  for (int i = 0; i < 10; ++i) cycle(wall, 0.7, 1, 8.0);
  EXPECT_LT(slowest(cycle(wall, 0.7, 1, 8.0)), 0.85);
  for (int i = 0; i < 8; ++i) EXPECT_LT(slowest(cycle(wall, 0.7, 2, 8.0)), 0.85) << "with a new number, cycle " << i;
  for (int i = 0; i < 4; ++i) EXPECT_LT(slowest(nobody()), 0.85) << "list " << i << " without it";
  data_->current_odometry.pose.pose = pose(15.0, 0.0, 0.0);
  EXPECT_TRUE(cycle(wall, 0.7, 2, 8.0).empty());  // its far end at x = 14 m is behind us
}

TEST_F(ReachTest, aPersonWhoLosesTheirNameStaysThatPerson)
{
  const Thing without_a_name{ObjectClassification::UNKNOWN, 0.6, 0.6};
  start(1.5, true);
  for (int i = 0; i < 10; ++i) cycle(person, 1.3);
  for (int i = 0; i < 12; ++i) EXPECT_LT(slowest(cycle(without_a_name, 1.3)), 0.85) << "list " << i << " without their name";
}

TEST_F(ReachTest, anOutlineThatIsGoneHoldsNobodyForEver)
{
  start(1.5, true);
  for (int i = 0; i < 10; ++i) cycle(outline, 0.7);
  for (int i = 0; i < 5; ++i) nobody();
  EXPECT_TRUE(nobody().empty());
  start(1.5, true);
  for (int i = 0; i < 10; ++i) cycle(outline, 0.7);
  data_->current_odometry.pose.pose = pose(32.0, 0.0, 0.0);
  EXPECT_TRUE(nobody().empty());  // passed
}

// 1231-225245 and 1231-201920, 31 Dec 2026: a request to slow down became a stop. The speed and the place of a request belong together
struct Drive
{
  double hardest = 0.0;      // [m/s2] the hardest braking a request needs beyond a step of `lead` below the robot's speed
  double slowest = 99.0;     // [m/s] the lowest speed asked for from where the robot is or before
  std::vector<double> asked;  // [m/s] the lowest speed asked for in each cycle
  std::vector<double> driven;  // [m/s] the robot's speed in that cycle
};
constexpr double lead = 0.3;     // [m/s] NERO_OSD_CLOSE_LEAD and NERO_OSD_PERSON
constexpr double prepare = 3.0;  // [m] the limit begins this far before the thing
constexpr double front = 0.85 + 0.4;

// the robot drives on at `speed`, or brakes at 1 m/s2 for what it is asked; `begins(i)` [m]: where the limit begins in list i, before the
// robot's front, as the thing lies in that list
Drive drive(
  PlannerData & data, const double speed, const int cycles, const std::function<double(int)> & begins,
  const std::function<std::vector<SlowdownInterval>(int, double)> & list)
{
  Drive d;
  double x = 10.0, v = speed, a = 0.0;
  for (int i = 0; i < cycles; ++i) {
    data.current_odometry.pose.pose.position.x = x;
    data.current_odometry.twist.twist.linear.x = v;
    data.current_acceleration.accel.accel.linear.x = a;
    double asked = 99.0, now = 99.0;
    for (const auto & l : list(i, x + front + begins(i) + prepare)) {
      const double ahead = std::max(0.0, l.from.x - x);
      asked = std::min(asked, l.velocity);
      if (ahead < 0.5 * v * v) now = std::min(now, std::sqrt(l.velocity * l.velocity + 2.0 * ahead));
      if (ahead < 0.1) d.slowest = std::min(d.slowest, l.velocity);
      if (l.velocity < v - lead - 0.02) d.hardest = std::max(d.hardest, 0.5 * (v * v - l.velocity * l.velocity) / std::max(0.05, ahead));
    }
    d.asked.push_back(asked);
    d.driven.push_back(v);
    const double next = std::max(0.0, std::min(v, std::max(v - 0.1, now)));
    a = (next - v) / 0.1;
    x += 0.05 * (v + next);
    v = next;
  }
  return d;
}

// The outline of a wall whose near end lies 9.6 m ahead, and one list later 7 m nearer (225245: 6.6 m, then 3.3, 0.9, -0.8 m)
TEST_F(ReachTest, whenAnOutlineGrowsTowardsUsTheSpeedIsReckonedAnew)
{
  start(1.5, true);
  double far_end = 0.0;
  const auto wall = [&](int, const double near_end) {
    if (far_end == 0.0) far_end = near_end + 8.0;
    return cycle({ObjectClassification::UNKNOWN, far_end - near_end, 1.0}, 0.7, 1, 0.5 * (near_end + far_end));
  };
  double x0 = 0.0;
  const auto d = drive(*data_, 2.5, 45, [&](const int i) {
    const double x = data_->current_odometry.pose.pose.position.x;
    if (i == 0) x0 = x + 7.9;
    return (i < 8 ? x0 : x0 - 10.4) - x;
  }, wall);
  EXPECT_LT(d.hardest, 1.3);  // gentle: 1 m/s2, and the time to build it up
  EXPECT_LT(d.slowest, 0.85);  // and it does come down to the speed beside it
}

// Two outlines at one place, one after the other: the limit has begun behind us, then it begins 8 m ahead (201920)
TEST_F(ReachTest, whenThePlaceIsStillBehindUsTheSpeedIsNotTheOneForFarAhead)
{
  start(1.5, true);
  const auto wall = [&](const int, const double near_end) {
    return cycle({ObjectClassification::UNKNOWN, 6.0, 1.0}, 0.7, 1, near_end + 3.0);
  };
  const auto d = drive(*data_, 3.56, 14, [](const int i) { return i < 7 ? -3.7 : 8.0; }, wall);
  EXPECT_LT(d.hardest, 1.3);
}

// Nobody who is close by gets less slowing than before: from the first list on at least the step below the robot's speed
TEST_F(ReachTest, whoIsBesideUsIsSlowedForAtOnce)
{
  for (const auto & thing : {person, parked_car}) {
    start(1.5, true);
    // they come beside our way 4 m before the robot's front, and 3 m nearer from one list to the next
    const auto d = drive(*data_, robot_speed, 30, [](const int i) { return i < 6 ? 2.0 : -1.0; }, [&](int, const double near_end) {
      return cycle(thing, 0.2, 1, near_end + 0.5 * thing.length);
    });
    for (size_t i = 6; i < d.asked.size(); ++i) {
      EXPECT_LT(d.asked[i], std::max(d.driven[i] - lead, 1.0) + 0.05) << "list " << i << ", class " << static_cast<int>(thing.label);
    }
    EXPECT_LT(d.asked.back(), 1.05);
  }
}

// A thing that stays where it is: one place, one speed, as it always was
TEST_F(ReachTest, theUsualApproachIsAsItWas)
{
  start(1.5, true);
  const auto d = drive(*data_, robot_speed, 60, [&](int) { return 25.0 - data_->current_odometry.pose.pose.position.x; }, [&](int, const double near_end) {
    return cycle(person, 0.7, 1, near_end + 0.3);
  });
  for (size_t i = 5; i < d.asked.size(); ++i) EXPECT_NEAR(d.asked[i], 0.68, 0.02) << "list " << i;
}
}  // namespace
}  // namespace autoware::motion_velocity_planner
