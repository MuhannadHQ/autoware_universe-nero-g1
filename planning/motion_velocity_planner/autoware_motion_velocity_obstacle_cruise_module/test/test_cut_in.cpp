// A vehicle beside the robot that comes into its way (DESIGN-cutin.md): whom the rule yields to.

#include "../src/cut_in.hpp"

#include <autoware/motion_velocity_planner_common/polygon_utils.hpp>
#include <autoware/motion_velocity_planner_common/utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace autoware::motion_velocity_planner
{
namespace
{
struct Place
{
  double x{0.0}, y{0.0}, yaw{0.0}, v{0.0};
};
struct Box
{
  double l{4.5}, w{1.84};
};
struct Asked
{
  double t;
  double deceleration;
  double room_then;
  bool is_limit;
};

constexpr double lane = 2.7;         // [m] between the middles: 1.37 m from his side to the robot's way
constexpr double robot_speed = 5.5;  // [m/s]

// as on the car
CutInParam on_the_car()
{
  CutInParam p;
  p.horizon = 3.0;
  p.side_room = 1.2;
  p.reach = 2.0;
  p.max_heading = 12.0;
  p.max_deceleration = 2.0;
  p.cycles = 2;
  p.least_gain = 0.2;
  p.critical_room = 0.5;
  p.taper = 0.1;
  p.hold_gain = 0.05;
  p.from_behind = {1.5, 2.5, 0.5, 0.05, 0.5, 0.5, 1.0};
  p.turning_in = {40.0, 90.0, 3.0, 6.0, 2.5};
  return p;
}

class CutInTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {{"wheel_radius", 0.21},
       {"wheel_width", 0.12},
       {"wheel_base", 0.85},
       {"wheel_tread", 0.645},
       {"front_overhang", 0.4},
       {"rear_overhang", 0.35},
       {"left_overhang", 0.088},
       {"right_overhang", 0.088},
       {"vehicle_height", 0.52},
       {"max_steer_angle", 0.35}});
    node_ = std::make_shared<rclcpp::Node>("test_cut_in", options);
    data_ = std::make_shared<PlannerData>(*node_);
    data_->is_driving_forward = true;
    use(on_the_car());
  }

  void use(const CutInParam & param)
  {
    CommonParam common;
    common.limit_min_jerk = -1.5;
    common.max_jerk = 1.0;
    const std::vector<uint8_t> vehicles{1, 2, 3, 4, 5};
    rule_ = std::make_unique<CutInRule>(param, vehicles, 1.5, common);
  }

  std::optional<Asked> cycle(
    const double t, const Place & robot, const std::vector<Place> & plan, const Place & other, const Box & box)
  {
    std::vector<TrajectoryPoint> points;
    for (const auto & p : plan) {
      TrajectoryPoint q;
      q.pose.position.x = p.x;
      q.pose.position.y = p.y;
      q.longitudinal_velocity_mps = static_cast<float>(robot_speed);
      points.push_back(q);
    }
    for (size_t i = 0; i < points.size(); ++i) {
      const auto & a = points.at(std::min(i, points.size() - 2)).pose.position;
      const auto & b = points.at(std::min(i, points.size() - 2) + 1).pose.position;
      points.at(i).pose.orientation = autoware_utils::create_quaternion_from_yaw(std::atan2(b.y - a.y, b.x - a.x));
    }
    auto & ego = data_->current_odometry;
    ego.pose.pose.position.x = robot.x;
    ego.pose.pose.position.y = robot.y;
    ego.pose.pose.orientation = autoware_utils::create_quaternion_from_yaw(robot.yaw);
    ego.twist.twist.linear.x = robot.v;
    autoware_perception_msgs::msg::PredictedObject o;
    o.object_id.uuid[0] = 0xab;
    autoware_perception_msgs::msg::ObjectClassification c;
    c.label = autoware_perception_msgs::msg::ObjectClassification::CAR;
    c.probability = 1.0;
    o.classification.push_back(c);
    o.shape.dimensions.x = box.l;
    o.shape.dimensions.y = box.w;
    auto & k = o.kinematics;
    k.initial_pose_with_covariance.pose.position.x = other.x;
    k.initial_pose_with_covariance.pose.position.y = other.y;
    k.initial_pose_with_covariance.pose.orientation = autoware_utils::create_quaternion_from_yaw(other.yaw);
    k.initial_twist_with_covariance.twist.linear.x = other.v;
    data_->objects = {std::make_shared<PlannerData::Object>(o)};
    const auto coarse = utils::decimate_trajectory_points_from_ego(points, ego.pose.pose, 3.0, 1.046, 2.0, 0.0);
    const auto polys =
      polygon_utils::create_one_step_polygons(coarse, data_->vehicle_info_, ego.pose.pose, 0.0, true, 1.5, 2.0);
    VelocityPlanningResult result;
    const auto yields = rule_->plan(
      points, *data_, polys, rclcpp::Time(static_cast<int64_t>((1000.0 + t) * 1e9)), node_->get_logger(), result);
    // who is named is braked for, and the other way round
    EXPECT_EQ(yields.empty(), result.slowdown_intervals.empty() && !result.velocity_limit);
    if (yields.empty()) return std::nullopt;
    EXPECT_EQ(yields.front().object_id.uuid[0], 0xab);
    return Asked{t, yields.front().deceleration, yields.front().room_then, result.velocity_limit.has_value()};
  }

  // Both drive along x, the robot in the middle, he `side` beside it. From 1 s on he comes over with `turn`; the tracker's box points
  // `off` toward the robot more than he drives.
  std::vector<Asked> beside(
    const double ahead, const double speed, const double side, const double turn, const double off, const double until = 6.0)
  {
    std::vector<Place> plan;
    for (double x = -20.0; x <= 120.0; x += 1.0) plan.push_back({x, 0.0});
    std::vector<Asked> asked;
    Place other{ahead, side, 0.0, speed};
    const double toward = -std::copysign(1.0, side);
    for (int i = 0; i < static_cast<int>(until * 10.0); ++i) {
      const double t = 0.1 * i;
      const double way = 1.0 <= t && 0.0 < side * other.y ? toward * turn : 0.0;
      other.x += 0.1 * speed * std::cos(way);
      other.y += 0.1 * speed * std::sin(way);
      other.yaw = way + toward * off;
      const Place robot{robot_speed * t, 0.0, 0.0, robot_speed};
      if (const auto a = cycle(t, robot, plan, other, {})) asked.push_back(*a);
    }
    return asked;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<PlannerData> data_;
  std::unique_ptr<CutInRule> rule_;
};

std::string text(const std::vector<Asked> & asked)
{
  std::ostringstream s;
  for (const auto & a : asked) {
    s << a.t << " s: " << a.deceleration << " m/s2 for " << a.room_then << " m; ";
  }
  return s.str();
}
constexpr double degrees = M_PI / 180.0;
}  // namespace

// He comes over with 8 degrees, a little faster than the robot and beside its nose: seen within 0.4 s.
TEST_F(CutInTest, whoComesOverIsYieldedToAtOnce)
{
  for (const double side : {lane, -lane}) {
    SetUp();
    const auto asked = beside(1.0, 6.2, side, 8.0 * degrees, 0.0);
    ASSERT_FALSE(asked.empty()) << side;
    EXPECT_LT(asked.front().t, 1.41) << text(asked);
    EXPECT_GE(asked.front().deceleration, 0.5) << text(asked);
  }
}

// The gentle one: he drifts over with 3 degrees until he is in the way.
TEST_F(CutInTest, whoDriftsOverIsYieldedToBeforeHeIsInTheWay)
{
  const auto asked = beside(1.0, 5.8, lane, 3.0 * degrees, 0.0, 8.0);
  ASSERT_FALSE(asked.empty());
  // his side is at the way after (2.7 - 0.92 - 0.41) / (5.8 sin 3 deg) = 4.5 s
  EXPECT_LT(asked.front().t, 1.0 + 4.5 - 1.5) << text(asked);
}

// He pulls ahead while he comes over: when he is in the way he is long gone.
TEST_F(CutInTest, whoIsGoneBeforeHeIsInTheWayIsNotYieldedTo)
{
  const auto asked = beside(4.0, 11.0, lane, 5.0 * degrees, 0.0, 4.0);
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// A yield does not flicker: once begun it lasts until there is clearly room again.
TEST_F(CutInTest, aYieldHasNoGaps)
{
  const auto asked = beside(1.0, 6.2, lane, 6.0 * degrees, 0.0, 3.0);
  ASSERT_GT(asked.size(), 5u);
  EXPECT_NEAR(asked.back().t - asked.front().t, 0.1 * static_cast<double>(asked.size() - 1), 0.11) << text(asked);
}

// He drives ahead of the robot in its way: that is cruise's.
TEST_F(CutInTest, whoIsAheadInTheWayIsNotACutIn)
{
  const auto asked = beside(8.0, 4.0, 0.3, 0.0, 0.0);
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// He turns in from the side ahead of the nose and does not give way: a velocity limit.
TEST_F(CutInTest, whoTurnsInAndCannotStopAnyMoreIsBrakedFor)
{
  std::vector<Place> plan;
  for (double x = -20.0; x <= 120.0; x += 1.0) plan.push_back({x, 0.0});
  std::vector<Asked> asked;
  Place other{8.0, 9.0, -60.0 * degrees, 5.0};
  for (int i = 0; i < 20; ++i) {
    const double t = 0.1 * i;
    other.x += 0.1 * other.v * std::cos(other.yaw);
    other.y += 0.1 * other.v * std::sin(other.yaw);
    if (const auto a = cycle(t, {robot_speed * t, 0.0, 0.0, robot_speed}, plan, other, {})) asked.push_back(*a);
  }
  ASSERT_FALSE(asked.empty());
  EXPECT_TRUE(asked.front().is_limit);
}
}  // namespace autoware::motion_velocity_planner
