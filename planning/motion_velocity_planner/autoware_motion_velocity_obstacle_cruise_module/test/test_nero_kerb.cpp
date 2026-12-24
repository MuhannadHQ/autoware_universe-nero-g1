// A vehicle that stood beside the robot's way and moves off (DESIGN-kerb.md): what the rule asks for on recorded tracks and on
// made ones. The recordings are the car's own of 23 December: "O t x y yaw l w v" the vehicle, "E t x y yaw v" the robot,
// "P t x y x y ..." its plan.

#include "../src/nero_kerb.hpp"

#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace autoware::motion_velocity_planner
{
namespace
{
using autoware_planning_msgs::msg::TrajectoryPoint;

struct Place
{
  double x{0.0}, y{0.0}, yaw{0.0}, v{0.0};
};
struct Box
{
  double l{4.5}, w{1.9};
};
struct Asked
{
  double t, speed, deceleration;
};

constexpr double limit_min_jerk = -1.5;
constexpr double max_jerk = 1.0;

class NeroKerbTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // what the car runs
    setenv("NERO_CRUISE_KERB", "1.0,2.5,1.5,2.0,1.2,4.0,0.35", 1);
    setenv("NERO_CRUISE_KERB_ONCOMING", "30,0.5", 1);
    setenv("NERO_CRUISE_KERB_TOWARD", "1", 1);
    rclcpp::init(0, nullptr);
  }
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
    node_ = std::make_shared<rclcpp::Node>("test_nero_kerb", options);
    data_ = std::make_shared<PlannerData>(*node_);
    data_->is_driving_forward = true;
    // the rule keeps its tracks over the whole process: every test has its own vehicle and its own time
    static uint8_t vehicle = 0;
    id_ = ++vehicle;
    start_ = 1000.0 * id_;
  }

  // One planning cycle: the robot at `robot`, the vehicle at `other`. The prediction gives him `way`; without one the road along x,
  // from where he is: it knows the lanes, not what he is up to.
  std::optional<Asked> cycle(
    const double t, const Place & robot, const std::vector<Place> & plan, const Place & other, const Box & box,
    std::vector<Place> way = {})
  {
    for (int i = 0; way.empty() || (i <= 50 && way.size() < 51); ++i) {
      way.push_back({other.x + std::copysign(1.0 * i, std::cos(other.yaw)), other.y});
    }
    std::vector<TrajectoryPoint> points;
    for (const auto & p : plan) {
      TrajectoryPoint q;
      q.pose.position.x = p.x;
      q.pose.position.y = p.y;
      q.pose.orientation = autoware_utils::create_quaternion_from_yaw(p.yaw);
      q.longitudinal_velocity_mps = static_cast<float>(p.v);
      points.push_back(q);
    }
    data_->current_odometry.pose.pose.position.x = robot.x;
    data_->current_odometry.pose.pose.position.y = robot.y;
    data_->current_odometry.pose.pose.orientation = autoware_utils::create_quaternion_from_yaw(robot.yaw);
    data_->current_odometry.twist.twist.linear.x = robot.v;
    data_->predicted_objects_header.stamp = rclcpp::Time(static_cast<int64_t>((start_ + t) * 1e9));
    autoware_perception_msgs::msg::PredictedObject o;
    o.object_id.uuid[0] = id_;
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
    k.predicted_paths.resize(1);
    k.predicted_paths.front().confidence = 1.0;
    for (const auto & p : way) {
      k.predicted_paths.front().path.emplace_back();
      k.predicted_paths.front().path.back().position.x = p.x;
      k.predicted_paths.front().path.back().position.y = p.y;
    }
    data_->objects = {std::make_shared<PlannerData::Object>(o)};
    VelocityPlanningResult result;
    nero_kerb(points, data_, limit_min_jerk, max_jerk, node_->get_logger(), result);
    if (!result.velocity_limit) {
      return std::nullopt;
    }
    return Asked{t, result.velocity_limit->max_velocity, -result.velocity_limit->constraints.min_acceleration};
  }

  std::vector<Asked> replay(const std::string & name)
  {
    // his way as the prediction would give it: the one he then drove
    std::vector<Place> driven;
    {
      std::ifstream file(std::string(TEST_DATA_DIR) + "/" + name);
      for (std::string line; std::getline(file, line);) {
        std::istringstream s(line);
        char kind = 0;
        double t = 0.0;
        Place p;
        if (s >> kind >> t >> p.x >> p.y && kind == 'O') driven.push_back(p);
      }
    }
    size_t seen = 0;
    std::ifstream file(std::string(TEST_DATA_DIR) + "/" + name);
    EXPECT_TRUE(file.good()) << name;
    std::vector<Asked> asked;
    std::vector<Place> plan;
    Place robot;
    std::string line;
    while (std::getline(file, line)) {
      std::istringstream s(line);
      char kind = 0;
      double t = 0.0;
      s >> kind >> t;
      if (kind == 'P') {
        plan.clear();
        for (Place p; s >> p.x >> p.y;) {
          p.v = 5.56;
          plan.push_back(p);
        }
      } else if (kind == 'E') {
        s >> robot.x >> robot.y >> robot.yaw >> robot.v;
      } else if (kind == 'O') {
        Place other;
        Box box;
        s >> other.x >> other.y >> other.yaw >> box.l >> box.w >> other.v;
        if (plan.empty()) {  // before the plans start the vehicle only has to be seen standing
          plan = {{robot.x, robot.y}, {robot.x + 60.0 * std::cos(robot.yaw), robot.y + 60.0 * std::sin(robot.yaw)}};
        }
        std::vector<Place> way{driven.at(seen)};
        for (size_t i = ++seen; i < driven.size() && way.size() < 50; ++i) {
          if (1.0 < std::hypot(driven[i].x - way.back().x, driven[i].y - way.back().y)) way.push_back(driven[i]);
        }
        if (way.size() < 3) way.clear();
        if (const auto a = cycle(t, robot, plan, other, box, way)) {
          asked.push_back(*a);
        }
      }
    }
    return asked;
  }

  // A straight road along x, the robot in it at a constant speed. The vehicle stands at (0, side) for 6 s, then drives off;
  // from `straight` metres on it comes over at the slope `slope`. The boxes breathe a little, as the tracker's do.
  struct Drive
  {
    double side;         // [m] of its middle, to the left
    double ahead;        // [m] its rear in front of the robot's nose when it moves off
    double speed;        // [m/s] it drives off up to this
    double straight;     // [m]
    double slope;
    double robot_speed;  // [m/s]
    double slows_at{1000.0};  // [m] from here on ...
    double then_speed{0.0};   // [m/s] ... it slows down to this at 1.5 m/s2
    double jumps_at{1000.0};  // [m] here its box is 0.6 m too far ahead for one cycle
    double speeds_up{1.0};    // [m/s2]
  };
  struct Course
  {
    std::vector<Asked> asked;
    double comes_over{-1.0};  // [s] after it moved off
  };
  Course drive_off(const Drive & d)
  {
    Course course;
    std::vector<Place> plan;
    for (double x = -200.0; x <= 200.0; x += 1.0) plan.push_back({x, 0.0, 0.0, d.robot_speed});
    Place other{0.0, d.side, 0.0, 0.0};
    constexpr double dt = 0.1;
    constexpr double stands = 6.0;
    bool has_jumped = false;
    for (int i = 0; i < 260; ++i) {
      const double t = i * dt - stands;
      if (0.0 < t) {
        other.v = other.x < d.slows_at ? std::min(d.speed, other.v + d.speeds_up * dt)
                                       : std::max(d.then_speed, other.v - 1.5 * dt);
        const bool turns = d.straight <= other.x && 0.0 < std::abs(other.y);
        if (turns && course.comes_over < 0.0) course.comes_over = t;
        other.yaw = turns ? -std::copysign(std::atan(d.slope), d.side) : 0.0;
        other.x += other.v * std::cos(other.yaw) * dt;
        const double y = other.y + other.v * std::sin(other.yaw) * dt;
        other.y = y * d.side < 0.0 ? 0.0 : y;
      }
      const Place robot{-d.ahead - 1.25 - 2.25 + d.robot_speed * t, 0.0, 0.0, d.robot_speed};
      auto seen = other;
      if (!has_jumped && d.jumps_at <= other.x) {
        has_jumped = true;
        seen.x += 0.6;
      }
      if (const auto a = cycle(t + stands, robot, plan, seen, {4.5 + 0.01 * (i % 3), 1.9})) {
        course.asked.push_back({t, a->speed, a->deceleration});
      }
    }
    return course;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<PlannerData> data_;
  uint8_t id_{0};
  double start_{0.0};
};

std::string text(const std::vector<Asked> & asked)
{
  std::ostringstream s;
  for (const auto & a : asked) {
    s << a.t << " s: " << a.speed << " m/s with " << a.deceleration << "; ";
  }
  return s.str();
}
}  // namespace

// 23 December, 18:01:42: a car in the lane to the right, 93 m from where it had stood in the queue, straight on at 22 km/h.
// The robot braked from 20 to 2 km/h for it.
TEST_F(NeroKerbTest, whoDrivesOnInItsLaneIsNotPullingOut)
{
  const auto asked = replay("drives_on_in_its_lane.txt");
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// 23 December, 19:39:32: a car at the edge of the lane the robot leaves moves off and turns 15 degrees toward the robot.
TEST_F(NeroKerbTest, whoPullsOutFromTheEdgeIsBrakedFor)
{
  const auto asked = replay("pulls_out_from_the_edge.txt");
  ASSERT_FALSE(asked.empty());
  EXPECT_NEAR(asked.front().t, 22.1, 0.3) << text(asked);
  EXPECT_NEAR(asked.front().deceleration, 1.25, 0.26) << text(asked);
}

// A car pulls out right ahead of the robot, at once and steeply: the case the rule was made for (3 November).
TEST_F(NeroKerbTest, whoPullsOutAtOnceIsBrakedForEarly)
{
  const auto asked = drive_off({-2.6, 8.0, 3.0, 0.0, 0.35, 4.2}).asked;
  ASSERT_FALSE(asked.empty());
  EXPECT_LT(asked.front().t, 2.2) << text(asked);
  EXPECT_GE(asked.front().deceleration, 1.0) << text(asked);
}

// He creeps along the kerb, farther than a pull-out takes, ahead of a faster robot: he may still come over.
TEST_F(NeroKerbTest, whoCreepsAlongTheKerbMayStillComeOver)
{
  const auto asked = drive_off({-2.6, 55.0, 1.4, 1000.0, 0.35, 5.5}).asked;
  ASSERT_FALSE(asked.empty());
  EXPECT_LT(10.0, 1.4 * asked.front().t) << text(asked);  // [m] from his place
}

// He was in traffic, slows down again and creeps on ahead of the robot: he may come over like anybody at the kerb.
TEST_F(NeroKerbTest, whoSlowsDownAgainMayComeOver)
{
  const auto asked = drive_off({-2.6, 62.0, 5.5, 1000.0, 0.35, 5.5, 24.0, 1.4}).asked;
  ASSERT_FALSE(asked.empty());
  EXPECT_LT(5.0, asked.front().t);  // he is slow again by then, and he has not come over
}

// One place that is wrong by 0.6 m reads as 9 m/s.
TEST_F(NeroKerbTest, oneJumpOfTheBoxChangesNothing)
{
  Drive drive{-2.6, 30.0, 3.0, 25.0, 0.35, 5.5};
  const auto without = drive_off(drive);
  SetUp();
  drive.jumps_at = 12.0;
  const auto with = drive_off(drive);
  ASSERT_FALSE(without.asked.empty());
  ASSERT_FALSE(with.asked.empty());
  EXPECT_NEAR(with.asked.front().t, without.asked.front().t, 0.4) << text(with.asked);
}

// A car in traffic, 40 m from where it stood, swings into the robot's way 0.75 m ahead of its nose: braked for from its measured motion, before it is
// near (its box is 1 m from the robot's band 0.95 s after it began to come over).
TEST_F(NeroKerbTest, whoSwingsOverInTrafficIsBrakedFor)
{
  const auto course = drive_off({-3.3, 18.5, 5.0, 40.0, 0.2, 5.5});
  const auto & asked = course.asked;
  const auto first = std::find_if(
    asked.begin(), asked.end(), [&](const Asked & a) { return course.comes_over - 0.5 < a.t; });
  ASSERT_NE(first, asked.end()) << text(asked);
  EXPECT_LT(first->t, course.comes_over + 0.85) << "came over at " << course.comes_over;
}

// The same from the other side of the road: he comes toward the robot, 30 m from where he stood, and turns 12 degrees into its way.
// The prediction keeps him in his lane, as it does for the first second of such a turn.
TEST_F(NeroKerbTest, whoComesTowardTheRobotAndTurnsIntoItsWayIsBrakedFor)
{
  constexpr double lane = 2.8;  // [m] his, to the left
  constexpr double turns_at = 30.0;
  constexpr double robot_speed = 4.0;
  std::vector<Place> plan;
  for (double x = -200.0; x <= 200.0; x += 1.0) plan.push_back({x, 0.0, 0.0, robot_speed});
  Place other{0.0, lane, M_PI, 0.0};
  std::vector<Asked> asked;
  double turned = 0.0;
  double touches = 0.0;
  for (int i = 0; i < 200 && touches == 0.0; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = std::min(5.0, other.v + 0.15);
      const bool turns = other.x < -turns_at && 0.0 < other.y;
      if (turns && turned == 0.0) turned = t;
      other.yaw = turns ? M_PI + 12.0 * M_PI / 180.0 : M_PI;
      other.x += 0.1 * other.v * std::cos(other.yaw);
      other.y = std::max(0.0, other.y + 0.1 * other.v * std::sin(other.yaw));
    }
    // his front is 14 m ahead of the robot's nose when he turns in
    const Place robot{-turns_at - 2.25 - 14.0 - 1.25 + robot_speed * (t - 13.7), 0.0, 0.0, robot_speed};
    if (std::abs(other.y) < 1.36 && other.x - 2.25 < robot.x + 1.25) touches = t;
    if (const auto a = cycle(t, robot, plan, other, {4.5 + 0.01 * (i % 3), 1.9})) asked.push_back(*a);
  }
  ASSERT_NEAR(turned, 13.7, 0.2);
  ASSERT_LT(0.0, touches);
  ASSERT_FALSE(asked.empty());
  EXPECT_LT(turned, asked.front().t) << text(asked);  // nothing as long as he keeps his lane
  EXPECT_LT(asked.front().t, touches - 0.5) << text(asked);
}

// He wanders in his lane beside the robot, at half of what counts as coming over (99 % of the cars that keep their lane show less
// than 0.07 of their speed).
TEST_F(NeroKerbTest, whoWandersInHisLaneIsNotComingOver)
{
  std::vector<Asked> asked;
  std::vector<Place> plan;
  for (double x = -200.0; x <= 200.0; x += 1.0) plan.push_back({x, 0.0, 0.0, 6.0});
  Place other{0.0, -3.0, 0.0, 0.0};
  for (int i = 0; i < 180; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = std::min(6.0, other.v + 0.15);
      other.x += 0.1 * other.v;
      if (30.0 < other.x) other.y = std::min(-2.55, other.y + 0.1 * 0.05 * other.v);
    }
    const Place robot{other.x - 1.0, 0.0, 0.0, 6.0};
    const auto a = cycle(t, robot, plan, other, {4.5 + 0.01 * (i % 3), 1.9});
    if (a && 30.0 < other.x) asked.push_back(*a);
  }
  EXPECT_LT(50.0, other.x);
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// He speeds up hard at the kerb: 4 m/s after 1.3 s and 2.7 m, still at the edge. He may be pulling out like anybody who starts, until
// he is farther from his place than a pull-out takes (9.5 m, after 2.8 s).
TEST_F(NeroKerbTest, whoSpeedsUpHardAtTheKerbMayComeOver)
{
  Drive drive{-2.6, 8.0, 4.6, 1000.0, 0.35, 5.5};
  drive.speeds_up = 3.0;
  const auto asked = drive_off(drive).asked;
  EXPECT_TRUE(std::any_of(
    asked.begin(), asked.end(), [](const Asked & a) { return 2.4 < a.t && a.t < 2.8 && 1.0 <= a.deceleration; }))
    << text(asked);
}

// The robot stands, its way leads into the next lane, and a truck that stood comes along there: held until it is past.
TEST_F(NeroKerbTest, aSlowRobotThatMovesOverIsHeld)
{
  std::vector<Asked> asked;
  std::vector<Place> plan;
  for (double x = -40.0; x <= 60.0; x += 1.0) {
    const double u = std::clamp((x - 2.0) / 10.0, 0.0, 1.0);
    plan.push_back({x, -3.0 * u * u * (3.0 - 2.0 * u), std::atan(-3.0 * 6.0 * u * (1.0 - u) / 10.0), 2.0});
  }
  Place other{-45.0, -3.0, 0.0, 0.0};
  Place robot{0.0, 0.0, 0.0, 0.0};
  for (int i = 0; i < 260; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = std::min(4.3, other.v + 0.1);
      other.x += 0.1 * other.v;
    }
    if (-11.35 < other.x) {  // the robot begins to move over when his nose is 5 m behind its rear
      robot.v = std::min(2.0, robot.v + 0.05);
      robot.x += 0.1 * robot.v;
      const double u = std::clamp((robot.x - 2.0) / 10.0, 0.0, 1.0);
      robot.y = -3.0 * u * u * (3.0 - 2.0 * u);
    }
    if (const auto a = cycle(t, robot, plan, other, {12.0 + 0.01 * (i % 3), 2.2})) asked.push_back(*a);
  }
  ASSERT_FALSE(asked.empty());
  EXPECT_DOUBLE_EQ(asked.front().speed, 0.0) << text(asked);
}

// The robot rolls and its way leads into the next lane 2 m ahead. A truck that stood 30 m back comes past there at 20 km/h: it is
// beside the robot for a second before the robot's way is where it drives. What it did before it was beside counts too.
TEST_F(NeroKerbTest, whoComesFromBehindIsJudgedAtOnce)
{
  const auto way_y = [](const double x) { return 1.5 * (1.0 - std::cos(M_PI * std::clamp((x - 2.0) / 8.0, 0.0, 1.0))); };
  constexpr double length = 12.0;
  constexpr double comes_past = 14.0;  // [s] its front at the robot's rear
  std::vector<Asked> asked;
  Place other{0.0, 3.0, 0.0, 0.0};
  double s = 0.0;
  for (double t = 6.0, v = 0.0; t < comes_past; t += 0.1) s += 0.1 * (v = std::min(5.5, v + 0.15));
  other.x = -0.35 - 0.5 * length - s;
  Place robot{0.0, 0.0, 0.0, 0.7};
  for (int i = 0; i < 165; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = std::min(5.5, other.v + 0.15);
      other.x += 0.1 * other.v;
    }
    if (comes_past < t) {
      robot.v = std::min(3.0, robot.v + 0.05);
      robot.x += 0.1 * robot.v;
    }
    robot.y = way_y(robot.x);
    std::vector<Place> plan;
    for (double x = std::floor(robot.x) - 4.0; x <= robot.x + 50.0; x += 0.5) plan.push_back({x, way_y(x), 0.0, 3.0});
    if (const auto a = cycle(t, robot, plan, other, {length + 0.01 * (i % 3), 2.5})) asked.push_back(*a);
  }
  ASSERT_FALSE(asked.empty());
  EXPECT_LT(asked.front().t, comes_past + 0.8) << text(asked);
  EXPECT_DOUBLE_EQ(asked.front().speed, 0.0) << text(asked);
}

// He has passed the robot, brakes hard 5 m ahead of it in the next lane and turns in right before its nose (made for the simulator
// after 18:01:42, 24 December: two contacts in four drives while the rule waited until he was slower than 4 m/s).
TEST_F(NeroKerbTest, whoBrakesHardBesideTheRobotDoesNotJustDriveOn)
{
  std::vector<Asked> asked;
  std::vector<Place> plan;
  for (double x = -200.0; x <= 300.0; x += 1.0) plan.push_back({x, 0.0, 0.0, 5.5});
  Place other{0.0, -3.2, 0.0, 0.0};
  constexpr double robot_speed = 5.5;
  // his rear is 5 m ahead of the robot's nose 60 m from his place, after 6 s of standing and 11.4 s of driving
  const double meets = 17.4;
  double brakes = 0.0;
  for (int i = 0; i < 195; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      if (60.0 <= other.x && brakes == 0.0) brakes = t;
      other.v = brakes == 0.0 ? std::min(6.5, other.v + 0.15) : std::max(2.0, other.v - 0.2);
      other.x += 0.1 * other.v;
    }
    const Place robot{60.0 - 2.25 - 5.0 - 1.25 + robot_speed * (t - meets), 0.0, 0.0, robot_speed};
    if (const auto a = cycle(t, robot, plan, other, {4.5 + 0.01 * (i % 3), 1.9})) asked.push_back(*a);
  }
  ASSERT_NEAR(brakes, meets, 0.2);
  const auto first = std::find_if(asked.begin(), asked.end(), [&](const Asked & a) { return brakes < a.t; });
  ASSERT_NE(first, asked.end()) << text(asked);
  EXPECT_LT(first->t, brakes + 0.9) << text(asked);
}

// He has passed the robot and slows down gently in his lane, from 6.5 to 5.5 m/s: he will still be in traffic when a brake of the robot
// has built up. Looked at twice as far ahead he would count as somebody at the kerb.
TEST_F(NeroKerbTest, whoSlowsGentlyInHisLaneIsStillInTraffic)
{
  std::vector<Asked> asked;
  std::vector<Place> plan;
  for (double x = -200.0; x <= 300.0; x += 1.0) plan.push_back({x, 0.0, 0.0, 5.5});
  Place other{0.0, -3.2, 0.0, 0.0};
  constexpr double robot_speed = 5.5;
  const double meets = 17.4;  // [s] his rear is 5 m ahead of the robot's nose, 60 m from his place
  for (int i = 0; i < 240; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = other.x < 60.0 ? std::min(6.5, other.v + 0.15) : std::max(5.5, other.v - 0.05);
      other.x += 0.1 * other.v;
    }
    const Place robot{60.0 - 2.25 - 5.0 - 1.25 + robot_speed * (t - meets), 0.0, 0.0, robot_speed};
    if (const auto a = cycle(t, robot, plan, other, {4.5 + 0.01 * (i % 3), 1.9})) asked.push_back(*a);
  }
  const auto first = std::find_if(asked.begin(), asked.end(), [&](const Asked & a) { return meets < a.t; });
  EXPECT_EQ(first, asked.end()) << text(asked);
}

// The tracker turns the sign of his speed for one cycle while he drives on steadily: that is no braking.
TEST_F(NeroKerbTest, aTurnedSignOfTheSpeedIsNoBraking)
{
  std::vector<Asked> asked;
  std::vector<Place> plan;
  for (double x = -200.0; x <= 300.0; x += 1.0) plan.push_back({x, 0.0, 0.0, 5.5});
  Place other{0.0, -3.2, 0.0, 0.0};
  constexpr double robot_speed = 5.5;
  const double meets = 17.4;
  for (int i = 0; i < 220; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = std::min(6.5, other.v + 0.15);
      other.x += 0.1 * other.v;
    }
    const Place robot{60.0 - 2.25 - 5.0 - 1.25 + robot_speed * (t - meets), 0.0, 0.0, robot_speed};
    auto seen = other;
    if (i == 180) seen.v = -other.v;
    if (const auto a = cycle(t, robot, plan, seen, {4.5 + 0.01 * (i % 3), 1.9})) asked.push_back(*a);
  }
  const auto first = std::find_if(asked.begin(), asked.end(), [&](const Asked & a) { return meets < a.t; });
  EXPECT_EQ(first, asked.end()) << text(asked);
}

// He stood 17 m to the side, crosses the robot's way at 6 m/s and is across long before the robot is there.
TEST_F(NeroKerbTest, whoCrossesIsNotHeldOnTheRobotsWay)
{
  std::vector<Asked> asked;
  std::vector<Place> plan;
  for (double x = -200.0; x <= 200.0; x += 1.0) plan.push_back({x, 0.0, 0.0, 5.5});
  Place other{0.0, 17.0, -M_PI_2, 0.0};
  double robot_x = -200.0;
  for (int i = 0; i < 160; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = std::min(6.0, other.v + 0.2);
      other.y -= 0.1 * other.v;
    }
    // the robot's nose is 16 m short of his way when he reaches the middle of its lane (4.4 s after he moved off)
    robot_x = -16.0 - 1.25 - 0.95 + 5.5 * (t - 10.4);
    std::vector<Place> way;
    for (double ahead = 0.0; ahead <= 40.0; ahead += 1.0) way.push_back({other.x, other.y - ahead});
    if (const auto a = cycle(t, {robot_x, 0.0, 0.0, 5.5}, plan, other, {4.5 + 0.01 * (i % 3), 1.9}, way)) {
      asked.push_back(*a);
    }
  }
  EXPECT_LT(other.y, -20.0);
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// One stood at the kerb and his track is lost. Another car that drives past his place is not the one who stood there.
TEST_F(NeroKerbTest, whoDrivesPastAPlaceDidNotStandThere)
{
  std::vector<Asked> asked;
  std::vector<Place> plan;
  for (double x = -200.0; x <= 200.0; x += 1.0) plan.push_back({x, 0.0, 0.0, 5.5});
  const Box box{4.5, 1.9};
  const auto robot_at = [](const double t) { return Place{-30.0 + 5.5 * (t - 7.0), 0.0, 0.0, 5.5}; };
  for (double t = 0.0; t < 6.0; t += 0.1) cycle(t, robot_at(t), plan, {0.0, -2.9, 0.0, 0.0}, box);
  id_ = static_cast<uint8_t>(id_ + 100);  // somebody else, 9 m behind that place at 3.8 m/s
  for (int i = 0; i < 100; ++i) {
    const double t = 6.1 + 0.1 * i;
    const Place other{-9.0 + 3.8 * (t - 6.1), -2.9, 0.0, 3.8};
    if (const auto a = cycle(t, robot_at(t), plan, other, {4.5 + 0.01 * (i % 3), 1.9})) asked.push_back(*a);
  }
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// Two lanes through a bend of 25 m radius. The car in the inner one stood before the bend, now it has turned with the road.
TEST_F(NeroKerbTest, whoTurnsWithTheRoadIsNotPullingOut)
{
  constexpr double radius = 25.0;
  constexpr double beside = 2.9;  // [m] to the left
  const auto on_way = [](const double s, const double left, const double v) {
    const double turned = std::clamp(s / radius, 0.0, M_PI);
    const double before = std::min(s, 0.0);
    const double after = std::max(s - M_PI * radius, 0.0);
    return Place{
      (radius - left) * std::sin(turned) + before - after, radius - (radius - left) * std::cos(turned), turned, v};
  };
  std::vector<Place> plan;
  for (double s = -80.0; s <= 120.0; s += 1.0) plan.push_back(on_way(s, 0.0, 5.0));
  std::vector<Asked> asked;
  double s = -12.0;
  double v = 0.0;
  for (int i = 0; i < 220; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      v = std::min(5.0, v + 0.1);
      s += 0.1 * v * radius / (0.0 < s && s < M_PI * radius ? radius - beside : radius);
    }
    // the robot comes up behind and drives beside him from there on
    const double robot = std::min(-12.0 + 5.0 * (t - 8.0), s - 4.0);
    std::vector<Place> way;
    for (double ahead = 0.0; ahead <= 40.0; ahead += 1.0) way.push_back(on_way(s + ahead, beside, v));
    const auto a =
      cycle(t, on_way(robot, 0.0, 5.0), plan, on_way(s, beside, v), {4.5 + 0.01 * (i % 3), 1.9}, way);
    if (a && 40.0 < s) asked.push_back(*a);
  }
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// A car beyond the robot's goal pulls out there.
TEST_F(NeroKerbTest, whoPullsOutBeyondTheGoalIsNoReasonToBrake)
{
  std::vector<Asked> asked;
  std::vector<Place> plan;
  for (double x = -5.0; x <= 60.0; x += 1.0) plan.push_back({x, 0.0, 0.0, x < 55.0 ? 5.0 : 0.0});
  Place other{75.0, -2.6, 0.0, 0.0};
  for (int i = 0; i < 90; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = std::min(3.0, other.v + 0.1);
      other.yaw = other.y < 0.0 ? std::atan(0.35) : 0.0;
      other.x += 0.1 * other.v * std::cos(other.yaw);
      other.y = std::min(0.0, other.y + 0.1 * other.v * std::sin(other.yaw));
    }
    const Place robot{std::min(40.0, 5.0 * t), 0.0, 0.0, 5.0};
    if (const auto a = cycle(t, robot, plan, other, {4.5 + 0.01 * (i % 3), 1.9})) asked.push_back(*a);
  }
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// A place behind the first point of the plan has its distance across the plan. A car that faces the other way backs up straight
// beside the robot (only its measured motion counts); 1 s ago it was behind the plan's start: it does not move sideways.
TEST_F(NeroKerbTest, whoComesFromBehindThePlanDoesNotMoveSideways)
{
  std::vector<Asked> asked;
  Place other{0.0, -3.0, M_PI, 0.0};
  for (int i = 0; i < 120; ++i) {
    const double t = 0.1 * i;
    if (6.0 < t) {
      other.v = std::max(-2.5, other.v - 0.1);
      other.x -= 0.1 * other.v;
    }
    const Place robot{-1.0 + 2.0 * (t - 6.0), 0.0, 0.0, 2.0};
    std::vector<Place> plan;
    for (double x = -1.0; x <= 60.0; x += 1.0) {
      plan.push_back({robot.x + x, 0.0, 0.0, 2.0});
    }
    if (const auto a = cycle(t, robot, plan, other, {4.5 + 0.01 * (i % 3), 1.9})) {
      asked.push_back(*a);
    }
  }
  EXPECT_TRUE(asked.empty()) << text(asked);
}
}  // namespace autoware::motion_velocity_planner
