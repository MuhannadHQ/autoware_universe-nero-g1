// A vehicle beside the robot that comes into its way (DESIGN-cutin.md): whom the rule yields to on the car's own recordings of
// 23 December and on made ones. The recordings: "E t x y yaw v" the robot, "P t x y x y ..." its plan, "O t x y yaw l w v" the vehicle,
// "L half_width x y x y ..." the middle of its lane.

#include "../src/cut_in.hpp"

#include <autoware/motion_velocity_planner_common/polygon_utils.hpp>
#include <autoware/motion_velocity_planner_common/utils.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/geometry/Lanelet.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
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
  double speed;  // [m/s] of the slow stretch or the limit
};

constexpr double lane = 2.7;         // [m] between the middles: 1.37 m from his side to the robot's way
constexpr double robot_speed = 5.5;  // [m/s]
constexpr double degrees = M_PI / 180.0;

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

  // lanes along `middle` and one beside it on each side; without it the test has no map
  void lay_lanes(const std::vector<Place> & middle, const double half_width)
  {
    auto map = std::make_shared<lanelet::LaneletMap>();
    lanelet::Id id = 1;
    std::vector<lanelet::LineString3d> lines;
    for (const double side : {3.0, 1.0, -1.0, -3.0}) {
      lanelet::Points3d points;
      for (size_t i = 0; i < middle.size(); ++i) {
        const auto & a = middle.at(std::min(i, middle.size() - 2));
        const auto & b = middle.at(std::min(i, middle.size() - 2) + 1);
        const double yaw = std::atan2(b.y - a.y, b.x - a.x);
        points.emplace_back(
          id++, middle.at(i).x - side * half_width * std::sin(yaw), middle.at(i).y + side * half_width * std::cos(yaw), 0.0);
      }
      lanelet::LineString3d line(id++, points);
      line.attributes()["type"] = "line_thin";
      line.attributes()["subtype"] = "dashed";
      lines.push_back(line);
    }
    for (size_t i = 0; i + 1 < lines.size(); ++i) {
      lanelet::Lanelet lane(id++, lines.at(i), lines.at(i + 1));
      for (const auto & [key, value] : std::vector<std::pair<std::string, std::string>>{
             {"type", "lanelet"}, {"subtype", "road"}, {"location", "urban"}, {"one_way", "yes"}, {"participant:vehicle", "yes"}}) {
        lane.attributes()[key] = value;
      }
      map->add(lane);
    }
    autoware_map_msgs::msg::LaneletMapBin msg;
    lanelet::utils::conversion::toBinMsg(map, &msg);
    data_->route_handler = std::make_shared<autoware::route_handler::RouteHandler>(msg);
  }

  // the robot's lane and the ones beside it, along x
  void lay_straight_lanes()
  {
    std::vector<Place> middle;
    for (double x = -100.0; x <= 300.0; x += 5.0) middle.push_back({x, 0.0});
    lay_lanes(middle, 0.5 * lane);
  }

  std::optional<Asked> cycle(
    const double t, const Place & robot, const std::vector<Place> & plan, const Place & other, const Box & box,
    const std::optional<Place> & second = std::nullopt)
  {
    std::vector<TrajectoryPoint> points;
    for (const auto & p : plan) {
      TrajectoryPoint q;
      q.pose.position.x = p.x;
      q.pose.position.y = p.y;
      q.longitudinal_velocity_mps = static_cast<float>(robot_speed);
      points.push_back(q);
    }
    // The direction over 1 m to both sides: the recordings are rounded to 1 cm, a degree between neighbours; in the message it is smooth.
    for (size_t i = 0; i < points.size(); ++i) {
      const auto & here = points.at(i).pose.position;
      size_t a = i;
      size_t b = i;
      while (0 < a && autoware_utils::calc_distance2d(points.at(a).pose.position, here) < 1.0) --a;
      while (b + 1 < points.size() && autoware_utils::calc_distance2d(points.at(b).pose.position, here) < 1.0) ++b;
      const auto & from = points.at(a).pose.position;
      const auto & to = points.at(b).pose.position;
      points.at(i).pose.orientation = autoware_utils::create_quaternion_from_yaw(std::atan2(to.y - from.y, to.x - from.x));
    }
    auto & ego = data_->current_odometry;
    ego.pose.pose.position.x = robot.x;
    ego.pose.pose.position.y = robot.y;
    ego.pose.pose.orientation = autoware_utils::create_quaternion_from_yaw(robot.yaw);
    ego.twist.twist.linear.x = robot.v;
    data_->objects = {seen_as(other, box, 0xab)};
    if (second) data_->objects.push_back(seen_as(*second, box, 0xcd));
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
    return Asked{
      t, yields.front().deceleration, yields.front().room_then, result.velocity_limit.has_value(),  result.velocity_limit ? result.velocity_limit->max_velocity : result.slowdown_intervals.front().velocity};
  }

  static std::shared_ptr<PlannerData::Object> seen_as(const Place & other, const Box & box, const uint8_t id)
  {
    autoware_perception_msgs::msg::PredictedObject o;
    o.object_id.uuid[0] = id;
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
    return std::make_shared<PlannerData::Object>(o);
  }

  std::vector<Asked> replay(const std::string & name)
  {
    std::ifstream file(std::string(TEST_DATA_DIR) + "/" + name);
    EXPECT_TRUE(file.good()) << name;
    std::vector<Asked> asked;
    std::vector<Place> plan;
    Place robot;
    for (std::string line; std::getline(file, line);) {
      std::istringstream s(line);
      char kind = 0;
      double t = 0.0;
      s >> kind >> t;
      if (kind == 'L') {
        std::vector<Place> middle;
        for (Place p; s >> p.x >> p.y;) middle.push_back(p);
        lay_lanes(middle, t);
      } else if (kind == 'P') {
        plan.clear();
        for (Place p; s >> p.x >> p.y;) plan.push_back(p);
      } else if (kind == 'E') {
        s >> robot.x >> robot.y >> robot.yaw >> robot.v;
      } else if (kind == 'O' && !plan.empty()) {
        Place other;
        Box box;
        s >> other.x >> other.y >> other.yaw >> box.l >> box.w >> other.v;
        if (const auto a = cycle(t, robot, plan, other, box)) asked.push_back(*a);
      }
    }
    return asked;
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

  // from the left, 60 degrees across, 8 m ahead, at 5 m/s
  std::vector<Asked> turns_in_ahead()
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
}  // namespace

double speed_taken(const std::vector<Asked> & asked)
{
  double sum = 0.0;  // [m/s], cycles of 0.1 s
  for (const auto & a : asked) sum += 0.1 * a.deceleration;
  return sum;
}

// 23 December, 19:21:25: he has come 1.1 m over from the edge and drives beside the robot now. Ten seconds later the next one, in his
// lane all the time, his box 2 to 3 degrees toward the robot for half a second. The rule eases off for both. Two milder forms lost
// drivers who really cut in (DESIGN-cutin.md), so it stays; whoever changes it sees here what that does to these two.
TEST_F(CutInTest, theRecordedMomentsOf1921)
{
  const auto first = replay("drives_beside_the_robot_1.txt");
  EXPECT_NEAR(speed_taken(first), 1.5, 0.05) << text(first);
  SetUp();
  const auto second = replay("drives_beside_the_robot_2.txt");
  EXPECT_NEAR(speed_taken(second), 1.9, 0.05) << text(second);
}

// 0 is what somebody sets who wants the rule out of the way.
TEST_F(CutInTest, noDecelerationMeansOff)
{
  lay_straight_lanes();
  auto off = on_the_car();
  off.max_deceleration = 0.0;
  off.turning_in.max_deceleration = 0.0;
  use(off);
  EXPECT_TRUE(beside(1.0, 6.2, lane, 8.0 * degrees, 0.0).empty());
  EXPECT_TRUE(turns_in_ahead().empty());
}

// Faster than the robot and still behind it: his heading alone is no reason, his places across his lane are.
TEST_F(CutInTest, whoComesFromBehindCountsByHisPlaces)
{
  lay_straight_lanes();
  for (const double side : {lane, -lane}) {
    SetUp();
    lay_straight_lanes();
    const auto over = beside(-3.0, 7.5, side, 5.0 * degrees, 0.0, 2.4);
    ASSERT_FALSE(over.empty()) << side;
    EXPECT_LT(over.front().t, 2.0) << text(over);
  }
  SetUp();
  lay_straight_lanes();
  const auto stays = beside(-5.0, 7.5, lane, 0.0, 5.0 * degrees, 0.95);  // until his front is level with the axle
  EXPECT_TRUE(stays.empty()) << text(stays);
}

// One bad row of the tracker is nobody who comes over.
TEST_F(CutInTest, aSingleCycleIsNoReason)
{
  std::vector<Place> plan;
  for (double x = -20.0; x <= 120.0; x += 1.0) plan.push_back({x, 0.0});
  for (int i = 0; i < 20; ++i) {
    const double t = 0.1 * i;
    const Place other{1.0 + 6.2 * t, lane, i == 10 ? -8.0 * degrees : 0.0, 6.2};
    EXPECT_FALSE(cycle(t, {robot_speed * t, 0.0, 0.0, robot_speed}, plan, other, {})) << t;
  }
}

// His box points now 1.6, now 0.6 degrees toward the robot (1.0 and 1.2 m foreseen): the yield does not flicker.
TEST_F(CutInTest, aYieldLastsWhileTheBoxTrembles)
{
  std::vector<Place> plan;
  for (double x = -20.0; x <= 120.0; x += 1.0) plan.push_back({x, 0.0});
  std::vector<double> answered;
  for (int i = 0; i < 16; ++i) {
    const double t = 0.1 * i;
    const Place other{3.0 + 5.0 * t, lane, (i < 4 || i % 2 == 0 ? -1.6 : -0.6) * degrees, 5.0};
    if (cycle(t, {robot_speed * t, 0.0, 0.0, robot_speed}, plan, other, {})) answered.push_back(t);
  }
  ASSERT_LT(2u, answered.size());
  EXPECT_NEAR(answered.back(), 1.5, 0.01);
  EXPECT_NEAR(answered.back() - answered.front(), 0.1 * static_cast<double>(answered.size() - 1), 0.01);
}

// 1.2 m is wanted: who would end 1.07 m beside is answered, who ends 1.27 m beside is not.
TEST_F(CutInTest, theRoomItKeeps)
{
  EXPECT_FALSE(beside(3.0, 5.0, lane, 0.0, 1.2 * degrees, 0.35).empty());
  SetUp();
  EXPECT_TRUE(beside(3.0, 5.0, lane + 0.2, 0.0, 1.2 * degrees, 0.35).empty());
}

// The smallest brake that does it, not the firmest one.
TEST_F(CutInTest, theBrakeIsNoHarderThanItHelps)
{
  const auto asked = beside(1.0, 6.0, lane, 0.0, 1.6 * degrees, 0.35);
  ASSERT_FALSE(asked.empty());
  EXPECT_LE(asked.front().deceleration, 0.75) << text(asked);
}

// Two at once, the firm one named first: the milder one does not take its brake away.
TEST_F(CutInTest, theFirmerOfTwoBrakesCounts)
{
  std::vector<Place> plan;
  for (double x = -20.0; x <= 120.0; x += 1.0) plan.push_back({x, 0.0});
  double alone = robot_speed;
  double both = robot_speed;
  for (const bool is_second : {false, true}) {
    SetUp();
    lay_straight_lanes();
    for (int i = 0; i < 4; ++i) {
      const double t = 0.1 * i;
      const Place firm{1.0 + 6.2 * t, lane - 0.86 * t, -8.0 * degrees, 6.2};
      const Place mild{1.0 + 6.2 * t, -lane, 3.0 * degrees, 6.2};
      const auto a = cycle(
        t, {robot_speed * t, 0.0, 0.0, robot_speed}, plan, firm, {}, is_second ? std::optional<Place>(mild) : std::nullopt);
      if (a) (is_second ? both : alone) = a->speed;
    }
  }
  EXPECT_LT(alone, robot_speed - 1.0);
  EXPECT_LE(both, alone + 1e-3);
}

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

// A slower one keeps his line 1.0 m beside the robot's way, and the robot catches up with him: he does not come over.
TEST_F(CutInTest, whomTheRobotPassesIsNotACutIn)
{
  const auto asked = beside(6.0, 4.0, 2.33, 0.0, 0.0, 4.0);
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// He drives ahead of the robot in its way: that is cruise's.
TEST_F(CutInTest, whoIsAheadInTheWayIsNotACutIn)
{
  const auto asked = beside(8.0, 4.0, 0.9, 0.0, 6.0 * degrees, 1.5);
  EXPECT_TRUE(asked.empty()) << text(asked);
}

// He turns in from the side ahead of the nose and does not give way: a velocity limit.
TEST_F(CutInTest, whoTurnsInAndCannotStopAnyMoreIsBrakedFor)
{
  const auto asked = turns_in_ahead();
  ASSERT_FALSE(asked.empty());
  EXPECT_TRUE(asked.front().is_limit);
  EXPECT_LE(asked.front().speed, robot_speed - 1.0) << text(asked);
}
}  // namespace autoware::motion_velocity_planner
