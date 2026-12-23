// Which modules live and whose path is driven, cycle by cycle (lcdev DESIGN-3.md, "A change that waits and leans runs last"):
// the slot of the lane changes with stand-ins for static avoidance and the left lane change. Each module moves the path
// sideways by its own amount, so the path shows who ran on whose output.

#include "autoware/behavior_path_planner/planner_manager.hpp"

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>

#include <gtest/gtest.h>

#include <any>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
namespace
{
struct Script
{
  bool is_wanted{false};
  bool has_go{false};
  bool gives_back{false};    // not wanted any more, but it still brings the robot back from its lean
  bool fails{false};
  bool locks_launches{false};  // nobody new beside it, as static avoidance asks for while it holds a shift
  double side_waiting{0.0};  // [m] how far it moves the path while it waits
  double side_going{0.0};    // [m] ... and when it is approved
  int instances{0};          // how many have been made
  int running{0};            // the number of the one that ran last
  int ended{0};
  int runs{0};
};

class StandIn : public SceneModuleInterface
{
public:
  StandIn(const std::string & name, rclcpp::Node & node, std::shared_ptr<Script> script)
  : SceneModuleInterface(name, node, {}, {}, nullptr),
    script_(std::move(script)),
    number_(++script_->instances)
  {
  }
  void updateModuleParams(const std::any &) override {}
  void acceptVisitor(const std::shared_ptr<SceneModuleVisitor> &) const override {}
  bool isExecutionRequested() const override { return script_->is_wanted; }
  bool isExecutionReady() const override { return true; }
  BehaviorModuleOutput run() override
  {
    script_->running = number_;
    ++script_->runs;
    // whoever waits behind a shift that is held may not go
    const bool goes = script_->has_go && !(isWaitingApproval() && isOutputPathLocked());
    goes ? clearWaitingApproval() : waitApproval();
    script_->locks_launches ? lockNewModuleLaunch() : unlockNewModuleLaunch();
    auto output = getPreviousModuleOutput();
    for (auto & point : output.path.points) {
      point.point.pose.position.y += goes ? script_->side_going : script_->side_waiting;
    }
    return output;
  }

private:
  bool canTransitSuccessState() override { return !script_->is_wanted && !script_->gives_back; }
  bool canTransitFailureState() override { return script_->fails; }
  CandidateOutput planCandidate() const override { return {}; }
  BehaviorModuleOutput plan() override { return getPreviousModuleOutput(); }
  void processOnExit() override { ++script_->ended; }

  std::shared_ptr<Script> script_;
  int number_;
};

class StandInManager : public SceneModuleManagerInterface
{
public:
  StandInManager(
    const std::string & name, rclcpp::Node & node, std::shared_ptr<Script> script,
    const bool may_drive_beside, const bool may_propose_beside)
  : SceneModuleManagerInterface(name),
    stand_in_node_(node),
    script_(std::move(script)),
    may_drive_beside_(may_drive_beside),
    may_propose_beside_(may_propose_beside)
  {
  }
  void init(rclcpp::Node *) override {}
  void updateModuleParams(const std::vector<rclcpp::Parameter> &) override {}
  bool isSimultaneousExecutableAsApprovedModule() const override { return may_drive_beside_; }
  bool isSimultaneousExecutableAsCandidateModule() const override { return may_propose_beside_; }
  std::unique_ptr<SceneModuleInterface> createNewSceneModuleInstance() override
  {
    return std::make_unique<StandIn>(name(), stand_in_node_, script_);
  }

private:
  rclcpp::Node & stand_in_node_;
  std::shared_ptr<Script> script_;
  bool may_drive_beside_;
  bool may_propose_beside_;
};

class SubPlannerManagerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_sub_planner_manager");
    avoidance_->side_going = -1.0;
    change_->side_waiting = 0.9;  // the lean
    change_->side_going = 3.5;
    slot_ = std::make_unique<SubPlannerManager>(
      std::make_shared<std::optional<lanelet::ConstLanelet>>(), processing_time_, debug_info_);
    // the order of slot2 on the car, who may drive beside whom there, and who may propose beside whom
    add("side_shift", side_shift_, false, false);
    add("avoidance_by_lane_change", avoidance_by_change_, false, false);
    add("static_obstacle_avoidance", avoidance_, true, false);
    add("lane_change_left", change_, true, true);
    add("lane_change_right", other_change_, true, true);
    add("external_request_lane_change_left", external_, false, true);
    data_->self_odometry = std::make_shared<nav_msgs::msg::Odometry>();
  }

  void add(
    const std::string & name, const std::shared_ptr<Script> & script, const bool may_drive_beside,
    const bool may_propose_beside)
  {
    processing_time_[name] = 0.0;
    slot_->addSceneModuleManager(
      std::make_shared<StandInManager>(name, *node_, script, may_drive_beside, may_propose_beside));
  }

  /// 40 m straight on from the robot
  static SlotOutput the_way()
  {
    SlotOutput before;
    before.valid_output.path.points.resize(41);
    for (size_t i = 0; i < 41; ++i) {
      before.valid_output.path.points.at(i).point.pose.position.x = static_cast<double>(i);
    }
    return before;
  }

  /// how far the slot's path lies beside the way without any module [m]
  double cycle()
  {
    const auto output = slot_->propagateFull(data_, the_way());
    return output.valid_output.path.points.front().point.pose.position.y;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<PlannerData> data_{std::make_shared<PlannerData>()};
  std::shared_ptr<Script> avoidance_{std::make_shared<Script>()};
  std::shared_ptr<Script> change_{std::make_shared<Script>()};
  std::shared_ptr<Script> other_change_{std::make_shared<Script>()};
  std::shared_ptr<Script> side_shift_{std::make_shared<Script>()};
  std::shared_ptr<Script> avoidance_by_change_{std::make_shared<Script>()};
  std::shared_ptr<Script> external_{std::make_shared<Script>()};
  std::unordered_map<std::string, double> processing_time_;
  ModuleUpdateInfo debug_info_;
  std::unique_ptr<SubPlannerManager> slot_;
};
}  // namespace

// 23 December, 21:13:34 to :40: six new attempts in 6 s, and the plan jumped by the lean of 1 m.
TEST_F(SubPlannerManagerTest, theLeanStaysWhateverTheAvoidanceDoes)
{
  change_->is_wanted = true;
  EXPECT_DOUBLE_EQ(cycle(), 0.9);
  const int first = change_->running;

  avoidance_->is_wanted = true;
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(cycle(), 0.9) << "the avoidance asks, cycle " << i;
    EXPECT_EQ(change_->running, first);
  }
  avoidance_->has_go = true;
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(cycle(), -1.0 + 0.9) << "the avoidance is approved, cycle " << i;
    EXPECT_EQ(change_->running, first);
  }
  avoidance_->has_go = false;
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(cycle(), 0.9) << "the avoidance is taken back, cycle " << i;
    EXPECT_EQ(change_->running, first);
  }
  avoidance_->is_wanted = false;
  for (int i = 0; i < 2; ++i) {
    EXPECT_DOUBLE_EQ(cycle(), 0.9) << "the avoidance ends, cycle " << i;
    EXPECT_EQ(change_->running, first);
  }
  EXPECT_EQ(change_->ended, 0);
}

// Static avoidance lets nobody new begin from the moment it registers a shift. Who waits already is not new.
TEST_F(SubPlannerManagerTest, theLeanStaysAlsoBesideAnAvoidanceThatHoldsAShift)
{
  change_->is_wanted = true;
  cycle();
  const int first = change_->running;
  avoidance_->is_wanted = true;
  avoidance_->locks_launches = true;
  avoidance_->side_waiting = -1.0;
  for (const bool has_go : {false, true, false}) {
    avoidance_->has_go = has_go;
    for (int i = 0; i < 3; ++i) {
      EXPECT_DOUBLE_EQ(cycle(), -1.0 + 0.9) << "approved " << has_go << ", cycle " << i;
      EXPECT_EQ(change_->running, first);
    }
  }
  EXPECT_EQ(change_->ended, 0);
}

// Its go would delete the shift, and its way back would lead over the middle of the lane. The avoidance gives its launch lock
// back while avoidance_by_lane_change asks (NERO_SOA_ABLC_HANDOFF), and keeps the shift.
TEST_F(SubPlannerManagerTest, noGoWhileAWaitingAvoidanceHoldsAShift)
{
  change_->is_wanted = true;
  avoidance_->is_wanted = true;
  avoidance_->side_waiting = -1.0;
  cycle();
  cycle();
  const int first = change_->running;
  change_->has_go = true;
  for (const bool locks : {true, false, true}) {
    avoidance_->locks_launches = locks;
    for (int i = 0; i < 2; ++i) EXPECT_DOUBLE_EQ(cycle(), -1.0 + 0.9) << "lock " << locks << i;
  }
  EXPECT_EQ(change_->running, first);
  EXPECT_EQ(avoidance_->ended, 0);
  avoidance_->has_go = true;  // it settles: the change goes from the shifted way
  EXPECT_DOUBLE_EQ(cycle(), -1.0 + 3.5);
  EXPECT_DOUBLE_EQ(cycle(), -1.0 + 3.5);
  EXPECT_EQ(change_->running, first);
}

// What an avoidance planned in the cycle in which it ends is nobody's path any more.
TEST_F(SubPlannerManagerTest, theChangeDoesNotRunOnAnAvoidanceThatHasEnded)
{
  change_->is_wanted = true;
  avoidance_->is_wanted = true;
  avoidance_->side_waiting = -1.0;
  cycle();
  EXPECT_DOUBLE_EQ(cycle(), -1.0 + 0.9);
  avoidance_->is_wanted = false;
  EXPECT_DOUBLE_EQ(cycle(), 0.9);
}

TEST_F(SubPlannerManagerTest, theLeanStaysWhenTheApprovedAvoidanceFails)
{
  change_->is_wanted = true;
  avoidance_->is_wanted = true;
  avoidance_->has_go = true;
  for (int i = 0; i < 2; ++i) cycle();
  const int first = change_->running;
  avoidance_->fails = avoidance_->gives_back = true;  // in the middle of its way
  avoidance_->is_wanted = false;                      // and it does not ask again at once
  EXPECT_DOUBLE_EQ(cycle(), 0.9);
  EXPECT_EQ(change_->running, first);
  EXPECT_EQ(change_->ended, 0);
}

// These are changes of their own: whoever stands before the lane change in the slot takes its place while he only asks, and
// whoever allows nobody beside him ends it when he goes.
TEST_F(SubPlannerManagerTest, theOthersTakeThePlaceOfTheWaitingChange)
{
  for (const auto & other : {side_shift_, avoidance_by_change_}) {
    change_->is_wanted = true;
    for (int i = 0; i < 2; ++i) EXPECT_DOUBLE_EQ(cycle(), 0.9);
    const int ended = change_->ended;
    other->is_wanted = true;
    other->side_waiting = 0.2;
    EXPECT_DOUBLE_EQ(cycle(), 0.2);
    EXPECT_EQ(change_->ended, ended + 1);
    other->is_wanted = false;
    for (int i = 0; i < 2; ++i) cycle();
  }
  const int ended = change_->ended;
  external_->is_wanted = external_->has_go = true;
  external_->side_going = 3.5;
  for (int i = 0; i < 2; ++i) EXPECT_DOUBLE_EQ(cycle(), 3.5);
  EXPECT_EQ(change_->ended, ended + 1);
}

// The start planner sits in the slot before. When it waits again and holds the plan alone, nothing that was planned behind it is
// driven; when it lets others propose, the lean goes on.
TEST_F(SubPlannerManagerTest, theSlotBeforeDecidesWhetherTheChangeGoesOn)
{
  for (const bool holds_the_plan_alone : {false, true}) {
    change_->is_wanted = true;
    for (int i = 0; i < 2; ++i) EXPECT_DOUBLE_EQ(cycle(), 0.9);
    const int ended = change_->ended;
    const int first = change_->running;
    auto before = the_way();
    before.is_upstream_waiting_approved = true;
    before.is_upstream_candidate_exclusive = holds_the_plan_alone;
    const auto output = slot_->propagateWithWaitingApproved(data_, before);
    EXPECT_DOUBLE_EQ(
      output.valid_output.path.points.front().point.pose.position.y, holds_the_plan_alone ? 0.0 : 0.9);
    EXPECT_EQ(change_->ended, ended + (holds_the_plan_alone ? 1 : 0));
    EXPECT_EQ(change_->running, first);
  }
}

// The right change gives its lean back while the left one waits, and the left one goes.
TEST_F(SubPlannerManagerTest, anApprovedChangeEndsTheOneToTheOtherSide)
{
  other_change_->side_waiting = -0.5;
  other_change_->is_wanted = true;
  cycle();
  change_->is_wanted = true;
  cycle();
  other_change_->is_wanted = false;
  other_change_->gives_back = true;
  change_->has_go = true;
  for (int i = 0; i < 2; ++i) EXPECT_DOUBLE_EQ(cycle(), 3.5) << i;
  EXPECT_GE(other_change_->ended, 1);
}

// It never searches a path twice in a cycle.
TEST_F(SubPlannerManagerTest, aWaitingChangeRunsOncePerCycle)
{
  change_->is_wanted = true;
  avoidance_->is_wanted = true;
  for (const bool has_go : {false, true, false}) {
    avoidance_->has_go = has_go;
    for (int i = 0; i < 2; ++i) {
      const int before = change_->runs;
      cycle();
      EXPECT_EQ(change_->runs, before + 1) << has_go << i;
    }
  }
}

TEST_F(SubPlannerManagerTest, theGoOfAChangeIsNotLostWhileTheAvoidanceWaits)
{
  change_->is_wanted = true;
  avoidance_->is_wanted = true;
  EXPECT_DOUBLE_EQ(cycle(), 0.9);
  const int first = change_->running;
  change_->has_go = true;
  for (int i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(cycle(), 3.5) << i;  // the avoidance waits again behind it
    EXPECT_EQ(change_->running, first);
  }
  ASSERT_EQ(slot_->approved_modules().size(), 1u);
  EXPECT_EQ(slot_->approved_modules().front()->name(), "lane_change_left");
}

TEST_F(SubPlannerManagerTest, aChangeThatIsNotWantedAnyMoreEnds)
{
  change_->is_wanted = true;
  avoidance_->is_wanted = true;
  cycle();
  change_->is_wanted = false;
  cycle();
  EXPECT_DOUBLE_EQ(cycle(), 0.0);
  EXPECT_GE(change_->ended, 1);
  EXPECT_FALSE(slot_->isAnyCandidatePred([](const auto & m) { return m->name() == "lane_change_left"; }));
}

TEST_F(SubPlannerManagerTest, theEndOfAllModulesEndsTheWaitingChangeToo)
{
  change_->is_wanted = true;
  avoidance_->is_wanted = true;
  avoidance_->has_go = true;
  cycle();
  slot_->endModules();
  EXPECT_TRUE(slot_->candidate_modules().empty());
  EXPECT_TRUE(slot_->approved_modules().empty());
  EXPECT_EQ(change_->ended, 1);
}

TEST_F(SubPlannerManagerTest, theAvoidanceAloneIsAsBefore)
{
  avoidance_->is_wanted = true;
  EXPECT_DOUBLE_EQ(cycle(), 0.0);
  avoidance_->has_go = true;
  EXPECT_DOUBLE_EQ(cycle(), -1.0);
  avoidance_->has_go = false;
  EXPECT_DOUBLE_EQ(cycle(), 0.0);
  EXPECT_EQ(avoidance_->instances, avoidance_->running);
}
}  // namespace autoware::behavior_path_planner
