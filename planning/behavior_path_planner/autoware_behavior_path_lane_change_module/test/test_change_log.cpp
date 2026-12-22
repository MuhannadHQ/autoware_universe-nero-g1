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

// One line per step of a lane change, with its reason, and what the health output says about it.

#include "autoware/behavior_path_lane_change_module/utils/change_log.hpp"
#include "autoware/behavior_path_lane_change_module/utils/health_publisher.hpp"

#include <gtest/gtest.h>

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace lane_change = autoware::behavior_path_planner::lane_change;
using diagnostic_msgs::msg::DiagnosticStatus;
using lane_change::ChangeLog;
using lane_change::LogLevel;
using lane_change::LogLine;
using lane_change::Moment;
using lane_change::Step;
using lane_change::trace::Reason;

namespace
{
/// A change to the left, 100 m before its last place at 5 m/s when its story begins at 50 s.
class ChangeLogTest : public ::testing::Test
{
protected:
  Moment at(const double time, const double across = 0.0) const
  {
    return {time, "left", attempt_, 100.0 - 5.0 * (time - 50.0), across};
  }

  /// Tells it in every cycle for a second, as the module does, and gives the lines that came.
  std::vector<LogLine> tell_for_a_second(
    const Step step, const Reason & reason, const double time, const double across = 0.0)
  {
    std::vector<LogLine> lines;
    for (int i = 0; i < 10; ++i) {
      if (const auto line = log_.tell(step, reason, at(time + 0.1 * i, across))) {
        lines.push_back(*line);
      }
    }
    return lines;
  }

  std::map<std::string, std::string> values(const double time) const
  {
    std::map<std::string, std::string> values;
    for (const auto & entry : lane_change::to_diagnostic(log_.health(time), "left").values) {
      values[entry.key] = entry.value;
    }
    return values;
  }

  std::string attempt_{"364263c6"};
  ChangeLog log_;
};

const Reason needs_lane{"the route needs the lane beside"};
const Reason gap{"there is a gap, and a safe path for so long [s]", "", 0.5, 0.5};
const Reason brakes{"a car behind would have to brake", "a500000f", 3.2, 2.5};
const Reason passes{"a car passes beside", "b7000001", 1.31, 1.25};
}  // namespace

TEST_F(ChangeLogTest, everyStepGivesOneLineAndNothingRepeats)
{
  struct Told
  {
    Step step;
    Reason reason;
    double across;
    LogLevel level;
    std::string text;
  };
  const std::vector<Told> story{
    {Step::wanted, needs_lane, 0.0, LogLevel::info,
     "left 364263c6 wanted: the route needs the lane beside; 100.0 m to the last place, 0.00 m "
     "across, - s \"not wanted\" before"},
    {Step::approved, gap, 0.35, LogLevel::info,
     "left 364263c6 approved: there is a gap, and a safe path for so long [s] (0.50, limit 0.50); "
     "95.0 m to the last place, 0.35 m across, 1.0 s \"waits\" before"},
    {Step::stays, passes, 1.6, LogLevel::info,
     "left 364263c6 stays across: a car passes beside (object b7000001, 1.31, limit 1.25); 90.0 m "
     "to the last place, 1.60 m across, 1.0 s \"runs\" before"},
    {Step::finishes, Reason{"the way is free again", "b7000001"}, 1.6, LogLevel::info,
     "left 364263c6 finishes: the way is free again (object b7000001); 85.0 m to the last place, "
     "1.60 m across, 1.0 s \"stays across\" before"},
    {Step::taken_back, brakes, 1.4, LogLevel::warn,
     "left 364263c6 taken back: a car behind would have to brake (object a500000f, 3.20, limit "
     "2.50); 80.0 m to the last place, 1.40 m across, 1.0 s \"runs\" before"},
    {Step::wanted, needs_lane, 0.35, LogLevel::info,
     "left 364263c6 wanted: the route needs the lane beside; 75.0 m to the last place, 0.35 m "
     "across, 1.0 s \"goes back\" before"},
    {Step::withdrawn, Reason{"CloseToRegElement"}, 0.35, LogLevel::info,
     "left 364263c6 not wanted any more: CloseToRegElement; 70.0 m to the last place, 0.35 m "
     "across, 1.0 s \"waits\" before"},
    {Step::wanted, needs_lane, 0.0, LogLevel::info,
     "left 364263c6 wanted: the route needs the lane beside; 65.0 m to the last place, 0.00 m "
     "across, 1.0 s \"not wanted\" before"},
    {Step::dropped, Reason{"another module has the plan"}, 0.0, LogLevel::warn,
     "left 364263c6 dropped: another module has the plan; 60.0 m to the last place, 0.00 m across, "
     "1.0 s \"waits\" before"},
    {Step::approved, gap, 0.0, LogLevel::info,
     "left 364263c6 approved: there is a gap, and a safe path for so long [s] (0.50, limit 0.50); "
     "55.0 m to the last place, 0.00 m across, 1.0 s \"not wanted\" before"},
    {Step::made, Reason{"it is at the centre of the target lane [m]", "", 0.08, 0.1}, 3.4,
     LogLevel::info,
     "left 364263c6 made: it is at the centre of the target lane [m] (0.08, limit 0.10); 50.0 m to "
     "the last place, 3.40 m across, 1.0 s \"runs\" before"},
    {Step::asks_route, Reason{"the last place is passed [m]", "", -0.1, 0.05}, 0.35, LogLevel::warn,
     "left 364263c6 asks for a new route: the last place is passed [m] (-0.10, limit 0.05); 45.0 m "
     "to the last place, 0.35 m across, 1.0 s \"not wanted\" before"},
  };
  double time = 50.0;
  for (const auto & told : story) {
    const auto lines = tell_for_a_second(told.step, told.reason, time, told.across);
    ASSERT_EQ(lines.size(), 1U) << told.text;
    EXPECT_EQ(lines.front().text, told.text);
    EXPECT_EQ(lines.front().level, told.level) << told.text;
    time += 1.0;
  }
}

TEST_F(ChangeLogTest, aMissedPlaceAndATakeoverAreToldEachTimeTheyHappen)
{
  EXPECT_FALSE(log_.tell(Step::takeover, Reason{"it waited"}, at(50.0)));  // nothing was wanted
  log_.tell(Step::wanted, needs_lane, at(50.0));
  const auto takeover =
    log_.tell(Step::takeover, Reason{"it waited: a car is beside 14.0 s"}, at(64.0, 0.35));
  ASSERT_TRUE(takeover.has_value());
  EXPECT_EQ(takeover->level, LogLevel::warn);
  EXPECT_EQ(
    takeover->text,
    "left 364263c6 given to the operator: it waited: a car is beside 14.0 s; 30.0 m to the last "
    "place, 0.35 m across, 14.0 s \"waits\" before");
  // it waits on, so the next cycle has nothing to tell
  EXPECT_FALSE(log_.tell(Step::wanted, needs_lane, at(64.1)));

  const auto missed = log_.tell(Step::missed, Reason{"a car is beside 20.0 s"}, at(70.0, 0.35));
  ASSERT_TRUE(missed.has_value());
  EXPECT_EQ(missed->level, LogLevel::warn);
  EXPECT_EQ(
    missed->text,
    "left 364263c6 missed: a car is beside 20.0 s; 0.0 m to the last place, 0.35 m across, 20.0 s "
    "\"waits\" before");
  EXPECT_FALSE(log_.tell(Step::wanted, needs_lane, at(70.1)));
  EXPECT_EQ(log_.health(70.1).counts.missed, 1U);
  EXPECT_EQ(log_.health(70.1).counts.takeovers, 1U);
}

TEST_F(ChangeLogTest, missingInputIsAnErrorOncePerOccurrence)
{
  const Reason no_lanes{"the lanes of the change are not known"};
  log_.tell(Step::approved, gap, at(50.0));
  EXPECT_FALSE(log_.check_input({}, at(50.1)));
  const auto line = log_.check_input(no_lanes, at(50.2));
  ASSERT_TRUE(line.has_value());
  EXPECT_EQ(line->level, LogLevel::error);
  EXPECT_EQ(
    line->text,
    "left 364263c6 broken input: the lanes of the change are not known; 99.0 m to the last place, "
    "0.00 m across, 0.2 s \"runs\" before");
  EXPECT_FALSE(log_.check_input(no_lanes, at(50.3)));
  EXPECT_FALSE(log_.check_input({}, at(50.4)));
  EXPECT_TRUE(log_.check_input(no_lanes, at(50.5)));
  EXPECT_EQ(log_.health(50.5).counts.broken_inputs, 2U);
}

TEST_F(ChangeLogTest, aStepWithoutAReasonIsAFaultThatTheHealthOutputShows)
{
  log_.tell(Step::wanted, needs_lane, at(50.0));
  log_.tell(Step::approved, gap, at(51.0));
  auto status = lane_change::to_diagnostic(log_.health(51.0), "left");
  EXPECT_EQ(status.name, "lane_change: left");
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "runs");
  EXPECT_EQ(values(51.0).at("without_reason"), "0");

  const auto line = log_.tell(Step::taken_back, Reason{""}, at(52.0));
  ASSERT_TRUE(line.has_value());
  EXPECT_NE(line->text.find("NO REASON GIVEN"), std::string::npos);
  status = lane_change::to_diagnostic(log_.health(52.0), "left");
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "1 steps without a reason");
  EXPECT_EQ(values(52.0).at("without_reason"), "1");
  // it stays a fault: a later good step does not hide it
  log_.tell(Step::wanted, needs_lane, at(53.0));
  EXPECT_EQ(lane_change::to_diagnostic(log_.health(53.0), "left").level, DiagnosticStatus::WARN);
}

TEST_F(ChangeLogTest, theHealthOutputSaysWhatItWaitsOnAndSinceWhen)
{
  EXPECT_EQ(values(49.0).at("is_wanted"), "false");
  EXPECT_EQ(values(49.0).at("waits_on"), "-");
  log_.tell(Step::wanted, needs_lane, at(50.0));
  log_.observe(brakes, at(62.0));
  const auto waits = values(62.1);
  EXPECT_EQ(waits.at("is_wanted"), "true");
  EXPECT_EQ(waits.at("state"), "waits");
  EXPECT_EQ(waits.at("waiting_s"), "12.00");
  EXPECT_EQ(waits.at("waits_on"), "a car behind would have to brake");
  EXPECT_EQ(waits.at("waits_on_object"), "a500000f");
  EXPECT_EQ(waits.at("waits_on_number"), "3.20");
  EXPECT_EQ(waits.at("waits_on_limit"), "2.50");
  EXPECT_EQ(waits.at("to_last_place_m"), "40.00");
  EXPECT_EQ(
    lane_change::to_diagnostic(log_.health(62.1), "left").message,
    "waits: a car behind would have to brake");
  // past the last place it is the same wait
  log_.tell(Step::missed, Reason{"a car is beside 20.0 s"}, at(70.0));
  EXPECT_EQ(values(70.0).at("waiting_s"), "20.00");

  log_.tell(Step::approved, gap, at(71.0));
  log_.observe(Reason{"nothing is in the way"}, at(71.0));
  EXPECT_EQ(values(71.0).at("waits_on"), "-");
  EXPECT_EQ(values(71.0).at("waiting_s"), "0.00");
  log_.tell(Step::stays, passes, at(72.0));
  log_.observe(passes, at(74.0));
  EXPECT_EQ(values(74.0).at("waiting_s"), "2.00");
  EXPECT_EQ(values(74.0).at("waits_on_object"), "b7000001");
}

TEST_F(ChangeLogTest, aChangeThatNobodyAsksForAnyMoreIsNotWanted)
{
  // the lane driving planner stops without a word, for example when the robot parks
  log_.tell(Step::wanted, needs_lane, at(50.0));
  EXPECT_TRUE(log_.health(50.9).is_wanted);
  EXPECT_FALSE(log_.health(51.5).is_wanted);
  EXPECT_EQ(log_.health(51.5).state, "not wanted");
  const auto line = log_.tell(Step::wanted, needs_lane, at(65.0));
  ASSERT_TRUE(line.has_value());
  EXPECT_NE(line->text.find("15.0 s \"not wanted\" before"), std::string::npos) << line->text;
}

TEST_F(ChangeLogTest, theCountersGoOnWithTheNextAttempt)
{
  log_.tell(Step::wanted, needs_lane, at(50.0));
  log_.tell(Step::approved, gap, at(51.0));
  log_.tell(Step::taken_back, brakes, at(52.0));
  attempt_ = "b7359f01";
  const auto line = log_.tell(Step::wanted, needs_lane, at(52.1));
  ASSERT_TRUE(line.has_value());
  EXPECT_EQ(line->text.substr(0, 21), "left b7359f01 wanted:");
  log_.tell(Step::approved, gap, at(53.0));
  log_.tell(Step::made, Reason{"it is in the target lane"}, at(58.0));
  EXPECT_EQ(values(58.0).at("taken_back"), "1");
  EXPECT_EQ(values(58.0).at("made"), "1");
}

TEST(HealthPublisher, putsOneStatusPerSideOnDiagnostics)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>("test_health_publisher");
    const auto memory = std::make_shared<lane_change::ChangeMemory>();
    const lane_change::HealthPublisher left(*node, "left", memory);
    const lane_change::HealthPublisher right(*node, "right", memory);
    std::map<std::string, int> received;
    const auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10),
      [&](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        for (const auto & status : message->status) ++received[status.name];
      });
    const auto end = node->now() + rclcpp::Duration::from_seconds(2.5);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (node->now() < end) executor.spin_once(std::chrono::milliseconds(50));
    EXPECT_EQ(received.size(), 2U);
    for (const auto * name : {"lane_change: left", "lane_change: right"}) {
      EXPECT_GE(received[name], 1) << name;
      EXPECT_LE(received[name], 3) << name;
    }
  }
  rclcpp::shutdown();
}
