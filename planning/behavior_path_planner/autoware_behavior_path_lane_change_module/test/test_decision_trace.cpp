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
#include "autoware/behavior_path_lane_change_module/utils/decision_trace.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <string>

namespace trace = autoware::behavior_path_planner::lane_change::trace;

namespace
{
trace::ObjectId make_id(const std::uint8_t first)
{
  trace::ObjectId id{};
  id[0] = first;
  id[3] = 0x0f;
  return id;
}
}  // namespace

TEST(DecisionTrace, shortIdIsTheFirstEightHexDigits)
{
  EXPECT_EQ(trace::short_id(make_id(0xa5)), "a500000f");
}

TEST(DecisionTrace, nothingIsRecordedWhileOff)
{
  trace::Recorder recorder;
  recorder.begin();
  EXPECT_FALSE(recorder.on());
  recorder.rule(make_id(1), "r79");
  recorder.event("cancel", "SafeToCancel");
  EXPECT_TRUE(recorder.cycle().objects.empty());
  EXPECT_TRUE(recorder.cycle().events.empty());
}

TEST(DecisionTrace, aCycleStartsEmpty)
{
  trace::Recorder recorder;
  recorder.enable(true);
  recorder.begin();
  recorder.cycle().state = "waiting";
  recorder.rule(make_id(1), "r79");
  recorder.event("hold", "sight");
  recorder.begin();
  EXPECT_TRUE(recorder.cycle().state.empty());
  EXPECT_TRUE(recorder.cycle().objects.empty());
  EXPECT_TRUE(recorder.cycle().events.empty());
}

TEST(DecisionTrace, oneEntryPerObjectAndPerEvent)
{
  trace::Recorder recorder;
  recorder.enable(true);
  recorder.begin();
  recorder.object(make_id(1)).gap = -12.0;
  recorder.rule(make_id(1), "r79 holder");
  recorder.event("lean", "side car", "a500000f", 0.4, 0.8);
  recorder.event("lean", "side car", "b500000f", 0.3, 0.8);
  ASSERT_EQ(recorder.cycle().objects.size(), 1U);
  EXPECT_EQ(recorder.cycle().objects.front().rule, "r79 holder");
  EXPECT_DOUBLE_EQ(recorder.cycle().objects.front().gap, -12.0);
  ASSERT_EQ(recorder.cycle().events.size(), 1U);
  EXPECT_EQ(recorder.cycle().events.front().object, "b500000f");
}

TEST(DecisionTrace, trimKeepsTheUnsafeObject)
{
  trace::Recorder recorder;
  recorder.enable(true);
  recorder.begin();
  for (std::uint8_t i = 1; i <= 30; ++i) recorder.object(make_id(i)).gap = i;
  auto & far_unsafe = recorder.object(make_id(99));
  far_unsafe.gap = -60.0;
  far_unsafe.checked = true;
  far_unsafe.safe = false;
  recorder.trim();
  ASSERT_EQ(recorder.cycle().objects.size(), trace::Recorder::max_objects);
  EXPECT_EQ(recorder.cycle().objects.front().id, make_id(99));
  EXPECT_EQ(recorder.cycle().objects.at(1).id, make_id(1));
}

TEST(DecisionTrace, jsonLeavesUnknownNumbersOut)
{
  trace::Cycle cycle;
  cycle.stamp = 12.3456;
  cycle.module = "lane_change_left";
  cycle.state = "waiting";
  cycle.ego_speed = std::numeric_limits<double>::infinity();
  trace::Object object;
  object.id = make_id(0xa5);
  object.relation = trace::Relation::target_behind;
  object.gap = -14.25;
  object.checked = true;
  object.safe = false;
  object.need = 19.0;
  object.rule = "rss \"strict\"";
  cycle.objects.push_back(object);
  cycle.events.push_back({"cancel", "SafeToCancel", "a500000f", 14.2, 19.0});
  EXPECT_EQ(
    trace::to_json(cycle),
    "{\"v\":1,\"t\":12.346,\"module\":\"lane_change_left\",\"state\":\"waiting\",\"path_valid\":0,"
    "\"objects\":[{\"id\":\"a500000f\",\"rel\":\"target_behind\",\"gap\":-14.2,\"safe\":0,\"need\":19.0,"
    "\"rule\":\"rss \\\"strict\\\"\"}],"
    "\"events\":[{\"what\":\"cancel\",\"why\":\"SafeToCancel\",\"id\":\"a500000f\",\"x\":14.20,\"lim\":19.00}]}");
}

TEST(DecisionTrace, jsonSaysThePhaseAndWhatDecided)
{
  trace::Cycle cycle;
  cycle.stamp = 12.0;
  cycle.module = "lane_change_left";
  cycle.state = "approved";
  cycle.gate = "StaysAcross";
  cycle.phase = "commit";
  cycle.stays = 1;
  cycle.phase_s = 2.34;
  cycle.decides = trace::Reason{"a car passes beside", "b7000001", 1.31, 1.25};
  cycle.to_last_start = 45.0;
  EXPECT_EQ(
    trace::to_json(cycle),
    "{\"v\":1,\"t\":12.000,\"module\":\"lane_change_left\",\"state\":\"approved\","
    "\"gate\":\"StaysAcross\",\"phase\":\"commit\",\"stays\":1,\"phase_s\":2.3,"
    "\"decides\":{\"why\":\"a car passes beside\",\"id\":\"b7000001\",\"x\":1.31,\"lim\":1.25},"
    "\"to_last_start\":45.0,\"path_valid\":0}");
}

TEST(DecisionTrace, anEndAlwaysSaysWhy)
{
  // also in a cycle in which the path search has filled its share
  trace::Recorder recorder;
  recorder.enable(true);
  recorder.begin();
  for (int i = 0; i < 100; ++i) recorder.event("candidate", "too steep " + std::to_string(i));
  recorder.ends(
    "cancel", "BackInItsLane", trace::Reason{"a car behind would have to brake", "a5", 3.2, 2.5});
  const auto & events = recorder.cycle().events;
  ASSERT_EQ(events.size(), trace::Recorder::max_events + 2);
  EXPECT_EQ(events.at(events.size() - 2).what, "cancel");
  EXPECT_EQ(events.back().what, "because");
  EXPECT_EQ(events.back().why, "a car behind would have to brake");
  EXPECT_EQ(events.back().object, "a5");
  EXPECT_DOUBLE_EQ(events.back().value, 3.2);
  EXPECT_DOUBLE_EQ(events.back().limit, 2.5);
}

TEST(Approach, addsUpWhatHeldTheChangeOnTheWayToItsLastPlace)
{
  trace::Approach approach;
  EXPECT_EQ(approach.text(), "");
  EXPECT_FALSE(approach.is_missed_now());  // nothing was due
  double time = 100.0;
  for (int i = 0; i < 30; ++i) approach.held(time += 0.1, 7, "the view back is too short");
  for (int i = 0; i < 80; ++i) approach.held(time += 0.1, 7, "a car is beside");
  EXPECT_EQ(approach.text(), "a car is beside 8.0 s, the view back is too short 3.0 s");
  EXPECT_NEAR(approach.seconds(), 11.0, 1e-6);
  // another module had the plan for 20 s: that did not hold it
  approach.held(time += 20.0, 7, "a car is beside");
  EXPECT_NEAR(approach.seconds(), 11.1, 1e-6);
}

TEST(Approach, tellsAMissedPlaceOnceAndBeginsAnewAtTheNextOne)
{
  trace::Approach approach;
  approach.held(1.0, 7, "a car is beside");
  EXPECT_TRUE(approach.is_missed_now());
  approach.held(1.1, 7, "a car is beside");
  EXPECT_FALSE(approach.is_missed_now());
  approach.held(1.2, 8, "a car behind is too close");
  EXPECT_EQ(approach.text(), "a car behind is too close 0.1 s");
  EXPECT_TRUE(approach.is_missed_now());
}

TEST(DecisionTrace, aBusyCycleCostsFarLessThanTheBudget)
{
  // budget on the car: 0.3 ms median per cycle for everything the trace does
  trace::Recorder recorder;
  recorder.enable(true);
  constexpr int cycles = 200;
  std::size_t bytes = 0;
  const auto start = std::chrono::steady_clock::now();
  for (int c = 0; c < cycles; ++c) {
    recorder.begin();
    for (std::uint8_t i = 1; i <= 40; ++i) {
      auto & o = recorder.object(make_id(i));
      o.gap = i - 20.0;
      o.speed = 12.0;
      o.need = 15.0;
      o.checked = true;
      o.safe = i % 7 != 0;
      recorder.rule(make_id(i), "gap ahead");
    }
    for (int e = 0; e < 8; ++e) recorder.event("hold", "rule " + std::to_string(e), "a500000f", 1.0, 2.0);
    recorder.trim();
    bytes += trace::to_json(recorder.cycle()).size();
  }
  const double ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / cycles;
  EXPECT_GT(bytes, 0U);
  EXPECT_LT(ms, 0.3);
  RecordProperty("ms_per_cycle", std::to_string(ms));
}
