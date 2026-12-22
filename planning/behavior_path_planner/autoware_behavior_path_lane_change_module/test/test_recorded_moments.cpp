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

// Moments of 20 December 2026 that Ahmed marked while he watched the robot drive: here it should
// have gone, or here it was right to wait. Every row is what the robot saw then.

#include "autoware/behavior_path_lane_change_module/decision/gap_decision.hpp"
#include "autoware/behavior_path_lane_change_module/decision/rear_view.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace decision = autoware::behavior_path_planner::lane_change::decision;

namespace recorded
{
struct Cycle
{
  double from_moment;  // [s]
  bool is_asked;       // a change was wanted in this cycle
  decision::Situation situation;
  std::vector<decision::ObservedCar> cars;
};

struct Moment
{
  std::string clock;
  bool go;
  std::string what;
  std::vector<Cycle> cycles;
};

std::vector<std::string> split(const std::string & line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  for (std::string field; std::getline(stream, field, ',');) fields.push_back(field);
  return fields;
}

std::vector<Moment> read_moments()
{
  const auto file =
    std::filesystem::path(__FILE__).parent_path().parent_path() / "test_data/recorded_moments.csv";
  std::ifstream stream(file);
  std::vector<Moment> moments;
  for (std::string line; std::getline(stream, line);) {
    const auto f = split(line);
    if (f.empty() || f[0].front() == '#') continue;
    if (f[0] == "m") {
      moments.push_back({f[1], f[2] == "go", f[3], {}});
    } else if (f[0] == "r") {
      Cycle cycle{std::stod(f[1]), f.size() < 8, {}, {}};
      auto & s = cycle.situation;
      s.time = 10.0 + cycle.from_moment;
      s.phase = f[2] == "merging" ? decision::Phase::merging : decision::Phase::waiting;
      s.ego_speed = std::stod(f[3]);
      s.lane_width = std::stod(f[4]);
      s.to_line = std::stod(f[5]);
      if (f[6] != "-") {
        s.clear_view = std::stod(f[6]);
        s.needed_view = decision::needed_view(s.ego_speed, {});
      }
      moments.back().cycles.push_back(cycle);
    } else if (f[0] == "c") {
      moments.back().cycles.back().cars.push_back(
        {f[1], std::stod(f[2]), std::stod(f[3]), std::stod(f[4]), std::stod(f[5]),
         std::stod(f[6])});
    }
  }
  return moments;
}

void PrintTo(const Moment & moment, std::ostream * out)
{
  *out << moment.clock << " " << moment.what;
}
}  // namespace recorded

class RecordedMoment : public ::testing::TestWithParam<recorded::Moment>
{
};

TEST_P(RecordedMoment, isDecidedAsHeMarkedIt)
{
  const auto & moment = GetParam();
  decision::GapDecision gap;
  bool is_as_marked = false;
  std::string reasons;
  for (const auto & cycle : moment.cycles) {
    const auto & s = cycle.situation;
    gap.observe(s.time, s.lane_width, cycle.cars, s.ego_speed);
    const auto verdict = gap.decide(s);
    constexpr double around = 0.5;  // [s] before the moment it counts already
    if (!cycle.is_asked || cycle.from_moment < -around) continue;
    is_as_marked = is_as_marked || verdict.go == moment.go;
    reasons += std::string(verdict.go ? "go" : decision::to_string(verdict.reason)) + "; ";
  }
  EXPECT_TRUE(is_as_marked) << moment.clock << " " << moment.what << ": " << reasons;
}

INSTANTIATE_TEST_SUITE_P(
  Of20December, RecordedMoment, ::testing::ValuesIn(recorded::read_moments()), [](const auto & info) {
    auto name = std::string(info.param.go ? "go" : "wait") + info.param.clock;
    for (auto & c : name) c = std::isalnum(static_cast<unsigned char>(c)) != 0 ? c : '_';
    return name;
  });

TEST(RecordedMoments, areAllRead) { EXPECT_EQ(recorded::read_moments().size(), 30U); }
