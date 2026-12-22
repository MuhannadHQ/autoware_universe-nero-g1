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
// The decision of the lane change behind the line protocol of the offline gate
// (lcdev/eval/gate.py): one JSON object per planning cycle in, one JSON answer out. The gate drives
// it through recorded lane changes, so the recordings test the code that drives the car. Arguments
// `name=value` change a parameter for an offline sweep: decision_replay unsafe_time=0.7

#include "autoware/behavior_path_lane_change_module/decision/gap_decision.hpp"
#include "autoware/behavior_path_lane_change_module/decision/rear_view.hpp"

#include <nlohmann/json.hpp>

#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace decision = autoware::behavior_path_planner::lane_change::decision;

namespace
{
constexpr int label_pedestrian = 7;

std::optional<double> number(const nlohmann::json & value)
{
  return value.is_number() ? std::optional<double>{value.get<double>()} : std::nullopt;
}

bool set_parameter(decision::GapDecisionParameters & p, const std::string & argument)
{
  const std::map<std::string, double *> names{
    {"window", &p.filter.window},
    {"speed_window", &p.filter.speed_window},
    {"min_acceleration", &p.filter.min_acceleration},
    {"enter_lane_overlap", &p.filter.enter_lane_overlap},
    {"start_brake", &p.start_behind.brake},
    {"start_reaction_time", &p.start_behind.reaction_time},
    {"start_time_gap", &p.start_behind.time_gap},
    {"start_ego_brake", &p.start_ahead.brake},
    {"continue_brake", &p.continue_behind.brake},
    {"continue_reaction_time", &p.continue_behind.reaction_time},
    {"continue_time_gap", &p.continue_behind.time_gap},
    {"continue_ego_brake", &p.continue_ahead.brake},
    {"hard_brake", &p.hard_brake},
    {"safe_time", &p.safe_time},
    {"unsafe_time", &p.unsafe_time},
    {"retry_time", &p.retry_time},
    {"moving_in_speed", &p.moving_in_speed},
    {"speeding_up_acceleration", &p.speeding_up_acceleration},
    {"speeding_up_gain", &p.speeding_up_gain},
    {"speeding_up_arrival_time", &p.speeding_up_arrival_time}};
  const auto split = argument.find('=');
  const auto found = names.find(argument.substr(0, split));
  if (split == std::string::npos || found == names.end()) return false;
  *found->second = std::stod(argument.substr(split + 1));
  return true;
}

decision::Situation read_situation(const nlohmann::json & in)
{
  decision::Situation s;
  s.time = in.at("t");
  s.phase = in.at("changing").get<bool>() ? decision::Phase::merging : decision::Phase::waiting;
  s.ego_speed = in.at("v");
  s.lane_width = in.at("w");
  s.ego_lateral = in.at("lat");
  s.to_line = decision::line_within_shift(in.at("start_in"), in.at("finish_in"));
  s.clear_view = number(in.at("view"));
  if (s.clear_view) s.needed_view = decision::needed_view(s.ego_speed, {});
  return s;
}

std::vector<decision::ObservedCar> read_cars(const nlohmann::json & in)
{
  std::vector<decision::ObservedCar> cars;
  for (const auto & o : in.at("objects")) {
    if (o.at("cls") == label_pedestrian) continue;
    const auto & id = o.at("id");
    cars.push_back(
      {id.is_string() ? id.get<std::string>() : id.dump(), o.at("x"), o.at("lat"), o.at("v"),
       o.at("L"), o.at("W")});
  }
  return cars;
}
}  // namespace

int main(int argc, char ** argv)
{
  decision::GapDecisionParameters parameters;
  for (int i = 1; i < argc; ++i) {
    if (!set_parameter(parameters, argv[i])) {
      std::cerr << "unknown parameter: " << argv[i] << std::endl;
      return 2;
    }
  }
  decision::GapDecision gap_decision{parameters};
  std::string line;
  while (std::getline(std::cin, line)) {
    const auto in = nlohmann::json::parse(line);
    if (in.at("new").get<bool>()) gap_decision.reset();
    const auto situation = read_situation(in);
    gap_decision.observe(situation.time, situation.lane_width, read_cars(in), situation.ego_speed);
    const auto verdict = gap_decision.decide(situation);
    const nlohmann::json out{
      {"go", verdict.go},       {"why", verdict.go ? "" : decision::to_string(verdict.reason)},
      {"id", verdict.car},      {"need", verdict.brake},
      {"limit", verdict.limit}, {"blocked_for", verdict.blocked_for}};
    std::cout << out.dump() << std::endl;
  }
  return 0;
}
