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
// The speed while a lane change waits. Which speed is decided in decision/wait_plan.hpp; this file
// turns the planner's data into its plain numbers and puts the answer on the path.

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/utils.hpp"

#include <autoware/motion_utils/trajectory/trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <optional>

namespace autoware::behavior_path_planner
{
namespace
{
namespace decision = lane_change::decision;

}  // namespace

void NormalLaneChange::plan_waiting_speed(PathWithLaneId & path)
{
  namespace mu = autoware::motion_utils;
  if (!ego_place_ || path.points.size() < 2) return;
  if (!is_due_from_here()) return;

  const auto & position = getEgoPosition();
  const auto ego_index = mu::findNearestIndex(path.points, position);

  decision::WaitSituation situation;
  situation.time = rclcpp::Time(planner_data_->self_odometry->header.stamp).seconds();
  situation.ego_speed = std::abs(common_data_ptr_->get_ego_speed());
  situation.lane_width = gap_lane_width_;
  situation.ego_lateral = ego_lateral();
  situation.ego_half_width = 0.5 * common_data_ptr_->bpp_param_ptr->vehicle_info.vehicle_width_m;
  situation.to_line = distance_to_line();
  situation.free_speed = path.points.at(ego_index).point.longitudinal_velocity_mps;
  situation.goes_on = has_way_on();
  const auto stop = getStopPose();
  situation.to_last_place = stop && !situation.goes_on
                              ? mu::calcSignedArcLength(path.points, position, stop->pose.position)
                              : distance_to_waiting_stop();
  situation.reserve = lane_change_parameters_->stop_before_last_place;

  auto & planner = memory_->wait_planner;
  planner.set_parameters(lane_change_parameters_->waiting);
  const auto plan = planner.plan(
    situation, memory_->gap_decision.filter().cars(), memory_->gap_decision.parameters());

  if (plan.stops && situation.goes_on) {
    const double to_ego = mu::calcSignedArcLength(path.points, size_t{0}, position);
    set_stop_pose(
      to_ego + std::max(0.0, plan.to_stop), path, "waits for a gap at the last place");
  }
  const auto lengths = utils::lane_change::lengths_ahead(path.points, position, ego_index);
  for (auto i = ego_index; i < path.points.size(); ++i) {
    const double distance = std::max(0.0, lengths.at(i - ego_index));
    auto & speed = path.points.at(i).point.longitudinal_velocity_mps;
    speed = std::min(speed, static_cast<float>(planner.speed_at(distance, plan, situation)));
  }

  if (decision_trace_.on()) {
    auto & wait = decision_trace_.cycle().wait;
    wait.why = decision::to_string(plan.waiting);
    wait.speed = plan.speed;
    wait.to_last_place = plan.to_stop;
    wait.to_line = situation.to_line;
    wait.gap_in = plan.gap_in;
    wait.behind = plan.gap_behind.substr(0, 8);
  }
}

bool NormalLaneChange::may_feel_out() const
{
  // at walking pace always, it does not get slower for it; faster it shows its lean first
  constexpr double at_lean = 0.1;  // [m] the lean is out
  const auto & p = *lane_change_parameters_;
  return common_data_ptr_->get_ego_speed() <= p.hidden_lane_speed ||
         body_over_line() >= -p.lean.inside_line - at_lean;
}

void NormalLaneChange::slow_down_to(const double speed, PathWithLaneId & path) const
{
  namespace mu = autoware::motion_utils;
  const double v = std::abs(common_data_ptr_->get_ego_speed());
  const auto & position = getEgoPosition();
  const auto nearest = mu::findNearestIndex(path.points, position);
  const auto lengths = utils::lane_change::lengths_ahead(path.points, position, nearest);
  for (auto i = nearest; i < path.points.size(); ++i) {
    const double ahead = std::max(0.0, lengths.at(i - nearest));
    const double braked = v * v - 2.0 * lane_change_parameters_->waiting.brake * ahead;
    const double limit = std::max(speed, std::sqrt(std::max(0.0, braked)));
    auto & planned = path.points.at(i).point.longitudinal_velocity_mps;
    planned = std::min(planned, static_cast<float>(limit));
  }
}
}  // namespace autoware::behavior_path_planner
