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

#include "stop_order.hpp"

#include "best_order.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <sstream>
#include <vector>

namespace autoware::mission_planner_universe::stop_order
{

StopOrder::StopOrder(const rclcpp::NodeOptions & options)
: Node("stop_order", options),
  plugin_loader_(
    "autoware_mission_planner_universe", "autoware::mission_planner_universe::PlannerPlugin")
{
  planner_ = plugin_loader_.createSharedInstance(
    "autoware::mission_planner_universe::lanelet2::DefaultPlanner");
  planner_->initialize(this);

  map_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {
    if (!planner_->ready()) return;
    srv_compare_ = create_service<CompareStops>(
      "~/compare", [this](
                     const CompareStops::Request::SharedPtr req,
                     const CompareStops::Response::SharedPtr res) { on_compare(req, res); });
    map_timer_->cancel();
    RCLCPP_INFO(get_logger(), "The map is loaded: ready to compare the orders of stops.");
    // The planner explains every route it plans. In this node none of them is driven, so only what
    // went wrong is said.
    get_logger().set_level(rclcpp::Logger::Level::Warn);
  });
}

void StopOrder::on_compare(
  const CompareStops::Request::SharedPtr req, const CompareStops::Response::SharedPtr res)
{
  const size_t n = req->stops.size();
  if (n > max_stops) {
    std::ostringstream why;
    why << n << " stops, at most " << max_stops << " can be compared";
    res->message = why.str();
    return;
  }

  constexpr auto none = std::numeric_limits<double>::quiet_NaN();
  Drives drives{n, std::vector<double>((n + 1) * (n + 1), none)};
  res->metres.assign(drives.seconds.size(), static_cast<float>(none));

  // Where the robot stands at each stop: the end of the route there (NERO_KEEP_RIGHT moves the goal
  // to the rightmost lane).
  std::vector<std::optional<Pose>> stands(n);
  std::deque<size_t> known;  // stops to plan on from
  const auto plan_from = [&](const size_t from, const Pose & start) {
    for (size_t to = 0; to <= n; ++to) {
      if (from == Drives::from_stop(to)) continue;                      // from a stop to itself
      if (from == Drives::from_start && to == drives.home()) continue;  // past no stop at all
      planner_->clearRoute();  // as before a new trip: without it a goal on the last plan's lanes
                               // is held to them
      const auto route = planner_->plan({start, to == n ? req->home : req->stops.at(to)});
      const auto drive = planner_->nero_drive(route);
      if (!drive) continue;
      drives.seconds.at(from * (n + 1) + to) = drive->seconds;
      res->metres.at(from * (n + 1) + to) = static_cast<float>(drive->metres);
      if (to < n && !stands.at(to)) {
        stands.at(to) = route.goal_pose;
        known.push_back(to);
      }
    }
  };
  plan_from(Drives::from_start, req->start);
  for (; !known.empty(); known.pop_front()) {
    plan_from(Drives::from_stop(known.front()), *stands.at(known.front()));
  }
  planner_->clearRoute();

  for (const auto i : best_order(drives, std::min<size_t>(req->fixed, n)))
    res->order.push_back(static_cast<uint8_t>(i));
  for (const auto i : best_order(drives, 0)) res->best.push_back(static_cast<uint8_t>(i));
  res->seconds.assign(drives.seconds.begin(), drives.seconds.end());
  res->success = true;
}

}  // namespace autoware::mission_planner_universe::stop_order

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::mission_planner_universe::stop_order::StopOrder)
