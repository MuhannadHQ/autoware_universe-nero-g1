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
// When is a change asked for? This file turns the route into the plain numbers of
// decision/start_zone.hpp.

#include "autoware/behavior_path_lane_change_module/scene.hpp"
#include "autoware/behavior_path_lane_change_module/utils/calculation.hpp"

#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>

#include <lanelet2_core/Attribute.h>

#include <algorithm>
#include <cstdlib>
#include <string>
#include <string_view>
#include <unordered_set>

namespace autoware::behavior_path_planner
{
namespace
{
namespace decision = lane_change::decision;

/// a piece of a junction: its lines may not be crossed
bool is_junction(const lanelet::ConstLanelet & lane)
{
  if (!lane.hasAttribute("turn_direction")) return false;
  constexpr auto name = lanelet::AttributeNamesString::LaneChange;
  const auto may_cross = [&](const lanelet::ConstLineString3d & bound) {
    return std::string(bound.attributeOr(name, "no")) == "yes";
  };
  return !may_cross(lane.leftBound()) && !may_cross(lane.rightBound());
}
}  // namespace

void NormalLaneChange::update_way_out(const lanelet::ConstLanelet & ego_lane)
{
  const auto stamp = getRouteHeader().stamp;
  if (way_out_.from == ego_lane.id() && way_out_.route == stamp) return;
  way_out_ = WayOut{};
  way_out_.from = ego_lane.id();
  way_out_.route = stamp;

  constexpr double farthest = 20000.0;  // [m]
  const auto & route = *common_data_ptr_->route_handler_ptr;
  std::unordered_set<lanelet::Id> seen{ego_lane.id()};
  auto lane = ego_lane;
  double beyond = 0.0;
  while (beyond < farthest && !route.isInGoalRouteSection(lane)) {
    lanelet::ConstLanelet next;
    if (!route.getNextLaneletWithinRoute(lane, &next)) {
      way_out_.leaves_route = true;
      way_out_.beyond_ego_lane = beyond;
      way_out_.changes_due = std::abs(route.getNumLaneToPreferredLane(lane, direction_));
      break;
    }
    if (!seen.insert(next.id()).second) break;  // the route comes back here
    const double length = lanelet::utils::getLaneletLength2d(next);
    beyond += length;
    if (is_junction(next)) way_out_.junctions.push_back({beyond, length});
    lane = next;
  }
  for (auto & junction : way_out_.junctions) {
    junction.end_before_exit = way_out_.beyond_ego_lane - junction.end_before_exit;
  }
}

bool NormalLaneChange::is_before_start_zone(const bool is_waiting)
{
  // to the right it goes as early as it can: the robot keeps right
  if (type_ != LaneChangeModuleType::NORMAL || direction_ != Direction::LEFT) return false;
  if (!common_data_ptr_ || !common_data_ptr_->is_data_available()) return false;
  if (!common_data_ptr_->is_lanes_available()) return false;

  const auto & ego_pose = common_data_ptr_->get_ego_pose();
  lanelet::ConstLanelet ego_lane;
  if (!lanelet::utils::query::getClosestLanelet(get_current_lanes(), ego_pose, &ego_lane)) {
    return false;
  }
  update_way_out(ego_lane);
  if (!way_out_.leaves_route) return false;

  const double driven = lanelet::utils::getArcCoordinates({ego_lane}, ego_pose).length;
  const double to_exit =
    std::max(0.0, lanelet::utils::getLaneletLength2d(ego_lane) - driven) + way_out_.beyond_ego_lane;
  const auto & p = lane_change_parameters_->start_zone;
  const double zone = decision::start_zone(
    way_out_.changes_due, way_out_.junctions,
    std::max(0.0, common_data_ptr_->transient_data.max_prepare_length), p);
  return to_exit > zone + (is_waiting ? p.hysteresis : 0.0);
}

std::string_view NormalLaneChange::why_not_due(const bool is_waiting)
{
  namespace calculation = utils::lane_change::calculation;
  const auto & data = common_data_ptr_->transient_data;
  const double prepare = data.max_prepare_length;
  if (!is_waiting) {
    const auto & lanes = *common_data_ptr_->lanes_ptr;
    const double to_target =
      calculation::calc_ego_dist_to_lanes_start(common_data_ptr_, lanes.current, lanes.target);
    if (to_target > calculation::calc_maximum_prepare_length(common_data_ptr_)) {
      return "TargetLaneNotReached";
    }
  }
  if (ends_with_new_route()) return "NewRouteWithoutIt";
  if (is_near_regulatory_element() && !stands_through_junction()) return "CloseToRegElement";
  if (type_ == LaneChangeModuleType::NORMAL) {
    if (!is_due_from_here()) return "NotDueFromHere";
    // It is asked for with room to be done before a turn; it goes on with room to prepare it.
    const auto turn = is_waiting ? turn_ahead(direction_) : std::nullopt;
    const bool fits = is_waiting ? !turn || decision::may_start_before(*turn, prepare)
                                 : fits_before_junction(direction_, data.lane_changing_length.min);
    if (!data.is_ego_near_current_terminal_start && !fits) return "NoRoomBeforeTurn";
  }
  if (is_before_start_zone(is_waiting)) return "BeforeStartZone";
  return {};
}

bool NormalLaneChange::is_due_from_here() const
{
  return std::abs(common_data_ptr_->transient_data.dist_to_terminal_start) <= no_last_place;
}

bool NormalLaneChange::ends_at_once() const
{
  if (!has_lean() || is_due_to_other_side()) return true;
  // ended for a junction, and the last place is right behind it: the change is asked for anew
  return is_due_from_here() && common_data_ptr_->transient_data.is_ego_near_current_terminal_start;
}

/// That change starts on the plan as it is now, with the lean of this one. Only one of the two is
/// put out, the left one: a change to the left takes over by itself, one to the right would wait
/// unseen until this one has given back its lean.
bool NormalLaneChange::is_due_to_other_side() const
{
  if (direction_ != Direction::LEFT || !common_data_ptr_->is_lanes_available()) return false;
  const auto & route = *common_data_ptr_->route_handler_ptr;
  const auto lengths = utils::lane_change::calculation::calc_min_lane_change_lengths(
    lane_change_parameters_, route.getLateralIntervalsToPreferredLane(
                               common_data_ptr_->lanes_ptr->current.back(), Direction::RIGHT));
  return !lengths.empty() && fits_before_junction(Direction::RIGHT, lengths.front());
}
}  // namespace autoware::behavior_path_planner
