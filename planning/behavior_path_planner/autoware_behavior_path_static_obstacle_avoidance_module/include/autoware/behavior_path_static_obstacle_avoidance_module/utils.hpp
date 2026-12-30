// Copyright 2023 TIER IV, Inc.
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

#ifndef AUTOWARE__BEHAVIOR_PATH_STATIC_OBSTACLE_AVOIDANCE_MODULE__UTILS_HPP_
#define AUTOWARE__BEHAVIOR_PATH_STATIC_OBSTACLE_AVOIDANCE_MODULE__UTILS_HPP_

#include "autoware/behavior_path_planner_common/data_manager.hpp"
#include "autoware/behavior_path_planner_common/utils/path_safety_checker/path_safety_checker_parameters.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/data_structs.hpp"

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance
{

using autoware::behavior_path_planner::PlannerData;
using autoware::behavior_path_planner::utils::path_safety_checker::ExtendedPredictedObject;
using autoware::behavior_path_planner::utils::path_safety_checker::
  PoseWithVelocityAndPolygonStamped;
using autoware::behavior_path_planner::utils::path_safety_checker::PoseWithVelocityStamped;
using autoware::behavior_path_planner::utils::path_safety_checker::PredictedPathWithPolygon;

static constexpr const char * logger_namespace =
  "planning.scenario_planning.lane_driving.behavior_planning.behavior_path_planner.static_obstacle_"
  "avoidance.utils";
/**
 * @brief check object offset direction.
 * @param object data.
 * @return if the object is on right side of ego path, return true.
 */
bool isOnRight(const ObjectData & obj);

// NERO_SOA_CROSSWISE (parkrow): true when this object is a crosswise vehicle that qualified within the last 3 s; v_pass = the
// optional pass speed (m/s, <= 0 = none), hold_m = how much its length was extended for the return
bool neroCrossTarget(const ObjectData & obj, const double now_s, double & v_pass, double & hold_m);

/**
 * @brief calculate shift length from centerline of current lane.
 * @param object offset direction.
 * @param distance between object polygon and centerline of current lane. (signed)
 * @param margin distance between ego and object.
 * @return necessary shift length. (signed)
 */
double calcShiftLength(
  const bool & is_object_on_right, const double & overhang_dist, const double & avoid_margin);

bool isWithinLanes(
  const std::optional<lanelet::ConstLanelet> & closest_lanelet,
  const std::shared_ptr<const PlannerData> & planner_data);

/**
 * @brief check if the ego has to shift driving position.
 * @param if object is on right side of ego path.
 * @param ego shift length.
 * @return necessity of shifting.
 */
bool isShiftNecessary(const bool & is_object_on_right, const double & shift_length);

/**
 * @brief check if the ego has to avoid object with the trajectory whose shift direction is same as
 * object offset.
 * @param object offset direction.
 * @param ego shift length.
 * @return if the direction of shift and object offset, return true.
 */
bool isSameDirectionShift(const bool & is_object_on_right, const double & shift_length);

size_t findPathIndexFromArclength(
  const std::vector<double> & path_arclength_arr, const double target_arc);

ShiftedPath toShiftedPath(const PathWithLaneId & path);

ShiftLineArray toShiftLineArray(const AvoidLineArray & avoid_points);

std::vector<UUID> concatParentIds(const std::vector<UUID> & ids1, const std::vector<UUID> & ids2);

std::vector<UUID> calcParentIds(const AvoidLineArray & lines1, const AvoidLine & lines2);

double lerpShiftLengthOnArc(double arc, const AvoidLine & al);

/**
 * @brief calculate distance between ego and object. object length along with the path is calculated
 * as well.
 * @param current path.
 * @param ego position.
 * @param object data.
 */
void fillLongitudinalAndLengthByClosestEnvelopeFootprint(
  const PathWithLaneId & path, const Point & ego_pos, ObjectData & obj);

/// where a point lies along the reference path
struct AlongPath
{
  double s{0.0};  // [m] along the path from the vehicle, + ahead
  double l{0.0};  // [m] beside the path, + left
};

/// the reference path as a ruler for one cycle: its pieces and the vehicle's place on it are worked out once, a thing's outline once
class LaneRuler
{
public:
  LaneRuler(const PathWithLaneId & path, const Point & ego_pos);

  /**
   * @brief the thing's own outline (not its envelope, which may cover ground that is free), a point at least every 0.5 m.
   * @return empty if the path is too short to say where things are.
   */
  std::vector<AlongPath> measure(const PredictedObject & object) const;

  /// the same, kept for this cycle: for the things as they are on this cycle's list
  const std::vector<AlongPath> & outline(const PredictedObject & object);

private:
  struct Piece
  {
    double x, y;    // where it begins
    double ux, uy;  // its direction
    double length;
    double s;  // [m] along the path to where it begins
  };
  struct Foot
  {
    AlongPath at;
    double distance_sq;
  };
  Foot foot(const size_t i, const double x, const double y) const;
  AlongPath nearest(const double x, const double y, size_t & piece) const;       // of all pieces
  AlongPath nearest_from(const double x, const double y, size_t & piece) const;  // from this piece on, both ways

  std::vector<Piece> pieces_;
  double ego_s_{0.0};
  std::unordered_map<std::string, std::vector<AlongPath>> outlines_;
};

/**
 * @brief on which side the thing is that the vehicle stands or drives beside. It can not be passed on any other, wherever its middle
 * lies.
 * @return nothing if no part of it is beside the vehicle.
 */
std::optional<Direction> getSideBeside(
  const std::vector<AlongPath> & outline, const double ego_l,
  const BehaviorPathPlannerParameters & p);

/**
 * @brief can the vehicle leave the one thing on its left and the other on its right? It has to move across from the place where it
 * clears the one to the place where it clears the other, in the length that is free between them.
 * @param outline of the thing on its left.
 * @param outline of the thing on its right.
 * @param width it needs between two things beside each other [m] (its own and the margin to each of them).
 * @param length of the vehicle [m].
 */
bool isRoomBetween(
  const std::vector<AlongPath> & on_left, const std::vector<AlongPath> & on_right, const double width,
  const double vehicle_length, const std::shared_ptr<AvoidanceParameters> & parameters);

/**
 * @brief things between which the vehicle has no room are one obstacle: they are passed on one side, the one that has room, and if
 * both have it the one that takes the vehicle less far aside. Each thing's own side (createObjectData: which side of the lane's
 * middle its middle is on) does not know the thing next to it. A vehicle keeps its side, it may be traffic, but it counts.
 * Asked for every avoidance target; what stands together with one is a target too, unless it is not trusted yet. Asked as well for
 * what the vehicle would touch on the way it is already on: that is passed on the side on which the way leaves it, if there is room.
 * A target is passed so as well: its number and its middle change on the list, the way round it does not change sides for that.
 * @param ruler of this cycle.
 * @param how far aside the way the vehicle is on is beside a point [m], + left.
 * @return the things that are avoidance targets by this only, as the list had them: whether the way is safe is still asked for them
 * (getSafetyCheckTargetObjects). To be passed and to be watched are two questions.
 */
ObjectDataArray passTogether(
  AvoidancePlanningData & data, LaneRuler & ruler, const Point & ego_pos, const std::function<double(const Point &)> & way_at,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters);

/**
 * @brief calculate overhang distance for all of the envelope polygon outer points.
 * @param object data.
 * @param current path.
 * @return first: overhang distance, second: outer point. this vector is sorted by overhang
 * distance.
 */
std::vector<std::pair<double, Point>> calcEnvelopeOverhangDistance(
  const ObjectData & object_data, const PathWithLaneId & path);

void setEndData(
  AvoidLine & al, const double length, const geometry_msgs::msg::Pose & end, const size_t end_idx,
  const double end_dist);

void setStartData(
  AvoidLine & al, const double start_shift_length, const geometry_msgs::msg::Pose & start,
  const size_t start_idx, const double start_dist);

/**
 * @brief create envelope polygon which is parallel to current path.
 * @param object polygon.
 * @param closest point pose of the current path.
 * @param buffer.
 * @return envelope polygon.
 */
Polygon2d createEnvelopePolygon(
  const Polygon2d & object_polygon, const Pose & closest_pose, const double envelope_buffer);

/**
 * @brief create envelope polygon which is parallel to current path.
 * @param object data.
 * @param closest point pose of the current path.
 * @param buffer.
 * @return envelope polygon.
 */
Polygon2d createEnvelopePolygon(
  const ObjectData & object_data, const Pose & closest_pose, const double envelope_buffer);

/**
 * @brief create data structs which are used in clipping drivable area process.
 * @param objects.
 * @param avoidance module parameters.
 * @param ego vehicle width.
 * @return struct which includes expanded polygon.
 */
std::vector<DrivableAreaInfo::Obstacle> generateObstaclePolygonsForDrivableArea(
  const ObjectDataArray & objects, const std::shared_ptr<AvoidanceParameters> & parameters,
  const double vehicle_width);

lanelet::ConstLanelets getAdjacentLane(
  const lanelet::ConstLanelet & current_lane,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters, const bool is_right_shift);

lanelet::ConstLanelets getCurrentLanesFromPath(
  const PathWithLaneId & path, const std::shared_ptr<const PlannerData> & planner_data);

lanelet::ConstLanelets getExtendLanes(
  const lanelet::ConstLanelets & lanelets, const Pose & ego_pose,
  const std::shared_ptr<const PlannerData> & planner_data);

/**
 * @brief find where the vehicle leaves the lanes.
 * @param path points.
 * @param index of the first point that is asked.
 * @param index behind the last point that is asked.
 * @param lanes. (not empty)
 * @param vehicle size.
 * @return first of these points at which the vehicle's body is not entirely inside the lanes.
 */
std::optional<size_t> findFirstPointOutOfLanes(
  const std::vector<PathPointWithLaneId> & points, const size_t begin, const size_t end,
  const lanelet::ConstLanelets & lanes, const BehaviorPathPlannerParameters & parameters);

/**
 * @brief calculate how far the vehicle can go along the path before it leaves the lanes.
 * @param path points. (not empty)
 * @param ego current position.
 * @param index of the path point nearest to ego.
 * @param distance beyond which it does not matter: the path is followed no further than that.
 * @param lanes. (not empty)
 * @param vehicle size.
 * @return distance to the last point before the first one out of the lanes. More than needed_distance: inside at least that far.
 */
double calcDistanceInsideLanes(
  const std::vector<PathPointWithLaneId> & points, const Point & ego_position, const size_t ego_idx,
  const double needed_distance, const lanelet::ConstLanelets & lanes,
  const BehaviorPathPlannerParameters & parameters);

/**
 * @brief insert target stop/decel point.
 * @param ego current position.
 * @param distance between ego and stop/decel position.
 * @param target velocity.
 * @param target path.
 * @param insert point.
 */
void insertDecelPoint(
  const Point & p_src, const double offset, const double velocity, PathWithLaneId & path,
  PoseWithDetailOpt & p_out);

/**
 * @brief update envelope polygon based on object position reliability.
 * @param current detected object.
 * @param previous stopped objects.
 * @param base pose to create envelope polygon.
 * @param threshold parameters.
 */
void fillObjectEnvelopePolygon(
  ObjectData & object_data, const ObjectDataArray & registered_objects, const Pose & closest_pose,
  const std::shared_ptr<AvoidanceParameters> & parameters);

/**
 * @brief fill stopping duration.
 * @param current detected object.
 * @param previous stopped objects.
 * @param threshold parameters.
 */
void fillObjectMovingTime(
  ObjectData & object_data, ObjectDataArray & stopped_objects,
  const std::shared_ptr<AvoidanceParameters> & parameters);

/**
 * @brief check whether ego has to avoid the objects.
 * @param current detected object.
 * @param previous stopped objects.
 * @param threshold parameters.
 */
void fillAvoidanceNecessity(
  ObjectData & object_data, const ObjectDataArray & registered_objects, const double vehicle_width,
  const std::shared_ptr<AvoidanceParameters> & parameters);

void fillObjectStoppableJudge(
  ObjectData & object_data, const ObjectDataArray & registered_objects,
  const double feasible_stop_distance, const std::shared_ptr<AvoidanceParameters> & parameters);

void updateClipObject(ObjectDataArray & clip_objects, AvoidancePlanningData & data);

/**
 * @brief compensate lost objects until a certain time elapses.
 * @param previous stopped object.
 * @param avoidance planning data.
 * @param current time.
 * @param avoidance parameters which includes duration of compensation.
 */
void compensateLostTargetObjects(
  ObjectDataArray & stored_objects, AvoidancePlanningData & data, const rclcpp::Time & now,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters);

// NERO_SOA_FIX_10669=1 (port of upstream #10669): the stored objects are refreshed from a snapshot of the latest
// detected targets AFTER their avoidance necessity is filled (updateStoredObjects), and the lost-target compensation
// only reads them (this overload). The old function above refreshed them from the targets before the necessity was
// filled, so the avoid_required hysteresis read from the stored objects never held. Unset = the old function (the car).
void compensateLostTargetObjects(
  AvoidancePlanningData & data, const ObjectDataArray & stored_objects,
  const std::shared_ptr<const PlannerData> & planner_data);

void updateStoredObjects(
  ObjectDataArray & stored_objects, const ObjectDataArray & current_objects,
  const rclcpp::Time & now, const std::shared_ptr<AvoidanceParameters> & parameters);

bool nero_fix_10669();

void filterTargetObjects(
  ObjectDataArray & objects, AvoidancePlanningData & data, const double forward_detection_range,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters);

void updateRoadShoulderDistance(
  AvoidancePlanningData & data, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters);

void fillAdditionalInfoFromPoint(const AvoidancePlanningData & data, AvoidLineArray & lines);

void fillAdditionalInfoFromLongitudinal(const AvoidancePlanningData & data, AvoidLine & line);

void fillAdditionalInfoFromLongitudinal(
  const AvoidancePlanningData & data, AvoidOutlines & outlines);

void fillAdditionalInfoFromLongitudinal(const AvoidancePlanningData & data, AvoidLineArray & lines);

AvoidLine fillAdditionalInfo(const AvoidancePlanningData & data, const AvoidLine & line);

AvoidLineArray combineRawShiftLinesWithUniqueCheck(
  const AvoidLineArray & base_lines, const AvoidLineArray & added_lines);

std::vector<ExtendedPredictedObject> getSafetyCheckTargetObjects(
  const AvoidancePlanningData & data, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters, const bool has_left_shift,
  const bool has_right_shift, DebugData & debug, const ObjectDataArray & passed_along = {});

std::pair<PredictedObjects, PredictedObjects> separateObjectsByPath(
  const PathWithLaneId & reference_path, const PathWithLaneId & spline_path,
  const std::shared_ptr<const PlannerData> & planner_data, const AvoidancePlanningData & data,
  const std::shared_ptr<AvoidanceParameters> & parameters,
  const double object_check_forward_distance, DebugData & debug);

DrivableLanes generateNotExpandedDrivableLanes(const lanelet::ConstLanelet & lanelet);

DrivableLanes generateExpandedDrivableLanes(
  const lanelet::ConstLanelet & lanelet, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters);

double calcDistanceToReturnDeadLine(
  const lanelet::ConstLanelets & lanelets, const PathWithLaneId & path,
  const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters,
  const std::optional<double> distance_to_red_traffic, const bool is_allowed_goal_modification);

double calcDistanceToAvoidStartLine(
  const lanelet::ConstLanelets & lanelets, const std::shared_ptr<AvoidanceParameters> & parameters,
  const std::optional<double> distance_to_red_traffic);

/**
 * @brief calculate error eclipse radius based on object pose covariance.
 * @param pose with covariance.
 * @return error eclipse long radius.
 */
double calcErrorEclipseLongRadius(const PoseWithCovariance & pose);

// NERO_SOA_ABLC_HANDOFF=<hold_s> (mainlane 2026-11-11): avoidance_by_lane_change's claims on objects, shared inside the
// behavior_path_planner process. avoidance_by_lane_change records the objects it requests a lane change for; static
// avoidance leaves an object claimed within the last <hold_s> to it (unless it already shifts for it). <= 0 / unset: off.
double nero_ablc_handoff_hold();
void nero_ablc_claim(const std::vector<std::string> & ids, const double now_s);
bool nero_ablc_claimed(const std::string & id, const double now_s);
bool nero_ablc_claim_any(const double now_s);  // any claim within the hold

}  // namespace autoware::behavior_path_planner::utils::static_obstacle_avoidance

#endif  // AUTOWARE__BEHAVIOR_PATH_STATIC_OBSTACLE_AVOIDANCE_MODULE__UTILS_HPP_
