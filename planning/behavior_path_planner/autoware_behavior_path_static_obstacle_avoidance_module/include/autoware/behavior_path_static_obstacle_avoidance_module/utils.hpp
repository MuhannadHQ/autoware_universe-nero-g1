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
using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebug;
using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebugMap;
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

/// something not recognised: a wall, a barrier, a block
bool isUnnamed(const ObjectData & object);

/**
 * @brief is what stood there on this cycle's list? What has a name (a car, a person) is asked for by its number. What has none has a
 * number too, but the number is not the matter: a wall is one thing in one list and a piece of another one in the next, and its number
 * goes on elsewhere. It is on the list if something listed is where its side towards the way was, all along it. By up to the soft margin
 * it may lie elsewhere: so much less does not bring the way nearer than the hard margin.
 */
bool isOnList(
  const ObjectData & thing, const bool on_right, const std::vector<const ObjectData *> & listed, LaneRuler & ruler,
  const double base_link2rear, const std::shared_ptr<AvoidanceParameters> & parameters);

/// is what stood there one of `things` (as isOnList), and not behind the vehicle yet?
bool isAheadAndOneOf(
  const ObjectData & thing, const bool on_right, const std::vector<const ObjectData *> & things, LaneRuler & ruler,
  const double base_link2rear, const std::shared_ptr<AvoidanceParameters> & parameters);

/**
 * @brief the least room the planner leaves between the vehicle and a thing's outline [m]: the hard margin it keeps to the thing's envelope
 * and what the envelope is wider than the outline (envelope_buffer_margin). On the car 0.4 m to an unrecognised thing, 1.0 m to a
 * person, and not the 0.3 and 0.5 m of lateral_hard_margin alone.
 */
double getLeastRoom(const ObjectData & object, const std::shared_ptr<AvoidanceParameters> & parameters);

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

struct Targets
{
  ObjectDataArray passed_along;  // see passTogether
  std::vector<UUID> remembered;  // the numbers of those that are missing on this cycle's list
};

/**
 * @brief the targets of this cycle, each on its side. First what was a target and is missing on the list is put back
 * (compensateLostTargetObjects), then it is asked what stands together (passTogether): what is remembered stands there as well. Put back
 * after that it keeps the side it was on before.
 * (30 Nov 2026, driven again in the simulator, 1231-183425: the outline of a stone in the lane's middle jumps by half a metre from one list
 * to the next, and its middle with it. As it was 0.1 s before it was still passed on its right, 1.04 m, as it was on the list on its left,
 * 2.26 m: the way registered was the sum, 1.20 m, too little for either, and the robot stood before it for good)
 * @param stored_objects the targets of the lists before (updateStoredObjects).
 */
Targets decideTargets(
  AvoidancePlanningData & data, ObjectDataArray & stored_objects, const std::shared_ptr<LaneRuler> & ruler, const Point & ego_pos,
  const std::function<double(const Point &)> & way_at, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters);

/// those of the targets that are on this cycle's list
ObjectDataArray getListed(const ObjectDataArray & targets, const std::vector<UUID> & remembered);

/**
 * @brief the people (on foot or on a bicycle) the way goes round, as this cycle's list has them. Whom it has once gone round is
 * remembered by their number until they are behind the vehicle's rear: in the cycle in which they set off they are no avoidance target
 * any more, and that is the cycle in which it has to be known.
 * @param ids of those remembered; updated.
 * @param passed_along what passTogether returned in this cycle.
 * @param ruler of this cycle: where they are is asked of their outline. ObjectData::longitudinal is not filled for who moves.
 */
ObjectDataArray getGoneRound(
  std::vector<UUID> & ids, const ObjectDataArray & passed_along, const AvoidancePlanningData & data, LaneRuler & ruler,
  const std::shared_ptr<const PlannerData> & planner_data);

/**
 * @brief has nobody moved in the last second where this way goes aside to? Asked of the lists themselves (NERO_SOA_INLANE_OUT). As long as
 * they do not reach so far back: no.
 * @param levels, arc of the way: how far aside [m] and how far from the vehicle [m] at each of its points; first: the one at the vehicle.
 * @param threshold [m] by less it does not go aside.
 */
bool wasSideClear(
  const std::vector<double> & levels, const std::vector<double> & arc, const size_t first, const double vehicle_width,
  const double threshold);

/**
 * @brief a way that leaves the lane needs safe cycles of its own: those of a way inside the lane do not count for it. After somebody on it
 * was in danger it has to be safe for more than `needed` cycles in a row. A cycle in which nobody is there to be asked for is a safe one.
 * The first time it is asked for, the road may have been clear for longer than that already (`was_clear`, wasSideClear): then it is safe.
 */
class OwnSafeCycles
{
public:
  enum class Cycle { NOBODY, SAFE, UNSAFE };

  /// @return may the way be driven in this cycle
  bool judge(const Cycle cycle, const size_t needed, const bool was_clear = false)
  {
    const bool is_first = is_new_;
    is_new_ = false;
    if (cycle == Cycle::UNSAFE) {
      is_safe_ = false;
      count_ = 0;
      return false;
    }
    is_safe_ = is_safe_ || (is_first && was_clear) || ++count_ > needed;
    return is_safe_ || cycle == Cycle::NOBODY;
  }

  void forget() { *this = OwnSafeCycles(); }

  /// not asked for yet
  bool isNew() const { return is_new_; }

private:
  bool is_new_{true};
  bool is_safe_{false};
  size_t count_{0};
};

/**
 * @brief does one way out, on its curve, have at the end of each of the lines [first, end) at least that line's level? Nothing is let
 * off: the level may have been cut to the hard margin already.
 */
bool meetsLevels(const AvoidLine & way, const AvoidLineArray & lines, const size_t first, const size_t end);

constexpr double STANDING_SPEED = 0.5;  // [m/s] who is slower stands

/**
 * @brief for whom does the vehicle wait in its lane, when the way out turns out to be unsafe just before it begins? For who moves: a car
 * that comes or overtakes has gone by soon. Who stands stays: the way has to be laid clear of them, and is not given up for them.
 * @param checked this cycle's safety check.
 * @param ahead, behind: who is asked for.
 */
std::optional<CollisionCheckDebug> getWaitedFor(const CollisionCheckDebugMap & checked, const bool ahead, const bool behind);

/**
 * @brief the safety check ends at the first one who makes the way unsafe: who moves comes first, else one who stands hides the car that
 * comes.
 */
void askWhoMovesFirst(std::vector<ExtendedPredictedObject> & objects);

/// can it drive off by itself?
bool isDriven(const PredictedObject & object);

/**
 * @brief a vehicle stood in the way of the pass and is about to drive off: who comes out of its place now? Who stands near it is asked
 * where they stand, like everybody else.
 * @return the first vehicle within `reach` of the place that moves; nullptr if there is none.
 */
const PredictedObject * getWhoDrivesOff(const PredictedObjects & objects, const Point & place, const double reach);

/// a point of the outline of a thing that stands there, along the lane, and what the vehicle keeps to it [m]
struct Flank
{
  double s{0.0};
  double l{0.0};
  bool on_right{true};  // it is passed on its left
  double hard{0.0};     // the least room (getLeastRoom)
  double whole{0.0};    // with the soft margin
};

/// what a finished way is short of, at every point of it [m]; 0 everywhere: it clears everything
struct Shortfall
{
  std::vector<double> hard;
  std::vector<double> whole;
};

/**
 * @brief the last question about a way, asked of what leaves the module: at every point of the finished path the vehicle's body stands
 * in the direction the path has there; how much of its margin to the things beside it is missing?
 * @param how far aside the finished path is at each of its points, and where these are from the vehicle [m].
 * @param first point asked for (the vehicle's own).
 */
Shortfall getShortfall(
  const std::vector<double> & levels, const std::vector<double> & arc, const size_t first, const std::vector<Flank> & flanks,
  const BehaviorPathPlannerParameters & vehicle);

/**
 * @brief a way lacks room at a place ahead: is that so far off that the vehicle can still be led clear of it by a way laid later? Asked from
 * where the vehicle is now: all of the move across has to fit in, not only the part that is missing at the end of it.
 * @param ahead [m] of the vehicle; now: how far aside it is; planned, registered: how far aside the two ways are at that place.
 * @param missing [m] there.
 * @param prepare [m] a way begins so far ahead at the earliest; sharpest: length [m] of the sharpest comfortable move across by as much [m].
 */
bool canBeRepaired(
  const double ahead, const double now, const double planned, const double registered, const double missing, const double prepare,
  const std::function<double(const double)> & sharpest);

/**
 * @brief does a line lead back from where the vehicle is aside? Also if it goes on across the lane's middle: between two things on both sides.
 * @param from, to: how far aside its ends are [m], + left.
 */
bool leadsBack(const double from, const double to);

/**
 * @brief a plan can be joined to the vehicle's motion in several ways (1: from a line it is on, 2: from rest, 3: in one curve to the first
 * level it needs, 4: the sideways motion stops first). They are asked in this order. One that is nearer to something than the way the vehicle
 * is on makes room for the next one, not for that way.
 * @param join lays the first of them from this number on that fits; gives back its number if it was refused as nearer.
 */
void askJoins(const std::function<std::optional<int>(const int)> & join);

/**
 * @brief is a new way worse than the one the vehicle is on? One that clears everything never is, also when it is nearer than the old
 * one. Else the nearest place counts at which one of them is shorter by more than the tolerance, of the hard margin first, and where that
 * is the same, of the whole one. What can still be repaired counts after all that cannot: the way is laid anew before the vehicle is there.
 * @param can_be_repaired at this point of the way, by so much [m] (canBeRepaired).
 */
bool isWorseWay(
  const Shortfall & planned, const Shortfall & registered, const double tolerance,
  const std::function<bool(const size_t, const double)> & can_be_repaired);

/**
 * @brief a pass is paused and the vehicle is to go back into its lane: is there a way back before the place it stops at? Asked like of
 * every way that leaves the module, over all of it: it is nowhere shorter of the margin to what stands there than staying as far aside as now.
 * @param now, to: how far aside [m], + left; over: length of the way back; until: the vehicle stops there [m].
 * @param somebody_comes: only the least room is asked for, for being in their way is worse. If somebody only waits in the vehicle's lane,
 * there is nothing to give up any of the margin for.
 * @param tolerance [m].
 */
bool isWayBackFree(
  const double now, const double to, const double over, const double until, const bool somebody_comes, const std::vector<double> & arc,
  const size_t first, const std::vector<Flank> & flanks, const BehaviorPathPlannerParameters & vehicle, const double tolerance);

/**
 * @brief a pass is paused for somebody who waits in the vehicle's own lane, and there is no way back into the lane before them: how far
 * aside does the vehicle wait?
 * @param now how far aside it is [m], out from the lane's middle.
 * @param planned the furthest the way it is on leads aside from here [m].
 * @param tolerance [m].
 * @return where it stays [m]; none if its way leads no further aside than it is: that one leads back past what stands on both sides, and is
 * driven as far as the vehicle comes.
 */
std::optional<double> getPausedAt(const double now, const double planned, const double tolerance);

/**
 * @brief a pass is paused: how far ahead is what the vehicle stops for [m]? What that is, is fixed when the pause begins. Looked up again it
 * would be the nearest thing: beside a wall the wall itself, which the vehicle is just passing.
 * @param in_lane the vehicle that waits in the vehicle's own lane, while there is one [m].
 * @param begun_for where the thing begins that the pause was begun for (map frame); nothing before that.
 * @param nearest target ahead [m].
 */
double getPausedFor(
  const std::vector<PathPointWithLaneId> & path, const Point & ego, const std::optional<double> & in_lane,
  const std::optional<Point> & begun_for, const double nearest);

/**
 * @brief what the way round somebody who stands is laid further out than the least room (getLeastRoom) [m]: it is laid on levels rounded
 * to quantize_size, and their edge moves from list to list. So the finished way still has the least room, which keepsRoomToWhoStands
 * asks for without any allowance.
 */
double getReserve(const std::shared_ptr<AvoidanceParameters> & parameters);

/**
 * @brief the people the way goes round get their least room and the reserve; where the road has not got that, no way is asked for. After
 * updateRoadShoulderDistance, which works out every target's margin anew.
 */
void keepReserve(
  ObjectDataArray & targets, const ObjectDataArray & gone_round, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters);

/// a place where something stands (map frame)
struct PlaceOutline
{
  Polygon2d hull;   // the convex hull of everything seen there
  Polygon2d first;  // of what was held there first: it stays, so the place does not wander along a kerb
};

/**
 * @brief is what is seen now (an outline) at a remembered place, and which part of it? Asked of the outline, never of its middle: a wall
 * of 20 m has its middle 10 m from its end.
 * @param first the first outline seen at the place: it does not move, so the place does not wander along a kerb.
 * @param reach how far from it belongs to the place [m].
 * @return the convex hull of `hull` and the part of the outline within reach of `first`; nothing if the outline does not come that near.
 */
std::optional<Polygon2d> joinPlace(const Polygon2d & hull, const Polygon2d & first, const Polygon2d & outline, const double reach);

/**
 * @brief the outline is seen at every place it comes to, not only at the first: a long wall is at the place of the wall and at that of the
 * block at its end. The hulls of these places are joined.
 * @return which places they are.
 */
std::vector<size_t> seeAtPlaces(const std::vector<PlaceOutline *> & places, const Polygon2d & outline, const double reach);

/**
 * @brief is all of the outline within reach of the first one seen at the place? What goes on further is a place of its own.
 */
bool isWithinPlace(const Polygon2d & first, const Polygon2d & outline, const double reach);

/**
 * @brief does the finished way keep the least room (getLeastRoom) to everybody it goes round and who stands? isWorseWay only compares two
 * ways; this is asked of the one that is driven, in every cycle. On which side they are is read off the way itself.
 * @param levels of the way at its points [m], + left.
 * @param arc of the same points from the vehicle [m].
 * @param first point asked for.
 */
bool keepsRoomToWhoStands(
  const std::vector<double> & levels, const std::vector<double> & arc, const size_t first, const ObjectDataArray & gone_round,
  LaneRuler & ruler, const BehaviorPathPlannerParameters & vehicle, const std::shared_ptr<AvoidanceParameters> & parameters);

/**
 * @brief a way back into the lane goes back before the next thing that stands on the side it comes from. The path shifter leads it
 * along its own curve, which moves aside most in its middle half (PathShifter::get_base_lengths_without_accel_limit).
 * @param from where it begins to go back [m].
 * @param shift it goes back from [m], + left.
 * @param nominal end of the way back [m].
 * @param shortest way back the vehicle can drive [m].
 * @param standing things on that side, by the way each needs: at `s` the vehicle must not be further aside than `l`.
 * @return end of the way back [m], the nominal one if nothing stands in it, the shortest one if that is not short enough.
 */
double getReturnEnd(
  const double from, const double shift, const double nominal_end, const double shortest,
  const std::vector<AlongPath> & limits);

/**
 * @brief the part of its length that a way of the path shifter has behind it where it is `across` (0 to 1) of its way across: it
 * moves aside most in its middle half (PathShifter::get_base_lengths_without_accel_limit).
 */
double getPartAlong(const double across);

/// the part of its way across (0 to 1) that a way of the path shifter has behind it after `along` (0 to 1) of its length
double getPartAcross(const double along);

/**
 * @brief where a way back may begin at the earliest: it still clears, on its curve, what is passed on the inner side.
 * @param earliest [m].
 * @param latest [m]: returned if it clears it from nowhere before.
 * @param shift it goes back from [m], as far aside is +.
 * @param passed for what is passed: until `s` the vehicle has to be `l` aside, as far aside is +.
 * @param end_of where a way back ends that begins there.
 */
double getReturnStart(
  const double earliest, const double latest, const double shift, const std::vector<AlongPath> & passed,
  const std::function<double(const double)> & end_of);

/// how a way out is laid [m]
struct WayOut
{
  double prepare{0.0};   // it begins so far ahead of the vehicle
  double nominal{0.0};   // so long it is where there is room
  double constant{0.0};  // it is at its full level so far before the thing begins (the vehicle's front and the margin to it)
};

/**
 * @brief where the way round a thing has to be at its full level. That is the thing's near end while the way fits before it. Is the
 * thing nearer than that, it is as late as the way clears all of the thing on its curve: a wall that began behind the vehicle and
 * comes across the lane from 6 to 10 m ahead asks for the full level 10 m ahead and for less before that; for the full one 6 m ahead
 * there is often no way at all. To clear is its whole avoid margin; its hard margin if the vehicle already has less than the whole one
 * beside it. For what the vehicle clears as it goes, or has not even the hard margin to, it is the near end.
 * The thing's own near end (ObjectData::longitudinal) is not touched: the stops before it are reckoned from that.
 * @param thing with longitudinal and length filled from its envelope.
 * @return [m] from the vehicle, on the same scale as ObjectData::longitudinal.
 */
double getFullLevelPlace(
  const ObjectData & object, const std::vector<AlongPath> & outline, const PathWithLaneId & path, const Point & ego_pos,
  const WayOut & way, const std::shared_ptr<const PlannerData> & planner_data,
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
// With a ruler a stored thing without a name is asked for by its place (isOnList), and not by its number. Is it lost while its number is
// on the list somewhere else, it gets one of its own. Returns the numbers of those put back.
std::vector<UUID> compensateLostTargetObjects(
  AvoidancePlanningData & data, ObjectDataArray & stored_objects,
  const std::shared_ptr<const PlannerData> & planner_data, const std::shared_ptr<AvoidanceParameters> & parameters,
  const std::shared_ptr<LaneRuler> & ruler = nullptr);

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

/// @param gone_round (getGoneRound): from the first cycle in which they move they are asked for, whatever lane they are in. While they
/// stand they are not asked for here but for their room (keepsRoomToWhoStands): this check stretches a thing beside the vehicle along
/// its heading, and the heading of somebody who stands means nothing
std::vector<ExtendedPredictedObject> getSafetyCheckTargetObjects(
  const AvoidancePlanningData & data, const std::shared_ptr<const PlannerData> & planner_data,
  const std::shared_ptr<AvoidanceParameters> & parameters, const bool has_left_shift,
  const bool has_right_shift, DebugData & debug, const ObjectDataArray & passed_along = {},
  const ObjectDataArray & gone_round = {});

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
