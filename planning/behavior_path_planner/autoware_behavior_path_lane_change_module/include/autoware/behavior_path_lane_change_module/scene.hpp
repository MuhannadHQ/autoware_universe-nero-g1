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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__SCENE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__SCENE_HPP_

#include "autoware/behavior_path_lane_change_module/base_class.hpp"
#include "autoware/behavior_path_lane_change_module/decision/across.hpp"
#include "autoware/behavior_path_lane_change_module/decision/change_phase.hpp"
#include "autoware/behavior_path_lane_change_module/decision/gap_decision.hpp"
#include "autoware/behavior_path_lane_change_module/decision/lane_frame.hpp"
#include "autoware/behavior_path_lane_change_module/decision/stop_place.hpp"
#include "autoware/behavior_path_lane_change_module/decision/way_past.hpp"
#include "autoware/behavior_path_lane_change_module/structs/change_memory.hpp"
#include "autoware/behavior_path_lane_change_module/structs/data.hpp"

#include <geometry_msgs/msg/pose_array.hpp>

#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner
{
using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebug;
using autoware::behavior_path_planner::utils::path_safety_checker::CollisionCheckDebugMap;
using autoware::behavior_path_planner::utils::path_safety_checker::ExtendedPredictedObject;
using autoware::behavior_path_planner::utils::path_safety_checker::
  PoseWithVelocityAndPolygonStamped;
using autoware::behavior_path_planner::utils::path_safety_checker::PoseWithVelocityStamped;
using autoware::behavior_path_planner::utils::path_safety_checker::PredictedPathWithPolygon;
using autoware::route_handler::Direction;
using autoware_internal_planning_msgs::msg::PathWithLaneId;
using geometry_msgs::msg::Point;
using geometry_msgs::msg::Pose;
using geometry_msgs::msg::Twist;
using lane_change::LanesPolygon;
using utils::path_safety_checker::ExtendedPredictedObjects;
using utils::path_safety_checker::RSSparams;

class NormalLaneChange : public LaneChangeBase
{
public:
  NormalLaneChange(
    const std::shared_ptr<LaneChangeParameters> & parameters, LaneChangeModuleType type,
    Direction direction);

  NormalLaneChange(const NormalLaneChange &) = delete;
  NormalLaneChange(NormalLaneChange &&) = delete;
  NormalLaneChange & operator=(const NormalLaneChange &) = delete;
  NormalLaneChange & operator=(NormalLaneChange &&) = delete;
  ~NormalLaneChange() override = default;

  void update_lanes(const bool is_approved) final;

  void update_transient_data(const bool is_approved) final;

  void update_filtered_objects() final;

  void observe_cars() final;
  /// The speed of `path` while the change waits (decision/wait_plan.hpp), wired in scene_wait.cpp.
  void plan_waiting_speed(PathWithLaneId & path);

  // which state the change is in (decision/change_phase.hpp), wired in scene_phase.cpp
  void begin_change();  ///< it is approved: call before its first plan
  /// Once per cycle while it runs, with the answers of this cycle.
  void update_running_phase();
  /// Once per cycle while it waits. Says why it is not due any more; empty while it is.
  std::string_view update_waiting_phase();
  /// Somebody else has driven the robot into the lane that a waiting change wants.
  [[nodiscard]] bool was_driven_into_target_lane() const;
  [[nodiscard]] const lane_change::decision::ChangePhase & phase() const { return phase_; }
  [[nodiscard]] bool is_in_own_lane() const { return !is_body_over_line(); }
  /// It ends ("cancel") or goes back ("abort"), and `gate` says so.
  void note_end(std::string_view what, std::string_view gate, bool is_waiting) const;
  void note_made() const;
  void note_drop();  ///< the planner manager took it out: past its last place it is missed
  /// The id of this instance in the log and in the decision trace.
  void set_attempt(std::string id) { attempt_ = std::move(id); }
  /// The change is over: another one to this side may draw the plan in this cycle.
  void leave_plan() const
  {
    if (drawn_time_ && memory_->running_time == drawn_time_) memory_->running_time.reset();
  }

  /// What this module puts out in this cycle: it is the plan, so the ramp may go on from it.
  void note_path(const PathWithLaneId & path) const;

  void share_memory(std::shared_ptr<lane_change::ChangeMemory> memory)
  {
    memory_ = std::move(memory);
  }

  void complete_decision_trace(bool waiting) const override;

  void updateLaneChangeStatus() override;

  std::pair<bool, bool> getSafePath(LaneChangePath & safe_path) const override;

  LaneChangePath getLaneChangePath() const override;

  BehaviorModuleOutput getTerminalLaneChangePath() const override;

  BehaviorModuleOutput generateOutput() override;

  void extendOutputDrivableArea(BehaviorModuleOutput & output) const override;

  void insert_stop_point(
    const lanelet::ConstLanelets & lanelets, PathWithLaneId & path,
    const bool is_waiting_approval = false) override;

  void insert_stop_point_on_current_lanes(
    PathWithLaneId & path, const bool is_waiting_approval = false);

  PathWithLaneId getReferencePath() const override;

  std::optional<PathWithLaneId> extendPath() override;

  void resetParameters() override;

  TurnSignalInfo updateOutputTurnSignal() const override;

  PathSafetyStatus isApprovedPathSafe() const override;

  /// The lamp was on for a change that has no path any more: the next one counts from its own
  /// start.
  void reset_signal_time() const { set_signal_activation_time(true); }

  /// Another change to the same side is due before the lane ends.
  /// [m], [rad] beside the centre of the new lane: the change is done
  [[nodiscard]] std::pair<double, double> finish_tolerance() const;
  [[nodiscard]] bool is_followed_by_change() const;

  /// It goes on waiting with lamp and lean although a junction is near.
  [[nodiscard]] bool stands_through_junction() const;
  /// This instance is new, but its change waited or ran a moment ago: it starts on that plan.
  [[nodiscard]] bool goes_on_waiting() const;
  // the last change before a turn (decision/angled_change.hpp), wired in scene_angled_change.cpp
  /// It started so late that it ends at an angle: no way back once the body moves.
  [[nodiscard]] bool is_committed_into_turn() const;

  // a change that is missed (scene_way_on.cpp)
  /// It was missed and the new route is there: the change is over. Also asks for that route.
  bool ends_with_new_route();
  /// Why the route wants no change from here, asked for the request and in every waiting cycle; empty
  /// when it does.
  std::string_view why_not_due(bool is_waiting);
  /// No lean to give back, or the next request goes on with it.
  [[nodiscard]] bool ends_at_once() const;
  [[nodiscard]] bool has_lean() const;
  /// The new route wants a change to the other side, and it may begin now.
  [[nodiscard]] bool is_due_to_other_side() const;
  [[nodiscard]] bool has_way_on() const;  ///< the change may be missed: the map has another route
  /// The place where the ego's lane leaves the route is so far away that a change to the left would
  /// only keep the robot out of the right lane (decision/start_zone.hpp), wired in
  /// scene_request.cpp.
  bool is_before_start_zone(bool is_waiting);
  bool hasFinishedLaneChange() const override;

  bool is_near_terminal() const final;

  bool isEgoOnPreparePhase() const override;

  bool isAbortState() const override;

  bool isLaneChangeRequired() override;

  bool isStoppedAtRedTrafficLight() const override;

  bool is_near_regulatory_element() const final;

  TurnSignalInfo get_current_turn_signal_info() const final;

protected:
  [[nodiscard]] double data_time() const;  ///< [s] of the odometry of this cycle

  // the last place to start (update_transient_data)
  std::shared_ptr<LaneChangeParameters> usual_parameters_;
  /// for a stretch too short for its changes
  std::shared_ptr<LaneChangeParameters> slow_parameters_;
  double borrowed_length_{0.0};  ///< [m] taken from the reserve behind the last place in this cycle
  void choose_changing_speed(bool is_approved);
  void start_later(bool is_approved);
  void use_reserve_in_short_stretch();
  [[nodiscard]] double length_to_borrow() const;
  /// Why the search found no path in this cycle.
  [[nodiscard]] lane_change::trace::Reason why_no_path() const;
  /// [m] a robot that stands so far past the last place can still start
  [[nodiscard]] double latest_start_after_last_place() const;

  // the last change before a turn may end at an angle
  struct AngledChange
  {
    bool is_on{false};            ///< in this cycle
    double later{0.0};            ///< [m] it may start so much later, known before it is on
    std::optional<bool> started;  ///< the running change started while it was on
    lanelet::Id turn{lanelet::InvalId};
  };
  AngledChange angled_;
  /// [m] the change may start so much later
  double later_start_if_angled(bool is_approved);
  [[nodiscard]] bool is_angled_into_turn() const;
  /// Nothing is there that would stop the robot while it stands across the line.
  [[nodiscard]] bool is_corner_clear() const;

  // the way straight on when the change is missed
  struct WayOn
  {
    lanelet::Id from{lanelet::InvalId};  ///< the ego's lane
    builtin_interfaces::msg::Time route{};
    bool exists{false};
    geometry_msgs::msg::PoseArray request{};  ///< for the mission planner
    lanelet::Id target{lanelet::InvalId};     ///< of the missed change
    std::optional<double> asked;              ///< [s] the last time
    std::optional<double> waits_since;        ///< [s] a car passes where the robot goes back to
  };
  WayOn way_on_;
  void update_way_on();
  [[nodiscard]] WayOn find_way_on(const lanelet::ConstLanelet & from) const;
  [[nodiscard]] double distance_from_lane_end_to_goal() const;
  bool waits_for_car_on_way_back();

  /// The next junction where its own lanes turn; nothing when the ego's lane is not known.
  [[nodiscard]] std::optional<lane_change::decision::TurnAhead> turn_ahead(
    Direction direction) const;
  [[nodiscard]] bool fits_before_junction(Direction direction, double length) const;
  /// [m] more than this to the last place says that there is none: nothing is due from this lane
  static constexpr double no_last_place = 1.0e5;
  [[nodiscard]] bool is_due_from_here() const;

  // where it stops (scene_stop_point.cpp)
  lane_change::decision::StopPlace stop_place_;
  /// [m] along `path`, where the approved change is finished
  [[nodiscard]] double end_of_change_on(const PathWithLaneId & path) const;
  /// [m] along `path`, the last place where the change after this one can begin
  [[nodiscard]] double last_place_for_next_on(const PathWithLaneId & path) const;
  /// `stop`, or where a comfortable braking ends when that is farther, up to `farthest`. All [m]
  /// along `path`.
  [[nodiscard]] double comfortable_stop(
    double stop, const PathWithLaneId & path, double farthest) const;
  /// `stop` for the waiting change and for the way back; one too near stays where it was put.
  double keep_stop(double stop, const PathWithLaneId & path, double lane_end);

  /// Each element of `lanes` gets the lanes that `before` had beside it on the side of the change.
  void keep_width_of(
    const std::vector<DrivableLanes> & before, std::vector<DrivableLanes> & lanes) const;

  /// The ego's lane along the route until it leaves it.
  struct WayOut
  {
    lanelet::Id from{lanelet::InvalId};  ///< the ego's lane
    builtin_interfaces::msg::Time route{};
    bool leaves_route{false};
    double beyond_ego_lane{0.0};  ///< [m] after the end of the ego's lane
    int changes_due{1};
    std::vector<lane_change::decision::Junction> junctions;
  };
  WayOut way_out_;
  void update_way_out(const lanelet::ConstLanelet & ego_lane);

  // may the waiting change start? wired in scene_approval.cpp
  struct PathSearch
  {
    std::optional<double> asked;       ///< [s] last cycle that wanted a path
    std::optional<double> safe_since;  ///< [s] every search since then found a safe path
    int skipped{0};                    ///< cycles since the last search
  };
  PathSearch path_search_;
  struct StandingCar
  {
    std::string id;
    double room;  ///< [m] between it and the body on the way
  };
  /// Something about the place, not the traffic, keeps the change from starting.
  [[nodiscard]] bool is_held_by_place();
  [[nodiscard]] std::vector<const ExtendedPredictedObject *> standing_cars_in_own_lanes(
    double max_speed) const;
  /// The path of the change comes too close to a car that stands in the ego's own lanes.
  [[nodiscard]] std::optional<StandingCar> standing_car_beside_path(
    const LaneChangePath & change, const std::vector<const ExtendedPredictedObject *> & cars) const;
  /// Taken back, the robot would drive onto a car parked in its own lane.
  [[nodiscard]] std::optional<StandingCar> parked_car_on_way_back() const;
  /// the path of the module before, without the lean this change writes into it
  std::vector<geometry_msgs::msg::Pose> path_before_lean_;

  [[nodiscard]] double ego_lateral() const;     // [m] from its lane's centre, + to the target lane
  [[nodiscard]] double body_over_line() const;  // [m] of the body over the line to the target lane
  /// From here on only the change itself can uncover a hidden lane: the lean is out, or the road
  /// ends.
  [[nodiscard]] bool may_feel_out() const;
  [[nodiscard]] bool is_body_over_line() const;       // the one definition of "over the line"
  [[nodiscard]] bool is_body_in_target_lane() const;  // with its whole width
  [[nodiscard]] double distance_to_line() const;  // [m] to drive until the body touches the line
  [[nodiscard]] bool is_judged_by_gap_decision(const std::string & id) const;
  /// Where an object is across the lanes, counted from the ego.
  [[nodiscard]] std::optional<lane_change::decision::Obstacle> place_across(
    const PredictedObject & object) const;
  /// A car standing beyond the target lane, with room for the change beside it.
  [[nodiscard]] bool stands_beside_change(const PredictedObject & object) const;
  /// behind the robot whose whole body is in the target lane, and able to follow it gently
  [[nodiscard]] bool is_follower_in_won_lane(const unique_identifier_msgs::msg::UUID & id) const;
  /// something standing, or no car, where a return over the line would go
  [[nodiscard]] std::optional<std::string> obstacle_on_way_back() const;
  void note_missed() const;                  ///< once per place, with what held it on the way there
  void note_approach(bool waiting) const;    ///< for the two above
  [[nodiscard]] bool drives_itself() const;  ///< autonomous mode, and Autoware has the control

  // one line in the log for every step, and what decided in this cycle (scene_log.cpp)
  std::string attempt_;
  std::optional<double> phase_since_;  ///< [s] it is in this phase, or stays
  /// of the last cycle that planned it
  mutable std::optional<builtin_interfaces::msg::Time> planned_route_;
  [[nodiscard]] lane_change::Moment moment() const;
  void tell(lane_change::Step step, const lane_change::trace::Reason & reason) const;
  void tell_wanted() const;
  void tell_approved() const;
  void tell_staying(bool stayed) const;  ///< it begins to stay across the lanes, or goes on
  void tell_missing_input() const;       ///< for a change that runs
  /// Why it goes back or ends, when `gate` says that it does. Never empty.
  [[nodiscard]] lane_change::trace::Reason end_reason(std::string_view gate) const;
  [[nodiscard]] lane_change::trace::Reason what_decides(bool is_waiting) const;
  void note_decision(const lane_change::trace::Reason & decides) const;
  [[nodiscard]] bool fits_way_back() const;  ///< before the own lane ends
  void update_target_frames();
  void look_back();  ///< how far the target lane behind is seen, for this cycle
  [[nodiscard]] bool is_view_short() const;
  lane_change::decision::Verdict decide_gap(lane_change::decision::Phase phase);

  lane_change::decision::ChangePhase phase_;
  lane_change::decision::Across across_question_;
  lane_change::decision::AcrossAnswer across_;  ///< of the last cycle of a running change
  void update_phase(const lane_change::decision::PhaseInput & now);
  /// The reason when the answer is a no.
  std::optional<lane_change::trace::Reason> answer_for_running(lane_change::decision::PhaseInput & now);
  lane_change::decision::AcrossAnswer ask_across();
  /// Inside its own lane the robot keeps the room of a waiting one to those that come past before
  /// it is at the line. Nothing when its way leaves them that room. `last` is the answer of the last
  /// cycle.
  [[nodiscard]] std::optional<lane_change::decision::AcrossAnswer> stay_for_passing(
    const std::vector<std::string> & lets_by, const lane_change::decision::AcrossAnswer & last) const;
  /// [m] across the lanes, so far ahead, when it finishes
  [[nodiscard]] double lateral_finishing(double ahead) const;
  /// Although the body is over the line, it could go back.
  [[nodiscard]] std::optional<lane_change::trace::Reason> what_closes_way_back() const;
  std::optional<lane_change::trace::Reason> way_back_closed_by_;  ///< in this cycle, over the line

  // the one sideways plan (scene_side_plan.cpp)
  void update_station();
  [[nodiscard]] bool is_recent(const std::optional<rclcpp::Time> & time) const;
  [[nodiscard]] bool is_beside(lane_change::SidePlan::Beside beside) const;
  /// [m] from the centre of the ego lane toward the target lane, whose centre is gap_lane_width_
  [[nodiscard]] double across(const geometry_msgs::msg::Point & point) const;
  [[nodiscard]] double across(const std::optional<lane_change::decision::LanePlace> & place) const;
  /// The plan of the last cycle at the ego, beside `path` or counted across the lanes.
  [[nodiscard]] lane_change::decision::SideState last_plan_beside(
    lane_change::SidePlan::Beside beside, const PathWithLaneId & path) const;
  /// Go on with the ramp, or start it on the last plan. True when it started.
  bool go_on_beside(lane_change::SidePlan::Beside beside, const PathWithLaneId & path);
  void draw_change(PathWithLaneId & path);  ///< a running change that does not go back
  void draw_across(PathWithLaneId & path, bool stays);
  [[nodiscard]] double side_move_end(const PathWithLaneId & path) const;  ///< [m] across
  /// [m] across: how far back it goes for the room of a car that passes, and to avoid a touch
  [[nodiscard]] double keeps_place(const PathWithLaneId & path) const;
  [[nodiscard]] std::optional<double> evades_to() const;
  /// The ramp when it stays and goes to `place`, out or back; without one the move that runs ends.
  [[nodiscard]] lane_change::decision::SideRamp staying_ramp(
    std::optional<double> place, bool firmly, const PathWithLaneId & path) const;
  /// The ramp when it finishes from here.
  [[nodiscard]] lane_change::decision::SideRamp finishing_ramp() const;
  /// [m] ahead of the ego: from there on the next change does not fit on `path` any more
  [[nodiscard]] double latest_start_of_next_on(const PathWithLaneId & path) const;
  void stop_while_staying(PathWithLaneId & path);
  /// No faster than `speed`, braking gently from the ego's own.
  void slow_down_to(double speed, PathWithLaneId & path) const;


  // the lean while a change waits (decision/lean.hpp, decision/side_ramp.hpp), wired in
  // scene_lean.cpp
  /// Writes the lean into the path of the module before, so that everything starts from there.
  void lean_while_waiting();
  [[nodiscard]] bool may_lean() const;
  [[nodiscard]] double beyond_line(const lanelet::BasicPoint2d & point) const;
  [[nodiscard]] double distance_to_own_line(const geometry_msgs::msg::Point & point) const;
  [[nodiscard]] std::vector<lane_change::decision::SideObject> objects_on_change_side() const;
  /// [m] to the place where the waiting robot stops at the latest
  [[nodiscard]] double distance_to_waiting_place() const;
  /// A change was given up before the line, and the robot is still farther out than its lean.
  [[nodiscard]] bool comes_back_to_lean() const;
  /// [m] to the place where it stops: there it is back at its lean, when a change was given up
  [[nodiscard]] double distance_to_waiting_stop() const;
  struct LeanRequest
  {
    double target{0.0};      // [m] from the path toward the target lane
    bool is_for_car{false};  // a car alongside limits it: firm limits
    double time_left{0.0};   // [s] until that car is alongside, 0 = now
  };
  /// Move the lean on by one cycle. Its offsets are read with lean_offset() afterwards.
  void update_lean(const PathWithLaneId & path, const LeanRequest & request);
  /// [m] the offset of the plan `distance` ahead of the ego
  [[nodiscard]] double lean_offset(double distance) const;
  // decision trace (utils/decision_trace.hpp): observe only, no decision reads what they write
  [[nodiscard]] lane_change::trace::Reason what_check_found(
    const CollisionCheckDebug & check) const;
  void note_checked_objects(const CollisionCheckDebugMap & checked) const;
  /// A path is refused: `what` and what the check found, about the object that lacks the most room.
  void note_refused_path(const std::string & what, const CollisionCheckDebugMap & checked) const;

  lanelet::ConstLanelets get_lane_change_lanes(const lanelet::ConstLanelets & current_lanes) const;

  TurnSignalInfo get_terminal_turn_signal_info() const final;

  lane_change::TargetObjects get_target_objects(
    const FilteredLanesObjects & filtered_objects,
    const lanelet::ConstLanelets & current_lanes) const;

  FilteredLanesObjects filter_objects() const;

  void filterOncomingObjects(PredictedObjects & objects) const;

  std::vector<LaneChangePhaseMetrics> get_prepare_metrics() const;
  lane_change::GentleShapes gentle_shapes(const double shift_length, const double velocity) const;
  std::vector<LaneChangePhaseMetrics> get_lane_changing_metrics(
    const PathWithLaneId & prep_segment, const LaneChangePhaseMetrics & prep_metrics,
    const double shift_length, const double dist_to_reg_element,
    lane_change::MetricsDebug & debug_metrics) const;

  /// The path a change starts from: the module before may stand on it, the change does not wait for
  /// that.
  PathWithLaneId path_without_stops() const;

  bool get_lane_change_paths(LaneChangePaths & candidate_paths) const;

  bool get_path_using_frenet(
    const PathWithLaneId & approach, const std::vector<LaneChangePhaseMetrics> & prepare_metrics,
    lane_change::CandidateCheck & shared, const std::vector<std::vector<int64_t>> & sorted_lane_ids,
    LaneChangePaths & candidate_paths) const;

  bool get_path_using_path_shifter(
    const PathWithLaneId & approach, const std::vector<LaneChangePhaseMetrics> & prepare_metrics,
    lane_change::CandidateCheck & shared, const std::vector<std::vector<int64_t>> & sorted_lane_ids,
    LaneChangePaths & candidate_paths) const;

  /// [m] The room that a path which is chosen has to leave something that stands. The margin says how
  /// near a path may bring the robot: where a vehicle is nearer already, the path may not bring the
  /// robot nearer still.
  double room_to_leave(const ExtendedPredictedObject & object) const;

  /// Something stands beside the path of the change with less than the margin.
  bool passes_standing_object_closely(const LaneChangePath & path) const;
  std::vector<lane_change::StandingObject> standing_objects_to_pass() const;
  bool passes_closely(
    const LaneChangePath & change, const std::vector<lane_change::StandingObject> & passed) const;

  /// `shared`: what the candidates of one search have in common.
  bool check_candidate_path_safety(
    const LaneChangePath & candidate_path, lane_change::CandidateCheck & shared) const;

  /// Who starts has to be able to go on: the question of the running change, asked before the go
  /// about the whole path, with what follows the change.
  bool may_go_on_along(const LaneChangePath & change, lane_change::CandidateCheck & shared) const;
  bool covers_prepare_phase(lane_change::CandidateCheck & shared) const;

  /// The robot drives on along the path of a change from where it is: does it stay clear?
  PathSafetyStatus check_drive_on(
    const LaneChangePath & path, const lane_change::TargetObjects & target_objects,
    CollisionCheckDebugMap & debug_data, bool first_is_enough, bool is_check_prepare_phase) const;

  std::optional<PathWithLaneId> compute_terminal_lane_change_path() const;

  bool isValidPath(const PathWithLaneId & path) const override;

  PathSafetyStatus isLaneChangePathSafe(
    const LaneChangePath & lane_change_path,
    const std::vector<std::vector<PoseWithVelocityStamped>> & ego_predicted_paths,
    const lane_change::TargetObjects & collision_check_objects,
    const utils::path_safety_checker::RSSparams & rss_params, double prepare_time,
    CollisionCheckDebugMap & debug_data, bool is_approved = false,
    bool first_is_enough = true) const;
  /// `is_check_prepare_phase`: the answer of check_prepare_phase() in this cycle.
  PathSafetyStatus isLaneChangePathSafe(
    const LaneChangePath & lane_change_path,
    const std::vector<std::vector<PoseWithVelocityStamped>> & ego_predicted_paths,
    const lane_change::TargetObjects & collision_check_objects,
    const utils::path_safety_checker::RSSparams & rss_params, double prepare_time,
    CollisionCheckDebugMap & debug_data, bool is_approved, bool first_is_enough,
    bool is_check_prepare_phase) const;

  /// A car or something larger. People, bicycles, motorcycles and unknown objects never count as it.
  bool is_vehicle_with_a_box(const ExtendedPredictedObject & object) const;
  bool is_standing_vehicle(const ExtendedPredictedObject & object) const;

  /// It stands, or it creeps on in the direction in which the change ends.
  bool is_slow_vehicle_ahead(
    const ExtendedPredictedObject & object, const lane_change::decision::Body & end) const;

  /// Does the change come too close to a slow vehicle that it does not pass: beside it, before the
  /// change ends, or because the robot could not stop behind it any more? Nothing for everybody
  /// else.
  std::optional<bool> ends_closely_behind(
    const ExtendedPredictedObject & object, const std::vector<lane_change::decision::Body> & way,
    bool is_approved, CollisionCheckDebugMap & debug_data) const;

  /// Does the robot's body come too close to a vehicle that stands and that the change passes?
  /// Nothing when it does not pass it (ends_closely_behind).
  std::optional<bool> passes_standing_vehicle_closely(
    const ExtendedPredictedObject & object, const std::vector<lane_change::decision::Body> & way,
    bool is_approved, CollisionCheckDebugMap & debug_data) const;

  /// The vehicles that stand and that the path of the running change passes with its room.
  std::vector<std::string> standing_vehicles_passed_with_room() const;

  bool is_colliding(
    const LaneChangePath & lane_change_path, const ExtendedPredictedObject & obj,
    const std::vector<PoseWithVelocityStamped> & ego_predicted_path,
    const RSSparams & selected_rss_param, const bool check_prepare_phase, double prepare_time,
    CollisionCheckDebugMap & debug_data) const;

  double get_max_velocity_for_safety_check() const;

  bool is_ego_stuck() const;

  bool check_prepare_phase() const;

  void set_stop_pose(
    const double arc_length_to_stop_pose, PathWithLaneId & path, const std::string & reason = "");

  void updateStopTime();

  double getStopTime() const { return stop_time_; }

  const lanelet::ConstLanelets & get_target_lanes() const
  {
    return common_data_ptr_->lanes_ptr->target;
  }

  void update_dist_from_intersection();

  // why a standing vehicle refuses a path (CollisionCheckDebug::unsafe_reason): there
  // inter_vehicle_distance is the room that is left, rss_longitudinal the one that is needed
  static constexpr auto close_in_front_of_standing = "close in front of a standing vehicle";
  static constexpr auto close_beside_standing = "close beside a standing vehicle";
  static constexpr auto close_behind_slow = "close behind a slow vehicle";

  std::vector<PathPointWithLaneId> path_after_intersection_;
  double stop_time_{0.0};

  std::vector<lanelet::Id> target_frame_ids_;
  std::vector<lane_change::decision::LaneFrame> target_frames_;  // one for each way into it
  std::vector<lane_change::decision::LaneFrame> target_ways_;    // those that lead past the robot
  std::optional<lane_change::decision::LanePlace> ego_place_;    // in the target frame
  double gap_lane_width_{3.0};
  std::optional<lane_change::decision::RearView> rear_view_;
  double needed_view_{0.0};
  std::shared_ptr<lane_change::ChangeMemory> memory_{std::make_shared<lane_change::ChangeMemory>()};
  std::optional<lane_change::trace::Reason> end_reason_;
  std::optional<rclcpp::Time> drawn_time_;  // the last cycle whose plan is of this change
};
}  // namespace autoware::behavior_path_planner
#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__SCENE_HPP_
