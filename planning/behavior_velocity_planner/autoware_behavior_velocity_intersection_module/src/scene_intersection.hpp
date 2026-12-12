// Copyright 2020 Tier IV, Inc.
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

#ifndef SCENE_INTERSECTION_HPP_
#define SCENE_INTERSECTION_HPP_

#include "decision_result.hpp"
#include "interpolated_path_info.hpp"
#include "intersection_lanelets.hpp"
#include "intersection_stoplines.hpp"
#include "nero_yield_intent.hpp"  // NERO_IX_YIELD_INTENT (Was)
#include "nero_sliver.hpp"  // NERO_IX_SLIVER (Lanes)
#include "object_manager.hpp"
#include "result.hpp"

#include <autoware/behavior_velocity_planner_common/utilization/state_machine.hpp>
#include <autoware/behavior_velocity_rtc_interface/scene_module_interface_with_rtc.hpp>
#include <autoware/motion_utils/marker/virtual_wall_marker_creator.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>  // NERO_IX_PRIORITY_NO_EXIT
#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_debug_msgs/msg/float64_multi_array_stamped.hpp>
#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>

#include <lanelet2_core/Forward.h>
#include <lanelet2_core/primitives/LineString.h>
#include <lanelet2_routing/Forward.h>

#include <map>
#include <array>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace autoware::behavior_velocity_planner
{

//! Nero c3: map key of an object uuid (raw 16 bytes)
inline std::string uuidKey(const unique_identifier_msgs::msg::UUID & uuid)
{
  return std::string(uuid.uuid.begin(), uuid.uuid.end());
}

class IntersectionModule : public SceneModuleInterfaceWithRTC
{
public:
  struct PlannerParam
  {
    struct Common
    {
      double attention_area_length;
      double attention_area_margin;
      double attention_area_angle_threshold;
      bool use_intersection_area;
      double default_stopline_margin;
      double stopline_overshoot_margin;
      double path_interpolation_ds;
      double max_accel;
      double max_jerk;
      double delay_response_time;
      bool enable_pass_judge_before_default_stopline;
    } common;

    struct TurnDirection
    {
      bool left;
      bool right;
      bool straight;
    };

    struct TargetType
    {
      bool car;
      bool bus;
      bool truck;
      bool trailer;
      bool motorcycle;
      bool bicycle;
      bool unknown;
    };

    struct StuckVehicle
    {
      TargetType target_type;
      TurnDirection turn_direction;
      bool use_stuck_stopline;
      double stuck_vehicle_detect_dist;
      double stuck_vehicle_velocity_threshold;
      bool disable_against_private_lane;
    } stuck_vehicle;

    struct YieldStuck
    {
      TargetType target_type;
      TurnDirection turn_direction;
      double distance_threshold;
    } yield_stuck;

    struct CollisionDetection
    {
      bool consider_wrong_direction_vehicle;
      double collision_detection_hold_time;
      double min_predicted_path_confidence;
      //! junction-yield 10-11 (port of autoware_universe#11774, param-gated, default false = stock):
      //! cut the predicted paths at passing_time + collision_start_margin_time instead of passing_time
      bool cut_predicted_path_with_start_margin{false};
      TargetType target_type;
      struct VelocityProfile
      {
        bool use_upstream;
        double minimum_upstream_velocity;
        double default_velocity;
        double minimum_default_velocity;
        //! junction-yield 10-11 (param-gated, 0 = stock): below 0.5 m/s model the ego pulling away from rest,
        //! v(s) = min(sqrt(v0^2 + 2 a s), raw path velocity), after a start delay when standing (< 0.1 m/s)
        double standstill_start_acceleration{0.0};
        double standstill_start_delay{0.0};
      } velocity_profile;
      struct FullyPrioritized
      {
        double collision_start_margin_time;
        double collision_end_margin_time;
      } fully_prioritized;
      struct PartiallyPrioritized
      {
        double collision_start_margin_time;
        double collision_end_margin_time;
      } partially_prioritized;
      struct NotPrioritized
      {
        double collision_start_margin_time;
        double collision_end_margin_time;
      } not_prioritized;
      struct YieldOnGreeTrafficLight
      {
        double distance_to_assigned_lanelet_start;
        double duration;
        double object_dist_to_stopline;
      } yield_on_green_traffic_light;
      struct IgnoreOnAmberTrafficLight
      {
        struct ObjectExpectedDeceleration
        {
          double car;
          double bike;
        } object_expected_deceleration;
      } ignore_on_amber_traffic_light;
      struct IgnoreOnRedTrafficLight
      {
        double object_margin_to_path;
      } ignore_on_red_traffic_light;
      struct AvoidCollisionByAcceleration
      {
        double object_time_margin_to_collision_point;
      } avoid_collision_by_acceleration;
      // Nero c3: UNKNOWN target filter. Only used when target_type.unknown is true. When enable is
      // false (default), every UNKNOWN object is a target, as in stock/c2.
      struct UnknownFilter
      {
        bool enable{false};
        double min_area{2.0};      //!< [m^2] footprint area that makes an UNKNOWN a target
        double min_speed{1.0};     //!< [m/s] OR: absolute speed held ...
        double min_duration{0.5};  //!< [s]   ... continuously for at least this long
      } unknown_filter;
      // Nero c3: keep watching wrong-way vehicles on ego's own lane ahead (assigned lanelet and
      // its following = exit lane) after the pass judge line. Off by default (= c2 behaviour).
      struct WrongWayWatch
      {
        bool enable{false};
        double max_decel{2.5};           //!< [m/s^2] stop only if ego can stop this gently
        double min_speed{1.0};           //!< [m/s] object speed below this is never "wrong-way"
        double prediction_horizon{5.0};  //!< [s] min horizon of the wrong-way collision check
      } wrong_way_watch;
    } collision_detection;

    struct Occlusion
    {
      bool enable;
      double occlusion_attention_area_length;
      int free_space_max;
      int occupied_min;
      double denoise_kernel;
      double attention_lane_crop_curvature_threshold;
      double attention_lane_curvature_calculation_ds;
      struct CreepDuringPeeking
      {
        bool enable;
        double creep_velocity;
      } creep_during_peeking;
      double peeking_offset;
      double occlusion_required_clearance_distance;
      std::vector<double> possible_object_bbox;
      double ignore_parked_vehicle_speed_threshold;
      double occlusion_detection_hold_time;
      double temporal_stop_time_before_peeking;
      bool temporal_stop_before_attention_area;
      double creep_velocity_without_traffic_light;
      double static_occlusion_with_traffic_light_timeout;
    } occlusion;

    struct Debug
    {
      std::vector<int64_t> ttc;
    } debug;
  };

  //! occlusion is not detected
  struct NotOccluded
  {
    double best_clearance_distance{-1.0};
  };
  //! occlusion is not caused by dynamic objects
  struct StaticallyOccluded
  {
    double best_clearance_distance{0.0};
  };
  //! occlusion is caused by dynamic objects
  struct DynamicallyOccluded
  {
    double best_clearance_distance{0.0};
  };
  //! actual occlusion does not exist, only disapproved by RTC
  using RTCOccluded = std::monostate;
  using OcclusionType =
    std::variant<NotOccluded, StaticallyOccluded, DynamicallyOccluded, RTCOccluded>;

  struct DebugData
  {
    std::optional<geometry_msgs::msg::Pose> collision_stop_wall_pose{std::nullopt};
    std::optional<geometry_msgs::msg::Pose> occlusion_stop_wall_pose{std::nullopt};
    std::optional<geometry_msgs::msg::Pose> occlusion_first_stop_wall_pose{std::nullopt};
    std::optional<geometry_msgs::msg::Pose> first_pass_judge_wall_pose{std::nullopt};
    std::optional<geometry_msgs::msg::Pose> second_pass_judge_wall_pose{std::nullopt};
    bool passed_first_pass_judge{false};
    bool passed_second_pass_judge{false};
    std::optional<geometry_msgs::msg::Pose> absence_traffic_light_creep_wall{std::nullopt};
    std::optional<geometry_msgs::msg::Pose> too_late_stop_wall_pose{std::nullopt};

    std::optional<std::vector<lanelet::CompoundPolygon3d>> attention_area{std::nullopt};
    std::optional<std::vector<lanelet::CompoundPolygon3d>> occlusion_attention_area{std::nullopt};
    std::optional<std::vector<lanelet::CompoundPolygon3d>> adjacent_area{std::nullopt};
    std::optional<lanelet::CompoundPolygon3d> first_attention_area{std::nullopt};
    std::optional<lanelet::CompoundPolygon3d> second_attention_area{std::nullopt};
    std::optional<lanelet::CompoundPolygon3d> ego_lane{std::nullopt};
    std::optional<geometry_msgs::msg::Polygon> stuck_vehicle_detect_area{std::nullopt};
    std::optional<std::vector<lanelet::CompoundPolygon3d>> yield_stuck_detect_area{std::nullopt};

    std::optional<geometry_msgs::msg::Polygon> candidate_collision_ego_lane_polygon{std::nullopt};
    autoware_perception_msgs::msg::PredictedObjects safe_under_traffic_control_targets;
    autoware_perception_msgs::msg::PredictedObjects unsafe_targets;
    autoware_perception_msgs::msg::PredictedObjects misjudge_targets;
    autoware_perception_msgs::msg::PredictedObjects too_late_detect_targets;
    autoware_perception_msgs::msg::PredictedObjects stuck_targets;
    autoware_perception_msgs::msg::PredictedObjects yield_stuck_targets;
    autoware_perception_msgs::msg::PredictedObjects parked_targets;
    std::vector<geometry_msgs::msg::Polygon> occlusion_polygons;
    std::optional<std::pair<geometry_msgs::msg::Point, geometry_msgs::msg::Point>>
      nearest_occlusion_projection{std::nullopt};
    std::optional<
      std::tuple<geometry_msgs::msg::Point, geometry_msgs::msg::Point, geometry_msgs::msg::Point>>
      nearest_occlusion_triangle{std::nullopt};
    bool static_occlusion{false};
    std::optional<double> static_occlusion_with_traffic_light_timeout{std::nullopt};

    std::optional<std::tuple<geometry_msgs::msg::Pose, lanelet::ConstPoint3d, lanelet::Id, uint8_t>>
      traffic_light_observation{std::nullopt};
  };

  struct InternalDebugData
  {
    double distance{0.0};
    std::string decision_type{};
    std::optional<TrafficSignalStamped> tl_observation{std::nullopt};
  };

  using TimeDistanceArray = std::vector<std::pair<double /* time*/, double /* distance*/>>;

  /**
   * @brief categorize traffic light priority
   */
  enum class TrafficPrioritizedLevel {
    //! The target lane's traffic signal is red or the ego's traffic signal has an arrow.
    FULLY_PRIORITIZED = 0,
    //! The target lane's traffic signal is amber
    PARTIALLY_PRIORITIZED,
    //! The target lane's traffic signal is green
    NOT_PRIORITIZED
  };
  /** @} */

  /**
   * @brief
   */
  struct PassJudgeStatus
  {
    //! true if ego is over the 1st pass judge line
    const bool is_over_1st_pass_judge;

    //! true if second_attention_lane exists and ego is over the 2nd pass judge line
    const std::optional<bool> is_over_2nd_pass_judge;

    //! true only when ego passed 1st pass judge line safely for the first time
    const bool safely_passed_1st_judge_line;

    //! true only when ego passed 2nd pass judge line safely for the first time
    const bool safely_passed_2nd_judge_line;
  };

  /**
   * @brief
   */
  struct CollisionStatus
  {
    enum BlameType {
      BLAME_AT_FIRST_PASS_JUDGE,
      BLAME_AT_SECOND_PASS_JUDGE,
    };
    const bool collision_detected;
    const CollisionInterval::LanePosition collision_position;
    const std::vector<std::pair<BlameType, std::shared_ptr<ObjectInfo>>> too_late_detect_objects;
    const std::vector<std::pair<BlameType, std::shared_ptr<ObjectInfo>>> misjudge_objects;
  };

  IntersectionModule(
    const int64_t module_id, const int64_t lane_id, std::shared_ptr<const PlannerData> planner_data,
    const PlannerParam & planner_param, const std::set<lanelet::Id> & associative_ids,
    const std::string & turn_direction, const bool has_traffic_light, rclcpp::Node & node,
    const rclcpp::Logger logger, const rclcpp::Clock::SharedPtr clock,
    const std::shared_ptr<autoware_utils::TimeKeeper> time_keeper,
    const std::shared_ptr<planning_factor_interface::PlanningFactorInterface>
      planning_factor_interface);

  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup primary-function [fn] primary functions
   * the entrypoint of this module is modifyPathVelocity() function that calculates safety decision
   * of latest context and send it to RTC and then react to RTC approval. The reaction to RTC
   * approval may not be based on the latest decision of this module depending on the auto-mode
   * configuration. For module side it is not visible if the module is operating in auto-mode or
   * manual-module. At first, initializeRTCStatus() is called to reset the safety value of
   * INTERSECTION and INTERSECTION_OCCLUSION. Then modifyPathVelocityDetail() is called to analyze
   * the context. Then prepareRTCStatus() is called to set the safety value of INTERSECTION and
   * INTERSECTION_OCCLUSION.
   * @{
   */
  bool modifyPathVelocity(PathWithLaneId * path) override;
  /** @}*/

  visualization_msgs::msg::MarkerArray createDebugMarkerArray() override;
  autoware::motion_utils::VirtualWalls createVirtualWalls() override;

  const std::set<lanelet::Id> & getAssociativeIds() const { return associative_ids_; }

  UUID getOcclusionUUID() const { return occlusion_uuid_; }
  bool getOcclusionSafety() const { return occlusion_safety_; }
  double getOcclusionDistance() const { return occlusion_stop_distance_; }
  void setOcclusionActivation(const bool activation) { occlusion_activated_ = activation; }
  bool isOcclusionFirstStopRequired() const { return occlusion_first_stop_required_; }
  InternalDebugData & getInternalDebugData() const { return internal_debug_data_; }

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup const-variables [var] const variables
   * following variables are unique to this intersection lanelet or to this module
   * @{
   */

  const PlannerParam planner_param_;

  //! lanelet of this intersection
  const lanelet::Id lane_id_;

  //! associative(sibling) lanelets ids
  const std::set<lanelet::Id> associative_ids_;

  //! NERO_IX_SIGHT (leftsight, 2026-10-27): see scene_intersection_occlusion.cpp (neroSightUpdate)
  struct NeroSightTrack
  {
    double d{0.0};                                //! nearest distance along the attention lanes [m]
    double v{0.0};                                //! approach speed toward the conflict [m/s]
    int misses{0};                                //! cycles without a measurement
    std::deque<std::pair<double, double>> hist;   //! (time [s], d)
    double hit_last{-1e9};                        //! NERO_IX_SIGHT_EVIDENCE: newest grid message that hit its blob
    int hit_msgs{0};                              //! NERO_IX_SIGHT_EVIDENCE: grid messages that hit its blob
    double meas_d0{0.0};                          //! NERO_IX_SIGHT_EVIDENCE: measured distance / time / speed at birth
    double meas_t0{0.0};
    double v_born{0.0};
    bool adv_checked{false};
  };
  struct NeroSightStatus
  {
    bool in_scope{false};
    bool unsafe{false};                           //! an unexplained approaching blob within reach
    bool can_stop_short{true};                    //! ego stands or can still stop before the first attention lane
    double arrival{std::numeric_limits<double>::infinity()};  //! the blob's time to the conflict [s]
    double ego_enter{0.0};                        //! ego's time to enter the first attention lane [s]
    double ego_clear{0.0};                        //! ego's time to leave the first attention lane [s]
    double d_exit{0.0};                           //! path length from ego to where it has left that lane [m]
    std::string report;
  };
  std::optional<bool> nero_sight_scope_{std::nullopt};
  std::vector<NeroSightTrack> nero_sight_tracks_;
  double nero_sight_last_t_{-1.0};
  //! ego stood at its line with its footprint clear of the first attention area
  bool nero_sight_stood_clear_{false};
  NeroSightStatus nero_sight_;
  //! published objects' boxes swept back along their velocity (outline points), by uuid, with the time last seen
  std::map<std::string, std::pair<double, std::vector<std::pair<double, double>>>> nero_sight_explained_;
  //! NERO_IX_SIGHT_EVIDENCE (intersections-2, SIGHTPH): the grid history of every division point the sight rule samples
  struct NeroSightPointHist
  {
    int last_v{-1};        //! cell value at the previous grid message
    double hit_t{-1e9};    //! stamp of the last grid message in which the lidar hit the cell (not decaying)
    double moving_t{-1e9}; //! stamp of the last grid message in which the cell lay under a MOVING published object
    std::array<double, 24> t{};       //! ring: grid stamps
    std::array<uint8_t, 24> occ{};    //! ring: occupied (hit or remembered), no moving published object over it for 2 s
    uint8_t head{0};
    uint8_t n{0};
  };
  std::vector<std::vector<NeroSightPointHist>> nero_sight_ev_hist_;
  double nero_sight_ev_stamp_{-1.0};
  double nero_sight_ev_log_t_{-1.0};
  //! speed of each remembered explaining object (same keys as nero_sight_explained_)
  std::map<std::string, double> nero_sight_explained_v_;

  //! NERO_IX_CROSSING_HOLD (crosshold, 2026-10-28): see scene_intersection_nero_crossing.cpp (neroCrossingHold)
  struct NeroCrossingCause
  {
    std::string id;
    std::string cls;
    double v{0.0};    //! the object's speed [m/s]
    double t{0.0};    //! ego's time in its passage where the gap is short [s]
    double tau{0.0};  //! the object's time there [s]
    double s{0.0};    //! ego's arc length there [m]
    double gap{0.0};  //! the footprint gap there [m]
  };
  void neroCrossingHold(PathWithLaneId * path);

  // NERO_IX_STOP_WHY (stops-2, QUEUE JXFOLLOW-1123): log only. A behavior_velocity module logs through a CHILD logger,
  // which Humble never publishes to /rosout, so no dashboard capture ever named what a junction stop was for. With the
  // switch, a stop-type decision writes ONE line through the node's own logger (it reaches /rosout and the captures) at
  // its onset, when its kind or first target changes, and once per second while it holds: the decision, ego's speed and
  // every UNSAFE attention object (id, class, where it is from ego, speed, heading, its passage interval).
  void neroStopLog(const DecisionResult & decision);
  std::string nero_stoplog_key_{};
  double nero_stoplog_t0_{0.0};
  double nero_stoplog_last_{-1e9};
  //! NERO_IX_CROSSING_HOLD_CREEP (latecrosser, 2026-10-31): see
  //! scene_intersection_nero_latecross.cpp; caps the path's speed from ego to the creep depth once
  //! the crossing hold held ego (s_line = base_link arc length to the stop line)
  void neroCrossingCreep(PathWithLaneId * path, double s_line, double nose_past, double v0);
  bool nero_xc_armed_{false};
  bool nero_xc_stood_{false};  //! ego stood since the creep was armed (the cap starts there)
  double nero_xc_since_{0.0};
  //! NERO_IX_CROSSING_HOLD_CREEP's probe (3rd field 1): while ego stands held with the creep armed,
  //! every 2nd cycle the crossing hold judges the car's own departure (no cap); when the probes are
  //! clear while the capped cycles hold, the creep is dropped for this departure
  bool nero_xc_track_{false};    //! last cycle's result is read this cycle
  bool nero_xc_probe_{false};    //! last tracked cycle was a probe
  bool nero_xc_held_{false};     //! the last capped tracked cycle had a conflict
  bool nero_xc_dropped_{false};  //! the creep was dropped (until the hold lets ego go)
  int nero_xc_clear_{0};         //! probes in a row clear while the capped cycles held
  double nero_xc_lc_{-1e9};      //! nero_xh_last_conflict_ when the tracked cycle began
  //! NERO_IX_CROSSING_HOLD_VANISHED (latecrosser): the objects the crossing hold judges this cycle
  //! = the planner's, plus moving vehicles that vanished next to ego's way, carried on at their
  //! last velocity for a short time
  const std::vector<autoware_perception_msgs::msg::PredictedObject> & neroCrossingObjects(
    const PathWithLaneId & path, double s_end);
  struct NeroVanished
  {
    double t_last{0.0};  //! objects stamp of its last report
    bool ghost{false};   //! vanished inside the conflict: judged as moving on
    bool logged{false};
    autoware_perception_msgs::msg::PredictedObject last;
  };
  std::map<std::string, NeroVanished> nero_xv_;
  std::vector<autoware_perception_msgs::msg::PredictedObject> nero_xv_objects_;
  //! NERO_IX_CROSSING_HOLD_AGAIN_COMMIT (latecrosser): a moving ego committed for a vehicle that
  //! moved again after it let ego go is not stopped for it inside its way (the stop of this cycle
  //! is dropped); gap_go / gap_stop < 0: committed in an earlier cycle
  void neroAgainCommit(
    std::optional<NeroCrossingCause> & conflict, const std::string & id, double v0,
    double nose_past, double gap_go, double gap_stop);
  bool nero_xa_held_at_start_{false};  //! nero_xh_again_held_ when this cycle's object loop began
  std::map<std::string, double> nero_xa_logged_;
  bool nero_xh_holding_{false};
  bool nero_xh_scope_logged_{false};
  double nero_xh_last_conflict_{-1e9};
  double nero_xh_hold_since_{0.0};
  NeroCrossingCause nero_xh_cause_;
  //! objects ego went on for (stopping would have left it closer to them), by uuidKey(); cleared when ego stands
  std::set<std::string> nero_xh_committed_;
  //! speed history of the target objects, uuidKey() -> (objects stamp, speed)
  std::map<std::string, std::deque<std::pair<double, double>>> nero_xh_vhist_;
  //! NERO_IX_CROSSING_HOLD_STOOD (besidebus, 2026-10-30): the labelled vehicles beside ego's approach, uuidKey() -> their
  //! samples (objects stamp, centre, yaw, length, speed, velocity direction in the object frame), each one's current run
  //! of reports >= v_min (start, counted, logged, cycles in a row beyond its noise, this cycle's verdict), the path's pose
  //! at the stop line and the vehicles logged as no slow mover (their box changed its shape, its ends did not move)
  struct NeroStoodSample
  {
    double t, x, y, yaw, l, v, vdir;
  };
  struct NeroStoodState
  {
    double run_t{-1.0};
    bool counted{false};
    bool logged{false};
    int beyond{0};
    double cyc_t{-1.0};
    bool cyc_quiet{false};
  };
  struct NeroStoodFrame
  {
    double x, y, yaw;
  };
  std::map<std::string, std::deque<NeroStoodSample>> nero_xh_stood_hist_;
  std::map<std::string, NeroStoodState> nero_xh_stood_state_;
  std::optional<NeroStoodFrame> nero_xh_stood_frame_;
  std::set<std::string> nero_xh_stood_shape_;
  bool nero_xh_stood_logged_{false};
  //! position history of slow vehicles, uuidKey() -> (objects stamp, x, y)
  std::map<std::string, std::deque<std::tuple<double, double, double>>> nero_xh_phist_;
  //! NERO_IX_CROSSING_HOLD_YIELD (crosswait, 2026-10-29): objects stamp since which ego stands in the hold zone (< 0:
  //! it moves / is out of the zone)
  double nero_xh_ego_stand_since_{-1.0};
  //! vehicles the slow-mover wait let ego go for (behind / stood), and those that moved toward ego's way again
  std::set<std::string> nero_xh_letgo_, nero_xh_revoked_;
  //! where a moving ego stops for a vehicle that no longer lets it go (latched while it stops)
  std::optional<geometry_msgs::msg::Point> nero_xh_again_stop_;
  //! ego is stopping / held for such a vehicle (the decision stands until the hold ends)
  bool nero_xh_again_held_{false};
  //! NERO_IX_CROSSING_HOLD_FOLLOWER (followturn, 2026-10-30): where ego drove since it came into the hold zone (x, y;
  //! a point every 0.5 m), ego's yaw at the first one, and the vehicles kept as followers by this switch alone
  //! (uuidKey() -> short id; logged when they become one and when they stop being one)
  std::vector<std::pair<double, double>> nero_xh_trail_;
  double nero_xh_trail_yaw0_{0.0};
  std::map<std::string, std::string> nero_xh_followers_;

  //! turn_direction of this lane
  const std::string turn_direction_;

  //! flag if this intersection is traffic controlled
  const bool has_traffic_light_;

  //! RTC uuid for INTERSECTION_OCCLUSION
  const UUID occlusion_uuid_;
  /** @}*/

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup semi-const-variables [var] semi-const variables
   * following variables are immutable once initialized
   * @{
   */

  //! cache IntersectionLanelets struct
  std::optional<IntersectionLanelets> intersection_lanelets_{std::nullopt};

  //! cache discretized occlusion detection lanelets
  std::optional<std::vector<lanelet::ConstLineString3d>> occlusion_attention_divisions_{
    std::nullopt};

  //! save the time when ego observed green traffic light before entering the intersection
  std::optional<rclcpp::Time> initial_green_light_observed_time_{std::nullopt};
  /** @}*/

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup pass-judge-variable [var] pass judge variables
   * following variables are state variables that depends on how the vehicle passed the intersection
   * @{
   */
  //! if true, this module never commands to STOP anymore
  bool is_permanent_go_{false};

  //! NERO_IX_STANDSTILL_REJUDGE: where ego last stood still within the re-judge zone past the default stop line (the
  //! commit then waits until ego has crept the creep distance from there)
  std::optional<geometry_msgs::msg::Point> nero_stand_point_{std::nullopt};
  //! NERO_IX_STANDSTILL_REJUDGE: ego stands in the zone this cycle (log on change only)
  bool nero_standing_in_zone_{false};

  //! for checking if ego is over the pass judge lines because previously the situation was SAFE
  DecisionResult prev_decision_result_{InternalError{""}};

  //! flag if ego passed the 1st_pass_judge_line while peeking. If this is true, 1st_pass_judge_line
  //! is treated as the same position as occlusion_peeking_stopline
  bool passed_1st_judge_line_while_peeking_{false};

  //! save the time and ego position when ego passed the 1st/2nd_pass_judge_line with safe
  //! decision. If collision is expected after these variables are non-null, then it is the fault of
  //! past perception failure at these time.
  std::optional<std::pair<rclcpp::Time, geometry_msgs::msg::Pose>>
    safely_passed_1st_judge_line_time_{std::nullopt};
  std::optional<std::pair<rclcpp::Time, geometry_msgs::msg::Pose>>
    safely_passed_2nd_judge_line_time_{std::nullopt};
  /** @}*/

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup collision-variables [var] collision detection
   * @{
   */
  //! debouncing for stable SAFE decision
  StateMachine collision_state_machine_;

  //! container for storing safety status of objects on the attention area
  ObjectInfoManager object_info_manager_;

  //! Nero c3 (unknown_filter): per UNKNOWN object (raw uuid bytes), the time its speed first went
  //! >= min_speed in the current streak (nullopt = currently slow), and when it was last seen
  struct UnknownSpeedHistory
  {
    std::optional<rclcpp::Time> fast_since{std::nullopt};
    rclcpp::Time last_seen;
  };
  std::map<std::string, UnknownSpeedHistory> unknown_speed_history_;

  //! NERO_IX_ADJACENT_OWN (2026-11-07, IXOVT): where each vehicle seen by this module came from, uuidKey() ->
  //! {first seen, last seen, last time on an attention lanelet off ego's own lanelets, last time on ego's own lanelets
  //! off the attention lanelets} (objects stamps [s]); set by updateObjectInfoManagerArea
  struct NeroAdjOrigin
  {
    double first{0.0};
    double last{0.0};
    double att_only{-1e9};
    double ego_only{-1e9};
    double both_first{-1e9};  //!< first time on ego's own lanelet AND an attention lanelet
  };
  std::map<std::string, NeroAdjOrigin> nero_adj_origin_;
  //! NERO_IX_ADJACENT_OWN: objects on ego's own lanelet AND an attention lanelet that came along ego's own lane, this
  //! cycle (uuidKey()): their predicted paths that stay in ego's lane and leave it through ego's exit are not crossing
  //! conflicts (read by the collision check)
  std::set<std::string> nero_adj_own_;

  //! NERO_IX_SLIVER (ixyield, 2026-12-12): the attention MAP lanelets that are attention lanes only through a drawing
  //! sliver (their chain overlaps ego's assigned lanelet by < a_max m2), built once per attention set (nero_sliver.hpp)
  nero_sliver::Lanes nero_sliver_;
  //! NERO_IX_SLIVER: this cycle's attention objects whose centre is on a sliver lane, uuidKey() -> that map lanelet's id
  std::map<std::string, lanelet::Id> nero_sliver_objs_;
  //! NERO_IX_SLIVER: the last logged verdict per object, uuidKey() -> (verdict code, steady time last seen)
  std::map<std::string, std::pair<int, double>> nero_sliver_verdict_;

  //! Nero c3 (wrong_way_watch): uuidKey() of attention objects that drive against ego's exit lane
  //! (or, once flagged, against the assigned lanelet). Rebuilt every cycle.
  std::set<std::string> wrong_way_ego_lane_object_uuids_;

  //! Nero c3 (wrong_way_watch): stop point latched when the wrong-way stop was first decided
  std::optional<geometry_msgs::msg::Point> wrong_way_stop_point_{std::nullopt};
  //! NERO_IX_YIELD_REVOKE (yieldrevoke, 2026-11-03): this module's yielders and the objects stamp each was last left
  //! out, the yielders the permanent GO rested on when it latched, and per such car the decision made once it was
  //! revoked and unsafe after the commit (true: stop short of its way, false: keep the commit)
  std::map<std::string, double> nero_yr_yielder_seen_;
  std::set<std::string> nero_yr_commit_on_;
  std::map<std::string, std::pair<bool, double>> nero_yr_decided_;  // -> (stop?, objects stamp last needed)
  bool nero_yr_prev_pgo_{false};

  //! NERO_IX_PRIORITY_FROM_SIGNS (T junctions, 2026-10-23): lanes around a straight assigned lanelet that has
  //! no traffic light and no stop line / stop sign of its own, classified by the map's stop lines. Built once;
  //! empty = this intersection is not in scope.
  struct NeroPriorityLane
  {
    enum class Kind {
      NORMAL,               // conflicting lane without a stop line: watched as upstream
      YIELD_MINOR,          // conflicting lane with a stop line, entered from a minor road: watched as upstream
      YIELD_PRIORITY_ROAD,  // conflicting turn with a stop line off the priority road (oncoming left turn)
      PARALLEL,             // conflicting lane heading against ego that does not cross ego's centre line
      APPROACH_PRIORITY,    // upstream lane whose traffic may go on without crossing ego, else only into
                            // YIELD_* / PARALLEL lanes (the oncoming lane of the priority road)
      APPROACH_OTHER,       // any other upstream lane of the attention area: watched as upstream
      SIBLING               // non-conflicting continuation (the straight on) next to a YIELD_PRIORITY_ROAD
    };
    lanelet::ConstLanelet lanelet;
    Kind kind{Kind::NORMAL};
    double stop_s{0.0};  //! YIELD_*: arc length of its stop line on the lanelet
    double v_turn_max{0.0};  //! YIELD_PRIORITY_ROAD: fastest speed at which the turn can be taken (6 m/s2 sideways)
    //! APPROACH_PRIORITY: (index of a YIELD_PRIORITY_ROAD lane ahead, distance from this lane's end to its stop line)
    std::vector<std::pair<size_t, double>> to_line;
    double turn_sign{0.0};  //! YIELD_PRIORITY_ROAD (NERO_IX_PRIORITY_SWING): +1 the turn goes to the left, -1 right
    //! NERO_IX_PRIORITY_NO_EXIT: APPROACH_PRIORITY: the fastest way on from it (any exit it leads into, 6 m/s2
    //! sideways); YIELD_PRIORITY_ROAD: the slowest of its entries' (infinity = not known / not in scope)
    double v_exit_max{std::numeric_limits<double>::infinity()};
    //! NERO_IX_PRIORITY_NO_EXIT: SIBLING that is itself a turn (>= 20 deg) off an approach whose every way on is a turn
    //! (a T mouth's other turn): not a straight lane for the "turning off its straight lane" test
    bool turn_sibling{false};
    //! NERO_IX_PRIORITY_EVIDENCE: YIELD_PRIORITY_ROAD whose entries also go straight on (< 20 deg) into a lane without
    //! a stop line: a car there may legally drive on, so it is not anticipated to turn
    bool straight_on{false};
    double h_start{0.0};  //! NERO_IX_PRIORITY_EVIDENCE: YIELD_PRIORITY_ROAD: heading at its start (the straight on)
    //! NERO_IX_PRIORITY_READY: YIELD_PRIORITY_ROAD: where its centre line first comes within reach of ego's lane
    //! (arc length along this turn from its start; < 0 = it never does) and that point (map frame)
    double ready_s_cross{-1.0};
    geometry_msgs::msg::Point ready_cross{};
    //! NERO_IX_PRIORITY_READY: the near / far end of the stretch of ego's lane its body sweeps (on ego's centre line)
    geometry_msgs::msg::Point ready_near{};
    geometry_msgs::msg::Point ready_far{};
  };
  std::optional<std::vector<NeroPriorityLane>> nero_priority_lanes_{std::nullopt};
  //! uuidKey() of attention objects treated as yielding to ego this cycle (NERO_IX_PRIORITY_FROM_SIGNS)
  std::set<std::string> nero_priority_yield_uuids_;
  //! potential violators this cycle: uuidKey() -> the turns (indices into nero_priority_lanes_) they could still take
  //! without being able to stop at their stop line; checked on those turn paths until ego passes its pass judge line
  std::map<std::string, std::vector<size_t>> nero_priority_pv_;
  //! steady time of the last such exemption: ego does not commit (permanent GO) while one is near
  double nero_priority_last_yield_{-1e9};
  //! ego is over the 1st pass judge line (set by isOverPassJudgeLinesStatus, read by the collision check)
  bool nero_over_1st_pass_judge_{false};
  //! NERO_IX_PRIORITY_CAN_STOP (2026-10-24): ego's distance to its 1st pass judge line (negative past it; set by
  //! isOverPassJudgeLinesStatus, read in the next cycle's verdicts)
  double nero_dist_to_1st_pass_judge_{0.0};
  //! NERO_IX_PRIORITY_CAN_STOP: speed history of the cars that get a priority verdict, uuidKey() -> (objects stamp, v)
  std::map<std::string, std::vector<std::pair<double, double>>> nero_priority_v_hist_;
  //! NERO_IX_PRIORITY_CAN_STOP: observed deceleration (> 0 slowing) of the car being judged (read by the verdict)
  double nero_priority_a_obs_{0.0};
  //! NERO_IX_PRIORITY_CAN_STOP: its acceleration since it left standstill (0 if it did not stand in the last 1.5 s)
  double nero_priority_a_launch_{0.0};
  //! NERO_IX_PRIORITY_CAN_STOP: cars seen braking (on at >= 1 m/s2, off below 0.5 m/s2); the judged car is one of them
  std::set<std::string> nero_priority_braking_;
  bool nero_priority_braking_now_{false};
  //! NERO_IX_PRIORITY_CAN_STOP: potential violators braking harder than a car that yields (> 3 m/s2 needed, braking
  //! >= 3 m/s2) or speeding up toward their line: checked on their turn paths also after ego passed its 1st pass
  //! judge line (set by the verdict)
  std::set<std::string> nero_priority_pv_late_;
  mutable bool nero_priority_hard_{false};
  //! NERO_IX_PRIORITY_SWING (2026-10-25): heading history of the same cars, uuidKey() -> (objects stamp, yaw rad)
  std::map<std::string, std::vector<std::pair<double, double>>> nero_priority_yaw_hist_;
  //! NERO_IX_PRIORITY_SWING: heading change of the car being judged [deg, + = to the left] (mean over the last
  //! 0.25 s - mean over 1.0..0.6 s ago), valid only if nero_priority_swing_known_ (read by the verdict)
  double nero_priority_swing_{0.0};
  bool nero_priority_swing_known_{false};
  //! NERO_IX_PRIORITY_SWING: cars seen swinging toward a turn (uuidKey() + "L" / "R"; on at the threshold, off below
  //! half of it)
  mutable std::set<std::string> nero_priority_swinging_;
  //! NERO_IX_PRIORITY_NO_EXIT (2026-10-30): the judged car is faster than every way on from its approach and cannot
  //! stop at its line (set by the verdict)
  mutable bool nero_priority_no_exit_now_{false};
  //! NERO_IX_PRIORITY_NO_EXIT: such cars, uuidKey() -> steady time last flagged (their straight path is checked)
  std::map<std::string, double> nero_priority_no_exit_;
  //! NERO_IX_PRIORITY_NO_EXIT: the direction of the lane the judged car was flagged on (set by the verdict), and per
  //! flagged car (uuidKey() -> yaw): its band also covers it until its own direction of motion is known
  mutable double nero_priority_no_exit_lane_yaw_{0.0};
  std::map<std::string, double> nero_priority_no_exit_lane_yaws_;
  //! NERO_IX_PRIORITY_NO_EXIT: the collision stop now held was made only by such cars (their uuidKey()s)
  bool nero_no_exit_only_stop_{false};
  std::set<std::string> nero_no_exit_stop_uuids_;
  //! NERO_IX_YIELD_INTENT (yieldsignal, 2026-11-01): uuidKey() of the vehicles left out of the attention objects this
  //! cycle because they braked and stand / crawl for ego (nero_yield_intent.hpp)
  std::set<std::string> nero_yi_yielders_;
  //! NERO_IX_YIELD_INTENT: this module's yielders of the last / this cycle (key()s), mapped check and crosshold apart
  nero_yield_intent::Was nero_yi_was_;
  nero_yield_intent::Was nero_xh_yi_was_;
  //! NERO_IX_YIELD_INTENT: every object unsafe since the collision stop now held began (uuidKey()), and whether
  //! anything else (the sight rule) made it unsafe: the stop ends without the hold only when all of them yield now
  std::set<std::string> nero_yi_stop_causes_;
  bool nero_yi_stop_other_{false};
  //! NERO_IX_YIELD_INTENT fields 11-12 (yieldroll, 2026-11-03): this cycle, the collision stop held since last cycle is
  //! bringing ego to its line (ego <= roll_v, 0..roll_d m before it): a yield may start (distance to the line, -1: no)
  double nero_yi_roll_d_{-1.0};
  //! NERO_IX_YIELD_INTENT fields 13-14 (yieldroll): this module's yields that its positions started (last / this cycle)
  nero_yield_intent::Was nero_yi_pos_was_;
  //! NERO_IX_PRIORITY_NO_EXIT: position history of the cars with a priority verdict, uuidKey() -> (stamp, x, y): their
  //! direction of motion over the last second (the tracker's heading is noisier)
  std::map<std::string, std::vector<std::array<double, 3>>> nero_priority_xy_hist_;
  //! NERO_IX_PRIORITY_EVIDENCE: per car (uuidKey()) whether it was a vehicle (not UNKNOWN) last cycle: a hand-over
  //! restarts its histories
  std::map<std::string, bool> nero_ev_vehicle_;
  //! NERO_IX_PRIORITY_EVIDENCE: SIBLING lanes (index into nero_priority_lanes_) -> the YIELD_PRIORITY_ROAD turns beside them
  std::map<size_t, std::vector<size_t>> nero_ev_sib_turns_;
  //! NERO_IX_PRIORITY_NO_EXIT: this cycle's straight swept band of each such car, uuidKey() -> polygon
  std::map<std::string, autoware_utils::Polygon2d> nero_no_exit_bands_;
  //! NERO_IX_PRIORITY_NO_EXIT: the stop pose that keeps ego the margin from such a band, and when it was last needed
  std::optional<geometry_msgs::msg::Pose> nero_no_exit_stop_pose_{std::nullopt};
  //! NERO_IX_NO_REONSET 3rd field (smooth stop): the stop pose a collision stop was moved to (ego + its braking distance), held
  //! until that stop ends
  std::optional<geometry_msgs::msg::Pose> nero_smooth_stop_pose_{std::nullopt};
  double nero_no_exit_stop_time_{-1e9};
  //! NERO_IX_PRIORITY_TURN (predleft, 2026-11-05): steady time a car last showed its turn in its own positions,
  //! uuidKey() + turn index -> (consecutive objects messages that showed it, last steady time it held, last stamp counted)
  mutable std::map<std::string, std::array<double, 3>> nero_turn_shows_;
  //! NERO_IX_PRIORITY_TURN: the same key -> its heading toward that turn per objects message (stamp, deg; NaN unknown)
  mutable std::map<std::string, std::deque<std::array<double, 2>>> nero_turn_dev_;
  //! NERO_IX_PRIORITY_TURN_EARLY (ixturnev, 2026-11-06): the same key -> (consecutive objects messages that showed the turn
  //! over the short window, last steady time it held, last stamp counted)
  mutable std::map<std::string, std::array<double, 3>> nero_turn_early_;
  //! NERO_IX_PRIORITY_READY (predleft, 2026-11-05): the cars judged straight on (no turn shown yet) that could still
  //! take a turn across ego without stopping, this cycle (set by the verdict, read by neroReadyCap)
  struct NeroReadyCand
  {
    std::string key;
    size_t turn{0};
    double dist_to_line{0.0};
    double v{0.0};
    double a{0.0};  //! its deceleration (> 0 slowing), 0 if not braking
    double acc_up{0.0};   //! its acceleration (> 0 speeding up)
    double toward{0.0};   //! its sideways drift toward the turn's side over its record [m] (< 0: away)
    bool slowed{false};   //! it braked toward its line in this record (the likely real turner, also once at its turning speed)
    double length{4.5};
    double width{1.9};
    std::string id;
  };
  mutable std::vector<NeroReadyCand> nero_ready_cands_;
  //! NERO_IX_PRIORITY_READY: cars seen braking toward their line as a READY candidate in their present record, uuidKey()
  mutable std::set<std::string> nero_ready_slowed_;
  //! NERO_IX_PRIORITY_READY: ego's arc length to the default stop line (set by isOverPassJudgeLinesStatus; < 0 past it)
  double nero_ready_dist_to_stop_{-1.0};
  bool nero_ready_stop_known_{false};
  //! NERO_IX_PRIORITY_READY: log throttle
  double nero_ready_last_log_{-1e9};
  //! NERO_IX_PRIORITY_DEBUG (log only): the last verdict's numbers, uuidKey() -> text
  mutable std::string nero_priority_dbg_;
  std::map<std::string, std::string> nero_priority_dbg_text_;
  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup collision-variables [var] collision detection
   * @{
   */
  //! save the last UNKNOWN traffic light information of this intersection(keep even if the info got
  //! unavailable)
  std::optional<std::pair<lanelet::Id, lanelet::ConstPoint3d>> tl_id_and_point_;
  std::optional<TrafficSignalStamped> last_tl_valid_observation_{std::nullopt};

  //! save previous priority level to detect change from NotPrioritized to Prioritized
  TrafficPrioritizedLevel previous_prioritized_level_{TrafficPrioritizedLevel::NOT_PRIORITIZED};
  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup occlusion-variables [var] occlusion detection variables
   * @{
   */
  OcclusionType prev_occlusion_status_{NotOccluded{}};

  //! debouncing for the first brief stop at the default stopline
  StateMachine before_creep_state_machine_;

  //! debouncing for stable CLEARED decision
  StateMachine occlusion_stop_state_machine_;

  //! debouncing for the brief stop at the boundary of attention area(if required by the flag)
  StateMachine temporal_stop_before_attention_state_machine_;

  //! time counter for the stuck detection due to occlusion caused static objects
  StateMachine static_occlusion_timeout_state_machine_;
  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup RTC-variables [var] RTC variables
   *
   * intersection module has additional rtc_interface_ for INTERSECTION_OCCLUSION in addition to the
   * default rtc_interface of SceneModuleManagerInterfaceWithRTC. activated_ is the derived member
   * of this module which is updated by the RTC config/service, so it should be read-only in this
   * module. occlusion_safety_ and occlusion_stop_distance_ are the corresponding RTC value for
   * INTERSECTION_OCCLUSION.
   * @{
   */
  bool occlusion_safety_{true};
  double occlusion_stop_distance_{0.0};
  bool occlusion_activated_{true};
  bool occlusion_first_stop_required_{false};
  /** @}*/

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @ingroup primary-functions
   * @{
   */
  /**
   * @brief set all RTC variable to true(safe) and -INF
   */
  void initializeRTCStatus();

  /**
   * @brief analyze traffic_light/occupancy/objects context and return DecisionResult
   */
  DecisionResult modifyPathVelocityDetail(PathWithLaneId * path);

  /**
   * @brief set RTC value according to calculated DecisionResult
   */
  void prepareRTCStatus(
    const DecisionResult &, const autoware_internal_planning_msgs::msg::PathWithLaneId & path);

  /**
   * @brief act based on current RTC approval
   */
  void reactRTCApproval(
    const DecisionResult & decision_result,
    autoware_internal_planning_msgs::msg::PathWithLaneId * path);
  /** @}*/

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup prepare-data [fn] basic data construction
   * @{
   */
  /**
   * @struct
   */
  struct BasicData
  {
    InterpolatedPathInfo interpolated_path_info;
    IntersectionStopLines intersection_stoplines;
    PathLanelets path_lanelets;
  };

  /**
   * @brief prepare basic data structure
   * @return return IntersectionStopLines if all data is valid, otherwise InternalError
   * @note if successful, it is ensure that intersection_lanelets_,
   * intersection_lanelets.first_conflicting_lane are not null
   *
   * To simplify modifyPathVelocityDetail(), this function is used at first
   */
  Result<BasicData, InternalError> prepareIntersectionData(PathWithLaneId * path);

  /**
   * @brief find the associated stopline road marking of assigned lanelet
   */
  std::optional<size_t> getStopLineIndexFromMap(
    const InterpolatedPathInfo & interpolated_path_info,
    lanelet::ConstLanelet assigned_lanelet) const;

  /**
   * @brief generate IntersectionStopLines
   */
  std::optional<IntersectionStopLines> generateIntersectionStopLines(
    lanelet::ConstLanelet assigned_lanelet,
    const lanelet::CompoundPolygon3d & first_conflicting_area,
    const lanelet::ConstLanelet & first_attention_lane,
    const std::optional<lanelet::CompoundPolygon3d> & second_attention_area_opt,
    const InterpolatedPathInfo & interpolated_path_info,
    autoware_internal_planning_msgs::msg::PathWithLaneId * original_path) const;

  /**
   * @brief generate IntersectionLanelets
   */
  IntersectionLanelets generateObjectiveLanelets(
    lanelet::LaneletMapConstPtr lanelet_map_ptr,
    lanelet::routing::RoutingGraphPtr routing_graph_ptr,
    const lanelet::ConstLanelet assigned_lanelet) const;

  /**
   * @brief generate PathLanelets
   */
  std::optional<PathLanelets> generatePathLanelets(
    const lanelet::ConstLanelets & lanelets_on_path,
    const InterpolatedPathInfo & interpolated_path_info,
    const lanelet::CompoundPolygon3d & first_conflicting_area,
    const std::vector<lanelet::CompoundPolygon3d> & conflicting_areas,
    const std::optional<lanelet::CompoundPolygon3d> & first_attention_area,
    const std::vector<lanelet::CompoundPolygon3d> & attention_areas,
    const size_t closest_idx) const;

  /**
   * @brief generate discretized detection lane linestring.
   */
  std::vector<lanelet::ConstLineString3d> generateDetectionLaneDivisions(
    const lanelet::ConstLanelets & occlusion_detection_lanelets,
    const lanelet::ConstLanelets & conflicting_detection_lanelets,
    const lanelet::routing::RoutingGraphPtr routing_graph_ptr, const double resolution) const;
  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup get-traffic-light [fn] traffic light
   * @{
   */
  /**
   * @brief check if associated traffic light is green
   */
  bool isGreenSolidOn() const;

  /**
   * @brief find TrafficPrioritizedLevel
   */
  TrafficPrioritizedLevel getTrafficPrioritizedLevel() const;

  /**
   * @brief update the valid traffic signal information if still available, otherwise keep last
   * observation
   */
  void updateTrafficSignalObservation();

  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup yield [fn] check stuck
   * @{
   */
  /**
   * @brief check stuck status
   * @attention this function has access to value() of intersection_lanelets_,
   * intersection_lanelets.first_conflicting_lane(). They are ensured in prepareIntersectionData()
   */
  std::optional<StuckStop> isStuckStatus(
    const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
    const IntersectionStopLines & intersection_stoplines, const PathLanelets & path_lanelets) const;

  bool isTargetStuckVehicleType(
    const autoware_perception_msgs::msg::PredictedObject & object) const;

  bool isTargetYieldStuckVehicleType(
    const autoware_perception_msgs::msg::PredictedObject & object) const;

  /**
   * @brief check stuck
   */
  bool checkStuckVehicleInIntersection(const PathLanelets & path_lanelets) const;
  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup yield [fn] check yield stuck
   * @{
   */
  /**
   * @brief check yield stuck status
   * @attention this function has access to value() of intersection_lanelets_,
   * intersection_stoplines.default_stopline, intersection_stoplines.first_attention_stopline
   */
  std::optional<YieldStuckStop> isYieldStuckStatus(
    const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
    const InterpolatedPathInfo & interpolated_path_info,
    const IntersectionStopLines & intersection_stoplines) const;

  /**
   * @brief check yield stuck
   */
  bool checkYieldStuckVehicleInIntersection(
    const InterpolatedPathInfo & interpolated_path_info,
    const lanelet::ConstLanelets & attention_lanelets) const;
  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup occlusion [fn] check occlusion
   * @{
   */
  /**
   * @brief check occlusion status
   * @attention this function has access to value() of occlusion_attention_divisions_,
   * intersection_lanelets_ intersection_lanelets.first_attention_area()
   */
  std::tuple<
    OcclusionType, bool /* module detection with margin */,
    bool /* reconciled occlusion disapproval */>
  getOcclusionStatus(
    const TrafficPrioritizedLevel & traffic_prioritized_level,
    const InterpolatedPathInfo & interpolated_path_info);

  /**
   * @brief calculate detected occlusion status(NOT | STATICALLY | DYNAMICALLY)
   * @attention this function has access to value() of intersection_lanelets_,
   * intersection_lanelets.first_attention_area(), occlusion_attention_divisions_
   */
  OcclusionType detectOcclusion(const InterpolatedPathInfo & interpolated_path_info) const;

  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup pass-judge-decision [fn] pass judge decision
   * @{
   */
  /**
   * @brief check if ego is already over the pass judge line
   * @return if ego is over both 1st/2nd pass judge lines, return InternalError, else return
   * (is_over_1st_pass_judge, is_over_2nd_pass_judge)
   * @attention this function has access to value() of intersection_stoplines.default_stopline,
   * intersection_stoplines.occlusion_stopline
   */
  PassJudgeStatus isOverPassJudgeLinesStatus(
    const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
    const bool is_occlusion_state, const IntersectionStopLines & intersection_stoplines);
  /** @} */

private:
  /**
   ***********************************************************
   ***********************************************************
   ***********************************************************
   * @defgroup collision-detection [fn] check collision
   * @{
   */
  bool isTargetCollisionVehicleType(
    const autoware_perception_msgs::msg::PredictedObject & object) const;

  /**
   * @brief Nero c3 (unknown_filter): refresh unknown_speed_history_ from the latest objects
   */
  void updateUnknownSpeedHistory();

  /**
   * @brief Nero c3 (unknown_filter): true if an UNKNOWN object is big enough or has been fast
   * long enough to be treated as a collision target
   */
  bool isUnknownObjectCollisionTarget(
    const autoware_perception_msgs::msg::PredictedObject & object) const;

  /**
   * @brief NERO_IX_SIGHT: unexplained occupied cells moving along the attention lanes toward the conflict (a vehicle
   * in the lidar points that perception has not published), the scope check and ego's time to leave the first
   * attention lane; fills nero_sight_
   */
  void neroSightUpdate(
    const InterpolatedPathInfo & interpolated_path_info, const IntersectionStopLines & intersection_stoplines,
    const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
    const TimeDistanceArray & time_distance_array);

  /**
   * @brief Nero c3 (wrong_way_watch): true if the object (moving at >= wrong_way_watch.min_speed)
   * is inside one of ego_lanelets and heads against its direction (|angle diff| > pi/2)
   */
  bool isWrongWayOnLanelets(
    const autoware_perception_msgs::msg::PredictedObject & object,
    const lanelet::ConstLanelets & ego_lanelets) const;

  /**
   * @brief Nero c3 (wrong_way_watch): after the pass judge line, return the path index to stop at
   * if an UNSAFE wrong-way object is ahead of ego on its own lane and ego can stop no harsher
   * than wrong_way_watch.max_decel, else nullopt
   */
  /**
   * @brief NERO_IX_PRIORITY_NO_EXIT: if a car that can take no way on is UNSAFE, the path index (inserted into *path)
   * where ego stops to keep the switch's margin from its straight swept band (closest_idx if ego is already there);
   * nullopt if no such car or the band is not on ego's path. The stop point is kept for 1.5 s after the last cycle
   * that needed it (the collision hold).
   */
  std::optional<size_t> neroNoExitStopIndex(
    autoware_internal_planning_msgs::msg::PathWithLaneId * path,
    const InterpolatedPathInfo & interpolated_path_info, const size_t closest_idx);

  std::optional<size_t> findWrongWayWatchStopIndex(
    const autoware_internal_planning_msgs::msg::PathWithLaneId & path,
    const PathLanelets & path_lanelets, const size_t closest_idx);

  //! NERO_IX_YIELD_REVOKE (scene_intersection_nero_revoke.cpp): record the yielders the permanent GO rests on
  void neroYieldRevokeCommit();
  //! NERO_IX_YIELD_REVOKE: after the permanent GO, ego's stop index for a revoked yielder the commit rested on, when
  //! the car's own stop ends short of his way (nullopt: keep the commit)
  std::optional<size_t> neroYieldRevokeStop(
    const InterpolatedPathInfo & interpolated_path_info, const size_t closest_idx);
  //! NERO_IX_YIELD_REVOKE: the decision for one revoked yielder, made once (latched): true = stop short of his way
  bool neroYieldRevokeDecide(
    const InterpolatedPathInfo & interpolated_path_info, const ObjectInfo & object_info, const double s_line,
    const char * where);
  //! NERO_IX_YIELD_REVOKE: ego's free travel along the path before its footprint meets his way (his box, his predicted
  //! paths, the unsafe path, his lanes on through every following lanelet for 30 m); n_lanes = his lane sequences
  double neroYieldRevokeTouch(
    const InterpolatedPathInfo & interpolated_path_info,
    const autoware_perception_msgs::msg::PredictedObject & obj, const CollisionInterval & unsafe,
    size_t * n_lanes = nullptr) const;

  /**
   * @brief NERO_IX_PRIORITY_FROM_SIGNS: fill nero_priority_lanes_ (empty if not in scope)
   * @attention this function has access to value() of intersection_lanelets_
   */
  void neroBuildPriorityLanes();

  /**
   * @brief NERO_IX_PRIORITY_READY: ease ego off (a gentle speed cap ahead of it, never a stop) while a car that has
   * shown no turn could still take its turn across ego without braking at the moment that would leave ego unable
   * either to stop before the junction or to clear it once the turn shows
   */
  void neroReadyCap(PathWithLaneId * path);

  /**
   * @brief NERO_IX_PRIORITY_FROM_SIGNS: 0 = watched as upstream; 1 = yielding (on a lane whose traffic must yield
   * to ego or does not cross ego, heading the lane's way, not turning off it, not past the stop line of its turn
   * unless driving on along the straight-on lane); 2 = potential violator (yielding so far, but too fast to stop
   * at the stop line of a turn it could still take: those turns go to *pv_turns)
   */
  int neroPriorityVerdict(
    const autoware_perception_msgs::msg::PredictedObject & object,
    const geometry_msgs::msg::Pose & object_direction, const bool is_parked_vehicle,
    std::vector<size_t> * pv_turns) const;

  /**
   * @brief find the objects on attention_area/intersection_area and update positional information
   * @attention this function has access to value() of intersection_lanelets_
   */
  void updateObjectInfoManagerArea();

  /**
   * @brief find the collision Interval/CollisionKnowledge of registered objects
   * @attention this function has access to value() of intersection_lanelets_
   */
  void updateObjectInfoManagerCollision(
    const PathLanelets & path_lanelets, const TimeDistanceArray & time_distance_array,
    const TrafficPrioritizedLevel & traffic_prioritized_level,
    const bool passed_1st_judge_line_first_time, const bool passed_2nd_judge_line_first_time,
    autoware_internal_debug_msgs::msg::Float64MultiArrayStamped * object_ttc_time_array);

  void cutPredictPathWithinDuration(
    const builtin_interfaces::msg::Time & object_stamp, const double time_thr,
    autoware_perception_msgs::msg::PredictedPath * path) const;

  /**
   * @brief check if there are any objects around the stoplines on the attention areas when ego
   * entered the intersection on green light
   * @return return NonOccludedCollisionStop if there are vehicle within the margin for some
   * duration from ego's entry to yield
   * @attention this function has access to value() of
   * intersection_stoplines.occlusion_peeking_stopline
   */
  std::optional<NonOccludedCollisionStop> isGreenPseudoCollisionStatus(
    const size_t closest_idx, const size_t collision_stopline_idx,
    const IntersectionStopLines & intersection_stoplines) const;

  /**
   * @brief generate the message explaining why too_late_detect_objects/misjudge_objects exist and
   * blame past perception fault
   */
  std::string generateDetectionBlameDiagnosis(
    const std::vector<std::pair<CollisionStatus::BlameType, std::shared_ptr<ObjectInfo>>> &
      too_late_detect_objects,
    const std::vector<std::pair<CollisionStatus::BlameType, std::shared_ptr<ObjectInfo>>> &
      misjudge_objects) const;

  /**
   * @brief generate the message explaining how much ego should accelerate to avoid future dangerous
   * situation
   */
  std::string generateEgoRiskEvasiveDiagnosis(
    const autoware_internal_planning_msgs::msg::PathWithLaneId & path, const size_t closest_idx,
    const TimeDistanceArray & ego_time_distance_array,
    const std::vector<std::pair<CollisionStatus::BlameType, std::shared_ptr<ObjectInfo>>> &
      too_late_detect_objects,
    const std::vector<std::pair<CollisionStatus::BlameType, std::shared_ptr<ObjectInfo>>> &
      misjudge_objects) const;

  /**
   * @brief return if collision is detected and the collision position
   */
  CollisionStatus detectCollision(
    const bool is_over_1st_pass_judge_line,
    const std::optional<bool> is_over_2nd_pass_judge_line) const;

  std::optional<size_t> checkAngleForTargetLanelets(
    const geometry_msgs::msg::Pose & pose, const lanelet::ConstLanelets & target_lanelets,
    const bool is_parked_vehicle) const;

  /**
   * @brief calculate ego vehicle profile along the path inside the intersection as the sequence of
   * (time of arrival, traveled distance) from current ego position
   * @attention this function has access to value() of
   * intersection_stoplines.occlusion_peeking_stopline,
   * intersection_stoplines.first_attention_stopline
   */
  TimeDistanceArray calcIntersectionPassingTime(
    const autoware_internal_planning_msgs::msg::PathWithLaneId & path, const bool is_prioritized,
    const IntersectionStopLines & intersection_stoplines,
    autoware_internal_debug_msgs::msg::Float64MultiArrayStamped * ego_ttc_array) const;
  /** @} */

  mutable DebugData debug_data_;
  mutable InternalDebugData internal_debug_data_{};
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Float64MultiArrayStamped>::SharedPtr
    ego_ttc_pub_;
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Float64MultiArrayStamped>::SharedPtr
    object_ttc_pub_;
};

}  // namespace autoware::behavior_velocity_planner

#endif  // SCENE_INTERSECTION_HPP_
