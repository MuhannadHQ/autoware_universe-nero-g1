// Copyright 2020 TIER IV, Inc.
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

#ifndef AUTOWARE__MULTI_OBJECT_TRACKER__TRACKER__TRACKERS__TRACKER_BASE_HPP_
#define AUTOWARE__MULTI_OBJECT_TRACKER__TRACKER__TRACKERS__TRACKER_BASE_HPP_

#define EIGEN_MPL2_ONLY
#include "autoware/multi_object_tracker/association/adaptive_threshold_cache.hpp"
#include "autoware/multi_object_tracker/object_model/classes.hpp"
#include "autoware/multi_object_tracker/object_model/object_model.hpp"
#include "autoware/multi_object_tracker/object_model/uuid.hpp"
#include "autoware/multi_object_tracker/tracker/nero/nero_person_cam.hpp"
#include "autoware/multi_object_tracker/tracker/nero/nero_stand_hold.hpp"
#include "autoware/multi_object_tracker/tracker/shape_model/shape_model_base.hpp"
#include "autoware/multi_object_tracker/tracker/shape_model/unstable_shape_filter.hpp"
#include "autoware/multi_object_tracker/types.hpp"

#include <Eigen/Core>
#include <autoware_utils_geometry/msg/covariance.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_perception_msgs/msg/detected_object.hpp>
#include <autoware_perception_msgs/msg/tracked_object.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>

#include <boost/circular_buffer.hpp>

#include <array>
#include <memory>
#include <optional>
#include <array>
#include <deque>
#include <string>
#include <vector>

namespace autoware::multi_object_tracker
{

enum class UpdatePath { NORMAL, TRY_EXTENSION, CONDITIONED };

class Tracker
{
private:
  // existence states
  int no_measurement_count_;
  int total_no_measurement_count_;
  int total_measurement_count_;
  int inherited_measurement_count_{0};  // of the listed outline this one split off from
  rclcpp::Time last_update_with_measurement_time_;
  // Time of the last measurement from a channel providing a trustworthy full box
  // (channel_info.trust_extension); partial observations (clusters/corners) leave it unchanged.
  // Overlap pruning demotes trackers that are stale on full measurements.
  rclcpp::Time last_fully_measured_time_;
  std::vector<types::ExistenceProbability> existence_probabilities_;
  float total_existence_probability_;
  std::vector<classes::Classification> classification_;

  // conditioned update configs
  // EMA/ema below are abbreviation for exponential moving average
  static constexpr double EMA_ALPHA_WEAK = 0.05;
  static constexpr double EMA_ALPHA_STRONG = 0.2;
  static constexpr double SHAPE_VARIATION_THRESHOLD = 0.1;
  static constexpr size_t STABLE_STREAK_THRESHOLD = 4;

  UnstableShapeFilter unstable_shape_filter_{
    EMA_ALPHA_WEAK, EMA_ALPHA_STRONG, SHAPE_VARIATION_THRESHOLD, STABLE_STREAK_THRESHOLD};

  // [nero trkup] NERO_MOT_REBIRTH: the published uuid after a hand-over (unset: uuid_)
  std::optional<unique_identifier_msgs::msg::UUID> nero_pub_uuid_;

  // cache
  mutable rclcpp::Time cached_time_;
  mutable types::DynamicObject cached_object_;
  mutable int cached_measurement_count_;

public:
  Tracker(const rclcpp::Time & time, const types::DynamicObject & object);
  virtual ~Tracker() = default;

  // NERO_MOT_STILL_BOX (boxyaw, ported): the last point-fitted boxes (a channel that trusts neither extent nor heading:
  // detection_by_tracker) and the last measured outline (a polygon measurement), in the map frame; the robot's pose at the
  // last measurement (set by the processor)
  std::deque<std::array<double, 6>> nero_sb_boxes;  // the last 5: t, x, y, yaw, length, width
  double nero_sb_outline_t{-1.0};
  std::vector<std::array<double, 2>> nero_sb_outline;
  bool nero_sb_has_ego{false};
  std::array<double, 3> nero_sb_ego{};
  // the birth branch on upstream (no REBIRTH): a vehicle track born on a standing UNKNOWN track keeps that track's last
  // measured outline for its birth window
  double nero_sb_birth_t{-1.0};
  double nero_sb_pred_outline_t{-1.0};
  std::vector<std::array<double, 2>> nero_sb_pred_outline;
  void neroStillBoxRecord(
    const types::DynamicObject & object, const rclcpp::Time & time, const types::InputChannel * channel_info);
  // NERO_MOT_STAND_HOLD / NERO_MOT_CLASS_HOLD (tracker-1): publication-only state, written by the processor's getTrackedObjects
  NeroStandHoldState nero_sh;
  nero_person_cam::State nero_pc;  // NERO_MOT_PERSON_CAM (cam-1)

  // tracker probabilities
  void initializeExistenceProbabilities(
    const uint & channel_index, const float & existence_probability);
  std::vector<types::ExistenceProbability> getExistenceProbabilityVector() const
  {
    return existence_probabilities_;
  }
  std::vector<classes::Classification> getClassification() const { return classification_; }
  float getTotalExistenceProbability() const { return total_existence_probability_; }
  void updateTotalExistenceProbability(const float & existence_probability);
  void mergeExistenceProbabilities(
    std::vector<types::ExistenceProbability> existence_probabilities);

  // object update
  bool updateWithMeasurement(
    const types::DynamicObject & object, const rclcpp::Time & measurement_time,
    const types::InputChannel & channel_info, bool has_significant_shape_change = false);
  bool updateWithoutMeasurement(const rclcpp::Time & now);
  void updateClassification(const std::vector<classes::Classification> & classification);

  // Returns the shape model that owns this tracker's extension (single source of truth).
  // Composite trackers return the active inner tracker's model (selected by highest-prob label).
  virtual ShapeModelBase & getShapeModel() = 0;
  virtual const ShapeModelBase & getShapeModel() const = 0;

  // Assemble this tracker's shape (and area) into the output object. Replaces the per-tracker
  // shape_model_.exportTo() calls so the base owns shape composition (used by getBEVArea() and the
  // getTrackedObject() implementations). to_publish enables publish-time shape conversion.
  virtual void assembleShapeTo(types::DynamicObject & output, bool to_publish) const = 0;

  // Where this tracker's outline is at this time: where it was last measured, moved on by the speed the
  // tracker tells for it. nullopt: the tracker keeps no outline as measured.
  virtual std::optional<geometry_msgs::msg::Pose> getOutlinePose(
    const rclcpp::Time & /*time*/) const
  {
    return std::nullopt;
  }

  // Apply a shape (e.g. from overlap-merge) by routing it to the shape model.
  // VehicleTracker overrides to also sync the motion-model length; composite trackers override to
  // forward to both inner trackers.
  virtual void setObjectShape(const autoware_perception_msgs::msg::Shape & shape)
  {
    getShapeModel().setShape(shape, getLatestMeasurementTime());
  }
  virtual void mergeFootprintFrom(
    const geometry_msgs::msg::Polygon & footprint, const geometry_msgs::msg::Pose & src_pose,
    const geometry_msgs::msg::Pose & dst_pose)
  {
    getShapeModel().mergeFrom(footprint, src_pose, dst_pose, getLatestMeasurementTime());
  }

  // object life management
  uint getChannelIndex() const;
  void getPositionCovarianceEigenSq(
    const rclcpp::Time & time, double & major_axis_sq, double & minor_axis_sq) const;
  bool isConfident(
    const AdaptiveThresholdCache & cache, const std::optional<geometry_msgs::msg::Pose> & ego_pose,
    const std::optional<rclcpp::Time> & time) const;
  bool isExpired(
    const rclcpp::Time & time, const AdaptiveThresholdCache & cache,
    const std::optional<geometry_msgs::msg::Pose> & ego_pose) const;
  float getKnownObjectProbability() const;
  double getPositionCovarianceDeterminant() const;
  virtual types::TrackerType getTrackerType() const { return tracker_type_; }
  int getTrackerPriority() const { return static_cast<int>(getTrackerType()); }

  classes::Label getHighestProbLabel() const
  {
    return classes::getHighestProbLabel(classification_);
  }

  // existence states
  int getNoMeasurementCount() const { return no_measurement_count_; }
  int getTotalNoMeasurementCount() const { return total_no_measurement_count_; }
  int getTotalMeasurementCount() const { return total_measurement_count_; }
  // How often the matter of this tracker has been measured: under its own number, and before that as a part of the
  // listed outline it split off from. What decides whether something is on the list asks this one.
  int getMatterMeasurementCount() const
  {
    return total_measurement_count_ + inherited_measurement_count_;
  }
  void inheritMeasurementCount(const int count) { inherited_measurement_count_ = count; }
  double getElapsedTimeFromLastUpdate(const rclcpp::Time & current_time) const
  {
    return (current_time - last_update_with_measurement_time_).seconds();
  }
  // Seconds since the last full (trust_extension) measurement. Vehicle trackers coast on partial
  // (cluster/corner) updates and report real staleness; every other tracker always counts as
  // fully measured.
  virtual double getElapsedTimeFromFullMeasurement(const rclcpp::Time & current_time) const
  {
    (void)current_time;
    return 0.0;
  }
  rclcpp::Time getLatestMeasurementTime() const { return last_update_with_measurement_time_; }

  // Composite trackers call inner tracker methods directly (bypassing updateWithMeasurement),
  // so the inner's last_update_with_measurement_time_ is never set by the normal path.
  // Call this after each inner measure()/conditionedUpdate() to keep it current.
  void setLatestMeasurementTime(const rclcpp::Time & t) { last_update_with_measurement_time_ = t; }

  unique_identifier_msgs::msg::UUID getUUID() const { return uuid_; }

  // [nero trkup] NERO_MOT_REBIRTH (tbx_1029 + oncomingtrack / crossmover hand-over), ported from our 0.44 Tracker. Every
  // field below is set only with the switch; unset = upstream. Upstream associates a message's measurements to trackers
  // by the trackers' (internal) uuid when the message arrives and applies them later, so the hand-over swaps the
  // PUBLISHED uuid only (neroPubUUID), never uuid_.
  unique_identifier_msgs::msg::UUID neroPubUUID() const { return nero_pub_uuid_ ? *nero_pub_uuid_ : uuid_; }
  void neroSetPubUUID(const unique_identifier_msgs::msg::UUID & uuid) { nero_pub_uuid_ = uuid; }
  bool neroHasPubUUID() const { return nero_pub_uuid_.has_value(); }
  std::weak_ptr<Tracker> nero_predecessor;
  unique_identifier_msgs::msg::UUID nero_predecessor_uuid;
  bool nero_predecessor_confident{false};  // the predecessor was seen confident (latched)
  int nero_min_count{2};                   // NERO_MOT_REBIRTH's <min_count> for a successor
  int nero_vehicle_count{0};  // a successor's classification-trusted vehicle measurements (the car's <min_count> counts)
  bool nero_is_successor{false};
  bool nero_handed_over{false};
  std::weak_ptr<Tracker> nero_successor;  // set on the UNKNOWN track while a live vehicle track continues it
  bool nero_handed_over_to{false};        // the UNKNOWN track's object was published by its successor
  unique_identifier_msgs::msg::UUID nero_own_uuid;  // the object's uuid, taken back if the successor dies
  int nero_removed_at_count{-1};
  // [nero camveh] NERO_MOT_CAM_VEHICLE_PUB: a box-shaped vehicle measurement (CenterPoint / detection_by_tracker) updated this track;
  // the camera-only track's moving clock (s, < 0 = not moving) and its latched "has moved"
  bool nero_cam_box_seen{false};
  double nero_cam_move_since{-1.0};
  bool nero_cam_moved{false};  // its measurement count when the stock prune last would have absorbed it
  // the UNKNOWN track hidden behind its handed-over vehicle successor (where the stock prune would absorb it, until
  // it has had kNeroRepublishCount measurements since)
  static constexpr int kNeroRepublishCount = 5;  // the car's confident_count_threshold for UNKNOWN
  bool neroHidden() const
  {
    const auto successor = nero_successor.lock();
    if (!successor || !successor->nero_handed_over || nero_removed_at_count < 0) return false;
    return getTotalMeasurementCount() - nero_removed_at_count < kNeroRepublishCount;
  }

  std::string getUuidString() const
  {
    const auto uuid_msg = uuid_;
    std::stringstream ss;
    constexpr size_t UUID_SIZE = 16;
    ss << std::hex << std::setfill('0');
    for (size_t i = 0; i < UUID_SIZE; ++i) {
      ss << std::setw(2) << static_cast<int>(uuid_msg.uuid[i]);
    }
    return ss.str();
  }

  double getBEVArea() const;
  double getDistanceSqToEgo(const std::optional<geometry_msgs::msg::Pose> & ego_pose) const;
  double computeAdaptiveThreshold(
    double base_threshold, double fallback_threshold, const AdaptiveThresholdCache & cache,
    const std::optional<geometry_msgs::msg::Pose> & ego_pose) const;

protected:
  // Persistent (non-kinematic, non-shape) tracker state. Shape is owned by the shape model
  // (getShapeModel()); kinematics (pose/twist/covariances) are owned by the motion model and
  // supplied on demand via getMotionState() — the motion model is the single source of truth.
  unique_identifier_msgs::msg::UUID uuid_;
  uint channel_index_{0};
  float existence_probability_{types::default_existence_probability};
  types::ObjectKinematics kinematics_{};  // output metadata flags (orientation_availability, ...)
  bool trust_extension_{false};

  types::TrackerType tracker_type_{types::TrackerType::POLYGON};

  // Fill the persistent (non-kinematic, non-shape) fields of `object`. getTrackedObject() overlays
  // kinematics (getMotionState()) and shape (assembleShapeTo()) on top of this.
  void populatePersistentFields(types::DynamicObject & object) const
  {
    object.uuid = uuid_;
    object.channel_index = channel_index_;
    object.existence_probability = existence_probability_;
    object.existence_probabilities = existence_probabilities_;
    object.classification = classification_;
    object.kinematics = kinematics_;
    object.trust_extension = trust_extension_;
  }

  // Shared implementation for the getElapsedTimeFromFullMeasurement() overrides.
  double elapsedSinceLastFullMeasurement(const rclcpp::Time & current_time) const
  {
    return (current_time - last_fully_measured_time_).seconds();
  }

  // Compose the persistent fields and the motion-model kinematics into `object`: persistent fields,
  // the output stamp, and pose/twist/covariances from getMotionState() at `motion_time`. Shared by
  // every leaf getTrackedObject() (shape and publish-time tweaks are layered on by the caller).
  // `motion_time` may differ from `stamp` when the publish path clamps extrapolation.
  bool populateKinematicObject(
    const rclcpp::Time & motion_time, const rclcpp::Time & stamp,
    types::DynamicObject & object) const
  {
    populatePersistentFields(object);
    object.time = stamp;
    return getMotionState(
      motion_time, object.pose, object.pose_covariance, object.twist, object.twist_covariance);
  }

  void updateCache(const types::DynamicObject & object, const rclcpp::Time & time) const
  {
    cached_time_ = time;
    cached_object_ = object;
    cached_measurement_count_ = total_measurement_count_ + total_no_measurement_count_;
  }

  bool getCachedObject(const rclcpp::Time & time, types::DynamicObject & object) const
  {
    if (
      cached_time_.nanoseconds() == time.nanoseconds() &&
      cached_measurement_count_ == total_measurement_count_ + total_no_measurement_count_) {
      object = cached_object_;
      return true;
    }
    return false;
  }

  void removeCache() const
  {
    cached_time_ = rclcpp::Time();
    cached_object_ = types::DynamicObject();
    cached_measurement_count_ = -1;
  }

  // virtual functions
  virtual bool measure(
    const types::DynamicObject & object, const rclcpp::Time & time,
    const types::InputChannel & channel_info) = 0;

  virtual bool conditionedUpdate(
    const types::DynamicObject & measurement, const types::DynamicObject & prediction,
    const rclcpp::Time & measurement_time, const types::InputChannel & channel_info);

  // Selects the update path for a given measurement.
  // NORMAL      — standard Kalman update (with optional shape-filter history accumulation)
  // TRY_EXTENSION — attempt extension update via shape filter; fall back to CONDITIONED if unstable
  // CONDITIONED — edge-aligned / weak conditioned update; shape management is bypassed entirely
  virtual UpdatePath selectUpdatePath(bool trust_extension, bool has_significant_shape_change) const
  {
    (void)trust_extension;
    (void)has_significant_shape_change;
    return UpdatePath::NORMAL;
  }

public:
  virtual bool getTrackedObject(
    const rclcpp::Time & time, types::DynamicObject & object,
    const bool to_publish = false) const = 0;
  virtual bool predict(const rclcpp::Time & time) = 0;

  // Kinematics single source of truth: fill pose/twist/covariances from the motion model at `time`.
  // Excludes shape — the kinematics counterpart to assembleShapeTo().
  // Composite trackers forward to the active inner tracker.
  virtual bool getMotionState(
    const rclcpp::Time & time, geometry_msgs::msg::Pose & pose, std::array<double, 36> & pose_cov,
    geometry_msgs::msg::Twist & twist, std::array<double, 36> & twist_cov) const = 0;

  // Time of the motion model's latest state (last predict or update). Used by the covariance /
  // distance queries that evaluate the state "now". Composite trackers forward to the active inner.
  virtual rclcpp::Time getStateTime() const = 0;

  virtual void setEgoPose(const std::optional<geometry_msgs::msg::Point> & ego_pos)
  {
    getShapeModel().setEgoPose(ego_pos);
  }

  virtual void setOrientationAvailability(
    const types::OrientationAvailability & orientation_availability)
  {
    kinematics_.orientation_availability = orientation_availability;
  }
};

}  // namespace autoware::multi_object_tracker

#endif  // AUTOWARE__MULTI_OBJECT_TRACKER__TRACKER__TRACKERS__TRACKER_BASE_HPP_
