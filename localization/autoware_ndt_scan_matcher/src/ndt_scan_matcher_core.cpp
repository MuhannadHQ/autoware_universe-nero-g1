// Copyright 2015-2019 Autoware Foundation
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

#include "autoware/ndt_scan_matcher/ndt_scan_matcher_core.hpp"

#include "autoware/localization_util/matrix_type.hpp"
#include "autoware/localization_util/tree_structured_parzen_estimator.hpp"
#include "autoware/localization_util/util_func.hpp"
#include "autoware/ndt_scan_matcher/ndt_omp/estimate_covariance.hpp"
#include "autoware/ndt_scan_matcher/particle.hpp"

#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/transform/transforms.hpp>

#include <pcl_conversions/pcl_conversions.h>

#include <memory>
#include <string>
#include <tuple>
#include <vector>

#ifdef ROS_DISTRO_GALACTIC
#include <tf2_eigen/tf2_eigen.h>
#else
#include <tf2_eigen/tf2_eigen.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iomanip>
#include <random>
#include <thread>
#include <utility>

namespace autoware::ndt_scan_matcher
{
using autoware::localization_util::exchange_color_crc;
using autoware::localization_util::matrix4f_to_pose;
using autoware::localization_util::point_to_vector3d;
using autoware::localization_util::pose_to_matrix4f;

using autoware::localization_util::SmartPoseBuffer;
using autoware::localization_util::TreeStructuredParzenEstimator;
using autoware_utils::DiagnosticsInterface;

autoware_internal_debug_msgs::msg::Float32Stamped make_float32_stamped(
  const builtin_interfaces::msg::Time & stamp, const float data)
{
  using T = autoware_internal_debug_msgs::msg::Float32Stamped;
  return autoware_internal_debug_msgs::build<T>().stamp(stamp).data(data);
}

autoware_internal_debug_msgs::msg::Int32Stamped make_int32_stamped(
  const builtin_interfaces::msg::Time & stamp, const int32_t data)
{
  using T = autoware_internal_debug_msgs::msg::Int32Stamped;
  return autoware_internal_debug_msgs::build<T>().stamp(stamp).data(data);
}

std::array<double, 36> rotate_covariance(
  const std::array<double, 36> & src_covariance, const Eigen::Matrix3d & rotation)
{
  std::array<double, 36> ret_covariance = src_covariance;

  Eigen::Matrix3d src_cov;
  src_cov << src_covariance[0], src_covariance[1], src_covariance[2], src_covariance[6],
    src_covariance[7], src_covariance[8], src_covariance[12], src_covariance[13],
    src_covariance[14];

  Eigen::Matrix3d ret_cov;
  ret_cov = rotation * src_cov * rotation.transpose();

  for (Eigen::Index i = 0; i < 3; ++i) {
    ret_covariance[i] = ret_cov(0, i);
    ret_covariance[i + 6] = ret_cov(1, i);
    ret_covariance[i + 12] = ret_cov(2, i);
  }

  return ret_covariance;
}

NDTScanMatcher::NDTScanMatcher(const rclcpp::NodeOptions & options)
: Node("ndt_scan_matcher", options),
  tf2_broadcaster_(*this),
  tf2_buffer_(this->get_clock()),
  tf2_listener_(tf2_buffer_),
  ndt_ptr_(new NormalDistributionsTransform),
  is_activated_(false),
  param_(this)
{
  timer_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::CallbackGroup::SharedPtr initial_pose_callback_group =
    this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::CallbackGroup::SharedPtr sensor_callback_group =
    this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  auto initial_pose_sub_opt = rclcpp::SubscriptionOptions();
  initial_pose_sub_opt.callback_group = initial_pose_callback_group;
  auto sensor_sub_opt = rclcpp::SubscriptionOptions();
  sensor_sub_opt.callback_group = sensor_callback_group;

  constexpr double map_update_dt = 1.0;
  constexpr auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(map_update_dt));
  map_update_timer_ = rclcpp::create_timer(
    this, this->get_clock(), period_ns, std::bind(&NDTScanMatcher::callback_timer, this),
    timer_callback_group_);
  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "ekf_pose_with_covariance", 100,
    std::bind(&NDTScanMatcher::callback_initial_pose, this, std::placeholders::_1),
    initial_pose_sub_opt);
  sensor_points_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "points_raw", rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&NDTScanMatcher::callback_sensor_points, this, std::placeholders::_1),
    sensor_sub_opt);

  // [nero 2026-12-03 LOCLOST] NERO_NDT_GNSS_RESEED=<horizontal_m>[,<height_m>[,<max_sigma_m>]]
  // (unset = upstream; "2.0,1.0" = the tested values). On 29 Nov 18:07:48 the EKF-seeded match
  // stayed on the lower of two map ground layers 2.2 m apart while the RTK fix (1 cm) was good; the
  // pose was lost 14.6 m. With the switch, when the EKF-seeded result is more than horizontal_m
  // (horizontally) or height_m (in height) from a good RTK fix, and either that match failed
  // (iteration limit or score) or this held for 2 scans, the scan is matched once more from the EKF
  // guess with the disagreeing part (x, y and/or z) taken from the fix. That result replaces the
  // EKF-seeded one only if it converged, scores above the threshold, ends within the trigger + 0.5
  // m of the fix, and - when the EKF-seeded match had converged - scores no lower and ends at least
  // 0.3 m nearer the fix (a different optimum). If it moves the pose more than 1 m horizontally,
  // the EKF is also reset to it (/initialpose3d, carried to the EKF's latest stamp by the EKF's own
  // motion since the scan). A rejected try after a converged EKF-seeded match backs off 1 s. Input:
  // the GNSS pose the regularization uses (/sensing/gnss/pose_with_covariance from gnss_poser).
  if (const char * env = std::getenv("NERO_NDT_GNSS_RESEED")) {
    double horizontal_m = 0.0;
    double height_m = nero_reseed_.height_m;
    double max_sigma_m = nero_reseed_.max_sigma_m;
    const int n = std::sscanf(env, "%lf,%lf,%lf", &horizontal_m, &height_m, &max_sigma_m);
    if (n >= 1 && horizontal_m > 0.0 && height_m > 0.0 && max_sigma_m > 0.0) {
      nero_reseed_.enabled = true;
      nero_reseed_.horizontal_m = horizontal_m;
      nero_reseed_.height_m = height_m;
      nero_reseed_.max_sigma_m = max_sigma_m;
      nero_gnss_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "regularization_pose_with_covariance", 10,
        std::bind(&NDTScanMatcher::callback_nero_gnss_pose, this, std::placeholders::_1),
        initial_pose_sub_opt);
      nero_ekf_reset_pub_ =
        this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose3d", 10);
      RCLCPP_INFO(
        get_logger(),
        "[NERO_NDT_GNSS_RESEED] on: horizontal %.2f m, height %.2f m, RTK sigma <= %.2f m, EKF "
        "reset above %.2f m",
        horizontal_m, height_m, max_sigma_m, nero_reseed_.reset_m);
    }
  }

  // Only if regularization is enabled, subscribe to the regularization base pose
  if (param_.ndt_regularization_enable) {
    // NOTE: The reason that the regularization subscriber does not belong to the
    // sensor_callback_group is to ensure that the regularization callback is called even if
    // sensor_callback takes long time to process.
    // Both callback_initial_pose and callback_regularization_pose must not miss receiving data for
    // proper interpolation.
    regularization_pose_sub_ =
      this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "regularization_pose_with_covariance", 10,
        std::bind(&NDTScanMatcher::callback_regularization_pose, this, std::placeholders::_1),
        initial_pose_sub_opt);
    const double value_as_unlimited = 1000.0;
    regularization_pose_buffer_ =
      std::make_unique<SmartPoseBuffer>(this->get_logger(), value_as_unlimited, value_as_unlimited);

    diagnostics_regularization_pose_ =
      std::make_unique<DiagnosticsInterface>(this, "regularization_pose_subscriber_status");
  }

  sensor_aligned_pose_pub_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>("points_aligned", 10);
  no_ground_points_aligned_pose_pub_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>("points_aligned_no_ground", 10);
  ndt_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("ndt_pose", 10);
  ndt_pose_with_covariance_pub_ =
    this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "ndt_pose_with_covariance", 10);
  initial_pose_with_covariance_pub_ =
    this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initial_pose_with_covariance", 10);
  multi_ndt_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("multi_ndt_pose", 10);
  multi_initial_pose_pub_ =
    this->create_publisher<geometry_msgs::msg::PoseArray>("multi_initial_pose", 10);
  exe_time_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>("exe_time_ms", 10);
  transform_probability_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "transform_probability", 10);
  nearest_voxel_transformation_likelihood_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "nearest_voxel_transformation_likelihood", 10);
  voxel_score_points_pub_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>("voxel_score_points", 10);
  no_ground_transform_probability_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "no_ground_transform_probability", 10);
  no_ground_nearest_voxel_transformation_likelihood_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "no_ground_nearest_voxel_transformation_likelihood", 10);
  iteration_num_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Int32Stamped>("iteration_num", 10);
  initial_to_result_relative_pose_pub_ =
    this->create_publisher<geometry_msgs::msg::PoseStamped>("initial_to_result_relative_pose", 10);
  initial_to_result_distance_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "initial_to_result_distance", 10);
  initial_to_result_distance_old_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "initial_to_result_distance_old", 10);
  initial_to_result_distance_new_pub_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "initial_to_result_distance_new", 10);
  ndt_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("ndt_marker", 10);
  ndt_monte_carlo_initial_pose_marker_pub_ =
    this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "monte_carlo_initial_pose_marker", 10);

  service_ = this->create_service<tier4_localization_msgs::srv::PoseWithCovarianceStamped>(
    "ndt_align_srv",
    std::bind(
      &NDTScanMatcher::service_ndt_align, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS().get_rmw_qos_profile(), sensor_callback_group);
  service_trigger_node_ = this->create_service<std_srvs::srv::SetBool>(
    "trigger_node_srv",
    std::bind(
      &NDTScanMatcher::service_trigger_node, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS().get_rmw_qos_profile(), sensor_callback_group);

  ndt_ptr_->setParams(param_.ndt);

  initial_pose_buffer_ = std::make_unique<SmartPoseBuffer>(
    this->get_logger(), param_.validation.initial_pose_timeout_sec,
    param_.validation.initial_pose_distance_tolerance_m);

  map_update_module_ =
    std::make_unique<MapUpdateModule>(this, &ndt_ptr_mtx_, ndt_ptr_, param_.dynamic_map_loading);

  diagnostics_scan_points_ = std::make_unique<DiagnosticsInterface>(this, "scan_matching_status");
  diagnostics_initial_pose_ =
    std::make_unique<nero_diag::RateLimitedDiagnostics>(this, "initial_pose_subscriber_status");
  diagnostics_map_update_ = std::make_unique<DiagnosticsInterface>(this, "map_update_status");
  diagnostics_ndt_align_ = std::make_unique<DiagnosticsInterface>(this, "ndt_align_service_status");
  diagnostics_trigger_node_ =
    std::make_unique<DiagnosticsInterface>(this, "trigger_node_service_status");

  logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);
}

void NDTScanMatcher::callback_timer()
{
  const rclcpp::Time ros_time_now = this->now();

  diagnostics_map_update_->clear();

  diagnostics_map_update_->add_key_value("timer_callback_time_stamp", ros_time_now.nanoseconds());

  map_update_module_->callback_timer(is_activated_, latest_ekf_position_, diagnostics_map_update_);

  diagnostics_map_update_->publish(ros_time_now);
}

void NDTScanMatcher::callback_initial_pose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr initial_pose_msg_ptr)
{
  diagnostics_initial_pose_->clear();

  callback_initial_pose_main(initial_pose_msg_ptr);

  diagnostics_initial_pose_->publish(initial_pose_msg_ptr->header.stamp);
}

void NDTScanMatcher::callback_initial_pose_main(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr initial_pose_msg_ptr)
{
  diagnostics_initial_pose_->add_key_value(
    "topic_time_stamp",
    static_cast<rclcpp::Time>(initial_pose_msg_ptr->header.stamp).nanoseconds());

  // check is_activated
  diagnostics_initial_pose_->add_key_value("is_activated", static_cast<bool>(is_activated_));
  if (!is_activated_) {
    std::stringstream message;
    message << "Node is not activated.";
    diagnostics_initial_pose_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return;
  }

  // check is_expected_frame_id
  const bool is_expected_frame_id =
    (initial_pose_msg_ptr->header.frame_id == param_.frame.map_frame);
  diagnostics_initial_pose_->add_key_value("is_expected_frame_id", is_expected_frame_id);
  if (!is_expected_frame_id) {
    std::stringstream message;
    message << "Received initial pose message with frame_id "
            << initial_pose_msg_ptr->header.frame_id << ", but expected " << param_.frame.map_frame
            << ". Please check the frame_id in the input topic and ensure it is correct.";
    diagnostics_initial_pose_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR, message.str());
    return;
  }

  initial_pose_buffer_->push_back(initial_pose_msg_ptr);

  {
    // latest_ekf_position_ is also used by callback_timer, so it is necessary to acquire the lock
    std::lock_guard<std::mutex> lock(latest_ekf_position_mtx_);
    latest_ekf_position_ = initial_pose_msg_ptr->pose.pose.position;
    nero_latest_ekf_pose_ = initial_pose_msg_ptr;  // [nero 2026-12-03 LOCLOST] NERO_NDT_GNSS_RESEED
  }
}

// [nero 2026-12-03 LOCLOST] NERO_NDT_GNSS_RESEED: keep the last 3 s of GNSS poses
void NDTScanMatcher::callback_nero_gnss_pose(
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr gnss_pose_msg_ptr)
{
  if (gnss_pose_msg_ptr->header.frame_id != param_.frame.map_frame) {
    return;
  }
  std::lock_guard<std::mutex> lock(nero_gnss_mtx_);
  const rclcpp::Time t = gnss_pose_msg_ptr->header.stamp;
  if (!nero_gnss_buf_.empty() && t < rclcpp::Time(nero_gnss_buf_.back()->header.stamp)) {
    nero_gnss_buf_.clear();  // time went back (replay restart)
  }
  nero_gnss_buf_.push_back(gnss_pose_msg_ptr);
  while (!nero_gnss_buf_.empty() &&
         (t - rclcpp::Time(nero_gnss_buf_.front()->header.stamp)).seconds() > 3.0) {
    nero_gnss_buf_.pop_front();
  }
}

// [nero 2026-12-03 LOCLOST] NERO_NDT_GNSS_RESEED: the RTK position at a scan stamp (interpolated
// between fixes <= 0.5 s apart, extrapolated <= 0.3 s past the newest), only from fixes with
// horizontal sigma <= max_sigma_m; height only if its sigma
// <= 2 x max_sigma_m.
std::optional<NDTScanMatcher::NeroGnssFix> NDTScanMatcher::nero_gnss_at(
  const rclcpp::Time & target_time)
{
  auto fix = nero_gnss_position_at(target_time);
  if (!fix) {
    return fix;
  }
  // direction of travel: the newest good fix at or before the target vs one 0.8-2.0 s older, >= 1.5
  // m apart
  std::lock_guard<std::mutex> lock(nero_gnss_mtx_);
  const double s2 = nero_reseed_.max_sigma_m * nero_reseed_.max_sigma_m;
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr newest;
  for (auto it = nero_gnss_buf_.rbegin(); it != nero_gnss_buf_.rend(); ++it) {
    if (rclcpp::Time((*it)->header.stamp) <= target_time && (*it)->pose.covariance[0] <= s2) {
      newest = *it;
      break;
    }
  }
  if (newest) {
    for (const auto & m : nero_gnss_buf_) {
      const double dt =
        (rclcpp::Time(newest->header.stamp) - rclcpp::Time(m->header.stamp)).seconds();
      if (dt > 2.0 || m->pose.covariance[0] > s2) {
        continue;
      }
      if (dt < 0.8) {
        break;
      }
      const double dx = newest->pose.pose.position.x - m->pose.pose.position.x;
      const double dy = newest->pose.pose.position.y - m->pose.pose.position.y;
      if (std::hypot(dx, dy) >= 1.5) {
        fix->track_yaw = std::atan2(dy, dx);
        fix->track_ok = true;
      }
      break;
    }
  }
  return fix;
}

std::optional<NDTScanMatcher::NeroGnssFix> NDTScanMatcher::nero_gnss_position_at(
  const rclcpp::Time & target_time)
{
  std::lock_guard<std::mutex> lock(nero_gnss_mtx_);
  const double s2 = nero_reseed_.max_sigma_m * nero_reseed_.max_sigma_m;
  const auto good = [&](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & m) {
    return m->pose.covariance[0] <= s2 && m->pose.covariance[7] <= s2;
  };
  const auto z_good = [&](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & m) {
    return m->pose.covariance[14] <= 4.0 * s2;
  };
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr
    a;  // newest at or before the target
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr a0;  // the one before a
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr b;   // oldest after the target
  for (const auto & m : nero_gnss_buf_) {
    if (rclcpp::Time(m->header.stamp) <= target_time) {
      a0 = a;
      a = m;
    } else {
      b = m;
      break;
    }
  }
  const auto lerp = [](
                      const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & p,
                      const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr & q,
                      const double r, const bool z_ok) {
    NeroGnssFix f;
    f.x = p->pose.pose.position.x + r * (q->pose.pose.position.x - p->pose.pose.position.x);
    f.y = p->pose.pose.position.y + r * (q->pose.pose.position.y - p->pose.pose.position.y);
    f.z = p->pose.pose.position.z + r * (q->pose.pose.position.z - p->pose.pose.position.z);
    f.z_ok = z_ok;
    return f;
  };
  if (a && b && good(a) && good(b)) {
    const double span = (rclcpp::Time(b->header.stamp) - rclcpp::Time(a->header.stamp)).seconds();
    if (span > 0.0 && span <= 0.5) {
      return lerp(
        a, b, (target_time - rclcpp::Time(a->header.stamp)).seconds() / span,
        z_good(a) && z_good(b));
    }
  }
  if (a && a0 && good(a) && good(a0)) {
    const double span = (rclcpp::Time(a->header.stamp) - rclcpp::Time(a0->header.stamp)).seconds();
    const double ahead = (target_time - rclcpp::Time(a->header.stamp)).seconds();
    if (span > 0.0 && span <= 0.5 && ahead <= 0.3) {
      return lerp(a0, a, 1.0 + ahead / span, z_good(a) && z_good(a0));
    }
  }
  return std::nullopt;
}

// [nero 2026-12-03 LOCLOST] NERO_NDT_GNSS_RESEED: decide, match from the RTK fix, accept or not,
// reset the EKF if needed. Called with ndt_ptr_mtx_ held, after the EKF-seeded match of the scan
// already in ndt_ptr_.
std::optional<NDTScanMatcher::NeroReseedResult> NDTScanMatcher::nero_try_gnss_reseed(
  const rclcpp::Time & sensor_ros_time, const geometry_msgs::msg::Pose & guess_pose,
  const pclomp::NdtResult & ekf_seeded_result, const double ekf_seeded_score,
  const bool ekf_seeded_converged, const double score_threshold)
{
  const auto fix = nero_gnss_at(sensor_ros_time);
  if (!fix) {
    nero_disagree_scans_ = 0;
    diagnostics_scan_points_->add_key_value("nero_rtk_available", false);
    return std::nullopt;
  }
  const geometry_msgs::msg::Pose ekf_pose = matrix4f_to_pose(ekf_seeded_result.pose);
  const double dh = std::hypot(ekf_pose.position.x - fix->x, ekf_pose.position.y - fix->y);
  const double dv = fix->z_ok ? std::abs(ekf_pose.position.z - fix->z) : 0.0;
  diagnostics_scan_points_->add_key_value("nero_rtk_available", true);
  diagnostics_scan_points_->add_key_value("nero_rtk_horizontal_m", dh);
  diagnostics_scan_points_->add_key_value("nero_rtk_height_m", fix->z_ok ? dv : -1.0);
  const bool far_h = dh > nero_reseed_.horizontal_m;
  const bool far_v = dv > nero_reseed_.height_m;
  nero_disagree_scans_ = (far_h || far_v) ? nero_disagree_scans_ + 1 : 0;
  const bool fire = (far_h || far_v) && (!ekf_seeded_converged || nero_disagree_scans_ >= 2);
  if (!fire || (nero_backoff_until_ && sensor_ros_time < *nero_backoff_until_)) {
    return std::nullopt;
  }

  // match once more from the EKF guess, with the part that disagrees taken from the fix (the
  // healthy horizontal offset to RTK is ~1 m at speed: map<->RTK offset + scan time lag; seeding x,
  // y from RTK when only the height is wrong costs iterations)
  Eigen::Matrix4f seed = pose_to_matrix4f(guess_pose);
  if (far_h) {
    seed(0, 3) = static_cast<float>(fix->x);
    seed(1, 3) = static_cast<float>(fix->y);
    // lost horizontally = dead reckoning, whose heading drifts too: head along the RTK track
    // (reversed when the EKF heading points the other way: backing up)
    if (fix->track_ok) {
      const double guess_yaw = std::atan2(seed(1, 0), seed(0, 0));
      double yaw = fix->track_yaw;
      if (std::abs(std::remainder(yaw - guess_yaw, 2.0 * M_PI)) > M_PI / 2.0) {
        yaw += M_PI;
      }
      const float d_yaw = static_cast<float>(std::remainder(yaw - guess_yaw, 2.0 * M_PI));
      seed.block<3, 3>(0, 0) =
        Eigen::AngleAxisf(d_yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix() *
        seed.block<3, 3>(0, 0);
    }
  }
  if (far_v) {
    seed(2, 3) = static_cast<float>(fix->z);
  }
  auto reseed_cloud = std::make_shared<pcl::PointCloud<PointSource>>();
  ndt_ptr_->align(*reseed_cloud, seed);
  NeroReseedResult out;
  out.ndt_result = ndt_ptr_->getResult();
  out.seed = seed;
  out.score =
    (param_.score_estimation.converged_param_type == ConvergedParamType::TRANSFORM_PROBABILITY)
      ? out.ndt_result.transform_probability
      : out.ndt_result.nearest_voxel_transformation_likelihood;
  std::vector<geometry_msgs::msg::Pose> transformation_msg_array;
  for (const auto & pose_matrix : out.ndt_result.transformation_array) {
    transformation_msg_array.push_back(matrix4f_to_pose(pose_matrix));
  }
  const bool converged = (out.ndt_result.iteration_num < ndt_ptr_->getMaximumIterations() ||
                          count_oscillation(transformation_msg_array) > 10) &&
                         out.score > score_threshold;
  const geometry_msgs::msg::Pose pose = matrix4f_to_pose(out.ndt_result.pose);
  const double dh2 = std::hypot(pose.position.x - fix->x, pose.position.y - fix->y);
  const double dv2 = fix->z_ok ? std::abs(pose.position.z - fix->z) : 0.0;
  const bool near_fix = dh2 <= nero_reseed_.horizontal_m + nero_reseed_.accept_margin_m &&
                        dv2 <= nero_reseed_.height_m + nero_reseed_.accept_margin_m;
  // a converged EKF-seeded match is replaced only by a different optimum: at least 0.3 m nearer the
  // fix and not lower scored
  const bool better = !ekf_seeded_converged || (out.score >= ekf_seeded_score &&
                                                std::hypot(dh2, dv2) <= std::hypot(dh, dv) - 0.3);
  const double jump =
    std::hypot(pose.position.x - guess_pose.position.x, pose.position.y - guess_pose.position.y);
  const char * why = !converged  ? "not converged"
                     : !near_fix ? "far from the fix"
                     : !better   ? "not better"
                                 : "";
  RCLCPP_WARN(
    get_logger(),
    "[NERO_NDT_GNSS_RESEED] scan %.3f: EKF-seeded %s (score %.3f, it %d, %.2f m / height %.2f m "
    "off RTK) -> RTK-seeded "
    "score %.3f it %d, %.2f m / height %.2f m off RTK, %.2f m from the EKF guess: %s%s",
    sensor_ros_time.seconds(), ekf_seeded_converged ? "converged" : "failed", ekf_seeded_score,
    ekf_seeded_result.iteration_num, dh, dv, out.score, out.ndt_result.iteration_num, dh2, dv2,
    jump, (converged && near_fix && better) ? "ACCEPTED" : "rejected, ", why);
  diagnostics_scan_points_->add_key_value(
    "nero_gnss_reseed", (converged && near_fix && better) ? 1 : -1);
  if (!(converged && near_fix && better)) {
    if (ekf_seeded_converged) {  // a healthy match the fix disagrees with: try again in 1 s, not
                                 // every scan
      nero_backoff_until_ = sensor_ros_time + rclcpp::Duration::from_seconds(1.0);
    }
    return std::nullopt;
  }
  nero_backoff_until_.reset();
  nero_disagree_scans_ = 0;

  // a horizontal jump the EKF would gate out: reset the EKF to the accepted pose, carried to the
  // EKF's latest stamp by the EKF's own motion since the scan (the EKF is wrong in place, not in
  // its short-term motion)
  if (
    jump > nero_reseed_.reset_m &&
    (!nero_last_reset_ || (sensor_ros_time - *nero_last_reset_).seconds() > 3.0)) {
    geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr latest;
    {
      std::lock_guard<std::mutex> lock(latest_ekf_position_mtx_);
      latest = nero_latest_ekf_pose_;
    }
    const Eigen::Matrix4f to_latest =
      latest ? Eigen::Matrix4f(
                 pose_to_matrix4f(guess_pose).inverse() * pose_to_matrix4f(latest->pose.pose))
             : Eigen::Matrix4f::Identity();
    geometry_msgs::msg::PoseWithCovarianceStamped reset;
    reset.header.frame_id = param_.frame.map_frame;
    reset.header.stamp = latest ? rclcpp::Time(latest->header.stamp) : sensor_ros_time;
    reset.pose.pose = matrix4f_to_pose(out.ndt_result.pose * to_latest);
    reset.pose.covariance[0] = 0.04;     // x: 0.2 m
    reset.pose.covariance[7] = 0.04;     // y
    reset.pose.covariance[14] = 0.01;    // z
    reset.pose.covariance[21] = 0.0003;  // roll
    reset.pose.covariance[28] = 0.0003;  // pitch
    reset.pose.covariance[35] = 0.0012;  // yaw: 2 deg
    nero_ekf_reset_pub_->publish(reset);
    initial_pose_buffer_->clear();
    nero_last_reset_ = sensor_ros_time;
    RCLCPP_WARN(
      get_logger(),
      "[NERO_NDT_GNSS_RESEED] EKF reset by %.2f m to (%.2f, %.2f) at %.3f (scan %.3f + %.3f s of "
      "the EKF's own motion)",
      jump, reset.pose.pose.position.x, reset.pose.pose.position.y,
      rclcpp::Time(reset.header.stamp).seconds(), sensor_ros_time.seconds(),
      (rclcpp::Time(reset.header.stamp) - sensor_ros_time).seconds());
    diagnostics_scan_points_->add_key_value("nero_gnss_reseed", 2);
  }
  return out;
}

void NDTScanMatcher::callback_regularization_pose(
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose_conv_msg_ptr)
{
  diagnostics_regularization_pose_->clear();

  diagnostics_regularization_pose_->add_key_value(
    "topic_time_stamp", static_cast<rclcpp::Time>(pose_conv_msg_ptr->header.stamp).nanoseconds());

  regularization_pose_buffer_->push_back(pose_conv_msg_ptr);

  diagnostics_regularization_pose_->publish(pose_conv_msg_ptr->header.stamp);
}

void NDTScanMatcher::callback_sensor_points(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr sensor_points_msg_in_sensor_frame)
{
  // clear diagnostics
  diagnostics_scan_points_->clear();

  // scan matching
  const bool is_succeed_scan_matching =
    callback_sensor_points_main(sensor_points_msg_in_sensor_frame);

  // check skipping_publish_num
  static int64_t skipping_publish_num = 0;
  skipping_publish_num =
    ((is_succeed_scan_matching || !is_activated_) ? 0 : (skipping_publish_num + 1));
  diagnostics_scan_points_->add_key_value("skipping_publish_num", skipping_publish_num);
  if (skipping_publish_num >= param_.validation.skipping_publish_num) {
    std::stringstream message;
    message << "skipping_publish_num exceed limit (" << skipping_publish_num << " times).";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
  }

  diagnostics_scan_points_->publish(sensor_points_msg_in_sensor_frame->header.stamp);
}

bool NDTScanMatcher::callback_sensor_points_main(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr sensor_points_msg_in_sensor_frame)
{
  const auto exe_start_time = std::chrono::system_clock::now();

  // check topic_time_stamp
  const rclcpp::Time sensor_ros_time = sensor_points_msg_in_sensor_frame->header.stamp;
  diagnostics_scan_points_->add_key_value("topic_time_stamp", sensor_ros_time.nanoseconds());

  // check sensor_points_size
  const size_t sensor_points_size = sensor_points_msg_in_sensor_frame->width;
  diagnostics_scan_points_->add_key_value("sensor_points_size", sensor_points_size);
  if (sensor_points_size == 0) {
    std::stringstream message;
    message << "Sensor points is empty.";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return false;
  }

  // check sensor_points_delay_time_sec
  const double sensor_points_delay_time_sec =
    (this->now() - sensor_points_msg_in_sensor_frame->header.stamp).seconds();
  diagnostics_scan_points_->add_key_value(
    "sensor_points_delay_time_sec", sensor_points_delay_time_sec);
  if (sensor_points_delay_time_sec > param_.sensor_points.timeout_sec) {
    std::stringstream message;
    message << "sensor points is experiencing latency."
            << "The delay time is " << sensor_points_delay_time_sec << "[sec] "
            << "(the tolerance is " << param_.sensor_points.timeout_sec << "[sec]).";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());

    // If the delay time of the LiDAR topic exceeds the delay compensation time of ekf_localizer,
    // even if further processing continues, the estimated result will be rejected by ekf_localizer.
    // Therefore, it would be acceptable to exit the function here.
    // However, for now, we will continue the processing as it is.

    // return false;
  }

  // preprocess input pointcloud
  pcl::shared_ptr<pcl::PointCloud<PointSource>> sensor_points_in_sensor_frame(
    new pcl::PointCloud<PointSource>);
  pcl::shared_ptr<pcl::PointCloud<PointSource>> sensor_points_in_baselink_frame(
    new pcl::PointCloud<PointSource>);
  const std::string & sensor_frame = sensor_points_msg_in_sensor_frame->header.frame_id;

  pcl::fromROSMsg(*sensor_points_msg_in_sensor_frame, *sensor_points_in_sensor_frame);

  // transform sensor points from sensor-frame to base_link
  try {
    transform_sensor_measurement(
      sensor_frame, param_.frame.base_frame, sensor_points_in_sensor_frame,
      sensor_points_in_baselink_frame);
  } catch (const std::exception & ex) {
    std::stringstream message;
    message << ex.what() << ". Please publish TF " << sensor_frame << " to "
            << param_.frame.base_frame;
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR, message.str());
    RCLCPP_ERROR_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
    diagnostics_scan_points_->add_key_value("is_succeed_transform_sensor_points", false);
    return false;
  }
  diagnostics_scan_points_->add_key_value("is_succeed_transform_sensor_points", true);

  // check sensor_points_max_distance
  double max_distance = 0.0;
  for (const auto & point : sensor_points_in_baselink_frame->points) {
    const double distance = std::hypot(point.x, point.y, point.z);
    max_distance = std::max(max_distance, distance);
  }

  diagnostics_scan_points_->add_key_value("sensor_points_max_distance", max_distance);
  if (max_distance < param_.sensor_points.required_distance) {
    std::stringstream message;
    message << "Max distance of sensor points = " << std::fixed << std::setprecision(3)
            << max_distance << " [m] < " << param_.sensor_points.required_distance << " [m]";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return false;
  }

  // lock mutex
  std::lock_guard<std::mutex> lock(ndt_ptr_mtx_);

  // set sensor points to ndt class
  ndt_ptr_->setInputSource(sensor_points_in_baselink_frame);

  // check is_activated
  diagnostics_scan_points_->add_key_value("is_activated", static_cast<bool>(is_activated_));
  if (!is_activated_) {
    std::stringstream message;
    message << "Node is not activated.";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return false;
  }

  // calculate initial pose
  std::optional<SmartPoseBuffer::InterpolateResult> interpolation_result_opt =
    initial_pose_buffer_->interpolate(sensor_ros_time);

  // check is_succeed_interpolate_initial_pose
  const bool is_succeed_interpolate_initial_pose = (interpolation_result_opt != std::nullopt);
  diagnostics_scan_points_->add_key_value(
    "is_succeed_interpolate_initial_pose", is_succeed_interpolate_initial_pose);
  if (!is_succeed_interpolate_initial_pose) {
    std::stringstream message;
    message << "Couldn't interpolate pose. Please verify that "
               "(1) the initial pose topic (primarily come from the EKF) is being published, and "
               "(2) the timestamps of the sensor PCD messages and pose messages are synchronized "
               "correctly.";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return false;
  }

  initial_pose_buffer_->pop_old(sensor_ros_time);
  const SmartPoseBuffer::InterpolateResult & interpolation_result =
    interpolation_result_opt.value();

  // if regularization is enabled and available, set pose to NDT for regularization
  if (param_.ndt_regularization_enable) {
    add_regularization_pose(sensor_ros_time);
  }

  // Warn if the lidar has gone out of the map range
  if (map_update_module_->out_of_map_range(
        interpolation_result.interpolated_pose.pose.pose.position)) {
    std::stringstream msg;

    msg << "Lidar has gone out of the map range";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, msg.str());

    RCLCPP_WARN_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, msg.str());
  }

  // check is_set_map_points
  const bool is_set_map_points = (ndt_ptr_->getInputTarget() != nullptr);
  diagnostics_scan_points_->add_key_value("is_set_map_points", is_set_map_points);
  if (!is_set_map_points) {
    std::stringstream message;
    message << "Map points is not set.";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return false;
  }

  // perform ndt scan matching
  const Eigen::Matrix4f initial_pose_matrix =
    pose_to_matrix4f(interpolation_result.interpolated_pose.pose.pose);
  auto output_cloud = std::make_shared<pcl::PointCloud<PointSource>>();
  ndt_ptr_->align(*output_cloud, initial_pose_matrix);
  pclomp::NdtResult ndt_result =
    ndt_ptr_->getResult();  // [nero LOCLOST] not const: NERO_NDT_GNSS_RESEED may replace it

  geometry_msgs::msg::Pose result_pose_msg = matrix4f_to_pose(ndt_result.pose);
  std::vector<geometry_msgs::msg::Pose> transformation_msg_array;
  for (const auto & pose_matrix : ndt_result.transformation_array) {
    geometry_msgs::msg::Pose pose_ros = matrix4f_to_pose(pose_matrix);
    transformation_msg_array.push_back(pose_ros);
  }

  // check iteration_num
  diagnostics_scan_points_->add_key_value("iteration_num", ndt_result.iteration_num);
  const bool is_ok_iteration_num = (ndt_result.iteration_num < ndt_ptr_->getMaximumIterations());
  if (!is_ok_iteration_num) {
    std::stringstream message;
    message << "The number of iterations has reached its upper limit. The number of iterations: "
            << ndt_result.iteration_num << ", Limit: " << ndt_ptr_->getMaximumIterations() << ".";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
  }

  // check local_optimal_solution_oscillation_num
  constexpr int oscillation_num_threshold = 10;
  const int oscillation_num = count_oscillation(transformation_msg_array);
  diagnostics_scan_points_->add_key_value(
    "local_optimal_solution_oscillation_num", oscillation_num);
  const bool is_local_optimal_solution_oscillation = (oscillation_num > oscillation_num_threshold);
  if (is_local_optimal_solution_oscillation) {
    std::stringstream message;
    message << "There is a possibility of oscillation in a local minimum";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
  }

  // check score
  diagnostics_scan_points_->add_key_value(
    "transform_probability", ndt_result.transform_probability);
  diagnostics_scan_points_->add_key_value(
    "nearest_voxel_transformation_likelihood", ndt_result.nearest_voxel_transformation_likelihood);
  double score = 0.0;
  double score_threshold = 0.0;
  if (param_.score_estimation.converged_param_type == ConvergedParamType::TRANSFORM_PROBABILITY) {
    score = ndt_result.transform_probability;
    score_threshold = param_.score_estimation.converged_param_transform_probability;
  } else if (
    param_.score_estimation.converged_param_type ==
    ConvergedParamType::NEAREST_VOXEL_TRANSFORMATION_LIKELIHOOD) {
    score = ndt_result.nearest_voxel_transformation_likelihood;
    score_threshold =
      param_.score_estimation.converged_param_nearest_voxel_transformation_likelihood;
  } else {
    std::stringstream message;
    message << "Unknown converged param type. Please check `score_estimation.converged_param_type`";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR, message.str());
    return false;
  }

  // check score diff
  const std::vector<float> & tp_array = ndt_result.transform_probability_array;
  if (static_cast<int>(tp_array.size()) != ndt_result.iteration_num + 1) {
    // only publish warning to /diagnostics, not skip publishing pose
    std::stringstream message;
    message << "transform_probability_array size is not equal to iteration_num + 1."
            << " transform_probability_array size: " << tp_array.size()
            << ", iteration_num: " << ndt_result.iteration_num;
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
  } else {
    const float diff = tp_array.back() - tp_array.front();
    diagnostics_scan_points_->add_key_value("transform_probability_diff", diff);
    diagnostics_scan_points_->add_key_value("transform_probability_before", tp_array.front());
  }
  const std::vector<float> & nvtl_array = ndt_result.nearest_voxel_transformation_likelihood_array;
  if (static_cast<int>(nvtl_array.size()) != ndt_result.iteration_num + 1) {
    // only publish warning to /diagnostics, not skip publishing pose
    std::stringstream message;
    message
      << "nearest_voxel_transformation_likelihood_array size is not equal to iteration_num + 1."
      << " nearest_voxel_transformation_likelihood_array size: " << nvtl_array.size()
      << ", iteration_num: " << ndt_result.iteration_num;
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
  } else {
    const float diff = nvtl_array.back() - nvtl_array.front();
    diagnostics_scan_points_->add_key_value("nearest_voxel_transformation_likelihood_diff", diff);
    diagnostics_scan_points_->add_key_value(
      "nearest_voxel_transformation_likelihood_before", nvtl_array.front());
  }

  bool is_ok_score = (score > score_threshold);
  if (!is_ok_score) {
    std::stringstream message;
    message << "Score is below the threshold. Score: " << score
            << ", Threshold: " << score_threshold;
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    RCLCPP_WARN_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
  }

  // check is_converged
  bool is_converged = (is_ok_iteration_num || is_local_optimal_solution_oscillation) && is_ok_score;

  // [nero 2026-12-03 LOCLOST] NERO_NDT_GNSS_RESEED: the RTK-seeded match replaces this one when it
  // is accepted
  Eigen::Matrix4f covariance_initial_pose_matrix = initial_pose_matrix;
  if (nero_reseed_.enabled) {
    const auto reseed = nero_try_gnss_reseed(
      sensor_ros_time, interpolation_result.interpolated_pose.pose.pose, ndt_result, score,
      is_converged, score_threshold);
    if (reseed) {
      ndt_result = reseed->ndt_result;
      result_pose_msg = matrix4f_to_pose(ndt_result.pose);
      transformation_msg_array.clear();
      for (const auto & pose_matrix : ndt_result.transformation_array) {
        transformation_msg_array.push_back(matrix4f_to_pose(pose_matrix));
      }
      score = reseed->score;
      is_converged = true;
      covariance_initial_pose_matrix = reseed->seed;
      diagnostics_scan_points_->add_key_value("iteration_num", ndt_result.iteration_num);
      diagnostics_scan_points_->add_key_value(
        "transform_probability", ndt_result.transform_probability);
      diagnostics_scan_points_->add_key_value(
        "nearest_voxel_transformation_likelihood",
        ndt_result.nearest_voxel_transformation_likelihood);
    }
  }

  // covariance estimation
  const Eigen::Quaterniond map_to_base_link_quat = Eigen::Quaterniond(
    result_pose_msg.orientation.w, result_pose_msg.orientation.x, result_pose_msg.orientation.y,
    result_pose_msg.orientation.z);
  const Eigen::Matrix3d map_to_base_link_rotation =
    map_to_base_link_quat.normalized().toRotationMatrix();

  std::array<double, 36> ndt_covariance =
    rotate_covariance(param_.covariance.output_pose_covariance, map_to_base_link_rotation);
  if (
    param_.covariance.covariance_estimation.covariance_estimation_type !=
    CovarianceEstimationType::FIXED_VALUE) {
    const Eigen::Matrix2d estimated_covariance_2d =
      estimate_covariance(ndt_result, covariance_initial_pose_matrix, sensor_ros_time);
    const Eigen::Matrix2d estimated_covariance_2d_scaled =
      estimated_covariance_2d * param_.covariance.covariance_estimation.scale_factor;
    const double default_cov_xx = param_.covariance.output_pose_covariance[0];
    const double default_cov_yy = param_.covariance.output_pose_covariance[7];
    const Eigen::Matrix2d estimated_covariance_2d_adj = pclomp::adjust_diagonal_covariance(
      estimated_covariance_2d_scaled, ndt_result.pose, default_cov_xx, default_cov_yy);
    ndt_covariance[0 + 6 * 0] = estimated_covariance_2d_adj(0, 0);
    ndt_covariance[1 + 6 * 1] = estimated_covariance_2d_adj(1, 1);
    ndt_covariance[1 + 6 * 0] = estimated_covariance_2d_adj(1, 0);
    ndt_covariance[0 + 6 * 1] = estimated_covariance_2d_adj(0, 1);
  }

  // check distance_initial_to_result
  const auto distance_initial_to_result = static_cast<double>(autoware::localization_util::norm(
    interpolation_result.interpolated_pose.pose.pose.position, result_pose_msg.position));
  diagnostics_scan_points_->add_key_value("distance_initial_to_result", distance_initial_to_result);
  if (distance_initial_to_result > param_.validation.initial_to_result_distance_tolerance_m) {
    std::stringstream message;
    message << "distance_initial_to_result is too large (" << distance_initial_to_result
            << " [m]).";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
  }

  // check execution_time
  const auto exe_end_time = std::chrono::system_clock::now();
  const auto duration_micro_sec =
    std::chrono::duration_cast<std::chrono::microseconds>(exe_end_time - exe_start_time).count();
  const auto exe_time = static_cast<float>(duration_micro_sec) / 1000.0f;
  diagnostics_scan_points_->add_key_value("execution_time", exe_time);
  if (exe_time > param_.validation.critical_upper_bound_exe_time_ms) {
    std::stringstream message;
    message << "NDT exe time is too long (took " << exe_time << " [ms]).";
    diagnostics_scan_points_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
  }

  // publish
  initial_pose_with_covariance_pub_->publish(interpolation_result.interpolated_pose);
  exe_time_pub_->publish(make_float32_stamped(sensor_ros_time, exe_time));
  transform_probability_pub_->publish(
    make_float32_stamped(sensor_ros_time, ndt_result.transform_probability));
  nearest_voxel_transformation_likelihood_pub_->publish(
    make_float32_stamped(sensor_ros_time, ndt_result.nearest_voxel_transformation_likelihood));
  iteration_num_pub_->publish(make_int32_stamped(sensor_ros_time, ndt_result.iteration_num));
  publish_tf(sensor_ros_time, result_pose_msg);
  publish_pose(sensor_ros_time, result_pose_msg, ndt_covariance, is_converged);
  publish_marker(sensor_ros_time, transformation_msg_array);
  publish_initial_to_result(
    sensor_ros_time, result_pose_msg, interpolation_result.interpolated_pose,
    interpolation_result.old_pose, interpolation_result.new_pose);

  pcl::shared_ptr<pcl::PointCloud<PointSource>> sensor_points_in_map_ptr(
    new pcl::PointCloud<PointSource>);
  autoware_utils::transform_pointcloud(
    *sensor_points_in_baselink_frame, *sensor_points_in_map_ptr, ndt_result.pose);
  publish_point_cloud(sensor_ros_time, param_.frame.map_frame, sensor_points_in_map_ptr);

  // check each of point score
  const float lower_nvs = 1.0f;
  const float upper_nvs = 3.5f;
  if (voxel_score_points_pub_->get_subscription_count() > 0) {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr nvs_points_in_map_ptr_rgb{
      new pcl::PointCloud<pcl::PointXYZRGB>};
    nvs_points_in_map_ptr_rgb =
      visualize_point_score(sensor_points_in_map_ptr, lower_nvs, upper_nvs);
    sensor_msgs::msg::PointCloud2 nvs_points_msg_in_map;
    pcl::toROSMsg(*nvs_points_in_map_ptr_rgb, nvs_points_msg_in_map);
    nvs_points_msg_in_map.header.stamp = sensor_ros_time;
    nvs_points_msg_in_map.header.frame_id = param_.frame.map_frame;
    voxel_score_points_pub_->publish(nvs_points_msg_in_map);
  }

  // whether use no ground points to calculate score
  if (param_.score_estimation.no_ground_points.enable) {
    // remove ground
    pcl::shared_ptr<pcl::PointCloud<PointSource>> no_ground_points_in_map_ptr(
      new pcl::PointCloud<PointSource>);
    for (std::size_t i = 0; i < sensor_points_in_map_ptr->size(); i++) {
      const float point_z = sensor_points_in_map_ptr->points[i].z;  // NOLINT
      if (
        point_z - matrix4f_to_pose(ndt_result.pose).position.z >
        param_.score_estimation.no_ground_points.z_margin_for_ground_removal) {
        no_ground_points_in_map_ptr->points.push_back(sensor_points_in_map_ptr->points[i]);
      }
    }
    // pub remove-ground points
    sensor_msgs::msg::PointCloud2 no_ground_points_msg_in_map;
    pcl::toROSMsg(*no_ground_points_in_map_ptr, no_ground_points_msg_in_map);
    no_ground_points_msg_in_map.header.stamp = sensor_ros_time;
    no_ground_points_msg_in_map.header.frame_id = param_.frame.map_frame;
    no_ground_points_aligned_pose_pub_->publish(no_ground_points_msg_in_map);
    // calculate score
    const auto no_ground_transform_probability = static_cast<float>(
      ndt_ptr_->calculateTransformationProbability(*no_ground_points_in_map_ptr));
    const auto no_ground_nearest_voxel_transformation_likelihood = static_cast<float>(
      ndt_ptr_->calculateNearestVoxelTransformationLikelihood(*no_ground_points_in_map_ptr));
    // pub score
    no_ground_transform_probability_pub_->publish(
      make_float32_stamped(sensor_ros_time, no_ground_transform_probability));
    no_ground_nearest_voxel_transformation_likelihood_pub_->publish(
      make_float32_stamped(sensor_ros_time, no_ground_nearest_voxel_transformation_likelihood));
  }

  return is_converged;
}

void NDTScanMatcher::transform_sensor_measurement(
  const std::string & source_frame, const std::string & target_frame,
  const pcl::shared_ptr<pcl::PointCloud<PointSource>> & sensor_points_input_ptr,
  pcl::shared_ptr<pcl::PointCloud<PointSource>> & sensor_points_output_ptr)
{
  if (source_frame == target_frame) {
    sensor_points_output_ptr = sensor_points_input_ptr;
    return;
  }

  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf2_buffer_.lookupTransform(target_frame, source_frame, tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    throw;
  }

  const geometry_msgs::msg::PoseStamped target_to_source_pose_stamped =
    autoware_utils::transform2pose(transform);
  const Eigen::Matrix4f base_to_sensor_matrix =
    pose_to_matrix4f(target_to_source_pose_stamped.pose);
  autoware_utils::transform_pointcloud(
    *sensor_points_input_ptr, *sensor_points_output_ptr, base_to_sensor_matrix);
}

void NDTScanMatcher::publish_tf(
  const rclcpp::Time & sensor_ros_time, const geometry_msgs::msg::Pose & result_pose_msg)
{
  geometry_msgs::msg::PoseStamped result_pose_stamped_msg;
  result_pose_stamped_msg.header.stamp = sensor_ros_time;
  result_pose_stamped_msg.header.frame_id = param_.frame.map_frame;
  result_pose_stamped_msg.pose = result_pose_msg;
  tf2_broadcaster_.sendTransform(
    autoware_utils::pose2transform(result_pose_stamped_msg, param_.frame.ndt_base_frame));
}

void NDTScanMatcher::publish_pose(
  const rclcpp::Time & sensor_ros_time, const geometry_msgs::msg::Pose & result_pose_msg,
  const std::array<double, 36> & ndt_covariance, const bool is_converged)
{
  geometry_msgs::msg::PoseStamped result_pose_stamped_msg;
  result_pose_stamped_msg.header.stamp = sensor_ros_time;
  result_pose_stamped_msg.header.frame_id = param_.frame.map_frame;
  result_pose_stamped_msg.pose = result_pose_msg;

  geometry_msgs::msg::PoseWithCovarianceStamped result_pose_with_cov_msg;
  result_pose_with_cov_msg.header.stamp = sensor_ros_time;
  result_pose_with_cov_msg.header.frame_id = param_.frame.map_frame;
  result_pose_with_cov_msg.pose.pose = result_pose_msg;
  result_pose_with_cov_msg.pose.covariance = ndt_covariance;

  if (is_converged) {
    ndt_pose_pub_->publish(result_pose_stamped_msg);
    ndt_pose_with_covariance_pub_->publish(result_pose_with_cov_msg);
  }
}

void NDTScanMatcher::publish_point_cloud(
  const rclcpp::Time & sensor_ros_time, const std::string & frame_id,
  const pcl::shared_ptr<pcl::PointCloud<PointSource>> & sensor_points_in_map_ptr)
{
  sensor_msgs::msg::PointCloud2 sensor_points_msg_in_map;
  pcl::toROSMsg(*sensor_points_in_map_ptr, sensor_points_msg_in_map);
  sensor_points_msg_in_map.header.stamp = sensor_ros_time;
  sensor_points_msg_in_map.header.frame_id = frame_id;
  sensor_aligned_pose_pub_->publish(sensor_points_msg_in_map);
}

void NDTScanMatcher::publish_marker(
  const rclcpp::Time & sensor_ros_time, const std::vector<geometry_msgs::msg::Pose> & pose_array)
{
  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker marker;
  marker.header.stamp = sensor_ros_time;
  marker.header.frame_id = param_.frame.map_frame;
  marker.type = visualization_msgs::msg::Marker::ARROW;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale = autoware_utils::create_marker_scale(0.3, 0.1, 0.1);
  int i = 0;
  marker.ns = "result_pose_matrix_array";
  marker.action = visualization_msgs::msg::Marker::ADD;
  for (const auto & pose_msg : pose_array) {
    marker.id = i++;
    marker.pose = pose_msg;
    marker.color = exchange_color_crc((1.0 * i) / 15.0);
    marker_array.markers.push_back(marker);
  }

  // TODO(Tier IV): delete old marker
  for (; i < ndt_ptr_->getMaximumIterations() + 2;) {
    marker.id = i++;
    marker.pose = geometry_msgs::msg::Pose();
    marker.color = exchange_color_crc(0);
    marker_array.markers.push_back(marker);
  }
  ndt_marker_pub_->publish(marker_array);
}

void NDTScanMatcher::publish_initial_to_result(
  const rclcpp::Time & sensor_ros_time, const geometry_msgs::msg::Pose & result_pose_msg,
  const geometry_msgs::msg::PoseWithCovarianceStamped & initial_pose_cov_msg,
  const geometry_msgs::msg::PoseWithCovarianceStamped & initial_pose_old_msg,
  const geometry_msgs::msg::PoseWithCovarianceStamped & initial_pose_new_msg)
{
  geometry_msgs::msg::PoseStamped initial_to_result_relative_pose_stamped;
  initial_to_result_relative_pose_stamped.pose =
    autoware_utils::inverse_transform_pose(result_pose_msg, initial_pose_cov_msg.pose.pose);
  initial_to_result_relative_pose_stamped.header.stamp = sensor_ros_time;
  initial_to_result_relative_pose_stamped.header.frame_id = param_.frame.map_frame;
  initial_to_result_relative_pose_pub_->publish(initial_to_result_relative_pose_stamped);

  const auto initial_to_result_distance = static_cast<float>(autoware::localization_util::norm(
    initial_pose_cov_msg.pose.pose.position, result_pose_msg.position));
  initial_to_result_distance_pub_->publish(
    make_float32_stamped(sensor_ros_time, initial_to_result_distance));

  const auto initial_to_result_distance_old = static_cast<float>(autoware::localization_util::norm(
    initial_pose_old_msg.pose.pose.position, result_pose_msg.position));
  initial_to_result_distance_old_pub_->publish(
    make_float32_stamped(sensor_ros_time, initial_to_result_distance_old));

  const auto initial_to_result_distance_new = static_cast<float>(autoware::localization_util::norm(
    initial_pose_new_msg.pose.pose.position, result_pose_msg.position));
  initial_to_result_distance_new_pub_->publish(
    make_float32_stamped(sensor_ros_time, initial_to_result_distance_new));
}

int NDTScanMatcher::count_oscillation(
  const std::vector<geometry_msgs::msg::Pose> & result_pose_msg_array)
{
  constexpr double inversion_vector_threshold = -0.9;

  int oscillation_cnt = 0;
  int max_oscillation_cnt = 0;

  for (size_t i = 2; i < result_pose_msg_array.size(); ++i) {
    const Eigen::Vector3d current_pose = point_to_vector3d(result_pose_msg_array.at(i).position);
    const Eigen::Vector3d prev_pose = point_to_vector3d(result_pose_msg_array.at(i - 1).position);
    const Eigen::Vector3d prev_prev_pose =
      point_to_vector3d(result_pose_msg_array.at(i - 2).position);
    const auto current_vec = (current_pose - prev_pose).normalized();
    const auto prev_vec = (prev_pose - prev_prev_pose).normalized();
    const double cosine_value = current_vec.dot(prev_vec);
    const bool oscillation = cosine_value < inversion_vector_threshold;
    if (oscillation) {
      oscillation_cnt++;  // count consecutive oscillation
    } else {
      oscillation_cnt = 0;  // reset
    }
    max_oscillation_cnt = std::max(max_oscillation_cnt, oscillation_cnt);
  }
  return max_oscillation_cnt;
}

Eigen::Matrix2d NDTScanMatcher::estimate_covariance(
  const pclomp::NdtResult & ndt_result, const Eigen::Matrix4f & initial_pose_matrix,
  const rclcpp::Time & sensor_ros_time)
{
  geometry_msgs::msg::PoseArray multi_ndt_result_msg;
  geometry_msgs::msg::PoseArray multi_initial_pose_msg;
  multi_ndt_result_msg.header.stamp = sensor_ros_time;
  multi_ndt_result_msg.header.frame_id = param_.frame.map_frame;
  multi_initial_pose_msg.header.stamp = sensor_ros_time;
  multi_initial_pose_msg.header.frame_id = param_.frame.map_frame;
  multi_ndt_result_msg.poses.push_back(matrix4f_to_pose(ndt_result.pose));
  multi_initial_pose_msg.poses.push_back(matrix4f_to_pose(initial_pose_matrix));

  if (
    param_.covariance.covariance_estimation.covariance_estimation_type ==
    CovarianceEstimationType::LAPLACE_APPROXIMATION) {
    return pclomp::estimate_xy_covariance_by_laplace_approximation(ndt_result.hessian);
  } else if (
    param_.covariance.covariance_estimation.covariance_estimation_type ==
    CovarianceEstimationType::MULTI_NDT) {
    const std::vector<Eigen::Matrix4f> poses_to_search = pclomp::propose_poses_to_search(
      ndt_result, param_.covariance.covariance_estimation.initial_pose_offset_model_x,
      param_.covariance.covariance_estimation.initial_pose_offset_model_y);
    const pclomp::ResultOfMultiNdtCovarianceEstimation result_of_multi_ndt_covariance_estimation =
      estimate_xy_covariance_by_multi_ndt(ndt_result, ndt_ptr_, poses_to_search);
    for (size_t i = 0; i < result_of_multi_ndt_covariance_estimation.ndt_initial_poses.size();
         i++) {
      multi_ndt_result_msg.poses.push_back(
        matrix4f_to_pose(result_of_multi_ndt_covariance_estimation.ndt_results[i].pose));
      multi_initial_pose_msg.poses.push_back(
        matrix4f_to_pose(result_of_multi_ndt_covariance_estimation.ndt_initial_poses[i]));
    }
    multi_ndt_pose_pub_->publish(multi_ndt_result_msg);
    multi_initial_pose_pub_->publish(multi_initial_pose_msg);
    return result_of_multi_ndt_covariance_estimation.covariance;
  } else if (
    param_.covariance.covariance_estimation.covariance_estimation_type ==
    CovarianceEstimationType::MULTI_NDT_SCORE) {
    const std::vector<Eigen::Matrix4f> poses_to_search = pclomp::propose_poses_to_search(
      ndt_result, param_.covariance.covariance_estimation.initial_pose_offset_model_x,
      param_.covariance.covariance_estimation.initial_pose_offset_model_y);
    const pclomp::ResultOfMultiNdtCovarianceEstimation
      result_of_multi_ndt_score_covariance_estimation = estimate_xy_covariance_by_multi_ndt_score(
        ndt_result, ndt_ptr_, poses_to_search, param_.covariance.covariance_estimation.temperature);
    for (const auto & sub_initial_pose_matrix : poses_to_search) {
      multi_initial_pose_msg.poses.push_back(matrix4f_to_pose(sub_initial_pose_matrix));
    }
    multi_initial_pose_pub_->publish(multi_initial_pose_msg);
    return result_of_multi_ndt_score_covariance_estimation.covariance;
  } else {
    return Eigen::Matrix2d::Identity() * param_.covariance.output_pose_covariance[0 + 6 * 0];
  }
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr NDTScanMatcher::visualize_point_score(
  const pcl::shared_ptr<pcl::PointCloud<PointSource>> & sensor_points_in_map_ptr,
  const float & lower_nvs, const float & upper_nvs)
{
  pcl::PointCloud<pcl::PointXYZI> nvs_points_in_map_ptr_i;
  nvs_points_in_map_ptr_i =
    ndt_ptr_->calculateNearestVoxelScoreEachPoint(*sensor_points_in_map_ptr);
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr nvs_points_in_map_ptr_rgb{
    new pcl::PointCloud<pcl::PointXYZRGB>};

  const float range = upper_nvs - lower_nvs;
  for (std::size_t i = 0; i < nvs_points_in_map_ptr_i.size(); i++) {
    pcl::PointXYZRGB point;
    point.x = nvs_points_in_map_ptr_i.points[i].x;
    point.y = nvs_points_in_map_ptr_i.points[i].y;
    point.z = nvs_points_in_map_ptr_i.points[i].z;
    std_msgs::msg::ColorRGBA color =
      exchange_color_crc((nvs_points_in_map_ptr_i.points[i].intensity - lower_nvs) / range);
    point.r = color.r * 255;
    point.g = color.g * 255;
    point.b = color.b * 255;
    nvs_points_in_map_ptr_rgb->points.push_back(point);
  }
  return nvs_points_in_map_ptr_rgb;
}

void NDTScanMatcher::add_regularization_pose(const rclcpp::Time & sensor_ros_time)
{
  ndt_ptr_->unsetRegularizationPose();
  std::optional<SmartPoseBuffer::InterpolateResult> interpolation_result_opt =
    regularization_pose_buffer_->interpolate(sensor_ros_time);
  if (!interpolation_result_opt) {
    return;
  }
  regularization_pose_buffer_->pop_old(sensor_ros_time);
  const SmartPoseBuffer::InterpolateResult & interpolation_result =
    interpolation_result_opt.value();
  const Eigen::Matrix4f pose = pose_to_matrix4f(interpolation_result.interpolated_pose.pose.pose);
  ndt_ptr_->setRegularizationPose(pose);
}

void NDTScanMatcher::service_trigger_node(
  const std_srvs::srv::SetBool::Request::SharedPtr req,
  std_srvs::srv::SetBool::Response::SharedPtr res)
{
  const rclcpp::Time ros_time_now = this->now();

  diagnostics_trigger_node_->clear();
  diagnostics_trigger_node_->add_key_value("service_call_time_stamp", ros_time_now.nanoseconds());

  is_activated_ = req->data;
  if (is_activated_) {
    initial_pose_buffer_->clear();
  }
  res->success = true;

  diagnostics_trigger_node_->add_key_value("is_activated", static_cast<bool>(is_activated_));
  diagnostics_trigger_node_->add_key_value("is_succeed_service", res->success);
  diagnostics_trigger_node_->publish(ros_time_now);
}

void NDTScanMatcher::service_ndt_align(
  const tier4_localization_msgs::srv::PoseWithCovarianceStamped::Request::SharedPtr req,
  tier4_localization_msgs::srv::PoseWithCovarianceStamped::Response::SharedPtr res)
{
  const rclcpp::Time ros_time_now = this->now();

  diagnostics_ndt_align_->clear();

  diagnostics_ndt_align_->add_key_value("service_call_time_stamp", ros_time_now.nanoseconds());

  service_ndt_align_main(req, res);

  // check is_succeed_service
  bool is_succeed_service = res->success;
  diagnostics_ndt_align_->add_key_value("is_succeed_service", is_succeed_service);
  if (!is_succeed_service) {
    std::stringstream message;
    message << "ndt_align_service is failed.";
    diagnostics_ndt_align_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
  }

  diagnostics_ndt_align_->publish(ros_time_now);
}

void NDTScanMatcher::service_ndt_align_main(
  const tier4_localization_msgs::srv::PoseWithCovarianceStamped::Request::SharedPtr req,
  tier4_localization_msgs::srv::PoseWithCovarianceStamped::Response::SharedPtr res)
{
  // get TF from pose_frame to map_frame
  const std::string & target_frame = param_.frame.map_frame;
  const std::string & source_frame = req->pose_with_covariance.header.frame_id;

  geometry_msgs::msg::TransformStamped transform_s2t;
  try {
    transform_s2t = tf2_buffer_.lookupTransform(target_frame, source_frame, tf2::TimePointZero);
  } catch (tf2::TransformException & ex) {
    // Note: Up to AWSIMv1.1.0, there is a known bug where the GNSS frame_id is incorrectly set to
    // "gnss_link" instead of "map". The ndt_align is designed to return identity when this issue
    // occurs. However, in the future, converting to a non-existent frame_id should be prohibited.

    diagnostics_ndt_align_->add_key_value("is_succeed_transform_initial_pose", false);

    std::stringstream message;
    message << "Please publish TF " << target_frame.c_str() << " to " << source_frame.c_str();
    diagnostics_ndt_align_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR, message.str());
    RCLCPP_ERROR_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
    res->success = false;
    return;
  }
  diagnostics_ndt_align_->add_key_value("is_succeed_transform_initial_pose", true);

  // transform pose_frame to map_frame
  auto initial_pose_msg_in_map_frame =
    autoware::localization_util::transform(req->pose_with_covariance, transform_s2t);
  initial_pose_msg_in_map_frame.header.stamp = req->pose_with_covariance.header.stamp;
  map_update_module_->update_map(
    initial_pose_msg_in_map_frame.pose.pose.position, diagnostics_ndt_align_);

  // mutex Map
  std::lock_guard<std::mutex> lock(ndt_ptr_mtx_);

  // check is_set_map_points
  bool is_set_map_points = (ndt_ptr_->getInputTarget() != nullptr);
  diagnostics_ndt_align_->add_key_value("is_set_map_points", is_set_map_points);
  if (!is_set_map_points) {
    std::stringstream message;
    message << "No InputTarget. Please check the map file and the map_loader service";
    diagnostics_ndt_align_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    RCLCPP_WARN_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
    res->success = false;
    return;
  }

  // check is_set_sensor_points
  bool is_set_sensor_points = (ndt_ptr_->getInputSource() != nullptr);
  diagnostics_ndt_align_->add_key_value("is_set_sensor_points", is_set_sensor_points);
  if (!is_set_sensor_points) {
    std::stringstream message;
    message << "No InputSource. Please check the input lidar topic";
    diagnostics_ndt_align_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    RCLCPP_WARN_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
    res->success = false;
    return;
  }

  // estimate initial pose
  const auto [pose_with_covariance, score] = align_pose(initial_pose_msg_in_map_frame);

  // check reliability of initial pose result
  res->reliable =
    (param_.score_estimation.converged_param_nearest_voxel_transformation_likelihood < score);
  if (!res->reliable) {
    RCLCPP_WARN_STREAM(
      this->get_logger(), "Initial Pose Estimation is Unstable. Score is " << score);
  }
  res->success = true;
  res->pose_with_covariance = pose_with_covariance;
  res->pose_with_covariance.pose.covariance = req->pose_with_covariance.pose.covariance;
}

std::tuple<geometry_msgs::msg::PoseWithCovarianceStamped, double> NDTScanMatcher::align_pose(
  const geometry_msgs::msg::PoseWithCovarianceStamped & initial_pose_with_cov)
{
  autoware::localization_util::output_pose_with_cov_to_log(
    get_logger(), "align_pose_input", initial_pose_with_cov);

  const auto base_rpy = autoware::localization_util::get_rpy(initial_pose_with_cov);
  const Eigen::Map<const autoware::localization_util::RowMatrixXd> covariance = {
    initial_pose_with_cov.pose.covariance.data(), 6, 6};
  const double stddev_x = std::sqrt(covariance(0, 0));
  const double stddev_y = std::sqrt(covariance(1, 1));
  const double stddev_z = std::sqrt(covariance(2, 2));
  const double stddev_roll = std::sqrt(covariance(3, 3));
  const double stddev_pitch = std::sqrt(covariance(4, 4));

  // Since only yaw is uniformly sampled, we define the mean and standard deviation for the others.
  const std::vector<double> sample_mean{
    initial_pose_with_cov.pose.pose.position.x,  // trans_x
    initial_pose_with_cov.pose.pose.position.y,  // trans_y
    initial_pose_with_cov.pose.pose.position.z,  // trans_z
    base_rpy.x,                                  // angle_x
    base_rpy.y                                   // angle_y
  };
  const std::vector<double> sample_stddev{stddev_x, stddev_y, stddev_z, stddev_roll, stddev_pitch};

  // NERO_NDT_ALIGN_YAW_WINDOW=<max yaw variance rad2>,<half window deg> (unset = upstream: yaw over the whole
  // circle): a request that carries a heading (yaw variance up to the first value; the AD API set-pose adaptor sends
  // 1.0 rad2, a GNSS init 10 rad2) samples yaw within +-half window of it, and the best particle is taken among the
  // results that stay inside the window.
  static const std::pair<double, double> nero_yaw_window = []() {
    const char * env = std::getenv("NERO_NDT_ALIGN_YAW_WINDOW");
    double var = 0.0;
    double deg = 0.0;
    if (env && std::sscanf(env, "%lf,%lf", &var, &deg) == 2 && var > 0.0 && deg > 0.0) {
      return std::make_pair(var, deg * M_PI / 180.0);
    }
    return std::make_pair(0.0, 0.0);
  }();
  static std::mt19937_64 nero_engine(0);
  const bool nero_window = nero_yaw_window.second > 0.0 && covariance(5, 5) <= nero_yaw_window.first;
  std::uniform_real_distribution<double> nero_yaw_dist(-nero_yaw_window.second, nero_yaw_window.second);
  const auto nero_off_window = [&](const double yaw) {
    return std::abs(std::remainder(yaw - base_rpy.z, 2.0 * M_PI)) > nero_yaw_window.second;
  };
  if (nero_window) {
    RCLCPP_INFO(
      get_logger(), "[NERO_NDT_ALIGN_YAW_WINDOW] yaw within +-%.0f deg of %.1f deg (request yaw variance %.2f)",
      nero_yaw_window.second * 180.0 / M_PI, base_rpy.z * 180.0 / M_PI, covariance(5, 5));
  }

  // Optimizing (x, y, z, roll, pitch, yaw) 6 dimensions.
  TreeStructuredParzenEstimator tpe(
    TreeStructuredParzenEstimator::Direction::MAXIMIZE,
    param_.initial_pose_estimation.n_startup_trials, sample_mean, sample_stddev);

  std::vector<Particle> particle_array;
  auto output_cloud = std::make_shared<pcl::PointCloud<PointSource>>();

  // publish the estimated poses in 20 times to see the progress and to avoid dropping data
  visualization_msgs::msg::MarkerArray marker_array;
  constexpr int64_t publish_num = 20;
  const int64_t publish_interval = param_.initial_pose_estimation.particles_num / publish_num;

  for (int64_t i = 0; i < param_.initial_pose_estimation.particles_num; i++) {
    TreeStructuredParzenEstimator::Input input = tpe.get_next_input();
    if (nero_window && nero_off_window(input[5])) {
      input[5] = base_rpy.z + nero_yaw_dist(nero_engine);
    }

    geometry_msgs::msg::Pose initial_pose;
    initial_pose.position.x = input[0];
    initial_pose.position.y = input[1];
    initial_pose.position.z = input[2];
    geometry_msgs::msg::Vector3 init_rpy;
    init_rpy.x = input[3];
    init_rpy.y = input[4];
    init_rpy.z = input[5];
    tf2::Quaternion tf_quaternion;
    tf_quaternion.setRPY(init_rpy.x, init_rpy.y, init_rpy.z);
    initial_pose.orientation = tf2::toMsg(tf_quaternion);

    const Eigen::Matrix4f initial_pose_matrix = pose_to_matrix4f(initial_pose);
    ndt_ptr_->align(*output_cloud, initial_pose_matrix);
    const pclomp::NdtResult ndt_result = ndt_ptr_->getResult();

    Particle particle(
      initial_pose, matrix4f_to_pose(ndt_result.pose),
      ndt_result.nearest_voxel_transformation_likelihood, ndt_result.iteration_num);
    particle_array.push_back(particle);
    push_debug_markers(marker_array, get_clock()->now(), param_.frame.map_frame, particle, i);
    if (
      (i + 1) % publish_interval == 0 || (i + 1) == param_.initial_pose_estimation.particles_num) {
      ndt_monte_carlo_initial_pose_marker_pub_->publish(marker_array);
      marker_array.markers.clear();
    }

    const geometry_msgs::msg::Pose pose = matrix4f_to_pose(ndt_result.pose);
    const geometry_msgs::msg::Vector3 rpy = autoware::localization_util::get_rpy(pose);

    TreeStructuredParzenEstimator::Input result(6);
    result[0] = pose.position.x;
    result[1] = pose.position.y;
    result[2] = pose.position.z;
    result[3] = rpy.x;
    result[4] = rpy.y;
    result[5] = rpy.z;
    tpe.add_trial(TreeStructuredParzenEstimator::Trial{result, ndt_result.transform_probability});

    auto sensor_points_in_map_ptr = std::make_shared<pcl::PointCloud<PointSource>>();
    autoware_utils::transform_pointcloud(
      *ndt_ptr_->getInputSource(), *sensor_points_in_map_ptr, ndt_result.pose);
    publish_point_cloud(
      initial_pose_with_cov.header.stamp, param_.frame.map_frame, sensor_points_in_map_ptr);
  }

  auto best_particle_ptr = std::max_element(
    std::begin(particle_array), std::end(particle_array),
    [](const Particle & lhs, const Particle & rhs) { return lhs.score < rhs.score; });
  if (nero_window) {
    auto best_in_window = std::end(particle_array);
    for (auto it = std::begin(particle_array); it != std::end(particle_array); ++it) {
      if (nero_off_window(autoware::localization_util::get_rpy(it->result_pose).z)) continue;
      if (best_in_window == std::end(particle_array) || best_in_window->score < it->score) {
        best_in_window = it;
      }
    }
    if (best_in_window != std::end(particle_array)) best_particle_ptr = best_in_window;
  }

  geometry_msgs::msg::PoseWithCovarianceStamped result_pose_with_cov_msg;
  result_pose_with_cov_msg.header.stamp = initial_pose_with_cov.header.stamp;
  result_pose_with_cov_msg.header.frame_id = param_.frame.map_frame;
  result_pose_with_cov_msg.pose.pose = best_particle_ptr->result_pose;

  autoware::localization_util::output_pose_with_cov_to_log(
    get_logger(), "align_pose_output", result_pose_with_cov_msg);
  diagnostics_ndt_align_->add_key_value("best_particle_score", best_particle_ptr->score);

  return std::make_tuple(result_pose_with_cov_msg, best_particle_ptr->score);
}

}  // namespace autoware::ndt_scan_matcher

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::ndt_scan_matcher::NDTScanMatcher)
