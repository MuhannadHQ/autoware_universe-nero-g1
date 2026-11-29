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

#include "autoware/path_smoother/elastic_band_smoother.hpp"

#include <cmath>
#include <cstdio>
#include <tf2/utils.h>
#include <cstdlib>

#include "autoware/interpolation/spline_interpolation_points_2d.hpp"
#include "autoware/motion_utils/trajectory/conversion.hpp"
#include "autoware/path_smoother/utils/geometry_utils.hpp"
#include "autoware/path_smoother/utils/trajectory_utils.hpp"
#include "rclcpp/time.hpp"

#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace autoware::path_smoother
{
namespace
{
template <class T>
std::vector<T> concatVectors(const std::vector<T> & prev_vector, const std::vector<T> & next_vector)
{
  std::vector<T> concatenated_vector;
  concatenated_vector.insert(concatenated_vector.end(), prev_vector.begin(), prev_vector.end());
  concatenated_vector.insert(concatenated_vector.end(), next_vector.begin(), next_vector.end());
  return concatenated_vector;
}

StringStamped createStringStamped(const rclcpp::Time & now, const std::string & data)
{
  StringStamped msg;
  msg.stamp = now;
  msg.data = data;
  return msg;
}

Float64Stamped createFloat64Stamped(const rclcpp::Time & now, const float & data)
{
  Float64Stamped msg;
  msg.stamp = now;
  msg.data = data;
  return msg;
}

void setZeroVelocityAfterStopPoint(std::vector<TrajectoryPoint> & traj_points)
{
  const auto opt_zero_vel_idx = autoware::motion_utils::searchZeroVelocityIndex(traj_points);
  if (opt_zero_vel_idx) {
    for (size_t i = opt_zero_vel_idx.value(); i < traj_points.size(); ++i) {
      traj_points.at(i).longitudinal_velocity_mps = 0.0;
    }
  }
}

bool hasZeroVelocity(const TrajectoryPoint & traj_point)
{
  constexpr double zero_vel = 0.0001;
  return std::abs(traj_point.longitudinal_velocity_mps) < zero_vel;
}
}  // namespace

ElasticBandSmoother::ElasticBandSmoother(const rclcpp::NodeOptions & node_options)
: Node("autoware_path_smoother", node_options), time_keeper_ptr_(std::make_shared<TimeKeeper>())
{
  // interface publisher
  traj_pub_ = create_publisher<Trajectory>("~/output/traj", 1);
  path_pub_ = create_publisher<Path>("~/output/path", 1);

  // interface subscriber
  path_sub_ = create_subscription<Path>(
    "~/input/path", 1, std::bind(&ElasticBandSmoother::onPath, this, std::placeholders::_1));

  // debug publisher
  debug_extended_traj_pub_ = create_publisher<Trajectory>("~/debug/extended_traj", 1);
  debug_calculation_time_str_pub_ = create_publisher<StringStamped>("~/debug/calculation_time", 1);
  debug_calculation_time_float_pub_ =
    create_publisher<Float64Stamped>("~/debug/processing_time_ms", 1);

  {  // parameters
    // parameters for ego nearest search
    ego_nearest_param_ = EgoNearestParam(this);

    // parameters for trajectory
    common_param_ = CommonParam(this);
  }

  eb_path_smoother_ptr_ = std::make_shared<EBPathSmoother>(
    this, enable_debug_info_, ego_nearest_param_, common_param_, time_keeper_ptr_);
  replan_checker_ptr_ = std::make_shared<ReplanChecker>(this, ego_nearest_param_);

  // nero (joinrest, JOINSMOOTH-1128): NERO_EB_ROUTE_START_FIX=<m> (see the header)
  if (const char * e = std::getenv("NERO_EB_ROUTE_START_FIX"); e && *e && std::string(e) != "0") {
    double v = 0.0, d = 0.0;
    const int n = std::sscanf(e, "%lf,%lf", &v, &d);
    nero_fix_m_ = (v == 1.0 || v <= 0.0) ? 25.0 : v;
    nero_fix_min_turn_deg_ = (n >= 2 && d > 0.0) ? d : 15.0;
    nero_route_sub_ = create_subscription<autoware_planning_msgs::msg::LaneletRoute>(
      "/planning/mission_planning/route", rclcpp::QoS{1}.transient_local(),
      [this](const autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr msg) {
        std::string uuid;
        for (const auto b : msg->uuid.uuid) uuid += std::to_string(static_cast<int>(b)) + ".";
        if (uuid == nero_route_uuid_) return;
        nero_route_uuid_ = uuid;
        nero_route_start_ = msg->start_pose;
        nero_route_new_ = true;
        RCLCPP_INFO(
          get_logger(), "[NERO_EB_ROUTE_START_FIX] new route from (%.2f, %.2f): the band follows the input path for %.1f m",
          msg->start_pose.position.x, msg->start_pose.position.y, nero_fix_m_);
      });
  }
  if (nero_fix_m_ > 0.0) {
    nero_sp_sub_ = create_subscription<autoware_internal_planning_msgs::msg::PlanningFactorArray>(
      "/planning/planning_factors/start_planner", rclcpp::QoS{1},
      [this](const autoware_internal_planning_msgs::msg::PlanningFactorArray::ConstSharedPtr msg) {
        for (const auto & f : msg->factors) {
          if (
            f.behavior == autoware_internal_planning_msgs::msg::PlanningFactor::SHIFT_LEFT ||
            f.behavior == autoware_internal_planning_msgs::msg::PlanningFactor::SHIFT_RIGHT) {
            nero_sp_shift_stamp_ = now();
            nero_sp_shift_dir_ =
              f.behavior == autoware_internal_planning_msgs::msg::PlanningFactor::SHIFT_LEFT ? 1 : -1;
            return;
          }
        }
      });
  }
  std::fprintf(
    stderr, "[NERO_EB_ROUTE_START_FIX] %s (%.1f m, only a join turning >= %.1f deg within its first 3 m)\n",
    nero_fix_m_ > 0.0 ? "on" : "off", nero_fix_m_, nero_fix_min_turn_deg_);
  // routestart 2026-11-28 (parked_ahead_8): NERO_EB_ROUTE_START_AIM=1 - the route-start fix acts only on a turn that bleeds off the robot's
  // aim at the lane: its first 3 m turn AGAINST the side start_planner shifts the robot to (REOFF: right of the lane, SHIFT_LEFT, aimed 33 deg
  // at it, the arc turns right). A turn the same way as the shift is another module's swerve stacked on the join (static avoidance round a
  // car parked ahead: joinrest_1128 kept it unsmoothed, steer 0.121 -> 0.211 rad): smoothed as stock. Unset = joinrest_1128.
  if (const char * a = std::getenv("NERO_EB_ROUTE_START_AIM"); a && *a && std::string(a) != "0") nero_fix_aim_ = nero_fix_m_ > 0.0;
  std::fprintf(stderr, "[NERO_EB_ROUTE_START_AIM] %s\n", nero_fix_aim_ ? "on: the fix only on a turn against start_planner's shift" : "off");

  // reset planners
  initializePlanning();

  // set parameter callback
  set_param_res_ = this->add_on_set_parameters_callback(
    std::bind(&ElasticBandSmoother::onParam, this, std::placeholders::_1));

  logger_configure_ = std::make_unique<autoware_utils::LoggerLevelConfigure>(this);
  published_time_publisher_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
}

rcl_interfaces::msg::SetParametersResult ElasticBandSmoother::onParam(
  const std::vector<rclcpp::Parameter> & parameters)
{
  using autoware_utils::update_param;

  // parameters for ego nearest search
  ego_nearest_param_.onParam(parameters);

  // parameters for trajectory
  common_param_.onParam(parameters);

  // parameters for core algorithms
  eb_path_smoother_ptr_->onParam(parameters);
  replan_checker_ptr_->onParam(parameters);

  // reset planners
  initializePlanning();

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";
  return result;
}

void ElasticBandSmoother::initializePlanning()
{
  RCLCPP_DEBUG(get_logger(), "Initialize planning");

  eb_path_smoother_ptr_->initialize(false, common_param_);
  resetPreviousData();
}

void ElasticBandSmoother::resetPreviousData()
{
  eb_path_smoother_ptr_->resetPreviousData();

  prev_optimized_traj_points_ptr_ = nullptr;
}

void ElasticBandSmoother::onPath(const Path::ConstSharedPtr path_ptr)
{
  time_keeper_ptr_->init();
  time_keeper_ptr_->tic(__func__);

  // check if data is ready and valid
  const auto ego_state_ptr = odom_sub_.take_data();
  if (!isDataReady(*path_ptr, ego_state_ptr, *get_clock())) {
    return;
  }

  // 0. return if path is backward
  // TODO(murooka): support backward path
  const auto is_driving_forward = driving_direction_checker_.isDrivingForward(path_ptr->points);
  if (!is_driving_forward) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Backward path is NOT supported. Just converting path to trajectory");

    const auto traj_points = trajectory_utils::convertToTrajectoryPoints(path_ptr->points);
    const auto output_traj_msg =
      autoware::motion_utils::convertToTrajectory(traj_points, path_ptr->header);
    traj_pub_->publish(output_traj_msg);
    path_pub_->publish(*path_ptr);
    published_time_publisher_->publish_if_subscribed(path_pub_, path_ptr->header.stamp);
    return;
  }

  const auto input_traj_points = trajectory_utils::convertToTrajectoryPoints(path_ptr->points);

  // nero (joinrest, NERO_EB_ROUTE_START_FIX): a new route drops the band's warm start once; the route start's first metres are fixed
  const auto nero_fix_until =
    nero_fix_m_ > 0.0 ? neroRouteStartFixUntil(input_traj_points, ego_state_ptr->pose.pose) : std::nullopt;
  eb_path_smoother_ptr_->setNeroFixUntil(nero_fix_until);

  // 1. calculate trajectory with Elastic Band
  // 1.a check if replan (= optimization) is required
  PlannerData planner_data(
    input_traj_points, ego_state_ptr->pose.pose, ego_state_ptr->twist.twist.linear.x);
  const bool is_replan_required = [&]() {
    if (replan_checker_ptr_->isResetRequired(planner_data)) {
      // NOTE: always replan when resetting previous optimization
      resetPreviousData();
      return true;
    }
    // check replan when not resetting previous optimization
    return !prev_optimized_traj_points_ptr_ ||
           replan_checker_ptr_->isReplanRequired(planner_data, now());
  }();
  replan_checker_ptr_->updateData(planner_data, is_replan_required, now());
  time_keeper_ptr_->tic(__func__);
  auto smoothed_traj_points = is_replan_required ? eb_path_smoother_ptr_->smoothTrajectory(
                                                     input_traj_points, ego_state_ptr->pose.pose)
                                                 : *prev_optimized_traj_points_ptr_;
  time_keeper_ptr_->toc(__func__, "    ");

  prev_optimized_traj_points_ptr_ =
    std::make_shared<std::vector<TrajectoryPoint>>(smoothed_traj_points);

  // 2. update velocity
  applyInputVelocity(smoothed_traj_points, input_traj_points, ego_state_ptr->pose.pose);

  // 3. extend trajectory to connect the optimized trajectory and the following path smoothly
  auto full_traj_points = extendTrajectory(input_traj_points, smoothed_traj_points);

  // 4. set zero velocity after stop point
  setZeroVelocityAfterStopPoint(full_traj_points);

  time_keeper_ptr_->toc(__func__, "");
  *time_keeper_ptr_ << "========================================";
  time_keeper_ptr_->endLine();

  // publish calculation_time
  // NOTE: This function must be called after measuring onPath calculation time
  const auto calculation_time_msg = createStringStamped(now(), time_keeper_ptr_->getLog());
  debug_calculation_time_str_pub_->publish(calculation_time_msg);
  debug_calculation_time_float_pub_->publish(
    createFloat64Stamped(now(), time_keeper_ptr_->getAccumulatedTime()));

  const auto output_traj_msg =
    autoware::motion_utils::convertToTrajectory(full_traj_points, path_ptr->header);
  traj_pub_->publish(output_traj_msg);
  const auto output_path_msg = trajectory_utils::create_path(*path_ptr, full_traj_points);
  path_pub_->publish(output_path_msg);
  published_time_publisher_->publish_if_subscribed(path_pub_, path_ptr->header.stamp);
}

std::optional<geometry_msgs::msg::Point> ElasticBandSmoother::neroRouteStartFixUntil(
  const std::vector<TrajectoryPoint> & input_traj_points, const geometry_msgs::msg::Pose & ego_pose)
{
  if (!nero_route_start_ || input_traj_points.size() < 2) return std::nullopt;
  // start_planner owns the start (its join from the robot is the input): else stock (a centred start's lane-following path)
  if ((now() - nero_sp_shift_stamp_).seconds() > 1.0) return std::nullopt;
  if (nero_route_new_) {
    nero_route_new_ = false;
    resetPreviousData();  // the front point must not be the old route's output
  }
  // the window: from the route start's projection on the input path, nero_fix_m_ metres along it
  const auto & sp = nero_route_start_->position;
  const size_t s_idx = autoware::motion_utils::findNearestSegmentIndex(input_traj_points, sp);
  const double lat = autoware::motion_utils::calcLateralOffset(input_traj_points, sp, s_idx);
  if (std::abs(lat) > 3.0) return std::nullopt;  // the path is not the one that starts there
  const double s_start = autoware::motion_utils::calcSignedArcLength(input_traj_points, 0, sp);
  const double s_ego = autoware::motion_utils::calcSignedArcLength(input_traj_points, 0, ego_pose.position);
  const double s_end = s_start + nero_fix_m_;
  if (s_ego > s_end) return std::nullopt;  // the robot is past the window: stock
  // joinrest e3: only a steep join (start_planner's arc for a start aimed far at the lane): the input path turns >= min_turn within its
  // first 3 m from the route start; a mild join is smoothed as stock (S14: the band's smoothing softens its overshoot)
  {
    const auto p0 = autoware::motion_utils::calcLongitudinalOffsetPose(input_traj_points, 0, std::max(0.0, s_start));
    const auto p3 = autoware::motion_utils::calcLongitudinalOffsetPose(input_traj_points, 0, std::max(0.0, s_start) + 3.0);
    if (!p0 || !p3) return std::nullopt;
    const double signed_turn =
      autoware_utils::normalize_radian(tf2::getYaw(p3->orientation) - tf2::getYaw(p0->orientation));
    const double turn = std::abs(signed_turn);
    if (turn < nero_fix_min_turn_deg_ * M_PI / 180.0) return std::nullopt;
    // routestart: NERO_EB_ROUTE_START_AIM - only a turn against start_planner's shift (bleeding off the robot's aim at the lane)
    if (nero_fix_aim_ && (nero_sp_shift_dir_ == 0 || signed_turn * nero_sp_shift_dir_ > 0.0)) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "[NERO_EB_ROUTE_START_AIM] the first 3 m turn %.1f deg the way start_planner shifts (%s): smoothed as stock", signed_turn * 180.0 / M_PI,
        nero_sp_shift_dir_ > 0 ? "left" : (nero_sp_shift_dir_ < 0 ? "right" : "unknown"));
      return std::nullopt;
    }
  }
  const auto p = autoware::motion_utils::calcLongitudinalOffsetPoint(input_traj_points, 0, s_end);
  if (!p) return std::nullopt;
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 2000,
    "[NERO_EB_ROUTE_START_FIX] the band follows the input path to %.1f m ahead of the robot (route start %.1f m behind it)",
    s_end - s_ego, s_ego - s_start);
  return p;
}

bool ElasticBandSmoother::isDataReady(
  const Path & path, const Odometry::ConstSharedPtr ego_state_ptr, rclcpp::Clock clock) const
{
  if (!ego_state_ptr) {
    RCLCPP_INFO_SKIPFIRST_THROTTLE(get_logger(), clock, 5000, "Waiting for ego pose and twist.");
    return false;
  }

  if (path.points.size() < 2) {
    RCLCPP_INFO_SKIPFIRST_THROTTLE(get_logger(), clock, 5000, "Path points size is less than 1.");
    return false;
  }

  if (path.left_bound.empty() || path.right_bound.empty()) {
    RCLCPP_INFO_SKIPFIRST_THROTTLE(
      get_logger(), clock, 5000, "Left or right bound in path is empty.");
    return false;
  }

  return true;
}

void ElasticBandSmoother::applyInputVelocity(
  std::vector<TrajectoryPoint> & output_traj_points,
  const std::vector<TrajectoryPoint> & input_traj_points,
  const geometry_msgs::msg::Pose & ego_pose) const
{
  time_keeper_ptr_->tic(__func__);

  // crop forward for faster calculation
  const double output_traj_length = autoware::motion_utils::calcArcLength(output_traj_points);
  constexpr double margin_traj_length = 10.0;
  const auto forward_cropped_input_traj_points = [&]() {
    const size_t ego_seg_idx =
      trajectory_utils::findEgoSegmentIndex(input_traj_points, ego_pose, ego_nearest_param_);
    return autoware::motion_utils::cropForwardPoints(
      input_traj_points, ego_pose.position, ego_seg_idx, output_traj_length + margin_traj_length);
  }();

  // update velocity
  size_t input_traj_start_idx = 0;
  for (size_t i = 0; i < output_traj_points.size(); i++) {
    // crop backward for efficient calculation
    const auto cropped_input_traj_points = std::vector<TrajectoryPoint>{
      forward_cropped_input_traj_points.begin() + input_traj_start_idx,
      forward_cropped_input_traj_points.end()};

    const size_t nearest_seg_idx = trajectory_utils::findEgoSegmentIndex(
      cropped_input_traj_points, output_traj_points.at(i).pose, ego_nearest_param_);
    input_traj_start_idx = nearest_seg_idx;

    // calculate velocity with zero order hold
    const double velocity = cropped_input_traj_points.at(nearest_seg_idx).longitudinal_velocity_mps;
    output_traj_points.at(i).longitudinal_velocity_mps = velocity;
  }

  // insert stop point explicitly
  const auto stop_idx =
    autoware::motion_utils::searchZeroVelocityIndex(forward_cropped_input_traj_points);
  if (stop_idx) {
    const auto & input_stop_pose = forward_cropped_input_traj_points.at(stop_idx.value()).pose;
    // NOTE: autoware::motion_utils::findNearestSegmentIndex is used instead of
    // trajectory_utils::findEgoSegmentIndex
    //       for the case where input_traj_points is much longer than output_traj_points, and the
    //       former has a stop point but the latter will not have.
    const auto stop_seg_idx = autoware::motion_utils::findNearestSegmentIndex(
      output_traj_points, input_stop_pose, ego_nearest_param_.dist_threshold,
      ego_nearest_param_.yaw_threshold);

    // calculate and insert stop pose on output trajectory
    const bool is_stop_point_inside_trajectory = [&]() {
      if (!stop_seg_idx) {
        return false;
      }
      if (*stop_seg_idx == output_traj_points.size() - 2) {
        const double signed_projected_length_to_segment =
          autoware::motion_utils::calcLongitudinalOffsetToSegment(
            output_traj_points, *stop_seg_idx, input_stop_pose.position);
        const double segment_length = autoware::motion_utils::calcSignedArcLength(
          output_traj_points, *stop_seg_idx, *stop_seg_idx + 1);
        if (segment_length < signed_projected_length_to_segment) {
          // NOTE: input_stop_pose is outside output_traj_points.
          return false;
        }
      }
      return true;
    }();
    if (is_stop_point_inside_trajectory) {
      trajectory_utils::insertStopPoint(output_traj_points, input_stop_pose, *stop_seg_idx);
    }
  }

  time_keeper_ptr_->toc(__func__, "    ");
}

std::vector<TrajectoryPoint> ElasticBandSmoother::extendTrajectory(
  const std::vector<TrajectoryPoint> & traj_points,
  const std::vector<TrajectoryPoint> & optimized_traj_points) const
{
  time_keeper_ptr_->tic(__func__);

  const auto & joint_start_pose = optimized_traj_points.back().pose;

  // calculate end idx of optimized points on path points
  const size_t joint_start_traj_seg_idx =
    trajectory_utils::findEgoSegmentIndex(traj_points, joint_start_pose, ego_nearest_param_);

  // crop trajectory for extension
  constexpr double joint_traj_max_length_for_smoothing = 15.0;
  constexpr double joint_traj_min_length_for_smoothing = 5.0;
  const auto joint_end_traj_point_idx = trajectory_utils::getPointIndexAfter(
    traj_points, joint_start_pose.position, joint_start_traj_seg_idx,
    joint_traj_max_length_for_smoothing, joint_traj_min_length_for_smoothing);
  if (!joint_end_traj_point_idx) {
    return trajectory_utils::resampleTrajectoryPoints(
      optimized_traj_points, common_param_.output_delta_arc_length);
  }

  // calculate full trajectory points
  const auto full_traj_points = [&]() {
    auto extended_traj_points = std::vector<TrajectoryPoint>{
      traj_points.begin() + *joint_end_traj_point_idx, traj_points.end()};

    if (!extended_traj_points.empty() && !optimized_traj_points.empty()) {
      // NOTE: Without this code, if optimized_traj_points's back is non zero velocity and
      // extended_traj_points' front
      //       is zero velocity, the zero velocity will be inserted in the whole joint trajectory.
      //       The input stop point will be inserted explicitly in the latter part.
      extended_traj_points.front().longitudinal_velocity_mps =
        optimized_traj_points.back().longitudinal_velocity_mps;
    }
    return concatVectors(optimized_traj_points, extended_traj_points);
  }();

  // resample trajectory points
  auto resampled_traj_points = trajectory_utils::resampleTrajectoryPoints(
    full_traj_points, common_param_.output_delta_arc_length);

  // update stop velocity on joint
  for (size_t i = joint_start_traj_seg_idx + 1; i <= *joint_end_traj_point_idx; ++i) {
    if (hasZeroVelocity(traj_points.at(i))) {
      if (i != 0 && !hasZeroVelocity(traj_points.at(i - 1))) {
        // Here is when current point is 0 velocity, but previous point is not 0 velocity.
        const auto & input_stop_pose = traj_points.at(i).pose;
        const size_t stop_seg_idx = trajectory_utils::findEgoSegmentIndex(
          resampled_traj_points, input_stop_pose, ego_nearest_param_);

        // calculate and insert stop pose on output trajectory
        trajectory_utils::insertStopPoint(resampled_traj_points, input_stop_pose, stop_seg_idx);
      }
    }
  }

  time_keeper_ptr_->toc(__func__, "  ");
  return resampled_traj_points;
}
}  // namespace autoware::path_smoother

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::path_smoother::ElasticBandSmoother)
