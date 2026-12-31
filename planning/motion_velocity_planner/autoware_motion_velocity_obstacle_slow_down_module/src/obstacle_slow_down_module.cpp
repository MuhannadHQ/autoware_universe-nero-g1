// Copyright 2025 TIER IV, Inc. All rights reserved.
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

#include "obstacle_slow_down_module.hpp"

#include <autoware/motion_utils/distance/distance.hpp>
#include <autoware/motion_utils/marker/marker_helper.hpp>
#include <autoware/motion_utils/marker/virtual_wall_marker_creator.hpp>
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware/signal_processing/lowpass_filter_1d.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/marker_helper.hpp>
#include <autoware_utils/ros/parameter.hpp>
#include <autoware_utils/ros/update_param.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autoware::motion_velocity_planner
{
using autoware_utils::get_or_declare_parameter;

namespace
{
bool is_lower_considering_hysteresis(
  const double current_val, const bool was_low, const double high_val, const double low_val)
{
  if (was_low) {
    if (high_val < current_val) {
      return false;
    }
    return true;
  }
  if (current_val < low_val) {
    return true;
  }
  return false;
}

geometry_msgs::msg::Point to_geom_point(const autoware_utils::Point2d & point)
{
  geometry_msgs::msg::Point geom_point;
  geom_point.x = point.x();
  geom_point.y = point.y();
  return geom_point;
}

template <typename T>
std::optional<T> get_object_from_uuid(
  const std::vector<T> & objects, const std::string & target_uuid)
{
  const auto itr = std::find_if(objects.begin(), objects.end(), [&](const auto & object) {
    return object.uuid == target_uuid;
  });

  if (itr == objects.end()) {
    return std::nullopt;
  }
  return *itr;
}

// TODO(murooka) following two functions are copied from behavior_velocity_planner.
// These should be refactored.
double find_reach_time(
  const double jerk, const double accel, const double velocity, const double distance,
  const double t_min, const double t_max)
{
  const double j = jerk;
  const double a = accel;
  const double v = velocity;
  const double d = distance;
  const double min = t_min;
  const double max = t_max;
  auto f = [](const double t, const double j, const double a, const double v, const double d) {
    return j * t * t * t / 6.0 + a * t * t / 2.0 + v * t - d;
  };
  if (f(min, j, a, v, d) > 0 || f(max, j, a, v, d) < 0) {
    throw std::logic_error(
      "[motion_velocity_planner_common](find_reach_time): search range is invalid");
  }
  const double eps = 1e-5;
  const int warn_iter = 100;
  double lower = min;
  double upper = max;
  double t;
  int iter = 0;
  for (int i = 0;; i++) {
    t = 0.5 * (lower + upper);
    const double fx = f(t, j, a, v, d);
    // std::cout<<"fx: "<<fx<<" up: "<<upper<<" lo: "<<lower<<" t: "<<t<<std::endl;
    if (std::abs(fx) < eps) {
      break;
    } else if (fx > 0.0) {
      upper = t;
    } else {
      lower = t;
    }
    iter++;
    if (iter > warn_iter)
      std::cerr << "[motion_velocity_planner_common](find_reach_time): current iter is over warning"
                << std::endl;
  }
  return t;
}

double calc_deceleration_velocity_from_distance_to_target(
  const double max_slowdown_jerk, const double max_slowdown_accel, const double current_accel,
  const double current_velocity, const double distance_to_target)
{
  if (max_slowdown_jerk > 0 || max_slowdown_accel > 0) {
    throw std::logic_error("max_slowdown_jerk and max_slowdown_accel should be negative");
  }
  // case0: distance to target is behind ego
  if (distance_to_target <= 0) return current_velocity;
  auto ft = [](const double t, const double j, const double a, const double v, const double d) {
    return j * t * t * t / 6.0 + a * t * t / 2.0 + v * t - d;
  };
  auto vt = [](const double t, const double j, const double a, const double v) {
    return j * t * t / 2.0 + a * t + v;
  };
  const double j_max = max_slowdown_jerk;
  const double a0 = current_accel;
  const double a_max = max_slowdown_accel;
  const double v0 = current_velocity;
  const double l = distance_to_target;
  const double t_const_jerk = (a_max - a0) / j_max;
  const double d_const_jerk_stop = ft(t_const_jerk, j_max, a0, v0, 0.0);
  const double d_const_acc_stop = l - d_const_jerk_stop;

  if (d_const_acc_stop < 0) {
    // case0: distance to target is within constant jerk deceleration
    // use binary search instead of solving cubic equation
    const double t_jerk = find_reach_time(j_max, a0, v0, l, 0, t_const_jerk);
    const double velocity = vt(t_jerk, j_max, a0, v0);
    return velocity;
  } else {
    const double v1 = vt(t_const_jerk, j_max, a0, v0);
    const double discriminant_of_stop = 2.0 * a_max * d_const_acc_stop + v1 * v1;
    // case3: distance to target is farther than distance to stop
    if (discriminant_of_stop <= 0) {
      return 0.0;
    }
    // case2: distance to target is within constant accel deceleration
    // solve d = 0.5*a^2+v*t by t
    const double t_acc = (-v1 + std::sqrt(discriminant_of_stop)) / a_max;
    return vt(t_acc, 0.0, a_max, v1);
  }
  return current_velocity;
}

VelocityLimitClearCommand create_velocity_limit_clear_command(
  const rclcpp::Time & current_time, [[maybe_unused]] const std::string & module_name)
{
  VelocityLimitClearCommand msg;
  msg.stamp = current_time;
  msg.sender = "obstacle_slow_down";
  msg.command = true;
  return msg;
}

Float64Stamped create_float64_stamped(const rclcpp::Time & now, const float & data)
{
  Float64Stamped msg;
  msg.stamp = now;
  msg.data = data;
  return msg;
}
}  // namespace

void ObstacleSlowDownModule::init(rclcpp::Node & node, const std::string & module_name)
{
  module_name_ = module_name;
  clock_ = node.get_clock();
  logger_ = node.get_logger();

  // ros parameters
  common_param_ = CommonParam(node);
  slow_down_planning_param_ = SlowDownPlanningParam(node);
  obstacle_filtering_param_ = ObstacleFilteringParam(node);

  objects_of_interest_marker_interface_ = std::make_unique<
    autoware::objects_of_interest_marker_interface::ObjectsOfInterestMarkerInterface>(
    &node, "motion_velocity_planner_common");

  // common publisher
  processing_time_publisher_ =
    node.create_publisher<Float64Stamped>("~/debug/obstacle_slow_down/processing_time_ms", 1);
  virtual_wall_publisher_ =
    node.create_publisher<MarkerArray>("~/obstacle_slow_down/virtual_walls", 1);
  debug_publisher_ = node.create_publisher<MarkerArray>("~/obstacle_slow_down/debug_markers", 1);

  // module publisher
  debug_slow_down_planning_info_pub_ =
    node.create_publisher<Float32MultiArrayStamped>("~/debug/obstacle_slow_down/planning_info", 1);
  processing_time_detail_pub_ = node.create_publisher<autoware_utils::ProcessingTimeDetail>(
    "~/debug/processing_time_detail_ms/obstacle_slow_down", 1);

  // interface publisher
  objects_of_interest_marker_interface_ = std::make_unique<
    autoware::objects_of_interest_marker_interface::ObjectsOfInterestMarkerInterface>(
    &node, "obstacle_slow_down");
  planning_factor_interface_ =
    std::make_unique<autoware::planning_factor_interface::PlanningFactorInterface>(
      &node, "obstacle_slow_down");

  // time keeper
  time_keeper_ = std::make_shared<autoware_utils::TimeKeeper>(processing_time_detail_pub_);
}

void ObstacleSlowDownModule::update_parameters(
  [[maybe_unused]] const std::vector<rclcpp::Parameter> & parameters)
{
}

std::vector<autoware::motion_velocity_planner::SlowDownPointData>
ObstacleSlowDownModule::convert_point_cloud_to_slow_down_points(
  const PlannerData::Pointcloud & pointcloud, const std::vector<TrajectoryPoint> & traj_points,
  const VehicleInfo & vehicle_info, const size_t ego_idx)
{
  if (pointcloud.pointcloud.empty()) {
    return {};
  }

  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const auto & p = obstacle_filtering_param_;

  std::vector<autoware::motion_velocity_planner::SlowDownPointData> slow_down_points;

  // 1. transform pointcloud
  pcl::PointCloud<pcl::PointXYZ>::Ptr pointcloud_ptr =
    std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(pointcloud.pointcloud);
  // 2. downsample & cluster pointcloud
  PointCloud::Ptr filtered_points_ptr(new PointCloud);
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(pointcloud_ptr);
  filter.setLeafSize(
    p.pointcloud_obstacle_filtering_param.pointcloud_voxel_grid_x,
    p.pointcloud_obstacle_filtering_param.pointcloud_voxel_grid_y,
    p.pointcloud_obstacle_filtering_param.pointcloud_voxel_grid_z);
  filter.filter(*filtered_points_ptr);

  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  tree->setInputCloud(filtered_points_ptr);
  std::vector<pcl::PointIndices> clusters;
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
  ec.setClusterTolerance(p.pointcloud_obstacle_filtering_param.pointcloud_cluster_tolerance);
  ec.setMinClusterSize(p.pointcloud_obstacle_filtering_param.pointcloud_min_cluster_size);
  ec.setMaxClusterSize(p.pointcloud_obstacle_filtering_param.pointcloud_max_cluster_size);
  ec.setSearchMethod(tree);
  ec.setInputCloud(filtered_points_ptr);
  ec.extract(clusters);

  // 3. convert clusters to obstacles
  for (const auto & cluster_indices : clusters) {
    double ego_to_slow_down_front_collision_distance = std::numeric_limits<double>::max();
    double ego_to_slow_down_back_collision_distance = std::numeric_limits<double>::min();
    double lat_dist_from_obstacle_to_traj = std::numeric_limits<double>::max();
    std::optional<geometry_msgs::msg::Point> slow_down_front_collision_point = std::nullopt;
    std::optional<geometry_msgs::msg::Point> slow_down_back_collision_point = std::nullopt;

    for (const auto & index : cluster_indices.indices) {
      const auto obstacle_point = autoware::motion_velocity_planner::utils::to_geometry_point(
        filtered_points_ptr->points[index]);
      const auto current_lat_dist_from_obstacle_to_traj =
        autoware::motion_utils::calcLateralOffset(traj_points, obstacle_point);
      const auto min_lat_dist_to_traj_poly =
        std::abs(current_lat_dist_from_obstacle_to_traj) - vehicle_info.vehicle_width_m;

      if (min_lat_dist_to_traj_poly >= p.max_lat_margin) {
        continue;
      }

      const auto current_ego_to_obstacle_distance =
        autoware::motion_velocity_planner::utils::calc_distance_to_front_object(
          traj_points, ego_idx, obstacle_point);
      if (!current_ego_to_obstacle_distance) {
        continue;
      }

      lat_dist_from_obstacle_to_traj =
        std::min(lat_dist_from_obstacle_to_traj, current_lat_dist_from_obstacle_to_traj);

      if (*current_ego_to_obstacle_distance < ego_to_slow_down_front_collision_distance) {
        slow_down_front_collision_point = obstacle_point;
        ego_to_slow_down_front_collision_distance = *current_ego_to_obstacle_distance;
      } else if (*current_ego_to_obstacle_distance > ego_to_slow_down_back_collision_distance) {
        slow_down_back_collision_point = obstacle_point;
        ego_to_slow_down_back_collision_distance = *current_ego_to_obstacle_distance;
      }
    }

    if (slow_down_front_collision_point) {
      slow_down_points.emplace_back(
        slow_down_front_collision_point, slow_down_back_collision_point,
        lat_dist_from_obstacle_to_traj);
    }
  }

  return slow_down_points;
}

VelocityPlanningResult ObstacleSlowDownModule::plan(
  const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> & raw_trajectory_points,
  [[maybe_unused]] const std::vector<autoware_planning_msgs::msg::TrajectoryPoint> &
    smoothed_trajectory_points,
  const std::shared_ptr<const PlannerData> planner_data)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  stop_watch_.tic();
  debug_data_ptr_ = std::make_shared<DebugData>();
  decimated_traj_polys_ = std::nullopt;

  const auto decimated_traj_points = utils::decimate_trajectory_points_from_ego(
    raw_trajectory_points, planner_data->current_odometry.pose.pose,
    planner_data->ego_nearest_dist_threshold, planner_data->ego_nearest_yaw_threshold,
    planner_data->trajectory_polygon_collision_check.decimate_trajectory_step_length, 0.0);

  auto slow_down_obstacles_for_predicted_object = filter_slow_down_obstacle_for_predicted_object(
    planner_data->current_odometry, planner_data->ego_nearest_dist_threshold,
    planner_data->ego_nearest_yaw_threshold, raw_trajectory_points, decimated_traj_points,
    planner_data->objects, rclcpp::Time(planner_data->predicted_objects_header.stamp),
    planner_data->vehicle_info_, planner_data->trajectory_polygon_collision_check);

  auto slow_down_obstacles_for_point_cloud = filter_slow_down_obstacle_for_point_cloud(
    planner_data->current_odometry, raw_trajectory_points, decimated_traj_points,
    planner_data->no_ground_pointcloud, planner_data->vehicle_info_,
    planner_data->trajectory_polygon_collision_check,
    planner_data->find_index(raw_trajectory_points, planner_data->current_odometry.pose.pose));

  const auto slow_down_obstacles = autoware::motion_velocity_planner::utils::concat_vectors(
    std::move(slow_down_obstacles_for_predicted_object),
    std::move(slow_down_obstacles_for_point_cloud));

  VelocityPlanningResult result;
  result.slowdown_intervals = plan_slow_down(
    planner_data, raw_trajectory_points, slow_down_obstacles, result.velocity_limit,
    planner_data->vehicle_info_);

  // clear velocity limit if necessary
  if (result.velocity_limit) {
    need_to_clear_velocity_limit_ = true;
  } else {
    if (need_to_clear_velocity_limit_) {
      // clear velocity limit
      result.velocity_limit_clear_command =
        create_velocity_limit_clear_command(clock_->now(), module_name_);
      need_to_clear_velocity_limit_ = false;
    }
  }

  publish_debug_info();

  return result;
}

std::string ObstacleSlowDownModule::get_module_name() const
{
  return module_name_;
}

std::vector<SlowDownObstacle>
ObstacleSlowDownModule::filter_slow_down_obstacle_for_predicted_object(
  const Odometry & odometry, const double ego_nearest_dist_threshold,
  const double ego_nearest_yaw_threshold, const std::vector<TrajectoryPoint> & traj_points,
  const std::vector<TrajectoryPoint> & decimated_traj_points,
  const std::vector<std::shared_ptr<PlannerData::Object>> & objects,
  const rclcpp::Time & predicted_objects_stamp, const VehicleInfo & vehicle_info,
  const TrajectoryPolygonCollisionCheck & trajectory_polygon_collision_check)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const auto & current_pose = odometry.pose.pose;
  nero_osd_cycle_ = NeroOsdCycle{&odometry, &vehicle_info, false, {}};
  if (nero_osd_param().enabled || nero_osd_param().debug) {
    nero_osd_record(traj_points, objects, current_pose.position);
  }

  // calculate collision points with trajectory with lateral stop margin
  // NOTE: For additional margin, hysteresis is not divided by two.
  const auto & p = obstacle_filtering_param_;
  const auto & tp = trajectory_polygon_collision_check;
  const auto decimated_traj_polys_with_lat_margin = polygon_utils::create_one_step_polygons(
    decimated_traj_points, vehicle_info, odometry.pose.pose,
    p.max_lat_margin + p.lat_hysteresis_margin, tp.enable_to_consider_current_pose,
    tp.time_to_convergence, tp.decimate_trajectory_step_length);
  debug_data_ptr_->decimated_traj_polys = decimated_traj_polys_with_lat_margin;
  // The band also says where a slow-down begins and ends. So who has another reach gets a band of their own, and nobody else's moves.
  std::map<double, std::vector<Polygon2d>> bands;
  bands.emplace(p.max_lat_margin, decimated_traj_polys_with_lat_margin);
  const auto band_of = [&](const double reach) -> const std::vector<Polygon2d> & {
    const auto known = bands.find(reach);
    if (known != bands.end()) return known->second;
    return bands
      .emplace(
        reach, polygon_utils::create_one_step_polygons(
                 decimated_traj_points, vehicle_info, odometry.pose.pose, reach + p.lat_hysteresis_margin,
                 tp.enable_to_consider_current_pose, tp.time_to_convergence, tp.decimate_trajectory_step_length))
      .first->second;
  };
  // how far beside our way a thing of this class still sets a limit
  const auto reach_of = [&](const PredictedObject & object) {
    if (object.classification.empty()) return p.max_lat_margin;
    const auto & twist = object.kinematics.initial_twist_with_covariance.twist.linear;
    const auto uuid = autoware_utils::to_hex_string(object.object_id);
    const bool moving = !has_stood(uuid) && is_moving(uuid, std::hypot(twist.x, twist.y));
    return slow_down_planning_param_.get_object_param_by_label(class_of(object), moving).reach;
  };

  // slow down
  slow_down_condition_counter_.reset_current_uuids();
  std::vector<SlowDownObstacle> slow_down_obstacles;
  for (const auto & object : objects) {
    // 1. rough filtering
    // 1.1. Check if the obstacle is in front of the ego.
    const double lon_dist_from_ego_to_obj = dist_until_passed(object, traj_points, current_pose.position);
    if (lon_dist_from_ego_to_obj < 0.0) {
      continue;
    }

    // 1.2. Check if the rough lateral distance is smaller than the threshold.
    const double min_lat_dist_to_traj_poly =
      utils::calc_possible_min_dist_from_obj_to_traj_poly(object, traj_points, vehicle_info);
    const double reach = reach_of(object->predicted_object);
    if (reach < min_lat_dist_to_traj_poly) {
      continue;
    }

    // 2. precise filtering
    const auto & decimated_traj_polys = get_decimated_traj_polys(
      traj_points, current_pose, vehicle_info, ego_nearest_dist_threshold,
      ego_nearest_yaw_threshold, trajectory_polygon_collision_check);
    const double dist_from_obj_poly_to_traj_poly =
      object->get_dist_to_traj_poly(decimated_traj_polys);
    const auto slow_down_obstacle = create_slow_down_obstacle_for_predicted_object(
      traj_points, band_of(reach), object, predicted_objects_stamp, dist_from_obj_poly_to_traj_poly, reach);
    if (slow_down_obstacle) {
      slow_down_obstacles.push_back(*slow_down_obstacle);
      continue;
    }
  }
  // A person, or a thing without a name (it may be one), we are slow for because they stood and who is not taken this time (missing on the list, without a name, a step out of reach):
  // that is one cycle out of reach, as for everybody on the list, and not gone at once. They hold their last place until then
  // (31 Dec 2026, simulator: the list lost who stepped out for 0.1 to 0.3 s, and the limit was gone right before the stop)
  for (const auto & known : prev_slow_down_object_obstacles_) {
    const bool is_taken = std::any_of(
      slow_down_obstacles.begin(), slow_down_obstacles.end(), [&](const auto & o) { return o.uuid == known.uuid; });
    if (is_taken || !has_stood(known.uuid)) continue;
    const auto & last_of_it =
      known.classification.label == ObjectClassification::UNKNOWN ? known.back_collision_point : known.pose.position;
    if (autoware::motion_utils::calcSignedArcLength(traj_points, current_pose.position, last_of_it) < 0.0) continue;
    slow_down_condition_counter_.add_current_uuid(known.uuid);
    if (slow_down_condition_counter_.decrease_counter(known.uuid) <= -p.successive_num_to_exit_slow_down_condition) continue;
    slow_down_obstacles.push_back(known);
  }
  slow_down_condition_counter_.remove_counter_unless_updated();
  prev_slow_down_object_obstacles_ = slow_down_obstacles;

  RCLCPP_DEBUG(
    logger_, "The number of output obstacles of filter_slow_down_obstacles is %ld",
    slow_down_obstacles.size());
  return slow_down_obstacles;
}

std::vector<SlowDownObstacle> ObstacleSlowDownModule::filter_slow_down_obstacle_for_point_cloud(
  const Odometry & odometry, const std::vector<TrajectoryPoint> & traj_points,
  const std::vector<TrajectoryPoint> & decimated_traj_points,
  const PlannerData::Pointcloud & point_cloud, const VehicleInfo & vehicle_info,
  const TrajectoryPolygonCollisionCheck & trajectory_polygon_collision_check, size_t ego_idx)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  if (!obstacle_filtering_param_.use_pointcloud) {
    return std::vector<SlowDownObstacle>{};
  }

  // calculate collision points with trajectory with lateral stop margin
  // NOTE: For additional margin, hysteresis is not divided by two.
  const auto & p = obstacle_filtering_param_;
  const auto & tp = trajectory_polygon_collision_check;
  const auto decimated_traj_polys_with_lat_margin = polygon_utils::create_one_step_polygons(
    decimated_traj_points, vehicle_info, odometry.pose.pose,
    p.max_lat_margin + p.lat_hysteresis_margin, tp.enable_to_consider_current_pose,
    tp.time_to_convergence, tp.decimate_trajectory_step_length);
  debug_data_ptr_->decimated_traj_polys = decimated_traj_polys_with_lat_margin;

  // Get Objects
  const std::vector<autoware::motion_velocity_planner::SlowDownPointData> slow_down_points_data =
    convert_point_cloud_to_slow_down_points(point_cloud, traj_points, vehicle_info, ego_idx);

  // slow down
  std::vector<SlowDownObstacle> slow_down_obstacles;
  for (const auto & slow_down_point_data : slow_down_points_data) {
    if (!slow_down_point_data.front) {
      continue;
    }
    const auto & front_collision_point = *slow_down_point_data.front;
    const auto & back_collision_point = slow_down_point_data.back.value_or(front_collision_point);

    const auto slow_down_obstacle = create_slow_down_obstacle_for_point_cloud(
      rclcpp::Time(point_cloud.pointcloud.header.stamp), front_collision_point,
      back_collision_point, slow_down_point_data.lat_dist_to_traj);
    slow_down_obstacles.push_back(slow_down_obstacle);
  }

  RCLCPP_DEBUG(
    logger_, "The number of output obstacles of filter_slow_down_obstacles is %ld",
    slow_down_obstacles.size());
  return slow_down_obstacles;
}

std::optional<SlowDownObstacle>
ObstacleSlowDownModule::create_slow_down_obstacle_for_predicted_object(
  const std::vector<TrajectoryPoint> & traj_points,
  const std::vector<Polygon2d> & decimated_traj_polys_with_lat_margin,
  const std::shared_ptr<PlannerData::Object> object, const rclcpp::Time & predicted_objects_stamp,
  const double dist_from_obj_poly_to_traj_poly, const double reach)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const auto & p = obstacle_filtering_param_;

  const auto & obj_uuid = object->predicted_object.object_id;
  const auto & obj_uuid_str = autoware_utils::to_hex_string(obj_uuid);
  const auto & obj_label = object->predicted_object.classification.at(0).label;
  slow_down_condition_counter_.add_current_uuid(obj_uuid_str);

  const bool is_prev_obstacle_slow_down =
    utils::get_obstacle_from_uuid(prev_slow_down_object_obstacles_, obj_uuid_str).has_value();

  if (!is_slow_down_obstacle(obj_label)) {
    return std::nullopt;
  }

  if (dist_from_obj_poly_to_traj_poly <= p.min_lat_margin) {
    return std::nullopt;
  }

  // check lateral distance considering hysteresis
  const bool is_lat_dist_low = is_lower_considering_hysteresis(
    dist_from_obj_poly_to_traj_poly, is_prev_obstacle_slow_down,
    reach + p.lat_hysteresis_margin / 2.0, reach - p.lat_hysteresis_margin / 2.0);

  // NERO_OSD_NOT_IN_WAY (nero_osd.hpp): a moving vehicle that is not in ego's way does not meet the condition (the
  // stock 5-cycle hysteresis still applies); NERO_OSD_DEBUG=1 alone only logs
  bool nero_not_in_way = false;
  if (is_lat_dist_low && (nero_osd_param().enabled || nero_osd_param().debug)) {
    nero_not_in_way =
      nero_osd_not_in_way(traj_points, object, dist_from_obj_poly_to_traj_poly, obj_uuid_str) &&
      nero_osd_param().enabled;
  }
  const bool is_slow_down_condition_met = is_lat_dist_low && !nero_not_in_way;

  const bool is_slow_down_required = [&]() {
    if (is_prev_obstacle_slow_down) {
      // check if exiting slow down
      if (!is_slow_down_condition_met) {
        const int count = slow_down_condition_counter_.decrease_counter(obj_uuid_str);
        if (count <= -p.successive_num_to_exit_slow_down_condition) {
          slow_down_condition_counter_.reset(obj_uuid_str);
          return false;
        }
      } else if (has_stood(obj_uuid_str)) {
        slow_down_condition_counter_.increase_counter(obj_uuid_str);  // seen again: the cycles to the exit begin anew
      }
      return true;
    }
    // check if entering slow down
    if (is_slow_down_condition_met) {
      if (takes_the_place_of_known(object->predicted_object, traj_points)) return true;
      const int count = slow_down_condition_counter_.increase_counter(obj_uuid_str);
      // NERO_OSD_PERSON 4th field <entry_n> (sidegap): a pedestrian / bicycle enters after entry_n cycles instead of
      // successive_num_to_entry_slow_down_condition (5 = 0.5 s: a walker first tracked 1.3 m before the bumper is beside
      // the robot before the stock entry, 22 Nov 14:38:23)
      const int nero_person_entry = nero_person_param().on ? nero_person_param().entry_n : 0;
      const int entry_n =
        (nero_person_entry > 0 && (obj_label == ObjectClassification::PEDESTRIAN ||
                                   obj_label == ObjectClassification::BICYCLE))
          ? std::min(nero_person_entry, p.successive_num_to_entry_slow_down_condition)
          : p.successive_num_to_entry_slow_down_condition;
      if (entry_n <= count) {
        slow_down_condition_counter_.reset(obj_uuid_str);
        return true;
      }
    }
    return false;
  }();
  if (!is_slow_down_required) {
    RCLCPP_DEBUG(
      logger_, "[SlowDown] Ignore obstacle (%s) since it's far from trajectory. (%f [m])",
      obj_uuid_str.substr(0, 4).c_str(), dist_from_obj_poly_to_traj_poly);
    return std::nullopt;
  }

  const auto obstacle_poly = autoware_utils::to_polygon2d(
    object->predicted_object.kinematics.initial_pose_with_covariance.pose,
    object->predicted_object.shape);

  std::vector<Polygon2d> front_collision_polygons;
  size_t front_seg_idx = 0;
  std::vector<Polygon2d> back_collision_polygons;
  size_t back_seg_idx = 0;
  for (size_t i = 0; i < decimated_traj_polys_with_lat_margin.size(); ++i) {
    std::vector<Polygon2d> collision_polygons;
    bg::intersection(decimated_traj_polys_with_lat_margin.at(i), obstacle_poly, collision_polygons);

    if (!collision_polygons.empty()) {
      if (front_collision_polygons.empty()) {
        front_collision_polygons = collision_polygons;
        front_seg_idx = i == 0 ? i : i - 1;
      }
      back_collision_polygons = collision_polygons;
      back_seg_idx = i == 0 ? i : i - 1;
    } else {
      if (!back_collision_polygons.empty()) {
        break;  // for efficient calculation
      }
    }
  }

  if (front_collision_polygons.empty() || back_collision_polygons.empty()) {
    RCLCPP_DEBUG(
      logger_, "[SlowDown] Ignore obstacle (%s) since there is no collision point",
      obj_uuid_str.substr(0, 4).c_str());
    return std::nullopt;
  }

  // calculate front collision point
  double front_min_dist = std::numeric_limits<double>::max();
  geometry_msgs::msg::Point front_collision_point;
  for (const auto & collision_poly : front_collision_polygons) {
    for (const auto & collision_point : collision_poly.outer()) {
      const auto collision_geom_point = to_geom_point(collision_point);
      const double dist = autoware::motion_utils::calcLongitudinalOffsetToSegment(
        traj_points, front_seg_idx, collision_geom_point);
      if (dist < front_min_dist) {
        front_min_dist = dist;
        front_collision_point = collision_geom_point;
      }
    }
  }

  // calculate back collision point
  double back_max_dist = -std::numeric_limits<double>::max();
  geometry_msgs::msg::Point back_collision_point = front_collision_point;
  for (const auto & collision_poly : back_collision_polygons) {
    for (const auto & collision_point : collision_poly.outer()) {
      const auto collision_geom_point = to_geom_point(collision_point);
      const double dist = autoware::motion_utils::calcLongitudinalOffsetToSegment(
        traj_points, back_seg_idx, collision_geom_point);
      if (back_max_dist < dist) {
        back_max_dist = dist;
        back_collision_point = collision_geom_point;
      }
    }
  }

  return SlowDownObstacle{
    obj_uuid_str,
    predicted_objects_stamp,
    class_of(object->predicted_object),
    object->get_predicted_pose(clock_->now(), predicted_objects_stamp),
    object->get_lon_vel_relative_to_traj(traj_points),
    object->get_lat_vel_relative_to_traj(traj_points),
    dist_from_obj_poly_to_traj_poly,
    front_collision_point,
    back_collision_point};
}

void ObstacleSlowDownModule::nero_osd_record(
  const std::vector<TrajectoryPoint> & traj_points,
  const std::vector<std::shared_ptr<PlannerData::Object>> & objects, const geometry_msgs::msg::Point & ego_pos)
{
  // the measured offset of every moving vehicle near ego's path (within 8 m aside, 10 m behind .. 60 m ahead)
  if (traj_points.size() < 2) {
    return;
  }
  const double now = clock_->now().seconds();
  nero_osd_history_.prune(now);
  for (const auto & object : objects) {
    const auto & po = object->predicted_object;
    const uint8_t label = po.classification.at(0).label;
    if (
      label != ObjectClassification::CAR && label != ObjectClassification::TRUCK &&
      label != ObjectClassification::BUS && label != ObjectClassification::TRAILER &&
      label != ObjectClassification::MOTORCYCLE) {
      continue;
    }
    const double lon = object->get_dist_from_ego_longitudinal(traj_points, ego_pos);
    if (lon < -10.0 || 60.0 < lon) {
      continue;
    }
    const double d = object->get_dist_to_traj_lateral(traj_points);
    if (8.0 < std::abs(d)) {
      continue;
    }
    const auto & tw = po.kinematics.initial_twist_with_covariance.twist;
    nero_osd_history_.add(
      autoware_utils::to_hex_string(po.object_id), now, d, std::hypot(tw.linear.x, tw.linear.y));
  }
}

bool ObstacleSlowDownModule::nero_osd_not_in_way(
  const std::vector<TrajectoryPoint> & traj_points, const std::shared_ptr<PlannerData::Object> & object,
  const double dist_from_obj_poly_to_traj_poly, const std::string & obj_uuid_str)
{
  const auto & np = nero_osd_param();
  auto & c = nero_osd_cycle_;
  if (!c.odometry || !c.vehicle_info || traj_points.size() < 2) {
    return false;
  }
  const auto & predicted_object = object->predicted_object;
  const uint8_t label = predicted_object.classification.at(0).label;
  const bool is_vehicle =
    label == ObjectClassification::CAR || label == ObjectClassification::TRUCK ||
    label == ObjectClassification::BUS || label == ObjectClassification::TRAILER ||
    label == ObjectClassification::MOTORCYCLE;
  const auto & pose = predicted_object.kinematics.initial_pose_with_covariance.pose;
  const auto & twist = predicted_object.kinematics.initial_twist_with_covariance.twist;
  const double v_obj = std::hypot(twist.linear.x, twist.linear.y);
  if (!is_vehicle || v_obj < np.min_v) {
    if (np.debug) {
      RCLCPP_INFO(
        logger_, "[NERO_OSD] %s cls %d v %.2f gap %.2f -> stock (class / speed)",
        obj_uuid_str.substr(0, 6).c_str(), label, v_obj, dist_from_obj_poly_to_traj_poly);
    }
    return false;
  }
  constexpr double dt = 0.1;
  const auto & vi = *c.vehicle_info;
  const auto & ego_pose = c.odometry->pose.pose;
  const double v0 = std::max(0.0, c.odometry->twist.twist.linear.x);
  // ego's footprints along the trajectory, once per cycle: from its speed, accelerating at 1 m/s2 up to the trajectory's
  // speed (the closest ego could get to a car ahead)
  if (!c.ego_ready) {
    c.ego_ready = true;
    std::vector<double> cum{0.0};
    for (size_t i = 1; i < traj_points.size(); ++i) {
      cum.push_back(
        cum.back() + autoware_utils::calc_distance2d(traj_points.at(i - 1), traj_points.at(i)));
    }
    constexpr double ego_acc = 1.0;
    double s = autoware::motion_utils::calcSignedArcLength(traj_points, 0, ego_pose.position);
    double v = v0;
    for (double t = 0.0; t <= np.t_s + 1e-6; t += dt) {
      const auto fp_pose = autoware::motion_utils::calcLongitudinalOffsetPose(traj_points, 0, s);
      if (!fp_pose) {
        break;
      }
      c.ego_footprints.push_back(autoware_utils::to_footprint(
        *fp_pose, vi.max_longitudinal_offset_m, vi.rear_overhang_m, vi.vehicle_width_m));
      const size_t k = std::min<size_t>(
        std::upper_bound(cum.begin(), cum.end(), s) - cum.begin(), traj_points.size() - 1);
      v = std::min<double>(v + ego_acc * dt, std::max(v0, static_cast<double>(traj_points.at(k).longitudinal_velocity_mps)));
      s += v * dt;
    }
  }
  // its box carried at its current velocity in the trajectory's frame (cutin_1027's check)
  const double obj_yaw = tf2::getYaw(pose.orientation);
  const double traj_yaw = tf2::getYaw(
    traj_points.at(autoware::motion_utils::findNearestIndex(traj_points, pose.position)).pose.orientation);
  const double dir_rel =
    autoware_utils::normalize_radian(obj_yaw + std::atan2(twist.linear.y, twist.linear.x) - traj_yaw);
  const double yaw_rel = autoware_utils::normalize_radian(obj_yaw - traj_yaw);
  const double angle_deg = std::abs(yaw_rel) * 180.0 / M_PI;
  const double s_obj = autoware::motion_utils::calcSignedArcLength(traj_points, 0, pose.position);
  const double d_obj = autoware::motion_utils::calcLateralOffset(traj_points, pose.position);
  // its speed toward / away from ego's path: the measured offset trend (1 s) once it exists, else its heading
  double v_lat = v_obj * std::sin(dir_rel);
  double v_lat_meas = 0.0;
  const bool measured = nero_osd_history_.rate(obj_uuid_str, v_lat_meas);
  if (measured) {
    v_lat = v_lat_meas;
  }
  // its speed changes at its measured acceleration (-4..+1 m/s2), else it keeps its speed
  double a_obj = 0.0;
  if (nero_osd_history_.rate(obj_uuid_str, a_obj, true)) {
    a_obj = std::clamp(a_obj, -4.0, 1.0);
  }
  const auto travelled = [&](const double t) {
    const double t_stop = a_obj < 0.0 ? v_obj / -a_obj : std::numeric_limits<double>::max();
    const double tt = std::min(t, t_stop);
    return v_obj * tt + 0.5 * a_obj * tt * tt;
  };
  double d_min = std::numeric_limits<double>::max();
  double d_now = std::numeric_limits<double>::max();
  double t_min = 0.0;
  for (size_t i = 0; i < c.ego_footprints.size(); ++i) {
    const double t = dt * static_cast<double>(i);
    Polygon2d obj_poly;
    if (i == 0) {
      obj_poly = autoware_utils::to_polygon2d(pose, predicted_object.shape);
    } else {
      const auto base = autoware::motion_utils::calcLongitudinalOffsetPose(
        traj_points, 0, s_obj + travelled(t) * std::cos(dir_rel));
      if (!base) {
        break;
      }
      const double by = tf2::getYaw(base->orientation);
      const double d = d_obj + v_lat * t;
      auto q = pose;
      q.position.x = base->position.x - d * std::sin(by);
      q.position.y = base->position.y + d * std::cos(by);
      q.orientation = autoware_utils::create_quaternion_from_yaw(by + yaw_rel);
      obj_poly = autoware_utils::to_polygon2d(q, predicted_object.shape);
    }
    const double d = boost::geometry::distance(c.ego_footprints.at(i), obj_poly);
    if (i == 0) {
      d_now = d;
    }
    if (d < d_min) {
      d_min = d;
      t_min = t;
    }
  }
  // its offset to ego's path within t_s (shrinking = moving toward the path)
  const double d_end = d_obj + v_lat * np.t_s;
  const double approach =
    std::abs(d_obj) - ((d_obj > 0.0) != (d_end > 0.0) ? 0.0 : std::min(std::abs(d_obj), std::abs(d_end)));
  // (separating) never closer than it is now (or than keep_m, when farther now)
  const bool pull_away = np.min_gap_m <= d_now && std::min(d_now, np.keep_m) - 0.05 <= d_min;
  // (beside) keeping its own lane next to ego's
  const bool beside = angle_deg <= np.max_deg && approach < np.approach_m && np.min_gap_m <= d_min &&
                      np.min_gap_m <= dist_from_obj_poly_to_traj_poly;
  // (passing) clearly faster along the path and never within pass_m
  const bool passing = 0.0 < np.pass_m && v0 + 0.5 <= v_obj * std::cos(dir_rel) && np.pass_m <= d_min;
  const bool not_in_way = pull_away || beside || passing;
  if (np.debug) {
    RCLCPP_INFO(
      logger_,
      "[NERO_OSD] %s cls %d v %.2f a %.2f ang %.1f gap %.2f lon %.2f d_obj %.2f vlat %.2f%s appr %.2f dmin %.2f t %.1f "
      "dnow %.2f v_ego %.2f -> %s",
      obj_uuid_str.substr(0, 6).c_str(), label, v_obj, a_obj, angle_deg, dist_from_obj_poly_to_traj_poly,
      s_obj - autoware::motion_utils::calcSignedArcLength(traj_points, 0, ego_pose.position), d_obj, v_lat,
      measured ? "m" : "h", approach, d_min, t_min, d_now, v0,
      pull_away ? "not in way (separating)" : beside ? "not in way (beside)" : passing ? "not in way (passing)" : "stock");
  }
  return not_in_way;
}

SlowDownObstacle ObstacleSlowDownModule::create_slow_down_obstacle_for_point_cloud(
  const rclcpp::Time & stamp, const geometry_msgs::msg::Point & front_collision_point,
  const geometry_msgs::msg::Point & back_collision_point, const double lat_dist_to_traj)
{
  const unique_identifier_msgs::msg::UUID obj_uuid;
  const auto & obj_uuid_str = autoware_utils::to_hex_string(obj_uuid);

  ObjectClassification unknown_object_classification;
  unknown_object_classification.label = ObjectClassification::UNKNOWN;
  unknown_object_classification.probability = 1.0;

  const geometry_msgs::msg::Pose unconfigured_pose;

  const double unconfigured_lon_velocity = 0.;
  const double unconfigured_lat_velocity = 0.;

  return SlowDownObstacle{
    obj_uuid_str,
    stamp,
    unknown_object_classification,
    unconfigured_pose,
    unconfigured_lon_velocity,
    unconfigured_lat_velocity,
    lat_dist_to_traj,
    front_collision_point,
    back_collision_point};
}

std::vector<SlowdownInterval> ObstacleSlowDownModule::plan_slow_down(
  const std::shared_ptr<const PlannerData> planner_data,
  const std::vector<TrajectoryPoint> & traj_points, const std::vector<SlowDownObstacle> & obstacles,
  [[maybe_unused]] std::optional<VelocityLimit> & velocity_limit, const VehicleInfo & vehicle_info)
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  auto slow_down_traj_points = traj_points;
  slow_down_debug_multi_array_ = Float32MultiArrayStamped();

  const double dist_to_ego = [&]() {
    const size_t ego_seg_idx = planner_data->find_segment_index(
      slow_down_traj_points, planner_data->current_odometry.pose.pose);
    return autoware::motion_utils::calcSignedArcLength(
      slow_down_traj_points, 0, planner_data->current_odometry.pose.pose.position, ego_seg_idx);
  }();
  const double abs_ego_offset = planner_data->is_driving_forward
                                  ? std::abs(vehicle_info.max_longitudinal_offset_m)
                                  : std::abs(vehicle_info.min_longitudinal_offset_m);

  // define function to insert slow down velocity to trajectory
  const auto insert_point_in_trajectory = [&](const double lon_dist) -> std::optional<size_t> {
    const auto inserted_idx =
      autoware::motion_utils::insertTargetPoint(0, lon_dist, slow_down_traj_points);
    if (inserted_idx) {
      if (inserted_idx.value() + 1 <= slow_down_traj_points.size() - 1) {
        // zero-order hold for velocity interpolation
        slow_down_traj_points.at(inserted_idx.value()).longitudinal_velocity_mps =
          slow_down_traj_points.at(inserted_idx.value() + 1).longitudinal_velocity_mps;
      }
      return inserted_idx.value();
    }
    return std::nullopt;
  };

  std::vector<SlowdownInterval> slowdown_intervals;
  std::vector<SlowDownOutput> new_prev_slow_down_output;
  for (size_t i = 0; i < obstacles.size(); ++i) {
    const auto & obstacle = obstacles.at(i);
    const auto prev_output = get_object_from_uuid(prev_slow_down_output_, obstacle.uuid);

    const bool is_obstacle_moving =
      is_moving(obstacle.uuid, std::hypot(obstacle.velocity, obstacle.lat_velocity));

    // calculate slow down start distance, and insert slow down velocity
    const auto dist_vec_to_slow_down = calculate_distance_to_slow_down_with_constraints(
      planner_data, slow_down_traj_points, obstacle, prev_output, dist_to_ego, vehicle_info,
      is_obstacle_moving);
    if (!dist_vec_to_slow_down) {
      RCLCPP_DEBUG(
        logger_, "[SlowDown] Ignore obstacle (%s) since distance to slow down is not valid",
        obstacle.uuid.c_str());
      continue;
    }
    const auto dist_to_slow_down_start = std::get<0>(*dist_vec_to_slow_down);
    const auto dist_to_slow_down_end = std::get<1>(*dist_vec_to_slow_down);
    const auto feasible_slow_down_vel = std::get<2>(*dist_vec_to_slow_down);
    const auto kept_target_vel = std::get<3>(*dist_vec_to_slow_down);

    // calculate slow down end distance, and insert slow down velocity
    // NOTE: slow_down_start_idx will not be wrong since inserted back point is after inserted
    // front point.
    const auto slow_down_start_idx = insert_point_in_trajectory(dist_to_slow_down_start);
    const auto slow_down_end_idx = dist_to_slow_down_start < dist_to_slow_down_end
                                     ? insert_point_in_trajectory(dist_to_slow_down_end)
                                     : std::nullopt;
    if (!slow_down_end_idx) {
      continue;
    }

    // calculate slow down velocity
    const double stable_slow_down_vel = [&]() {
      if (prev_output) {
        // NERO_OSD_PERSON: a person's target comes DOWN without the 0.9 low-pass (10 %/cycle: ~2 s to halve a gap
        // in speed); it still rises through the filter
        const bool nero_person_on = nero_person_param().on;
        const auto l = obstacle.classification.label;
        if (
          nero_person_on && feasible_slow_down_vel < prev_output->target_vel &&
          (l == ObjectClassification::PEDESTRIAN || l == ObjectClassification::BICYCLE)) {
          return feasible_slow_down_vel;
        }
        // NERO_OSD_CLOSE_LEAD: the close-branch target (already within lead of the robot's speed) is not low-passed down
        static const bool nero_close_on = std::getenv("NERO_OSD_CLOSE_LEAD") != nullptr;
        if (
          nero_close_on && feasible_slow_down_vel < prev_output->target_vel &&
          dist_to_slow_down_start <= dist_to_ego) {
          return feasible_slow_down_vel;
        }
        // the filter smooths the speed; it does not hold a speed that was asked for a place farther ahead
        return autoware::signal_processing::lowpassFilter(
          feasible_slow_down_vel, std::max(prev_output->target_vel, std::min(feasible_slow_down_vel, kept_target_vel)),
          slow_down_planning_param_.lpf_gain_slow_down_vel);
      }
      return feasible_slow_down_vel;
    }();

    // insert slow down velocity between slow start and end
    slowdown_intervals.push_back(SlowdownInterval{
      slow_down_traj_points.at(slow_down_start_idx ? *slow_down_start_idx : 0).pose.position,
      slow_down_traj_points.at(*slow_down_end_idx).pose.position, stable_slow_down_vel});

    // add debug data
    slow_down_debug_multi_array_.data.push_back(obstacle.dist_to_traj_poly);
    slow_down_debug_multi_array_.data.push_back(dist_to_slow_down_start);
    slow_down_debug_multi_array_.data.push_back(dist_to_slow_down_end);
    slow_down_debug_multi_array_.data.push_back(feasible_slow_down_vel);
    slow_down_debug_multi_array_.data.push_back(stable_slow_down_vel);
    slow_down_debug_multi_array_.data.push_back(slow_down_start_idx ? *slow_down_start_idx : -1.0);
    slow_down_debug_multi_array_.data.push_back(*slow_down_end_idx);

    // add virtual wall
    if (slow_down_start_idx && slow_down_end_idx) {
      const size_t ego_idx =
        planner_data->find_index(slow_down_traj_points, planner_data->current_odometry.pose.pose);
      const size_t slow_down_wall_idx = [&]() {
        if (ego_idx < *slow_down_start_idx) return *slow_down_start_idx;
        if (ego_idx < *slow_down_end_idx) return ego_idx;
        return *slow_down_end_idx;
      }();

      const auto markers = autoware::motion_utils::createSlowDownVirtualWallMarker(
        slow_down_traj_points.at(slow_down_wall_idx).pose, "obstacle slow down", clock_->now(), i,
        abs_ego_offset, "", planner_data->is_driving_forward);
      autoware_utils::append_marker_array(markers, &debug_data_ptr_->slow_down_wall_marker);

      // update planning factor
      planning_factor_interface_->add(
        slow_down_traj_points, planner_data->current_odometry.pose.pose,
        slow_down_traj_points.at(*slow_down_start_idx).pose,
        slow_down_traj_points.at(*slow_down_end_idx).pose, PlanningFactor::SLOW_DOWN,
        SafetyFactorArray{}, planner_data->is_driving_forward, stable_slow_down_vel);
    }

    // add debug virtual wall
    if (slow_down_start_idx) {
      const auto markers = autoware::motion_utils::createSlowDownVirtualWallMarker(
        slow_down_traj_points.at(*slow_down_start_idx).pose, "obstacle slow down start",
        clock_->now(), i * 2, abs_ego_offset, "", planner_data->is_driving_forward);
      autoware_utils::append_marker_array(markers, &debug_data_ptr_->slow_down_debug_wall_marker);
    }
    if (slow_down_end_idx) {
      const auto markers = autoware::motion_utils::createSlowDownVirtualWallMarker(
        slow_down_traj_points.at(*slow_down_end_idx).pose, "obstacle slow down end", clock_->now(),
        i * 2 + 1, abs_ego_offset, "", planner_data->is_driving_forward);
      autoware_utils::append_marker_array(markers, &debug_data_ptr_->slow_down_debug_wall_marker);
    }

    // Add debug data
    debug_data_ptr_->obstacles_to_slow_down.push_back(obstacle);

    // update prev_slow_down_output_
    new_prev_slow_down_output.push_back(SlowDownOutput{
      obstacle.uuid, slow_down_traj_points, slow_down_start_idx, slow_down_end_idx,
      stable_slow_down_vel, feasible_slow_down_vel, obstacle.dist_to_traj_poly,
      is_obstacle_moving,
      (obstacle.classification.label == ObjectClassification::PEDESTRIAN ||
       obstacle.classification.label == ObjectClassification::UNKNOWN) &&
        (!is_obstacle_moving || has_stood(obstacle.uuid))});
  }

  // update prev_slow_down_output_
  prev_slow_down_output_ = new_prev_slow_down_output;

  return slowdown_intervals;
}

Float32MultiArrayStamped ObstacleSlowDownModule::get_slow_down_planning_debug_message(
  const rclcpp::Time & current_time)
{
  slow_down_debug_multi_array_.stamp = current_time;
  return slow_down_debug_multi_array_;
}

void ObstacleSlowDownModule::publish_debug_info()
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  // 1. debug marker
  MarkerArray debug_marker;

  // 1.1. obstacles
  for (size_t i = 0; i < debug_data_ptr_->obstacles_to_slow_down.size(); ++i) {
    // obstacle
    const auto obstacle_marker = utils::get_object_marker(
      debug_data_ptr_->obstacles_to_slow_down.at(i).pose, i, "obstacles", 0.7, 0.7, 0.0);
    debug_marker.markers.push_back(obstacle_marker);

    // collision points
    auto front_collision_point_marker = autoware_utils::create_default_marker(
      "map", clock_->now(), "collision_points", i * 2 + 0, Marker::SPHERE,
      autoware_utils::create_marker_scale(0.25, 0.25, 0.25),
      autoware_utils::create_marker_color(1.0, 0.0, 0.0, 0.999));
    front_collision_point_marker.pose.position =
      debug_data_ptr_->obstacles_to_slow_down.at(i).front_collision_point;
    auto back_collision_point_marker = autoware_utils::create_default_marker(
      "map", clock_->now(), "collision_points", i * 2 + 1, Marker::SPHERE,
      autoware_utils::create_marker_scale(0.25, 0.25, 0.25),
      autoware_utils::create_marker_color(1.0, 0.0, 0.0, 0.999));
    back_collision_point_marker.pose.position =
      debug_data_ptr_->obstacles_to_slow_down.at(i).back_collision_point;

    debug_marker.markers.push_back(front_collision_point_marker);
    debug_marker.markers.push_back(back_collision_point_marker);
  }

  // 1.2. slow down debug wall marker
  autoware_utils::append_marker_array(debug_data_ptr_->slow_down_debug_wall_marker, &debug_marker);

  // 1.3. detection area
  auto decimated_traj_polys_marker = autoware_utils::create_default_marker(
    "map", clock_->now(), "detection_area", 0, Marker::LINE_LIST,
    autoware_utils::create_marker_scale(0.01, 0.0, 0.0),
    autoware_utils::create_marker_color(0.0, 1.0, 0.0, 0.999));
  for (const auto & decimated_traj_poly : debug_data_ptr_->decimated_traj_polys) {
    for (size_t dp_idx = 0; dp_idx < decimated_traj_poly.outer().size(); ++dp_idx) {
      const auto & current_point = decimated_traj_poly.outer().at(dp_idx);
      const auto & next_point =
        decimated_traj_poly.outer().at((dp_idx + 1) % decimated_traj_poly.outer().size());

      decimated_traj_polys_marker.points.push_back(
        autoware_utils::create_point(current_point.x(), current_point.y(), 0.0));
      decimated_traj_polys_marker.points.push_back(
        autoware_utils::create_point(next_point.x(), next_point.y(), 0.0));
    }
  }
  debug_marker.markers.push_back(decimated_traj_polys_marker);

  debug_publisher_->publish(debug_marker);

  // 2. virtual wall
  virtual_wall_publisher_->publish(debug_data_ptr_->slow_down_wall_marker);

  // 3. slow down planning info
  const auto slow_down_debug_msg = get_slow_down_planning_debug_message(clock_->now());
  debug_slow_down_planning_info_pub_->publish(slow_down_debug_msg);

  // 4. objects of interest
  objects_of_interest_marker_interface_->publishMarkerArray();

  // 5. processing time
  processing_time_publisher_->publish(create_float64_stamped(clock_->now(), stop_watch_.toc()));

  // 6. planning factor
  planning_factor_interface_->publish();
}

bool ObstacleSlowDownModule::is_slow_down_obstacle(const uint8_t label) const
{
  const auto & types = obstacle_filtering_param_.object_types;
  return std::find(types.begin(), types.end(), label) != types.end();
}

bool ObstacleSlowDownModule::is_moving(const std::string & uuid, const double speed) const
{
  const auto & p = slow_down_planning_param_;
  const auto prev_output = get_object_from_uuid(prev_slow_down_output_, uuid);
  if (!prev_output) {
    return speed > p.moving_object_speed_threshold;
  }
  if (prev_output->is_obstacle_moving) {
    return speed > p.moving_object_speed_threshold - p.moving_object_hysteresis_range;
  }
  return speed > p.moving_object_speed_threshold + p.moving_object_hysteresis_range;
}

bool ObstacleSlowDownModule::takes_the_place_of_known(
  const PredictedObject & object, const std::vector<TrajectoryPoint> & traj_points) const
{
  const auto is_unnamed = [](const auto & c) { return c.label == ObjectClassification::UNKNOWN; };
  if (!is_unnamed(object.classification.at(0))) return false;
  const auto along = [&](const auto & p) { return autoware::motion_utils::calcSignedArcLength(traj_points, 0, p); };
  double begin = std::numeric_limits<double>::max();
  double end = std::numeric_limits<double>::lowest();
  const auto outline = autoware_utils::to_polygon2d(object.kinematics.initial_pose_with_covariance.pose, object.shape);
  for (const auto & p : outline.outer()) {
    const double s = along(to_geom_point(p));
    begin = std::min(begin, s);
    end = std::max(end, s);
  }
  return std::any_of(
    prev_slow_down_object_obstacles_.begin(), prev_slow_down_object_obstacles_.end(), [&](const auto & known) {
      return is_unnamed(known.classification) && has_stood(known.uuid) && begin <= along(known.back_collision_point) &&
             along(known.front_collision_point) <= end;
    });
}

double ObstacleSlowDownModule::dist_until_passed(
  const std::shared_ptr<PlannerData::Object> & object, const std::vector<TrajectoryPoint> & traj_points,
  const geometry_msgs::msg::Point & ego) const
{
  const double to_middle = object->get_dist_from_ego_longitudinal(traj_points, ego);
  const auto & o = object->predicted_object;
  if (to_middle >= 0.0 || o.classification.empty() || o.classification.at(0).label != ObjectClassification::UNKNOWN) {
    return to_middle;
  }
  double to_far_end = to_middle;
  for (const auto & p : autoware_utils::to_polygon2d(o.kinematics.initial_pose_with_covariance.pose, o.shape).outer()) {
    to_far_end = std::max(to_far_end, autoware::motion_utils::calcSignedArcLength(traj_points, ego, to_geom_point(p)));
  }
  return to_far_end;
}

ObjectClassification ObstacleSlowDownModule::class_of(const PredictedObject & object) const
{
  const auto uuid = autoware_utils::to_hex_string(object.object_id);
  const auto & now = object.classification.at(0);
  if (now.label != ObjectClassification::UNKNOWN || !has_stood(uuid)) return now;
  const auto known = utils::get_obstacle_from_uuid(prev_slow_down_object_obstacles_, uuid);
  return known ? known->classification : now;
}

bool ObstacleSlowDownModule::has_stood(const std::string & uuid) const
{
  const auto prev_output = get_object_from_uuid(prev_slow_down_output_, uuid);
  return prev_output && prev_output->has_stood;
}

std::optional<std::tuple<double, double, double, double>>
ObstacleSlowDownModule::calculate_distance_to_slow_down_with_constraints(
  const std::shared_ptr<const PlannerData> planner_data,
  const std::vector<TrajectoryPoint> & traj_points, const SlowDownObstacle & obstacle,
  const std::optional<SlowDownOutput> & prev_output, const double dist_to_ego,
  const VehicleInfo & vehicle_info, const bool is_obstacle_moving) const
{
  autoware_utils::ScopedTimeTrack st(__func__, *time_keeper_);

  const double abs_ego_offset = planner_data->is_driving_forward
                                  ? std::abs(vehicle_info.max_longitudinal_offset_m)
                                  : std::abs(vehicle_info.min_longitudinal_offset_m);
  const double obstacle_vel = obstacle.velocity;
  // calculate slow down velocity
  double slow_down_vel =
    calculate_slow_down_velocity(obstacle, prev_output, is_obstacle_moving);
  // NERO_OSD_ONCOMING_STILL=<v_mps>,<yaw_deg> (izparked-2 2026-11-22, Izdihar B7 19:46: the robot passed a car that had stopped
  // for it in the oncoming lane at 0.45 m and 10.7 km/h; Ahmed: "a stopped one still counts": walking pace with a side gap):
  // a standing vehicle facing the robot (heading within 180 - yaw_deg of head-on) inside this module's lateral band (filtering
  // max_lat_margin, 1.1 m) is passed at no more than v_mps; the stock per-type speed applies when it is lower. Unset = stock.
  {
    // sidegap 2026-11-24 (OSDFACING-1123): optional 3rd field <min_left_m> = the cap applies only to a vehicle whose
    // centre lies at least that far LEFT of the trajectory (signed lateral offset, left +): the oncoming side, where B7's
    // car had stopped. A car parked on the robot's own (right) kerb that faces it gets the per-type table like any parked
    // car (23 Nov 14:49 / 21:27 / 21:28, 24 Nov 21:00: 1.2-1.4 m/s for 5-10 s at 0.6-1.9 m). Two fields = any side (as before).
    struct NeroOnc
    {
      bool on{false};
      double v{1.4};
      double yaw_deg{135.0};
      double min_left_m{-1e9};
    };
    static const NeroOnc nero_onc = [] {
      NeroOnc c;
      if (const char * e = std::getenv("NERO_OSD_ONCOMING_STILL")) {
        c.on = std::sscanf(e, "%lf,%lf,%lf", &c.v, &c.yaw_deg, &c.min_left_m) >= 1;
      }
      return c;
    }();
    if (nero_onc.on && !is_obstacle_moving) {
      const auto l = obstacle.classification.label;
      const bool vehicle = l == ObjectClassification::CAR || l == ObjectClassification::TRUCK ||
                           l == ObjectClassification::BUS || l == ObjectClassification::TRAILER;
      const double ego_yaw = tf2::getYaw(planner_data->current_odometry.pose.pose.orientation);
      const double d_yaw =
        std::abs(autoware_utils::normalize_radian(tf2::getYaw(obstacle.pose.orientation) - ego_yaw));
      // side = the larger (more to the left) of: the offset from the trajectory, and the offset from the robot's own
      // heading line (a car that stopped for the robot's left turn / U-turn is right of the turning arc but left of the
      // heading line: it keeps the cap); the cap is dropped only for a car right of both (a car parked on its own kerb)
      const auto & ep = planner_data->current_odometry.pose.pose.position;
      const double heading_offset =
        std::cos(ego_yaw) * (obstacle.pose.position.y - ep.y) - std::sin(ego_yaw) * (obstacle.pose.position.x - ep.x);
      const double traj_offset =
        traj_points.size() < 2 ? 0.0
                               : autoware::motion_utils::calcLateralOffset(traj_points, obstacle.pose.position);
      const double side_offset = std::isfinite(traj_offset) ? std::max(traj_offset, heading_offset) : heading_offset;
      if (
        vehicle && d_yaw > nero_onc.yaw_deg * M_PI / 180.0 && slow_down_vel > nero_onc.v &&
        side_offset < nero_onc.min_left_m) {
        static rclcpp::Clock nero_clock_s(RCL_ROS_TIME);
        RCLCPP_INFO_THROTTLE(
          rclcpp::get_logger("obstacle_slow_down"), nero_clock_s, 1000,
          "[NERO_OSD_ONCOMING_STILL] %s facing the robot (%.0f deg) but %.2f m right of left %.2f: per-type %.2f m/s kept",
          obstacle.uuid.substr(0, 4).c_str(), d_yaw * 180.0 / M_PI, side_offset, nero_onc.min_left_m, slow_down_vel);
      }
      if (
        vehicle && d_yaw > nero_onc.yaw_deg * M_PI / 180.0 && slow_down_vel > nero_onc.v &&
        side_offset >= nero_onc.min_left_m) {
        static rclcpp::Clock nero_clock(RCL_ROS_TIME);
        RCLCPP_INFO_THROTTLE(
          rclcpp::get_logger("obstacle_slow_down"), nero_clock, 1000,
          "[NERO_OSD_ONCOMING_STILL] %s standing, facing the robot (%.0f deg), %.2f m from the path: %.2f -> %.2f m/s",
          obstacle.uuid.substr(0, 4).c_str(), d_yaw * 180.0 / M_PI, obstacle.dist_to_traj_poly, slow_down_vel, nero_onc.v);
        slow_down_vel = nero_onc.v;
      }
    }
  }

  // calculate distance to collision points
  const double dist_to_front_collision =
    autoware::motion_utils::calcSignedArcLength(traj_points, 0, obstacle.front_collision_point);
  const double dist_to_back_collision =
    autoware::motion_utils::calcSignedArcLength(traj_points, 0, obstacle.back_collision_point);

  // calculate offset distance to first collision considering relative velocity
  const double relative_vel =
    planner_data->current_odometry.twist.twist.linear.x - obstacle.velocity;
  const double offset_dist_to_collision = [&]() {
    if (dist_to_front_collision < dist_to_ego + abs_ego_offset) {
      return 0.0;
    }

    // NOTE: This min_relative_vel forces the relative velocity positive if the ego velocity is
    // lower than the obstacle velocity. Without this, the slow down feature will flicker where
    // the ego velocity is very close to the obstacle velocity.
    constexpr double min_relative_vel = 1.0;
    const double time_to_collision = (dist_to_front_collision - dist_to_ego - abs_ego_offset) /
                                     std::max(min_relative_vel, relative_vel);

    constexpr double time_to_collision_margin = 1.0;
    const double cropped_time_to_collision =
      std::max(0.0, time_to_collision - time_to_collision_margin);
    return obstacle_vel * cropped_time_to_collision;
  }();

  // calculate distance during deceleration, slow down preparation, and slow down
  const double min_slow_down_prepare_dist = 3.0;
  const double slow_down_prepare_dist = std::max(
    min_slow_down_prepare_dist,
    slow_down_vel * slow_down_planning_param_.time_margin_on_target_velocity);
  const double deceleration_dist = offset_dist_to_collision + dist_to_front_collision -
                                   abs_ego_offset - dist_to_ego - slow_down_prepare_dist;
  const double slow_down_dist =
    dist_to_back_collision - dist_to_front_collision + slow_down_prepare_dist;

  // calculate distance to start/end slow down
  const double dist_to_slow_down_start = dist_to_ego + deceleration_dist;
  // NERO_OSD_PERSON: for a person the stock interval ends where the BUMPER passes his far edge (end = back collision -
  // front offset), so the limit is gone while he is still beside the body (23 Nov 14:19:36.6: the 0.92 m/s entry vanished
  // with the walker at the bumper, the robot then accelerated beside him); here it ends when the REAR has passed him
  const auto plbl = obstacle.classification.label;
  const bool nero_person_obj = nero_person_param().on && (plbl == ObjectClassification::PEDESTRIAN ||
                                                          plbl == ObjectClassification::BICYCLE);
  // A thing without a name may be a person: slow until the rear has passed it, too
  const double nero_body_ext =
    nero_person_obj || plbl == ObjectClassification::UNKNOWN ? abs_ego_offset + (planner_data->is_driving_forward
                                          ? std::abs(vehicle_info.min_longitudinal_offset_m)
                                          : std::abs(vehicle_info.max_longitudinal_offset_m))
                    : 0.0;
  const double dist_to_slow_down_end = dist_to_ego + deceleration_dist + slow_down_dist + nero_body_ext;
  if (100.0 < dist_to_slow_down_start) {
    // NOTE: distance to slow down is too far.
    return std::nullopt;
  }

  // apply low-pass filter to distance to start/end slow down
  const auto apply_lowpass_filter = [&](const double dist_to_slow_down, const auto prev_point) {
    if (prev_output && prev_point) {
      const size_t seg_idx =
        autoware::motion_utils::findNearestSegmentIndex(traj_points, prev_point->position);
      const double prev_dist_to_slow_down =
        autoware::motion_utils::calcSignedArcLength(traj_points, 0, prev_point->position, seg_idx);
      return autoware::signal_processing::lowpassFilter(
        dist_to_slow_down, prev_dist_to_slow_down,
        slow_down_planning_param_.lpf_gain_dist_to_slow_down);
    }
    return dist_to_slow_down;
  };
  const double filtered_dist_to_slow_down_start =
    apply_lowpass_filter(dist_to_slow_down_start, prev_output->start_point);
  const double filtered_dist_to_slow_down_end =
    apply_lowpass_filter(dist_to_slow_down_end, prev_output->end_point);

  // NERO_OSD_PERSON=<lead_mps>,<wait_gap_m>,<wait_vlon_mps>[,<entry_n>[,<wait_range_m>]] (nero_osd.hpp; sidegap 2026-11-24,
  // PEDPASS-1122), for a PEDESTRIAN / BICYCLE:
  //   beside / first seen near (deceleration_dist < 0): the stock keeps the last target, or max(ego speed, table) on first
  //     sight = no limit at all for a person first seen < 3 m ahead (22 Nov 14:38:23: 1.91 m/s at 0.27 m). Here: never
  //     above the robot's own speed (or the last target), at most lead_mps below it (the smoother brakes at its own
  //     comfort limit, no step the robot cannot follow), down to the table speed; a table above the robot's speed is
  //     allowed (pull-off beside a standing person at the table's walking pace, never stuck).
  //   wait (wait_gap_m > 0): a PEDESTRIAN (or a BICYCLE slower than 2.5 m/s) the stock calls moving, walking TOWARD the robot (speed along the trajectory
  //     <= -wait_vlon_mps), whose box is within wait_gap_m of the band and whose near edge is within wait_range_m of the
  //     bumper (or beside) gets target 0 the same way: the robot waits for him instead of driving into the corridor beside
  //     him (23 Nov 14:19:35.7: pulled off with him 2.9 m ahead, passed at 0.32 m). Unset = stock.
  const auto & npp = nero_person_param();
  const auto lbl = obstacle.classification.label;
  const bool is_person =
    lbl == ObjectClassification::PEDESTRIAN || lbl == ObjectClassification::BICYCLE;
  const double v_ego = planner_data->current_odometry.twist.twist.linear.x;
  const double d_front_bumper = dist_to_front_collision - dist_to_ego - abs_ego_offset;
  // (a BICYCLE too when it rides slower than 2.5 m/s: a pushed / slow bike in the corridor; a fast oncoming rider passes)
  const bool nero_wait_cls =
    lbl == ObjectClassification::PEDESTRIAN ||
    (lbl == ObjectClassification::BICYCLE && std::hypot(obstacle.velocity, obstacle.lat_velocity) <= 2.5);
  const bool nero_wait = npp.on && nero_wait_cls && npp.wait_gap > 0.0 &&
                         is_obstacle_moving && obstacle.velocity <= -npp.wait_vlon &&
                         std::abs(obstacle.dist_to_traj_poly) < npp.wait_gap &&
                         d_front_bumper <= npp.wait_range;
  if (nero_wait) {
    slow_down_vel = 0.0;
  }

  // THE SPEED BELONGS TO THE PLACE THAT GOES OUT WITH IT (planner-13, 31 Dec 2026). That place is the smoothed one, and it moves: the
  // outline of a wall grows by 7 m towards us from one list to the next. A speed that was gentle for 7 m ahead and is then asked for from
  // beside us is a stop for the smoother (1231-225245: 1.0 m/s at 2.4 m/s; 1231-201920: 1.0 m/s, reckoned for 8 m ahead, asked for from
  // 0.6 m behind us at 3.6 m/s). So the braking distance is the one to the place that goes out, and a speed kept from the last cycle is
  // moved along its own gentle braking curve by the metres which that place has lost or won since. A place behind us has no metres.
  const double braking_dist = filtered_dist_to_slow_down_start - dist_to_ego;
  const double prev_braking_dist = [&]() {
    if (!prev_output || !prev_output->start_point) return 0.0;
    const auto & p = prev_output->start_point->position;
    const size_t seg_idx = autoware::motion_utils::findNearestSegmentIndex(traj_points, p);
    return std::max(0.0, autoware::motion_utils::calcSignedArcLength(traj_points, 0, p, seg_idx) - dist_to_ego);
  }();
  const auto moved_with_the_place = [&](const double vel) {
    const double lost = prev_braking_dist > 0.0 ? prev_braking_dist - std::max(0.0, braking_dist) : 0.0;
    return std::sqrt(std::max(0.0, vel * vel + 2.0 * std::abs(slow_down_planning_param_.slow_down_min_acc) * lost));
  };
  // what was asked for last, at the place of now; it need not rise above the robot's own speed
  const double kept_target_vel =
    prev_output ? std::max(prev_output->target_vel, std::min(v_ego, moved_with_the_place(prev_output->target_vel))) : v_ego;

  // NERO_OSD_CLOSE_LEAD=<lead_mps>: see below
  static const double nero_close_lead = [] {
    const char * e = std::getenv("NERO_OSD_CLOSE_LEAD");
    double l = 0.0;
    return (e && std::sscanf(e, "%lf", &l) == 1 && l > 0.0) ? l : 0.0;
  }();

  // calculate velocity considering constraints
  const double feasible_slow_down_vel = [&]() {
    if (braking_dist < 0) {
      if (npp.on && is_person) {
        // beside / too close to plan a slow-down: never above the robot's speed, at most lead below it, down to the table
        const double cap = std::min(kept_target_vel, v_ego);
        if (slow_down_vel >= cap) {
          return slow_down_vel;
        }
        return std::min(cap, std::max(slow_down_vel, v_ego - npp.lead));
      }
      // NERO_OSD_CLOSE_LEAD=<lead_mps> (sidegap 2026-11-24, LATEAVOID-1123), every other type: the stock keeps the FIRST
      // target for as long as the slow-down start lies behind the robot (prepare distance = table speed x 1.5 s: 6.3 m at
      // 4.17 m/s), so a box that comes closer later is ignored (23 Nov 21:41: truck 38ac entered at 0.80 m -> 4.17 m/s,
      // its nose came to 0.21 m 1 m before the robot, table 1.50, kept 4.17). Here, when the table falls below the kept
      // target and the robot's speed, the target follows it down, at most lead_mps below the robot's speed (the smoother
      // brakes at its own comfort limit); a table above the kept target lets it rise again (low-passed). Unset = stock.
      if (nero_close_lead > 0.0 && !is_person) {
        const double kept = prev_output ? kept_target_vel : std::max(v_ego, slow_down_vel);
        const double cap = std::min(kept, v_ego);
        if (slow_down_vel < cap) {
          return std::min(kept, std::max(slow_down_vel, v_ego - nero_close_lead));
        }
        // ... and back up once the box is farther again (the stock keeps the lowest target for the whole object: one
        // close cycle at a long truck's rear corner, 0.41 m -> 1.0 m/s, held along all 8.7 m of it, 22 Nov #15 scene);
        // the rise goes through the stock 0.9 low-pass in the caller
        if (slow_down_vel > kept) {
          return slow_down_vel;
        }
      }
      if (prev_output) {
        return kept_target_vel;
      }
      return std::max(planner_data->current_odometry.twist.twist.linear.x, slow_down_vel);
    }
    if (planner_data->current_odometry.twist.twist.linear.x < slow_down_vel) {
      return slow_down_vel;
    }

    const double one_shot_feasible_slow_down_vel = [&]() {
      if (planner_data->current_acceleration.accel.accel.linear.x < common_param_.min_accel) {
        const double squared_vel =
          std::pow(planner_data->current_odometry.twist.twist.linear.x, 2) +
          2 * braking_dist * common_param_.min_accel;
        if (squared_vel < 0) {
          return slow_down_vel;
        }
        return std::max(std::sqrt(squared_vel), slow_down_vel);
      }
      // TODO(murooka) Calculate more precisely. Final acceleration should be zero.
      const double min_feasible_slow_down_vel = calc_deceleration_velocity_from_distance_to_target(
        slow_down_planning_param_.slow_down_min_jerk, slow_down_planning_param_.slow_down_min_acc,
        planner_data->current_acceleration.accel.accel.linear.x,
        planner_data->current_odometry.twist.twist.linear.x, braking_dist);
      return min_feasible_slow_down_vel;
    }();
    // who is beside us already while the smoothed place is still ahead: not less slowing than beside us
    const double lead = is_person ? (npp.on ? npp.lead : 0.0) : nero_close_lead;
    const double reachable_vel = deceleration_dist < 0 && lead > 0.0
                                   ? std::min(one_shot_feasible_slow_down_vel, v_ego - lead)
                                   : one_shot_feasible_slow_down_vel;
    if (prev_output) {
      // NOTE: If longitudinal controllability is not good, one_shot_slow_down_vel may be getting
      // larger since we use actual ego's velocity and acceleration for its calculation.
      //       Suppress one_shot_slow_down_vel getting larger here.
      const double feasible_slow_down_vel =
        std::min(reachable_vel, moved_with_the_place(prev_output->feasible_target_vel));
      return std::max(slow_down_vel, feasible_slow_down_vel);
    }
    return std::max(slow_down_vel, reachable_vel);
  }();

  if (nero_osd_param().debug) {
    // sidegap: one line per slow-down obstacle per cycle (NERO_OSD_DEBUG=1, logging only)
    const double side =
      traj_points.size() < 2 ? 0.0
                             : autoware::motion_utils::calcLateralOffset(traj_points, obstacle.pose.position);
    RCLCPP_INFO(
      rclcpp::get_logger("obstacle_slow_down"),
      "[NERO_OSD_SD] %s cls %d %s vlon %.2f vlat %.2f lat %.2f side %.2f d_front %.2f d_back %.2f dec %.2f table %.2f "
      "feasible %.2f prev %.2f v_ego %.2f%s",
      obstacle.uuid.substr(0, 4).c_str(), static_cast<int>(obstacle.classification.label),
      is_obstacle_moving ? "moving" : "static", obstacle.velocity, obstacle.lat_velocity,
      obstacle.dist_to_traj_poly, side, dist_to_front_collision - dist_to_ego - abs_ego_offset,
      dist_to_back_collision - dist_to_ego, deceleration_dist, slow_down_vel, feasible_slow_down_vel,
      prev_output ? prev_output->target_vel : -1.0, v_ego, nero_wait ? " WAIT" : "");
  }
  return std::make_tuple(
    filtered_dist_to_slow_down_start, filtered_dist_to_slow_down_end, feasible_slow_down_vel, kept_target_vel);
}

double ObstacleSlowDownModule::calculate_slow_down_velocity(
  const SlowDownObstacle & obstacle, const std::optional<SlowDownOutput> & prev_output,
  const bool is_obstacle_moving) const
{
  const double stable_dist_from_obj_poly_to_traj_poly = [&]() {
    if (prev_output) {
      return autoware::signal_processing::lowpassFilter(
        obstacle.dist_to_traj_poly, prev_output->dist_from_obj_poly_to_traj_poly,
        slow_down_planning_param_.lpf_gain_lat_dist);
    }
    return obstacle.dist_to_traj_poly;
  }();

  const auto speed_of_row = [&](const bool moving) {
    const auto p = slow_down_planning_param_.get_object_param_by_label(obstacle.classification, moving);
    const double ratio = std::clamp(
      (std::abs(stable_dist_from_obj_poly_to_traj_poly) - p.min_lat_margin) /
        (p.max_lat_margin - p.min_lat_margin),
      0.0, 1.0);
    return p.min_ego_velocity + ratio * (p.max_ego_velocity - p.min_ego_velocity);
  };
  const double slow_down_vel = speed_of_row(is_obstacle_moving);

  return has_stood(obstacle.uuid) ? std::min(slow_down_vel, speed_of_row(false)) : slow_down_vel;
}

std::vector<Polygon2d> ObstacleSlowDownModule::get_decimated_traj_polys(
  const std::vector<TrajectoryPoint> & traj_points, const geometry_msgs::msg::Pose & current_pose,
  const autoware::vehicle_info_utils::VehicleInfo & vehicle_info,
  const double ego_nearest_dist_threshold, const double ego_nearest_yaw_threshold,
  const TrajectoryPolygonCollisionCheck & trajectory_polygon_collision_check) const
{
  if (!decimated_traj_polys_) {
    const auto & p = trajectory_polygon_collision_check;
    const auto decimated_traj_points = utils::decimate_trajectory_points_from_ego(
      traj_points, current_pose, ego_nearest_dist_threshold, ego_nearest_yaw_threshold,
      p.decimate_trajectory_step_length, p.goal_extended_trajectory_length);
    decimated_traj_polys_ = polygon_utils::create_one_step_polygons(
      decimated_traj_points, vehicle_info, current_pose, 0.0, p.enable_to_consider_current_pose,
      p.time_to_convergence, p.decimate_trajectory_step_length);
  }
  return *decimated_traj_polys_;
}

}  // namespace autoware::motion_velocity_planner

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  autoware::motion_velocity_planner::ObstacleSlowDownModule,
  autoware::motion_velocity_planner::PluginModuleInterface)
