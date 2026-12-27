// Copyright 2026 Nero (Ahmed Alqurashi)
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

#include "autoware/near_weak_return_filter/near_weak_return_filter.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_vehicle_msgs/msg/hazard_lights_command.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace autoware::near_weak_return_filter
{
using sensor_msgs::msg::PointCloud2;

// [nero 2026-10-28 AEBD] Loaded into the front E1R's container only when NERO_E1R_NEAR_WEAK is set (sensor kit
// launch); without it the E1R path is exactly the car's. A cloud without x / y / z / intensity / distance is passed
// through unchanged; a cloud with nothing to drop is republished byte for byte.
class NearWeakReturnFilterComponent : public rclcpp::Node
{
public:
  explicit NearWeakReturnFilterComponent(const rclcpp::NodeOptions & options)
  : Node("near_weak_return_filter", options)
  {
    params_.max_distance = declare_parameter<double>("max_distance");
    params_.max_intensity = static_cast<int>(declare_parameter<int64_t>("max_intensity"));
    params_.neighbor_radius_ratio = declare_parameter<double>("neighbor_radius_ratio");
    params_.max_neighbors = static_cast<int>(declare_parameter<int64_t>("max_neighbors"));
    const bool publish_removed = declare_parameter<bool>("publish_removed", false);
    // [nero 2026-11-05 AEBD2] the dust stage: off unless dust.enabled (NERO_E1R_NEAR_DUST); off = the component as before
    DustParams dp;
    dp.enabled = declare_parameter<bool>("dust.enabled", false);
    dp.max_distance = declare_parameter<double>("dust.max_distance", dp.max_distance);
    dp.max_intensity = static_cast<int>(declare_parameter<int64_t>("dust.max_intensity", dp.max_intensity));
    dp.min_z = declare_parameter<double>("dust.min_z", dp.min_z);
    dp.max_z = declare_parameter<double>("dust.max_z", dp.max_z);
    dp.min_x = declare_parameter<double>("dust.min_x", dp.min_x);
    dp.max_abs_y = declare_parameter<double>("dust.max_abs_y", dp.max_abs_y);
    dp.angle_radius = declare_parameter<double>("dust.angle_radius", dp.angle_radius);
    dp.range_tol_abs = declare_parameter<double>("dust.range_tol_abs", dp.range_tol_abs);
    dp.range_tol_rel = declare_parameter<double>("dust.range_tol_rel", dp.range_tol_rel);
    dp.surface_core = static_cast<int>(declare_parameter<int64_t>("dust.surface_core", dp.surface_core));
    dp.surface_min = static_cast<int>(declare_parameter<int64_t>("dust.surface_min", dp.surface_min));
    dp.line_core = static_cast<int>(declare_parameter<int64_t>("dust.line_core", dp.line_core));
    dp.line_min = static_cast<int>(declare_parameter<int64_t>("dust.line_min", dp.line_min));
    dp.line_extent = declare_parameter<double>("dust.line_extent", dp.line_extent);
    dp.segment_range = declare_parameter<double>("dust.segment_range", dp.segment_range);
    dp.segment_margin = declare_parameter<double>("dust.segment_margin", dp.segment_margin);
    dp.local_radius = declare_parameter<double>("dust.local_radius", dp.local_radius);
    dp.local_share = declare_parameter<double>("dust.local_share", dp.local_share);
    dp.planar_max = declare_parameter<double>("dust.planar_max", dp.planar_max);
    dp.planar_min_points = static_cast<int>(declare_parameter<int64_t>("dust.planar_min_points", dp.planar_min_points));
    dp.planar_subsets = declare_parameter<bool>("dust.planar_subsets", dp.planar_subsets);
    dp.frame_min = static_cast<int>(declare_parameter<int64_t>("dust.frame_min", dp.frame_min));
    dp.hold_sec = declare_parameter<double>("dust.hold_sec", dp.hold_sec);
    dp.gate_max_intensity = static_cast<int>(declare_parameter<int64_t>("dust.gate_max_intensity", dp.gate_max_intensity));
    dp.gate_weak_share = declare_parameter<double>("dust.gate_weak_share", dp.gate_weak_share);
    dp.hold_min = static_cast<int>(declare_parameter<int64_t>("dust.hold_min", dp.hold_min));
    // [nero 2026-11-06 aebdust_1106] the gate's own volume, and follower mode (a side lidar gated by the front E1R)
    dp.gate_max_abs_y = declare_parameter<double>("dust.gate_max_abs_y", dp.gate_max_abs_y);
    dp.follow = declare_parameter<bool>("dust.follow", dp.follow);
    dp.follow_sec = declare_parameter<double>("dust.follow_sec", dp.follow_sec);
    if (dp.enabled) dust_ = std::make_unique<DustStage>(dp);
    if (dust_ && dp.follow) {
      // the leading stage's open frames (the front E1R's ~/dust_gate, remapped by the launch)
      gate_sub_ = create_subscription<std_msgs::msg::Header>(
        "dust_gate_in", rclcpp::QoS(10),
        [this](std_msgs::msg::Header::ConstSharedPtr h) { dust_->external_gate_open(rclcpp::Time(h->stamp).seconds()); });
    } else if (dust_) {
      // every frame this stage's gate is open: the cloud's header (stamp), for the side lidars' followers
      gate_pub_ = create_publisher<std_msgs::msg::Header>("~/dust_gate", rclcpp::QoS(10));
    }

    // [nero 2026-12-03 UNKOUTLINE-1203, unkshape] the bloom stage: off unless bloom.enabled (NERO_E1R_BLOOM); off = the
    // component as before
    BloomParams bp;
    bp.enabled = declare_parameter<bool>("bloom.enabled", false);
    bp.min_distance = declare_parameter<double>("bloom.min_distance", bp.min_distance);
    bp.max_distance = declare_parameter<double>("bloom.max_distance", bp.max_distance);
    bp.core_min_intensity = static_cast<int>(declare_parameter<int64_t>("bloom.core_min_intensity", bp.core_min_intensity));
    bp.max_intensity = static_cast<int>(declare_parameter<int64_t>("bloom.max_intensity", bp.max_intensity));
    bp.max_ratio = declare_parameter<double>("bloom.max_ratio", bp.max_ratio);
    bp.azimuth_reach = declare_parameter<double>("bloom.azimuth_reach", bp.azimuth_reach);
    bp.elevation_reach = declare_parameter<double>("bloom.elevation_reach", bp.elevation_reach);
    bp.range_tol_abs = declare_parameter<double>("bloom.range_tol_abs", bp.range_tol_abs);
    bp.range_tol_rel = declare_parameter<double>("bloom.range_tol_rel", bp.range_tol_rel);
    bp.column_half_width = declare_parameter<double>("bloom.column_half_width", bp.column_half_width);
    bp.column_min_z = declare_parameter<double>("bloom.column_min_z", bp.column_min_z);
    bp.column_max_z = declare_parameter<double>("bloom.column_max_z", bp.column_max_z);
    bp.column_max = static_cast<int>(declare_parameter<int64_t>("bloom.column_max", bp.column_max));
    if (bp.enabled) bloom_ = std::make_unique<BloomParams>(bp);

    // [nero 2026-12-17 HANDLEDOTS] off unless handle.enabled (NERO_AIRY_HANDLE_MASK, the right Airy); off = as before
    HandleParams hp;
    hp.enabled = declare_parameter<bool>("handle.enabled", false);
    hp.lidar_x = declare_parameter<double>("handle.lidar_x", hp.lidar_x);
    hp.lidar_y = declare_parameter<double>("handle.lidar_y", hp.lidar_y);
    hp.lidar_z = declare_parameter<double>("handle.lidar_z", hp.lidar_z);
    hp.plane_x = declare_parameter<double>("handle.plane_x", hp.plane_x);
    hp.min_y = declare_parameter<double>("handle.min_y", hp.min_y);
    hp.max_y = declare_parameter<double>("handle.max_y", hp.max_y);
    hp.min_z = declare_parameter<double>("handle.min_z", hp.min_z);
    hp.max_z = declare_parameter<double>("handle.max_z", hp.max_z);
    hp.max_x = declare_parameter<double>("handle.max_x", hp.max_x);
    hp.min_height = declare_parameter<double>("handle.min_height", hp.min_height);
    hp.max_intensity = declare_parameter<double>("handle.max_intensity", hp.max_intensity);
    hp.max_returns = static_cast<int>(declare_parameter<int64_t>("handle.max_returns", hp.max_returns));
    hp.neighbor_radius = declare_parameter<double>("handle.neighbor_radius", hp.neighbor_radius);
    hp.neighbor_angle = declare_parameter<double>("handle.neighbor_angle", hp.neighbor_angle);
    hp.shadow_y = declare_parameter<double>("handle.shadow_y", hp.shadow_y);
    hp.shadow_z = declare_parameter<double>("handle.shadow_z", hp.shadow_z);
    if (hp.enabled) handle_ = std::make_unique<HandleParams>(hp);
    // [nero izpark-17 2026-12-21 HANDLEPARK] off unless handle.parking_only (NERO_AIRY_HANDLE_PARK_ONLY): false = the handle
    // stage on every frame (izpark-16)
    HandleGateParams gp;
    gp.parking_only = declare_parameter<bool>("handle.parking_only", false);
    gp.fresh_sec = declare_parameter<double>("handle.gate_fresh_sec", gp.fresh_sec);
    gp.hold_sec = declare_parameter<double>("handle.gate_hold_sec", gp.hold_sec);
    gp.goal_radius = declare_parameter<double>("handle.gate_goal_radius", gp.goal_radius);
    gp.approach_max_speed = declare_parameter<double>("handle.gate_approach_max_speed", gp.approach_max_speed);
    const auto scenario_topic =
      declare_parameter<std::string>("handle.gate_scenario_topic", "/planning/scenario_planning/scenario");
    const auto hazard_topic = declare_parameter<std::string>("handle.gate_hazard_topic", "/planning/hazard_lights_cmd");
    const auto odometry_topic = declare_parameter<std::string>("handle.gate_odometry_topic", "/localization/kinematic_state");
    const auto route_topic = declare_parameter<std::string>("handle.gate_route_topic", "/planning/mission_planning/route");
    if (handle_ && gp.parking_only) {
      handle_gate_ = std::make_unique<HandleGate>(gp);
      gate_scenario_sub_ = create_subscription<autoware_internal_planning_msgs::msg::Scenario>(
        scenario_topic, rclcpp::QoS{1}, [this](autoware_internal_planning_msgs::msg::Scenario::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(gate_mutex_);
          gate_in_.scenario_t = steady_now();
          gate_in_.scenario = m->current_scenario;
        });
      gate_hazard_sub_ = create_subscription<autoware_vehicle_msgs::msg::HazardLightsCommand>(
        hazard_topic, rclcpp::QoS{1}, [this](autoware_vehicle_msgs::msg::HazardLightsCommand::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(gate_mutex_);
          gate_in_.hazard_t = steady_now();
          gate_in_.hazard_on = m->command == autoware_vehicle_msgs::msg::HazardLightsCommand::ENABLE;
        });
      gate_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odometry_topic, rclcpp::QoS{1}, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(gate_mutex_);
          gate_in_.odom_t = steady_now();
          gate_in_.x = m->pose.pose.position.x;
          gate_in_.y = m->pose.pose.position.y;
          gate_in_.speed = m->twist.twist.linear.x;
        });
      // The lidar container loads this node with intra-process comms, which rclcpp allows for volatile topics only: a
      // transient_local subscription there throws in the constructor (car start 2026-12-22 11:20, right Airy without a cloud).
      rclcpp::SubscriptionOptions route_options;
      route_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      gate_route_sub_ = create_subscription<autoware_planning_msgs::msg::LaneletRoute>(
        route_topic, rclcpp::QoS{1}.transient_local(),
        [this](autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(gate_mutex_);
          gate_in_.has_route = true;
          gate_in_.goal_x = m->goal_pose.position.x;
          gate_in_.goal_y = m->goal_pose.position.y;
        }, route_options);
    }
    // the robot's own rear right edge, seen by the same Airy: only under the parking gate, everywhere else its beam may show something real
    if (declare_parameter<bool>("handle.rear_edge", false)) {
      if (handle_gate_) {
        rear_edge_ = std::make_unique<RearEdgeParams>();
      } else {
        RCLCPP_WARN(get_logger(), "handle.rear_edge needs handle.enabled and handle.parking_only: the rear edge's dots stay in the cloud");
      }
    }

    pub_ = create_publisher<PointCloud2>("output", rclcpp::SensorDataQoS().keep_last(5));
    if (publish_removed) {
      pub_removed_ =
        create_publisher<PointCloud2>("~/debug/removed/pointcloud", rclcpp::SensorDataQoS().keep_last(5));
    }
    if (publish_removed && bloom_) {
      pub_bloom_ = create_publisher<PointCloud2>("~/debug/bloom/pointcloud", rclcpp::SensorDataQoS().keep_last(5));
    }
    sub_ = create_subscription<PointCloud2>(
      "input", rclcpp::SensorDataQoS().keep_last(5),
      [this](PointCloud2::ConstSharedPtr msg) { on_cloud(msg); });
    RCLCPP_INFO(
      get_logger(),
      "near weak return filter: drop if distance < %.2f m, intensity <= %d, <= %d neighbours within %.3f x range",
      params_.max_distance, params_.max_intensity, params_.max_neighbors, params_.neighbor_radius_ratio);
    if (dust_) {
      RCLCPP_INFO(
        get_logger(),
        "[NERO_E1R_NEAR_DUST] dust stage on: distance < %.2f m, x > %.2f, |y| <= %.2f, %.2f < z <= %.2f, intensity <= %d, off surfaces (core %d, >= %d) and "
        "lines (core %d, >= %d or >= %.2f m), dust share >= %.2f in 3x3x3 voxels of %.2f m (not a plane: < %.3f), burst >= %d at intensity <= %d and >= %.2f of them (hold %.1f s while >= %d)",
        dp.max_distance, dp.min_x, dp.max_abs_y, dp.min_z, dp.max_z, dp.max_intensity, dp.surface_core, dp.surface_min, dp.line_core, dp.line_min, dp.line_extent,
        dp.local_share, dp.local_radius, dp.planar_max, dp.frame_min, dp.gate_max_intensity, dp.gate_weak_share, dp.hold_sec, dp.hold_min);
      if (dp.follow) {
        RCLCPP_INFO(
          get_logger(), "[NERO_AIRY_NEAR_DUST] follower: acts only within %.2f s of an open frame of the front E1R's dust gate (no gate of its own)",
          dp.follow_sec);
      } else {
        RCLCPP_INFO(get_logger(), "[NERO_E1R_NEAR_DUST] the frame gate counts returns with |y| <= %.2f; open frames published on ~/dust_gate",
          dp.gate_max_abs_y < 0.0 ? dp.max_abs_y : std::min(dp.gate_max_abs_y, dp.max_abs_y));
      }
    }
    if (handle_) {
      RCLCPP_INFO(
        get_logger(),
        "[NERO_AIRY_HANDLE_MASK] on: groups of <= %d weak returns (intensity <= %.0f, z >= %.2f m) standing alone (%.2f m, %.3f rad) "
        "behind x %.2f on the beams through y %.3f..%.3f z %.2f..%.2f at x %.2f are the door handle's",
        hp.max_returns, hp.max_intensity, hp.min_height, hp.neighbor_radius, hp.neighbor_angle, hp.max_x, hp.min_y, hp.max_y, hp.min_z,
        hp.max_z, hp.plane_x);
    }
    if (rear_edge_) {
      RCLCPP_INFO(
        get_logger(),
        "rear edge on: a return on channel %d at azimuth %.3f..%.3f behind x %.2f, above %.2f m and with no other within %.2f m is the "
        "robot's own; only while parking into a spot",
        rear_edge_->channel, rear_edge_->min_azimuth, rear_edge_->max_azimuth, rear_edge_->max_x, rear_edge_->min_height,
        rear_edge_->neighbor_radius);
    }
    if (handle_gate_) {
      RCLCPP_INFO(
        get_logger(),
        "[NERO_AIRY_HANDLE_PARK_ONLY] on: the handle stage acts only while parking into a spot (Parking, or LaneDriving at "
        "<= %.2f m/s; parking hazard lights on; goal within %.1f m; %s, %s, %s, %s each received within %.1f s; hold %.1f s); "
        "otherwise the cloud passes as without it",
        gp.approach_max_speed, gp.goal_radius, scenario_topic.c_str(), hazard_topic.c_str(), odometry_topic.c_str(),
        route_topic.c_str(), gp.fresh_sec, gp.hold_sec);
    } else if (gp.parking_only) {
      RCLCPP_WARN(get_logger(), "[NERO_AIRY_HANDLE_PARK_ONLY] set without the handle stage (handle.enabled false): nothing to gate");
    }
    if (bloom_) {
      RCLCPP_INFO(
        get_logger(),
        "[NERO_E1R_BLOOM] bloom stage on: drop returns at %.1f-%.1f m, intensity <= %d and <= %.2f x a core (intensity >= %d) within %.3f rad "
        "azimuth / %.3f rad elevation at its range (+-%.2f m + %.3f x range), unless their column (+-%.3f rad) holds > %d returns at that range "
        "outside the core's rows between z %.2f and %.2f m",
        bloom_->min_distance, bloom_->max_distance, bloom_->max_intensity, bloom_->max_ratio, bloom_->core_min_intensity,
        bloom_->azimuth_reach, bloom_->elevation_reach, bloom_->range_tol_abs, bloom_->range_tol_rel, bloom_->column_half_width,
        bloom_->column_max, bloom_->column_min_z, bloom_->column_max_z);
    }
  }

private:
  // [nero 2026-12-17 HANDLEDOTS] every output goes through here: without the handle stage exactly as before
  void emit(const PointCloud2 & cloud)
  {
    if (auto kept = without_own_returns(cloud)) {
      finish(std::move(kept));
    } else {
      finish(cloud);
    }
  }
  void emit(std::unique_ptr<PointCloud2> cloud)
  {
    if (auto kept = without_own_returns(*cloud)) cloud = std::move(kept);
    finish(std::move(cloud));
  }
  // the cloud without the handle's and the rear edge's dots; nullptr = nothing to drop
  std::unique_ptr<PointCloud2> without_own_returns(const PointCloud2 & cloud)
  {
    if (!handle_) return nullptr;
    // [nero izpark-17 HANDLEPARK] closed = exactly as without the stage (nothing read, nothing counted)
    if (handle_gate_ && !handle_gate_->open()) return nullptr;
    if (cloud.header.frame_id != "base_link") {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "[NERO_AIRY_HANDLE_MASK] the cloud is in '%s', not base_link: passed through",
        cloud.header.frame_id.c_str());
      return nullptr;
    }
    HandleStats st;
    auto dots = find_handle_dots(cloud, *handle_, st);
    ++handle_frames_;
    if (dots) ++handle_dot_frames_;
    if (st.candidates > st.dots) ++handle_object_frames_;
    handle_dropped_ += st.dots;
    if (rear_edge_) {
      HandleStats edge;
      const auto edge_dots = find_rear_edge_dots(cloud, *rear_edge_, edge);
      rear_edge_dropped_ += edge.dots;
      if (!dots) {
        dots = edge_dots;
      } else if (edge_dots) {
        std::transform(dots->begin(), dots->end(), edge_dots->begin(), dots->begin(), std::logical_or<bool>());
      }
    }
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 10000,
      "[NERO_AIRY_HANDLE_MASK] dropped %zu handle dots in %zu of %zu frames; a real object on the handle's beams (all kept) in %zu; "
      "dropped %zu dots of the robot's rear edge",
      handle_dropped_, handle_dot_frames_, handle_frames_, handle_object_frames_, rear_edge_dropped_);
    if (!dots) return nullptr;
    if (pub_removed_) pub_removed_->publish(remove_points(cloud, *dots, true));
    return std::make_unique<PointCloud2>(remove_points(cloud, *dots));
  }

  // [nero 2026-12-03 unkshape] without the bloom stage exactly the publish as before
  void finish(const PointCloud2 & cloud)
  {
    if (!bloom_) {
      pub_->publish(cloud);
      return;
    }
    emit_bloom(cloud);
  }
  void finish(std::unique_ptr<PointCloud2> cloud)
  {
    if (!bloom_) {
      pub_->publish(std::move(cloud));
      return;
    }
    emit_bloom(*cloud);
  }
  void emit_bloom(const PointCloud2 & cloud)
  {
    BloomStats st;
    const auto b0 = std::chrono::steady_clock::now();
    const auto bloom = find_bloom(cloud, *bloom_, st);
    const double bms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - b0).count();
    bloom_ms_sum_ += bms;
    bloom_ms_max_ = std::max(bloom_ms_max_, bms);
    ++bloom_calls_;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 10000, "[NERO_E1R_BLOOM] stage time: %zu frames, mean %.3f ms, max %.3f ms", bloom_calls_,
      bloom_ms_sum_ / static_cast<double>(bloom_calls_), bloom_ms_max_);
    const size_t n_bloom = bloom ? static_cast<size_t>(std::count(bloom->begin(), bloom->end(), true)) : 0;
    if (n_bloom == 0) {
      pub_->publish(cloud);
      return;
    }
    pub_->publish(remove_points(cloud, *bloom));
    if (pub_bloom_) pub_bloom_->publish(remove_points(cloud, *bloom, true));
    bloom_dropped_ += n_bloom;
    ++bloom_frames_;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[NERO_E1R_BLOOM] dropped %zu bloom returns beside %zu saturated returns (%zu in %zu frames so far)", n_bloom, st.cores,
      bloom_dropped_, bloom_frames_);
  }

  // [nero izpark-17 HANDLEPARK] once per frame, before any stage: open / close the handle stage, one line at each change
  void update_handle_gate()
  {
    HandleGateInputs in;
    {
      std::lock_guard<std::mutex> lk(gate_mutex_);
      in = gate_in_;
    }
    in.now = steady_now();
    std::string change;
    handle_gate_->update(in, change);
    if (!change.empty()) {
      RCLCPP_INFO(get_logger(), "[NERO_AIRY_HANDLE_PARK_ONLY] handle stage %s", change.c_str());
    }
  }
  static double steady_now()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void on_cloud(const PointCloud2::ConstSharedPtr & msg)
  {
    if (handle_gate_) update_handle_gate();
    const auto t0 = std::chrono::steady_clock::now();
    const auto drop = find_dropped(*msg, params_);
    if (!drop) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "cloud lacks x/y/z/intensity/distance (float32 x/y/z/distance): passed through unchanged");
      emit(*msg);
      return;
    }
    const size_t n_drop = static_cast<size_t>(std::count(drop->begin(), drop->end(), true));
    if (!dust_) {
      if (n_drop == 0) {
        emit(*msg);
      } else {
        auto out = std::make_unique<PointCloud2>(remove_points(*msg, *drop));
        emit(std::move(out));
        if (pub_removed_) pub_removed_->publish(remove_points(*msg, *drop, true));
        total_dropped_ += n_drop;
        ++frames_with_drops_;
      }
    } else {
      // [nero 2026-11-05 AEBD2] the dust stage on what the weak-return stage keeps (aebdust_1106: no copy of the input
      // when the first stage drops nothing; same output)
      std::optional<PointCloud2> kept_storage;
      if (n_drop > 0) kept_storage = remove_points(*msg, *drop);
      const PointCloud2 & kept = kept_storage ? *kept_storage : *msg;
      DustStats st;
      const double stamp = rclcpp::Time(msg->header.stamp).seconds();
      const auto dust = dust_->process(kept, stamp, st);
      const size_t n_dust = dust ? static_cast<size_t>(std::count(dust->begin(), dust->end(), true)) : 0;
      if (gate_pub_ && st.gate_open) gate_pub_->publish(msg->header);
      if (n_dust == 0) {
        if (n_drop == 0) {
          emit(*msg);
        } else {
          emit(std::move(*kept_storage));
        }
      } else {
        emit(remove_points(kept, *dust));
        if (pub_removed_) pub_removed_->publish(remove_points(kept, *dust, true));
        dust_dropped_ += n_dust;
        ++dust_frames_;
      }
      if (n_drop > 0) {
        if (pub_removed_ && n_dust == 0) pub_removed_->publish(remove_points(*msg, *drop, true));
        total_dropped_ += n_drop;
        ++frames_with_drops_;
      }
      if (n_dust > 0) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "%s dust frame: dropped %zu dust returns (%zu candidates; %zu in %zu frames so far, max %.2f ms)",
          dust_->params().follow ? "[NERO_AIRY_NEAR_DUST]" : "[NERO_E1R_NEAR_DUST]", n_dust, st.candidates, dust_dropped_,
          dust_frames_, max_ms_);
      }
    }
    const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    max_ms_ = std::max(max_ms_, ms);
    if (n_drop > 0) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "dropped %zu weak isolated near returns in this frame (%zu in %zu frames so far, max %.2f ms)",
        n_drop, total_dropped_, frames_with_drops_, max_ms_);
    }
  }

  Params params_;
  std::unique_ptr<DustStage> dust_;
  std::unique_ptr<BloomParams> bloom_;
  std::unique_ptr<HandleParams> handle_;
  std::unique_ptr<RearEdgeParams> rear_edge_;  // nullptr = off
  std::unique_ptr<HandleGate> handle_gate_;  // [nero izpark-17 HANDLEPARK] nullptr = no gate (izpark-16)
  std::mutex gate_mutex_;
  HandleGateInputs gate_in_;
  rclcpp::Subscription<autoware_internal_planning_msgs::msg::Scenario>::SharedPtr gate_scenario_sub_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::HazardLightsCommand>::SharedPtr gate_hazard_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gate_odom_sub_;
  rclcpp::Subscription<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr gate_route_sub_;
  size_t handle_frames_{0};
  size_t handle_dot_frames_{0};
  size_t handle_object_frames_{0};
  size_t handle_dropped_{0};
  size_t rear_edge_dropped_{0};
  size_t bloom_dropped_{0};
  size_t bloom_frames_{0};
  size_t bloom_calls_{0};
  double bloom_ms_sum_{0.0};
  double bloom_ms_max_{0.0};
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_bloom_;
  size_t dust_dropped_{0};
  size_t dust_frames_{0};
  size_t total_dropped_{0};
  size_t frames_with_drops_{0};
  double max_ms_{0.0};
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_removed_;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr gate_pub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr gate_sub_;
};

}  // namespace autoware::near_weak_return_filter

RCLCPP_COMPONENTS_REGISTER_NODE(autoware::near_weak_return_filter::NearWeakReturnFilterComponent)
