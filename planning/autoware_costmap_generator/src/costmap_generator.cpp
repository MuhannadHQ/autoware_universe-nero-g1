// Copyright 2020-2024 Tier IV, Inc.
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

/*
 *  Copyright (c) 2018, Nagoya University
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *  * Redistributions of source code must retain the above copyright notice, private_node
 *    list of conditions and the following disclaimer.
 *
 *  * Redistributions in binary form must reproduce the above copyright notice,
 *    private_node list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 *  * Neither the name of Autoware nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    private_node software without specific prior written permission.
 *
 *  private_node SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *  DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 *  FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 *  SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 *  OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF private_node SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ********************/

#include "autoware/costmap_generator/costmap_generator.hpp"

#include "autoware/costmap_generator/utils/false_echoes.hpp"
#include "autoware/costmap_generator/utils/object_map_utils.hpp"
#include "autoware/pointcloud_preprocessor/crop_box_filter/own_vehicle.hpp"

#include <autoware/freespace_planner/ends_with_pull_in.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_lanelet2_extension/visualization/visualization.hpp>
#include <pcl_ros/transforms.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <lanelet2_core/Forward.h>
#include <lanelet2_core/geometry/Polygon.h>
#include <tf2/time.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{

// Copied from scenario selector
geometry_msgs::msg::PoseStamped::ConstSharedPtr getCurrentPose(
  const tf2_ros::Buffer & tf_buffer, const rclcpp::Logger & logger,
  const rclcpp::Clock::SharedPtr clock)
{
  geometry_msgs::msg::TransformStamped tf_current_pose;

  try {
    tf_current_pose = tf_buffer.lookupTransform("map", "base_link", tf2::TimePointZero);
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR_THROTTLE(logger, *clock, 5000, "%s", ex.what());
    return nullptr;
  }

  geometry_msgs::msg::PoseStamped::SharedPtr p(new geometry_msgs::msg::PoseStamped());
  p->header = tf_current_pose.header;
  p->pose.orientation = tf_current_pose.transform.rotation;
  p->pose.position.x = tf_current_pose.transform.translation.x;
  p->pose.position.y = tf_current_pose.transform.translation.y;
  p->pose.position.z = tf_current_pose.transform.translation.z;

  return geometry_msgs::msg::PoseStamped::ConstSharedPtr(p);
}

// copied from scenario selector
std::shared_ptr<lanelet::ConstPolygon3d> findNearestParkinglot(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const lanelet::BasicPoint2d & current_position)
{
  auto linked_parking_lot = std::make_shared<lanelet::ConstPolygon3d>();
  const auto result = lanelet::utils::query::getLinkedParkingLot(
    current_position, lanelet_map_ptr, linked_parking_lot.get());

  if (result) {
    return linked_parking_lot;
  }
  return {};
}

// copied from scenario selector
bool isInParkingLot(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const geometry_msgs::msg::Pose & current_pose)
{
  const auto & p = current_pose.position;
  const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

  const auto nearest_parking_lot =
    findNearestParkinglot(lanelet_map_ptr, search_point.basicPoint2d());

  if (!nearest_parking_lot) {
    return false;
  }

  return lanelet::geometry::within(search_point, nearest_parking_lot->basicPolygon());
}

// The lidar steps mark the points that are the vehicle's own parts. This map is for the parking
// moves: the vehicle stands among them when they start and end, and it is no obstacle to itself,
// nor a step in the ground. No point of a cloud without return types is marked.
class OwnVehicle
{
public:
  explicit OwnVehicle(const sensor_msgs::msg::PointCloud2 & cloud) : cloud_(cloud)
  {
    const auto is_return_type = [](const auto & field) {
      return field.name == "return_type" && field.datatype == sensor_msgs::msg::PointField::UINT8;
    };
    const auto it = std::find_if(cloud.fields.begin(), cloud.fields.end(), is_return_type);
    if (it != cloud.fields.end()) return_type_ = it->offset;
  }

  [[nodiscard]] bool has(const size_t point) const
  {
    return return_type_ && cloud_.data[point * cloud_.point_step + *return_type_] ==
                             autoware::pointcloud_preprocessor::own_vehicle_return_type;
  }

private:
  const sensor_msgs::msg::PointCloud2 & cloud_;
  std::optional<size_t> return_type_;  // [byte] in a point; none: the cloud has no such field
};

// How strong each return is, when the cloud says so the way the lidar drivers write it
class Intensity
{
public:
  explicit Intensity(const sensor_msgs::msg::PointCloud2 & cloud) : cloud_(cloud)
  {
    const auto it = std::find_if(cloud.fields.begin(), cloud.fields.end(), [](const auto & field) {
      return field.name == "intensity" && field.datatype == sensor_msgs::msg::PointField::UINT8;
    });
    if (it != cloud.fields.end()) {
      known_ = true;
      offset_ = it->offset;
    }
  }

  [[nodiscard]] bool known() const { return known_; }
  [[nodiscard]] uint8_t of(const size_t point) const
  {
    return cloud_.data[point * cloud_.point_step + offset_];
  }

private:
  const sensor_msgs::msg::PointCloud2 & cloud_;
  bool known_{false};
  size_t offset_{0};  // [byte] in a point
};

// \param[in] false_echoes: in the frame of the cloud
void eraseWhatIsNoObstacle(
  const sensor_msgs::msg::PointCloud2 & pointcloud_msg,
  const std::vector<autoware::costmap_generator::LidarScan::Return> & false_echoes,
  pcl::PointCloud<pcl::PointXYZ> & points)
{
  // the same return, moved to the time of the cloud; no other one is as near to a false echo
  constexpr float same = 0.1F;  // [m]
  const OwnVehicle own_vehicle(pointcloud_msg);
  sensor_msgs::PointCloud2ConstIterator<float> xyz(pointcloud_msg, "x");
  size_t kept = 0;
  for (size_t i = 0; i < points.size(); ++i, ++xyz) {
    if (own_vehicle.has(i)) continue;
    const bool false_echo =
      std::any_of(false_echoes.begin(), false_echoes.end(), [&](const auto & r) {
        return std::hypot(xyz[0] - r.x, xyz[1] - r.y, xyz[2] - r.z) < same;
      });
    if (false_echo) continue;
    points[kept++] = points[i];
  }
  points.resize(kept);
}

pcl::PointCloud<pcl::PointXYZ> getTransformedPointCloud(
  const sensor_msgs::msg::PointCloud2 & pointcloud_msg,
  const std::vector<autoware::costmap_generator::LidarScan::Return> & false_echoes,
  const geometry_msgs::msg::Transform & transform)
{
  const Eigen::Matrix4f transform_matrix = tf2::transformToEigen(transform).matrix().cast<float>();

  sensor_msgs::msg::PointCloud2 transformed_msg;
  pcl_ros::transformPointCloud(transform_matrix, pointcloud_msg, transformed_msg);

  pcl::PointCloud<pcl::PointXYZ> transformed_pointcloud;
  pcl::fromROSMsg(transformed_msg, transformed_pointcloud);
  eraseWhatIsNoObstacle(pointcloud_msg, false_echoes, transformed_pointcloud);

  return transformed_pointcloud;
}

bool hasCoordinates(const sensor_msgs::msg::PointCloud2 & cloud)
{
  const auto has = [&](const char * name) {
    return std::any_of(cloud.fields.begin(), cloud.fields.end(), [&](const auto & field) {
      return field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32;
    });
  };
  return has("x") && has("y") && has("z");
}

std::vector<geometry_msgs::msg::Polygon> getTransformedPrimitives(
  const std::vector<geometry_msgs::msg::Polygon> & in_polygons,
  const geometry_msgs::msg::TransformStamped & transform)
{
  std::vector<geometry_msgs::msg::Polygon> out_polygons;
  for (const auto & polygon : in_polygons) {
    geometry_msgs::msg::Polygon transformed_polygon;
    tf2::doTransform(polygon, transformed_polygon, transform);
    out_polygons.emplace_back(transformed_polygon);
  }
  return out_polygons;
}

}  // namespace

namespace autoware::costmap_generator
{
CostmapGenerator::CostmapGenerator(const rclcpp::NodeOptions & node_options)
: Node("costmap_generator", node_options), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
{
  param_listener_ = std::make_shared<::costmap_generator_node::ParamListener>(
    this->get_node_parameters_interface());
  param_ = std::make_shared<::costmap_generator_node::Params>(param_listener_->get_params());

  // Lanelet map subscriber
  sub_lanelet_bin_map_ = this->create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
    "~/input/vector_map", rclcpp::QoS{1}.transient_local(),
    std::bind(&CostmapGenerator::onLaneletMapBin, this, std::placeholders::_1));

  sub_route_ = this->create_subscription<autoware_planning_msgs::msg::LaneletRoute>(
    "~/input/route", rclcpp::QoS{1}.transient_local(),
    [this](const autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr msg) {
      route_ = msg;
      update_pull_in_area();
    });

  // Publishers
  pub_costmap_ = this->create_publisher<grid_map_msgs::msg::GridMap>("~/output/grid_map", 1);
  pub_occupancy_grid_ =
    this->create_publisher<nav_msgs::msg::OccupancyGrid>("~/output/occupancy_grid", 1);
  pub_seen_ground_ =
    this->create_publisher<nav_msgs::msg::OccupancyGrid>("~/output/seen_ground", 1);
  pub_processing_time_ =
    create_publisher<autoware_utils::ProcessingTimeDetail>("processing_time", 1);
  time_keeper_ = std::make_shared<autoware_utils::TimeKeeper>(pub_processing_time_);
  pub_processing_time_ms_ =
    this->create_publisher<autoware_internal_debug_msgs::msg::Float64Stamped>(
      "~/debug/processing_time_ms", 1);

  // Timer
  const auto period_ns = rclcpp::Rate(param_->update_rate).period();
  timer_ =
    rclcpp::create_timer(this, get_clock(), period_ns, std::bind(&CostmapGenerator::onTimer, this));

  // Initialize
  initGridmap();
  const auto & box = param_->self_crop_box;
  measured_ground_ = std::make_unique<MeasuredGround>(
    SelfCropBox{box.at(0), box.at(1), box.at(2), box.at(3)}, param_->maximum_lidar_height_thres);
  for (const auto & topic : param_->lidar_topics) {
    // two: the timer and the lidars run at the same rate, in some cycles none has come, in the next
    // two
    sub_lidars_.push_back(
      LidarSubscriber::create_subscription(this, topic, rclcpp::SensorDataQoS().keep_last(2)));
  }
}

void CostmapGenerator::loadRoadAreasFromLaneletMap(
  const lanelet::LaneletMapPtr lanelet_map,
  std::vector<geometry_msgs::msg::Polygon> & area_polygons)
{
  // use all lanelets in map of subtype road to give way area
  lanelet::ConstLanelets all_lanelets = lanelet::utils::query::laneletLayer(lanelet_map);
  lanelet::ConstLanelets road_lanelets = lanelet::utils::query::roadLanelets(all_lanelets);

  // convert lanelets to polygons and put into area_points array
  for (const auto & ll : road_lanelets) {
    geometry_msgs::msg::Polygon poly;
    geometry_msgs::msg::Point32 pt;
    for (const auto & p : ll.polygon3d().basicPolygon()) {
      lanelet::utils::conversion::toGeomMsgPt32(p, &pt);
      poly.points.push_back(pt);
    }
    area_polygons.push_back(poly);
  }
}

void CostmapGenerator::loadParkingAreasFromLaneletMap(
  const lanelet::LaneletMapPtr lanelet_map,
  std::vector<geometry_msgs::msg::Polygon> & area_polygons)
{
  // Parking lots
  lanelet::ConstPolygons3d all_parking_lots = lanelet::utils::query::getAllParkingLots(lanelet_map);
  for (const auto & ll_poly : all_parking_lots) {
    geometry_msgs::msg::Polygon poly;
    lanelet::utils::conversion::toGeomMsgPoly(ll_poly, &poly);
    area_polygons.push_back(poly);
  }

  // Parking spaces
  lanelet::ConstLineStrings3d all_parking_spaces =
    lanelet::utils::query::getAllParkingSpaces(lanelet_map);
  for (const auto & parking_space : all_parking_spaces) {
    lanelet::ConstPolygon3d ll_poly;
    lanelet::utils::lineStringWithWidthToPolygon(parking_space, &ll_poly);
    geometry_msgs::msg::Polygon poly;
    lanelet::utils::conversion::toGeomMsgPoly(ll_poly, &poly);
    area_polygons.push_back(poly);
  }
}

void CostmapGenerator::onLaneletMapBin(
  const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg)
{
  lanelet_map_ = std::make_shared<lanelet::LaneletMap>();
  lanelet::utils::conversion::fromBinMsg(*msg, lanelet_map_);

  // from this map only: the areas of an earlier map must not stay drivable
  std::vector<geometry_msgs::msg::Polygon> polygons;
  if (param_->use_wayarea) {
    loadRoadAreasFromLaneletMap(lanelet_map_, polygons);
  }

  if (param_->use_parkinglot) {
    loadParkingAreasFromLaneletMap(lanelet_map_, polygons);
  }
  primitives_areas_ = object_map::to_bounded_areas(polygons);
  update_pull_in_area();
}

void CostmapGenerator::update_pull_in_area()
{
  pull_in_area_.reset();
  if (!route_ || !freespace_planner::ends_with_pull_in(lanelet_map_, route_->goal_pose.position)) {
    return;
  }
  auto & polygon = pull_in_area_.emplace();
  for (const auto & corner : freespace_planner::pull_in_area(route_->goal_pose)) {
    geometry_msgs::msg::Point32 point;
    point.x = static_cast<float>(corner.x());
    point.y = static_cast<float>(corner.y());
    point.z = static_cast<float>(route_->goal_pose.position.z);
    polygon.points.push_back(point);
  }
}

void CostmapGenerator::update_data()
{
  objects_ = sub_objects_.take_data();
  points_ = sub_points_.take_data();
  scenario_ = sub_scenario_.take_data();
  take_lidar_clouds();
}

void CostmapGenerator::set_current_pose()
{
  current_pose_ = getCurrentPose(tf_buffer_, this->get_logger(), this->get_clock());
}

void CostmapGenerator::onTimer()
{
  update_data();

  autoware_utils::ScopedTimeTrack scoped_time_track(__func__, *time_keeper_);
  stop_watch.tic();

  if (!param_->activate_by_scenario) set_current_pose();

  if (!isActive()) {
    moments_.clear();
    measured_ground_->forget();
    // Publish ProcessingTime
    autoware_internal_debug_msgs::msg::Float64Stamped processing_time_msg;
    processing_time_msg.stamp = get_clock()->now();
    processing_time_msg.data = stop_watch.toc();
    pub_processing_time_ms_->publish(processing_time_msg);
    return;
  }

  // Get current pose
  geometry_msgs::msg::TransformStamped tf;
  try {
    autoware_utils::ScopedTimeTrack st("lookupTransform", *time_keeper_);
    tf =
      tf_buffer_.lookupTransform(param_->costmap_frame, param_->vehicle_frame, tf2::TimePointZero);
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR(this->get_logger(), "%s", ex.what());
    moments_.clear();  // nor is it known where the vehicle was when these were measured
    return;
  }

  set_grid_center(tf);

  if ((param_->use_wayarea || param_->use_parkinglot) && lanelet_map_) {
    autoware_utils::ScopedTimeTrack st("generatePrimitivesCostmap()", *time_keeper_);
    costmap_[LayerName::primitives] = generatePrimitivesCostmap();
  }

  if (param_->use_objects && objects_) {
    autoware_utils::ScopedTimeTrack st("generateObjectsCostmap()", *time_keeper_);
    costmap_[LayerName::objects] = generateObjectsCostmap(objects_);
  }

  // the scans first: what is nothing in them is no obstacle in the points either
  {
    autoware_utils::ScopedTimeTrack st("updateMeasuredGround()", *time_keeper_);
    updateMeasuredGround();
    costmap_[LayerName::steps] = generateStepsCostmap();
  }

  if (param_->use_points && points_) {
    autoware_utils::ScopedTimeTrack st("generatePointsCostmap()", *time_keeper_);
    placePoints(points_);
    costmap_[LayerName::points] = generatePointsCostmap(tf.transform.translation.z);
  }

  {
    autoware_utils::ScopedTimeTrack st("generateCombinedCostmap()", *time_keeper_);
    costmap_[LayerName::combined] = generateCombinedCostmap();
  }

  std_msgs::msg::Header header;
  header.frame_id = param_->costmap_frame;
  header.stamp = this->now();
  publishSeenGround(header, tf.transform.translation.z);
  publishCostmap(costmap_, header, tf);
}

void CostmapGenerator::set_grid_center(const geometry_msgs::msg::TransformStamped & tf)
{
  const auto cur_pos = costmap_.getPosition();
  const grid_map::Position ref_pos(tf.transform.translation.x, tf.transform.translation.y);
  const auto disp = ref_pos - cur_pos;
  const auto resolution = costmap_.getResolution();
  const grid_map::Position offset(
    std::round(disp.x() / resolution) * resolution, std::round(disp.y() / resolution) * resolution);
  costmap_.setPosition(cur_pos + offset);
}

bool CostmapGenerator::isActive()
{
  if (!lanelet_map_) {
    return false;
  }

  if (param_->activate_by_scenario) {
    if (!scenario_) return false;
    const auto & s = scenario_->activating_scenarios;
    return std::any_of(s.begin(), s.end(), [](const auto scenario) {
      return scenario == autoware_internal_planning_msgs::msg::Scenario::PARKING;
    });
  }

  if (!current_pose_) return false;
  if (
    pull_in_area_ &&
    freespace_planner::in_pull_in_area(route_->goal_pose, current_pose_->pose.position)) {
    return true;
  }
  return isInParkingLot(lanelet_map_, current_pose_->pose);
}

void CostmapGenerator::initGridmap()
{
  costmap_.setFrameId(param_->costmap_frame);
  costmap_.setGeometry(
    grid_map::Length(param_->grid_length_x, param_->grid_length_y), param_->grid_resolution,
    grid_map::Position(param_->grid_position_x, param_->grid_position_y));

  costmap_.add(LayerName::points, param_->grid_min_value);
  costmap_.add(LayerName::objects, param_->grid_min_value);
  costmap_.add(LayerName::primitives, param_->grid_min_value);
  costmap_.add(LayerName::steps, param_->grid_min_value);
  costmap_.add(LayerName::combined, param_->grid_min_value);
}

void CostmapGenerator::placePoints(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & in_points)
{
  std::string why;
  const auto place = [this, &why](const sensor_msgs::msg::PointCloud2 & points) {
    try {
      const auto points2costmap = tf_buffer_.lookupTransform(
        param_->costmap_frame, points.header.frame_id, tf2_ros::fromMsg(points.header.stamp));
      placed_points_ =
        getTransformedPointCloud(points, falseEchoesOf(points), points2costmap.transform);
      return true;
    } catch (const tf2::TransformException & ex) {
      why = ex.what();
      return false;
    }
  };

  if (place(*in_points)) {
    points_waiting_.reset();
    return;
  }
  // the one that has waited since the last cycle has its position by now
  if (points_waiting_ && !place(*points_waiting_)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000, "no position for the obstacle points, those before them stay: %s", why.c_str());
  }
  points_waiting_ = in_points;
}

std::vector<LidarScan::Return> CostmapGenerator::falseEchoesOf(
  const sensor_msgs::msg::PointCloud2 & points) const
{
  if (points.header.frame_id != param_->vehicle_frame) return {};
  const double stamp = rclcpp::Time(points.header.stamp).seconds();
  const auto of_this_time = std::find_if(
    false_echoes_.begin(), false_echoes_.end(),
    [&](const auto & e) { return std::abs(e.stamp - stamp) < MeasuredGround::period / 2.0; });
  return of_this_time == false_echoes_.end() ? std::vector<LidarScan::Return>{}
                                             : of_this_time->returns;
}

grid_map::Matrix CostmapGenerator::generatePointsCostmap(const double vehicle_to_map_z)
{
  const auto maximum_height_thres = param_->maximum_lidar_height_thres + vehicle_to_map_z;
  const auto minimum_height_thres = param_->minimum_lidar_height_thres + vehicle_to_map_z;
  grid_map::Matrix points_costmap = points2costmap_.makeCostmapFromPoints(
    maximum_height_thres, minimum_height_thres, param_->grid_min_value, param_->grid_max_value,
    costmap_, LayerName::points, placed_points_);

  return points_costmap;
}

void CostmapGenerator::take_lidar_clouds()
{
  constexpr double same_time = MeasuredGround::period / 2.0;
  const double now = this->now().seconds();
  // nothing was measured later than now: the clock has been set back since
  last_moment_ = std::min(last_moment_, now);
  for (size_t lidar = 0; lidar < sub_lidars_.size(); ++lidar) {
    for (const auto & cloud : sub_lidars_[lidar]->take_data()) {
      const double stamp = rclcpp::Time(cloud->header.stamp).seconds();
      if (stamp < last_moment_ + same_time) continue;  // its moment is over
      auto moment = std::find_if(moments_.begin(), moments_.end(), [&](const auto & m) {
        return std::abs(m.stamp - stamp) < same_time && !m.clouds[lidar];
      });
      if (moment == moments_.end()) {
        const auto later = std::find_if(
          moments_.begin(), moments_.end(), [&](const auto & m) { return m.stamp > stamp; });
        moment = moments_.insert(later, Moment{stamp, now, {}});
        moment->clouds.resize(sub_lidars_.size());
      }
      moment->clouds[lidar] = cloud;
    }
  }
}

void CostmapGenerator::updateMeasuredGround()
{
  ground_x_ = groundCells(0);
  ground_y_ = groundCells(1);
  GroundWindow window;
  window.i0 = ground_x_.front().first;
  window.j0 = ground_y_.front().first;
  window.ni = ground_x_.back().second - window.i0;
  window.nj = ground_y_.back().second - window.j0;
  measured_ground_->move_to(window);

  const double now = this->now().seconds();
  constexpr double memory = MeasuredGround::moments * MeasuredGround::period;
  for (size_t n = 0; n < moments_.size();) {
    auto & moment = moments_[n];
    const bool complete = std::count(moment.clouds.begin(), moment.clouds.end(), nullptr) == 0;
    if (!complete && !moment.waited && n + 1 == moments_.size()) {
      moment.waited = true;
      break;
    }
    std::vector<LidarScan> scans;
    if (!placeScans(moment, scans)) {
      ++n;
      continue;
    }
    if (scans.size() == sub_lidars_.size()) {  // else the one that sees it can be missing
      autoware_utils::ScopedTimeTrack st("take_out_false_echoes()", *time_keeper_);
      false_echoes_.push_back({moment.stamp, take_out_false_echoes(scans, scans_before_)});
      if (false_echoes_.size() > MeasuredGround::moments) false_echoes_.pop_front();
    }
    {
      autoware_utils::ScopedTimeTrack st("MeasuredGround::add()", *time_keeper_);
      measured_ground_->add(scans, moment.stamp);
    }
    const auto measured_by = scans.size();
    if (measured_by == sub_lidars_.size()) {
      scans_before_.push_back(std::move(scans));
      if (scans_before_.size() >= MeasuredGround::moments) scans_before_.pop_front();
    }
    taken_in_ = now;
    ++moments_taken_;
    if (measured_by < moment.clouds.size()) {
      ++moments_incomplete_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "ground measured with %zu of %zu lidars (%zu of %zu moments so far were incomplete)",
        measured_by, moment.clouds.size(), moments_incomplete_, moments_taken_);
    }
    last_moment_ = moment.stamp;
    // those before it will never have a position: the positions come in the order of their time
    moments_.erase(moments_.begin(), moments_.begin() + n + 1);
    n = 0;
  }
  const auto too_long = [&](const auto & m) { return std::abs(now - m.came) > memory; };
  moments_.erase(std::remove_if(moments_.begin(), moments_.end(), too_long), moments_.end());
  if (std::abs(now - taken_in_) > memory) measured_ground_->silence();
}

std::optional<LidarScan::Return> CostmapGenerator::lidarPlace(const size_t lidar)
{
  if (lidar >= param_->lidar_frames.size() || lidar >= param_->lidar_heights.size()) {
    return std::nullopt;
  }
  try {
    const Eigen::Vector3f place =
      (tf2::transformToEigen(tf_buffer_.lookupTransform(
         param_->vehicle_frame, param_->lidar_frames[lidar], tf2::TimePointZero)) *
       Eigen::Vector3d(0.0, 0.0, param_->lidar_heights[lidar]))
        .cast<float>();
    return LidarScan::Return{place.x(), place.y(), place.z()};
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "where a lidar sits is not known, false echoes stay obstacles: %s", ex.what());
    return std::nullopt;
  }
}

bool CostmapGenerator::placeScans(const Moment & moment, std::vector<LidarScan> & scans)
{
  autoware_utils::ScopedTimeTrack st("placeScans()", *time_keeper_);
  for (size_t lidar = 0; lidar < moment.clouds.size(); ++lidar) {
    const auto & cloud = moment.clouds[lidar];
    if (!cloud) continue;
    const auto stamp = tf2_ros::fromMsg(cloud->header.stamp);
    LidarScan scan;
    try {
      const auto place =
        tf_buffer_.lookupTransform(param_->costmap_frame, param_->vehicle_frame, stamp).transform;
      scan.stamp = moment.stamp;
      scan.x = place.translation.x;
      scan.y = place.translation.y;
      scan.yaw = tf2::getYaw(place.rotation);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "no position for the scan of a lidar yet: %s", ex.what());
      return false;
    }
    if (!hasCoordinates(*cloud)) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "a cloud in %s has no x, y, z: left out",
        cloud->header.frame_id.c_str());
      continue;
    }
    Eigen::Isometry3f cloud2vehicle;
    try {
      cloud2vehicle = tf2::transformToEigen(
                        tf_buffer_.lookupTransform(
                          param_->vehicle_frame, cloud->header.frame_id, stamp))
                        .cast<float>();
    } catch (const tf2::TransformException & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "the place of a lidar is not known, left out: %s",
        ex.what());
      continue;
    }
    const bool same_frame = cloud->header.frame_id == param_->vehicle_frame;
    scan.lidar = lidarPlace(lidar);
    if (lidar < param_->lidar_beams.size()) scan.beam = param_->lidar_beams[lidar];
    const Intensity intensity(*cloud);
    scan.returns.reserve(static_cast<size_t>(cloud->width) * cloud->height);
    if (intensity.known()) scan.intensity.reserve(scan.returns.capacity());
    sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(*cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(*cloud, "z");
    const OwnVehicle own_vehicle(*cloud);
    for (size_t point = 0; x != x.end(); ++x, ++y, ++z, ++point) {
      if (own_vehicle.has(point)) continue;
      Eigen::Vector3f r(*x, *y, *z);
      if (!same_frame) r = cloud2vehicle * r;
      scan.returns.push_back({r.x(), r.y(), r.z()});
      if (intensity.known()) scan.intensity.push_back(intensity.of(point));
    }
    scans.push_back(std::move(scan));
  }
  return true;
}

std::vector<std::pair<int, int>> CostmapGenerator::groundCells(const int axis) const
{
  constexpr double cell = GroundWindow::cell;
  constexpr double rounding = 1e-6;  // [cells]
  const double resolution = costmap_.getResolution();
  const double lowest = costmap_.getPosition()[axis] - costmap_.getLength()[axis] / 2.0;
  std::vector<std::pair<int, int>> cells;
  for (int n = 0; n < costmap_.getSize()[axis]; ++n) {
    cells.emplace_back(
      static_cast<int>(std::floor((lowest + n * resolution) / cell + rounding)),
      static_cast<int>(std::ceil((lowest + (n + 1) * resolution) / cell - rounding)));
  }
  return cells;
}

grid_map::Matrix CostmapGenerator::generateStepsCostmap() const
{
  const auto & window = measured_ground_->window();
  const auto rows = static_cast<int>(ground_x_.size());
  const auto cols = static_cast<int>(ground_y_.size());
  grid_map::Matrix steps(rows, cols);
  steps.setConstant(static_cast<float>(param_->grid_min_value));
  for (int x = 0; x < rows; ++x) {
    for (int y = 0; y < cols; ++y) {
      for (int i = ground_x_[x].first; i < ground_x_[x].second; ++i) {
        for (int j = ground_y_[y].first; j < ground_y_[y].second; ++j) {
          if (!measured_ground_->closed(window.index(i - window.i0, j - window.j0))) continue;
          // a grid map counts its cells from the far end of both axes
          steps(rows - 1 - x, cols - 1 - y) = static_cast<float>(param_->grid_max_value);
        }
      }
    }
  }
  return steps;
}

void CostmapGenerator::publishSeenGround(
  const std_msgs::msg::Header & header, const double vehicle_to_map_z)
{
  autoware_utils::ScopedTimeTrack st("publishSeenGround()", *time_keeper_);
  constexpr int8_t seen = 0;
  constexpr int8_t not_seen = 100;
  constexpr int8_t edge = -1;
  const auto & window = measured_ground_->window();

  nav_msgs::msg::OccupancyGrid message;
  message.header = header;
  message.info.map_load_time = header.stamp;
  message.info.resolution = static_cast<float>(costmap_.getResolution());
  message.info.width = ground_x_.size();
  message.info.height = ground_y_.size();
  message.info.origin.position.x = costmap_.getPosition().x() - costmap_.getLength().x() / 2.0;
  message.info.origin.position.y = costmap_.getPosition().y() - costmap_.getLength().y() / 2.0;
  message.info.origin.position.z = vehicle_to_map_z;
  message.info.origin.orientation.w = 1.0;
  message.data.reserve(ground_x_.size() * ground_y_.size());
  for (const auto & [from_y, to_y] : ground_y_) {
    for (const auto & [from_x, to_x] : ground_x_) {
      // the worst of what lies in the cell
      int8_t ground = seen;
      for (int i = from_x; i < to_x; ++i) {
        for (int j = from_y; j < to_y; ++j) {
          const int k = window.index(i - window.i0, j - window.j0);
          if (measured_ground_->closed(k) || measured_ground_->unknown(k)) {
            ground = edge;
          } else if (ground != edge && !measured_ground_->seen(k)) {
            ground = not_seen;
          }
        }
      }
      message.data.push_back(ground);
    }
  }
  pub_seen_ground_->publish(message);
}

PredictedObjects::ConstSharedPtr transformObjects(
  const tf2_ros::Buffer & tf_buffer, const PredictedObjects::ConstSharedPtr in_objects,
  const std::string & target_frame_id, const std::string & src_frame_id)
{
  auto objects = std::make_shared<PredictedObjects>();
  *objects = *in_objects;
  objects->header.frame_id = target_frame_id;

  geometry_msgs::msg::TransformStamped objects2costmap;
  try {
    objects2costmap = tf_buffer.lookupTransform(target_frame_id, src_frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(rclcpp::get_logger("costmap_generator"), "%s", ex.what());
  }

  for (auto & object : objects->objects) {
    geometry_msgs::msg::PoseStamped output_stamped;
    geometry_msgs::msg::PoseStamped input_stamped;
    input_stamped.pose = object.kinematics.initial_pose_with_covariance.pose;
    tf2::doTransform(input_stamped, output_stamped, objects2costmap);
    object.kinematics.initial_pose_with_covariance.pose = output_stamped.pose;
  }

  return PredictedObjects::ConstSharedPtr(objects);
}

grid_map::Matrix CostmapGenerator::generateObjectsCostmap(
  const PredictedObjects::ConstSharedPtr in_objects)
{
  const auto object_frame = in_objects->header.frame_id;
  const auto transformed_objects =
    transformObjects(tf_buffer_, in_objects, param_->costmap_frame, object_frame);

  grid_map::Matrix objects_costmap = objects2costmap_.makeCostmapFromObjects(
    costmap_, param_->expand_polygon_size, param_->expand_person_size,
    param_->size_of_expansion_kernel, transformed_objects);

  return objects_costmap;
}

grid_map::Matrix CostmapGenerator::generatePrimitivesCostmap()
{
  grid_map::GridMap lanelet2_costmap = costmap_;
  if (primitives_areas_.empty() && !pull_in_area_) {
    return lanelet2_costmap[LayerName::primitives];
  }

  geometry_msgs::msg::TransformStamped primitives2costmap;
  try {
    primitives2costmap =
      tf_buffer_.lookupTransform(param_->costmap_frame, param_->map_frame, tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(rclcpp::get_logger("costmap_generator"), "%s", ex.what());
  }

  // only the areas the grid can touch: the circle around it, seen from the map frame
  tf2::Transform map2costmap;
  tf2::fromMsg(primitives2costmap.transform, map2costmap);
  const auto grid_center =
    map2costmap.inverse() *
    tf2::Vector3(costmap_.getPosition().x(), costmap_.getPosition().y(), 0.0);
  const double grid_radius =
    0.5 * std::hypot(costmap_.getLength().x(), costmap_.getLength().y()) + costmap_.getResolution();
  auto areas =
    object_map::select_areas_near(primitives_areas_, grid_center.x(), grid_center.y(), grid_radius);
  if (pull_in_area_) areas.push_back(*pull_in_area_);
  const auto transformed_primitives = getTransformedPrimitives(areas, primitives2costmap);

  object_map::fill_polygon_areas(
    lanelet2_costmap, transformed_primitives, LayerName::primitives, param_->grid_max_value,
    param_->grid_min_value);

  return lanelet2_costmap[LayerName::primitives];
}

grid_map::Matrix CostmapGenerator::generateCombinedCostmap()
{
  // assuming combined_costmap is calculated by element wise max operation
  grid_map::GridMap combined_costmap = costmap_;

  combined_costmap[LayerName::combined].setConstant(param_->grid_min_value);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::points]);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::primitives]);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::objects]);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::steps]);

  return combined_costmap[LayerName::combined];
}

void CostmapGenerator::publishCostmap(
  const grid_map::GridMap & costmap, const std_msgs::msg::Header & header,
  const geometry_msgs::msg::TransformStamped & tf)
{
  // Publish OccupancyGrid
  nav_msgs::msg::OccupancyGrid out_occupancy_grid;
  grid_map::GridMapRosConverter::toOccupancyGrid(
    costmap, LayerName::combined, param_->grid_min_value, param_->grid_max_value,
    out_occupancy_grid);
  out_occupancy_grid.header = header;
  out_occupancy_grid.info.origin.position.z = tf.transform.translation.z;
  pub_occupancy_grid_->publish(out_occupancy_grid);

  // Publish GridMap
  auto out_gridmap_msg = grid_map::GridMapRosConverter::toMessage(costmap);
  out_gridmap_msg->header = header;
  out_gridmap_msg->info.pose.position.z = tf.transform.translation.z;
  pub_costmap_->publish(*out_gridmap_msg);

  // Publish ProcessingTime
  autoware_internal_debug_msgs::msg::Float64Stamped processing_time_msg;
  processing_time_msg.stamp = get_clock()->now();
  processing_time_msg.data = stop_watch.toc();
  pub_processing_time_ms_->publish(processing_time_msg);
}
}  // namespace autoware::costmap_generator

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::costmap_generator::CostmapGenerator)
