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
 *  * Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 *  * Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 *  * Neither the name of Autoware nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *  DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 *  FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 *  SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 *  OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ********************/

#ifndef AUTOWARE__COSTMAP_GENERATOR__COSTMAP_GENERATOR_HPP_
#define AUTOWARE__COSTMAP_GENERATOR__COSTMAP_GENERATOR_HPP_

#include "autoware/costmap_generator/utils/measured_ground.hpp"
#include "autoware/costmap_generator/utils/object_map_utils.hpp"
#include "autoware/costmap_generator/utils/objects_to_costmap.hpp"
#include "autoware/costmap_generator/utils/points_to_costmap.hpp"
#include "costmap_generator_node_parameters.hpp"

#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_utils/ros/polling_subscriber.hpp>
#include <autoware_utils/ros/processing_time_publisher.hpp>
#include <autoware_utils/system/stop_watch.hpp>
#include <autoware_utils/system/time_keeper.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <grid_map_msgs/msg/grid_map.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <deque>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

class TestCostmapGenerator;

namespace autoware::costmap_generator
{
using autoware_perception_msgs::msg::PredictedObjects;

class CostmapGenerator : public rclcpp::Node
{
public:
  explicit CostmapGenerator(const rclcpp::NodeOptions & node_options);

private:
  std::shared_ptr<::costmap_generator_node::ParamListener> param_listener_;
  std::shared_ptr<::costmap_generator_node::Params> param_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr current_pose_;

  lanelet::LaneletMapPtr lanelet_map_;
  PredictedObjects::ConstSharedPtr objects_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr points_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr points_waiting_;  // measured later than the vehicle's last known position
  pcl::PointCloud<pcl::PointXYZ> placed_points_;                  // the last ones with a known position, in costmap_frame

  /// \brief the clouds of all lidars, measured at the same time
  struct Moment
  {
    double stamp;  // [s]
    double came;   // [s] when the first of its clouds came, by the clock of the node
    // one place for each of lidar_topics
    std::vector<sensor_msgs::msg::PointCloud2::ConstSharedPtr> clouds;
    bool waited{false};  // a cycle long for those still missing
  };
  std::deque<Moment> moments_;  // still to be taken in, the oldest first
  struct FalseEchoesOfAMoment
  {
    double stamp;                            // [s]
    std::vector<LidarScan::Return> returns;  // in the vehicle's frame
  };
  std::deque<FalseEchoesOfAMoment> false_echoes_;  // of the last moments all lidars were there in
  std::deque<std::vector<LidarScan>> scans_before_;  // of the same moments
  double last_moment_{0.0};                        // [s] stamp of the one taken in last
  double taken_in_{0.0};        // [s] when that was: a cloud can come long after it was measured
  size_t moments_taken_{0};
  size_t moments_incomplete_{0};  // without a cloud of one or more lidars

  grid_map::GridMap costmap_;
  std::shared_ptr<autoware_utils::TimeKeeper> time_keeper_;

  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr pub_costmap_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_occupancy_grid_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_seen_ground_;
  rclcpp::Publisher<autoware_utils::ProcessingTimeDetail>::SharedPtr pub_processing_time_;
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Float64Stamped>::SharedPtr
    pub_processing_time_ms_;

  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr sub_lanelet_bin_map_;
  rclcpp::Subscription<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr sub_route_;
  autoware_utils::InterProcessPollingSubscriber<sensor_msgs::msg::PointCloud2> sub_points_{
    this, "~/input/points_no_ground", autoware_utils::single_depth_sensor_qos()};
  using LidarSubscriber = autoware_utils::InterProcessPollingSubscriber<
    sensor_msgs::msg::PointCloud2, autoware_utils::polling_policy::All>;
  std::vector<LidarSubscriber::SharedPtr> sub_lidars_;  // in the order of lidar_topics
  autoware_utils::InterProcessPollingSubscriber<PredictedObjects> sub_objects_{
    this, "~/input/objects"};
  autoware_utils::InterProcessPollingSubscriber<autoware_internal_planning_msgs::msg::Scenario>
    sub_scenario_{this, "~/input/scenario"};

  rclcpp::TimerBase::SharedPtr timer_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::vector<object_map::BoundedArea> primitives_areas_;
  autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr route_;
  std::optional<geometry_msgs::msg::Polygon> pull_in_area_;  // of this route on this map; none = it does not end with a pull-in

  PointsToCostmap points2costmap_{};
  ObjectsToCostmap objects2costmap_;
  std::unique_ptr<MeasuredGround> measured_ground_;
  std::vector<std::pair<int, int>> ground_x_, ground_y_;  // see groundCells()

  autoware_internal_planning_msgs::msg::Scenario::ConstSharedPtr scenario_;

  struct LayerName
  {
    static constexpr const char * objects = "objects";
    static constexpr const char * points = "points";
    static constexpr const char * primitives = "primitives";
    static constexpr const char * steps = "steps";
    static constexpr const char * combined = "combined";
  };

  /// \brief wait for lanelet2 map to load and build routing graph
  void initLaneletMap();

  /// \brief callback for loading lanelet2 map
  void onLaneletMapBin(const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg);

  /// \brief where the route ends the vehicle may pull in beside the lane: no area of the map says so
  void update_pull_in_area();

  void update_data();

  void set_current_pose();

  /// \brief set position of grid center
  /// \details computes relative position of ego from current grid center,
  /// if offset is larger than grid resolution, grid center will be updated
  /// by a multiple of the grid resolution
  /// \param[in] tf costmap frame to vehicle frame transform
  void set_grid_center(const geometry_msgs::msg::TransformStamped & tf);

  void onTimer();

  bool isActive();

  /// \brief initialize gridmap parameters based on rosparam
  void initGridmap();

  /// \brief publish ros msg: grid_map::GridMap, and nav_msgs::OccupancyGrid
  /// \param[in] gridmap with calculated cost
  /// \param[in] header: header of the messages
  /// \param[in] tf costmap frame to vehicle frame transform
  void publishCostmap(
    const grid_map::GridMap & costmap, const std_msgs::msg::Header & header,
    const geometry_msgs::msg::TransformStamped & tf);

  /// \brief fill a vector with road area polygons
  /// \param [in] lanelet_map input lanelet map
  /// \param [out] area_polygons polygon vector to fill
  static void loadRoadAreasFromLaneletMap(
    const lanelet::LaneletMapPtr lanelet_map,
    std::vector<geometry_msgs::msg::Polygon> & area_polygons);

  /// \brief fill a vector with parking-area polygons
  /// \param [in] lanelet_map input lanelet map
  /// \param [out] area_polygons polygon vector to fill
  static void loadParkingAreasFromLaneletMap(
    const lanelet::LaneletMapPtr lanelet_map,
    std::vector<geometry_msgs::msg::Polygon> & area_polygons);

  /// \brief calculate cost from pointcloud data
  /// \param[in] vehicle_to_map_z: z value of the ego vehicle in the costmap frame
  grid_map::Matrix generatePointsCostmap(const double vehicle_to_map_z);

  /// \brief puts the points where the vehicle was when they were measured, not where it is now
  /// \details Placed with the position of now, everything beside a vehicle that turns moves with it, by a cell or more.
  /// Points newer than the last known position wait for theirs; those before them stay until then.
  void placePoints(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & in_points);

  /// \brief what the scans of the same time have shown to be nothing. None when those scans have
  /// not been looked at (yet): then every point is an obstacle
  [[nodiscard]] std::vector<LidarScan::Return> falseEchoesOf(
    const sensor_msgs::msg::PointCloud2 & points) const;

  /// \brief sort the new clouds of the lidars into moments
  void take_lidar_clouds();

  /// \brief take the moments that are complete into the measured ground
  /// \details One a lidar is missing in waits for it a cycle, then it is taken as it is: the ground
  /// only that lidar sees is not seen. One newer than the last known position of the vehicle waits
  /// for its position; it holds up none that has its own.
  void updateMeasuredGround();

  /// \brief the clouds of a moment where the vehicle was when they were measured, not where it is
  /// \details A cloud nobody can read, or from a lidar nobody knows the place of on the vehicle, is
  /// as good as none: the others go on.
  /// \return false when the position of the vehicle is not known
  bool placeScans(const Moment & moment, std::vector<LidarScan> & scans);

  /// \brief where a lidar sits on the vehicle, none = not known. Its cloud does not say so: the
  /// lidar steps have turned it into the vehicle's frame
  std::optional<LidarScan::Return> lidarPlace(const size_t lidar);

  /// \brief for every cell of the costmap along an axis, the first cell of the measured ground in it
  /// and the one after the last, by their numbers
  [[nodiscard]] std::vector<std::pair<int, int>> groundCells(const int axis) const;

  /// \brief cost of the steps the vehicle must not drive over
  grid_map::Matrix generateStepsCostmap() const;

  /// \brief publish which cells of the costmap are ground the lidars have seen lately: 0 = seen,
  /// 100 = not seen, -1 = an edge: closed, or between two grounds of different height where no beam has met it.
  /// The planner remembers seen ground longer than the costmap a closed cell: -1 takes it back
  /// \param[in] header: header of the costmap made in the same cycle
  /// \param[in] vehicle_to_map_z: z value of the ego vehicle in the costmap frame
  void publishSeenGround(const std_msgs::msg::Header & header, const double vehicle_to_map_z);

  /// \brief calculate cost from DynamicObjectArray
  /// \param[in] in_objects: subscribed DynamicObjectArray
  grid_map::Matrix generateObjectsCostmap(const PredictedObjects::ConstSharedPtr in_objects);

  /// \brief calculate cost from lanelet2 map
  grid_map::Matrix generatePrimitivesCostmap();

  /// \brief calculate cost for final output
  grid_map::Matrix generateCombinedCostmap();

  /// \brief measure processing time
  autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch;

  friend class ::TestCostmapGenerator;
};
}  // namespace autoware::costmap_generator

#endif  // AUTOWARE__COSTMAP_GENERATOR__COSTMAP_GENERATOR_HPP_
