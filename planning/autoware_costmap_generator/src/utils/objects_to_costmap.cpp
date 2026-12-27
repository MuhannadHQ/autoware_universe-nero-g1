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

#include "autoware/costmap_generator/utils/objects_to_costmap.hpp"

#include <autoware/grid_map_utils/polygon_iterator.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <grid_map_core/TypeDefs.hpp>

#include <Eigen/src/Core/util/Constants.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace autoware::costmap_generator
{
// Constructor
ObjectsToCostmap::ObjectsToCostmap()
: NUMBER_OF_POINTS(4),
  NUMBER_OF_DIMENSIONS(2),
  OBJECTS_COSTMAP_LAYER_("objects_costmap")
{
}

Eigen::MatrixXd ObjectsToCostmap::makeRectanglePoints(
  const autoware_perception_msgs::msg::PredictedObject & in_object,
  const double expand_rectangle_size)
{
  double length = in_object.shape.dimensions.x + expand_rectangle_size;
  double width = in_object.shape.dimensions.y + expand_rectangle_size;
  Eigen::MatrixXd origin_points(NUMBER_OF_DIMENSIONS, NUMBER_OF_POINTS);
  origin_points << length / 2, length / 2, -length / 2, -length / 2, width / 2, -width / 2,
    -width / 2, width / 2;

  double yaw = tf2::getYaw(in_object.kinematics.initial_pose_with_covariance.pose.orientation);
  Eigen::MatrixXd rotation_matrix(NUMBER_OF_DIMENSIONS, NUMBER_OF_DIMENSIONS);
  rotation_matrix << std::cos(yaw), -std::sin(yaw), std::sin(yaw), std::cos(yaw);
  Eigen::MatrixXd rotated_points = rotation_matrix * origin_points;

  double dx = in_object.kinematics.initial_pose_with_covariance.pose.position.x;
  double dy = in_object.kinematics.initial_pose_with_covariance.pose.position.y;
  Eigen::MatrixXd transformed_points(NUMBER_OF_DIMENSIONS, NUMBER_OF_POINTS);
  Eigen::MatrixXd ones = Eigen::MatrixXd::Ones(1, NUMBER_OF_POINTS);
  transformed_points.row(0) = rotated_points.row(0) + dx * ones;
  transformed_points.row(1) = rotated_points.row(1) + dy * ones;

  return transformed_points;
}

grid_map::Polygon ObjectsToCostmap::makePolygonFromObjectBox(
  const std_msgs::msg::Header & header,
  const autoware_perception_msgs::msg::PredictedObject & in_object,
  const double expand_rectangle_size)
{
  grid_map::Polygon polygon;
  polygon.setFrameId(header.frame_id);

  Eigen::MatrixXd rectangle_points = makeRectanglePoints(in_object, expand_rectangle_size);
  for (int col = 0; col < rectangle_points.cols(); col++) {
    polygon.addVertex(grid_map::Position(rectangle_points(0, col), rectangle_points(1, col)));
  }

  return polygon;
}

namespace
{
// everything within the radius of the line from a to b, its round ends drawn with straight pieces
grid_map::Polygon make_strip(
  const autoware_utils::Point2d & a, const autoware_utils::Point2d & b, const double radius)
{
  constexpr int pieces = 8;  // per half circle
  const double heading = std::atan2(b.y() - a.y(), b.x() - a.x());
  grid_map::Polygon strip;
  for (int i = 0; i <= pieces; ++i) {
    const double angle = heading - M_PI_2 + M_PI * i / pieces;
    strip.addVertex(
      grid_map::Position(b.x() + radius * std::cos(angle), b.y() + radius * std::sin(angle)));
  }
  for (int i = 0; i <= pieces; ++i) {
    const double angle = heading + M_PI_2 + M_PI * i / pieces;
    strip.addVertex(
      grid_map::Position(a.x() + radius * std::cos(angle), a.y() + radius * std::sin(angle)));
  }
  return strip;
}
}  // namespace

std::vector<grid_map::Polygon> ObjectsToCostmap::makePolygonsFromObjectOutline(
  const autoware_perception_msgs::msg::PredictedObject & in_object,
  const double expand_polygon_size)
{
  std::vector<grid_map::Polygon> polygons;
  if (
    in_object.shape.type == autoware_perception_msgs::msg::Shape::POLYGON &&
    in_object.shape.footprint.points.empty()) {
    return polygons;
  }

  // the outline is in the object's own frame: turn it by the object's heading, move it to its place
  const auto outline = autoware_utils::to_polygon2d(in_object).outer();  // closed
  polygons.emplace_back();
  for (const auto & point : outline) {
    polygons.back().addVertex(grid_map::Position(point.x(), point.y()));
  }

  // The same distance outwards all round: a strip along every edge, on top of the outline itself.
  // That holds for every outline, convex or not, also for one that crosses itself or has no width.
  // (autoware_utils::expand_polygon is for convex outlines only, and boost::geometry::buffer now and
  // then loses part of a plain rectangle: an object must not leave the map.)
  if (expand_polygon_size > 0.0) {
    for (size_t i = 0; i + 1 < outline.size(); ++i) {
      polygons.push_back(make_strip(outline[i], outline[i + 1], expand_polygon_size));
    }
  }
  return polygons;
}

void ObjectsToCostmap::setCostInPolygon(
  const grid_map::Polygon & polygon, const std::string & gridmap_layer_name, const float score,
  grid_map::GridMap & objects_costmap)
{
  for (grid_map_utils::PolygonIterator itr(objects_costmap, polygon); !itr.isPastEnd(); ++itr) {
    const float current_score = objects_costmap.at(gridmap_layer_name, *itr);
    if (score > current_score) {
      objects_costmap.at(gridmap_layer_name, *itr) = score;
    }
  }
}

namespace
{
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;

const ObjectClassification & most_likely_class(const PredictedObject & object)
{
  return *std::max_element(
    object.classification.begin(), object.classification.end(),
    [](const auto & c1, const auto & c2) { return c1.probability < c2.probability; });
}

// Somebody on foot, or on or beside a two-wheeler: the tracker takes one for the other (14 of 115 recorded people were called a
// two-wheeler for a while). Now and then it also calls a parked car or truck a person for a few messages: recorded people and riders are
// at most 2.0 m long, those vehicles at least 4.0 m.
bool is_person(const PredictedObject & object)
{
  constexpr double max_length = 3.0;  // [m]
  const auto label = most_likely_class(object).label;
  return (label == ObjectClassification::PEDESTRIAN || label == ObjectClassification::BICYCLE ||
          label == ObjectClassification::MOTORCYCLE) &&
         std::max(object.shape.dimensions.x, object.shape.dimensions.y) < max_length;
}

// mean over the kernel around each cell, over the part inside the grid at its edges. With a table of
// sums over all cells before a corner (summed-area table) a cell costs four reads, whatever the
// kernel's size.
grid_map::Matrix mean_filter(const grid_map::Matrix & input, const int kernel_size)
{
  const int rows = static_cast<int>(input.rows());
  const int cols = static_cast<int>(input.cols());
  Eigen::MatrixXd sums = Eigen::MatrixXd::Zero(rows + 1, cols + 1);
  for (int j = 0; j < cols; ++j) {
    double column = 0.0;
    for (int i = 0; i < rows; ++i) {
      column += input(i, j);
      sums(i + 1, j + 1) = sums(i + 1, j) + column;
    }
  }

  const int before = kernel_size / 2;
  const int after = kernel_size - before;
  grid_map::Matrix output(rows, cols);
  for (int j = 0; j < cols; ++j) {
    const int j0 = std::max(0, j - before);
    const int j1 = std::min(cols, j + after);
    for (int i = 0; i < rows; ++i) {
      const int i0 = std::max(0, i - before);
      const int i1 = std::min(rows, i + after);
      const double sum = sums(i1, j1) - sums(i0, j1) - sums(i1, j0) + sums(i0, j0);
      output(i, j) = static_cast<float>(sum / ((i1 - i0) * (j1 - j0)));
    }
  }
  return output;
}
}  // namespace

grid_map::Matrix ObjectsToCostmap::makeCostmapFromObjects(
  const grid_map::GridMap & costmap, const double expand_polygon_size,
  const double expand_person_size, const int64_t size_of_expansion_kernel,
  const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr in_objects)
{
  grid_map::GridMap objects_costmap = costmap;
  objects_costmap.add(OBJECTS_COSTMAP_LAYER_, 0);

  for (const auto & object : in_objects->objects) {
    // How sure the tracker is that somebody is a person says nothing about whether there is somebody:
    // the place is taken, whatever the class probability, and the distance to keep is a person's.
    if (is_person(object)) {
      constexpr float taken = 1.0;
      // every cell that reaches into it, not only those with their middle inside
      const double expand = expand_person_size + 0.5 * costmap.getResolution();
      for (const auto & polygon : makePolygonsFromObjectOutline(object, expand)) {
        setCostInPolygon(polygon, OBJECTS_COSTMAP_LAYER_, taken, objects_costmap);
      }
      continue;
    }

    std::vector<grid_map::Polygon> polygons;
    if (object.shape.type == autoware_perception_msgs::msg::Shape::POLYGON) {
      polygons = makePolygonsFromObjectOutline(object, expand_polygon_size);
    } else if (object.shape.type == autoware_perception_msgs::msg::Shape::BOUNDING_BOX) {  // NOLINT
      polygons = {makePolygonFromObjectBox(in_objects->header, object, expand_polygon_size)};
    } else if (object.shape.type == autoware_perception_msgs::msg::Shape::CYLINDER) {
      // TODO(Kenji Miyake): Add makePolygonFromObjectCylinder and remove NOLINT
      polygons = {makePolygonFromObjectBox(in_objects->header, object, expand_polygon_size)};
    }
    for (const auto & polygon : polygons) {
      setCostInPolygon(
        polygon, OBJECTS_COSTMAP_LAYER_, most_likely_class(object).probability, objects_costmap);
    }
  }
  // a lower cost around the objects; the objects' own cells keep theirs
  if (size_of_expansion_kernel > 1) {
    objects_costmap[OBJECTS_COSTMAP_LAYER_] = objects_costmap[OBJECTS_COSTMAP_LAYER_].cwiseMax(
      mean_filter(
        objects_costmap[OBJECTS_COSTMAP_LAYER_], static_cast<int>(size_of_expansion_kernel)));
  }

  return objects_costmap[OBJECTS_COSTMAP_LAYER_];
}
}  // namespace autoware::costmap_generator
