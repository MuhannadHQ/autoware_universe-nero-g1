// Copyright 2022 The Autoware Contributors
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

#include <autoware/costmap_generator/utils/objects_to_costmap.hpp>
#include <autoware_utils/geometry/boost_polygon_utils.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <boost/geometry.hpp>

#include <gtest/gtest.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <ostream>
#include <random>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace
{
geometry_msgs::msg::Polygon make_outline(const std::vector<std::pair<double, double>> & points)
{
  geometry_msgs::msg::Polygon outline;
  for (const auto & [x, y] : points) {
    outline.points.push_back(geometry_msgs::build<geometry_msgs::msg::Point32>().x(x).y(y).z(0.0));
  }
  return outline;
}
}  // namespace

namespace autoware::costmap_generator
{
using LABEL = autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::PredictedObject;
using autoware_perception_msgs::msg::PredictedObjects;
using autoware_perception_msgs::msg::Shape;

class ObjectsToCostMapTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }

  ~ObjectsToCostMapTest() override { rclcpp::shutdown(); }

  grid_map::GridMap construct_gridmap();

  [[nodiscard]] PredictedObject get_object(
    const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Vector3 dimension,
    const bool box_type = true) const;

public:
  double grid_resolution_ = 1;
  double grid_length_x_ = 21;
  double grid_length_y_ = 21;
  double grid_position_x_ = 0;
  double grid_position_y_ = 0;
};

grid_map::GridMap ObjectsToCostMapTest::construct_gridmap()
{
  grid_map::GridMap gm;

  // set gridmap size
  gm.setFrameId("map");
  gm.setGeometry(
    grid_map::Length(grid_length_x_, grid_length_y_), grid_resolution_,
    grid_map::Position(grid_position_x_, grid_position_y_));

  // set initial value
  gm.add("objects", 0.);

  // set car postion in map frame to center of grid
  grid_map::Position p;
  p.x() = 0;
  p.y() = 0;
  gm.setPosition(p);

  return gm;
}

PredictedObject ObjectsToCostMapTest::get_object(
  const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Vector3 dimension,
  const bool box_type) const
{
  PredictedObject object;
  object.classification.push_back(LABEL{});
  object.classification.at(0).label = LABEL::CAR;
  object.classification.at(0).probability = 0.8;
  object.kinematics.initial_pose_with_covariance.pose = pose;
  object.shape.dimensions = dimension;
  if (box_type) {
    object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    return object;
  }

  object.shape.type = autoware_perception_msgs::msg::Shape::POLYGON;

  // the outline is in the object's own frame
  object.shape.footprint = make_outline(
    {{-0.5 * dimension.x, -0.5 * dimension.y},
     {-0.5 * dimension.x, 0.5 * dimension.y},
     {0.5 * dimension.x, 0.5 * dimension.y},
     {0.5 * dimension.x, -0.5 * dimension.y}});

  return object;
}

/*
grid_y
|
|     map_x---
|            |
|            |
|            map_y
|--------grid_x
*/
TEST_F(ObjectsToCostMapTest, TestMakeCostmapFromObjects_BoxType)
{
  auto objs = std::make_shared<PredictedObjects>();

  geometry_msgs::msg::Pose obj_pose;
  obj_pose.position.x = 1;
  obj_pose.position.y = 2;
  obj_pose.position.z = 1;
  obj_pose.orientation.x = 0;
  obj_pose.orientation.y = 0;
  obj_pose.orientation.z = 0;
  obj_pose.orientation.w = 1;

  geometry_msgs::msg::Vector3 dimension;
  dimension.x = 5;
  dimension.y = 3;
  dimension.z = 2;

  const auto object = get_object(obj_pose, dimension);
  objs->objects.push_back(object);

  grid_map::GridMap gridmap = construct_gridmap();
  ObjectsToCostmap objectsToCostmap;

  const double expand_polygon_size = 0.0;
  const double size_of_expansion_kernel = 1;  // do not expand for easy test check
  grid_map::Matrix objects_costmap = objectsToCostmap.makeCostmapFromObjects(
    gridmap, expand_polygon_size, 0.0, size_of_expansion_kernel, objs);

  // yaw = 0,so we can just calculate like this easily
  int expected_non_empty_cost_grid_num =
    (object.shape.dimensions.x * object.shape.dimensions.y) / grid_resolution_;

  // check if cost is correct
  int non_empty_cost_grid_num = 0;
  for (int i = 0; i < objects_costmap.rows(); i++) {
    for (int j = 0; j < objects_costmap.cols(); j++) {
      if (objects_costmap(i, j) == object.classification.at(0).probability) {
        non_empty_cost_grid_num += 1;
      }
    }
  }

  EXPECT_EQ(non_empty_cost_grid_num, expected_non_empty_cost_grid_num);

  float obj_center_x =
    grid_length_x_ / 2 - object.kinematics.initial_pose_with_covariance.pose.position.x;
  float obj_center_y =
    grid_length_y_ / 2 - object.kinematics.initial_pose_with_covariance.pose.position.y;
  float obj_left_x = obj_center_x - object.shape.dimensions.x / 2.;
  float obj_right_x = obj_center_x + object.shape.dimensions.x / 2.;
  float obj_bottom_y = obj_center_y - object.shape.dimensions.y / 2.;
  float obj_top_y = obj_center_y + object.shape.dimensions.y / 2.;
  int index_x_min = static_cast<int>(obj_left_x / grid_resolution_);
  int index_x_max = static_cast<int>(obj_right_x / grid_resolution_);
  int index_y_min = static_cast<int>(obj_bottom_y / grid_resolution_);
  int index_y_max = static_cast<int>(obj_top_y / grid_resolution_);
  for (int i = index_x_min; i < index_x_max; i++) {
    for (int j = index_y_min; j < index_y_max; j++) {
      EXPECT_DOUBLE_EQ(objects_costmap(i, j), object.classification.at(0).probability);
    }
  }
}

TEST_F(ObjectsToCostMapTest, TestMakeCostmapFromObjects_PolygonType)
{
  auto objs = std::make_shared<PredictedObjects>();

  geometry_msgs::msg::Pose obj_pose;
  obj_pose.position.x = 1;
  obj_pose.position.y = 2;
  obj_pose.position.z = 1;
  obj_pose.orientation.x = 0;
  obj_pose.orientation.y = 0;
  obj_pose.orientation.z = 0;
  obj_pose.orientation.w = 1;

  geometry_msgs::msg::Vector3 dimension;
  dimension.x = 5;
  dimension.y = 3;
  dimension.z = 2;

  const auto object = get_object(obj_pose, dimension, false);
  objs->objects.push_back(object);

  grid_map::GridMap gridmap = construct_gridmap();
  ObjectsToCostmap objectsToCostmap;

  const double expand_polygon_size = 0.0;
  const double size_of_expansion_kernel = 1;  // do not expand for easy test check
  grid_map::Matrix objects_costmap = objectsToCostmap.makeCostmapFromObjects(
    gridmap, expand_polygon_size, 0.0, size_of_expansion_kernel, objs);

  // yaw = 0,so we can just calculate like this easily
  int expected_non_empty_cost_grid_num =
    (object.shape.dimensions.x * object.shape.dimensions.y) / grid_resolution_;

  // check if cost is correct
  int non_empty_cost_grid_num = 0;
  for (int i = 0; i < objects_costmap.rows(); i++) {
    for (int j = 0; j < objects_costmap.cols(); j++) {
      if (objects_costmap(i, j) == object.classification.at(0).probability) {
        non_empty_cost_grid_num += 1;
      }
    }
  }

  EXPECT_EQ(non_empty_cost_grid_num, expected_non_empty_cost_grid_num);

  float obj_center_x =
    grid_length_x_ / 2 - object.kinematics.initial_pose_with_covariance.pose.position.x;
  float obj_center_y =
    grid_length_y_ / 2 - object.kinematics.initial_pose_with_covariance.pose.position.y;
  float obj_left_x = obj_center_x - object.shape.dimensions.x / 2.;
  float obj_right_x = obj_center_x + object.shape.dimensions.x / 2.;
  float obj_bottom_y = obj_center_y - object.shape.dimensions.y / 2.;
  float obj_top_y = obj_center_y + object.shape.dimensions.y / 2.;
  int index_x_min = static_cast<int>(obj_left_x / grid_resolution_);
  int index_x_max = static_cast<int>(obj_right_x / grid_resolution_);
  int index_y_min = static_cast<int>(obj_bottom_y / grid_resolution_);
  int index_y_max = static_cast<int>(obj_top_y / grid_resolution_);
  for (int i = index_x_min; i < index_x_max; i++) {
    for (int j = index_y_min; j < index_y_max; j++) {
      EXPECT_DOUBLE_EQ(objects_costmap(i, j), object.classification.at(0).probability);
    }
  }
}

// the cost around the objects is the mean over the kernel, at the grid's edge over its part inside
TEST_F(ObjectsToCostMapTest, TestMakeCostmapFromObjects_ExpansionKernel)
{
  auto objs = std::make_shared<PredictedObjects>();
  geometry_msgs::msg::Vector3 dimension;
  dimension.x = 5;
  dimension.y = 3;
  dimension.z = 2;
  for (const double x : {1.0, -8.0}) {  // in the middle and at the edge of the grid
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = 2;
    pose.orientation.w = 1;
    objs->objects.push_back(get_object(pose, dimension));
  }

  const grid_map::GridMap gridmap = construct_gridmap();
  ObjectsToCostmap objects_to_costmap;
  const auto plain = objects_to_costmap.makeCostmapFromObjects(gridmap, 0.0, 0.0, 1, objs);
  const auto expanded = objects_to_costmap.makeCostmapFromObjects(gridmap, 0.0, 0.0, 5, objs);
  for (int i = 0; i < plain.rows(); ++i) {
    for (int j = 0; j < plain.cols(); ++j) {
      double sum = 0.0;
      int n = 0;
      for (int k = std::max(0, i - 2); k <= std::min<int>(plain.rows() - 1, i + 2); ++k) {
        for (int l = std::max(0, j - 2); l <= std::min<int>(plain.cols() - 1, j + 2); ++l) {
          sum += plain(k, l);
          ++n;
        }
      }
      EXPECT_NEAR(expanded(i, j), std::max<double>(plain(i, j), sum / n), 1e-6);
    }
  }
}

// An outline is in the object's own frame. A cell is occupied when its centre is not further from
// the outline, turned and moved by the object's pose, than the widening.
struct OutlineCase
{
  std::string name;
  std::vector<std::pair<double, double>> outline;  // [m] in the object's frame
  friend void PrintTo(const OutlineCase & c, std::ostream * os) { *os << c.name; }
};

class OutlineToCostmapTest
: public ::testing::TestWithParam<std::tuple<OutlineCase, double, double>>  // heading, widening
{
};

TEST_P(OutlineToCostmapTest, CellsMatchTheTurnedOutline)
{
  const auto & [outline_case, heading_deg, expand_polygon_size] = GetParam();
  constexpr float probability = 1.0;
  constexpr double tolerance = 0.02;  // [m] round corners are drawn with straight pieces

  // far from the map's origin, as on a real map
  PredictedObject object;
  object.kinematics.initial_pose_with_covariance.pose = autoware_utils::calc_offset_pose(
    geometry_msgs::msg::Pose{}, 72865.37, 41392.39, 0.0, heading_deg * M_PI / 180.0);
  object.classification.resize(1);
  object.classification.front().label = LABEL::UNKNOWN;
  object.classification.front().probability = probability;
  object.shape.type = Shape::POLYGON;
  object.shape.footprint = make_outline(outline_case.outline);
  auto objects = std::make_shared<PredictedObjects>();
  objects->header.frame_id = "map";
  objects->objects.push_back(object);

  grid_map::GridMap grid;
  grid.setFrameId("map");
  grid.setGeometry(grid_map::Length(20.0, 20.0), 0.1, grid_map::Position(72864.0, 41394.0));
  grid.add("objects", 0.0);
  const auto costmap =
    ObjectsToCostmap().makeCostmapFromObjects(grid, expand_polygon_size, 0.0, 1, objects);

  autoware_utils::Polygon2d outline;
  for (const auto & [x, y] : outline_case.outline) {
    outline.outer().emplace_back(x, y);
  }
  boost::geometry::correct(outline);
  const autoware_utils::LineString2d edge(outline.outer().begin(), outline.outer().end());

  int occupied = 0;
  int missing = 0;
  int wrong = 0;
  for (int i = 0; i < costmap.rows(); ++i) {
    for (int j = 0; j < costmap.cols(); ++j) {
      grid_map::Position position;
      grid.getPosition(grid_map::Index(i, j), position);
      const auto in_object_frame = autoware_utils::inverse_transform_point(
        autoware_utils::create_point(position.x(), position.y(), 0.0),
        object.kinematics.initial_pose_with_covariance.pose);
      const autoware_utils::Point2d center(in_object_frame.x, in_object_frame.y);
      // to the outline's edge, negative inside
      const double distance = boost::geometry::distance(center, edge) *
                              (boost::geometry::within(center, outline) ? -1.0 : 1.0);
      const bool is_occupied = costmap(i, j) >= probability;
      occupied += is_occupied;
      missing += !is_occupied && distance < expand_polygon_size - tolerance;
      wrong += is_occupied && distance > expand_polygon_size + tolerance;
    }
  }
  EXPECT_GT(occupied, 0);
  EXPECT_EQ(missing, 0) << "cells of the object that are free on the map";
  EXPECT_EQ(wrong, 0) << "cells beside the object that are occupied on the map";
}

INSTANTIATE_TEST_SUITE_P(
  Outlines, OutlineToCostmapTest,
  ::testing::Combine(
    ::testing::Values(
      OutlineCase{"wall", {{-6.0, -0.25}, {6.0, -0.25}, {6.0, 0.25}, {-6.0, 0.25}}},
      OutlineCase{"starts_mid_edge", {{0.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}, {-1.0, -1.0}}},
      OutlineCase{"wall_clockwise", {{-6.0, 0.25}, {6.0, 0.25}, {6.0, -0.25}, {-6.0, -0.25}}},
      OutlineCase{"pointed_wall", {{-6.0, 0.0}, {5.0, -0.3}, {5.0, 0.3}}},
      OutlineCase{
        "corner", {{0.0, 0.0}, {5.0, 0.0}, {5.0, 0.4}, {0.4, 0.4}, {0.4, 4.0}, {0.0, 4.0}}}),
    ::testing::Values(0.0, 120.0, -150.0), ::testing::Values(0.0, 0.3)),
  [](const auto & info) {
    const int heading = static_cast<int>(std::get<1>(info.param));
    return std::get<0>(info.param).name + (heading < 0 ? "_minus" : "_") +
           std::to_string(std::abs(heading)) + "deg_" +
           std::to_string(static_cast<int>(std::lround(std::get<2>(info.param) * 100.0))) + "cm";
  });

// Many plain shapes at many places and headings: no cell of any of them may be missing or wrong.
TEST(RandomOutlineToCostmapTest, NoShapeLosesACell)
{
  constexpr double expand_polygon_size = 0.3;
  constexpr double tolerance = 0.02;
  std::mt19937 engine(20261224);
  const auto random = [&engine](const double from, const double to) {
    return std::uniform_real_distribution<double>(from, to)(engine);
  };
  for (int k = 0; k < 1500; ++k) {
    std::vector<std::pair<double, double>> points;
    if (k % 3 == 0) {  // a rectangle, every other one with its first point on a straight side
      const double x = random(0.1, 6.0);
      const double y = random(0.1, 3.0);
      points = {{-x, -y}, {x, -y}, {x, y}, {-x, y}};
      if (k % 2 == 0) points.insert(points.begin(), {-x, random(-y, y)});
    } else {  // a star shape, convex or not
      const int corners = 3 + k % 12;
      for (int i = 0; i < corners; ++i) {
        const double angle = 2.0 * M_PI * (i + random(0.1, 0.9)) / corners;
        const double radius = random(0.5, 6.0);
        points.emplace_back(radius * std::cos(angle), radius * std::sin(angle));
      }
    }
    PredictedObject object;
    object.kinematics.initial_pose_with_covariance.pose = autoware_utils::calc_offset_pose(
      geometry_msgs::msg::Pose{}, 72865.0 + random(-2.0, 2.0), 41392.0 + random(-2.0, 2.0), 0.0,
      random(-M_PI, M_PI));
    object.classification.resize(1);
    object.classification.front().probability = 1.0;
    object.shape.type = Shape::POLYGON;
    object.shape.footprint = make_outline(points);
    auto objects = std::make_shared<PredictedObjects>();
    objects->objects.push_back(object);

    grid_map::GridMap grid;
    grid.setGeometry(grid_map::Length(20.0, 20.0), 0.25, grid_map::Position(72865.0, 41392.0));
    grid.add("objects", 0.0);
    const auto costmap =
      ObjectsToCostmap().makeCostmapFromObjects(grid, expand_polygon_size, 0.0, 1, objects);

    autoware_utils::Polygon2d outline;
    for (const auto & point : object.shape.footprint.points) {
      outline.outer().emplace_back(point.x, point.y);
    }
    boost::geometry::correct(outline);
    const autoware_utils::LineString2d edge(outline.outer().begin(), outline.outer().end());
    int missing = 0;
    int wrong = 0;
    for (int i = 0; i < costmap.rows(); ++i) {
      for (int j = 0; j < costmap.cols(); ++j) {
        grid_map::Position position;
        grid.getPosition(grid_map::Index(i, j), position);
        const auto in_object_frame = autoware_utils::inverse_transform_point(
          autoware_utils::create_point(position.x(), position.y(), 0.0),
          object.kinematics.initial_pose_with_covariance.pose);
        const autoware_utils::Point2d center(in_object_frame.x, in_object_frame.y);
        const double distance = boost::geometry::distance(center, edge) *
                                (boost::geometry::within(center, outline) ? -1.0 : 1.0);
        missing += costmap(i, j) < 1.0 && distance < expand_polygon_size - tolerance;
        wrong += costmap(i, j) >= 1.0 && distance > expand_polygon_size + tolerance;
      }
    }
    ASSERT_EQ(missing, 0) << "shape " << k;
    ASSERT_EQ(wrong, 0) << "shape " << k;
  }
}

// An outline that is no proper polygon: whatever it encloses, the cells near its edge belong to it,
// so the object never vanishes from the map, and nothing beside its hull does.
TEST(BrokenOutlineToCostmapTest, TheCellsNearTheEdgeAreOccupied)
{
  constexpr double expand_polygon_size = 0.3;
  constexpr double tolerance = 0.02;
  const std::vector<OutlineCase> cases{
    {"two corners swapped", {{-6.0, -0.25}, {6.0, -0.25}, {-6.0, 0.25}, {6.0, 0.25}}},
    {"crosses itself",
     {{1.126, -0.594}, {-1.633, 0.418}, {-0.516, -0.279}, {-1.746, 0.057}, {-0.899, -0.803},
      {-0.853, 0.646}}},
    {"thinner than a millimetre", {{0.0, 0.0}, {1.0, 0.0002}, {2.0, 0.0}}},
    {"on one line", {{0.0, 0.0}, {1.0, 0.0}, {3.0, 0.0}}},
    {"two points", {{-1.0, 0.0}, {1.0, 0.5}}},
    {"one point", {{0.5, 0.5}}}};
  for (const auto & outline_case : cases) {
    PredictedObject object;
    object.kinematics.initial_pose_with_covariance.pose = autoware_utils::calc_offset_pose(
      geometry_msgs::msg::Pose{}, 72865.37, 41392.39, 0.0, 0.7);
    object.classification.resize(1);
    object.classification.front().probability = 1.0;
    object.shape.type = Shape::POLYGON;
    object.shape.footprint = make_outline(outline_case.outline);
    auto objects = std::make_shared<PredictedObjects>();
    objects->objects.push_back(object);

    grid_map::GridMap grid;
    grid.setGeometry(grid_map::Length(20.0, 20.0), 0.1, grid_map::Position(72864.0, 41394.0));
    grid.add("objects", 0.0);
    const auto costmap =
      ObjectsToCostmap().makeCostmapFromObjects(grid, expand_polygon_size, 0.0, 1, objects);

    autoware_utils::LineString2d edge;
    for (const auto & [x, y] : outline_case.outline) {
      edge.emplace_back(x, y);
    }
    edge.push_back(edge.front());
    autoware_utils::Polygon2d hull;
    boost::geometry::convex_hull(edge, hull);

    int missing = 0;
    int wrong = 0;
    for (int i = 0; i < costmap.rows(); ++i) {
      for (int j = 0; j < costmap.cols(); ++j) {
        grid_map::Position position;
        grid.getPosition(grid_map::Index(i, j), position);
        const auto in_object_frame = autoware_utils::inverse_transform_point(
          autoware_utils::create_point(position.x(), position.y(), 0.0),
          object.kinematics.initial_pose_with_covariance.pose);
        const autoware_utils::Point2d center(in_object_frame.x, in_object_frame.y);
        const bool is_occupied = costmap(i, j) >= 1.0;
        missing += !is_occupied &&
                   boost::geometry::distance(center, edge) < expand_polygon_size - tolerance;
        wrong +=
          is_occupied && boost::geometry::distance(center, hull) > expand_polygon_size + tolerance &&
          boost::geometry::distance(center, edge) > expand_polygon_size + tolerance;
      }
    }
    EXPECT_EQ(missing, 0) << outline_case.name;
    EXPECT_EQ(wrong, 0) << outline_case.name;
  }
}

// an outline without points draws nothing and does no harm to the other objects
TEST_F(ObjectsToCostMapTest, TestMakeCostmapFromObjects_PolygonWithoutPoints)
{
  geometry_msgs::msg::Vector3 dimension;
  dimension.x = 5;
  dimension.y = 3;
  dimension.z = 2;
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  auto empty = get_object(pose, dimension, false);
  empty.shape.footprint.points.clear();
  const auto grid = construct_gridmap();

  auto box_only = std::make_shared<PredictedObjects>();
  box_only->objects = {get_object(pose, dimension)};
  auto both = std::make_shared<PredictedObjects>();
  both->objects = {empty, get_object(pose, dimension)};
  for (const double expand_polygon_size : {0.0, 0.3}) {
    EXPECT_EQ(
      ObjectsToCostmap().makeCostmapFromObjects(grid, expand_polygon_size, 0.0, 1, both),
      ObjectsToCostmap().makeCostmapFromObjects(grid, expand_polygon_size, 0.0, 1, box_only));
  }
}

// A person is occupied space however sure the tracker is of the class, and everything nearer than the
// person's own widening with them. The recorded boxes on the vehicle are never entirely sure (at most
// 0.999, often 0.6), and only what is certain on the map keeps the planner away.
class PersonToCostmapTest
: public ::testing::TestWithParam<std::tuple<float, uint8_t, double, uint8_t>>
{  // class probability, shape, heading, class
};

TEST_P(PersonToCostmapTest, ThePlaceIsTakenWithTheDistanceAround)
{
  const auto & [probability, shape, heading_deg, label] = GetParam();
  constexpr double expand_polygon_size = 0.3;
  constexpr double expand_person_size = 0.4;
  constexpr double tolerance = 0.02;  // [m] round corners are drawn with straight pieces

  PredictedObject person;
  person.kinematics.initial_pose_with_covariance.pose = autoware_utils::calc_offset_pose(
    geometry_msgs::msg::Pose{}, 72865.37, 41392.39, 0.0, heading_deg * M_PI / 180.0);
  person.classification.resize(2);
  person.classification.at(0).label = LABEL::CAR;
  person.classification.at(0).probability = 1.0F - probability;
  person.classification.at(1).label = label;
  person.classification.at(1).probability = probability;
  person.shape.type = shape;
  person.shape.dimensions.x = 0.9;  // as recorded
  person.shape.dimensions.y = shape == Shape::CYLINDER ? 0.9 : 0.75;
  person.shape.dimensions.z = 1.7;
  auto objects = std::make_shared<PredictedObjects>();
  objects->header.frame_id = "map";
  objects->objects.push_back(person);

  grid_map::GridMap grid;
  grid.setFrameId("map");
  grid.setGeometry(grid_map::Length(6.0, 6.0), 0.1, grid_map::Position(72865.0, 41392.0));
  grid.add("objects", 0.0);
  const auto costmap = ObjectsToCostmap().makeCostmapFromObjects(
    grid, expand_polygon_size, expand_person_size, 1, objects);

  const auto body = autoware_utils::to_polygon2d(person);
  constexpr double half_cell = 0.05;
  int missing = 0;
  int wrong = 0;
  for (int i = 0; i < costmap.rows(); ++i) {
    for (int j = 0; j < costmap.cols(); ++j) {
      grid_map::Position position;
      grid.getPosition(grid_map::Index(i, j), position);
      const double distance =  // 0 inside
        boost::geometry::distance(autoware_utils::Point2d(position.x(), position.y()), body);
      missing += costmap(i, j) < 1.0 && distance < expand_person_size + half_cell - tolerance;
      wrong += costmap(i, j) > 0.0 && distance > expand_person_size + half_cell + tolerance;
    }
  }
  EXPECT_EQ(missing, 0) << "cells too near to the person that are free on the map";
  EXPECT_EQ(wrong, 0) << "cells far enough from the person that are not free on the map";
}

// a parked truck that the tracker calls a person for a moment (recorded: 6.6 m long, 0.39 sure) is
// treated as the truck it is
TEST_F(ObjectsToCostMapTest, TestMakeCostmapFromObjects_VehicleCalledAPerson)
{
  geometry_msgs::msg::Vector3 dimension;
  dimension.x = 6.6;
  dimension.y = 2.5;
  dimension.z = 2.9;
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  auto truck = get_object(pose, dimension);
  truck.classification.front().label = LABEL::TRUCK;
  truck.classification.front().probability = 0.39;
  auto person = truck;
  person.classification.front().label = LABEL::PEDESTRIAN;
  auto as_truck = std::make_shared<PredictedObjects>();
  as_truck->objects = {truck};
  auto as_person = std::make_shared<PredictedObjects>();
  as_person->objects = {person};
  const auto grid = construct_gridmap();
  EXPECT_EQ(
    ObjectsToCostmap().makeCostmapFromObjects(grid, 0.3, 0.4, 1, as_person),
    ObjectsToCostmap().makeCostmapFromObjects(grid, 0.3, 0.4, 1, as_truck));
}

INSTANTIATE_TEST_SUITE_P(
  AsTheTrackerReportsThem, PersonToCostmapTest,
  ::testing::Combine(
    ::testing::Values(0.51F, 0.6F, 0.999F, 1.0F),
    ::testing::Values(Shape::BOUNDING_BOX, Shape::CYLINDER), ::testing::Values(0.0, 30.0, -150.4),
    ::testing::Values(LABEL::PEDESTRIAN, LABEL::BICYCLE, LABEL::MOTORCYCLE)));
}  // namespace autoware::costmap_generator
