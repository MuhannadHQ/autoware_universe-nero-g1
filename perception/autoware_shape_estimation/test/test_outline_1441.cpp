// Copyright 2026 Nero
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

// 30 Dec 2026, 14:41: on the way out of its parking space the vehicle stopped ten times, because
// the wall behind it had one point of its own rear edge in its outline, which so reached the
// vehicle. The points are recorded ones.

#include "autoware/shape_estimation/outline_without_own_vehicle.hpp"
#include "autoware/shape_estimation/shape_estimator.hpp"

#include <autoware_utils/geometry/boost_polygon_utils.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>

#include <boost/geometry.hpp>

#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>

namespace
{
using autoware::shape_estimation::ClusterPoints;
using autoware::shape_estimation::fit_without_own_vehicle;
using autoware_utils::Polygon2d;
using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

// the outline is drawn as in the vehicle: its value of the switch, read once by the library at the
// first shape
const int as_in_the_vehicle = setenv("NERO_SHAPE_UNKNOWN_CHI", "0.8,0.5,0.02,1500,0.05,0,1.2", 1);

std::map<std::string, ClusterPoints> sweeps()
{
  std::map<std::string, ClusterPoints> output;
  std::ifstream file(std::string(TEST_DATA_DIR) + "/own_rear_edge_1441.txt");
  std::string line;
  ClusterPoints * points = nullptr;
  while (std::getline(file, line)) {
    if (line.empty() || line.front() == '#') continue;
    std::istringstream words(line);
    if (line.rfind("sweep ", 0) == 0) {
      std::string name;
      words >> name >> name;
      points = &output[name];
      continue;
    }
    float x, y, z;
    int own;
    words >> x >> y >> z >> own;
    const pcl::PointXYZ point(x / 100.0F, y / 100.0F, z / 100.0F);
    points->all.push_back(point);
    if (!own) points->not_own.push_back(point);
  }
  return output;
}

// how far the outline is from the body of the vehicle
double distanceToVehicle(
  const std::function<bool(const std::function<bool(const PointCloud &)> &)> & fit)
{
  autoware::shape_estimation::ShapeEstimator estimator(true, true);
  autoware_perception_msgs::msg::DetectedObject object;
  EXPECT_TRUE(fit([&](const PointCloud & cloud) {
    return estimator.estimateShapeAndPose(
      autoware_perception_msgs::msg::ObjectClassification::UNKNOWN, cloud, boost::none, boost::none,
      boost::none, object.shape, object.kinematics.pose_with_covariance.pose);
  }));
  auto outline = autoware_utils::to_polygon2d(object);
  boost::geometry::correct(outline);
  Polygon2d body;
  boost::geometry::read_wkt(
    "POLYGON((-0.35 -0.4105,-0.35 0.4105,1.25 0.4105,1.25 -0.4105,-0.35 -0.4105))", body);
  boost::geometry::correct(body);
  return boost::geometry::distance(outline, body);
}
}  // namespace

TEST(Outline1441, TheWallNoLongerReachesTheVehicle)
{
  ASSERT_EQ(as_in_the_vehicle, 0);
  const auto recorded = sweeps();
  ASSERT_EQ(recorded.size(), 13U);
  for (const auto & [name, points] : recorded) {
    ASSERT_EQ(points.all.size(), points.not_own.size() + 1) << name;
    // as it was: with its own point the outline is at the body
    EXPECT_LT(distanceToVehicle([&](const auto & fit) { return fit(points.all); }), 0.05) << name;
    const double distance =
      distanceToVehicle([&](const auto & fit) { return fit_without_own_vehicle(points, fit); });
    if (name == "144107_90") {
      // here an unmarked point lies at the body as well: that one counts, the outline still touches
      EXPECT_LT(distance, 0.05) << name;
    } else {
      EXPECT_GT(distance, 0.18) << name;
    }
  }
}
