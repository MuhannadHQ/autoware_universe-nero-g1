// Copyright 2026 TIER IV, Inc.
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

// Outlines nobody recognised keep their number while another part of them is seen, and what stands or walks
// beside a long one keeps its own.

#include "autoware/multi_object_tracker/types.hpp"
#include "autoware/multi_object_tracker/uncertainty/uncertainty_processor.hpp"
#include "processor/processor.hpp"
#include "test_bench.hpp"

#include <autoware_utils_geometry/boost_geometry.hpp>
#include <autoware_utils_geometry/boost_polygon_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <boost/geometry.hpp>

#include <gtest/gtest.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace
{
namespace mot = autoware::multi_object_tracker;
using Corners = std::vector<std::pair<double, double>>;  // in the map

struct Thing
{
  double x{0.0}, y{0.0}, yaw{0.0};  // the pose the clustering gave it
  Corners corners;   // relative to that pose
  bool recognised{false};  // a pedestrian, as a box of the size of the corners
};

Corners inMap(const Thing & thing)
{
  Corners corners;
  const double c = std::cos(thing.yaw);
  const double s = std::sin(thing.yaw);
  for (const auto & [x, y] : thing.corners) {
    corners.emplace_back(thing.x + c * x - s * y, thing.y + s * x + c * y);
  }
  return corners;
}

// A cluster with these corners in the map and its middle at (x, y)
Thing cluster(const double x, const double y, const Corners & corners_in_map)
{
  Thing thing{x, y, 0.0, {}, false};
  for (const auto & [cx, cy] : corners_in_map) thing.corners.emplace_back(cx - x, cy - y);
  return thing;
}

Thing square(const double x, const double y, const double half)
{
  return cluster(
    x, y, {{x + half, y + half}, {x - half, y + half}, {x - half, y - half}, {x + half, y - half}});
}

// A thin wall with a bend, as the lidar sees one: up along its front and back along its rear. Seen from from_x
// to to_x; the middle is that of its points, so it moves with the part that is seen more densely.
Thing bentWall(const double from_x, const double to_x, const double middle_x)
{
  const auto front = [](const double x) { return x < 10.0 ? 0.0 : 0.35 * (x - 10.0); };
  Corners corners;
  for (double x = from_x; x <= to_x + 1e-6; x += 0.5) corners.emplace_back(x, front(x));
  for (double x = to_x; x >= from_x - 1e-6; x -= 0.5) corners.emplace_back(x, front(x) + 0.15);
  return cluster(middle_x, front(middle_x) + 0.07, corners);
}

class UnknownOutlineTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    mot::TrackerConfigs trackers;
    trackers.polygon_tracker.enable_velocity_estimation = true;
    trackers.polygon_tracker.enable_motion_output[mot::classes::Label::UNKNOWN] = true;
    channels_ = createInputChannelsConfig();
    channels_.front().trust_existence_probability = false;
    processor_ = std::make_unique<mot::TrackerProcessor>(
      trackers, createTrackerCreationConfig(), createTrackerAssociationConfig(),
      createTrackerOverlapManagerConfig(), channels_, rclcpp::get_logger("test"),
      std::make_shared<rclcpp::Clock>(RCL_ROS_TIME));
  }

  // One cloud, 0.1 s after the last. Returns the number each thing was given
  std::vector<std::string> see(const std::vector<Thing> & things)
  {
    time_ += rclcpp::Duration::from_seconds(0.1);
    autoware_perception_msgs::msg::DetectedObjects objects;
    objects.header.stamp = time_;
    objects.header.frame_id = "map";
    for (const auto & thing : things) {
      autoware_perception_msgs::msg::DetectedObject object;
      object.existence_probability = 0.5F;
      object.classification.resize(1);
      object.classification.front().label =
        thing.recognised ? autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN
                         : autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
      object.classification.front().probability = 1.0F;
      auto & pose = object.kinematics.pose_with_covariance.pose;
      pose.position.x = thing.x;
      pose.position.y = thing.y;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, thing.yaw);
      pose.orientation.x = q.x();
      pose.orientation.y = q.y();
      pose.orientation.z = q.z();
      pose.orientation.w = q.w();
      object.shape.type = autoware_perception_msgs::msg::Shape::POLYGON;
      object.shape.dimensions.z = 1.0;
      for (const auto & [x, y] : thing.corners) {
        geometry_msgs::msg::Point32 point;
        point.x = static_cast<float>(x);
        point.y = static_cast<float>(y);
        object.shape.footprint.points.push_back(point);
      }
      if (thing.recognised) {
        object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
        object.shape.dimensions.x = object.shape.dimensions.y = 2.0 * std::abs(thing.corners[0].first);
        object.shape.footprint.points.clear();
      }
      objects.objects.push_back(object);
    }
    auto list = mot::uncertainty::modelUncertainty(mot::types::toDynamicObjectList(objects, 0));
    list.buildUuidIndex();

    // the order of the node
    const auto association = processor_->associate(list);
    const mot::types::AssociatedObjects associated{list, association};
    processor_->predictTrackers(time_);
    processor_->update(associated);
    processor_->prune(time_);
    const size_t before = processor_->getListTracker().size();
    processor_->spawn(associated);

    std::vector<std::string> numbers;
    auto next = processor_->getListTracker().begin();
    std::advance(next, before);  // the new ones are at the end, in the order of their things
    for (const auto & object : list.objects) {
      const auto taken = association.measurement_to_tracker.find(object.uuid);
      if (taken == association.measurement_to_tracker.end()) {
        numbers.push_back((*next++)->getUuidString());
        continue;
      }
      for (const auto & tracker : processor_->getListTracker()) {
        if (tracker->getUUID() == taken->second) numbers.push_back(tracker->getUuidString());
      }
    }
    return numbers;
  }

  // How far the place the list gives for the nearest person named lies from (x, y), if it names one
  std::optional<double> offFromThePerson(const double x, const double y) const
  {
    autoware_perception_msgs::msg::TrackedObjects objects;
    processor_->getTrackedObjects(time_, objects);
    std::optional<double> off;
    for (const auto & object : objects.objects) {
      const auto named = std::max_element(
        object.classification.begin(), object.classification.end(),
        [](const auto & a, const auto & b) { return a.probability < b.probability; });
      if (
        named == object.classification.end() ||
        named->label != autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN) {
        continue;
      }
      const auto & p = object.kinematics.pose_with_covariance.pose.position;
      const double distance = std::hypot(p.x - x, p.y - y);
      off = off ? std::min(*off, distance) : distance;
    }
    return off;
  }

  // The highest speed in the list the others get
  double fastest() const
  {
    autoware_perception_msgs::msg::TrackedObjects objects;
    processor_->getTrackedObjects(time_, objects);
    double speed = 0.0;
    for (const auto & object : objects.objects) {
      const auto & v = object.kinematics.twist_with_covariance.twist.linear;
      speed = std::max(speed, std::hypot(v.x, v.y));
    }
    return speed;
  }

  // The numbers the barrier of a recording had, cloud by cloud: the longest thing over the middle of its line.
  // Another wall of its length stands near it.
  std::vector<std::string> numbersOfTheBarrier(const std::string & file)
  {
    std::ifstream in(std::string(_SRC_RESOURCES_DIR_PATH) + file);
    EXPECT_TRUE(in.good()) << file;
    std::vector<std::vector<Thing>> clouds;
    for (std::string line; std::getline(in, line);) {
      std::istringstream words(line);
      std::string kind;
      words >> kind;
      if (kind == "cloud") {
        clouds.emplace_back();
        continue;
      }
      Thing thing;
      int n = 0;
      words >> thing.x >> thing.y >> thing.yaw >> n;
      thing.corners.resize(n);
      for (auto & [x, y] : thing.corners) words >> x >> y;
      clouds.back().push_back(thing);
    }
    std::vector<std::string> numbers;
    for (const auto & things : clouds) {
      const auto given = see(things);
      double longest = 8.0;  // [m]
      std::optional<size_t> it;
      for (size_t i = 0; i < things.size(); ++i) {
        autoware_utils_geometry::Polygon2d outline;
        double from = std::numeric_limits<double>::max();
        double to = std::numeric_limits<double>::lowest();
        for (const auto & [x, y] : inMap(things[i])) {
          outline.outer().emplace_back(x, y);
          from = std::min(from, x);
          to = std::max(to, x);
        }
        boost::geometry::correct(outline);
        const autoware_utils_geometry::Point2d middle_of_the_line(1.25, 1.8);
        if (boost::geometry::distance(middle_of_the_line, outline) > 0.5) continue;
        const double length = to - from;
        if (length > longest) {
          longest = length;
          it = i;
        }
      }
      if (it) numbers.push_back(given[*it]);
    }
    return numbers;
  }

  static size_t different(const std::vector<std::string> & numbers)
  {
    return std::set<std::string>(numbers.begin(), numbers.end()).size();
  }

  std::vector<mot::types::InputChannel> channels_;
  std::unique_ptr<mot::TrackerProcessor> processor_;
  rclcpp::Time time_{1000000000LL, RCL_ROS_TIME};
};

// 28 Dec 2026, 16:45: the 20 m barrier, two stretches in which the car gave it a new number again and again
TEST_F(UnknownOutlineTest, RecordedBarrierKeepsItsNumberFirstStretch)
{
  const auto numbers = numbersOfTheBarrier("barrier_a.txt");
  ASSERT_GE(numbers.size(), 20U);
  EXPECT_EQ(different(numbers), 1U);
}

TEST_F(UnknownOutlineTest, RecordedBarrierKeepsItsNumberSecondStretch)
{
  const auto numbers = numbersOfTheBarrier("barrier_b.txt");
  ASSERT_GE(numbers.size(), 14U);
  EXPECT_EQ(different(numbers), 1U);
}

// The seen part changes at both ends and the middle jumps by up to 6 m: one number, no speed
TEST_F(UnknownOutlineTest, WallKeepsItsNumberAndGetsNoSpeed)
{
  const std::vector<Thing> looks{
    bentWall(0.0, 20.0, 9.0), bentWall(0.0, 16.0, 6.0), bentWall(2.0, 20.0, 12.0)};
  std::vector<std::string> numbers;
  double speed = 0.0;
  for (int i = 0; i < 30; ++i) {
    numbers.push_back(see({looks[i % 3]}).front());
    if (i >= 5) speed = std::max(speed, fastest());
  }
  EXPECT_EQ(different(numbers), 1U);
  EXPECT_LT(speed, 3.0);  // below this the car's list says 0 (its rule for unrecognised movers)
}

// Somebody 0.75 m beside the wall; nearer, and the clustering makes them one with it. They stand, then walk along it.
TEST_F(UnknownOutlineTest, SomebodyBesideTheWallKeepsTheirNumber)
{
  std::vector<std::string> wall, person;
  for (int i = 0; i < 40; ++i) {
    const double x = i < 15 ? 3.0 : 3.0 + 0.15 * (i - 15);
    const auto look = i % 3 == 0   ? bentWall(0.0, 20.0, 9.0)
                      : i % 3 == 1 ? bentWall(0.0, 16.0, 6.0)
                                   : bentWall(2.0, 20.0, 12.0);
    const auto numbers = see({look, square(x, -0.75 - 0.25, 0.25)});
    wall.push_back(numbers[0]);
    person.push_back(numbers[1]);
  }
  EXPECT_EQ(different(wall), 1U);
  EXPECT_EQ(different(person), 1U);
  EXPECT_NE(wall.back(), person.back());
}

// The same while the wall is not seen for some clouds: the person keeps their number, and the wall finds its own again
TEST_F(UnknownOutlineTest, SomebodyBesideAWallThatIsNotSeenKeepsTheirNumber)
{
  std::vector<std::string> wall, person;
  for (int i = 0; i < 30; ++i) {
    const auto somebody = square(14.0, -0.75 - 0.25, 0.25);
    if (i == 15 || i == 16) {
      person.push_back(see({somebody}).front());
      continue;
    }
    const auto numbers = see({bentWall(0.0, 20.0, i % 2 ? 9.0 : 6.0), somebody});
    wall.push_back(numbers[0]);
    person.push_back(numbers[1]);
  }
  EXPECT_EQ(different(person), 1U);
  EXPECT_EQ(different(wall), 1U);
}

// Somebody appears beside the far end in the very cloud in which the wall is not seen: a new number, not the wall's
TEST_F(UnknownOutlineTest, SomebodyNewDoesNotTakeTheNumberOfAWallThatIsNotSeen)
{
  std::string wall;
  for (int i = 0; i < 15; ++i) wall = see({bentWall(0.0, 20.0, i % 2 ? 9.0 : 7.0)}).front();
  EXPECT_NE(see({square(1.0, -0.75 - 0.25, 0.25)}).front(), wall);
}

// Somebody so close to the wall that the outlines cannot tell them apart, in the one cloud in which the wall is not
// seen. Whatever number that cloud gave them: as soon as they are recognised they have one of their own.
TEST_F(UnknownOutlineTest, SomebodyRecognisedAtTheWallHasTheirOwnNumberAtOnce)
{
  std::string wall;
  for (int i = 0; i < 15; ++i) wall = see({bentWall(0.0, 20.0, i % 2 ? 9.0 : 7.0)}).front();
  auto person = square(5.0, -0.2 - 0.25, 0.25);
  const auto unrecognised = see({person}).front();
  person.recognised = true;
  const auto numbers = see({bentWall(0.0, 20.0, 9.0), person});
  std::cout << "in the cloud without the wall the person " << (unrecognised == wall ? "had" : "did not have")
            << " its number; in the next cloud the wall " << (numbers[0] == wall ? "has" : "does not have")
            << " its old number" << std::endl;
  EXPECT_NE(numbers[1], wall);
  EXPECT_NE(numbers[1], numbers[0]);
}

// Somebody steps up to the wall, is one cluster with it for a while, and leaves again
TEST_F(UnknownOutlineTest, SomebodyWhoTouchesTheWallDoesNotTakeItsNumber)
{
  const auto joined = [](const double y) {
    auto corners = inMap(bentWall(0.0, 20.0, 9.0));
    corners.insert(corners.begin() + 7, {{3.0, y}, {3.4, y}});  // on the front, between 3.0 and 3.5
    return cluster(8.5, 0.05, corners);
  };
  std::vector<std::string> wall;
  std::string person;
  for (int i = 0; i < 12; ++i) {
    const auto numbers = see({bentWall(0.0, 20.0, i % 2 ? 9.0 : 7.0), square(3.2, -1.0, 0.25)});
    wall.push_back(numbers[0]);
    person = numbers[1];
  }
  for (int i = 0; i < 5; ++i) wall.push_back(see({joined(-0.5)}).front());
  const auto numbers = see({bentWall(0.0, 20.0, 9.0), square(3.2, -1.0, 0.25)});
  wall.push_back(numbers[0]);
  EXPECT_EQ(different(wall), 1U);
  EXPECT_NE(wall.back(), person);
  EXPECT_NE(numbers[1], wall.back());
}

// Two walls side by side, the gap a little wider than what the clustering joins, stay two
TEST_F(UnknownOutlineTest, TwoWallsSideBySideStayTwo)
{
  const auto moved = [](Thing wall) {
    wall.y += 0.95;  // 0.15 m of wall and 0.8 m of gap
    return wall;
  };
  std::vector<std::string> first, second;
  for (int i = 0; i < 30; ++i) {
    const auto numbers = see(
      {bentWall(0.0, i % 2 ? 20.0 : 16.0, i % 2 ? 11.0 : 7.0),
       moved(bentWall(i % 3 ? 0.0 : 3.0, 20.0, i % 3 ? 9.0 : 13.0))});
    first.push_back(numbers[0]);
    second.push_back(numbers[1]);
  }
  EXPECT_EQ(different(first), 1U);
  EXPECT_EQ(different(second), 1U);
  EXPECT_NE(first.back(), second.back());
}

// Somebody named has stood beside the wall and sets off at 1.2 m/s. From then on only every second cloud names them,
// the others have a cluster without a name, and the wall is seen in one, in two or in no cluster. Whatever number
// that cluster gets, it is none the person's track could have used (a cluster has no length and width to compare with
// a person's), so the track is as far behind as before: up to 0.59 m away from the wall, 0.26 m along it.
TEST_F(UnknownOutlineTest, SomebodyNamedWhoWalksOffFromTheWallIsNotFartherBehind)
{
  for (const int wall_clusters : {1, 2, 0}) {
    for (const double at : {1.0, 8.0, 17.0}) {
      for (const bool along : {false, true}) {
        SetUp();
        double x = at;
        double y = (at < 10.0 ? 0.0 : 0.35 * (at - 10.0)) - 0.75 - 0.25;
        double most = 0.0;
        for (int i = 0; i < 35; ++i) {
          const bool walks = i >= 20;
          if (walks) (along ? x : y) += along ? 0.12 : -0.12;
          auto person = square(x, y, 0.25);
          person.recognised = !walks || i % 2 == 0;
          std::vector<Thing> things{person};
          if (!walks || wall_clusters == 1) {
            things.push_back(bentWall(0.0, 20.0, i % 2 ? 9.0 : 7.0));
          } else if (wall_clusters == 2) {
            things.push_back(bentWall(0.0, at - 1.0, 0.5 * at));
            things.push_back(bentWall(at + 1.0, 20.0, 0.5 * at + 10.0));
          }
          see(things);
          most = std::max(most, offFromThePerson(x, y).value_or(0.0));
        }
        EXPECT_LT(most, along ? 0.26 : 0.59) << wall_clusters << " clusters, person at " << at;
        EXPECT_GT(most, 0.0);  // somebody was named
      }
    }
  }
}

// Something short that moves is matched where the filter carries it, as before
TEST_F(UnknownOutlineTest, SomethingShortThatMovesKeepsItsNumber)
{
  std::vector<std::string> numbers;
  for (int i = 0; i < 40; ++i) numbers.push_back(see({square(0.8 * i, 0.0, 0.5)}).front());
  EXPECT_EQ(different(numbers), 1U);
}


// What splits off an outline that is on the list is no new thing: its matter has been measured as often as the
// outline it was a part of. With the car's setting: something nobody recognised is listed from its 5th measurement.
class SplitOutlineTest : public UnknownOutlineTest
{
protected:
  void SetUp() override
  {
    setenv("NERO_MOT_UNKNOWN_CONFIRM", "5", 1);
    UnknownOutlineTest::SetUp();
  }
  void TearDown() override { unsetenv("NERO_MOT_UNKNOWN_CONFIRM"); }

  static std::string hex(const unique_identifier_msgs::msg::UUID & id)
  {
    std::ostringstream text;
    for (const int byte : id.uuid) text << std::hex << std::setw(2) << std::setfill('0') << byte;
    return text.str();
  }

  // The entry of the list whose outline or box has this place in it: its number and whether it is a person
  struct Entry
  {
    std::string number;
    bool person;
    double speed;
  };
  std::optional<Entry> listedAt(const double x, const double y) const
  {
    autoware_perception_msgs::msg::TrackedObjects objects;
    processor_->getTrackedObjects(time_, objects);
    std::optional<Entry> entry;
    double smallest = std::numeric_limits<double>::max();
    for (const auto & object : objects.objects) {
      const auto outline = autoware_utils_geometry::to_polygon2d(
        object.kinematics.pose_with_covariance.pose, object.shape);
      const double area = boost::geometry::area(outline);
      if (
        area > smallest ||
        !boost::geometry::covered_by(autoware_utils_geometry::Point2d(x, y), outline)) {
        continue;
      }
      smallest = area;
      const auto named = std::max_element(
        object.classification.begin(), object.classification.end(),
        [](const auto & a, const auto & b) { return a.probability < b.probability; });
      const auto & v = object.kinematics.twist_with_covariance.twist.linear;
      entry = Entry{
        hex(object.object_id),
        named->label == autoware_perception_msgs::msg::ObjectClassification::PEDESTRIAN,
        std::hypot(v.x, v.y)};
    }
    return entry;
  }

  // A wall along x from 0 to 8 m with a block at its end, 0.1 m of gap between them
  static Thing wall() { return cluster(4.0, 0.15, {{0.0, 0.0}, {8.0, 0.0}, {8.0, 0.3}, {0.0, 0.3}}); }
  static Thing block() { return square(8.45, 0.15, 0.35); }
  static Thing wallAndBlock()
  {
    return cluster(
      4.4, 0.15,
      {{0.0, 0.0}, {8.1, -0.2}, {8.8, -0.2}, {8.8, 0.5}, {8.1, 0.5}, {0.0, 0.3}});
  }
};

// 28 Dec 2026, 16:45, the block at the end of the wall: one outline in one cloud, two in the next. It was off the list
// for 0.3 to 0.7 s, 16 times in 9 of 17 drives, with the robot 2 to 11 m away
TEST_F(SplitOutlineTest, WhatSplitsOffAListedOutlineIsListedAtOnce)
{
  for (int i = 0; i < 10; ++i) see({wallAndBlock()});
  ASSERT_TRUE(listedAt(8.45, 0.15));
  for (int i = 0; i < 8; ++i) {
    see({wall(), block()});
    EXPECT_TRUE(listedAt(8.45, 0.15)) << "the block, cloud " << i + 1 << " after the split";
    EXPECT_TRUE(listedAt(2.0, 0.15)) << "the wall, cloud " << i + 1 << " after the split";
  }
  // one again for longer than a number lives that nothing measures, and two again
  for (int i = 0; i < 15; ++i) {
    see({wallAndBlock()});
    EXPECT_TRUE(listedAt(8.45, 0.15)) << "joined, cloud " << i + 1;
  }
  see({wall(), block()});
  EXPECT_TRUE(listedAt(8.45, 0.15)) << "the second split";
}

// A piece of a piece is the same matter still
TEST_F(SplitOutlineTest, WhatSplitsOffAPieceIsListedAtOnce)
{
  for (int i = 0; i < 10; ++i) see({wallAndBlock()});
  see({wall(), block()});
  see({wall(), square(8.28, 0.15, 0.15), square(8.65, 0.15, 0.14)});
  EXPECT_TRUE(listedAt(8.28, 0.15));
  EXPECT_TRUE(listedAt(8.65, 0.15));
}

// It has a number of its own and nothing else of the wall's: no speed, not the wall's number
TEST_F(SplitOutlineTest, WhatSplitsOffHasItsOwnNumberAndNoSpeed)
{
  std::string wall_number;
  for (int i = 0; i < 10; ++i) wall_number = see({wallAndBlock()}).front();
  see({wall(), block()});
  const auto piece = listedAt(8.45, 0.15);
  const auto rest = listedAt(2.0, 0.15);
  ASSERT_TRUE(piece && rest);
  EXPECT_NE(piece->number, rest->number);
  EXPECT_EQ(rest->number, wall_number);
  EXPECT_EQ(piece->speed, 0.0);
}

// What is really new waits for its 5th measurement as before: beside the wall, and also where only the smaller part
// of it lies in the wall's outline
TEST_F(SplitOutlineTest, WhatIsNewIsListedFromItsFifthMeasurement)
{
  for (const double y : {-2.0, -0.1}) {  // 2 m beside; 0.2 of its 0.5 m in the outline of the wall
    SetUp();
    for (int i = 0; i < 10; ++i) see({wall()});
    for (int i = 1; i <= 5; ++i) {
      see({wall(), square(3.0, y - 0.05, 0.25)});
      EXPECT_EQ(listedAt(3.0, y - 0.25).has_value(), i >= 5) << "at " << y << ", measurement " << i;
    }
  }
}

// An outline that is not on the list itself has nothing to hand on
TEST_F(SplitOutlineTest, WhatSplitsOffAnOutlineThatIsNotListedWaitsToo)
{
  for (int i = 0; i < 3; ++i) see({wallAndBlock()});
  ASSERT_FALSE(listedAt(8.45, 0.15));
  see({wall(), block()});
  EXPECT_FALSE(listedAt(8.45, 0.15));
}

// A piece that nothing measures any more goes from the list as fast as a thing that was there from the beginning
TEST_F(SplitOutlineTest, APieceThatIsGoneLeavesTheListLikeEverythingElse)
{
  const auto lists_after_the_last_measurement = [this](const bool piece) {
    SetUp();
    for (int i = 0; i < 10; ++i) {
      piece ? see({wallAndBlock()}) : see({wall(), block()});
    }
    see({wall(), block()});
    int lists = 0;
    for (int i = 0; i < 12; ++i) {
      see({wall()});
      lists += listedAt(8.45, 0.15).has_value();
    }
    return lists;
  };
  EXPECT_LE(lists_after_the_last_measurement(true), lists_after_the_last_measurement(false));
}

// Somebody who steps out from beside the wall, named by the detector: listed with the name and a number of their own in
// the same cloud as somebody who is alone, whether the wall's outline had them in it or not
TEST_F(SplitOutlineTest, SomebodyNamedAtTheWallIsListedAsSoonAsSomebodyAlone)
{
  const auto cloud_in_which_named = [this](const bool at_a_wall) {
    SetUp();
    std::string wall_number;
    for (int i = 0; i < 10; ++i) {
      if (at_a_wall) wall_number = see({wallAndBlock()}).front();
      else see({square(0.0, 10.0, 0.5)});
    }
    auto person = block();
    for (int i = 1; i <= 10; ++i) {
      person.y -= 0.12;
      person.recognised = true;
      at_a_wall ? see({wall(), person}) : see({square(0.0, 10.0, 0.5), person});
      const auto entry = listedAt(person.x, person.y);
      if (entry && entry->person) {
        EXPECT_NE(entry->number, wall_number);
        return i;
      }
    }
    return 99;
  };
  EXPECT_LE(cloud_in_which_named(false), 10);
  EXPECT_EQ(cloud_in_which_named(true), cloud_in_which_named(false));
}

// The same person, without a name in their first three clouds: listed at once, and with the name as soon as somebody
// whom no outline had in it
TEST_F(SplitOutlineTest, SomebodyNamedLateIsNotKeptWithoutTheName)
{
  const auto cloud_in_which_named = [this](const bool at_a_wall) {
    SetUp();
    for (int i = 0; i < 10; ++i) at_a_wall ? see({wallAndBlock()}) : see({square(0.0, 10.0, 0.5)});
    auto person = block();
    for (int i = 1; i <= 12; ++i) {
      person.y -= 0.12;
      person.recognised = i > 3;
      at_a_wall ? see({wall(), person}) : see({square(0.0, 10.0, 0.5), person});
      if (at_a_wall && i == 1) {
        EXPECT_TRUE(listedAt(person.x, person.y));
      }
      const auto off = offFromThePerson(person.x, person.y);
      if (off && *off < 0.5) return i;
    }
    return 99;
  };
  EXPECT_LE(cloud_in_which_named(false), 12);
  EXPECT_EQ(cloud_in_which_named(true), cloud_in_which_named(false));
}

// Somebody stands at the wall and is a part of its outline in every second cloud in which the detector does not name
// them: 12 clouds with the name, 8 without, again and again. Their track fades meanwhile and lives on the pieces at their
// place that it takes in, so those have to stay theirs: 4 lists without the name in a row, as before a piece took over
// the count of the wall. "Slower beside people" lets go after 5.
TEST_F(SplitOutlineTest, SomebodyWhoseNamingBreaksOffAtTheWallKeepsTheNameAsLongAsBefore)
{
  const auto person = [](const bool recognised) {
    auto thing = square(8.45, 0.15, 0.25);
    thing.recognised = recognised;
    return thing;
  };
  for (int i = 0; i < 10; ++i) see({wallAndBlock()});
  bool named_before = false;
  int without = 0;
  int longest = 0;
  for (int i = 0; i < 100; ++i) {
    const bool recognised = i % 20 < 12;
    if (!recognised && i % 2 == 1) {
      see({wallAndBlock()});
    } else {
      see({wall(), person(recognised)});
    }
    const auto off = offFromThePerson(8.45, 0.15);
    const bool named = off && *off < 0.8;
    named_before = named_before || named;
    without = named || !named_before ? 0 : without + 1;
    longest = std::max(longest, without);
  }
  EXPECT_TRUE(named_before);
  EXPECT_LE(longest, 4);
}

}  // namespace
