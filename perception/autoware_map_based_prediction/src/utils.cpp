// Copyright 2024 TIER IV, inc.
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

#include "map_based_prediction/utils.hpp"

#include <cstdlib>  // NERO_MBP_LANELET_FAST
#include <limits>   // NERO_MBP_LANELET_FAST

#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <lanelet2_core/Forward.h>
#include <lanelet2_core/LaneletMap.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <optional>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::map_based_prediction
{
namespace utils
{
// NERO_MBP_LANELET_FAST (defined below)
bool nero_lanelet_fast();
double nero_lanelet_angle(const lanelet::ConstLanelet & lanelet, const geometry_msgs::msg::Point & search_point);


/**
 * @brief calc absolute normalized yaw difference between lanelet and object
 *
 * @param object
 * @param lanelet
 * @return double
 */
double calcAbsYawDiffBetweenLaneletAndObject(
  const TrackedObject & object, const lanelet::ConstLanelet & lanelet)
{
  const double object_yaw = tf2::getYaw(object.kinematics.pose_with_covariance.pose.orientation);
  const double lane_yaw =
    lanelet::utils::getLaneletAngle(lanelet, object.kinematics.pose_with_covariance.pose.position);
  const double delta_yaw = object_yaw - lane_yaw;
  const double normalized_delta_yaw = autoware_utils::normalize_radian(delta_yaw);
  const double abs_norm_delta = std::fabs(normalized_delta_yaw);
  return abs_norm_delta;
}

bool withinRoadLanelet(
  const TrackedObject & object,
  const std::vector<std::pair<double, lanelet::Lanelet>> & surrounding_lanelets_with_dist,
  const bool use_yaw_information)
{
  for (const auto & [dist, lanelet] : surrounding_lanelets_with_dist) {
    if (lanelet.hasAttribute(lanelet::AttributeName::Subtype)) {
      lanelet::Attribute attr = lanelet.attribute(lanelet::AttributeName::Subtype);
      if (
        attr.value() == lanelet::AttributeValueString::Crosswalk ||
        attr.value() == lanelet::AttributeValueString::Walkway) {
        continue;
      }
    }

    constexpr float yaw_threshold = 0.6;
    bool within_lanelet = std::abs(dist) < 1e-5;
    if (use_yaw_information) {
      within_lanelet =
        within_lanelet && calcAbsYawDiffBetweenLaneletAndObject(object, lanelet) < yaw_threshold;
    }
    if (within_lanelet) {
      return true;
    }
  }

  return false;
}

bool withinRoadLanelet(
  const TrackedObject & object, const lanelet::LaneletMapPtr & lanelet_map_ptr,
  const bool use_yaw_information)
{
  const auto & obj_pos = object.kinematics.pose_with_covariance.pose.position;
  lanelet::BasicPoint2d search_point(obj_pos.x, obj_pos.y);
  // nearest lanelet
  constexpr double search_radius = 10.0;  // [m]
  const auto surrounding_lanelets_with_dist =
    lanelet::geometry::findWithin2d(lanelet_map_ptr->laneletLayer, search_point, search_radius);

  return withinRoadLanelet(object, surrounding_lanelets_with_dist, use_yaw_information);
}

/**
 * @brief change label for prediction
 *
 * @param label
 * @return ObjectClassification::_label_type
 */
ObjectClassification::_label_type changeLabelForPrediction(
  const ObjectClassification::_label_type & label, const TrackedObject & object,
  const lanelet::LaneletMapPtr & lanelet_map_ptr_)
{
  // for car like vehicle do not change labels
  switch (label) {
    case ObjectClassification::CAR:
    case ObjectClassification::BUS:
    case ObjectClassification::TRUCK:
    case ObjectClassification::TRAILER:
    case ObjectClassification::UNKNOWN:
      return label;

    case ObjectClassification::MOTORCYCLE:
    case ObjectClassification::BICYCLE: {  // if object is within road lanelet and satisfies yaw
                                           // constraints
      const bool within_road_lanelet = withinRoadLanelet(object, lanelet_map_ptr_, true);
      // if the object is within lanelet, do the same estimation with vehicle
      if (within_road_lanelet) return ObjectClassification::MOTORCYCLE;

      constexpr float high_speed_threshold =
        autoware_utils::kmph2mps(25.0);  // High speed bicycle 25 km/h
      // calc abs speed from x and y velocity
      const double abs_speed = std::hypot(
        object.kinematics.twist_with_covariance.twist.linear.x,
        object.kinematics.twist_with_covariance.twist.linear.y);
      const bool high_speed_object = abs_speed > high_speed_threshold;
      // high speed object outside road lanelet will move like unknown object
      // return ObjectClassification::UNKNOWN; // temporary disabled
      if (high_speed_object) return label;  // Do nothing for now
      return ObjectClassification::BICYCLE;
    }

    case ObjectClassification::PEDESTRIAN: {
      const float max_velocity_for_human_mps =
        autoware_utils::kmph2mps(25.0);  // Max human being motion speed is 25km/h
      const double abs_speed = std::hypot(
        object.kinematics.twist_with_covariance.twist.linear.x,
        object.kinematics.twist_with_covariance.twist.linear.y);
      const bool high_speed_object = abs_speed > max_velocity_for_human_mps;
      // fast, human-like object: like segway
      // return ObjectClassification::MOTORCYCLE;
      if (high_speed_object) return label;  // currently do nothing
      // fast human outside road lanelet will move like unknown object
      // return ObjectClassification::UNKNOWN;
      return label;
    }

    default:
      return label;
  }
}

template <typename T>
std::unordered_set<std::string> removeOldObjectsHistory(
  const double current_time, const double buffer_time,
  std::unordered_map<std::string, std::deque<T>> & target_objects)
{
  std::unordered_set<std::string> invalid_object_id;
  for (auto iter = target_objects.begin(); iter != target_objects.end(); ++iter) {
    const std::string object_id = iter->first;
    std::deque<T> & object_data = iter->second;

    // If object data is empty, we are going to delete the buffer for the obstacle
    if (object_data.empty()) {
      invalid_object_id.insert(object_id);
      continue;
    }

    const double latest_object_time = rclcpp::Time(object_data.back().header.stamp).seconds();

    // Delete Old Objects
    if (current_time - latest_object_time > buffer_time) {
      invalid_object_id.insert(object_id);
      continue;
    }

    // Delete old information
    while (!object_data.empty()) {
      const double post_object_time = rclcpp::Time(object_data.front().header.stamp).seconds();
      if (current_time - post_object_time <= buffer_time) {
        break;
      }
      object_data.pop_front();
    }

    if (object_data.empty()) {
      invalid_object_id.insert(object_id);
      continue;
    }
  }

  for (const auto & key : invalid_object_id) {
    target_objects.erase(key);
  }

  return invalid_object_id;
}

// Explicit instantiation definitions
template std::unordered_set<std::string> removeOldObjectsHistory<ObjectData>(
  const double current_time, const double buffer_time,
  std::unordered_map<std::string, std::deque<ObjectData>> & target_objects);
template std::unordered_set<std::string> removeOldObjectsHistory<CrosswalkUserData>(
  const double current_time, const double buffer_time,
  std::unordered_map<std::string, std::deque<CrosswalkUserData>> & target_objects);

PredictedObjectKinematics convertToPredictedKinematics(
  const TrackedObjectKinematics & tracked_object)
{
  PredictedObjectKinematics output;
  output.initial_pose_with_covariance = tracked_object.pose_with_covariance;
  output.initial_twist_with_covariance = tracked_object.twist_with_covariance;
  output.initial_acceleration_with_covariance = tracked_object.acceleration_with_covariance;
  return output;
}

PredictedObject convertToPredictedObject(const TrackedObject & tracked_object)
{
  PredictedObject predicted_object;
  predicted_object.kinematics = convertToPredictedKinematics(tracked_object.kinematics);
  predicted_object.classification = tracked_object.classification;
  predicted_object.object_id = tracked_object.object_id;
  predicted_object.shape.type = tracked_object.shape.type;
  predicted_object.shape.footprint = tracked_object.shape.footprint;
  predicted_object.shape.dimensions = tracked_object.shape.dimensions;
  predicted_object.existence_probability = tracked_object.existence_probability;

  return predicted_object;
}

double calculateLocalLikelihood(
  const lanelet::Lanelet & current_lanelet, const TrackedObject & object,
  const double sigma_lateral_offset, const double sigma_yaw_angle_deg)
{
  const auto & obj_point = object.kinematics.pose_with_covariance.pose.position;

  // compute yaw difference between the object and lane
  const double obj_yaw = tf2::getYaw(object.kinematics.pose_with_covariance.pose.orientation);
  const double lane_yaw = nero_lanelet_angle(current_lanelet, obj_point);  // NERO_MBP_LANELET_FAST
  const double delta_yaw = obj_yaw - lane_yaw;
  const double abs_norm_delta_yaw = std::fabs(autoware_utils::normalize_radian(delta_yaw));

  // compute lateral distance
  const auto centerline = current_lanelet.centerline();
  std::vector<geometry_msgs::msg::Point> converted_centerline;
  for (const auto & p : centerline) {
    const auto converted_p = lanelet::utils::conversion::toGeomMsgPt(p);
    converted_centerline.push_back(converted_p);
  }
  const double lat_dist =
    std::fabs(autoware::motion_utils::calcLateralOffset(converted_centerline, obj_point));

  // Compute Chi-squared distributed (Equation (8) in the paper)
  const double sigma_d = sigma_lateral_offset;  // Standard Deviation for lateral position
  const double sigma_yaw = M_PI * sigma_yaw_angle_deg / 180.0;  // Standard Deviation for yaw angle
  const Eigen::Vector2d delta(lat_dist, abs_norm_delta_yaw);
  const Eigen::Matrix2d P_inv =
    (Eigen::Matrix2d() << 1.0 / (sigma_d * sigma_d), 0.0, 0.0, 1.0 / (sigma_yaw * sigma_yaw))
      .finished();
  const double MINIMUM_DISTANCE = 1e-6;
  const double dist = std::max(delta.dot(P_inv * delta), MINIMUM_DISTANCE);

  return 1.0 / dist;
}

bool isDuplicated(
  const std::pair<double, lanelet::ConstLanelet> & target_lanelet,
  const LaneletsData & lanelets_data)
{
  const double CLOSE_LANELET_THRESHOLD = 0.1;
  for (const auto & lanelet_data : lanelets_data) {
    const auto target_lanelet_end_p = target_lanelet.second.centerline2d().back();
    const auto lanelet_end_p = lanelet_data.lanelet.centerline2d().back();
    const double dist = std::hypot(
      target_lanelet_end_p.x() - lanelet_end_p.x(), target_lanelet_end_p.y() - lanelet_end_p.y());
    if (dist < CLOSE_LANELET_THRESHOLD) {
      return true;
    }
  }

  return false;
}

bool isDuplicated(
  const PredictedPath & predicted_path, const std::vector<PredictedPath> & predicted_paths)
{
  const double CLOSE_PATH_THRESHOLD = 0.1;
  for (const auto & prev_predicted_path : predicted_paths) {
    const auto prev_path_end = prev_predicted_path.path.back().position;
    const auto current_path_end = predicted_path.path.back().position;
    const double dist = autoware_utils::calc_distance2d(prev_path_end, current_path_end);
    if (dist < CLOSE_PATH_THRESHOLD) {
      return true;
    }
  }

  return false;
}

// NERO_MBP_LANELET_FAST=1 (lcearly 2026-11-24, 24 Nov 14:38:29 MRM): the current-lanelet search of every object computed
// lanelet::utils::getLaneletAngle on each of its 10 nearest lanelets BEFORE the distance test that rejects every lanelet
// farther than dist_threshold_for_searching_lanelet (3 m), and getLaneletAngle builds two Point3d + a LineString3d + its 2D
// copy for every centre-line segment. On the 24 Nov road ~25 parked cars between the carriageways each had 10 lanelets of
// 391-614 m (150-250 centre-line points) within reach and none within 3 m: ~2/3 of this node's time on the road.
//   - checkCloseLaneletCondition tests the distance before the angle (the same AND of the same conditions);
//   - nero_lanelet_angle = getLaneletAngle on one reused 2-point BasicLineString2d: the same boost point-to-segment
//     distance on the same coordinates, the same first-minimum rule, the same atan2 -> the identical angle.
// Unset = upstream.
bool nero_lanelet_fast()
{
  static const bool on = [] {
    const char * e = std::getenv("NERO_MBP_LANELET_FAST");
    return e != nullptr && std::atoi(e) > 0;
  }();
  return on;
}

double nero_lanelet_angle(const lanelet::ConstLanelet & lanelet, const geometry_msgs::msg::Point & search_point)
{
  const auto cl = lanelet.centerline();
  if (!nero_lanelet_fast() || cl.size() < 2) {
    return lanelet::utils::getLaneletAngle(lanelet, search_point);
  }
  const lanelet::BasicPoint2d p(search_point.x, search_point.y);
  lanelet::BasicLineString2d seg(2);
  double min_distance = std::numeric_limits<double>::max();
  size_t best = 0;
  for (size_t i = 1; i < cl.size(); i++) {
    seg[0] = lanelet::BasicPoint2d(cl[i - 1].x(), cl[i - 1].y());
    seg[1] = lanelet::BasicPoint2d(cl[i].x(), cl[i].y());
    const double distance = lanelet::geometry::distance2d(seg, p);
    if (distance < min_distance) {
      min_distance = distance;
      best = i;
    }
  }
  if (best == 0) {
    return lanelet::utils::getLaneletAngle(lanelet, search_point);  // no finite distance: as upstream
  }
  return std::atan2(cl[best].y() - cl[best - 1].y(), cl[best].x() - cl[best - 1].x());
}

// NERO_MBP_LANELET_FAST: lanelet::geometry::findNearest (lanelet2 1.2.2 src/LaneletMap.cpp findNearestImpl + NSmallestElements,
// replicated line for line) with the lanelet's 2D polygon cached per lanelet: lanelet2 builds lanelet.polygon2d() and copies
// it to a BasicPolygon2d for every candidate of every object every frame (distance2d(prim, pt) =
// boost::geometry::distance(prim.polygon2d().basicPolygon(), pt)); here the same boost distance on the same points.
namespace
{
template <typename T>
class NeroNSmallest
{
public:
  explicit NeroNSmallest(size_t n) : n_{n} { values_.reserve(n); }
  bool insert(double measure, T value)
  {
    auto pos = std::lower_bound(
      values_.begin(), values_.end(), measure, [](auto & v1, double v2) { return v1.first < v2; });
    if (pos != values_.end() || values_.size() < n_) {
      if (values_.size() >= n_) {
        values_.pop_back();
      }
      values_.emplace(pos, measure, value);
      return true;
    }
    return false;
  }
  const auto & values() const { return values_; }
  auto moveValues() { return std::move(values_); }
  bool full() const { return values_.size() >= n_; }

private:
  std::vector<std::pair<double, T>> values_;
  size_t n_;
};
}  // namespace

// The 2D polygon of a lanelet, built once per lanelet and map (lanelet2 builds and copies it for every candidate of every
// query); the same points lanelet.polygon2d().basicPolygon() gives.
const lanelet::BasicPolygon2d & nero_cached_polygon(
  const lanelet::LaneletMapPtr & map, const lanelet::Lanelet & prim, const bool reset = false)
{
  static const lanelet::LaneletMap * cached_map = nullptr;
  static std::unordered_map<lanelet::Id, std::pair<bool, lanelet::BasicPolygon2d>> polys;
  if (reset || cached_map != map.get()) {
    polys.clear();
    cached_map = map.get();
  }
  auto it = polys.find(prim.id());
  if (it == polys.end() || it->second.first != prim.inverted()) {
    it = polys.insert_or_assign(prim.id(), std::make_pair(prim.inverted(), prim.polygon2d().basicPolygon())).first;
  }
  return it->second.second;
}

std::vector<std::pair<double, lanelet::Lanelet>> nero_find_nearest(
  const lanelet::LaneletMapPtr & map, const lanelet::BasicPoint2d & pt, unsigned count)
{
  NeroNSmallest<lanelet::Lanelet> closest(count);
  auto searchFunction = [&closest, &pt, &map](const lanelet::BoundingBox2d & box, const lanelet::Lanelet & prim) {
    auto dBox = lanelet::geometry::distance(box, pt);
    if (closest.full() && dBox > closest.values().back().first) {
      return true;
    }
    closest.insert(lanelet::geometry::distance(nero_cached_polygon(map, prim), pt), prim);
    return false;
  };
  map->laneletLayer.nearestUntil(pt, searchFunction);
  return closest.moveValues();
}

// NERO_MBP_NEAREST_GRID=1 (jetson-eff 2026-12-12, 12-10 19:40:49 MRM EMERGENCY_STOP: map_based_prediction 94-242 ms per
// cycle among parked cars at (74110, 42226) on lanelets e72). lanelet2's nearestUntil asks boost's R-tree for
// nearest(pt, <all lanelets>): with that count nothing is pruned, every leaf visited pushes its values and re-sorts the
// whole neighbour list, and a value at distance 0 is returned only when no unexplored node box is strictly closer. Where
// many node boxes overlap a lane (e72 around 74020-74140 / 42040-42220) one query opens a large part of the tree:
// 2.2-2.9 ms per object on NeroStation (0.01-0.02 ms 100 m away), so ~15 parked cars = 30-60 ms (x3 on the Orin).
// Here the same 10 nearest come from a uniform grid of lanelet bounding boxes, with the SAME exact distances (boost
// distance to the same cached polygon as NERO_MBP_LANELET_FAST, which it needs). What lanelet2 returns is fixed except
// for ties: every lanelet strictly nearer than the 10th distance, sorted, the members of an equal-distance group in an
// order of the R-tree's choosing, and at the cut some of the lanelets equal to the 10th. A tie group whose lanelets
// cannot reach getCurrentLanelets' result (not within the search threshold, no opposite lanelet within it) changes
// nothing. For the others every possible order (and choice at the cut) is evaluated; when they all give the same
// result, that is lanelet2's result. Otherwise (or > 48 evaluations, or no grid answer) the lanelet2 query is used.
// Unset / 0 = the query as before. 2 = check mode for replays: both, every difference counted and logged.
int nero_nearest_grid()
{
  static const int mode = [] {
    const char * e = std::getenv("NERO_MBP_NEAREST_GRID");
    return e != nullptr ? std::atoi(e) : 0;
  }();
  return mode;
}

namespace
{
struct NeroLaneletGrid
{
  const lanelet::LaneletMap * map = nullptr;
  double cell = 50.0;
  std::vector<lanelet::Lanelet> lanelets;
  std::vector<std::array<double, 4>> boxes;  // x0, y0, x1, y1 of each lanelet's polygon
  std::unordered_map<int64_t, std::vector<uint32_t>> cells;
  std::vector<uint32_t> seen;  // query number that last took each lanelet
  uint32_t query = 0;
  bool usable = true;  // false: a lanelet without a polygon (lanelet2 measures it, the grid could not place it)
  static int64_t key(int64_t ix, int64_t iy) { return (ix << 32) ^ (iy & 0xffffffffLL); }
};
NeroLaneletGrid & nero_grid(const lanelet::LaneletMapPtr & map, const bool rebuild = false)
{
  static NeroLaneletGrid g;
  if (rebuild || g.map != map.get()) {
    g = NeroLaneletGrid{};
    g.map = map.get();
    for (const auto & ll : map->laneletLayer) {
      const auto & poly = nero_cached_polygon(map, ll);
      if (poly.empty()) {
        g.usable = false;
        continue;
      }
      double x0 = poly[0].x(), x1 = x0, y0 = poly[0].y(), y1 = y0;
      for (const auto & q : poly) {
        x0 = std::min(x0, q.x()); x1 = std::max(x1, q.x()); y0 = std::min(y0, q.y()); y1 = std::max(y1, q.y());
      }
      const auto idx = static_cast<uint32_t>(g.lanelets.size());
      g.lanelets.push_back(ll);
      g.boxes.push_back({x0, y0, x1, y1});
      for (int64_t ix = static_cast<int64_t>(std::floor(x0 / g.cell)); ix <= static_cast<int64_t>(std::floor(x1 / g.cell)); ix++) {
        for (int64_t iy = static_cast<int64_t>(std::floor(y0 / g.cell)); iy <= static_cast<int64_t>(std::floor(y1 / g.cell)); iy++) {
          g.cells[NeroLaneletGrid::key(ix, iy)].push_back(idx);
        }
      }
    }
    g.seen.assign(g.lanelets.size(), 0);
  }
  return g;
}
}  // namespace

// The `count` nearest lanelets, sorted by exact distance, followed by every further lanelet whose distance equals the
// count-th (a tie at the cut); nullopt = no answer from the grid (the caller uses the lanelet2 query).
std::optional<std::vector<std::pair<double, lanelet::Lanelet>>> nero_find_nearest_grid(
  const lanelet::LaneletMapPtr & map, const lanelet::BasicPoint2d & pt, unsigned count)
{
  auto & g = nero_grid(map);
  if (!g.usable || g.lanelets.size() <= count || count == 0) return std::nullopt;
  if (++g.query == 0) {  // wrap: clear the marks
    std::fill(g.seen.begin(), g.seen.end(), 0);
    g.query = 1;
  }
  const int64_t cx = static_cast<int64_t>(std::floor(pt.x() / g.cell));
  const int64_t cy = static_cast<int64_t>(std::floor(pt.y() / g.cell));
  // Exact distances are computed lazily, nearest box first: a lanelet whose box is farther than the current
  // (count + 1)-th exact distance (+ 1e-6 m) is strictly farther than it (exact >= box), now and later (that distance only
  // falls), so it can be neither among the count nearest nor tied with the count-th. The computed ones are therefore
  // the same lanelets with the same distances as computing them all (grid2).
  std::vector<std::pair<double, uint32_t>> exact;    // sorted by distance
  std::vector<std::pair<double, uint32_t>> pending;  // (box distance, lanelet) not measured yet
  const auto by_distance = [](const auto & a, const auto & b) { return a.first < b.first; };
  const auto box_distance = [&](const uint32_t idx) {
    const auto & bb = g.boxes[idx];
    const double dx = std::max({bb[0] - pt.x(), 0.0, pt.x() - bb[2]});
    const double dy = std::max({bb[1] - pt.y(), 0.0, pt.y() - bb[3]});
    return std::sqrt(dx * dx + dy * dy);
  };
  constexpr int64_t max_ring = 400;  // 20 km: farther = the lanelet2 query
  for (int64_t r = 0; r <= max_ring; r++) {
    for (int64_t ix = cx - r; ix <= cx + r; ix++) {
      const bool edge_x = (ix == cx - r || ix == cx + r);
      for (int64_t iy = cy - r; iy <= cy + r; iy += (edge_x ? 1 : 2 * r)) {
        const auto it = g.cells.find(NeroLaneletGrid::key(ix, iy));
        if (it != g.cells.end()) {
          for (const auto idx : it->second) {
            if (g.seen[idx] == g.query) continue;
            g.seen[idx] = g.query;
            pending.emplace_back(box_distance(idx), idx);
          }
        }
        if (r == 0) break;
      }
    }
    std::sort(pending.begin(), pending.end(), by_distance);
    size_t used = 0;
    for (; used < pending.size(); used++) {
      if (exact.size() > count && pending[used].first > exact[count].first + 1e-6) break;
      const auto idx = pending[used].second;
      const std::pair<double, uint32_t> e{lanelet::geometry::distance(nero_cached_polygon(map, g.lanelets[idx]), pt), idx};
      exact.insert(std::upper_bound(exact.begin(), exact.end(), e, by_distance), e);
    }
    pending.clear();  // measured, or beyond the (count + 1)-th exact distance for good
    if (exact.size() <= count) continue;
    // a lanelet not taken yet lies wholly outside the searched square: at least `reach` away
    const double reach = std::min(
      {pt.x() - static_cast<double>(cx - r) * g.cell, static_cast<double>(cx + r + 1) * g.cell - pt.x(),
       pt.y() - static_cast<double>(cy - r) * g.cell, static_cast<double>(cy + r + 1) * g.cell - pt.y()});
    if (!(exact[count].first < reach - 1e-6)) continue;  // the count + 1 nearest are final once below reach
    size_t n = count;
    while (n < exact.size() && exact[n].first == exact[count - 1].first) n++;
    std::vector<std::pair<double, lanelet::Lanelet>> out;
    out.reserve(n);
    for (size_t i = 0; i < n; i++) out.emplace_back(exact[i].first, g.lanelets[exact[i].second]);
    return out;
  }
  return std::nullopt;
}

void nero_prepare_nearest_grid(const lanelet::LaneletMapPtr & map)
{
  if (nero_nearest_grid() <= 0 || !nero_lanelet_fast() || !map || map->laneletLayer.empty()) return;
  nero_cached_polygon(map, *map->laneletLayer.begin(), true);  // a new map: drop the old polygons even at the same address
  nero_grid(map, true);
}

bool checkCloseLaneletCondition(
  const std::pair<double, lanelet::Lanelet> & lanelet, const TrackedObject & object,
  const std::unordered_map<std::string, std::deque<ObjectData>> & road_users_history,
  const double dist_threshold_for_searching_lanelet,
  const double delta_yaw_threshold_for_searching_lanelet)
{
  // Step1. If we only have one point in the centerline, we will ignore the lanelet
  if (lanelet.second.centerline().size() <= 1) {
    return false;
  }

  // If the object is in the objects history, we check if the target lanelet is
  // inside the current lanelets id or following lanelets
  const std::string object_id = autoware_utils::to_hex_string(object.object_id);
  if (road_users_history.count(object_id) != 0) {
    const std::vector<lanelet::ConstLanelet> & possible_lanelet =
      road_users_history.at(object_id).back().future_possible_lanelets;

    bool not_in_possible_lanelet =
      std::find(possible_lanelet.begin(), possible_lanelet.end(), lanelet.second) ==
      possible_lanelet.end();
    if (!possible_lanelet.empty() && not_in_possible_lanelet) {
      return false;
    }
  }

  // NERO_MBP_LANELET_FAST: the distance test first (its result does not depend on the angle)
  if (nero_lanelet_fast() && dist_threshold_for_searching_lanelet < lanelet.first) {
    return false;
  }

  // Step2. Calculate the angle difference between the lane angle and obstacle angle
  const double object_yaw = tf2::getYaw(object.kinematics.pose_with_covariance.pose.orientation);
  const double lane_yaw = nero_lanelet_angle(lanelet.second, object.kinematics.pose_with_covariance.pose.position);
  const double delta_yaw = object_yaw - lane_yaw;
  const double normalized_delta_yaw = autoware_utils::normalize_radian(delta_yaw);
  const double abs_norm_delta = std::fabs(normalized_delta_yaw);

  // Step3. Check if the closest lanelet is valid, and add all
  // of the lanelets that are below max_dist and max_delta_yaw
  const double object_vel = object.kinematics.twist_with_covariance.twist.linear.x;
  const bool is_yaw_reversed =
    M_PI - delta_yaw_threshold_for_searching_lanelet < abs_norm_delta && object_vel < 0.0;
  if (dist_threshold_for_searching_lanelet < lanelet.first) {
    return false;
  }
  if (!is_yaw_reversed && delta_yaw_threshold_for_searching_lanelet < abs_norm_delta) {
    return false;
  }

  return true;
}

// NOTE: These two functions are copied from the route_handler package.
lanelet::Lanelets getRightOppositeLanelets(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const lanelet::ConstLanelet & lanelet)
{
  const auto opposite_candidate_lanelets =
    lanelet_map_ptr->laneletLayer.findUsages(lanelet.rightBound().invert());

  lanelet::Lanelets opposite_lanelets;
  for (const auto & candidate_lanelet : opposite_candidate_lanelets) {
    if (candidate_lanelet.leftBound().id() == lanelet.rightBound().id()) {
      continue;
    }

    opposite_lanelets.push_back(candidate_lanelet);
  }

  return opposite_lanelets;
}

lanelet::Lanelets getLeftOppositeLanelets(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const lanelet::ConstLanelet & lanelet)
{
  const auto opposite_candidate_lanelets =
    lanelet_map_ptr->laneletLayer.findUsages(lanelet.leftBound().invert());

  lanelet::Lanelets opposite_lanelets;
  for (const auto & candidate_lanelet : opposite_candidate_lanelets) {
    if (candidate_lanelet.rightBound().id() == lanelet.leftBound().id()) {
      continue;
    }

    opposite_lanelets.push_back(candidate_lanelet);
  }

  return opposite_lanelets;
}

LaneletsData nero_current_lanelets_from(
  const TrackedObject & object, lanelet::LaneletMapPtr lanelet_map_ptr,
  const std::unordered_map<std::string, std::deque<ObjectData>> & road_users_history,
  const double dist_threshold_for_searching_lanelet,
  const double delta_yaw_threshold_for_searching_lanelet, const double sigma_lateral_offset,
  const double sigma_yaw_angle_deg, const lanelet::BasicPoint2d & search_point,
  const std::vector<std::pair<double, lanelet::Lanelet>> & surrounding_lanelets);

bool nero_same_lanelets(const LaneletsData & a, const LaneletsData & b)
{
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); i++) {
    if (a[i].lanelet.id() != b[i].lanelet.id() || a[i].lanelet.inverted() != b[i].lanelet.inverted() ||
        a[i].probability != b[i].probability) {
      return false;
    }
  }
  return true;
}

// NERO_MBP_NEAREST_GRID: getCurrentLanelets' result from the grid's nearest lanelets, or nullopt when it cannot be shown
// to equal the result from lanelet2's own list (see the note at nero_nearest_grid).
std::optional<LaneletsData> nero_grid_current_lanelets(
  const lanelet::LaneletMapPtr & map, const lanelet::BasicPoint2d & pt, const double thr,
  const std::function<LaneletsData(const std::vector<std::pair<double, lanelet::Lanelet>> &)> & from)
{
  constexpr size_t count = 10;
  auto ext = nero_find_nearest_grid(map, pt, count);
  if (!ext) return std::nullopt;
  // a lanelet reaches the result only within the threshold, itself (step 1) or by an opposite lanelet (step 2)
  const auto relevant = [&](const lanelet::Lanelet & ll, const double d) {
    if (!(thr < d)) return true;
    for (const auto & o : getLeftOppositeLanelets(map, ll)) {
      if (!(thr < lanelet::geometry::distance2d(o, pt))) return true;
    }
    for (const auto & o : getRightOppositeLanelets(map, ll)) {
      if (!(thr < lanelet::geometry::distance2d(o, pt))) return true;
    }
    return false;
  };
  // tie groups [begin, end) whose order (or, at the cut, choice) is the R-tree's and can reach the result
  std::vector<std::pair<size_t, size_t>> groups;
  size_t combos = 1;
  for (size_t i = 0; i < count;) {
    size_t j = i + 1;
    while (j < ext->size() && (*ext)[j].first == (*ext)[i].first) j++;
    if (j - i > 1) {
      bool rel = false;
      for (size_t k = i; k < j && !rel; k++) rel = relevant((*ext)[k].second, (*ext)[k].first);
      if (rel) {
        if (j - i > 6) return std::nullopt;
        size_t f = 1;
        for (size_t k = 2; k <= j - i; k++) f *= k;
        combos *= f;
        if (combos > 48) return std::nullopt;
        groups.emplace_back(i, j);
      }
    }
    i = j;
  }
  const auto first = std::vector<std::pair<double, lanelet::Lanelet>>(ext->begin(), ext->begin() + count);
  LaneletsData result = from(first);
  if (groups.empty()) return result;
  // every arrangement: each group's members in every order (at the cut the first ones fill the remaining places)
  std::vector<std::vector<size_t>> perm(groups.size());
  for (size_t g = 0; g < groups.size(); g++) {
    for (size_t k = groups[g].first; k < groups[g].second; k++) perm[g].push_back(k);
  }
  std::vector<std::pair<double, lanelet::Lanelet>> list = first;
  while (true) {
    // next arrangement (odometer over the groups' permutations); the first one = `first`, already done
    size_t g = 0;
    for (; g < groups.size(); g++) {
      if (std::next_permutation(perm[g].begin(), perm[g].end())) break;  // wraps to sorted when it returns false
    }
    if (g == groups.size()) break;
    for (size_t h = 0; h < groups.size(); h++) {
      for (size_t k = groups[h].first; k < groups[h].second && k < count; k++) {
        list[k] = (*ext)[perm[h][k - groups[h].first]];
      }
    }
    if (!nero_same_lanelets(from(list), result)) return std::nullopt;
  }
  return result;
}

LaneletsData getCurrentLanelets(
  const TrackedObject & object, lanelet::LaneletMapPtr lanelet_map_ptr,
  const std::unordered_map<std::string, std::deque<ObjectData>> & road_users_history,
  const double dist_threshold_for_searching_lanelet,
  const double delta_yaw_threshold_for_searching_lanelet, const double sigma_lateral_offset,
  const double sigma_yaw_angle_deg)
{
  // obstacle point
  lanelet::BasicPoint2d search_point(
    object.kinematics.pose_with_covariance.pose.position.x,
    object.kinematics.pose_with_covariance.pose.position.y);

  // nearest lanelet
  const auto rtree_nearest = [&]() {
    return nero_lanelet_fast() ? nero_find_nearest(lanelet_map_ptr, search_point, 10)
                               : lanelet::geometry::findNearest(lanelet_map_ptr->laneletLayer, search_point, 10);
  };
  const auto from = [&](const std::vector<std::pair<double, lanelet::Lanelet>> & nearest) {
    return nero_current_lanelets_from(
      object, lanelet_map_ptr, road_users_history, dist_threshold_for_searching_lanelet,
      delta_yaw_threshold_for_searching_lanelet, sigma_lateral_offset, sigma_yaw_angle_deg, search_point, nearest);
  };
  if (nero_nearest_grid() > 0 && nero_lanelet_fast()) {
    const auto grid = nero_grid_current_lanelets(
      lanelet_map_ptr, search_point, dist_threshold_for_searching_lanelet, from);
    if (nero_nearest_grid() == 2) {
      static long n_query = 0, n_grid = 0, n_diff = 0;
      n_query++;
      const auto ref = from(rtree_nearest());
      if (grid) {
        n_grid++;
        if (!nero_same_lanelets(*grid, ref)) {
          n_diff++;
          std::fprintf(stderr, "[NERO_MBP_NEAREST_GRID] DIFF at %.3f %.3f: grid %zu vs rtree %zu lanelets\n",
                       search_point.x(), search_point.y(), grid->size(), ref.size());
        }
      }
      if (n_query % 2000 == 0) {
        std::fprintf(stderr, "[NERO_MBP_NEAREST_GRID] check: %ld queries, %ld by the grid, %ld different\n",
                     n_query, n_grid, n_diff);
      }
      return ref;
    }
    if (grid) return *grid;
  }
  return from(rtree_nearest());
}

// getCurrentLanelets after the nearest-lanelet search (unchanged code, split out for NERO_MBP_NEAREST_GRID)
LaneletsData nero_current_lanelets_from(
  const TrackedObject & object, lanelet::LaneletMapPtr lanelet_map_ptr,
  const std::unordered_map<std::string, std::deque<ObjectData>> & road_users_history,
  const double dist_threshold_for_searching_lanelet,
  const double delta_yaw_threshold_for_searching_lanelet, const double sigma_lateral_offset,
  const double sigma_yaw_angle_deg, const lanelet::BasicPoint2d & search_point,
  const std::vector<std::pair<double, lanelet::Lanelet>> & surrounding_lanelets)
{

  {  // Step 1. Search same directional lanelets
    // No Closest Lanelets
    if (surrounding_lanelets.empty()) {
      return {};
    }

    LaneletsData object_lanelets;
    std::optional<std::pair<double, lanelet::Lanelet>> closest_lanelet{std::nullopt};
    for (const auto & lanelet : surrounding_lanelets) {
      // Check if the close lanelets meet the necessary condition for start lanelets and
      // Check if similar lanelet is inside the object lanelet
      if (
        !checkCloseLaneletCondition(
          lanelet, object, road_users_history, dist_threshold_for_searching_lanelet,
          delta_yaw_threshold_for_searching_lanelet) ||
        isDuplicated(lanelet, object_lanelets)) {
        continue;
      }

      // Memorize closest lanelet
      // NOTE: The object may be outside the lanelet.
      if (!closest_lanelet || lanelet.first < closest_lanelet->first) {
        closest_lanelet = lanelet;
      }

      // Check if the obstacle is inside of this lanelet
      constexpr double epsilon = 1e-3;
      if (lanelet.first < epsilon) {
        const auto object_lanelet = LaneletData{
          lanelet.second, utils::calculateLocalLikelihood(
                            lanelet.second, object, sigma_lateral_offset, sigma_yaw_angle_deg)};
        object_lanelets.push_back(object_lanelet);
      }
    }

    if (!object_lanelets.empty()) {
      return object_lanelets;
    }
    if (closest_lanelet) {
      return LaneletsData{LaneletData{
        closest_lanelet->second,
        utils::calculateLocalLikelihood(
          closest_lanelet->second, object, sigma_lateral_offset, sigma_yaw_angle_deg)}};
    }
  }

  {  // Step 2. Search opposite directional lanelets
    // Get opposite lanelets and calculate distance to search point.
    std::vector<std::pair<double, lanelet::Lanelet>> surrounding_opposite_lanelets;
    for (const auto & surrounding_lanelet : surrounding_lanelets) {
      for (const auto & left_opposite_lanelet :
           getLeftOppositeLanelets(lanelet_map_ptr, surrounding_lanelet.second)) {
        const double distance = lanelet::geometry::distance2d(left_opposite_lanelet, search_point);
        surrounding_opposite_lanelets.push_back(std::make_pair(distance, left_opposite_lanelet));
      }
      for (const auto & right_opposite_lanelet :
           getRightOppositeLanelets(lanelet_map_ptr, surrounding_lanelet.second)) {
        const double distance = lanelet::geometry::distance2d(right_opposite_lanelet, search_point);
        surrounding_opposite_lanelets.push_back(std::make_pair(distance, right_opposite_lanelet));
      }
    }

    std::optional<std::pair<double, lanelet::Lanelet>> opposite_closest_lanelet{std::nullopt};
    for (const auto & lanelet : surrounding_opposite_lanelets) {
      // Check if the close lanelets meet the necessary condition for start lanelets
      // except for distance checking
      if (!checkCloseLaneletCondition(
            lanelet, object, road_users_history, dist_threshold_for_searching_lanelet,
            delta_yaw_threshold_for_searching_lanelet)) {
        continue;
      }

      // Memorize closest lanelet
      if (!opposite_closest_lanelet || lanelet.first < opposite_closest_lanelet->first) {
        opposite_closest_lanelet = lanelet;
      }
    }
    if (opposite_closest_lanelet) {
      return LaneletsData{LaneletData{
        opposite_closest_lanelet->second,
        utils::calculateLocalLikelihood(
          opposite_closest_lanelet->second, object, sigma_lateral_offset, sigma_yaw_angle_deg)}};
    }
  }

  return LaneletsData{};
}

}  // namespace utils
}  // namespace autoware::map_based_prediction
