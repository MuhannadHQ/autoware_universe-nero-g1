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
#ifndef AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__LANE_FRAME_HPP_
#define AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__LANE_FRAME_HPP_

#include <optional>
#include <utility>
#include <vector>

namespace autoware::behavior_path_planner::lane_change::decision
{
struct Point
{
  double x{0.0};
  double y{0.0};
};

/// Where a point is relative to a lane: along its centre line, beside it, and the lane's heading.
struct LanePlace
{
  double station{0.0};  // [m]
  double lateral{0.0};  // [m] left of the centre line is positive
  double heading{0.0};  // [rad] of the lane there
};

/// The target lane with one way into it as one line, so that a car 60 m behind around a bend has a
/// true distance. Before its first and after its last point the line goes on straight.
class LaneFrame
{
public:
  LaneFrame() = default;

  /// `origin` = the index of the point with station 0
  explicit LaneFrame(const std::vector<Point> & centerline, std::size_t origin = 0);

  [[nodiscard]] bool empty() const { return points_.size() < 2; }
  [[nodiscard]] LanePlace locate(const Point & point) const;
  /// The point of the centre line at a station, with the heading there. Nothing beyond its ends.
  [[nodiscard]] std::optional<std::pair<Point, double>> at(double station) const;
  /// [rad] The lane's direction around a station. The one of `locate` jumps from one piece of the
  /// centre line to the next; this one turns steadily, so what is moved across it keeps its order.
  [[nodiscard]] double heading_around(double station) const;

private:
  /// Before the first and after the last point the line goes on straight.
  [[nodiscard]] Point on_line(double station) const;

  /// From one point of the line to the next
  struct Piece
  {
    double ux;  // its direction
    double uy;
    double length;  // [m]
  };

  std::vector<Point> points_;
  std::vector<double> stations_;
  std::vector<Piece> pieces_;
};

/// The place in the frame whose centre line is nearest: a car behind belongs to the way it is on.
[[nodiscard]] std::optional<LanePlace> locate_in_nearest(
  const std::vector<LaneFrame> & frames, const Point & point);

/// The same place with the lane's direction around it instead of the one of its piece.
[[nodiscard]] std::optional<LanePlace> locate_steadily(
  const std::vector<LaneFrame> & frames, const Point & point);

/// The ways that lead past the place where the robot is, in its direction. A way that joins the
/// target lane farther ahead (a U-turn opening, a side street) is not among them: the same distance
/// back along it is somewhere else, and a car on it is not beside or behind the robot.
[[nodiscard]] std::vector<LaneFrame> ways_past(
  const std::vector<LaneFrame> & frames, const Point & ego, double heading);
}  // namespace autoware::behavior_path_planner::lane_change::decision

#endif  // AUTOWARE__BEHAVIOR_PATH_LANE_CHANGE_MODULE__DECISION__LANE_FRAME_HPP_
