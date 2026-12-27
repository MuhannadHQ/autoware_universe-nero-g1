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

#ifndef AUTOWARE__NEAR_WEAK_RETURN_FILTER__NEAR_WEAK_RETURN_FILTER_HPP_
#define AUTOWARE__NEAR_WEAK_RETURN_FILTER__NEAR_WEAK_RETURN_FILTER_HPP_

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace autoware::near_weak_return_filter
{

// [nero 2026-10-28 AEBD] Weak returns of the front E1R 0.4-0.75 m in front of the bumper (dust or near-range noise)
// made AEB emergency-stop the robot at 11.6 km/h (10-27 20:47:49.7). A point is dropped only if ALL hold:
//  - its own `distance` field (range from the sensor) is below max_distance,
//  - its intensity is at most max_intensity,
//  - at most max_neighbors other points lie within neighbor_radius_ratio x its range (3D): it is not part of a
//    surface. A real surface, black ones included, returns in every pixel it covers, so its returns have
//    neighbours; dust returns are scattered. The idea (sparse AND weak = noise) is upstream's polar voxel noise
//    filter (autoware_universe #12496, simple mode), here per point and only near the sensor.
struct Params
{
  double max_distance{1.5};
  int max_intensity{3};
  double neighbor_radius_ratio{0.07};
  int max_neighbors{10};
};

// true = drop. std::nullopt when the cloud lacks x / y / z / intensity / distance (the caller then passes it through).
std::optional<std::vector<bool>> find_dropped(
  const sensor_msgs::msg::PointCloud2 & cloud, const Params & params);

// [nero 2026-11-05 AEBD2] Dense dust in front of the bumper survives the stage above (its core has > max_neighbors
// neighbours by design) and still made AEB emergency-stop the robot (10-29 19:00:42 / 19:01:00 / 19:03:01, 11-01
// 16:20, 11-04 14:46 / 18:21). This second stage runs on what the first one keeps. In the E1R's range image
// (its own azimuth / elevation fields) a real surface, black or bright, is a connected patch: neighbouring pixels
// return at consistent ranges. Dust is volumetric: neighbouring pixels hit different particles at random ranges,
// so its returns form only tiny, scattered patches (10-29: median 2-5 returns, the largest 164; real objects near
// the E1R: segments of thousands). A return is DUST when ALL hold:
//  - near, in front, above the road plane and at most max_z high (base_link: x > min_x, |y| <= max_abs_y,
//    min_z < z <= max_z = where AEB and the obstacle crop look), distance < max_distance, intensity <= max_intensity,
//  - not on a structure: not in a 'surface' segment (connected returns with >= surface_core range-consistent
//    neighbours, >= surface_min of them; a touching return joins it) and not in a 'line' segment (>= line_core
//    consistent neighbours, i.e. a row of the road at grazing incidence, a rope, a cable) of >= line_min returns or
//    spread >= line_extent m (std along its main axis),
//  - its neighbourhood is dust: in its local_radius voxel and the 26 around it, such returns are >= local_share of
//    all returns (a real object's edge returns sit next to its surface and are kept), and neither all returns there
//    nor the dust-like ones alone lie on a plane (smallest / largest eigenvalue of their spread < planar_max: the
//    road at grazing incidence, which the range image breaks into short rows, and a dark surface with dropouts are
//    planes there; a dust cloud is a volume),
//  - the frame is a dust frame. A burst opens it: >= frame_min such returns at intensity <= gate_max_intensity that
//    are also >= gate_weak_share of all such returns (dust is weak; a car's grazing side with its reflectors and tyres
//    breaks up in the range image too, but is mostly bright: 11-03 17:56:10.7, weak share 0.24). It stays a dust
//    frame for hold_sec while the frame still has >= hold_min weak ones (the bright part of the same cloud).
// Anything else passes untouched; outside dust frames nothing is ever removed.
// [nero 2026-11-06 AEBD2, aebdust_1106] The same cloud also reaches beyond that box: E1R dust at |y| 1.3-2.0 (11-03
// 14:42:27) and the side Airys' view of it (11-04 14:46:32 / 18:21:19, the left Airy) still made obstacle_stop stop the
// robot for 0.7-1.4 s. (1) The box is wider (max_abs_y) while the frame gate still counts only its proven volume
// (gate_max_abs_y). (2) A side lidar runs the same tests in FOLLOWER mode: it has no gate of its own (it sees too little
// of the cloud to tell dust from a burst of anything else) and acts only while the front E1R's dust gate is open
// (an E1R frame within follow_sec of its cloud, the E1R's gate published by its own stage); else nothing is removed.
struct DustParams
{
  bool enabled{false};
  double max_distance{2.5};
  int max_intensity{255};
  double min_z{0.08};            // [m] base_link: the road and anything at it are never candidates
  double max_z{0.6};             // [m] base_link: above AEB's and the obstacle crop's ceiling (0.52) nothing is touched
  double min_x{1.0};             // [m] base_link
  double max_abs_y{2.0};         // [m] base_link (aebdust_1105: 1.3)
  double gate_max_abs_y{1.3};    // [m] base_link: the frame gate counts only returns with |y| <= this (< 0: max_abs_y)
  bool follow{false};            // follower mode (a side lidar): no own gate, acts only while the external gate is open
  double follow_sec{0.3};        // [s] follower: the external gate is open for a cloud stamped within this of an open frame
  double angle_radius{0.015};    // [rad] azimuth / elevation neighbourhood (~1.5 E1R pixels)
  double range_tol_abs{0.02};    // [m] consistent range: |d1 - d2| < abs + rel * min(d1, d2)
  double range_tol_rel{0.02};
  int surface_core{3};
  int surface_min{20};
  int line_core{2};
  int line_min{200};
  double line_extent{0.12};      // [m]
  double segment_range{3.5};     // [m] returns used for the segments (structures reaching beyond max_distance)
  double segment_margin{-1.0};   // [m] if >= 0: only returns within this of the dust box (x, y, z) go into the segments (a side
                                 // lidar's ground beside the robot is most of its near returns); < 0: all within segment_range
  double local_radius{0.1};      // [m] voxel size; the neighbourhood is the 3 x 3 x 3 voxels around
  double local_share{0.5};
  double planar_max{0.02};
  int planar_min_points{8};      // a plane needs at least this many returns (all returns / the dust-like / weak ones)
  bool planar_subsets{true};     // also test the dust-like / weak returns alone for a plane (a dark surface with dropouts)
  int frame_min{60};
  int gate_max_intensity{7};
  double gate_weak_share{0.5};
  int hold_min{3};               // aebdust_1105: 10 (the tail of a cloud with 3-9 weak returns left kept 9-15 dust returns)
  double hold_sec{1.0};
};

struct DustStats
{
  size_t candidates{0};     // near, not on a structure
  size_t dominant{0};       // ... in a dust neighbourhood
  size_t gate_count{0};     // ... at intensity <= gate_max_intensity, |y| <= gate_max_abs_y (the frame gate's count)
  size_t gate_dominant{0};  // dominant ones with |y| <= gate_max_abs_y (the gate's weak share is taken of these)
  bool gate_open{false};
};

// Offline diagnostics only (find_dust's optional output): why each return of the cloud was kept or not.
enum DustReason : uint8_t {
  kOutside = 0,       // not in the dust volume
  kDust = 1,          // dust-like (dropped when the gate is open)
  kSurface = 2,       // on a surface segment of the range image
  kLine = 3,          // on a line segment
  kBright = 4,        // intensity above max_intensity
  kNotDominant = 5,   // its neighbourhood is mostly other returns
  kPlane = 6,         // its neighbourhood is a plane
  kEarlyOut = 7,      // in the volume, frame returned early (too few weak returns for any gate)
};

// true = dust (independent of the frame gate: the caller drops them only when the gate is open).
// std::nullopt when the cloud lacks x / y / z / intensity / distance / azimuth / elevation as float32 (+ intensity).
// reasons (optional, offline tools): per return of the cloud a DustReason.
std::optional<std::vector<bool>> find_dust(
  const sensor_msgs::msg::PointCloud2 & cloud, const DustParams & params, DustStats & stats,
  std::vector<uint8_t> * reasons = nullptr);

// The frame gate with its hold (or, in follower mode, the external gate), shared by the node and the offline tools.
class DustStage
{
public:
  explicit DustStage(const DustParams & params) : params_(params) {}
  // drop mask for this frame (all false while the gate is closed); std::nullopt as find_dust. In follower mode a closed
  // external gate returns an all-false mask without looking at the cloud.
  std::optional<std::vector<bool>> process(
    const sensor_msgs::msg::PointCloud2 & cloud, double stamp_sec, DustStats & stats,
    std::vector<uint8_t> * reasons = nullptr);
  // follower mode: an open frame of the external gate (the front E1R's stage), by its cloud stamp
  void external_gate_open(double stamp_sec);
  // follower mode: is the external gate open for a cloud stamped stamp_sec
  bool external_open_at(double stamp_sec) const;
  const DustParams & params() const { return params_; }

private:
  DustParams params_;
  double last_dust_frame_{-1e18};
  double last_external_open_{-1e18};
};

// [nero 2026-12-03 UNKOUTLINE-1203, unkshape] BLOOM: a saturated return (a car's rear reflector or plate at 8-17 m)
// smears into the neighbouring pixels of the E1R's receiver: a halo of very weak returns (intensity 1-3) at exactly the
// reflector's range, up to ~0.1 rad to the side and 3 rows up / down, also over pixels whose own return is the far
// background (11-29 17:38:20.8-21.6: ca72's reflector at 10-12.5 m, intensity 135-255, halo 7-9 pixels toward the
// path, nothing from the top lidar there; the UNKNOWN outline followed it 0.85 m beyond the car's side and
// obstacle_stop braked at -2.57). A return is BLOOM when ALL hold:
//  - min_distance <= distance <= max_distance (beyond min_distance the top lidar covers the obstacle band, so an E1R
//    return of a real surface there is never the only evidence of it; nearer returns are never touched),
//  - intensity <= max_intensity and <= max_ratio x the core's intensity,
//  - a core (intensity >= core_min_intensity, distance >= min_distance) lies within azimuth_reach / elevation_reach of
//    it at the same range (|d - d_core| <= range_tol_abs + range_tol_rel x d_core),
//  - it is a horizontal streak, not a standing object: in its own column (|azimuth difference| <= column_half_width)
//    at most column_max returns at the core's range lie outside the core's rows (|elevation - elevation_core| >
//    elevation_reach) between column_min_z and column_max_z (base_link; the road under a car and the trees over it are
//    not counted). A person, a pole or a bicycle beside the reflector stands taller than the core's rows.
// It runs on what the stages before it keep. Off (bloom.enabled false) = the component exactly as before.
struct BloomParams
{
  bool enabled{false};
  double min_distance{6.0};         // [m] sensor range
  double max_distance{25.0};        // [m]
  int core_min_intensity{100};
  int max_intensity{3};
  double max_ratio{0.1};
  double azimuth_reach{0.11};       // [rad] ~10 E1R pixels
  double elevation_reach{0.033};    // [rad] 3 rows
  double range_tol_abs{0.3};        // [m]
  double range_tol_rel{0.02};
  double column_half_width{0.004};  // [rad]
  double column_min_z{0.35};        // [m] base_link
  double column_max_z{2.5};         // [m] base_link
  int column_max{0};
};

struct BloomStats
{
  size_t cores{0};
  size_t candidates{0};
  size_t bloom{0};
};

// true = bloom. std::nullopt when the cloud lacks x / y / z / intensity / distance / azimuth / elevation (float32 + intensity).
std::optional<std::vector<bool>> find_bloom(
  const sensor_msgs::msg::PointCloud2 & cloud, const BloomParams & params, BloomStats & stats);

// [nero 2026-12-17 HANDLEDOTS, rule of 2026-12-22] The right door's handle stands in the right Airy's rearward beams. A beam
// that clips its inner edge returns a weak mix of the handle and what is behind it: a dot in free air somewhere between the two,
// 0.1 to 6 m behind the robot. Each one is an obstacle to the parking planner. A dot is recognised by its beam and by standing
// alone, not by how far away it is. Read on 2026-12-22 (5 parkings, 3,000 frames): of the lone weak returns behind the robot
// 2,050 of 2,073 cross the handle in a strip 3 cm wide (y -0.23..-0.20, z 0.60..0.92), intensity 3-13, in groups of 1-5.
// Returns are HANDLE DOTS when ALL hold (base_link, the right Airy only):
//  - behind the body (x < max_x), and the line from the lidar to it crosses the handle's window (min_y..max_y, min_z..max_z at
//    x = plane_x),
//  - intensity at most max_intensity (a brighter return is a real one),
//  - higher than min_height: something low stands on the ground and has too few beams on it to be told by its size,
//  - the group they belong to (returns linked by at most neighbor_radius, or neighbor_angle x range farther out, where the beams
//    are wider apart) is made of such returns only and has at most max_returns of them. A real object returns in all the beams
//    on it: a 3 cm rod 16 or more, a leg 44 or more, and most reach past the handle's window. The handle's own shadow can cut
//    an object in two, so returns at the same distance on both sides of it (shadow_y, shadow_z at plane_x) are linked as well.
// Off (handle.enabled false) = the component exactly as before.
struct HandleParams
{
  bool enabled{false};
  double lidar_x{0.609};  // [m] the right Airy's optical centre (sensor_kit_calibration.yaml + 0.0661 m up its axis)
  double lidar_y{-0.183};
  double lidar_z{0.717};
  double plane_x{-0.14};  // [m] the handle (raw cloud 10-12: x -0.16..-0.07, y -0.27..-0.23, z 0.59..0.83)
  double min_y{-0.29};
  double max_y{-0.195};
  double min_z{0.54};
  double max_z{0.93};
  double max_x{-0.3};     // [m] the body self-crop's rear end
  double max_intensity{20.0};  // < 0 = no intensity test
  double min_height{0.35};     // [m]
  int max_returns{8};          // in one group
  double neighbor_radius{0.3};    // [m]
  double neighbor_angle{0.036};   // [rad] 2.2 times the Airy's channel spacing (0.94 deg): 0.3 m up to 8.3 m
  double shadow_y{0.05};          // [m] the handle's shadow at plane_x (0.035 x 0.24) and one beam more
  double shadow_z{0.27};
};

struct HandleStats
{
  size_t candidates{0};  // weak returns on the handle's beams
  size_t dots{0};
};

// true = a handle dot. std::nullopt when there is nothing to drop or the cloud lacks x / y / z as float32.
std::optional<std::vector<bool>> find_handle_dots(
  const sensor_msgs::msg::PointCloud2 & cloud, const HandleParams & params, HandleStats & stats);

// The robot's own rear right edge in the right Airy (2026-12-28). One beam grazes it, the last one before the body's shadow, and
// returns a mix of the edge and the road behind: one dot a frame in free air, 0 to 0.3 m behind the robot, as bright as the road. The
// parking planner takes one dot for an obstacle and stopped for it on 2026-12-23 at 18:26 and 19:42. The rule names that beam by the
// sensor's own channel and azimuth. Read in 15 recordings of 2026-12-23 and 24 (2,504 frames, 449 dots): 417 on the firing at azimuth
// -2.079, which reached the road once, 23 on the next one (-2.072) and 9 between -2.088 and -2.068; none of the 1,177 returns at
// -2.065 is a dot. 3 more were moved forward to x -0.21 by the motion correction. The azimuth includes the channel's trim
// (NERO_AIRY_AZ_TRIM). If the lidar is moved or changed the beam is another one: nothing is dropped and the dots are back.
// A dot stands alone: a real thing there returns in beams 1 to 2 cm apart. What cannot be told from it is a thing that shows on this
// beam alone, and that is the end of anything low, whatever its thickness: its top 0.12 to 0.22 m high, reaching less than one channel
// (19 mm at the rear end) out of the body's shadow, which hides all lower beams there. The shadow is that much larger with this stage.
// A shoe on its own can lose its nearest return in the same way, its next one is then up to 0.19 m further away.
struct RearEdgeParams
{
  int channel{8};
  double min_azimuth{-2.09};     // [rad]
  double max_azimuth{-2.067};
  double max_x{-0.2};            // [m] the self-crop's rear end (-0.3) moved by the motion correction: 0.1 s at the 1 m/s of parking
  double min_height{0.12};       // [m] below: the road
  double neighbor_radius{0.1};   // [m] no other return this close (measured on the dots: 0.12 m or more)
};

// true = a dot of the robot's rear edge. std::nullopt when there is nothing to drop or the cloud lacks x / y / z / azimuth as float32
// or the channel. stats.candidates: the returns on that beam behind the body, above the road.
std::optional<std::vector<bool>> find_rear_edge_dots(
  const sensor_msgs::msg::PointCloud2 & cloud, const RearEdgeParams & params, HandleStats & stats);

// [nero izpark-17 2026-12-21 HANDLEPARK] Ahmed 12-20: "can the filter be applied only during parking and it lifts off when not
// in parking because im concerned it will effect lane changing". handle.parking_only (NERO_AIRY_HANDLE_PARK_ONLY): the handle
// stage acts only while the robot parks INTO a spot; closed, it is skipped before it reads the cloud, so the output is exactly
// the cloud without the stage. Open when the inputs are fresh (each received within fresh_sec), the route's goal is within
// goal_radius of the robot, the parking hazard lights are on (NERO_PARK_HAZARD: behavior_path_planner from 30 m before the
// stop past a registered spot, the parking planner through every parking move until parked; never on a pull-out) and
//  - the scenario is Parking, or
//  - it is still LaneDriving at <= approach_max_speed: the last metre into the stop past the spot. The parking planner makes its
//    first plan the moment Parking starts, from a costmap of clouds 0.1-0.3 s old: opening at the switch would let those dots in.
// Anything missing or stale = closed at once. Fresh inputs that stop asking for it close it after hold_sec (a flicker).
struct HandleGateParams
{
  bool parking_only{false};
  double fresh_sec{1.0};
  double hold_sec{0.5};
  double goal_radius{20.0};          // [m] the parking moves stay within ~10 m of the spot (lane driving's stop: 4.6 / 9.4 m)
  double approach_max_speed{1.0};    // [m/s] the scenario selector switches at <= 0.45 m/s (NERO_SCSEL_PARK_ROLL) or stopped
};

// times on one monotonic clock [s]; < 0 = never received
struct HandleGateInputs
{
  double now{0.0};
  double scenario_t{-1.0};
  std::string scenario;
  double hazard_t{-1.0};
  bool hazard_on{false};
  double odom_t{-1.0};
  double x{0.0};
  double y{0.0};
  double speed{0.0};
  bool has_route{false};
  double goal_x{0.0};
  double goal_y{0.0};
};

class HandleGate
{
public:
  explicit HandleGate(const HandleGateParams & params) : params_(params) {}
  // true = the handle stage acts on this frame. `change` = "on: <why>" / "off: <why>" when the state changed, else empty.
  bool update(const HandleGateInputs & in, std::string & change);
  bool open() const { return open_; }
  const HandleGateParams & params() const { return params_; }

private:
  HandleGateParams params_;
  bool open_{false};
  double last_want_t_{-1.0};
};

// The input with the dropped points removed; every kept point's bytes and the order are unchanged.
sensor_msgs::msg::PointCloud2 remove_points(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::vector<bool> & drop, bool keep_dropped = false);

}  // namespace autoware::near_weak_return_filter

#endif  // AUTOWARE__NEAR_WEAK_RETURN_FILTER__NEAR_WEAK_RETURN_FILTER_HPP_
