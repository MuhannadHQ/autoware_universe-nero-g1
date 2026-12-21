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

// [nero 2026-12-17 HANDLEDOTS] The right door's handle stands in the right Airy's rearward beams. A beam that clips it
// returns a mix of the handle and what is behind it: 1-6 dots a frame 0.1-2.2 m behind the rear bump, in free air. Each
// one is an obstacle to the parking planner (12-14 18:55, 12-16 12:38 / 21:14: no self-park). All dots read (10-12, 12-14 ..
// 12-17: 7,000) lie on beams through the handle, intensity 4-18 (real things behind the robot: 26-235). A return is a HANDLE
// DOT when ALL hold (base_link, the right Airy only):
//  - min_x < x < max_x (behind the body, near), and the line from the lidar to it crosses the handle's window
//    (min_y..max_y, min_z..max_z at x = plane_x): 9 x 31 cm where the dots are,
//  - its intensity is at most max_intensity (izpark-16 2026-12-20: a brighter return is never dropped; it counts as a real
//    return, for the count below and as a neighbour),
//  - at most max_returns returns on those beams in that x range in the frame: a real object on those beams returns in all of
//    them (a 3 cm rod: 16 or more, a leg: 44 or more) and then nothing is dropped,
//  - no other return within neighbor_radius of it: the edge of an object that reaches into the window is kept.
// Off (handle.enabled false) = the component exactly as before.
struct HandleParams
{
  bool enabled{false};
  double lidar_x{0.609};  // [m] the right Airy's optical centre (sensor_kit_calibration.yaml + 0.0661 m up its axis)
  double lidar_y{-0.183};
  double lidar_z{0.717};
  double plane_x{-0.14};  // [m] the handle (raw cloud 10-12: x -0.16..-0.07, y -0.27..-0.23, z 0.59..0.83)
  double min_y{-0.29};
  double max_y{-0.20};    // izpark-16: dots crossed up to -0.203 (12-17) and down to z 0.545: was -0.21 / 0.57
  double min_z{0.54};
  double max_z{0.85};
  double max_x{-0.3};     // [m] the body self-crop's rear end
  double min_x{-2.2};     // [m] farther returns on these beams are never touched (dots seen to -2.16; was -2.0)
  double max_intensity{20.0};  // izpark-16: a brighter return is never a handle dot (dots 4-18); < 0 = no intensity test
  int max_returns{8};
  double neighbor_radius{0.3};  // [m] wider than the strip, and the row spacing on the flat top of something low
};

struct HandleStats
{
  size_t candidates{0};  // near returns on the handle's beams (any intensity)
  size_t dots{0};
};

// true = a handle dot. std::nullopt when there is nothing to drop or the cloud lacks x / y / z as float32.
std::optional<std::vector<bool>> find_handle_dots(
  const sensor_msgs::msg::PointCloud2 & cloud, const HandleParams & params, HandleStats & stats);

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
