# costmap_generator

## costmap_generator_node

This node reads `PointCloud` and/or `DynamicObjectArray` and creates an `OccupancyGrid` and `GridMap`. `VectorMap(Lanelet2)` is optional.

### Input topics

| Name                      | Type                                       | Description                                                                  |
| ------------------------- | ------------------------------------------ | ---------------------------------------------------------------------------- |
| `~input/objects`          | autoware_perception_msgs::PredictedObjects | predicted objects, for obstacles areas                                       |
| `~input/points_no_ground` | sensor_msgs::PointCloud2                   | ground-removed points, for obstacle areas which can't be detected as objects |
| `lidar_topics`            | sensor_msgs::PointCloud2                   | every lidar's own points, the ground's too, for the ground (a parameter)      |
| `~input/vector_map`       | autoware_map_msgs::msg::LaneletMapBin      | vector map, for drivable areas                                               |
| `~input/route`            | autoware_planning_msgs::msg::LaneletRoute  | where it ends the vehicle may pull in beside the lane: an area no map has    |
| `~input/scenario`         | tier4_planning_msgs::Scenario              | scenarios to be activated, for node activation                               |

### Output topics

| Name                     | Type                    | Description                                        |
| ------------------------ | ----------------------- | -------------------------------------------------- |
| `~output/grid_map`       | grid_map_msgs::GridMap  | costmap as GridMap, values are from 0.0 to 1.0     |
| `~output/occupancy_grid` | nav_msgs::OccupancyGrid | costmap as OccupancyGrid, values are from 0 to 100 |
| `~output/seen_ground`    | nav_msgs::OccupancyGrid | the same cells: 0 = seen ground, 100 = not seen, -1 = an edge: closed, or between two grounds of different height |

### Output TFs

None

### The vehicle's own parts

This map is for the parking moves. The vehicle stands among its own parts when they start and end, and it is no obstacle to itself: a point with the return type 255 (own vehicle, written by `crop_box_filter`, see its `own_part`) does not occupy a cell, and it is left out where the ground is measured (`lidar_topics`). Every other point does, also one without a return type.

Nor are false echoes an obstacle: beside a shiny car a lidar reports weak dots in the empty air (2026-12-31, T-2181: a pull-in stopped half-way for them). `utils/false_echoes.hpp` finds them in the scans of one moment. They are weak, hardly any beam beside them comes back from there, no other lidar measures anything there and a lidar looks through the place: another one, or their own with beams of the last 0.6 s close round every dot, on all sides. All of that together; when one of it is not so or not known, the point stays an obstacle.

### How to launch

1. Execute the command `source install/setup.bash` to setup the environment

2. Run `ros2 launch costmap_generator costmap_generator.launch.xml` to launch the node

### Parameters

| Name                         | Type   | Description                                                                                    |
| ---------------------------- | ------ | ---------------------------------------------------------------------------------------------- |
| `update_rate`                | double | timer's update rate                                                                            |
| `activate_by_scenario`       | bool   | if true, activate by scenario = parking. Otherwise, activate if vehicle is inside parking lot, or at the end of a route that ends with pulling in. |
| `use_objects`                | bool   | whether using `~input/objects` or not                                                          |
| `use_points`                 | bool   | whether using `~input/points_no_ground` or not                                                 |
| `use_wayarea`                | bool   | whether using `wayarea` from `~input/vector_map` or not                                        |
| `use_parkinglot`             | bool   | whether using `parkinglot` from `~input/vector_map` or not                                     |
| `costmap_frame`              | string | created costmap's coordinate                                                                   |
| `vehicle_frame`              | string | vehicle's coordinate                                                                           |
| `map_frame`                  | string | map's coordinate                                                                               |
| `grid_min_value`             | double | minimum cost for gridmap                                                                       |
| `grid_max_value`             | double | maximum cost for gridmap                                                                       |
| `grid_resolution`            | double | resolution for gridmap                                                                         |
| `grid_length_x`              | int    | size of gridmap for x direction                                                                |
| `grid_length_y`              | int    | size of gridmap for y direction                                                                |
| `grid_position_x`            | int    | offset from coordinate in x direction                                                          |
| `grid_position_y`            | int    | offset from coordinate in y direction                                                          |
| `maximum_lidar_height_thres` | double | maximum height threshold for pointcloud data (relative to the vehicle_frame)                   |
| `minimum_lidar_height_thres` | double | minimum height threshold for pointcloud data (relative to the vehicle_frame)                   |
| `expand_polygon_size`        | double | [m] a box grows by this in length and in width, an outline by this outwards on all sides       |
| `expand_person_size`         | double | [m] a person grows by this outwards on all sides, whatever the class probability               |
| `lidar_topics`               | string[] | pointclouds of the single lidars with the ground in them, those of one moment with the same stamp |
| `lidar_frames`               | string[] | frame of each of `lidar_topics` |
| `lidar_heights`              | double[] | [m] how far along z of its frame the beams of each of `lidar_topics` start, as its driver counts it |
| `lidar_beams`                | double[] | [sr] solid angle of one beam of each of `lidar_topics`; 0 = not known, then nothing is taken for a false echo |
| `self_crop_box`              | double[] | [m] min x, max x, min y, max y of the box the lidars' driver takes the vehicle's own returns out of |
| `size_of_expansion_kernel`   | int    | kernel size for blurring effect on object's costmap                                            |

### The ground

An obstacle map says where something stands. A cell it leaves free can also be one no beam has reached, or have the edge of a kerb in it: the ground filter calls things obstacles from 0.2 m. So the ground itself is measured, on cells of 0.1 m, in every scan of every lidar on its own (`GroundScan`): between two lidars the heights of the same street differ by up to 0.1 m, inside one scan by 1 to 2 cm.

- A **patch** is 0.3 x 0.3 m of level returns. Its plane is laid through the patches it hangs together with; one with too few of them shares the plane of the patch beside it when it lies on it.
- A **step** is the first raised cell seen from a patch, within 0.6 m. Its height is that of the ground right behind the edge over the plane of the patch, drawn to it. From 0.105 m on (0.12 m less the error of the measure) the cell is closed in the costmap.
- The ground is **seen** within 0.2 m of a patch. Between two patches of different surfaces (a step apart where their planes meet) lies an edge no beam has met: a **hole**, it is not known and never seen. So no way leads from the one to the other.

What three of the last six scans say counts (`MeasuredGround`). A closed cell and a hole stay until both their sides are measured again and nothing lies between: the ring beside the vehicle goes blind just when the kerb is closest. With no scans for 0.6 s nothing is seen. When the costmap is not active everything is forgotten.

### Flowchart

```plantuml
@startuml
title onTimer
start

if (scenario is active?) then (yes)
else (no)
  stop
endif

:get current pose;

:set the center of costmap to current pose;

if (use wayarea or use parkinglot?) then (yes)
 :generate map primitives costmap;
endif

if (use objects?) then (yes)
 :generate objects costmap;
endif

if (use points?) then (yes)
 :generate points costmap;
endif

:measure the ground, generate steps costmap;

:combine costmap;

:publish costmap;

stop
@enduml
```
