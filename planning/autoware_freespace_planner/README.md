# The `autoware_freespace_planner`

## freespace_planner_node

`freespace_planner_node` is a global path planner node that plans trajectory
in the space having static/dynamic obstacles. This node is currently based on
Hybrid A\* search algorithm in `freespace_planning_algorithms` package.
Other algorithms such as rrt\* will be also added and selectable in the future.

**Note**
Due to the constraint of trajectory following, the output trajectory will be split to include only the single direction path.
In other words, the output trajectory doesn't include both forward and backward trajectories at once.

### Input topics

| Name                    | Type                          | Description                                               |
| ----------------------- | ----------------------------- | --------------------------------------------------------- |
| `~input/route`          | autoware_planning_msgs::Route | route and goal pose                                       |
| `~input/occupancy_grid` | nav_msgs::OccupancyGrid       | costmap, for drivable areas                               |
| `~input/seen_ground`    | nav_msgs::OccupancyGrid       | 0 = a lidar has seen the ground, -1 = an edge lies there or may; for all ways off the lane |
| `~input/odometry`       | nav_msgs::Odometry            | vehicle velocity, for checking whether vehicle is stopped |
| `~input/scenario`       | tier4_planning_msgs::Scenario | scenarios to be activated, and which parking task it is   |

### Output topics

| Name                                 | Type                               | Description                                             |
| ------------------------------------ | ---------------------------------- | ------------------------------------------------------- |
| `~output/trajectory`                 | autoware_planning_msgs::Trajectory | trajectory to be followed                               |
| `~output/completed`                  | std_msgs::String                   | the parking task it has completed, or empty; every cycle |
| `/planning/planning_factors/pull_in` | PlanningFactorArray                | why the vehicle stands without a way while it pulls in  |

### Pulling in

A route that ends on a lane, not in a registered spot: at the end of the route the vehicle looks for a place to the right of the lane,
parallel to it: the nearest to the goal along the lane, and there the furthest to the right. It drives past it and backs into it once, or
backs into it from where it stands. It never uses the search for this. It leaves its line, ahead or back, only over ground a lidar has seen on
the way there (`GroundSeen`): it keeps the ground seen since the route began, as far as the costmap reaches, and forgets all when the
position jumps. It never stands between a waiting person and the house, nor in front of a car that waits to come out, and keeps 1 m to people
where there is room. Without a place it stays in the lane and has arrived. The place changes once at most; half-way into it the vehicle never
says it has arrived.

No parking lot has to be drawn in the map: `pull_in_area()` (`ends_with_pull_in.hpp`) is the ground round the goal the costmap opens for it.

### Output TFs

None

### How to launch

1. Write your remapping info in `freespace_planner.launch` or add args when executing `roslaunch`
2. `roslaunch freespace_planner freespace_planner.launch`

### Parameters

{{json_to_markdown("planning/autoware_freespace_planner/schema/freespace_planner.schema.json")}}

#### Node parameters

| Parameter                    | Type   | Description                                                                     |
| ---------------------------- | ------ | ------------------------------------------------------------------------------- |
| `planning_algorithms`        | string | algorithms used in the node                                                     |
| `vehicle_shape_margin_m`     | float  | collision margin in planning algorithm                                          |
| `update_rate`                | double | timer's update rate                                                             |
| `waypoints_velocity`         | double | velocity in output trajectory (currently, only constant velocity is supported)  |
| `th_arrived_distance_m`      | double | threshold distance to check if vehicle has arrived at the trajectory's endpoint |
| `th_stopped_time_sec`        | double | threshold time to check if vehicle is stopped                                   |
| `th_stopped_velocity_mps`    | double | threshold velocity to check if vehicle is stopped                               |
| `th_course_out_distance_m`   | double | threshold distance to check if vehicle is out of course                         |
| `th_obstacle_time_sec`       | double | threshold time to check if obstacle is on the trajectory                        |
| `vehicle_shape_margin_m`     | double | vehicle margin                                                                  |
| `replan_when_obstacle_found` | bool   | whether replanning when obstacle has found on the trajectory                    |
| `replan_when_course_out`     | bool   | whether replanning when vehicle is out of course                                |
| `pull_in.fastest_backwards_mps` | double | [m/s] the fastest it asks for in reverse while it pulls in at a customer (setting off, the velocity smoother goes over it for a moment); no other parking move is limited by it |

#### Planner common parameters

| Parameter                 | Type   | Description                                        |
| ------------------------- | ------ | -------------------------------------------------- |
| `time_limit`              | double | time limit of planning                             |
| `maximum_turning_ratio`   | double | max ratio of actual turning range to use           |
| `turning_steps`           | double | number of turning steps within turning range       |
| `theta_size`              | double | the number of angle's discretization               |
| `lateral_goal_range`      | double | goal range of lateral position                     |
| `longitudinal_goal_range` | double | goal range of longitudinal position                |
| `angle_goal_range`        | double | goal range of angle                                |
| `curve_weight`            | double | additional cost factor for curve actions           |
| `reverse_weight`          | double | additional cost factor for reverse actions         |
| `direction_change_weight` | double | additional cost factor for switching direction     |
| `obstacle_threshold`      | double | threshold for regarding a certain grid as obstacle |

#### A\* search parameters

| Parameter                   | Type   | Description                                             |
| --------------------------- | ------ | ------------------------------------------------------- |
| `search_method`             | string | method of searching, start to goal or vice versa        |
| `only_behind_solutions`     | bool   | whether restricting the solutions to be behind the goal |
| `use_back`                  | bool   | whether using backward trajectory                       |
| `adapt_expansion_distance`  | bool   | if true, adapt expansion distance based on environment  |
| `expansion_distance`        | double | length of expansion for node transitions                |
| `near_goal_distance`        | double | near goal distance threshold                            |
| `distance_heuristic_weight` | double | heuristic weight for estimating node's cost             |
| `smoothness_weight`         | double | cost factor for change in curvature                     |
| `obstacle_distance_weight`  | double | cost factor for distance to obstacle                    |
| `goal_lat_distance_weight`  | double | cost factor for lateral distance from goal              |

#### RRT\* search parameters

<!-- cspell:ignore Gammell -->

| Parameter               | Type   | Description                                                                   |
| ----------------------- | ------ | ----------------------------------------------------------------------------- |
| `max planning time`     | double | maximum planning time [msec] (used only when `enable_update` is set `true`)   |
| `enable_update`         | bool   | whether update after feasible solution found until `max_planning time` elapse |
| `use_informed_sampling` | bool   | Use informed RRT\* (of Gammell et al.)                                        |
| `neighbor_radius`       | double | neighbor radius of RRT\* algorithm                                            |
| `margin`                | double | safety margin ensured in path's collision checking in RRT\* algorithm         |

### Flowchart

```plantuml
@startuml
title onTimer
start

if (all input data are ready?) then (yes)
else (no)
  stop
endif

if (scenario is active?) then (yes)
else (no)
  :reset internal data;
  stop
endif

:get current pose;

if (replan is required?) then (yes)
  :reset internal data;
  :publish stop trajectory before planning new trajectory;
  :plan new trajectory;
else (no)
endif


if (vehicle is stopped?) then (yes)
  stop
else (no)
endif

:split trajectory\n(internally managing the state);

:publish trajectory;

stop
@enduml
```
