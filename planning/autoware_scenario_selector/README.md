# autoware_scenario_selector

## scenario_selector_node

`scenario_selector_node` is a node that switches trajectories from each scenario.

### Input topics

| Name                             | Type                                  | Description                                           |
| -------------------------------- | ------------------------------------- | ----------------------------------------------------- |
| `~input/lane_driving/trajectory` | autoware_planning_msgs::Trajectory    | trajectory of LaneDriving scenario                    |
| `~input/parking/trajectory`      | autoware_planning_msgs::Trajectory    | trajectory of Parking scenario                        |
| `~input/lanelet_map`             | autoware_map_msgs::msg::LaneletMapBin |                                                       |
| `~input/route`                   | autoware_planning_msgs::LaneletRoute  | route and goal pose                                   |
| `~input/odometry`                | nav_msgs::Odometry                    | for checking whether vehicle is stopped               |
| `~input/parking/completed`       | std_msgs::String                      | the parking task the parking planner has completed, or empty |

### Parking tasks

With Parking the selector names the task in `activating_scenarios`: the move and the route message it belongs to (`PullIn <uuid> <stamp>`
at a customer beside the lane, `Spot <uuid> <stamp>` at a registered spot, out of it or into it; `parking_task` in
`autoware_freespace_planner/ends_with_pull_in.hpp`). The parking planner does what is ordered and answers with the name of what it has
completed; then the selector says `Done <name>` beside it, and the arrival check of the mission planner listens to that alone. What names
another task says nothing about this one: a new route can come at any moment, and nobody knows which program has it first.
A pull-in is let go when the route gets another goal, or when the vehicle is 16 m or more from the goal (driven away by hand).

### Output topics

| Name                 | Type                               | Description                                    |
| -------------------- | ---------------------------------- | ---------------------------------------------- |
| `~output/scenario`   | tier4_planning_msgs::Scenario      | current scenario and scenarios to be activated |
| `~output/trajectory` | autoware_planning_msgs::Trajectory | trajectory to be followed                      |
| `~output/is_parking_move` | autoware_internal_debug_msgs::BoolStamped | with every scenario: it parks, pulls in or pulls out. True in the scenario Parking, and in LaneDriving while the vehicle stands and start_planner (`~input/start_planner_status`, not older than 1 s) looks for a way. False from the first movement on |

### Output TFs

None

### How to launch

1. Write your remapping info in `scenario_selector.launch` or add args when executing `roslaunch`
2. `roslaunch autoware_scenario_selector scenario_selector.launch`
   - If you would like to use only a single scenario, `roslaunch autoware_scenario_selector dummy_scenario_selector_{scenario_name}.launch`

### Parameters

{{ json_to_markdown("planning/autoware_scenario_selector/schema/scenario_selector.schema.json") }}

### Flowchart

```plantuml
@startuml
title onTimer
start

:get current pose;

if (all input data are ready?) then (yes)
else (no)
  stop
endif

if (scenario is initialized?) then (yes)
else (no)
  :initialize scenario;
endif

:select scenario;

:publish scenario;

:extract scenario trajectory;

if (scenario trajectory is empty?) then (yes)
else (no)
  :publish trajectory;
endif

stop
@enduml
```

```plantuml
@startuml
title Scenario Transition
start

if (current_scenario is completed?\n()) then (yes)
else (no)
  stop
endif

' Empty
if (scenario is initialized?) then (yes)
else (no)
  if (is in lane?) then (yes)
    :set LaneDriving;
  else (no)
    :set Parking;
  endif

  stop
endif

' LaneDriving
if (current scenario is LaneDriving?) then (yes)
  if (is in parking lot & goal is not in lane, or is at a goal in a lane where it pulls in?) then (yes)
    :set Parking;
    stop
  endif
endif

' Parking
if (current scenario is Parking?) then (yes)
  if (parking is completed and is in lane?) then (yes)
    :set LaneDriving;
    stop
  endif
endif

:continue previous scenario;

stop
@enduml
```
