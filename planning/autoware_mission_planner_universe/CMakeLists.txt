cmake_minimum_required(VERSION 3.14)
project(autoware_mission_planner_universe)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(goal_pose_visualizer_component SHARED
  src/goal_pose_visualizer/goal_pose_visualizer.cpp
)

rclcpp_components_register_node(goal_pose_visualizer_component
  PLUGIN "autoware::mission_planner_universe::GoalPoseVisualizer"
  EXECUTABLE goal_pose_visualizer
)

ament_auto_add_library(${PROJECT_NAME}_component SHARED
  src/mission_planner/arrival_checker.cpp
  src/mission_planner/service_utils.cpp
  src/mission_planner/mission_planner.cpp
  src/mission_planner/route_selector.cpp
)

rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN "autoware::mission_planner_universe::MissionPlanner"
  EXECUTABLE mission_planner
)

rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN "autoware::mission_planner_universe::RouteSelector"
  EXECUTABLE route_selector
)

ament_auto_add_library(stop_order_component SHARED
  src/stop_order/best_order.cpp
  src/stop_order/stop_order.cpp
)

rclcpp_components_register_node(stop_order_component
  PLUGIN "autoware::mission_planner_universe::stop_order::StopOrder"
  EXECUTABLE stop_order
)

ament_auto_add_library(${PROJECT_NAME}_lanelet2_plugins SHARED
  src/lanelet2_plugins/default_planner.cpp
  src/lanelet2_plugins/utility_functions.cpp
)
pluginlib_export_plugin_description_file(autoware_mission_planner_universe plugins/plugin_description.xml)

if(BUILD_TESTING)
  find_package(autoware_scenario_selector REQUIRED)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
  test/test_lanelet2_plugins_default_planner.cpp
  test/test_utility_functions.cpp
  test/test_best_order.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}_lanelet2_plugins
    stop_order_component
  )
  ament_target_dependencies(test_${PROJECT_NAME}
    autoware_test_utils
  )

  # when it has arrived, with the vehicle's switch that lets the arrival wait for parking
  ament_add_ros_isolated_gtest(test_arrival_checker
    test/test_arrival_checker.cpp
    ENV NERO_MISSION_ARRIVAL_WAIT_PARKING=1
  )
  target_link_libraries(test_arrival_checker
    ${PROJECT_NAME}_component
  )

  # which parking move it is, for which trip, and when it is over: scenario selector, parking planner and arrival check
  # together, with the vehicle's switches for them (read from the environment once per process)
  ament_add_ros_isolated_gtest(test_parking_task
    test/test_parking_task.cpp
    TIMEOUT 400  # [s] both orders one after the other, most of it is a vehicle that stands
    ENV
      NERO_MISSION_ARRIVAL_WAIT_PARKING=1
      NERO_PARK_SPOT_OFFLANE=1
      NERO_BPP_EXIT_RUN=1.2
      NERO_BPP_PARK_PAST=2.7,2.0,0.8,1.0
      NERO_SCSEL_EXIT_ROLL=4.5,15,1.5,0.3
      NERO_SCSEL_EXIT_WAIT=20
      NERO_SCSEL_PARK_ROLL=0.25,0.45
      NERO_FREESPACE_EXIT=8,3.9,0.2,20
      NERO_FREESPACE_ROLL_IN=0.45,0.3
      NERO_FREESPACE_KEEP_PLAN=1.0
      NERO_FREESPACE_SEARCH_HOLD=0.2
      NERO_FREESPACE_MIN_SEGMENT=1.5,1.0,0.5,20
      NERO_FREESPACE_STRAIGHT_FWD_MIN_M=1.2
      NERO_FREESPACE_ONE_MOVE=2.4,4.0,1.5,3.6,0,1,0.25
      NERO_FREESPACE_PARKED_BOX=0.6,0.9,15
      NERO_PARK_SWING=3.0,1.0,12,5.4,0
      NERO_PARK_PASS=0.5,4,3.6
  )
  target_link_libraries(test_parking_task
    ${PROJECT_NAME}_component
  )
  ament_target_dependencies(test_parking_task
    autoware_freespace_planner
    autoware_scenario_selector
    autoware_test_utils
  )
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
