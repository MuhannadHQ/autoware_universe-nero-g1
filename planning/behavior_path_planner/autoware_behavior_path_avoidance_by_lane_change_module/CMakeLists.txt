cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_path_avoidance_by_lane_change_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_path_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/scene.cpp
  src/manager.cpp
  src/interface.cpp
)

if(BUILD_TESTING)
  ament_add_ros_isolated_gmock(test_${PROJECT_NAME}
    test/test_behavior_path_planner_node_interface.cpp
  )

  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}
  )

  target_include_directories(test_${PROJECT_NAME} PRIVATE src)

  # a program of its own: the settings of the environment are read once in a program
  ament_add_ros_isolated_gmock(test_side_within_a_cycle
    test/test_side_within_a_cycle.cpp
  )
  target_link_libraries(test_side_within_a_cycle ${PROJECT_NAME})
  target_include_directories(test_side_within_a_cycle PRIVATE src)
endif()

ament_auto_package(INSTALL_TO_SHARE config)
