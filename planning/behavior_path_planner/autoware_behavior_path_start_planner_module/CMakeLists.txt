cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_path_start_planner_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_path_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/start_planner_module.cpp
  src/manager.cpp
  src/pull_out_planner_base.cpp
  src/freespace_pull_out.cpp
  src/geometric_pull_out.cpp
  src/shift_pull_out.cpp
  src/join_curve.cpp
  src/data_structs.cpp
  src/util.cpp
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Add test helper library
  ament_auto_add_library(start_planner_test_helper SHARED
    test/src/start_planner_test_helper.cpp
  )
  target_include_directories(start_planner_test_helper PUBLIC
    test/include
  )

  file(GLOB_RECURSE TEST_SOURCES test/*.cpp)
  list(FILTER TEST_SOURCES EXCLUDE REGEX "/test/car/")
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
    ${TEST_SOURCES}
  )
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME}
    start_planner_test_helper
  )

  # the same planner with the car's settings of the join (nero_switches.sh): read once per program, so a program of its own
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}_car
    test/car/test_shift_pull_out_car.cpp
    test/test_join_curve.cpp
    ENV NERO_SP_HEADING_JOIN=18,4,0.18,30,2 NERO_BPP_OFFROUTE_START=1 NERO_SP_SOFT_ZONE=0.5,2.0 NERO_SP_JOIN_FROM_ROBOT=1
        NERO_SP_DEPARTURE_OVERRIDE=1 NERO_SP_OVERBOUND=1 NERO_SP_FIRST_COST=1 NERO_SP_STEEP_ARC=1 NERO_SP_HOLD_BESIDE=1.5,60,0.5
  )
  target_link_libraries(test_${PROJECT_NAME}_car ${PROJECT_NAME}
    start_planner_test_helper
  )
endif()

ament_auto_package(INSTALL_TO_SHARE config)
