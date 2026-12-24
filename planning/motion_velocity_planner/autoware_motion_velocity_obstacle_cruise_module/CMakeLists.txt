cmake_minimum_required(VERSION 3.14)
project(autoware_motion_velocity_obstacle_cruise_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_motion_velocity_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(autoware_lanelet2_extension REQUIRED)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME} test/test_cut_in.cpp test/test_nero_kerb.cpp)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME})
  ament_target_dependencies(test_${PROJECT_NAME} autoware_lanelet2_extension)
  target_compile_definitions(test_${PROJECT_NAME} PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()

ament_auto_package(INSTALL_TO_SHARE config)
