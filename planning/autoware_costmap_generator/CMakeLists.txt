cmake_minimum_required(VERSION 3.14)
project(autoware_costmap_generator)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(PCL REQUIRED COMPONENTS common io)
find_package(FLANN REQUIRED)

include_directories(
  include
  SYSTEM
  ${GRID_MAP_INCLUDE_DIR}
  ${PCL_COMMON_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

ament_auto_add_library(costmap_generator_lib SHARED
  src/utils/points_to_costmap.cpp
  src/utils/objects_to_costmap.cpp
  src/utils/object_map_utils.cpp
  src/utils/ground_scan.cpp
  src/utils/measured_ground.cpp
  src/utils/false_echoes.cpp
)
target_link_libraries(costmap_generator_lib
  ${PCL_LIBRARIES}
  FLANN::FLANN
)

if(${PCL_VERSION} GREATER_EQUAL 1.12.1)
  find_package(Qhull REQUIRED)
  target_link_libraries(costmap_generator_lib
    QHULL::QHULL
  )
endif()

generate_parameter_library(costmap_generator_node_parameters
  param/costmap_generator_node_parameters.yaml
)

ament_auto_add_library(costmap_generator_node SHARED
  src/costmap_generator.cpp
)
target_link_libraries(costmap_generator_node
  ${PCL_LIBRARIES}
  costmap_generator_lib
  costmap_generator_node_parameters
)
target_compile_options(costmap_generator_node PUBLIC
  -Wno-error=deprecated-declarations
)

rclcpp_components_register_node(costmap_generator_node
  PLUGIN "autoware::costmap_generator::CostmapGenerator"
  EXECUTABLE costmap_generator
)

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)

  ament_add_ros_isolated_gtest(test_costmap_generator_lib
    test/test_points_to_costmap.cpp
    test/test_objects_to_costmap.cpp
    test/test_object_map_utils.cpp
    test/test_ground_scan.cpp
    test/test_measured_ground.cpp
    test/test_false_echoes.cpp
  )
  target_link_libraries(test_costmap_generator_lib
    costmap_generator_lib
  )

  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
    test/test_costmap_generator.cpp
    TIMEOUT 180  # over the topics, by the clock: 1.5 s a drive
  )
  target_link_libraries(test_${PROJECT_NAME}
    costmap_generator_node
    costmap_generator_node_parameters
  )
  target_compile_options(test_${PROJECT_NAME} PUBLIC
    -Wno-error=deprecated-declarations
  )

  ament_add_ros_isolated_gtest(test_own_vehicle
    test/test_own_vehicle.cpp
    TIMEOUT 180  # with a memory checker a map takes seconds
  )
  target_link_libraries(test_own_vehicle
    costmap_generator_node
    costmap_generator_node_parameters
  )
  target_compile_options(test_own_vehicle PUBLIC
    -Wno-error=deprecated-declarations
  )
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)
