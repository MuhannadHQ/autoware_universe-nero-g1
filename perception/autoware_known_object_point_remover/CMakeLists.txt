cmake_minimum_required(VERSION 3.14)
project(autoware_known_object_point_remover)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(PCL REQUIRED COMPONENTS common)

include_directories(
  SYSTEM
    ${PCL_INCLUDE_DIRS}
)

ament_auto_add_library(${PROJECT_NAME} SHARED
  lib/known_object_point_remover.cpp
  src/known_object_point_remover_node.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${PCL_LIBRARIES}
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::known_object_point_remover::KnownObjectPointRemoverNode"
  EXECUTABLE known_object_point_remover_node
)

if(BUILD_TESTING)
  ament_auto_add_gtest(test_${PROJECT_NAME}
    test/test_known_object_point_remover.cpp
  )
endif()

ament_auto_package(
  INSTALL_TO_SHARE
    config
    launch
)
