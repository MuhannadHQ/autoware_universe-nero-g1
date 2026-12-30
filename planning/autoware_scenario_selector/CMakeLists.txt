cmake_minimum_required(VERSION 3.14)
project(autoware_scenario_selector)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/node.cpp
  src/parking_move.cpp
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "autoware::scenario_selector::ScenarioSelectorNode"
  EXECUTABLE ${PROJECT_NAME}_node
)

if(BUILD_TESTING)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
    test/test_${PROJECT_NAME}_node_interface.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}
  )

  # pulling in at a customer, with the vehicle's switches for the hand-overs on the roll (read once per process)
  ament_add_ros_isolated_gtest(test_pull_in_handover
    test/test_pull_in_handover.cpp
    TIMEOUT 150  # [s] most of it is a vehicle that stands: 5 s before lane driving hands over
    ENV
      NERO_SCSEL_PARK_ROLL=0.25,0.45
      NERO_SCSEL_EXIT_ROLL=4.5,15,1.5,0.3
      NERO_SCSEL_EXIT_WAIT=20
  )
  target_link_libraries(test_pull_in_handover
    ${PROJECT_NAME}
  )

  ament_add_ros_isolated_gtest(test_parking_move
    test/test_parking_move.cpp
  )
  target_link_libraries(test_parking_move
    ${PROJECT_NAME}
  )

  ament_add_ros_isolated_gtest(test_parking_move_node
    test/test_parking_move_node.cpp
  )
  target_link_libraries(test_parking_move_node
    ${PROJECT_NAME}
  )
endif()

ament_auto_package(INSTALL_TO_SHARE
  launch
  config
)
