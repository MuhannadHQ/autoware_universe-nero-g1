cmake_minimum_required(VERSION 3.14)
project(autoware_freespace_planner)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(freespace_planner_node SHARED
  src/autoware_freespace_planner/freespace_planner_node.cpp
  src/autoware_freespace_planner/ground_seen.cpp
  src/autoware_freespace_planner/people.cpp
  src/autoware_freespace_planner/pull_in.cpp
  src/autoware_freespace_planner/room.cpp
  src/autoware_freespace_planner/utils.cpp
)

rclcpp_components_register_node(freespace_planner_node
  PLUGIN "autoware::freespace_planner::FreespacePlannerNode"
  EXECUTABLE freespace_planner
)

if(BUILD_TESTING)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
    test/test_freespace_planner_node_interface.cpp
    test/test_freespace_planner_utils.cpp
    test/test_freespace_planner.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}
    freespace_planner_node
  )

  # how much room the vehicle leaves to people
  ament_add_ros_isolated_gtest(test_people
    test/people/test_people.cpp
  )
  target_link_libraries(test_people
    freespace_planner_node
  )

  # how fast it may roll with the room it has
  ament_add_ros_isolated_gtest(test_room
    test/room/test_room.cpp
  )
  target_link_libraries(test_room
    freespace_planner_node
  )

  # the way out of a parking spot onto a lane (its switches are read once per process: a program of its own)
  ament_add_ros_isolated_gtest(test_exit_onto_lane
    test/exit_onto_lane/test_exit_onto_lane.cpp
  )
  target_link_libraries(test_exit_onto_lane
    freespace_planner_node
  )

  # with the one move out of a spot (read from the environment once per process)
  ament_add_ros_isolated_gtest(test_way_out_of_spot
    test/way_out_of_spot/test_way_out_of_spot.cpp
    ENV NERO_FREESPACE_ONE_MOVE=2.4,4.0,1.5,3.6,0,1,0.25
  )
  target_link_libraries(test_way_out_of_spot
    freespace_planner_node
  )

  # what happens at a change of direction
  ament_add_ros_isolated_gtest(test_turning_point
    test/turning_point/test_turning_point.cpp
  )
  target_link_libraries(test_turning_point
    freespace_planner_node
  )

  # where the vehicle really stands, beside its plan
  ament_add_ros_isolated_gtest(test_real_body
    test/real_body/test_real_body.cpp
  )
  target_link_libraries(test_real_body
    freespace_planner_node
  )

  # with the holds for road users (read from the environment once per process)
  ament_add_ros_isolated_gtest(test_car_behind
    test/car_behind/test_car_behind.cpp
    ENV
      NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S=1.0
      NERO_FREESPACE_ONE_MOVE=2.4,4.0,1.5,3.6,0,1,0.25
      NERO_FREESPACE_PREDICTED_HOLD_S=8,3
      NERO_FREESPACE_PREDICTED_HOLD_MOVING=1
  )
  target_link_libraries(test_car_behind
    freespace_planner_node
  )

  # a place along the lane, with the vehicle's switches for one move (read from the environment once per process)
  ament_add_ros_isolated_gtest(test_place_along_lane
    test/place_along_lane/test_ground_seen.cpp
    test/place_along_lane/test_place_along_lane.cpp
    ENV
      NERO_FREESPACE_ONE_MOVE=2.4,4.0,1.5,3.6,0,1,0.25
      NERO_BPP_PARK_PAST=2.7,2.0,0.8,1.0
      NERO_PARK_SWING=3.0,1.0,12,5.4,0
      NERO_PARK_PASS=0.5,4,3.6
  )
  target_link_libraries(test_place_along_lane
    freespace_planner_node
  )

  # pulling in at a customer, with the vehicle's switches for one move and for the way out of the spot at home (read from the environment
  # once per process)
  ament_add_ros_isolated_gtest(test_pull_in
    test/pull_in/test_pull_in.cpp
    TIMEOUT 240  # [s] one of its tests stands for 90 s of looking: 60 s in all on the car's computer
    ENV
      NERO_FREESPACE_EXIT=8,3.9,0.2,20
      NERO_FREESPACE_PREDICTED_HOLD_S=8,3
      NERO_FREESPACE_ONE_MOVE=2.4,4.0,1.5,3.6,0,1,0.25
      NERO_FREESPACE_PARKED_BOX=0.6,0.9,15
      NERO_BPP_PARK_PAST=2.7,2.0,0.8,1.0
      NERO_PARK_SWING=3.0,1.0,12,5.4,0
      NERO_PARK_PASS=0.5,4,3.6
  )
  target_link_libraries(test_pull_in
    freespace_planner_node
  )

  # how fast it rolls while it pulls in, with the parking switches of the car (its nero_switches.sh, 2026-12-30)
  ament_add_ros_isolated_gtest(test_pull_in_speed
    test/pull_in_speed/test_pull_in_speed.cpp
    ENV
      NERO_FREESPACE_EXIT=8,3.9,0.2,20
      NERO_FREESPACE_GOAL_SLIDE_M=0.8
      NERO_FREESPACE_HALF_CELL=1
      NERO_FREESPACE_KEEP_PLAN=1.0
      NERO_FREESPACE_MIN_SEGMENT=1.5,1.0,0.5,20
      NERO_FREESPACE_ONE_MOVE=2.4,4.0,1.5,3.6,0,1,0.25
      NERO_FREESPACE_ONE_MOVE_CREEP=1.0,2.0,2.5
      NERO_FREESPACE_PARKED_BOX=0.6,0.9,15
      NERO_FREESPACE_PREDICTED_HOLD_MOVING=1
      NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S=1.0
      NERO_FREESPACE_PREDICTED_HOLD_S=8,3
      NERO_FREESPACE_REPARK_DEG=3
      NERO_FREESPACE_ROLL_IN=0.45,0.3
      NERO_FREESPACE_SEARCH_HOLD=0.2
      NERO_FREESPACE_STALL_S=5
      NERO_FREESPACE_START_ESCAPE=1,3
      NERO_FREESPACE_STRAIGHT_FWD_MIN_M=1.2
      NERO_FREESPACE_STRAIGHT_IN=1.2,0.25
      NERO_FREESPACE_STRAIGHT_IN_STOP=1
      NERO_FREESPACE_STRAIGHT_IN_WAIT_S=10
      NERO_BPP_PARK_PAST=2.7,2.0,0.8,1.0
      NERO_PARK_PASS=0.5,4,3.6
      NERO_PARK_SHORT_REVERSE=0.2
      NERO_PARK_SPOT_OFFLANE=1
      NERO_PARK_SWING=3.0,1.0,12,5.4,0
  )
  target_link_libraries(test_pull_in_speed
    freespace_planner_node
  )

  # with the creep out of a spot (read from the environment once per process)
  ament_add_ros_isolated_gtest(test_creep_out
    test/creep_out/test_creep_out.cpp
    ENV
      NERO_FREESPACE_ONE_MOVE_CREEP=1.0,2.0,2.5
      NERO_FREESPACE_KEEP_PLAN=1.0
      NERO_FREESPACE_PREDICTED_HOLD_S=8,3
      NERO_FREESPACE_PREDICTED_HOLD_MOVING=1
      NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S=1.0
  )
  target_link_libraries(test_creep_out
    freespace_planner_node
  )
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)
