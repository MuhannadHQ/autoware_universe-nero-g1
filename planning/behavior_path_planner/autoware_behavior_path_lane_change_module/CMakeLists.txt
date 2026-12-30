cmake_minimum_required(VERSION 3.14)
project(autoware_behavior_path_lane_change_module)

find_package(autoware_cmake REQUIRED)
autoware_package()
pluginlib_export_plugin_description_file(autoware_behavior_path_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/interface.cpp
  src/manager.cpp
  src/scene.cpp
  src/scene_angled_change.cpp
  src/scene_approval.cpp
  src/scene_gap_decision.cpp
  src/scene_lean.cpp
  src/scene_log.cpp
  src/scene_path_check.cpp
  src/scene_path_search.cpp
  src/scene_request.cpp
  src/scene_phase.cpp
  src/scene_side_plan.cpp
  src/scene_stop_point.cpp
  src/scene_wait.cpp
  src/scene_way_on.cpp
  src/decision/angled_change.cpp
  src/decision/car_filter.cpp
  src/decision/gap_decision.cpp
  src/decision/lane_frame.cpp
  src/decision/lean.cpp
  src/decision/side_ramp.cpp
  src/decision/start_zone.cpp
  src/decision/across.cpp
  src/decision/change_phase.cpp
  src/decision/stop_place.cpp
  src/decision/way_past.cpp
  src/decision/rear_view.cpp
  src/decision/wait_plan.cpp
  src/utils/calculation.cpp
  src/utils/change_log.cpp
  src/utils/decision_trace.cpp
  src/utils/health_publisher.cpp
  src/utils/lane_edge.cpp
  src/utils/markers.cpp
  src/utils/tunable.cpp
  src/utils/utils.cpp
  src/utils/path.cpp
)

if(BUILD_TESTING)
  ament_add_ros_isolated_gmock(test_${PROJECT_NAME}
    test/test_behavior_path_planner_node_interface.cpp
    test/test_angled_change.cpp
    test/test_change_log.cpp
    test/test_decision_trace.cpp
    test/test_gap_decision.cpp
    test/test_lane_edge.cpp
    test/test_lane_frame.cpp
    test/test_lean.cpp
    test/test_stop_place.cpp
    test/test_side_ramp.cpp
    test/test_start_zone.cpp
    test/test_tunable.cpp
    test/test_across.cpp
    test/test_change_phase.cpp
    test/test_rear_view.cpp
    test/test_recorded_moments.cpp
    test/test_wait_plan.cpp
    test/test_way_past.cpp
    test/test_lane_change_utils.cpp
    test/test_lane_change_scene.cpp
  )

  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}
  )

  target_include_directories(test_${PROJECT_NAME} PRIVATE src)
endif()

ament_auto_package(INSTALL_TO_SHARE
  config
  test_data
)
