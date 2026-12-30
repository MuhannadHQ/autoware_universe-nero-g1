cmake_minimum_required(VERSION 3.14)
project(nero_stop_order_msgs)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

rosidl_generate_interfaces(${PROJECT_NAME}
  srv/CompareStops.srv
  DEPENDENCIES geometry_msgs
)

ament_auto_package()
