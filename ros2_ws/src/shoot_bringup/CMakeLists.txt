cmake_minimum_required(VERSION 3.8)
project(shoot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/scan_box_filter.py
  scripts/auto_waypoints_from_map.py
  scripts/field_overlay_publisher.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
