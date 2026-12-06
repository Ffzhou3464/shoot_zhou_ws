cmake_minimum_required(VERSION 3.8)
project(abot_driver_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

include_directories(include)

add_executable(abot_base_driver src/base_driver.cpp src/simple_dataframe.cpp)
ament_target_dependencies(abot_base_driver rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs)

add_executable(abot_imu_filter src/imu_filter.cpp)
ament_target_dependencies(abot_imu_filter rclcpp nav_msgs sensor_msgs std_srvs)

add_executable(abot_shoot_driver src/shoot_driver.cpp src/serial_frame.cpp)
ament_target_dependencies(abot_shoot_driver rclcpp std_msgs)

install(TARGETS abot_base_driver abot_imu_filter abot_shoot_driver
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_package()
