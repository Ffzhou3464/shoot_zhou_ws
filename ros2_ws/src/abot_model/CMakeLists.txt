cmake_minimum_required(VERSION 3.8)
project(abot_model)

find_package(ament_cmake REQUIRED)

install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/urdf/abot_model.urdf" DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/meshes" DESTINATION share/${PROJECT_NAME})

ament_package()
