cmake_minimum_required(VERSION 3.8)
project(abot_model)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_program(GZ_EXECUTABLE gz)

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/urdf/abot_model.urdf"
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/urdf_to_gz_sdf.py")

if(GZ_EXECUTABLE)
  foreach(SCAN_SOURCE map gazebo)
    set(GENERATED_MODEL "${CMAKE_CURRENT_BINARY_DIR}/model_${SCAN_SOURCE}.sdf")
    execute_process(
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/urdf_to_gz_sdf.py"
              --gz "${GZ_EXECUTABLE}" --input "${CMAKE_CURRENT_SOURCE_DIR}/urdf/abot_model.urdf"
              --scan-source "${SCAN_SOURCE}" --output "${GENERATED_MODEL}"
      RESULT_VARIABLE MODEL_GENERATION_RESULT
      OUTPUT_VARIABLE MODEL_GENERATION_STDOUT
      ERROR_VARIABLE MODEL_GENERATION_STDERR
    )
    if(NOT MODEL_GENERATION_RESULT EQUAL 0)
      message(FATAL_ERROR "Abot ${SCAN_SOURCE} model generation failed:\n${MODEL_GENERATION_STDOUT}\n${MODEL_GENERATION_STDERR}")
    endif()
  endforeach()
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/model_map.sdf" DESTINATION share/${PROJECT_NAME} RENAME model.sdf)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/model_gazebo.sdf" DESTINATION share/${PROJECT_NAME})
  install(FILES model.config DESTINATION share/${PROJECT_NAME})
else()
  message(STATUS "Gazebo Sim CLI 'gz' not found; skipping SDF generation")
endif()

install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/urdf/abot_model.urdf" DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/meshes" DESTINATION share/${PROJECT_NAME})

ament_package()
