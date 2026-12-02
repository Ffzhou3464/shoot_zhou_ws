cmake_minimum_required(VERSION 3.8)
project(abot_model)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_program(GZ_EXECUTABLE gz)

if(NOT GZ_EXECUTABLE)
  message(FATAL_ERROR "Gazebo Sim CLI 'gz' is required to generate the Jazzy model")
endif()

get_filename_component(SHOOT_WS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." REALPATH)
set(ORIGINAL_MODEL_DIR "${SHOOT_WS_ROOT}/src/abot_base/abot_model")
set(ORIGINAL_URDF "${ORIGINAL_MODEL_DIR}/urdf/abot_model.urdf")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${ORIGINAL_URDF}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/urdf_to_gz_sdf.py")

if(NOT EXISTS "${ORIGINAL_URDF}")
  message(FATAL_ERROR "Original Abot URDF not found: ${ORIGINAL_URDF}")
endif()

set(GENERATED_MODELS)
foreach(SCAN_SOURCE map gazebo)
  set(GENERATED_MODEL "${CMAKE_CURRENT_BINARY_DIR}/model_${SCAN_SOURCE}.sdf")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/urdf_to_gz_sdf.py"
            --gz "${GZ_EXECUTABLE}" --input "${ORIGINAL_URDF}"
            --scan-source "${SCAN_SOURCE}" --output "${GENERATED_MODEL}"
    RESULT_VARIABLE MODEL_GENERATION_RESULT
    OUTPUT_VARIABLE MODEL_GENERATION_STDOUT
    ERROR_VARIABLE MODEL_GENERATION_STDERR
  )
  if(NOT MODEL_GENERATION_RESULT EQUAL 0)
    message(FATAL_ERROR "Abot ${SCAN_SOURCE} model generation failed:\n${MODEL_GENERATION_STDOUT}\n${MODEL_GENERATION_STDERR}")
  endif()
  list(APPEND GENERATED_MODELS "${GENERATED_MODEL}")
endforeach()

install(FILES "${ORIGINAL_URDF}" DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY "${ORIGINAL_MODEL_DIR}/meshes" DESTINATION share/${PROJECT_NAME})
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/model_map.sdf" DESTINATION share/${PROJECT_NAME} RENAME model.sdf)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/model_gazebo.sdf" DESTINATION share/${PROJECT_NAME})
install(FILES model.config DESTINATION share/${PROJECT_NAME})

ament_package()
