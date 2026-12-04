cmake_minimum_required(VERSION 3.8)
project(shoot_bringup)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(SHOOT_MAP_YAML "${CMAKE_CURRENT_SOURCE_DIR}/maps/shoot.yaml")
set(SHOOT_MAP_PGM "${CMAKE_CURRENT_BINARY_DIR}/maps/shoot.pgm")
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_sim_map.py"
          --output "${SHOOT_MAP_PGM}"
  RESULT_VARIABLE MAP_GENERATION_RESULT
  OUTPUT_VARIABLE MAP_GENERATION_STDOUT
  ERROR_VARIABLE MAP_GENERATION_STDERR
)
if(NOT MAP_GENERATION_RESULT EQUAL 0)
  message(FATAL_ERROR "ROS 2 occupancy map generation failed:\n${MAP_GENERATION_STDOUT}\n${MAP_GENERATION_STDERR}")
endif()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_sim_map.py"
  "${SHOOT_MAP_YAML}"
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/map_to_gz_world.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/map_io.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/scripts/add_official_arena.py")
set(GENERATED_WORLDS)
foreach(RENDER_ENGINE ogre ogre2)
  set(GENERATED_WORLD "${CMAKE_CURRENT_BINARY_DIR}/shoot_world_${RENDER_ENGINE}.sdf")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/map_to_gz_world.py"
            --map "${SHOOT_MAP_PGM}" --yaml "${SHOOT_MAP_YAML}"
            --render-engine "${RENDER_ENGINE}" --ground-only --output "${GENERATED_WORLD}"
    RESULT_VARIABLE WORLD_GENERATION_RESULT
    OUTPUT_VARIABLE WORLD_GENERATION_STDOUT
    ERROR_VARIABLE WORLD_GENERATION_STDERR
  )
  if(NOT WORLD_GENERATION_RESULT EQUAL 0)
    message(FATAL_ERROR "Gazebo ${RENDER_ENGINE} world generation failed:\n${WORLD_GENERATION_STDOUT}\n${WORLD_GENERATION_STDERR}")
  endif()
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/add_official_arena.py"
            --input "${GENERATED_WORLD}" --output "${GENERATED_WORLD}"
    RESULT_VARIABLE ARENA_GENERATION_RESULT
    OUTPUT_VARIABLE ARENA_GENERATION_STDOUT
    ERROR_VARIABLE ARENA_GENERATION_STDERR
  )
  if(NOT ARENA_GENERATION_RESULT EQUAL 0)
    message(FATAL_ERROR "Official competition arena generation failed:\n${ARENA_GENERATION_STDOUT}\n${ARENA_GENERATION_STDERR}")
  endif()
  list(APPEND GENERATED_WORLDS "${GENERATED_WORLD}")
endforeach()

install(DIRECTORY launch config models DESTINATION share/${PROJECT_NAME})
install(FILES maps/shoot.yaml DESTINATION share/${PROJECT_NAME}/maps)
install(FILES "${SHOOT_MAP_PGM}" DESTINATION share/${PROJECT_NAME}/maps RENAME shoot.pgm)
install(FILES ${GENERATED_WORLDS} DESTINATION share/${PROJECT_NAME}/worlds)
install(PROGRAMS scripts/shoot_sim.py scripts/map_scan.py scripts/target_motion.py scripts/truth_odom.py scripts/sim_disturbance.py scripts/web_telemetry_bridge.py scripts/scan_box_filter.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/map_io.py DESTINATION lib/${PROJECT_NAME})

ament_package()
