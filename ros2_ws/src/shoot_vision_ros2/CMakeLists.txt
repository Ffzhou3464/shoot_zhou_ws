cmake_minimum_required(VERSION 3.8)
project(shoot_vision_ros2)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/clue_detection_node.py
  scripts/camera_info_calibrator.py
  scripts/opencv_uvc_camera_node.py
  scripts/target_detector_node.py
  training/illumination_stress_test.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/illumination.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/models/fruit_cls.onnx"
  DESTINATION share/${PROJECT_NAME}/models)
install(FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/templates/52.png"
  DESTINATION share/${PROJECT_NAME}/templates)
install(FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/config/camera_calibration.yaml"
  DESTINATION share/${PROJECT_NAME}/config)
install(FILES requirements.txt DESTINATION share/${PROJECT_NAME})
ament_package()
