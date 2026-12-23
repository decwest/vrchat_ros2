cmake_minimum_required(VERSION 3.16)
project(vrchat_ros2_examples)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
if(WIN32)
  set(tools "${CMAKE_CURRENT_SOURCE_DIR}/../../tools")
  install(FILES "${tools}/shader_stream.py" "${tools}/spout_reader.py"
                "${tools}/camera_grid.py" "${tools}/pose_trial.py"
          DESTINATION share/${PROJECT_NAME}/tools)
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
