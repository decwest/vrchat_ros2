cmake_minimum_required(VERSION 3.16)
project(vrchat_ros2_bridge)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/osc_bridge scripts/pose_publisher scripts/velocity_control scripts/simulation scripts/sim
  DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
