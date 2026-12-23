cmake_minimum_required(VERSION 3.16)
project(vrchat_ros2_control)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED src/vrchat_system.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
target_link_libraries(${PROJECT_NAME} PRIVATE
  hardware_interface::hardware_interface pluginlib::pluginlib
  rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle)
if(hardware_interface_VERSION VERSION_LESS 3)
  target_compile_definitions(${PROJECT_NAME} PRIVATE VRCHAT_HUMBLE)
endif()
pluginlib_export_plugin_description_file(hardware_interface vrchat_system.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
