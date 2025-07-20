cmake_minimum_required(VERSION 3.16)
project(single_motor_control LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)
find_package(controller_manager REQUIRED)

add_library(single_motor_hardware SHARED
  hardware/src/single_motor_system.cpp)

# Include headers
target_include_directories(single_motor_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hardware/include>
  $<INSTALL_INTERFACE:include>
)
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/hardware/include
)

# Link dependencies
ament_target_dependencies(single_motor_hardware
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
)
target_link_libraries(single_motor_hardware
  serial
)

# Export plugin for ros2_control
pluginlib_export_plugin_description_file(
  hardware_interface single_motor_control.xml)

install(
  DIRECTORY hardware/include/
  DESTINATION include/single_motor_control
)
install(
  TARGETS single_motor_hardware
  EXPORT export_single_motor_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()