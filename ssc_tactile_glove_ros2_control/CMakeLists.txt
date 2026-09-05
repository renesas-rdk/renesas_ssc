cmake_minimum_required(VERSION 3.8)
project(ssc_tactile_glove_ros2_control)

set(CMAKE_FIND_PACKAGE_PREFER_CONFIG ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

add_library(${PROJECT_NAME}_hardware_interface SHARED
  src/ssc_tactile_glove_hardware_interface.cpp
  src/serial_transport.cpp
  src/spi_transport.cpp
)

target_include_directories(${PROJECT_NAME}_hardware_interface
  PRIVATE
    include
)

ament_target_dependencies(${PROJECT_NAME}_hardware_interface
  hardware_interface
  rclcpp
  rclcpp_lifecycle
  pluginlib
)

install(
  TARGETS ${PROJECT_NAME}_hardware_interface
  DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY
    config
    urdf
  DESTINATION share/${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(hardware_interface hardware_interface_plugin.xml)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_hardware_interface)
ament_export_dependencies(
  hardware_interface
  rclcpp
  rclcpp_lifecycle
  pluginlib
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
