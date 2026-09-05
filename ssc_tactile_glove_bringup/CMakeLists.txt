cmake_minimum_required(VERSION 3.8)
project(ssc_tactile_glove_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    doc
    launch
    urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/ssc_tactile_glove_calibrate.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
