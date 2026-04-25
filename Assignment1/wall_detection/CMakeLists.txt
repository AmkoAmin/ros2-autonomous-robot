cmake_minimum_required(VERSION 3.8)
project(wall_detection)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(wall_detection_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(wall_detection_node
  src/wall_detection_node.cpp
  src/point_hough_table.cpp
  src/point_hough_table_io.cpp
  src/clusterings.cpp
  src/wall_extraction.cpp
)

ament_target_dependencies(wall_detection_node
  rclcpp
  wall_detection_interfaces
  visualization_msgs
  geometry_msgs
)

target_include_directories(wall_detection_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS
  wall_detection_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
