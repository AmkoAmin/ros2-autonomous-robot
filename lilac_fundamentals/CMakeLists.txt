cmake_minimum_required(VERSION 3.8)
project(lilac_fundamentals)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(create_fundamentals REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(wall_detection_core
	src/wall_detection/point_hough_table.cpp
	src/wall_detection/point_hough_table_io.cpp
	src/wall_detection/clusterings.cpp
	src/wall_detection/wall_extraction.cpp
	src/wall_detection/node_detection.cpp
)

target_include_directories(wall_detection_core PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>
)

add_executable(my_example src/my_example.cpp)
target_link_libraries(my_example wall_detection_core)
ament_target_dependencies(my_example rclcpp sensor_msgs create_fundamentals visualization_msgs geometry_msgs)

add_executable(polar src/polar.cpp)
target_link_libraries(polar wall_detection_core)
ament_target_dependencies(polar rclcpp sensor_msgs create_fundamentals visualization_msgs geometry_msgs)

add_executable(laser src/lasertest.cpp)
target_link_libraries(laser wall_detection_core)
ament_target_dependencies(laser rclcpp sensor_msgs create_fundamentals visualization_msgs geometry_msgs)

add_executable(backup src/polar.cpp)
target_link_libraries(backup wall_detection_core)
ament_target_dependencies(backup rclcpp sensor_msgs create_fundamentals visualization_msgs geometry_msgs)

add_executable(grid src/grid_alignment_node.cpp)
target_link_libraries(grid wall_detection_core)
ament_target_dependencies(grid rclcpp sensor_msgs create_fundamentals visualization_msgs geometry_msgs)

add_executable(modulo_test src/modulo_test.cpp)
ament_target_dependencies(modulo_test rclcpp sensor_msgs create_fundamentals)

add_executable(wanderer src/wanderer.cpp)
ament_target_dependencies(wanderer rclcpp sensor_msgs create_fundamentals)

add_executable(square src/square.cpp)
ament_target_dependencies(square rclcpp sensor_msgs create_fundamentals)

add_executable(square_with_encoders src/square_with_encoders.cpp)
ament_target_dependencies(square_with_encoders rclcpp sensor_msgs create_fundamentals)

add_executable(get_encoder_values src/get_encoder_values.cpp)
ament_target_dependencies(get_encoder_values rclcpp sensor_msgs create_fundamentals)

install(TARGETS
  wall_detection_core
  my_example
  polar
  backup
  grid
  modulo_test
  wanderer
  square
  square_with_encoders
  get_encoder_values
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  src/example_laser.py
  src/example_moving.py
  src/example_song.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

