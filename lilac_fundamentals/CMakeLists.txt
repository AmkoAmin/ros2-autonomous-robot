cmake_minimum_required(VERSION 3.8)
project(lilac_fundamentals)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(create_fundamentals REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
	"srv/ExecutePlan.srv"
	"msg/Grid.msg"
	"msg/Row.msg"
	"msg/Cell.msg"
	"msg/Pose.msg"
)

add_library(wall_detection_core
	src/wall_detection/point_hough_table.cpp
	src/wall_detection/point_hough_table_io.cpp
	src/wall_detection/clusterings.cpp
	src/wall_detection/wall_extraction.cpp
	src/wall_detection/node_detection.cpp
	src/wall_detection/aligning.cpp
	src/wall_detection/cell_extraction.cpp
)

target_include_directories(wall_detection_core PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>
)

ament_target_dependencies(wall_detection_core
	rclcpp
	sensor_msgs
	create_fundamentals
	visualization_msgs
	geometry_msgs
)

add_executable(my_example src/my_example.cpp)
target_link_libraries(my_example wall_detection_core)
ament_target_dependencies(my_example rclcpp sensor_msgs create_fundamentals visualization_msgs geometry_msgs)

add_executable(vorzurueck src/drive_forward_backward.cpp)
target_link_libraries(vorzurueck wall_detection_core)
ament_target_dependencies(vorzurueck rclcpp sensor_msgs create_fundamentals visualization_msgs geometry_msgs)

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

add_executable(wanderer src/wanderer.cpp)
ament_target_dependencies(wanderer rclcpp sensor_msgs create_fundamentals)

add_executable(modulo src/modulo_test.cpp)
ament_target_dependencies(modulo rclcpp sensor_msgs create_fundamentals)

add_executable(square_no_sensors src/square_no_sensors.cpp)
ament_target_dependencies(square_no_sensors rclcpp sensor_msgs create_fundamentals)

add_executable(square_with_encoders src/square_with_encoders.cpp)
ament_target_dependencies(square_with_encoders rclcpp sensor_msgs create_fundamentals)

add_executable(get_encoder_values src/get_encoder_values.cpp)
ament_target_dependencies(get_encoder_values rclcpp sensor_msgs create_fundamentals)


add_executable(curve_test_node src/curve_test_node.cpp)
ament_target_dependencies(curve_test_node
  rclcpp
  create_fundamentals
)
add_executable(smooth_trajectory_node src/smooth_trajectory_node.cpp)
ament_target_dependencies(smooth_trajectory_node
  rclcpp
  create_fundamentals
  sensor_msgs
)

add_executable(cell_recorder src/cell_recorder.cpp)
target_link_libraries(cell_recorder wall_detection_core)
ament_target_dependencies(cell_recorder
  rclcpp
  sensor_msgs
  std_msgs
)


add_executable(plan_executor src/plan_executor.cpp)
ament_target_dependencies(plan_executor rclcpp create_fundamentals sensor_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(plan_executor "${cpp_typesupport_target}")
target_link_libraries(smooth_trajectory_node "${cpp_typesupport_target}")

install(TARGETS
  smooth_trajectory_node
  curve_test_node
  modulo
  vorzurueck
  laser
  wall_detection_core
  my_example
  polar
  backup
  grid
  wanderer
  square_no_sensors
  square_with_encoders
  get_encoder_values
  plan_executor
  cell_recorder
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  src/example_laser.py
  src/example_moving.py
  src/example_song.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(FILES map.txt DESTINATION share/${PROJECT_NAME})

ament_package()

