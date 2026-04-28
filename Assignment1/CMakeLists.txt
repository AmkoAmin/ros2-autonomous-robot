# Catkin User Guide: http://www.ros.org/doc/groovy/api/catkin/html/user_guide/user_guide.html
# Catkin CMake Standard: http://www.ros.org/doc/groovy/api/catkin/html/user_guide/standards.html
cmake_minimum_required(VERSION 3.8)
project(lilac_fundamentals)
# Load dependencies required for this package (ROS 2)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(create_fundamentals REQUIRED)

# include_directories(include ${Boost_INCLUDE_DIR} ${catkin_INCLUDE_DIRS})
# CATKIN_MIGRATION: removed during catkin migration
# cmake_minimum_required(VERSION 2.4.6)

# CATKIN_MIGRATION: removed during catkin migration
# include($ENV{ROS_ROOT}/core/rosbuild/rosbuild.cmake)

# Set the build type.  Options are:
#  Coverage       : w/ debug symbols, w/o optimization, w/ code-coverage
#  Debug          : w/ debug symbols, w/o optimization
#  Release        : w/o debug symbols, w/ optimization
#  RelWithDebInfo : w/ debug symbols, w/ optimization
#  MinSizeRel     : w/o debug symbols, w/ optimization, stripped binaries
## ROS 2 build type is configured via colcon; leave empty here.

#uncomment if you have defined messages
#add_message_files(FILES
#)
#uncomment if you have defined services
#add_service_files(FILES
#)

#common commands for building c++ executables and libraries
#add_library(${PROJECT_NAME} src/example.cpp)
#target_link_libraries(${PROJECT_NAME} another_library)
#
# CATKIN_MIGRATION: removed during catkin migration
# rosbuild_add_boost_directories()
#find_package(Boost REQUIRED COMPONENTS thread)

#include_directories(${Boost_INCLUDE_DIRS})
#target_link_libraries(${PROJECT_NAME} ${Boost_LIBRARIES})

#add_executable(example examples/example.cpp)
#target_link_libraries(example ${PROJECT_NAME})

## Generate added messages and services with any dependencies listed here
#generate_messages(
#    DEPENDENCIES std_msgs create_fundamentals
#)

add_executable(my_example src/my_example.cpp)
ament_target_dependencies(my_example
  rclcpp
  sensor_msgs
  create_fundamentals
)

install(TARGETS
  my_example
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  src/example_laser.py
  src/example_moving.py
  src/example_song.py
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(wanderer src/wanderer.cpp)
ament_target_dependencies(wanderer
  rclcpp
  sensor_msgs
  create_fundamentals
)

install(TARGETS
  wanderer
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(laser_logger src/laser_logger.cpp)
ament_target_dependencies(laser_logger
  rclcpp
  sensor_msgs
)

install(TARGETS
  laser_logger
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
