cmake_minimum_required(VERSION 3.0.2)
project(cooperative_target_simulator)

add_compile_options(-std=c++14 -O2 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  roscpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_ros
  pcl_conversions
)

find_package(PCL REQUIRED)

add_message_files(
  FILES
  CoopTargetTelemetry.msg
  CoopTargetsTelemetry.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs geometry_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

add_executable(cooperative_target_simulator_node
  src/cooperative_target_simulator_node.cpp
)

add_dependencies(cooperative_target_simulator_node ${PROJECT_NAME}_generate_messages_cpp)

target_link_libraries(cooperative_target_simulator_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

install(TARGETS cooperative_target_simulator_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch rviz msg doc
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
