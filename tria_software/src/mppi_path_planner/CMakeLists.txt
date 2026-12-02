cmake_minimum_required(VERSION 3.8)
project(mppi_path_planner)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action)
find_package(tria_auto_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(mppi_path_planner src/mppi_path_planner.cpp)
target_include_directories(mppi_path_planner
  SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> 
)
ament_target_dependencies(mppi_path_planner
  rclcpp 
  rclcpp_action
  tria_auto_msgs
  nav_msgs
  std_msgs
  tf2_ros
  visualization_msgs
)

install(TARGETS
  mppi_path_planner
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()